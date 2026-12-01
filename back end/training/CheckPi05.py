"""Checks of the pi0.5 skill policy that need what the unit tests do not have (torch, the GPU, a running policy
server). TestSkills.py covers the routing, the gates and the sign-off on stubs; these cover the real thing. None of them
touches an arm, a serial port, the camera or the live bridge, and none signs anything off.

  <venv-vla>\\python.exe CheckPi05.py masks
      The per-sample camera mask (TrainPi05.ClancyPi05), on the CPU, no weights loaded. Seconds.
  <venv-vla>\\python.exe CheckPi05.py merge <run folder or pretrained_model>
      A fine-tuned checkpoint served with its adapter apart against the same checkpoint merged (TrainPi05.MergeAdapter):
      the same input and the same starting noise must give the same actions, up to bfloat16 rounding, and the merged
      one must carry the projections trained in full. GPU, about 9 GB, twice the 90 s load.
  python CheckPi05.py dry [--url http://127.0.0.1:8767]            (the bridge's Python: no torch needed)
      A RUNNING pi0.5 policy server through the bridge's own skill code (SkillPolicy, SkillRunner) on a fake motor bus
      (TestSafety.MakeController): its health, fingerprint and sign-off state, /act timings, and one run, which must
      send nothing. A checkpoint that is not trained must come out a dry run.

2026-11-21, the base checkpoint and the 200-step smoke test's: masks ok; merged against apart 1.5 units on average
(4.0 at most; 20 before the fully trained projections were carried over); dry: the chunk dropped by the gate (unsure,
a first-goal jump), nothing sent.
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path
from types import SimpleNamespace

Here = Path(__file__).resolve().parent
sys.path.insert(0, str(Here))


def Masks() -> int:
    import torch
    import TrainPi05
    Cls = TrainPi05.PolicyClass()
    Policy = Cls.__new__(Cls)
    torch.nn.Module.__init__(Policy)
    Policy.Anchor = torch.nn.Parameter(torch.zeros(1))
    Keys = [f"observation.images.{Slot}" for Slot in TrainPi05.Slots]
    Policy.config = SimpleNamespace(image_features={Key: None for Key in Keys}, image_resolution=(224, 224))
    torch.manual_seed(1)
    Batch = {Key: torch.rand(3, 3, TrainPi05.Height, TrainPi05.Width) for Key in Keys}
    Batch[f"{Keys[0]}_padding_mask"] = torch.tensor([True, True, True])
    Batch[f"{Keys[1]}_padding_mask"] = torch.tensor([True, False, False])
    Images, Kept = Policy._preprocess_images(Batch)
    assert [tuple(Each.shape) for Each in Images] == [(3, 3, 224, 224)] * 2, [tuple(Each.shape) for Each in Images]
    assert Kept[0].tolist() == [True, True, True] and Kept[1].tolist() == [True, False, False], [Each.tolist() for Each in Kept]
    assert bool((Images[1][1] == -1).all()) and bool((Images[1][2] == -1).all()), "a sample without the camera gets pi0.5's empty image"
    assert not bool((Images[1][0] == -1).all()) and not bool((Images[0] == -1).all(dim=(1, 2, 3)).any()), "the others keep their picture"
    Plain, PlainKept = Policy._preprocess_images({Key: Batch[Key] for Key in Keys})
    assert all(Each.tolist() == [True, True, True] for Each in PlainKept) and torch.equal(Plain[0], Images[0]), "no mask: every camera present"
    One, OneKept = Policy._preprocess_images({Keys[0]: Batch[Keys[0]]})
    assert OneKept[1].tolist() == [False, False, False] and bool((One[1] == -1).all()), "a camera left out is masked for every sample"
    print("masks: ok (a camera is masked per sample; without a mask LeRobot's own behaviour)")
    return 0


def Merge(Checkpoint: str, MaxMean: float) -> int:
    import gc
    import torch
    import TrainPi05
    sys.path.insert(0, str(Here.parent))
    import SkillPolicyServer
    Folder = SkillPolicyServer.Resolve(Checkpoint)
    if TrainPi05.Training(Folder) is None:
        print(f"{Folder} is the base checkpoint: it has no adapter to merge")
        return 2
    torch.manual_seed(7)
    Image, Samples = torch.rand(3, TrainPi05.Height, TrainPi05.Width), 2
    Batch = {"observation.state": torch.tensor([[-7.5, -19.2, 62.8, -37.0, -49.8, 60.0]] * Samples), "task": ["Pick up the red candy wrapper."] * Samples}
    for Slot in TrainPi05.Slots:
        Present = Slot == "camera1"
        Batch[f"observation.images.{Slot}"] = (Image if Present else torch.zeros_like(Image))[None].repeat(Samples, 1, 1, 1)
        Batch[f"observation.images.{Slot}_padding_mask"] = torch.tensor([Present] * Samples)
    Noise = torch.randn(Samples, TrainPi05.ChunkSize, 32)
    Out, Sums = {}, {}
    for Name, Merged in (("apart", False), ("merged", True)):
        Started = time.time()
        Policy, Pre, Post, _ = TrainPi05.LoadPolicy(Folder, "cuda", None, Merge=Merged)
        Policy.eval()
        Left = sum(1 for _, Module in Policy.named_modules() if type(Module).__module__.startswith("peft"))
        Projection = TrainPi05.Inner(Policy).model.action_in_proj
        Projection = Projection.modules_to_save["default"] if hasattr(Projection, "modules_to_save") else Projection
        Sums[Name] = float(Projection.weight.float().sum())
        Times, Tries = [], []
        for _ in range(4):
            Tick = time.perf_counter()
            with torch.no_grad():
                Policy.reset()
                Actions = Post(Policy.predict_action_chunk(Pre(dict(Batch)), noise=Noise.to("cuda")).float()).float().cpu()
            torch.cuda.synchronize()
            Times.append(round((time.perf_counter() - Tick) * 1000))
            Tries.append(Actions)
        Out[Name] = Actions
        print(f"{Name}: loaded in {time.time() - Started:.0f} s, {Left} peft layers, {torch.cuda.memory_allocated() / 2 ** 30:.1f} GB, "
              f"chunk {Times[1:]} ms, the same noise twice differs by {float((Tries[0] - Tries[-1]).abs().max()):.4f} units", flush=True)
        assert float((Tries[0] - Tries[-1]).abs().max()) < 1e-3, "the same noise must give the same chunk"
        assert (Left == 0) == Merged, f"{Name}: {Left} peft layers"
        del Policy, Pre, Post, Projection
        gc.collect()
        torch.cuda.empty_cache()
    Difference = (Out["apart"] - Out["merged"]).abs()
    print(f"merged against apart: {float(Difference.mean()):.2f} units on average, {float(Difference.max()):.2f} at most "
          f"(the actions span {float(Out['apart'].abs().max()):.0f}); action_in_proj sums {Sums['apart']:.4f} and {Sums['merged']:.4f}")
    assert abs(Sums["apart"] - Sums["merged"]) < 1e-3, "the merged policy must carry the projections trained in full"
    assert float(Difference.mean()) <= MaxMean, f"merged and apart differ by more than bfloat16 rounding ({MaxMean} units on average allowed)"
    print("merge: ok")
    return 0


def Dry(Url: str) -> int:
    import base64
    import json
    import os
    import tempfile
    Backend = Here.parent
    Scratch = Path(tempfile.mkdtemp(prefix="CheckPi05-"))
    os.environ.setdefault("SO101_DEPTH_CAMERA", "0")
    os.environ.setdefault("SO101_RECORDER", "0")
    os.environ["SO101_CAPTURES_ROOT"] = str(Scratch / "captures")   # what the policy is sent is kept here, not in captures/
    sys.path.insert(0, str(Backend))
    import cv2
    import numpy as np
    import SkillPolicy
    import SkillRunner
    import bridge_server as Bridge
    from TestSafety import MakeController
    from TestSkills import Finish, Plans, Present, Stance

    Server = SkillPolicy.PolicyServer(Url, Model="pi05")
    Health, Why = Server.Health(Wait=True)
    if Health is None:
        print(f"no pi0.5 policy server: {Why}")
        return 2
    print("health:", json.dumps(Health, ensure_ascii=False))
    Flag = Scratch / "never-written-signoff.json"     # no sign-off exists here, and none is made
    Signed, SignWhy = SkillPolicy.SignOffState("pi05", Health, Why, Flag)
    print("fingerprint:", SkillPolicy.PolicyFingerprint(Health, "pi05"), "| trained:", SkillPolicy.PolicyTrained(Health, "pi05"), "| sign-off:", (Signed, SignWhy))
    assert SkillPolicy.PolicyFingerprint(Health, "pi05") != SkillPolicy.PolicyFingerprint(Health, "smolvla"), "pi0.5's fingerprint is its own"
    assert not Signed, "nothing is signed off here"
    Other, OtherWhy = SkillPolicy.PolicyServer(Url, Model="smolvla").Health(Wait=True)
    assert Other is None and "not smolvla" in OtherWhy, "a SmolVLA client must refuse this server"
    Scene = np.full((720, 1280, 3), (150, 170, 190), np.uint8)
    cv2.rectangle(Scene, (430, 395), (510, 440), (40, 40, 200), -1)
    Jpeg = cv2.imencode(".jpg", Scene)[1].tobytes()
    Arm, _ = MakeController()
    Stance(Arm)
    State = SkillPolicy.ToPolicy(Arm, Present(Arm), SkillPolicy.LoadUnits())
    for Try in range(3):
        Started = time.perf_counter()
        Reply = Server.Act({"skill": "pick", "task": "Pick up the red candy wrapper.", "state": State,
                            "image_jpeg": base64.b64encode(Jpeg).decode("ascii"), "samples": 3})
        Actions = np.asarray(Reply.get("actions") or [])
        print(f"act {Try}: ok {Reply.get('ok')}, actions {Actions.shape}, confidence {Reply.get('confidence')}, spread {Reply.get('spread')}, "
              f"ood {Reply.get('ood')}, infer {Reply.get('infer_ms')} ms, round trip {(time.perf_counter() - Started) * 1000:.0f} ms")
        assert Reply.get("ok") and Actions.shape == (50, 6) and np.isfinite(Actions).all(), Reply.get("error")
    Vla = lambda Name, Words: SkillPolicy.VlaSkill(Name, "the running pi0.5", Words, Server, Which="pi05")
    Skills = {"pick": Vla("pick", "Pick up the {object}."), "place": Vla("place", "Place the object {object}."), "push": Vla("push", "Push the {object}.")}
    Own = lambda Name: {"needs": [], "signed_off": Signed, "sign_off_why": SignWhy}
    Runner = SkillRunner.Runner(SkillRunner.Hooks(
        Arms=lambda: {"right": Arm}, Needs=lambda: [], Frame=lambda: {"seq": 1, "jpeg": Jpeg, "time": time.time()},
        Planner=Plans({"skill": "pick"}), Generation=Bridge.PreemptGeneration, Enter=Bridge.DemoEnter, SkillSets={"pi05": Skills}, Policy=Own))
    Ok, Text = Runner.Command({"type": "skill", "action": "start", "task": "pick up the red candy wrapper", "policy": "pi05"})
    print("start:", Ok, Text)
    End = Finish(Runner, 60)
    print("run:", End["state"], "| policy", End["policy"], "| dry", End["dry_run"], "| moved", End["moved"], "|", End["text"])
    assert Ok and End["policy"] == "pi05" and End["dry_run"], "an unsigned run is a dry run on pi0.5"
    assert Runner.Sent == [] and Arm.MotionRoute is None and not End["moved"], "a dry run sends nothing"
    assert not Flag.exists(), "nothing was signed off"
    print("dry: ok (nothing sent, nothing signed off)")
    return 0


def Main() -> int:
    Parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    Commands = Parser.add_subparsers(dest="command", required=True)
    Commands.add_parser("masks")
    Merging = Commands.add_parser("merge")
    Merging.add_argument("checkpoint")
    Merging.add_argument("--max-mean", type=float, default=3.0, help="the average difference allowed, in policy units (about degrees)")
    Drying = Commands.add_parser("dry")
    Drying.add_argument("--url", default="http://127.0.0.1:8767")
    Args = Parser.parse_args()
    if Args.command == "masks":
        return Masks()
    if Args.command == "merge":
        return Merge(Args.checkpoint, Args.max_mean)
    return Dry(Args.url)


if __name__ == "__main__":
    sys.exit(Main())
