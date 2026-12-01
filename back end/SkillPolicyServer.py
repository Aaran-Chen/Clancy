"""The skill policy server: System 1 of the Qwen + Skills framework (SkillRunner.py). It loads ONE skill policy and
answers one action chunk per request, on this PC only (127.0.0.1). The bridge (SkillPolicy.VlaSkill) is its only client;
it gates every chunk before anything moves, and nothing here can reach a servo: this process has no serial port, no
bridge and no motion code.

Which policy is --policy (SkillPolicy.Policies), one server and one port each, so both can be up at once and the bridge
asks the one the framework names:
  smolvla  (the default, port 8766) a fine-tuned SmolVLA checkpoint (training/TrainSmolVla.py): "Clancy + SmolVLA".
  pi05     (port 8767) pi0.5 (training/TrainPi05.py): a LoRA fine-tuned checkpoint, or the base checkpoint itself
           (TrainingCache\\vla\\models\\lerobot__pi05_base) until one exists: "Clancy + π0.5". About 9 GB of GPU memory.
/health says which it is ("model": the bridge refuses a server that is not the policy it asked for) and whether the
checkpoint is a fine-tuned one ("trained": false with a "note" for the pi0.5 base checkpoint or a smoke test's; the
bridge then takes no sign-off, so it only runs dry). Both answer the same request in the same units.

It runs in TrainingCache\\venv-vla (lerobot, torch), never in the bridge's Python:

  <venv-vla>\\python.exe SkillPolicyServer.py --checkpoint <run folder or its pretrained_model> [--port 8766]
  <venv-vla>\\python.exe SkillPolicyServer.py --policy pi05 --checkpoint <run folder, pretrained_model or the base folder> [--port 8767]

  GET  /health -> {"ok", "model", "trained", "note", "checkpoint", "checkpoint_sha", "device", "vram_mb", "calibration"}
  POST /act {"task": words, "state": [6 policy units], "image_jpeg": base64 colour frame, "samples": 1-4}
       -> {"ok", "actions": [[6] x 50] (policy units, 30 fps), "fps": 30, "confidence": 0-1, "spread",
           "ood": {"state_z", "image": "" or why}, "infer_ms", "checkpoint_sha"}

Confidence: the policy is sampled several times from different noise; how far the samples disagree over the actions
that will run (in the training data's standard deviations) against the 95th percentile of that disagreement on
held-out data (calibration.json beside the checkpoint, written by training/ScoreVla.py) gives 1 (they agree) down to 0;
SkillPolicy.ConfidenceFloor (0.5) sits at twice the held-out 95th percentile. Out-of-distribution: the arm's state in
standard deviations from the training mean, and a frame that is blank, too dark or too bright.
"""
from __future__ import annotations

import argparse
import base64
import hashlib
import json
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

os.environ.setdefault("HF_HUB_OFFLINE", "1")
os.environ.setdefault("TRANSFORMERS_OFFLINE", "1")
Here = Path(__file__).resolve().parent
sys.path.insert(0, str(Here / "training"))

Executed = 24          # SkillPolicy.ExecuteActions: the actions the confidence is judged over
DefaultSpread95 = 0.25
MaxBody = 8 * 1024 * 1024
# SkillPolicy.Policies and PolicyUrls: each policy's training module (its LoadPolicy) and the port its server listens on.
Policies = {"smolvla": {"module": "TrainSmolVla", "port": 8766}, "pi05": {"module": "TrainPi05", "port": 8767}}


def KindOf(Checkpoint: Path) -> str:
    """Which policy a checkpoint folder holds, from its config.json ("type": "smolvla" or "pi05")."""
    return str(json.loads((Checkpoint / "config.json").read_text(encoding="utf-8")).get("type") or "")


def Resolve(Checkpoint: str) -> Path:
    """A run folder (its LAST.txt), a checkpoint folder, or a pretrained_model folder -> the pretrained_model folder."""
    Path_ = Path(Checkpoint)
    if (Path_ / "LAST.txt").exists():
        Path_ = Path((Path_ / "LAST.txt").read_text(encoding="utf-8").strip())
    if (Path_ / "pretrained_model").is_dir():
        Path_ = Path_ / "pretrained_model"
    if not (Path_ / "config.json").exists():
        raise FileNotFoundError(f"no policy checkpoint at {Path_}")
    return Path_


def FileSha(Path_: Path) -> str:
    Hash = hashlib.sha256()
    with open(Path_, "rb") as File:
        while Block := File.read(1 << 22):
            Hash.update(Block)
    return Hash.hexdigest()[:16]


class Policy:
    """The loaded policy and what it was trained on."""

    def __init__(Self, Checkpoint: Path, Device: str, NumSteps: int | None = None, Kind: str = "smolvla"):
        import importlib
        # The checkpoint must be the policy asked for, before anything is loaded: a SmolVLA checkpoint never serves as
        # pi0.5 (nor the other way round), whatever port it is started on.
        if Kind not in Policies:
            raise ValueError(f"unknown policy {Kind!r} ({' or '.join(Policies)})")
        Found = KindOf(Checkpoint)
        if Found != Kind:
            raise ValueError(f"{Checkpoint} holds a {Found or 'nameless'} policy, not {Kind}: pass --policy {Found}" if Found in Policies
                             else f"{Checkpoint} holds a {Found or 'nameless'} policy, not {Kind}")
        import torch
        Trainer = importlib.import_module(Policies[Kind]["module"])
        Self.Torch = torch
        Self.Kind, Self.Checkpoint, Self.Device = Kind, Checkpoint, Device
        Self.Model, Self.Pre, Self.Post, Self.Stats = Trainer.LoadPolicy(Checkpoint, Device, None, NumSteps)
        Self.Model.eval()
        if Kind == "pi05":
            # The base weights' hash, with the LoRA adapter's for a fine-tuned checkpoint; the base checkpoint and a
            # smoke test's are not trained policies (the bridge signs neither off). Its weights are bfloat16 already.
            Self.Sha = Trainer.CheckpointSha(Checkpoint)
            Self.Trained, Self.Note = Trainer.Trained(Checkpoint)
            Self.Steps, Self.Autocast = int(Self.Model.config.num_inference_steps), False
        else:
            Self.Sha = FileSha(Checkpoint / "model.safetensors")
            Self.Trained, Self.Note = True, ""
            Self.Steps, Self.Autocast = int(Self.Model.config.num_steps), Device == "cuda"
        Calibration = Checkpoint / "calibration.json"
        Self.Calibration = json.loads(Calibration.read_text(encoding="utf-8")) if Calibration.exists() else {}
        Self.Spread95 = float(Self.Calibration.get("spread_p95") or DefaultSpread95)
        Self.Lock = threading.Lock()
        Self.Height, Self.Width = Trainer.Height, Trainer.Width
        Self.Slots = Trainer.Slots

    def Health(Self) -> dict:
        Memory = Self.Torch.cuda.memory_allocated() / 2 ** 20 if Self.Device == "cuda" else 0
        return {"ok": True, "model": Self.Kind, "trained": Self.Trained, "note": Self.Note, "num_steps": Self.Steps,
                "checkpoint": str(Self.Checkpoint), "checkpoint_sha": Self.Sha,
                "device": Self.Device, "vram_mb": round(Memory), "calibration": Self.Calibration or None}

    def Image(Self, Jpeg: bytes):
        import cv2
        import numpy as np
        Bgr = cv2.imdecode(np.frombuffer(Jpeg, np.uint8), cv2.IMREAD_COLOR)
        if Bgr is None:
            raise ValueError("the image is not a JPEG")
        # As ClancyToLeRobot.py stored Clancy's frames: the whole view squashed to 640 x 480.
        Rgb = cv2.cvtColor(cv2.resize(Bgr, (Self.Width, Self.Height), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2RGB)
        Mean, Std = float(Rgb.mean()), float(Rgb.std())
        Why = "blank" if Std < 4 else "too dark" if Mean < 15 else "too bright" if Mean > 245 else ""
        return Self.Torch.from_numpy(Rgb).permute(2, 0, 1).contiguous(), Why

    def Act(Self, Request: dict) -> dict:
        torch = Self.Torch
        State = [float(Value) for Value in Request["state"]]
        if len(State) != 6:
            raise ValueError("state must be 6 numbers")
        Samples = max(1, min(4, int(Request.get("samples") or 3)))
        Image, ImageWhy = Self.Image(base64.b64decode(Request["image_jpeg"]))
        Mean = Self.Stats["observation.state"]["mean"]
        Std = Self.Stats["observation.state"]["std"].clamp(min=1e-3)
        StateZ = float(((torch.tensor(State) - Mean) / Std).abs().max())
        Batch = {"observation.state": torch.tensor([State] * Samples, dtype=torch.float32),
                 "task": [str(Request.get("task") or "")] * Samples}
        for Slot in Self.Slots:
            Present = Slot == "camera1"
            Frame = Image if Present else torch.zeros_like(Image)
            Batch[f"observation.images.{Slot}"] = (Frame.float() / 255.0)[None].repeat(Samples, 1, 1, 1)
            Batch[f"observation.images.{Slot}_padding_mask"] = torch.tensor([Present] * Samples)
        Started = time.perf_counter()
        with Self.Lock, torch.no_grad(), torch.autocast(device_type="cuda", dtype=torch.bfloat16, enabled=Self.Autocast):
            Self.Model.reset()
            Ready = Self.Pre(Batch)
            Chunk = Self.Model.predict_action_chunk(Ready)
            Actions = Self.Post(Chunk.float()).float().cpu()
        if Self.Device == "cuda":
            torch.cuda.synchronize()
        InferMs = (time.perf_counter() - Started) * 1000
        ActionStd = Self.Stats["action"]["std"].clamp(min=1e-3)
        Spread = float((Actions[:, :Executed].std(dim=0) / ActionStd).mean()) if Samples > 1 else 0.0
        Confidence = max(0.0, min(1.0, 1.0 - Spread / (2.0 * Self.Spread95))) if Samples > 1 else None
        return {"ok": True, "actions": Actions[0].tolist(), "fps": 30, "confidence": Confidence, "spread": round(Spread, 4),
                "ood": {"state_z": round(StateZ, 2), "image": ImageWhy}, "infer_ms": round(InferMs, 1),
                "checkpoint_sha": Self.Sha, "samples": Samples}


def Serve(Loaded: Policy, Port: int) -> None:
    class Handler(BaseHTTPRequestHandler):
        def Reply(Self, Code: int, Body: dict) -> None:
            Data = json.dumps(Body).encode("utf-8")
            Self.send_response(Code)
            Self.send_header("Content-Type", "application/json")
            Self.send_header("Content-Length", str(len(Data)))
            Self.end_headers()
            Self.wfile.write(Data)

        def do_GET(Self):  # noqa: N802 (http.server's name)
            if Self.path == "/health":
                Self.Reply(200, Loaded.Health())
            else:
                Self.Reply(404, {"ok": False, "error": "unknown path"})

        def do_POST(Self):  # noqa: N802
            if Self.path != "/act":
                Self.Reply(404, {"ok": False, "error": "unknown path"})
                return
            Length = int(Self.headers.get("Content-Length") or 0)
            if Length <= 0 or Length > MaxBody:
                Self.Reply(400, {"ok": False, "error": "send one JSON request under 8 MB"})
                return
            try:
                Self.Reply(200, Loaded.Act(json.loads(Self.rfile.read(Length))))
            except (KeyError, ValueError, TypeError) as Exc:
                Self.Reply(400, {"ok": False, "error": f"{type(Exc).__name__}: {Exc}"})
            except Exception as Exc:  # the policy failed: the bridge hands back
                Self.Reply(500, {"ok": False, "error": f"{type(Exc).__name__}: {Exc}"})

        def log_message(Self, Format, *Args):  # quiet: one line per request is enough
            print(f"{time.strftime('%H:%M:%S')} {Self.command} {Self.path}", flush=True)

    Server = ThreadingHTTPServer(("127.0.0.1", Port), Handler)
    print(f"{Loaded.Kind} skill policy server on http://127.0.0.1:{Port} ({Loaded.Checkpoint}, sha {Loaded.Sha}"
          f"{'' if Loaded.Trained else ', NOT TRAINED: ' + Loaded.Note})", flush=True)
    Server.serve_forever()


def Main() -> int:
    Parser = argparse.ArgumentParser(description="The skill policy server (System 1 of Qwen + Skills).")
    Parser.add_argument("--checkpoint", required=True)
    Parser.add_argument("--policy", default="smolvla", choices=sorted(Policies), help="which skill policy the checkpoint is (smolvla, or pi05)")
    Parser.add_argument("--port", type=int, default=0, help="0: the policy's own (8766 for smolvla, 8767 for pi05)")
    Parser.add_argument("--device", default="cuda")
    Parser.add_argument("--num-steps", type=int, default=0, help="denoising steps (0: the checkpoint's 10; ScoreVla.py measures the trade)")
    Args = Parser.parse_args()
    Serve(Policy(Resolve(Args.checkpoint), Args.device, Args.num_steps or None, Args.policy), Args.port or Policies[Args.policy]["port"])
    return 0


if __name__ == "__main__":
    sys.exit(Main())
