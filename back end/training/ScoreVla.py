"""Scores a SmolVLA checkpoint offline on held-out data (no robot, no bridge): the open datasets' held-out episodes
(TrainSmolVla.EpisodeHeldOut) and Clancy's held-out days (ClancyToLeRobot.py, ClancyData.Split). Runs in venv-vla.

Per dataset, on frames spread over the held-out episodes:
- action error: mean absolute error over the actions that would run (SkillPolicy.ExecuteActions, 24 of the 50) in
  LeRobot units, per joint, and against standing still (the state repeated: the trivial baseline);
- a success proxy: where the recorded chunk opens or shuts the jaws (by 15 units or more), whether the predicted one
  does the same way;
- the gate: the share of predicted chunks whose every step stays under SkillPolicy.MaxStepRaw (5.3 degrees through
  SkillUnits.json), the first from the present state included;
- the samples' spread (confidence): its 50th and 95th percentiles, written as calibration.json beside the checkpoint
  (--calibrate), which SkillPolicyServer.py reads;
- with every camera the dataset has, and with the scene camera alone (Clancy's case).
Then the latency of one chunk (1 and 3 samples) and the peak GPU memory.

  <venv-vla>\\python.exe ScoreVla.py --checkpoint <run folder | pretrained_model> [--per-dataset 160] [--calibrate]
  <venv-vla>\\python.exe ScoreVla.py --checkpoint <smolvla_base folder> --label base     the starting point, same data
"""
from __future__ import annotations

import argparse
import json
import math
import os
import random
import sys
import time
from pathlib import Path

os.environ.setdefault("HF_HUB_OFFLINE", "1")
os.environ.setdefault("TRANSFORMERS_OFFLINE", "1")
Here = Path(__file__).resolve().parent
sys.path.insert(0, str(Here))
sys.path.insert(0, str(Here.parent))

import TrainSmolVla as Train  # noqa: E402

Executed = 24
MaxStepDeg = 60 * 360 / 4096       # SkillPolicy.MaxStepRaw
FirstStepDeg = 228 * 360 / 4096    # SkillPolicy.FirstStepRaw
TravelDeg = 400 * 360 / 4096       # SkillPolicy.MaxChunkTravelRaw (a longer chunk is cut, not refused)
SmoothWidth = 5                    # SkillPolicy.SmoothActions: the bridge smooths a chunk before it gates it


def Smooth(Actions, Width=SmoothWidth):
    """SkillPolicy.SmoothChunk (kept here so this script needs no bridge code)."""
    import numpy as np
    Actions = np.asarray(Actions, dtype=float)
    if Width <= 1 or len(Actions) < 2:
        return Actions
    Half = Width // 2
    Padded = np.concatenate([np.repeat(Actions[:1], Half, 0), Actions, np.repeat(Actions[-1:], Half, 0)])
    Kernel = np.ones(2 * Half + 1) / (2 * Half + 1)
    return np.stack([np.convolve(Padded[:, Joint], Kernel, mode="valid") for Joint in range(Actions.shape[1])], 1)


def GateKept(State, Chunk, PerDeg) -> int:
    """SkillPolicy's step rules in degrees: how many of the chunk's actions would run once Truncate cuts it before the
    travel limit or a later jump (0: CheckChunk refuses its first step)."""
    import numpy as np
    Steps = np.abs(np.diff(np.vstack([State[None, :5], Chunk[:, :5]]), axis=0)) / PerDeg
    if Steps[0].max() > FirstStepDeg:
        return 0
    Travel = np.cumsum(Steps, axis=0).max(axis=1)
    Kept = len(Steps)
    Over = np.nonzero((Travel[1:] > TravelDeg) | (Steps[1:].max(axis=1) > MaxStepDeg))[0]
    if len(Over):
        Kept = int(Over[0]) + 1
    return Kept


def GatePasses(State, Chunk, PerDeg) -> bool:
    return GateKept(State, Chunk, PerDeg) > 0
GripperEvent = 15.0


def Resolve(Checkpoint: str) -> Path:
    Path_ = Path(Checkpoint)
    if (Path_ / "LAST.txt").exists():
        Path_ = Path((Path_ / "LAST.txt").read_text(encoding="utf-8").strip())
    if (Path_ / "pretrained_model").is_dir():
        Path_ = Path_ / "pretrained_model"
    return Path_


def Main() -> int:
    import numpy as np
    import torch
    Parser = argparse.ArgumentParser()
    Parser.add_argument("--checkpoint", required=True)
    Parser.add_argument("--label", default="")
    Parser.add_argument("--per-dataset", type=int, default=160)
    Parser.add_argument("--batch", type=int, default=8)
    Parser.add_argument("--samples", type=int, default=3)
    Parser.add_argument("--only", nargs="*", default=None)
    Parser.add_argument("--calibrate", action="store_true")
    Parser.add_argument("--vram-gb", type=float, default=0.0)
    Parser.add_argument("--num-steps", type=int, default=0, help="denoising steps at inference (0: the checkpoint's, 10)")
    Parser.add_argument("--out", default="")
    Args = Parser.parse_args()
    Device = "cuda" if torch.cuda.is_available() else "cpu"
    if Args.vram_gb and Device == "cuda":
        torch.cuda.set_per_process_memory_fraction(min(1.0, Args.vram_gb / (torch.cuda.get_device_properties(0).total_memory / 1024 ** 3)))
    Checkpoint = Resolve(Args.checkpoint)
    Label = Args.label or Checkpoint.parent.name
    Units = json.loads((Here.parent / "SkillUnits.json").read_text(encoding="utf-8"))["joints"]
    PerDeg = np.array([Units[Joint]["units_per_deg"] for Joint in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")])
    Held = Train.Sources("test", False, Args.only, print)
    # The training mix's statistics: a checkpoint carries them; the base gets the same ones (fair comparison).
    if (Checkpoint / "clancy_stats.json").exists():
        Stats = None
    else:
        Stats = Train.CombinedStats([Train.Vla / "datasets" / Each.Name for Each in Held if Each.Name != "clancy__routes"])
    Policy, Pre, Post, Stats = Train.LoadPolicy(Checkpoint, Device, Stats, Args.num_steps or None)
    Report_NumSteps = int(Policy.config.num_steps)
    Policy.eval()
    ActionStd = Stats["action"]["std"].clamp(min=1e-3).numpy()
    torch.cuda.reset_peak_memory_stats() if Device == "cuda" else None
    Report = {"label": Label, "checkpoint": str(Checkpoint), "time": time.strftime("%Y-%m-%dT%H:%M:%S"), "num_steps": Report_NumSteps,
              "datasets": {}}
    Spreads = []
    Rng = random.Random(7)

    def Predict(Items: list[dict], SceneOnly: bool) -> np.ndarray:
        Batch = {}
        Keys = [Key for Key in Items[0] if Key not in ("task", "source")]
        for Key in Keys:
            Batch[Key] = torch.stack([Item[Key] for Item in Items]).repeat_interleave(Args.samples, 0)
        Batch["task"] = [Item["task"] for Item in Items for _ in range(Args.samples)]
        if SceneOnly:
            for Slot in ("camera2", "camera3"):
                Batch[f"observation.images.{Slot}_padding_mask"][:] = False
                Batch[f"observation.images.{Slot}"].zero_()
        Batch = Train.ToDevice(Batch, Device)
        for Key in ("action", "action_is_pad"):
            Batch.pop(Key, None)
        with torch.no_grad(), torch.autocast(device_type="cuda", dtype=torch.bfloat16, enabled=Device == "cuda"):
            Policy.reset()
            Chunk = Policy.predict_action_chunk(Pre(Batch))
            Actions = Post(Chunk.float()).float().cpu().numpy()
        return Actions.reshape(len(Items), Args.samples, *Actions.shape[1:])

    for Source in Held:
        Picked = sorted(Rng.sample(range(len(Source)), min(Args.per_dataset, len(Source))))
        Modes = ["scene_only"] + (["all_cameras"] if any(Slot in Source.Map for Slot in ("camera2", "camera3")) else [])
        Entry = {"frames": len(Picked), "episodes": len(Source.Episodes), "cameras": Source.Map}
        for Mode in Modes:
            Errors, Still, Events, Passed, TruthPassed, Total, KeptActions, SmoothErrors = [], [], [0, 0], 0, 0, 0, [], []
            for Start in range(0, len(Picked), Args.batch):
                Items = [Source[Index] for Index in Picked[Start:Start + Args.batch]]
                Predicted = Predict(Items, Mode == "scene_only")
                for Item, Samples in zip(Items, Predicted):
                    Truth = Item["action"].numpy()[:Executed]
                    Valid = ~Item["action_is_pad"].numpy()[:Executed]
                    if Valid.sum() < 2:
                        continue
                    State = Item["observation.state"].numpy()
                    Guess = Samples[0][:Executed]
                    Errors.append(np.abs(Guess - Truth)[Valid].mean(0))
                    SmoothErrors.append(np.abs(Smooth(Samples[0])[:Executed] - Truth)[Valid].mean(0))
                    Still.append(np.abs(State[None] - Truth)[Valid].mean(0))
                    if Args.samples > 1:
                        Spread = float((Samples[:, :Executed].std(0) / ActionStd).mean())
                        if Mode == "scene_only":
                            Spreads.append(Spread)
                    Change = Truth[Valid][-1, 5] - Truth[0, 5]
                    if abs(Change) >= GripperEvent:
                        Events[1] += 1
                        Events[0] += int(np.sign(Guess[Valid][-1, 5] - Guess[0, 5]) == np.sign(Change) and abs(Guess[Valid][-1, 5] - Guess[0, 5]) >= GripperEvent / 2)
                    Kept = GateKept(State, Smooth(Samples[0])[:Executed], PerDeg)   # as the bridge gates it
                    Passed += int(Kept > 0)
                    KeptActions.append(Kept)
                    # The same rules on the recorded chunk: how often the data itself would pass the gate.
                    TruthPassed += int(GatePasses(State, Truth[Valid], PerDeg))
                    Total += 1
            Errors, Still = np.array(Errors), np.array(Still)
            Entry[Mode] = {"mae_units": round(float(Errors.mean()), 3), "mae_by_joint": [round(float(V), 2) for V in Errors.mean(0)],
                           "mae_units_smoothed": round(float(np.mean(SmoothErrors)), 3) if SmoothErrors else None,
                           "standing_still_mae": round(float(Still.mean()), 3),
                           "beats_standing_still": bool(Errors.mean() < Still.mean()),
                           "gripper_events": Events[1], "gripper_event_accuracy": round(Events[0] / Events[1], 3) if Events[1] else None,
                           "gate_step_pass": round(Passed / max(1, Total), 3),
                           "gate_kept_actions_mean": round(float(np.mean(KeptActions)), 1) if KeptActions else None,
                           "recorded_gate_step_pass": round(TruthPassed / max(1, Total), 3), "chunks": Total}
            print(f"{Label} {Source.Name} {Mode}: {Entry[Mode]}", flush=True)
        Report["datasets"][Source.Name] = Entry
    if Spreads:
        Report["spread_p50"] = round(float(np.percentile(Spreads, 50)), 4)
        Report["spread_p95"] = round(float(np.percentile(Spreads, 95)), 4)
    # Latency: one chunk, as the server runs it, on the first held-out frame.
    Item = Held[0][0]
    for Samples in (1, 3):
        Times = []
        Saved = Args.samples
        Args.samples = Samples
        for Try in range(12):
            if Device == "cuda":
                torch.cuda.synchronize()
            Started = time.perf_counter()
            Predict([Item], True)
            if Device == "cuda":
                torch.cuda.synchronize()
            Times.append((time.perf_counter() - Started) * 1000)
        Args.samples = Saved
        Report[f"latency_ms_{Samples}_samples"] = {"p50": round(float(np.percentile(Times[2:], 50)), 1), "p90": round(float(np.percentile(Times[2:], 90)), 1)}
    Report["peak_vram_gb"] = round(torch.cuda.max_memory_allocated() / 1024 ** 3, 2) if Device == "cuda" else None
    Scene = [Entry["scene_only"]["mae_units"] for Name, Entry in Report["datasets"].items() if Name != "clancy__routes"]
    Report["open_scene_only_mae"] = round(float(np.mean(Scene)), 3) if Scene else None
    print(json.dumps({Key: Value for Key, Value in Report.items() if Key != "datasets"}, indent=1), flush=True)
    Out = Path(Args.out) if Args.out else Train.Vla / "scores" / f"{Label}-{time.strftime('%H%M%S')}.json"
    Out.parent.mkdir(parents=True, exist_ok=True)
    Out.write_text(json.dumps(Report, indent=1), encoding="utf-8")
    print("report", Out)
    if Args.calibrate and "spread_p95" in Report:
        (Checkpoint / "calibration.json").write_text(json.dumps({"spread_p50": Report["spread_p50"], "spread_p95": Report["spread_p95"],
                                                                 "from": str(Out)}, indent=1), encoding="utf-8")
        print("calibration", Checkpoint / "calibration.json")
    return 0


if __name__ == "__main__":
    sys.exit(Main())
