"""Grounding replay for the Qwen4 fine-tunes: held-out recorded /locate captures (2026-12-04 from 15:00 UTC, the ones
base qwen4 answered live; BuildVisionMix.py trains on none of them) replayed through this checkout's locate_objects
(ReplayLocate: recorded depth, colour frame, arm pose, calibration; read only) with the given model, each scored against
the recording as EvalCompactInventory.py (compact-inventory branch) scores it: recorded objects on the arm's side of the
red line found again within 5 cm, the recorded task object kept (task_match), reply tokens and model time.

Its own reply cache (TrainingCache/eval/grounding/replies-<model>.json), keyed by model too: ReplayLocate's shared
cache is keyed by prompt and image only, so a second model would get the first one's replies.

  python EvalGroundingQwen4.py --model clancy-qwen4-vision --tag qwen4vision [--day 2026-12-04] [--from 15:00:00] [--every 1]
Needs OLLAMA_BASE_URL (the app's Ollama: http://127.0.0.1:11435). Run only while the app does not use the model.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import sys
import time
from pathlib import Path
from unittest.mock import patch

BackEnd = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BackEnd))
os.chdir(BackEnd)
import ReplayLocate as RL  # noqa: E402  (points the session record at TestArtifacts/ReplayLocate)
import object_locator as Locator  # noqa: E402
import RecordedCaptures as RC  # noqa: E402
from TestDeskGateGolden import ArmRaws  # noqa: E402

Out = BackEnd.parent / "TrainingCache" / "eval" / "grounding"
# src/lib/KeepOut.ts RedLine (as the compact-inventory branch's object_locator.KEEP_OUT_LINE holds it).
KeepOutLine = {"a": (11.7, 50.6), "b": (-11.0, 43.7), "robot": (-13.3, 0.0)}


def BeyondCm(X: float, Y: float) -> float:
    (Ax, Ay), (Bx, By), (Rx, Ry) = KeepOutLine["a"], KeepOutLine["b"], KeepOutLine["robot"]
    L = math.hypot(Bx - Ax, By - Ay)
    Nx, Ny = -(By - Ay) / L, (Bx - Ax) / L
    Side = lambda Px, Py: Nx * (Px - Ax) + Ny * (Py - Ay)
    return -Side(X, Y) if Side(Rx, Ry) > 0 else Side(X, Y)


class ModelReplies(RL.Replies):
    def __init__(Self, Model: str):
        Self.Path = Out / f"replies-{Model.replace(':', '_').replace('/', '_')}.json"
        Self.Offline = False
        Self.Saved = json.loads(Self.Path.read_text(encoding="utf-8")) if Self.Path.is_file() else {}
        Self.Live = Self.Cached = 0
        Self.Log = []
        Self.Model = Model

    def __call__(Self, Url, Payload=None, timeout=10):
        if Payload is None or not Url.endswith("/api/chat"):
            return RL.OriginalHttp(Url, Payload, timeout)
        Payload = {**Payload, "model": Self.Model}
        Images = [Image for Message in Payload["messages"] for Image in Message.get("images", [])]
        Key = hashlib.sha256((Self.Model + json.dumps([M["content"] for M in Payload["messages"]]) + "|".join(Images)).encode()).hexdigest()
        if Key in Self.Saved:
            Self.Cached += 1
            Reply = Self.Saved[Key]
        else:
            Started = time.time()
            Reply = RL.OriginalHttp(Url, Payload, timeout)
            Reply["replay_wall_ms"] = round((time.time() - Started) * 1000)
            Self.Saved[Key] = Reply
            Self.Path.parent.mkdir(parents=True, exist_ok=True)
            Self.Path.write_text(json.dumps(Self.Saved), encoding="utf-8")
            Self.Live += 1
        Self.Log.append({"prompt_tokens": Reply.get("prompt_eval_count"), "eval_tokens": Reply.get("eval_count"),
                         "wall_ms": Reply.get("replay_wall_ms"), "images": len(Images),
                         "content": (Reply.get("message") or {}).get("content")})
        return Reply


def SingleCalls(Day: str) -> dict[str, dict]:
    Calls = {}
    for Line in (RC.Day(Day) / "recording" / "grounding.jsonl").read_text(encoding="utf-8").splitlines():
        Record = json.loads(Line)
        Image = Record.get("image")
        if Record.get("kind") == "single_call" and isinstance(Image, dict) and Image.get("image_file"):
            Calls.setdefault(Image["image_file"], Record)
    return Calls


def Score(Old: dict, New: dict) -> dict:
    Pairs = RL.Compare(Old, New) if New.get("ok") and Old.get("ok") else []
    Near = {Item["label"]: BeyondCm(Item["x"], Item["y"]) <= 0 for Item in Old.get("objects") or []}
    Side = [Pair for Pair in Pairs if Near.get(Pair["old"])]
    Task = next((Pair for Pair in Pairs if Pair["old_task"]), None)
    Calls = New.get("replay_calls") or []
    return {"ok": bool(New.get("ok")), "arm_side": len(Side), "found": sum(1 for Pair in Side if Pair["new"]),
            "task_recorded": Task is not None, "task_kept": bool(Task and Task["new_task"]),
            "tokens": sum(Call.get("eval_tokens") or 0 for Call in Calls), "calls": len(Calls),
            "model_ms": (New.get("timing_ms") or {}).get("model"), "objects": len(New.get("objects") or []),
            "parse_errors": sum(1 for Call in Calls if Call.get("content") and isinstance(Locator._ParseRows(Call["content"], 1280, 720, True), dict))}


def Main():
    Parser = argparse.ArgumentParser()
    Parser.add_argument("--model", required=True)
    Parser.add_argument("--tag", required=True)
    Parser.add_argument("--day", default="2026-12-04")
    Parser.add_argument("--from", dest="start", default="15:00:00")
    Parser.add_argument("--every", type=int, default=1)
    Parser.add_argument("--recorded-model", default="qwen4:35b-a3b-q4_K_M", help="only captures this model answered live")
    Args = Parser.parse_args()
    Cache = ModelReplies(Args.model)
    Model = RL.Calibration(Args.day, None)
    Requests, Routes = ArmRaws(Args.day)
    Calls = SingleCalls(Args.day)
    Rows = [Row for Row in RL.Captures(Args.day) if Row["image_file"] in Calls and Row["time"][11:19] >= Args.start
            and Calls[Row["image_file"]].get("model") == Args.recorded_model][::Args.every]
    print(f"{len(Rows)} held-out captures on {Args.day} from {Args.start} UTC", flush=True)
    Results = []
    for Row in Rows:
        After = [Raw for Stamp, Raw in Requests if 0.0 <= Stamp - Row["t"] <= 90.0]
        Last = [Raw for Stamp, Raw in Routes if Stamp < Row["t"] - 0.5]
        Arm = RL.ArmPose(After[0] if After else (Last[-1] if Last else None), Model)
        with patch.object(Locator, "_pick_model", return_value=Args.model):
            try:
                New = RL.Replay(Row, Model, "single_call", Arm, Cache)
            except OSError as Exc:
                print(f"{Row['time']}  skipped: {Exc}")
                continue
        S = Score(Row["old"], New)
        Recorded = Calls[Row["image_file"]]
        Results.append({"time": Row["time"], "task": (Row["task"] or {}).get("phrase"), "recorded_tokens": Recorded.get("eval_count"), **S,
                        "labels": [Item.get("label") for Item in New.get("objects") or []]})
        print(f"{Row['time']} task={str((Row['task'] or {}).get('phrase'))[:16]:16s} arm side {S['found']}/{S['arm_side']} task "
              f"{S['task_kept']}/{S['task_recorded']} objects {S['objects']} tokens {S['tokens']} ({S['calls']} calls) model {S['model_ms']} ms", flush=True)
    N = len(Results)
    Sum = lambda Key: sum(R[Key] or 0 for R in Results)
    Summary = {"model": Args.model, "captures": N, "arm_side_found": Sum("found"), "arm_side_recorded": Sum("arm_side"),
               "task_kept": Sum("task_kept"), "task_recorded": Sum("task_recorded"), "objects_per_call": round(Sum("objects") / N, 2) if N else None,
               "reply_tokens_per_capture": round(Sum("tokens") / N, 1) if N else None, "model_calls": Sum("calls"),
               "model_ms_median": sorted(R["model_ms"] or 0 for R in Results)[N // 2] if N else None, "parse_errors": Sum("parse_errors"),
               "not_ok": sum(1 for R in Results if not R["ok"])}
    print(json.dumps(Summary, indent=1))
    Out.mkdir(parents=True, exist_ok=True)
    (Out / f"grounding-{Args.tag}.json").write_text(json.dumps({"summary": Summary, "items": Results}, indent=1), encoding="utf-8")


if __name__ == "__main__":
    Main()
