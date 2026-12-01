"""How fast Clancy decides, offline: the Base Qwen loop as the session record measured it, against the Qwen + Skills
loop (SkillRunner.py) measured here on recorded frames. Nothing moves: the arm is a fake-bus controller (TestSafety's),
the policy is the running SkillPolicyServer.py (--server) or the latency a ScoreVla.py report measured (--score).

Base (from captures\\<day>\\recording, read only): each step is the router (nimble, /v1/systemone), the object
measurement and one Qwen call (/api/chat), then the planner's route (route_timing plan_s); and from a typed prompt to
the arm's first route.
Skills: System 2 is one Qwen call per subtask (the same /api/chat figures: SkillPlanner asks the same model, one image,
a short JSON reply). System 1, per chunk: the policy's inference (3 samples), the gate (SkillPolicy.CheckChunk with
the workspace box) and the bridge's certification of the chunk's waypoint route (PlanWaypointRoute), on Clancy's
recorded frames and states.

  python MeasureSkillLatency.py [--server http://127.0.0.1:8766] [--score <ScoreVla report.json>] [--captures <folder>]
"""
from __future__ import annotations

import argparse
import base64
import glob
import json
import os
import statistics
import sys
import time
from pathlib import Path

Here = Path(__file__).resolve().parent
sys.path.insert(0, str(Here.parent))
os.environ.setdefault("SO101_DEPTH_CAMERA", "0")
os.environ.setdefault("SO101_RECORDER", "0")


def Percentiles(Values: list[float]) -> dict:
    if not Values:
        return {"n": 0}
    Values = sorted(Values)
    At = lambda Share: Values[min(len(Values) - 1, int(Share * len(Values)))]
    return {"n": len(Values), "p50": round(At(0.5), 1), "p90": round(At(0.9), 1), "mean": round(statistics.mean(Values), 1)}


def Rows(Path_: str):
    for Line in open(Path_, encoding="utf-8"):
        try:
            yield json.loads(Line)
        except ValueError:
            continue


def Base(Captures: Path) -> dict:
    Chat, Router, Plan, FirstMotion = [], [], [], []
    for Day in sorted(Captures.glob("*/recording")):
        Prompts, Starts = [], []
        if (Day / "ai.jsonl").exists():
            for Row in Rows(str(Day / "ai.jsonl")):
                if Row.get("kind") == "model" and isinstance(Row.get("duration_ms"), (int, float)):
                    Model = (Row.get("request") or {}).get("model")
                    if Row.get("path") == "/api/chat" and Model == "qwen3.8:27b":
                        Chat.append(Row["duration_ms"])
                    elif Row.get("path") == "/v1/systemone":
                        Router.append(Row["duration_ms"])
                elif Row.get("type") == "prompt" and isinstance(Row.get("t"), (int, float)):
                    Prompts.append(Row["t"])
        if (Day / "route_timing.jsonl").exists():
            for Row in Rows(str(Day / "route_timing.jsonl")):
                if isinstance(Row.get("plan_s"), (int, float)):
                    Plan.append(Row["plan_s"] * 1000)
                if isinstance(Row.get("t"), (int, float)) and isinstance(Row.get("run_s"), (int, float)):
                    Starts.append(Row["t"] - Row["run_s"])
        Starts.sort()
        for Prompt in Prompts:
            Next = next((Start for Start in Starts if Prompt < Start < Prompt + 180), None)
            if Next is not None:
                FirstMotion.append((Next - Prompt) * 1000)
    return {"qwen_chat_ms": Percentiles(Chat), "router_ms": Percentiles(Router), "route_plan_ms": Percentiles(Plan),
            "prompt_to_first_route_ms": Percentiles(FirstMotion)}


def Skills(Captures: Path, Server: str | None, Score: dict | None, Chunks: int) -> dict:
    import numpy as np

    import SkillPolicy
    import SkillRunner
    from TestSafety import MakeController
    Arm, Bus = MakeController()
    Workspace = SkillPolicy.LoadWorkspace()
    Frames = sorted(glob.glob(str(Captures / "*" / "recording" / "images" / "*.jpg")))[-Chunks:]
    Infer, Round, Gate, Certify, Refused = [], [], [], [], []
    Policy = SkillPolicy.PolicyServer(Url=Server) if Server else None
    for Number in range(Chunks):
        Present = {Joint: int(Servo.present_raw) for Joint, Servo in Arm.servos.items()}
        if Policy is not None:
            Skill = SkillPolicy.VlaSkill("pick", "", "Pick up the {object}.", Policy)
            Skill.Arm, Skill.ArmName = Arm, "right"
            Jpeg = open(Frames[Number % len(Frames)], "rb").read() if Frames else b""
            Started = time.perf_counter()
            Proposal = Skill.Propose(SkillPolicy.Observation(None, None, {"right": Present}, "pick up the cup", time.time(), Jpeg=Jpeg,
                                                             Target={"phrase": "cup"}, FrameTime=time.time()))
            Round.append((time.perf_counter() - Started) * 1000)
            Infer.append(float(Proposal.Extra.get("infer_ms") or 0))
        else:
            # A made-up chunk the size the policy sends (24 goals): the gate's and the certification's cost do not
            # depend on what the policy says, only on the goals' count and the route.
            Proposal = SkillPolicy.SkillProposal("pick", "right", [{**Present, "wrist_flex": Present["wrist_flex"] + 2 * Step}
                                                                   for Step in range(1, 25)], Hz=30.0, Confidence=0.9)
        Started = time.perf_counter()
        Problems = SkillPolicy.CheckChunk(Proposal, Arm, Workspace)
        Gate.append((time.perf_counter() - Started) * 1000)
        Refused.append(bool(Problems))
        Goals = SkillRunner.Thin([{Joint: Goal[Joint] for Joint in SkillPolicy.ArmJoints} for Goal in Proposal.Goals], Arm) if not Problems else \
            SkillRunner.Thin([{**{J: Present[J] for J in SkillPolicy.ArmJoints}, "wrist_flex": Present["wrist_flex"] + 2 * Step} for Step in range(1, 25)], Arm)
        Started = time.perf_counter()
        with Arm.lock:
            Snapshot = Arm.PlanningSnapshot()
        try:
            Snapshot.PlanWaypointRoute(Goals)
        except ValueError:
            pass
        Certify.append((time.perf_counter() - Started) * 1000)
    Out = {"gate_ms": Percentiles(Gate), "certify_ms": Percentiles(Certify), "chunks": Chunks}
    if Policy is not None:
        Out["policy_infer_ms"] = Percentiles(Infer)
        Out["policy_round_trip_ms"] = Percentiles(Round)
        Out["refused_share_at_home"] = round(sum(Refused) / len(Refused), 3)
    elif Score:
        Out["policy_infer_ms"] = {"p50": Score.get("latency_ms_3_samples", {}).get("p50"), "from": "ScoreVla report"}
    return Out


def Main() -> int:
    Parser = argparse.ArgumentParser()
    Parser.add_argument("--captures", default=str(next((Parent for Parent in Here.parents if (Parent / "back end" / "captures").is_dir()),
                                                        Here.parents[1]) / "back end" / "captures"))
    Parser.add_argument("--server", default="")
    Parser.add_argument("--score", default="")
    Parser.add_argument("--chunks", type=int, default=20)
    Parser.add_argument("--out", default="")
    Args = Parser.parse_args()
    Captures = Path(Args.captures)
    Score = json.loads(Path(Args.score).read_text(encoding="utf-8")) if Args.score else None
    Report = {"time": time.strftime("%Y-%m-%dT%H:%M:%S"), "base": Base(Captures),
              "skills": Skills(Captures, Args.server or None, Score, Args.chunks)}
    B, S = Report["base"], Report["skills"]
    Chat = B["qwen_chat_ms"].get("p50") or 0
    Router = B["router_ms"].get("p50") or 0
    Plan = B["route_plan_ms"].get("p50") or 0
    Policy = (S.get("policy_infer_ms") or {}).get("p50") or 0
    Report["summary"] = {
        "base_decision_ms_p50": round(Router + Chat + Plan),
        "skills_subtask_decision_ms_p50": round(Chat),
        "skills_chunk_decision_ms_p50": round(Policy + S["gate_ms"]["p50"] + S["certify_ms"]["p50"]),
        "note": ("Base: router + one Qwen call + the planner's route per step (the object measurement on top). Skills: one Qwen "
                 "call per subtask, then per chunk the policy (3 samples) + the gate + the route certification; the route "
                 "itself then runs at the skill speed cap in both."),
    }
    print(json.dumps(Report, indent=1))
    Out = Path(Args.out) if Args.out else next((Parent / "TrainingCache" / "vla" for Parent in Here.parents
                                                if (Parent / "TrainingCache" / "vla").is_dir()), Here) / "latency.json"
    Out.write_text(json.dumps(Report, indent=1), encoding="utf-8")
    print("wrote", Out)
    return 0


if __name__ == "__main__":
    sys.exit(Main())
