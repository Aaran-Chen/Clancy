"""Base Qwen against Qwen + Spatial on what Clancy recorded, with no person scoring anything (training/README.md, step 5).

Two parts, both from the session record (captures/<day>/recording) and the training-data episodes:
  tasks     every AI task by the framework it ran on (old recordings are all Base): how many, pick success (the
            automatic label: strong = the app finished the grasp, holding it), failures, retries per task (failed
            grasp attempts), model calls per task, minutes per task
  pointing  on the FIXED test set (ClancyData: the held-out days' task objects the locator measured in depth):
            how often a pointer's point lies on the object (inside its box), and how far it is from the object's
            centre in cm, both points lifted with the recorded depth. Sources:
              base        the locator itself: the reference the labels come from, so it is reported by how often it
                          found the task object at all (task match rate), not scored against itself
              recorded    Qwen + Spatial's own calls (spatial.jsonl) on test-set captures, as they ran
              replay      --replay MODEL runs a pointing model now on every test-set capture through Ollama (the
                          live app's Ollama: it loads that model, so not while Clancy is working)
  python EvalPointing.py [--captures <folder>] [--replay <ollama model>] [--limit N] [--out <file>]
Prints a table and writes the report (default back end/datasets/eval/eval-<time>.json, git-ignored).
"""

from __future__ import annotations

import argparse
import base64
import collections
import json
import statistics
import sys
import time
from pathlib import Path
from typing import Any, Callable

import ClancyData

import SpatialGrounding  # noqa: E402

TaskTiers = ("verified_success", "task_match_depth")


def TaskReport(Root: Path) -> dict[str, Any]:
    Groups: dict[str, list[ClancyData.Task]] = collections.defaultdict(list)
    for Day in sorted(Path(Root).glob("20??-??-??")):
        for Item in ClancyData.Tasks(Day):
            Groups[Item.Framework].append(Item)
    Out = {}
    for Framework, Items in sorted(Groups.items()):
        Labels = collections.Counter(Item.Outcome.get("label") for Item in Items)
        Strong = sum(1 for Item in Items if Item.Outcome.get("label") == "success" and Item.Outcome.get("strength") == "strong")
        Settled = Labels["success"] + Labels["failure"]
        Out[Framework] = {"tasks": len(Items), "labels": dict(Labels), "success_strong": Strong,
                          "success_rate_of_settled": round(Labels["success"] / Settled, 3) if Settled else None,
                          "strong_success_rate": round(Strong / len(Items), 3) if Items else None,
                          "retries_per_task": round(statistics.mean(Item.Retries for Item in Items), 3) if Items else None,
                          "model_calls_per_task": round(statistics.mean(Item.ModelCalls for Item in Items), 3) if Items else None,
                          "minutes_per_task": round(statistics.mean(max(0.0, Item.End - Item.Start) for Item in Items) / 60, 2) if Items else None,
                          "failure_kinds": dict(collections.Counter(Kind for Item in Items for Kind in Item.Outcome.get("failure_kinds") or []))}
    return Out


def _Score(Example: ClancyData.Example, Grid: list[float] | None, Intrinsics: dict[str, Any] | None) -> dict[str, Any]:
    if Grid is None:
        return {"found": False}
    Box = Example.Box or [0, 0, 0, 0]
    Hit = Box[0] * 1000 <= Grid[0] <= Box[2] * 1000 and Box[1] * 1000 <= Grid[1] <= Box[3] * 1000
    Got = ClancyData.Lift(Example.DepthFile, Grid, Example.Mirrored, Intrinsics)
    Want = ClancyData.Lift(Example.DepthFile, Example.Point, Example.Mirrored, Intrinsics)
    Error = round(sum((A - B) ** 2 for A, B in zip(Got, Want)) ** 0.5, 2) if Got and Want else None
    return {"found": True, "hit": Hit, "error_cm": Error}


def _Summary(Scores: list[dict[str, Any]]) -> dict[str, Any]:
    Found = [Score for Score in Scores if Score.get("found")]
    Errors = [Score["error_cm"] for Score in Found if Score.get("error_cm") is not None]
    Latency = [Score["ms"] for Score in Scores if Score.get("ms") is not None]
    return {"examples": len(Scores), "found_rate": round(len(Found) / len(Scores), 3) if Scores else None,
            "hit_rate": round(sum(1 for Score in Found if Score["hit"]) / len(Scores), 3) if Scores else None,
            "error_cm_median": round(statistics.median(Errors), 2) if Errors else None,
            "error_cm_mean": round(statistics.mean(Errors), 2) if Errors else None,
            "valid_json_rate": round(sum(1 for Score in Scores if not Score.get("invalid")) / len(Scores), 3) if Scores else None,
            "seconds_median": round(statistics.median(Latency) / 1000, 2) if Latency else None}


def Recorded(Root: Path, Examples: list[ClancyData.Example]) -> list[dict[str, Any]]:
    """Qwen + Spatial's own calls on test-set captures (spatial.jsonl, matched by day and depth frame)."""
    Wanted = {(Example.Day, Example.DepthSeq): Example for Example in Examples if Example.DepthSeq is not None}
    Scores = []
    Intrinsics = ClancyData.Intrinsics(Root)
    for Day in sorted({Example.Day for Example in Examples}):
        for Record in ClancyData.ReadJsonl(Path(Root) / Day / "recording" / "spatial.jsonl"):
            Example = Wanted.get((Day, Record.get("depth_seq")))
            if Example is None:
                continue
            Result = Record.get("result") or {}
            Target = Result.get("target") if Result.get("ok") else None
            Score = _Score(Example, Target["grid"] if Target else None, Intrinsics)
            Scores.append({**Score, "id": Example.Id, "invalid": Result.get("error_code") == "unreadable_reply", "ms": Result.get("duration_ms")})
    return Scores


def Replay(Model: str, Examples: list[ClancyData.Example], Root: Path,
           Chat: Callable[[str, str, str], tuple[str, dict[str, Any]]] = SpatialGrounding.OllamaChat, Say=print) -> list[dict[str, Any]]:
    """The pointing model run now on each test-set capture, as the stage would ask it."""
    Intrinsics = ClancyData.Intrinsics(Root)
    Scores = []
    for Number, Example in enumerate(Examples):
        Image = "data:image/jpeg;base64," + base64.b64encode(Path(Example.Image).read_bytes()).decode()
        Started = time.time()
        try:
            Content, _ = Chat(Model, SpatialGrounding.Prompt(Example.Phrase), Image)
            Parsed = SpatialGrounding.ParseReply(Content)
            Score = _Score(Example, Parsed["target"]["grid"] if Parsed["target"] else None, Intrinsics)
        except SpatialGrounding.ReplyError:
            Score = {"found": False, "invalid": True}
        except Exception as Exc:  # a model that is not there, a timeout: counted, and the run goes on
            Score = {"found": False, "error": f"{type(Exc).__name__}: {Exc}"}
        Score.update(id=Example.Id, ms=round((time.time() - Started) * 1000))
        Scores.append(Score)
        Say(f"{Number + 1}/{len(Examples)} {Example.Phrase}: {Score}")
    return Scores


def Evaluate(Root: Path | None = None, ReplayModel: str | None = None, Limit: int | None = None,
             Chat: Callable[[str, str, str], tuple[str, dict[str, Any]]] = SpatialGrounding.OllamaChat, Say=print,
             Tiers: tuple[str, ...] = TaskTiers) -> dict[str, Any]:
    """Tiers: which test examples the replay asks (default the task objects; add "self_label" for every other object
    the locator measured on the test days, a larger but weaker set)."""
    Root = Path(Root) if Root else ClancyData.CapturesRoot()
    Everything = ClancyData.Collect(Root, ClancyData.Tiers)
    Test = [Example for Example in Everything if Example.Split == "test" and Example.Tier in Tiers]
    Asked = [Example for Example in Everything if Example.Split == "test" and Example.Tier in (*TaskTiers, "absent_by_locator")]
    Test = Test[:Limit] if Limit else Test
    Report: dict[str, Any] = {
        "made": time.strftime("%Y-%m-%dT%H:%M:%S"), "captures": str(Root),
        "test_set": {"days": sorted({Example.Day for Example in Test}), "examples": len(Test),
                     "by_tier": dict(collections.Counter(Example.Tier for Example in Test))},
        "tasks": TaskReport(Root),
        "pointing": {"base": {"task_checkins": len(Asked), "task_match_rate": round(sum(1 for Example in Asked if Example.Tier in TaskTiers) / len(Asked), 3) if Asked else None,
                              "note": "the locator is the reference the test labels come from: scored by how often it found the task object, not against itself"}},
    }
    RecordedScores = Recorded(Root, Test)
    Report["pointing"]["spatial_recorded"] = _Summary(RecordedScores) if RecordedScores else {"examples": 0, "note": "no Qwen + Spatial calls on the test set's captures yet"}
    if ReplayModel:
        Scores = Replay(ReplayModel, Test, Root, Chat, Say)
        Report["pointing"][f"replay:{ReplayModel}"] = _Summary(Scores)
        if len(set(Tiers)) > 1:
            TierOf = {Example.Id: Example.Tier for Example in Test}
            for Tier in sorted({TierOf[Score["id"]] for Score in Scores}):
                Report["pointing"][f"replay:{ReplayModel}:{Tier}"] = _Summary([Score for Score in Scores if TierOf[Score["id"]] == Tier])
    return Report


def Table(Report: dict[str, Any]) -> str:
    Lines = ["| framework | tasks | strong successes | success of settled | retries / task | model calls / task | min / task |", "|---|---|---|---|---|---|---|"]
    for Framework, Value in Report["tasks"].items():
        Lines.append(f"| {Framework} | {Value['tasks']} | {Value['success_strong']} | {Value['success_rate_of_settled']} | {Value['retries_per_task']} | "
                     f"{Value['model_calls_per_task']} | {Value['minutes_per_task']} |")
    Lines += ["", "| pointer (test set) | examples | found | on object | error cm (median) | valid JSON | s / call |", "|---|---|---|---|---|---|---|"]
    for Name, Value in Report["pointing"].items():
        if Name == "base":
            Lines.append(f"| base (locator) | {Value['task_checkins']} check-ins | task match {Value['task_match_rate']} | reference | reference | - | - |")
        elif Value.get("examples"):
            Lines.append(f"| {Name} | {Value['examples']} | {Value['found_rate']} | {Value['hit_rate']} | {Value['error_cm_median']} | {Value['valid_json_rate']} | {Value['seconds_median']} |")
        else:
            Lines.append(f"| {Name} | 0 | {Value.get('note', '')} | | | | |")
    return "\n".join(Lines)


def Main(Arguments: list[str] | None = None) -> int:
    Parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    Parser.add_argument("--captures", type=Path, default=None)
    Parser.add_argument("--replay", default=None, help="an Ollama model to run on the test set now (loads it)")
    Parser.add_argument("--limit", type=int, default=None)
    Parser.add_argument("--out", type=Path, default=None)
    Parser.add_argument("--tiers", default=",".join(TaskTiers), help="test tiers the replay asks; add self_label for the larger set")
    Args = Parser.parse_args(Arguments)
    Report = Evaluate(Args.captures, Args.replay, Args.limit, Tiers=tuple(Tier for Tier in Args.tiers.split(",") if Tier in ClancyData.Tiers))
    Out = Args.out or ClancyData.OutputRoot() / "eval" / f"eval-{time.strftime('%Y%m%d-%H%M%S')}.json"
    Out.parent.mkdir(parents=True, exist_ok=True)
    Out.write_text(json.dumps(Report, indent=2), encoding="utf-8")
    print(Table(Report))
    print(f"\nTest set: {Report['test_set']}\nReport: {Out}")
    return 0


if __name__ == "__main__":
    sys.exit(Main())
