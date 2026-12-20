"""Round 2's new held-out sets on one Ollama model, through the comparison's harness (TrainingCache/eval/compare-2026-12-03
RunSets.Chat: the pointing stage's request, JSON mode, think off, temperature 0, the live-task guard before every
call). The four round-1 sets are RunSets.py's own job; this adds every r2-data/rows/<source>/test.jsonl.

Each set is sampled to at most --per-set rows (seed 0, the same rows for every model). Scorers: SpatialQa.Score for
Clancy's spatial questions, MotionQa.Score for motion and LeRobot questions, TrashRows.Score, AskRows.Score, and
Round2Rows.Score for the open sets (letters, yes/no, numbers, points in masks or within 50 of 1000).

  python EvalRound2.py --model clancy-spatial-r2:27b --tag r2 [--per-set 100] [--sets a,b]
  python EvalRound2.py table --tags base,r1,r2       the table over the saved results
"""

from __future__ import annotations

import argparse
import base64
import json
import random
import sys
import time
from pathlib import Path
from typing import Any, Callable

import ClancyData
import AskRows
import MotionQa
import Round2Rows
import SpatialQa
import TrashRows

Cache = Path(__file__).resolve().parents[2] / "TrainingCache"
Rows2 = Cache / "r2-data" / "rows"
OutDir = Cache / "eval" / "round2"
Harness = Cache / "eval" / "compare-2026-12-03"
Scorers: dict[str, Callable[[str | None, dict[str, Any]], dict[str, Any]]] = {
    "clancy-spatial": SpatialQa.Score, "clancy-motion-new": MotionQa.Score, "lerobot-qa": MotionQa.Score,
    "clancy-trash": TrashRows.Score, "clancy-trash-v2": TrashRows.Score, "clancy-asks": AskRows.Score}
Sets = ["clancy-trash", "clancy-trash-v2", "clancy-asks", "clancy-spatial", "clancy-motion-new", "lerobot-qa", "refspatial-sim", "refspatial-2d", "sat", "robo2vlm",
        "roboafford", "spatialvlm-qa", "trashnet", "robospatial-home", "qspatial", "where2place", "refspatial-bench", "roboafford-eval"]


def Pick(Name: str, PerSet: int) -> list[dict[str, Any]]:
    Rows = list(ClancyData.ReadJsonl(Rows2 / Name / "test.jsonl"))
    if Name == "clancy-spatial":   # round 1's test days are RunSets' own spatial set: keep this one to the new test day
        Rows = [Row for Row in Rows if str(Row.get("day", "")) not in ("2026-10-25", "2026-10-30", "2026-11-14")] or Rows
    random.Random(f"0-{Name}").shuffle(Rows)
    return Rows[:PerSet]


def Run(Model: str, Tag: str, PerSet: int, Only: list[str] | None) -> dict[str, Any]:
    sys.path.insert(0, str(Harness))
    import RunSets  # the comparison's request and guard
    OutDir.mkdir(parents=True, exist_ok=True)
    Summary: dict[str, Any] = {}
    for Name in Sets:
        if Only and Name not in Only or not (Rows2 / Name / "test.jsonl").exists():
            continue
        Rows, Scores = Pick(Name, PerSet), []
        Scorer = Scorers.get(Name, Round2Rows.Score)
        Started = time.time()
        for Row in Rows:
            File = Path(Row["image"]) if Path(Row["image"]).is_absolute() else Path(__file__).resolve().parent / Row["image"]
            Image = base64.b64encode(File.read_bytes()).decode()
            try:
                Reply, Meta = RunSets.Chat(Model, Row["prompt"], Image)
            except Exception as Exc:
                Reply, Meta = None, {"error": f"{type(Exc).__name__}: {Exc}"}
            Scores.append({"id": Row["id"], "kind": Row.get("kind"), "reply": Reply, **Scorer(Reply, Row), **Meta})
        Kinds = sorted({str(Score["kind"]) for Score in Scores})
        Result = {"set": Name, "model": Model, "rows": len(Scores), "valid": _Share(Scores, "valid"), "accuracy": _Share(Scores, "correct"),
                  "by_kind": {Kind: _Share([Score for Score in Scores if str(Score["kind"]) == Kind], "correct") for Kind in Kinds},
                  "seconds": round(time.time() - Started), "made": time.strftime("%Y-%m-%dT%H:%M:%S"), "scores": Scores}
        (OutDir / f"{Tag}-{Name}.json").write_text(json.dumps(Result, indent=2), encoding="utf-8")
        Summary[Name] = {Key: Result[Key] for Key in ("rows", "valid", "accuracy")}
        print(Name, json.dumps(Summary[Name]), flush=True)
    return Summary


def _Share(Scores: list[dict[str, Any]], Key: str) -> float | None:
    return round(sum(1 for Score in Scores if Score.get(Key)) / len(Scores), 3) if Scores else None


def Table(Tags: list[str]) -> str:
    Lines = ["| set | rows | " + " | ".join(Tags) + " |", "|---|---|" + "---|" * len(Tags)]
    for Name in Sets:
        Found = {Tag: json.loads((OutDir / f"{Tag}-{Name}.json").read_text(encoding="utf-8")) for Tag in Tags if (OutDir / f"{Tag}-{Name}.json").exists()}
        if Found:
            Rows = next(iter(Found.values()))["rows"]
            Lines.append(f"| {Name} | {Rows} | " + " | ".join(f"{Found[Tag]['accuracy']:.3f}" if Tag in Found else "-" for Tag in Tags) + " |")
    return "\n".join(Lines)


def Main(Arguments: list[str] | None = None) -> int:
    Arguments = list(sys.argv[1:] if Arguments is None else Arguments)
    if Arguments[:1] == ["table"]:
        Parser = argparse.ArgumentParser()
        Parser.add_argument("--tags", required=True)
        Args = Parser.parse_args(Arguments[1:])
        print(Table(Args.tags.split(",")))
        return 0
    Parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    Parser.add_argument("--model", required=True)
    Parser.add_argument("--tag", required=True)
    Parser.add_argument("--per-set", type=int, default=100)
    Parser.add_argument("--sets", default="")
    Args = Parser.parse_args(Arguments)
    print(json.dumps(Run(Args.model, Args.tag, Args.per_set, [Name for Name in Args.sets.split(",") if Name] or None), indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(Main())
