"""Clancy's recorded measurements as a supervised fine-tuning set for a pointing model (training/README.md, step 2).

Every example asks exactly what the Qwen + Spatial stage asks at run time (SpatialGrounding.Prompt) and answers in
its strict JSON, so a model fine-tuned on it drops into Settings > AI framework > Pointing model unchanged. Labels
come from ClancyData.Collect (no person labels anything); open datasets converted by OpenDatasets.py are written in
the same row format and can be mixed in with --mix.

  python ExportPointingSft.py [--captures <folder>] [--out <folder>] [--tiers verified_success,task_match_depth,self_label]
                              [--self-label-share 0.5] [--mix <rows.jsonl> ...] [--seed 0]

Writes into a new folder (default back end/datasets/sft/pointing-<time>, git-ignored):
  train.jsonl, test.jsonl     Clancy's rows: {"id", "image", "prompt", "answer", "tier", "phrase", "box", "point", "day",
                              "depth_file", "mirrored", "source"} (test: the fixed held-out days, ClancyData.Split)
  llamafactory/clancy_pointing_train.json, clancy_pointing_test.json, dataset_info.json
                              the same in LLaMA-Factory's ShareGPT layout ("messages" with "<image>", "images")
  summary.json                counts by tier and split, the arguments, the source folders
Images are referenced where they are (absolute paths), never copied.
"""

from __future__ import annotations

import argparse
import collections
import json
import random
import sys
import time
from pathlib import Path
from typing import Any

import ClancyData

import SpatialGrounding  # noqa: E402  (ClancyData put back end on the path)


def Answer(Point: list[int] | None, Confidence: float = 1.0) -> str:
    """The stage's strict JSON: the target and, for a grasp from above, its middle (the measured box's centre)."""
    if Point is None:
        return json.dumps({"target": None, "grasp": None})
    Spot = {"point": [int(Point[0]), int(Point[1])], "confidence": Confidence}
    return json.dumps({"target": Spot, "grasp": Spot})


def Row(Example: ClancyData.Example) -> dict[str, Any]:
    return {"id": Example.Id, "image": Example.Image, "prompt": SpatialGrounding.Prompt(Example.Phrase), "answer": Answer(Example.Point),
            "tier": Example.Tier, "phrase": Example.Phrase, "label": Example.Label, "box": Example.Box, "point": Example.Point,
            "day": Example.Day, "depth_file": Example.DepthFile, "mirrored": Example.Mirrored, "measured": Example.Measured,
            "task": Example.Task, "outcome": Example.Outcome, "source": "clancy"}


def ShareGpt(Item: dict[str, Any]) -> dict[str, Any]:
    """LLaMA-Factory's multimodal ShareGPT row (its dataset_info "messages"/"images" columns). A mixed row that already
    is one (OpenSpaces: several turns) goes through as it is."""
    if "messages" in Item and "prompt" not in Item:
        return {"messages": Item["messages"], "images": Item["images"]}
    return {"messages": [{"role": "user", "content": "<image>" + Item["prompt"]}, {"role": "assistant", "content": Item["answer"]}],
            "images": [Item["image"]]}


def DatasetInfo() -> dict[str, Any]:
    Entry = lambda File: {"file_name": File, "formatting": "sharegpt", "columns": {"messages": "messages", "images": "images"},
                          "tags": {"role_tag": "role", "content_tag": "content", "user_tag": "user", "assistant_tag": "assistant"}}
    return {"clancy_pointing_train": Entry("clancy_pointing_train.json"), "clancy_pointing_test": Entry("clancy_pointing_test.json")}


def Balance(Rows: list[dict[str, Any]], SelfShare: float, Seed: int) -> list[dict[str, Any]]:
    """Self-labelled rows (the locator's own labels, the weakest that are kept) are at most SelfShare of the set:
    there are ten of them for each task row, and a pointer trained mostly on them learns the locator's naming."""
    Task = [Item for Item in Rows if Item["tier"] != "self_label"]
    Self = [Item for Item in Rows if Item["tier"] == "self_label"]
    if SelfShare >= 1 or not Task:
        return Rows
    Room = int(len(Task) * SelfShare / max(1e-9, 1 - SelfShare))
    random.Random(Seed).shuffle(Self)
    return sorted(Task + Self[:Room], key=lambda Item: Item["id"])


def Export(Out: Path, Captures: Path | None = None, Tiers: tuple[str, ...] = ClancyData.DefaultTiers, SelfShare: float = 0.5,
           Mix: list[Path] | None = None, Seed: int = 0, Repeat: int = 1) -> dict[str, Any]:
    """Repeat: how many times Clancy's own training rows are listed (the core, outnumbered by open rows otherwise)."""
    Out = Path(Out)
    if (Out / "summary.json").exists():
        raise FileExistsError(f"{Out} already holds an export: use a new folder")
    Examples = ClancyData.Collect(Captures, Tiers)
    Rows = [Row(Example) for Example in Examples]
    Splits = {Name: [Item for Item, Example in zip(Rows, Examples) if Example.Split == Name] for Name in ("train", "test")}
    Splits["train"] = Balance(Splits["train"], SelfShare, Seed) * max(1, Repeat)
    Mixed = 0
    for File in Mix or []:
        for Record in ClancyData.ReadJsonl(Path(File)):
            if {"image", "prompt", "answer"} <= set(Record) or {"messages", "images"} <= set(Record):
                Splits["train"].append({**Record, "source": Record.get("source") or Path(File).stem})
                Mixed += 1
    random.Random(Seed).shuffle(Splits["train"])
    (Out / "llamafactory").mkdir(parents=True, exist_ok=True)
    for Name, Items in Splits.items():
        with open(Out / f"{Name}.jsonl", "w", encoding="utf-8") as File:
            File.writelines(json.dumps(Item) + "\n" for Item in Items)
        (Out / "llamafactory" / f"clancy_pointing_{Name}.json").write_text(json.dumps([ShareGpt(Item) for Item in Items]), encoding="utf-8")
    (Out / "llamafactory" / "dataset_info.json").write_text(json.dumps(DatasetInfo(), indent=2), encoding="utf-8")
    Counts = {Name: {Tier: sum(1 for Item in Items if Item.get("tier") == Tier) for Tier in (*ClancyData.Tiers, None)} for Name, Items in Splits.items()}
    Summary = {"out": str(Out), "made": time.strftime("%Y-%m-%dT%H:%M:%S"), "captures": str(Captures or ClancyData.CapturesRoot()),
               "tiers": list(Tiers), "self_label_share": SelfShare, "repeat": Repeat, "mixed_rows": Mixed,
               "by_source": dict(sorted(collections.Counter(str(Item.get("source")) for Item in Splits["train"]).items())),
               "train": len(Splits["train"]), "test": len(Splits["test"]),
               "by_tier": {Name: {str(Tier): Count for Tier, Count in Value.items() if Count} for Name, Value in Counts.items()},
               "test_days": sorted({Example.Day for Example in Examples if Example.Split == "test"})}
    (Out / "summary.json").write_text(json.dumps(Summary, indent=2), encoding="utf-8")
    return Summary


def Main(Arguments: list[str] | None = None) -> int:
    Parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    Parser.add_argument("--captures", type=Path, default=None)
    Parser.add_argument("--out", type=Path, default=None)
    Parser.add_argument("--tiers", default=",".join(ClancyData.DefaultTiers))
    Parser.add_argument("--self-label-share", type=float, default=0.5)
    Parser.add_argument("--mix", type=Path, nargs="*", default=[])
    Parser.add_argument("--seed", type=int, default=0)
    Parser.add_argument("--repeat", type=int, default=1, help="list Clancy's own training rows this many times")
    Args = Parser.parse_args(Arguments)
    Tiers = tuple(Tier for Tier in Args.tiers.split(",") if Tier in ClancyData.Tiers)
    Out = Args.out or ClancyData.OutputRoot() / "sft" / f"pointing-{time.strftime('%Y%m%d-%H%M%S')}"
    Summary = Export(Out, Args.captures, Tiers, Args.self_label_share, Args.mix, Args.seed, Args.repeat)
    print(json.dumps(Summary, indent=2))
    return 0 if Summary["train"] else 1


if __name__ == "__main__":
    sys.exit(Main())
