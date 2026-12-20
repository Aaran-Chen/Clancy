"""Round 2's training mix for the 27B (TrainingCache/r2-data/MANIFEST.md): a sample of every source's train.jsonl
(TrainingCache/r2-data/rows/<source>, exports/rows for round 1's sources), then ExportPointingSft.Export, which adds
Clancy's own pointing rows (listed twice, as in round 1) and writes LLaMA-Factory's ShareGPT layout.

Every image is opened first: a row whose image is missing, unreadable or under 32 px a side is dropped (one bad
image stops a training run hours in). Rows round 1 already trained on (its *-sample.jsonl files) are left out of
RoboPoint, PixMo and OpenSpaces. The held-out sets are untouched: only train.jsonl files are read.

  python MixRound2.py --out <TrainingCache/exports/round2-mix> [--seed 0] [--dry-run]
"""

from __future__ import annotations

import argparse
import collections
import json
import random
import sys
from pathlib import Path
from typing import Any

import ClancyData
import ExportPointingSft

Cache = Path(__file__).resolve().parents[2] / "TrainingCache"
Rows2 = Cache / "r2-data" / "rows"
Rows1 = Cache / "exports" / "rows"

# (name, file, rows to take (None = all), times listed, kinds capped {kind: max})
Plan: list[tuple[str, Path, int | None, int, dict[str, int]]] = [
    ("clancy-spatial", Rows2 / "clancy-spatial" / "train.jsonl", 1800, 1, {}),
    ("clancy-motion-r1", Rows1 / "motion" / "train.jsonl", 600, 1, {}),
    ("clancy-motion-new", Rows2 / "clancy-motion-new" / "train.jsonl", 1100, 1, {"gripper_point": 300}),
    ("clancy-trash", Rows2 / "clancy-trash" / "train.jsonl", None, 2, {}),
    ("clancy-asks", Rows2 / "clancy-asks" / "train.jsonl", None, 3, {}),
    ("lerobot-qa", Rows2 / "lerobot-qa" / "train.jsonl", 700, 1, {}),
    ("refspatial-sim", Rows2 / "refspatial-sim" / "train.jsonl", 800, 1, {}),
    ("refspatial-2d", Rows2 / "refspatial-2d" / "train.jsonl", 800, 1, {}),
    ("sat", Rows2 / "sat" / "train.jsonl", 500, 1, {"count": 40}),
    ("robo2vlm", Rows2 / "robo2vlm" / "train.jsonl", 700, 1, {}),
    ("roboafford", Rows2 / "roboafford" / "train.jsonl", 700, 1, {}),
    ("spatialvlm-qa", Rows2 / "spatialvlm-qa" / "train.jsonl", 500, 1, {}),
    ("trashnet", Rows2 / "trashnet" / "train.jsonl", 250, 1, {}),
    ("robopoint", Rows1 / "robopoint.jsonl", 500, 1, {}),
    ("pixmo-points", Rows1 / "pixmo.jsonl", 400, 1, {}),
    ("openspaces", Rows1 / "openspaces.jsonl", 150, 1, {}),
]
# 2026-12-02 is the trash test day and a comparison replay day: none of its frames are trained on, by any source.
ExcludeDays = ("2026-12-02",)
# Full check-ins (CheckinRows.py, 7-11k tokens): a dataset of their own, taken only when the memory probe passes.
Checkins = Rows2 / "clancy-checkins" / "train.jsonl"
UsedInRound1 = {"robopoint": Rows1 / "robopoint-sample.jsonl", "pixmo-points": Rows1 / "pixmo-sample.jsonl", "openspaces": Rows1 / "openspaces-sample.jsonl"}


def _Key(Row: dict[str, Any]) -> str:
    return str(Row.get("id") or json.dumps(Row.get("messages") or Row.get("prompt"))[:400] + str(Row.get("image") or Row.get("images")))


def _Absolute(File: Any) -> str:
    PathIn = Path(str(File))
    return str(PathIn if PathIn.is_absolute() else (Path(__file__).resolve().parent / PathIn).resolve())


def ImageOk(File: str, Seen: dict[str, bool]) -> bool:
    if File not in Seen:
        from PIL import Image
        try:
            with Image.open(File) as Opened:
                Opened.load()
                Seen[File] = min(Opened.size) >= 32
        except Exception:
            Seen[File] = False
    return Seen[File]


def Sample(Name: str, File: Path, Take: int | None, Caps: dict[str, int], Rng: random.Random, Seen: dict[str, bool]) -> tuple[list[dict[str, Any]], int]:
    Rows = list(ClancyData.ReadJsonl(File))
    if Name in UsedInRound1 and UsedInRound1[Name].exists():
        Used = {_Key(Row) for Row in ClancyData.ReadJsonl(UsedInRound1[Name])}
        Rows = [Row for Row in Rows if _Key(Row) not in Used]
    Rng.shuffle(Rows)
    Out, Kinds, Dropped = [], collections.Counter(), 0
    for Row in Rows:
        if Take is not None and len(Out) >= Take:
            break
        Kind = str(Row.get("kind"))
        if Kind in Caps and Kinds[Kind] >= Caps[Kind]:
            continue
        # Some row files hold paths relative to back end/training (where they were made): training runs elsewhere.
        Images = [_Absolute(Row["image"])] if "image" in Row else [_Absolute(Image) for Image in Row.get("images") or []]
        if not Images or not all(ImageOk(Image, Seen) for Image in Images):
            Dropped += 1
            continue
        Kinds[Kind] += 1
        Row = {**Row, "image": Images[0]} if "image" in Row else {**Row, "images": Images}
        Out.append({**Row, "source": Row.get("source") or Name})
    return Out, Dropped


def Build(Out: Path, Seed: int = 0, DryRun: bool = False) -> dict[str, Any]:
    Rng, Seen = random.Random(Seed), {}
    Out = Path(Out)
    Parts = Out / "parts"
    Parts.mkdir(parents=True, exist_ok=True)
    Report: dict[str, Any] = {}
    Files = []
    for Name, File, Take, Times, Caps in Plan:
        if not File.exists():
            Report[Name] = {"missing": str(File)}
            continue
        Rows, Dropped = Sample(Name, File, Take, Caps, Rng, Seen)
        Part = Parts / f"{Name}.jsonl"
        with open(Part, "w", encoding="utf-8") as Handle:
            for _ in range(Times):
                Handle.writelines(json.dumps(Row) + "\n" for Row in Rows)
        Files.append(Part)
        Report[Name] = {"rows": len(Rows), "times": Times, "listed": len(Rows) * Times, "dropped_bad_image": Dropped, "from": str(File)}
    (Out / "mix_plan.json").write_text(json.dumps(Report, indent=2), encoding="utf-8")
    if DryRun:
        return Report
    Summary = ExportPointingSft.Export(Out / "export", Repeat=2, Mix=Files, Seed=Seed)
    Summary["excluded_day_rows"] = Exclude(Out / "export")
    Summary["train"] = Summary["excluded_day_rows"]["kept"]
    Summary["checkins"] = AddCheckins(Out / "export", Seen)
    (Out / "export" / "summary.json").write_text(json.dumps(Summary, indent=2), encoding="utf-8")
    return {"parts": Report, "export": Summary}


def _Mentions(Row: dict[str, Any], Days: tuple[str, ...]) -> bool:
    Text = " ".join(map(str, [Row.get("day", ""), Row.get("image", ""), *(Row.get("images") or [])]))
    return any(Day in Text for Day in Days)


def Exclude(Export: Path) -> dict[str, int]:
    """Drops the train rows of ExcludeDays (Clancy's pointing rows come from ExportPointingSft, so this runs after it)."""
    Rows = list(ClancyData.ReadJsonl(Export / "train.jsonl"))
    Kept = [Row for Row in Rows if not _Mentions(Row, ExcludeDays)]
    Dropped = collections.Counter(str(Row.get("source")) for Row in Rows if _Mentions(Row, ExcludeDays))
    with open(Export / "train.jsonl", "w", encoding="utf-8") as File:
        File.writelines(json.dumps(Row) + "\n" for Row in Kept)
    (Export / "llamafactory" / "clancy_pointing_train.json").write_text(json.dumps([ExportPointingSft.ShareGpt(Row) for Row in Kept]), encoding="utf-8")
    return {"kept": len(Kept), **dict(Dropped)}


def AddCheckins(Export: Path, Seen: dict[str, bool]) -> dict[str, Any]:
    """clancy_checkins_train.json beside the main set (system prompt, history, two images per row)."""
    if not Checkins.exists():
        return {"missing": str(Checkins)}
    Rows = [Row for Row in ClancyData.ReadJsonl(Checkins) if all(ImageOk(Image, Seen) for Image in Row["images"]) and not _Mentions(Row, ExcludeDays)]
    Folder = Export / "llamafactory"
    (Folder / "clancy_checkins_train.json").write_text(json.dumps([{"messages": Row["messages"], "images": Row["images"]} for Row in Rows]), encoding="utf-8")
    Info = json.loads((Folder / "dataset_info.json").read_text(encoding="utf-8"))
    Info["clancy_checkins_train"] = {"file_name": "clancy_checkins_train.json", "formatting": "sharegpt", "columns": {"messages": "messages", "images": "images"},
                                     "tags": {"role_tag": "role", "content_tag": "content", "user_tag": "user", "assistant_tag": "assistant", "system_tag": "system"}}
    # The memory probe's set (launch/ProbeR2Long.ps1): the 6 longest rows.
    Longest = sorted(Rows, key=lambda Row: -Row["tokens"])[:6]
    (Folder / "clancy_checkins_probe.json").write_text(json.dumps([{"messages": Row["messages"], "images": Row["images"]} for Row in Longest]), encoding="utf-8")
    Info["clancy_checkins_probe"] = {**Info["clancy_checkins_train"], "file_name": "clancy_checkins_probe.json"}
    (Folder / "dataset_info.json").write_text(json.dumps(Info, indent=2), encoding="utf-8")
    return {"rows": len(Rows), "tokens_median": sorted(Row["tokens"] for Row in Rows)[len(Rows) // 2] if Rows else None}


def Main(Arguments: list[str] | None = None) -> int:
    Parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    Parser.add_argument("--out", type=Path, required=True)
    Parser.add_argument("--seed", type=int, default=0)
    Parser.add_argument("--dry-run", action="store_true")
    Args = Parser.parse_args(Arguments)
    print(json.dumps(Build(Args.out, Args.seed, Args.dry_run), indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(Main())
