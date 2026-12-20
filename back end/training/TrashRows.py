"""Trash-or-keep questions from Clancy's own failure on 2026-12-02 and 12-03: asked to clear the desk of trash, the
task model called the sealed Barebells bar trash every time (TrainingCache/eval/compare-2026-12-03/labels-trash.json;
the truth there: paper ball and red wrapper are trash, the bar, the folded bills and the cup holder are kept).

Each recorded check-in gives its colour frame and the labels the locator measured in it. A label that names one of the
known desk items becomes a question under that frame's own label ("the blue wrapper"), with the verdict and what in
the image shows it; each frame also gives one sorting question over all its known items. No person labelled a frame:
the verdict per item is the one line of truth above, the same for every frame of this one scene.

Held out by day: 2026-12-03's frames train, 2026-12-02's are the test set (the three calls the comparison replays are
on 12-02, so no frame the comparison scores is trained on). It is ONE scene: this teaches these objects, and says
little about trash in general.

  python TrashRows.py export --out <folder> [--captures <folder>] [--seed 0]
"""

from __future__ import annotations

import argparse
import json
import random
import re
import sys
from pathlib import Path
from typing import Any

import ClancyData
import MotionQa

TrainDays, TestDays = ("2026-12-03",), ("2026-12-02",)
Rule = "Food or drink that is still sealed and unopened is kept; empty or used-up packaging and scrap are trash."
# (pattern over the locator's label, verdict, what shows it)
Items = [
    (r"cup|holder|mug", "keep", "a cup holder, not packaging"),
    (r"chocolate|barebells|protein|(candy|energy|snack) bar|blue (packet|wrapper|bar|package)", "keep", "a sealed snack bar: the wrapper is full, smooth and unopened, with the bar still inside"),
    (r"red (packet|wrapper|bag|pouch|package)", "trash", "an opened, empty wrapper, torn and crumpled flat"),
    (r"paper(?! towel)", "trash", "a crumpled ball of used paper"),
    (r"money|bills?|cash|dollar", "keep", "folded money"),
    (r"water bottle|bottle", "keep", "a reusable water bottle"),
    (r"blue box", "keep", "an unopened box"),
    (r"laptop", "keep", "a laptop"),
]
Listed = re.compile(r"^- ([^:\n]{2,40}):", re.M)
# Table "v2" (Qwen4 round 1, 2026-12-04): the demo's truth from 12-03 and 12-04. Not trash: the bar, Aaran's sheets,
# money, the foam puzzle piece. Trash: crumpled paper, cans, the red wrapper, the crumpled cup. Ambiguous labels are
# skipped rather than guessed: a bare "cup" is the crumpled cup on 12-04 but could be the cup holder on 12-03, and a
# bare "paper" is the sheets only when the same frame also lists the crumpled paper separately.
Items2 = [
    (r"crumpled paper|paper ball|paper scrap|crumpled tissue", "trash", "a crumpled ball of used paper"),
    (r"(crumpled|crushed) cup|paper cup", "trash", "a crumpled, crushed paper cup, used up"),
    (r"\bcans?\b|crushed can|soda can|drink can", "trash", "an empty drink can"),
    (r"red (packet|wrapper|bag|pouch|package)|red torn wrapper", "trash", "an opened, empty wrapper, torn and crumpled flat"),
    (r"chocolate|barebells|protein|(candy|energy|snack) bar|blue (packet|wrapper|bar|package)", "keep", "a sealed snack bar: the wrapper is full, smooth and unopened, with the bar still inside"),
    (r"money|bills?|banknote|cash|dollar", "keep", "folded money"),
    (r"puzzle piece|blue plastic piece|foam piece", "keep", "a foam puzzle piece, a toy, not waste"),
    (r"water bottle|black bottle", "keep", "a reusable water bottle"),
    (r"laptop", "keep", "a laptop"),
]
DayCups = {"2026-12-04": (r"^(green |white )?cup$", "trash", "a crumpled, crushed paper cup, used up")}
Sheets = (r"^(white )?(paper|papers|sheets?( of paper)?)$", "keep", "sheets of paper someone is working on, flat and clean")


def Verdict(Label: str) -> tuple[str, str] | None:
    for Pattern, Answer, Why in Items:
        if re.search(Pattern, Label, re.I):
            return Answer, Why
    return None


def Verdict2(Label: str, Day: str, Labels: list[str]) -> tuple[str, str] | None:
    Plain = Label.strip().lower()
    if re.search(Sheets[0], Plain):
        return Sheets[1:] if any(re.search(r"crumpled paper|paper ball", Other, re.I) for Other in Labels) else None
    if Day in DayCups and re.search(DayCups[Day][0], Plain):
        return DayCups[Day][1:]
    for Pattern, Answer, Why in Items2:
        if re.search(Pattern, Label, re.I):
            return Answer, Why
    return None


def ObjectPrompt(Label: str, WithRule: bool) -> str:
    return MotionQa._Prompt([f"The robot is clearing its desk of trash. Is the {Label} trash to throw away, or something to keep?", *([Rule] if WithRule else [])],
                            'The answer is "trash" or "keep", then what in the image shows it: {"answer": "keep", "why": "..."}')


def SortPrompt(Labels: list[str], WithRule: bool) -> str:
    return MotionQa._Prompt([f"The robot is clearing its desk of trash. Sort these items it sees: {', '.join(Labels)}.", *([Rule] if WithRule else [])],
                            'The answer lists each item under "trash" or "keep": {"answer": {"trash": ["..."], "keep": ["..."]}}')


def Frames(Root: Path, Day: str) -> list[dict[str, Any]]:
    """Each distinct colour frame of the day's task check-ins, with the labels the locator measured in it."""
    Out, Seen = [], set()
    Record = Root / Day / "recording"
    for Entry in ClancyData.ReadJsonl(Record / "ai.jsonl"):
        Messages = (Entry.get("request") or {}).get("messages") or []
        if Entry.get("kind") != "model" or len(Messages) < 2:
            continue
        Text = next((Message.get("content") or "" for Message in Messages if Message.get("role") == "user" and "MEASURED OBJECT POSITIONS" in (Message.get("content") or "")), "")
        Files = [Image["image_file"] for Message in Messages for Image in (Message.get("images") or []) if isinstance(Image, dict) and str(Image.get("image_file", "")).endswith(".jpg")]
        if not Text or not Files or Files[0] in Seen or not (Record / Files[0]).is_file():
            continue
        Seen.add(Files[0])
        Start = Text.index("MEASURED OBJECT POSITIONS")
        End = Text.find("These positions were measured", Start)
        Labels = list(dict.fromkeys(Label.strip() for Label in Listed.findall(Text[Start:End if End > 0 else Start + 6000])))
        Out.append({"image": str(Record / Files[0]), "labels": Labels, "time": str(Entry.get("time", ""))[11:19]})
    return Out


def Rows(Root: Path, Seed: int = 0, Table: str = "r2", Train: tuple[str, ...] = TrainDays, Test: tuple[str, ...] = TestDays) -> list[dict[str, Any]]:
    Rng = random.Random(Seed)
    Out: list[dict[str, Any]] = []
    for Split, Days in (("train", Train), ("test", Test)):
        for Day in Days:
            for Number, Frame in enumerate(Frames(Root, Day)):
                Judge = (lambda Label: Verdict2(Label, Day, Frame["labels"])) if Table == "v2" else Verdict
                Known = [(Label, *Found) for Label in Frame["labels"] if (Found := Judge(Label))]
                if not Known:
                    continue
                Common = {"image": Frame["image"], "day": Day, "split": Split, "tier": "failure_case", "source": "clancy-trash", "time": Frame["time"]}
                Sealed = [Item for Item in Known if Item[1] == "keep" and "sealed" in Item[2]]
                Others = [Item for Item in Known if Item not in Sealed]
                for Label, Answer, Why in [*Sealed[:1], *Rng.sample(Others, min(2 if Split == "train" else len(Others), len(Others)))]:
                    Out.append({"id": f"{Day}-{Number}-{re.sub(r'\W+', '_', Label)}", "prompt": ObjectPrompt(Label, Rng.random() < 0.5),
                                "answer": json.dumps({"answer": Answer, "why": Why}), "kind": "trash_or_keep", "form": "choice", "want": Answer, "choices": ["trash", "keep"],
                                "label": Label, **Common})
                if len(Known) >= 3:
                    Labels = [Label for Label, _, _ in Known]
                    Rng.shuffle(Labels)
                    Sorted = {Side: [Label for Label in Labels if Judge(Label)[0] == Side] for Side in ("trash", "keep")}
                    Out.append({"id": f"{Day}-{Number}-sort", "prompt": SortPrompt(Labels, Rng.random() < 0.5), "answer": json.dumps({"answer": Sorted}), "kind": "trash_sort",
                                "form": "sort", "want": Sorted, "labels": Labels, **Common})
    return Out


def Score(Reply: str | None, Row: dict[str, Any]) -> dict[str, Any]:
    """trash_or_keep: the word. trash_sort: right only when every item is on its side ("share": how many were)."""
    import object_locator
    Parsed = object_locator._extract_json_object(Reply or "")
    Got = Parsed.get("answer") if isinstance(Parsed, dict) else None
    if Row.get("form") != "sort":
        return {"valid": isinstance(Got, str), "correct": isinstance(Got, str) and Got.strip().lower() == Row["want"]}
    if not isinstance(Got, dict):
        return {"valid": False, "correct": False}
    Side = {str(Label).strip().lower(): Name for Name in ("trash", "keep") for Label in (Got.get(Name) or []) if isinstance(Got.get(Name), list)}
    Right = sum(1 for Name in ("trash", "keep") for Label in Row["want"][Name] if Side.get(Label.lower()) == Name)
    Total = sum(len(Row["want"][Name]) for Name in ("trash", "keep"))
    return {"valid": True, "correct": Right == Total, "share": round(Right / Total, 3)}


def Export(Out: Path, Captures: Path | None = None, Seed: int = 0, Table: str = "r2", Train: tuple[str, ...] = TrainDays, Test: tuple[str, ...] = TestDays) -> dict[str, Any]:
    Out = Path(Out)
    Out.mkdir(parents=True, exist_ok=True)
    Made = Rows(Path(Captures or ClancyData.CapturesRoot()), Seed, Table, Train, Test)
    Summary: dict[str, Any] = {"out": str(Out), "seed": Seed, "table": Table, "train_days": list(Train), "test_days": list(Test)}
    for Split in ("train", "test"):
        Part = [Row for Row in Made if Row["split"] == Split]
        with open(Out / f"{Split}.jsonl", "w", encoding="utf-8") as File:
            File.writelines(json.dumps(Row) + "\n" for Row in Part)
        Summary[Split] = {"rows": len(Part), "frames": len({Row["image"] for Row in Part}),
                          "by_kind": {Kind: sum(1 for Row in Part if Row["kind"] == Kind) for Kind in ("trash_or_keep", "trash_sort")},
                          "by_label": {Label: sum(1 for Row in Part if Row.get("label") == Label) for Label in sorted({str(Row.get("label")) for Row in Part if Row.get("label")})}}
    (Out / "summary.json").write_text(json.dumps(Summary, indent=2), encoding="utf-8")
    return Summary


def Main(Arguments: list[str] | None = None) -> int:
    Parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    Commands = Parser.add_subparsers(dest="command", required=True)
    Make = Commands.add_parser("export")
    Make.add_argument("--out", type=Path, required=True)
    Make.add_argument("--captures", type=Path, default=None)
    Make.add_argument("--seed", type=int, default=0)
    Make.add_argument("--table", choices=["r2", "v2"], default="r2", help="v2: the 12-03/12-04 demo truth (Qwen4 round 1)")
    Make.add_argument("--train-days", default=",".join(TrainDays))
    Make.add_argument("--test-days", default=",".join(TestDays))
    Args = Parser.parse_args(Arguments)
    print(json.dumps(Export(Args.out, Args.captures, Args.seed, Args.table, tuple(Args.train_days.split(",")), tuple(Args.test_days.split(","))), indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(Main())
