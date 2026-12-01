"""Spatial questions and answers made from what Clancy recorded, with no person labelling anything
(training/README.md, step 2b). Aaran, 2026-11-18: the fine-tune should give "much better spatial reasoning", not
only points. Every /locate in the session record holds the objects the locator measured in depth, in the robot's
own frame (cm: +X the arm's left, +Y farther from it, +Z up; DepthGeometry). From those measurements alone come
questions a person would otherwise have to answer with a ruler:

  distance   how far apart two objects' centres are (cm)          gap       the free space between their nearest edges (cm)
  left_of    which of two is farther to the robot's left / right  nearer    which of two is closer to / farther from the robot
  taller     which of two is taller                               height    how tall one is (cm)
  range      how far one is from the robot's base (cm)            within    is it within N cm of the base (yes / no)
  side       is it on the robot's left or right side              nearest   which object is closest to it
  locate3d   where it is in the robot's frame ({"x", "y", "z"} cm, z its top)

Only objects measured in depth, with a label no other object in the frame shares, that are not part of the robot.
Comparisons keep a margin (the two must differ by more than the measurement's noise), absolute positions need the
object inside or near the calibrated area, and mirrored captures are left out (their left is not the robot's).
The answer is one line of strict JSON, {"answer": ...}, like the pointing stage's. The split is ClancyData.Split
(every fifth calendar day is test), so a scene never sits on both sides.

  python SpatialQa.py export [--captures <folder>] [--out <folder>] [--per-frame 8] [--test-per-frame 3] [--seed 0]
      writes train.jsonl and test.jsonl ({"id", "image", "prompt", "answer", "kind", "want", "choices", "day",
      "source": "clancy-spatial-qa", ...}); ExportPointingSft.py --mix takes train.jsonl
  python SpatialQa.py eval --rows <test.jsonl> --replay <ollama model> [--limit N] [--out <file>]
      asks the model each held-out question now (it loads that model in Ollama) and scores the replies (Score)
"""

from __future__ import annotations

import argparse
import base64
import collections
import json
import math
import random
import statistics
import sys
import time
from pathlib import Path
from typing import Any, Callable

import ClancyData

import SpatialGrounding  # noqa: E402  (ClancyData put back end on the path)
import object_locator  # noqa: E402

Kinds = ("distance", "gap", "left_of", "nearer", "taller", "height", "range", "within", "side", "nearest", "locate3d")
NumberKinds = ("distance", "gap", "height", "range")
RelativeOutsideCm = 60.0     # an object this far outside the calibrated area is too roughly placed even to compare
AbsoluteOutsideCm = 25.0     # and this far, to state where it is
SideMarginCm, DepthMarginCm, HeightMarginCm, NearestMarginCm, WithinMarginCm = 5.0, 5.0, 2.5, 4.0, 4.0
WithinLimitsCm = (25, 30, 35, 40, 45, 50, 60)
NumberToleranceCm, NumberToleranceShare, PlaceToleranceCm = 3.0, 0.25, 5.0

Frame = ("The camera looks forward from the robot: the image's left is the robot's left, and things higher in the image "
         "are farther from the robot. Distances are in centimeters. The robot's frame: X to the robot's left, Y away "
         "from the robot's base, Z up.")
Formats = {
    "number": 'The answer is a number of centimeters: {"answer": 12}',
    "choice": 'The answer is the name of one of the objects, as the question names it: {"answer": "name"}',
    "yesno": 'The answer is "yes" or "no": {"answer": "yes"}',
    "side": 'The answer is "left" or "right": {"answer": "left"}',
    "place": 'The answer is the position in the robot\'s frame, in whole centimeters, z at the object\'s top: {"answer": {"x": 0, "y": 0, "z": 0}}',
}


def Prompt(Question: str, Form: str) -> str:
    return "\n".join(["You answer spatial questions about the image from a robot arm's workspace camera.", Frame,
                      f"Question: {Question}", "Reply with ONLY one line of JSON, no prose, no code fences.", Formats[Form]])


def Form(Kind: str) -> str:
    return "number" if Kind in NumberKinds else "yesno" if Kind == "within" else "side" if Kind == "side" else "place" if Kind == "locate3d" else "choice"


def _Usable(Locate: dict[str, Any]) -> list[dict[str, Any]]:
    """The frame's objects a question can name: measured in depth, placed, steady, not the robot, the label unique."""
    Objects = [Object_ for Object_ in Locate.get("objects") or [] if isinstance(Object_, dict) and Object_.get("method") == "depth"
               and isinstance(Object_.get("label"), str) and Object_["label"].strip() and not ClancyData.RobotPart(Object_["label"])
               and all(isinstance(Object_.get(Key), (int, float)) for Key in ("x", "y", "z")) and not Object_.get("unstable")
               and float(Object_.get("outside_calibration_cm") or 0) <= RelativeOutsideCm]
    Count = collections.Counter(Object_["label"].strip().lower() for Object_ in Locate.get("objects") or []
                                if isinstance(Object_, dict) and isinstance(Object_.get("label"), str))
    return [Object_ for Object_ in Objects if Count[Object_["label"].strip().lower()] == 1]


def _Gap(A: dict[str, Any], B: dict[str, Any]) -> float | None:
    """The free space between two objects' nearest edges on the desk, from their measured bounds (axis-aligned)."""
    if not all(isinstance(Object_.get("bounds_cm"), dict) for Object_ in (A, B)):
        return None
    try:
        Dx = max(0.0, max(A["bounds_cm"]["min"][0], B["bounds_cm"]["min"][0]) - min(A["bounds_cm"]["max"][0], B["bounds_cm"]["max"][0]))
        Dy = max(0.0, max(A["bounds_cm"]["min"][1], B["bounds_cm"]["min"][1]) - min(A["bounds_cm"]["max"][1], B["bounds_cm"]["max"][1]))
    except (KeyError, IndexError, TypeError):
        return None
    return math.hypot(Dx, Dy)


def Questions(Objects: list[dict[str, Any]], Rng: random.Random) -> list[dict[str, Any]]:
    """Every question the frame's measured objects answer: {"kind", "question", "want", "choices"}."""
    Out: list[dict[str, Any]] = []
    Name = lambda Object_: Object_["label"].strip()
    Add = lambda Kind, Question, Want, Choices=None: Out.append({"kind": Kind, "question": Question, "want": Want, "choices": Choices})
    Near = lambda Object_: float(Object_.get("outside_calibration_cm") or 0) <= AbsoluteOutsideCm
    for Object_ in Objects:
        N, X, Y = Name(Object_), float(Object_["x"]), float(Object_["y"])
        Height = Object_.get("height_cm")
        if isinstance(Height, (int, float)) and 1.0 <= Height <= 40:
            Add("height", Rng.choice([f"How tall is the {N}?", f"What is the height of the {N} above the surface it stands on?"]), round(float(Height), 1))
        if Near(Object_):
            Range = math.hypot(X, Y)
            Add("range", Rng.choice([f"How far is the {N} from the robot's base, measured along the desk?", f"What is the distance along the desk from the robot's base to the {N}?"]), round(Range, 1))
            Limits = [Limit for Limit in WithinLimitsCm if abs(Range - Limit) >= WithinMarginCm and abs(Range - Limit) <= 20]
            if Limits:
                Limit = Rng.choice(Limits)
                Add("within", f"Is the {N} within {Limit} cm of the robot's base?", "yes" if Range < Limit else "no", ["yes", "no"])
            if abs(X) >= SideMarginCm:
                Add("side", f"Is the {N} on the robot's left or right side?", "left" if X > 0 else "right", ["left", "right"])
            Top = Object_.get("top_z") if isinstance(Object_.get("top_z"), (int, float)) else Object_["z"]
            Add("locate3d", Rng.choice([f"Where is the {N} in the robot's frame?", f"Give the position of the {N} in the robot's frame."]),
                {"x": int(round(X)), "y": int(round(Y)), "z": int(round(float(Top)))})
        Others = sorted(((math.dist((X, Y, float(Object_["z"])), (float(Other["x"]), float(Other["y"]), float(Other["z"]))), Name(Other))
                         for Other in Objects if Other is not Object_))
        if len(Others) >= 2 and Others[1][0] - Others[0][0] >= NearestMarginCm:
            Add("nearest", Rng.choice([f"Which object is closest to the {N}?", f"Of the other objects on the desk, which one is nearest to the {N}?"]),
                Others[0][1], [Other[1] for Other in Others])
    for Index, A in enumerate(Objects):
        for B in Objects[Index + 1:]:
            First, Second = (A, B) if Rng.random() < 0.5 else (B, A)
            P, Q = Name(First), Name(Second)
            Dx, Dy = float(First["x"]) - float(Second["x"]), float(First["y"]) - float(Second["y"])
            Distance = math.dist((float(First["x"]), float(First["y"]), float(First["z"])), (float(Second["x"]), float(Second["y"]), float(Second["z"])))
            Add("distance", Rng.choice([f"How far apart are the {P} and the {Q}, centre to centre?", f"What is the distance between the centre of the {P} and the centre of the {Q}?"]),
                round(Distance, 1))
            Gap = _Gap(First, Second)
            if Gap is not None and Gap >= 2.0:
                Add("gap", Rng.choice([f"How much free space is there between the nearest edges of the {P} and the {Q}?", f"How wide is the gap between the {P} and the {Q}, edge to edge?"]),
                    round(Gap, 1))
            if abs(Dx) >= SideMarginCm:
                Left = Rng.random() < 0.5
                Add("left_of", f"Which is farther to the robot's {'left' if Left else 'right'}: the {P} or the {Q}?", P if (Dx > 0) == Left else Q, [P, Q])
            if abs(Dy) >= DepthMarginCm:
                Close = Rng.random() < 0.5
                Add("nearer", f"Which is {'closer to' if Close else 'farther from'} the robot: the {P} or the {Q}?", P if (Dy < 0) == Close else Q, [P, Q])
            Heights = [Object_.get("height_cm") for Object_ in (First, Second)]
            if all(isinstance(Value, (int, float)) for Value in Heights) and abs(Heights[0] - Heights[1]) >= HeightMarginCm:
                Add("taller", f"Which is taller: the {P} or the {Q}?", P if Heights[0] > Heights[1] else Q, [P, Q])
    return Out


def _Pick(Items: list[dict[str, Any]], Count: int, Rng: random.Random) -> list[dict[str, Any]]:
    """Count questions of a frame, kinds in turn, so the many pair questions do not crowd out the rest."""
    ByKind: dict[str, list[dict[str, Any]]] = collections.defaultdict(list)
    for Item in Items:
        ByKind[Item["kind"]].append(Item)
    for Group in ByKind.values():
        Rng.shuffle(Group)
    Order = [Kind for Kind in Kinds if Kind in ByKind]
    Rng.shuffle(Order)
    Out: list[dict[str, Any]] = []
    while len(Out) < Count and any(ByKind[Kind] for Kind in Order):
        for Kind in Order:
            if ByKind[Kind] and len(Out) < Count:
                Out.append(ByKind[Kind].pop())
    return Out


def Collect(Root: Path | None = None, PerFrame: int = 8, TestPerFrame: int = 3, Seed: int = 0) -> list[dict[str, Any]]:
    """The rows for every usable /locate under Root, oldest first: PerFrame questions for a training day's frame,
    TestPerFrame for a test day's."""
    Root = Path(Root) if Root else ClancyData.CapturesRoot()
    Rows: list[dict[str, Any]] = []
    for Folder in sorted(Root.glob("20??-??-??")):
        Recording = Folder / "recording"
        Grounding = list(ClancyData.ReadJsonl(Recording / "grounding.jsonl"))
        if not Grounding:
            continue
        Times, Images = ClancyData._Images(Grounding)
        Mirrored = {Record.get("depth_seq") for Record in ClancyData.ReadJsonl(Recording / "ai.jsonl")
                    if Record.get("kind") == "app" and Record.get("type") == "vision" and Record.get("mirrored")}
        Split = ClancyData.Split(Folder.name)
        for Locate in Grounding:
            if Locate.get("kind") != "locate" or not Locate.get("ok") or not Locate.get("depth") or Locate.get("depth_seq") in Mirrored:
                continue
            Image = ClancyData._ImageFor(Locate, Times, Images)
            if Image is None or not (Recording / Image["image"]["image_file"]).is_file():
                continue
            Objects = _Usable(Locate)
            if not Objects:
                continue
            When = float(Locate.get("t") or 0)
            Rng = random.Random(f"{Seed}-{Folder.name}-{When:.3f}")
            for Number, Item in enumerate(_Pick(Questions(Objects, Rng), TestPerFrame if Split == "test" else PerFrame, Rng)):
                Shape = Form(Item["kind"])
                Rows.append({"id": f"{Folder.name}-{When:.3f}-qa{Number}", "image": str((Recording / Image["image"]["image_file"]).resolve()),
                             "prompt": Prompt(Item["question"], Shape), "answer": json.dumps({"answer": Item["want"]}), "kind": Item["kind"],
                             "form": Shape, "question": Item["question"], "want": Item["want"], "choices": Item["choices"], "day": Folder.name,
                             "split": Split, "tier": "spatial_qa", "source": "clancy-spatial-qa"})
    return Rows


def _Text(Value: Any) -> str:
    Words = str(Value).strip().lower().replace("_", " ").split()
    return " ".join(Words[1:] if Words[:1] == ["the"] else Words)


def Score(Reply: str | None, Row: dict[str, Any]) -> dict[str, Any]:
    """A reply scored against the row's measured answer: {"valid": the JSON asked for, "correct", "error_cm"?}.
    A number is right within 3 cm or 25%, a position within 5 cm on the desk, a name or word when it is the same."""
    Parsed = object_locator._extract_json_object(Reply or "")
    if Parsed is None or "answer" not in Parsed:
        return {"valid": False, "correct": False}
    Got, Want, Shape = Parsed["answer"], Row["want"], Row.get("form") or Form(Row["kind"])
    if Shape == "number":
        if isinstance(Got, str):
            try:
                Got = float(Got.lower().replace("cm", "").strip())
            except ValueError:
                return {"valid": False, "correct": False}
        if isinstance(Got, bool) or not isinstance(Got, (int, float)) or not math.isfinite(Got):
            return {"valid": False, "correct": False}
        Error = abs(float(Got) - float(Want))
        return {"valid": True, "correct": Error <= max(NumberToleranceCm, NumberToleranceShare * abs(float(Want))), "error_cm": round(Error, 2)}
    if Shape == "place":
        if not isinstance(Got, dict) or not all(isinstance(Got.get(Key), (int, float)) and not isinstance(Got.get(Key), bool) for Key in ("x", "y")):
            return {"valid": False, "correct": False}
        Error = math.hypot(float(Got["x"]) - Want["x"], float(Got["y"]) - Want["y"])
        return {"valid": True, "correct": Error <= PlaceToleranceCm, "error_cm": round(Error, 2)}
    if not isinstance(Got, str):
        return {"valid": False, "correct": False}
    return {"valid": True, "correct": _Text(Got) == _Text(Want)}


def Summary(Scores: list[dict[str, Any]]) -> dict[str, Any]:
    def One(Items: list[dict[str, Any]]) -> dict[str, Any]:
        Errors = [Item["error_cm"] for Item in Items if Item.get("error_cm") is not None]
        Latency = [Item["ms"] for Item in Items if Item.get("ms") is not None]
        return {"examples": len(Items), "accuracy": round(sum(1 for Item in Items if Item.get("correct")) / len(Items), 3) if Items else None,
                "valid_json_rate": round(sum(1 for Item in Items if Item.get("valid")) / len(Items), 3) if Items else None,
                "error_cm_median": round(statistics.median(Errors), 2) if Errors else None,
                "seconds_median": round(statistics.median(Latency) / 1000, 2) if Latency else None}
    Present = [*Kinds, *sorted({Item.get("kind") for Item in Scores if Item.get("kind") not in Kinds and Item.get("kind")})]
    return {**One(Scores), "by_kind": {Kind: One([Item for Item in Scores if Item.get("kind") == Kind]) for Kind in Present
                                       if any(Item.get("kind") == Kind for Item in Scores)}}


def Replay(Model: str, Rows: list[dict[str, Any]], Chat: Callable[[str, str, str], tuple[str, dict[str, Any]]] = SpatialGrounding.OllamaChat,
           Say=print, Scorer: Callable[[str | None, dict[str, Any]], dict[str, Any]] | None = None) -> list[dict[str, Any]]:
    """The model asked each row's question now, as the pointing stage asks its own (Ollama's JSON mode, no thinking).
    Scorer: another row scorer (MotionQa.Score for the motion rows), else this file's."""
    Scorer = Scorer or Score
    Scores = []
    for Number, Row in enumerate(Rows):
        Image = "data:image/jpeg;base64," + base64.b64encode(Path(Row["image"]).read_bytes()).decode()
        Started = time.time()
        try:
            Content, _ = Chat(Model, Row["prompt"], Image)
            Result = {**Scorer(Content, Row), "reply": (Content or "")[:200]}
        except Exception as Exc:  # a model that is not there, a timeout: counted, and the run goes on
            Result = {"valid": False, "correct": False, "error": f"{type(Exc).__name__}: {Exc}"}
        Result.update(id=Row["id"], kind=Row["kind"], ms=round((time.time() - Started) * 1000))
        Scores.append(Result)
        Say(f"{Number + 1}/{len(Rows)} {Row['kind']} {Row.get('question', '')} want {Row['want']}: {Result}")
    return Scores


def Export(Out: Path, Captures: Path | None = None, PerFrame: int = 8, TestPerFrame: int = 3, Seed: int = 0) -> dict[str, Any]:
    Out = Path(Out)
    Rows = Collect(Captures, PerFrame, TestPerFrame, Seed)
    Out.mkdir(parents=True, exist_ok=True)
    Report: dict[str, Any] = {"out": str(Out), "made": time.strftime("%Y-%m-%dT%H:%M:%S"), "captures": str(Captures or ClancyData.CapturesRoot()),
                              "per_frame": PerFrame, "test_per_frame": TestPerFrame, "seed": Seed}
    for Name in ("train", "test"):
        Items = [Row for Row in Rows if Row["split"] == Name]
        with open(Out / f"{Name}.jsonl", "w", encoding="utf-8") as File:
            File.writelines(json.dumps(Item) + "\n" for Item in Items)
        Report[Name] = {"rows": len(Items), "frames": len({Item["image"] for Item in Items}), "days": sorted({Item["day"] for Item in Items}),
                        "by_kind": dict(collections.Counter(Item["kind"] for Item in Items))}
    (Out / "summary.json").write_text(json.dumps(Report, indent=2), encoding="utf-8")
    return Report


def Main(Arguments: list[str] | None = None) -> int:
    Parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    Commands = Parser.add_subparsers(dest="command", required=True)
    Make = Commands.add_parser("export")
    Make.add_argument("--captures", type=Path, default=None)
    Make.add_argument("--out", type=Path, default=None)
    Make.add_argument("--per-frame", type=int, default=8)
    Make.add_argument("--test-per-frame", type=int, default=3)
    Make.add_argument("--seed", type=int, default=0)
    Check = Commands.add_parser("eval")
    Check.add_argument("--rows", type=Path, required=True)
    Check.add_argument("--replay", required=True, help="an Ollama model to ask now (loads it)")
    Check.add_argument("--limit", type=int, default=None)
    Check.add_argument("--out", type=Path, default=None)
    Args = Parser.parse_args(Arguments)
    if Args.command == "export":
        Report = Export(Args.out or ClancyData.OutputRoot() / "sft" / f"spatial-qa-{time.strftime('%Y%m%d-%H%M%S')}", Args.captures,
                        Args.per_frame, Args.test_per_frame, Args.seed)
        print(json.dumps(Report, indent=2))
        return 0 if Report["train"]["rows"] else 1
    Rows = list(ClancyData.ReadJsonl(Args.rows))
    Rows = Rows[:Args.limit] if Args.limit else Rows
    Scorer = None
    if any(Row.get("source") == "clancy-motion" for Row in Rows):  # MotionQa.py's rows: points, paths, fractions too
        import MotionQa
        Scorer = MotionQa.Score
    Scores = Replay(Args.replay, Rows, Scorer=Scorer)
    Report = {"made": time.strftime("%Y-%m-%dT%H:%M:%S"), "rows": str(Args.rows), "model": Args.replay, **Summary(Scores), "scores": Scores}
    Out = Args.out or ClancyData.OutputRoot() / "eval" / f"spatial-qa-{time.strftime('%Y%m%d-%H%M%S')}.json"
    Out.parent.mkdir(parents=True, exist_ok=True)
    Out.write_text(json.dumps(Report, indent=2), encoding="utf-8")
    print(json.dumps({Key: Value for Key, Value in Report.items() if Key != "scores"}, indent=2))
    print(f"Report: {Out}")
    return 0


if __name__ == "__main__":
    sys.exit(Main())
