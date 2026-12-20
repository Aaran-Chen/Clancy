"""Round 2's open datasets (FetchRound2.py) as question rows in the format SpatialQa.py and MotionQa.py already use:
{"id", "image", "prompt", "answer", "kind", "form", "want", "split", "source", ...}, the answer one line of strict JSON
({"answer": ...}), points on the 0-1000 grid. Every source keeps a held-out part: one image in twenty by a hash of
its name (a source's own test files where it has them), and the benchmarks are held out whole.

  python Round2Rows.py <source> [--raw <TrainingCache/r2-data/raw>] [--out <TrainingCache/r2-data/rows>] [--rows N] [--seed 0]
      sources: refspatial-sim, refspatial-2d, sat, robo2vlm, roboafford-list, roboafford,
               robospatial-home, qspatial, where2place, refspatial-bench, roboafford-eval
      writes <out>/<source>/train.jsonl, test.jsonl, summary.json (and images for sources that ship them inside parquet)

Forms: "letter" (a multiple-choice letter), "yesno", "number" (centimeters), "point" ([x, y]; scored inside "mask" when the
row has one, else within PointTolerance of "want"). Score() scores a reply against a row of any of them.
"""

from __future__ import annotations

import argparse
import ast
import hashlib
import io
import json
import math
import random
import re
import sys
from pathlib import Path
from typing import Any, Iterator

import ClancyData  # noqa: F401  (puts back end on the path)
import MotionQa
import SpatialQa

Cache = Path(__file__).resolve().parents[2] / "TrainingCache" / "r2-data"
Letters = "ABCDEFGH"
PointTolerance = 50.0     # of the 0-1000 grid, for a point with no mask to land in
Intro = "You answer spatial questions about the image."
Json = "Reply with ONLY one line of JSON, no prose, no code fences."
Formats = {
    "letter": 'The answer is the letter of the right option: {"answer": "A"}',
    "yesno": 'The answer is "yes" or "no": {"answer": "yes"}',
    "number": 'The answer is a number of centimeters: {"answer": 12}',
    "units": 'The answer is a number in the scene\'s units: {"answer": 1.25}',
    "word": 'The answer is one word from the options: {"answer": "glass"}',
    "point": MotionQa.Grid + '\nThe answer is one point: {"answer": [x, y]}',
}
Unit01 = re.compile(r"\(\s*(0|1|0?\.\d+|1\.0+)\s*,\s*(0|1|0?\.\d+|1\.0+)\s*\)")
FormatTail = re.compile(r"\s*(Your answer should be|Please answer|Answer yes or no|Format your answer)\b.*$", re.S | re.I)
Licenses = {"refspatial": "Apache-2.0", "sat": "MIT", "robo2vlm": "Apache-2.0", "roboafford": "CC-BY-4.0 (annotations); COCO images CC-BY 2.0 / CC-BY-SA 2.0 / public domain only",
            "robospatial-home": "Apache-2.0", "qspatial": "Apache-2.0", "where2place": "Apache-2.0", "refspatial-bench": "Apache-2.0", "roboafford-eval": "CC-BY-4.0",
            "spatialvlm-qa": "MIT", "trashnet": "MIT"}


def Ask(Question: str, Form: str, Note: str | None = None) -> str:
    return "\n".join([Intro, *([Note] if Note else []), f"Question: {Question}", Json, Formats[Form]])


def Held(Key: str) -> bool:
    return int(hashlib.sha1(Key.encode()).hexdigest(), 16) % 20 == 0


def GridText(Text: str) -> str:
    """Points written "(0.407, 0.852)" (shares of the image) as [407, 852] on the 0-1000 grid the prompts use."""
    return Unit01.sub(lambda Match: f"[{round(float(Match.group(1)) * 1000)}, {round(float(Match.group(2)) * 1000)}]", Text)


def Clean(Question: str) -> str:
    return " ".join(GridText(FormatTail.sub("", Question.replace("<image>", " "))).split())


def Points01(Text: str) -> list[tuple[float, float]]:
    return [(float(X), float(Y)) for X, Y in Unit01.findall(Text)]


def Row(Source: str, Id: str, Image: Path | str, Kind: str, Form: str, Question: str, Want: Any, Split: str, Note: str | None = None, **Extra: Any) -> dict[str, Any]:
    return {"id": f"{Source}-{Id}", "image": str(Image), "prompt": Ask(Question, Form, Note), "answer": json.dumps({"answer": Want}), "kind": Kind, "form": Form,
            "want": Want, "question": Question, "split": Split, "tier": "open_dataset", "source": Source, **Extra}


def PointRow(Source: str, Id: str, Image: Path | str, Kind: str, Question: str, Points: list[tuple[float, float]], Split: str, **Extra: Any) -> dict[str, Any]:
    X, Y = Points[0] if len(Points) == 1 else _Middle(Points)
    return Row(Source, Id, Image, Kind, "point", Question, [round(min(1, max(0, X)) * 1000), round(min(1, max(0, Y)) * 1000)], Split, **Extra)


def _Middle(Points: list[tuple[float, float]]) -> tuple[float, float]:
    Cx, Cy = sum(P[0] for P in Points) / len(Points), sum(P[1] for P in Points) / len(Points)
    return min(Points, key=lambda P: (P[0] - Cx) ** 2 + (P[1] - Cy) ** 2)


def _Index(Folder: Path) -> dict[str, Path]:
    return {File.name: File for File in Folder.rglob("*") if File.suffix.lower() in (".jpg", ".jpeg", ".png")}


def _Pairs(Item: dict[str, Any]) -> list[tuple[str, str]]:
    Turns = Item.get("conversations") or []
    return [(str(Q.get("value", "")), str(A.get("value", ""))) for Q, A in zip(Turns[0::2], Turns[1::2])]


def _SaveImage(Data: bytes, Folder: Path, Name: str) -> Path:
    Folder.mkdir(parents=True, exist_ok=True)
    Kind = ".png" if Data[:4] == b"\x89PNG" else ".jpg"
    Target = Folder / f"{Name}{Kind}"
    if not Target.exists():
        Target.write_bytes(Data)
    return Target


# ---- RefSpatial ---------------------------------------------------------------------------------------------------

def RefSpatialSim(Raw: Path, Out: Path, Rows: int, Rng: random.Random) -> Iterator[dict[str, Any]]:
    """The simulated tabletop scenes: one point per question (an object by rank or feature, a free spot at a direction
    and distance from an object, between two objects, at a table edge ...). Two questions per image."""
    Images = _Index(Raw / "refspatial" / "Simulator" / "image")
    Items = [Item for Item in json.loads((Raw / "refspatial" / "Simulator" / "metadata.json").read_text(encoding="utf-8")) if Item["image"][0] in Images]
    Rng.shuffle(Items)
    Made = 0
    for Item in Items:
        Pairs = [(Q, Points01(A)) for Q, A in _Pairs(Item)]
        Pairs = [(Q, P) for Q, P in Pairs if P]
        for Number, (Question, Points) in enumerate(Rng.sample(Pairs, min(2, len(Pairs)))):
            Free = re.search(r"free|vacant|unoccupied|blank|empty|spot|location|region|area", Clean(Question), re.I) is not None
            yield PointRow("refspatial-sim", f"{Item['id']}-{Number}", Images[Item["image"][0]], "free_space_point" if Free else "object_point", Clean(Question), Points,
                           "test" if Held(Item["id"]) else "train")
            Made += 1
        if Made >= Rows:
            return


Metric = re.compile(r"(\d+(?:\.\d+)?)\s*(centimeters|cm|meters|inches|feet)\b")
ToCm = {"centimeters": 1.0, "cm": 1.0, "meters": 100.0, "inches": 2.54, "feet": 30.48}


def RefSpatial2D(Raw: Path, Out: Path, Rows: int, Rng: random.Random) -> Iterator[dict[str, Any]]:
    """The 2D part (OpenImages photos whose images were fetched): multiple-choice relations and depth order (letter), an
    object's location (point), and distances up to 3 m (number; its depth is estimated, so these are rough)."""
    Images = _Index(Raw / "refspatial" / "2D" / "image")
    Share = {"letter": 0.6, "point": 0.25, "number": 0.15}
    Made = {Form: 0 for Form in Share}
    for File in ("choice_qa.json", "reasoning_template_qa.json"):
        Items = [Item for Item in json.loads((Raw / "refspatial" / "2D" / File).read_text(encoding="utf-8")) if Item["image"][0] in Images]
        Rng.shuffle(Items)
        for Item in Items:
            Split, Image, Picked = "test" if Held(Item["id"]) else "train", Images[Item["image"][0]], set()
            Pairs = _Pairs(Item)
            Rng.shuffle(Pairs)
            for Question, Answer in Pairs:
                Letter = re.match(r"\(([A-H])\)", Answer)
                Distance = Metric.search(Answer) if re.search(r"\b(how far|how close|distance)\b", Question, re.I) and "camera frame" not in Question else None
                Points = Points01(Answer) if "2D location" in Question else []
                if File == "choice_qa.json" and Letter and re.search(r"\(A\)", Question) and "letter" not in Picked and Made["letter"] < Rows * Share["letter"]:
                    Form, New = "letter", Row("refspatial-2d", f"{Item['id']}-c", Image, "relation_choice", "letter", Clean(Question), Letter.group(1), Split)
                elif Points and "point" not in Picked and Made["point"] < Rows * Share["point"]:
                    Form, New = "point", PointRow("refspatial-2d", f"{Item['id']}-p", Image, "object_point", Clean(Question), Points, Split)
                elif Distance and "number" not in Picked and Made["number"] < Rows * Share["number"] and float(Distance.group(1)) * ToCm[Distance.group(2)] <= 300:
                    Form, New = "number", Row("refspatial-2d", f"{Item['id']}-d", Image, "distance_estimated", "number", Clean(Question) + " Answer in centimeters.",
                                              round(float(Distance.group(1)) * ToCm[Distance.group(2)], 1), Split)
                else:
                    continue
                Picked.add(Form)
                Made[Form] += 1
                yield New
            if sum(Made.values()) >= Rows:
                return


# ---- SAT, Robo2VLM: multiple choice ---------------------------------------------------------------------------------

def _Options(Question: str, Options: list[str], Right: str, Rng: random.Random) -> tuple[str, str] | None:
    Options = [str(Option) for Option in Options][:len(Letters)]
    if Right not in Options or len(Options) < 2:
        return None
    Rng.shuffle(Options)
    return Question.strip() + " " + " ".join(f"({Letters[Index]}) {Option}" for Index, Option in enumerate(Options)), Letters[Options.index(Right)]


def Sat(Raw: Path, Out: Path, Rows: int, Rng: random.Random) -> Iterator[dict[str, Any]]:
    """SAT's static split (one synthetic indoor image, a multiple-choice spatial question). Counting questions are a
    tenth at most. Its validation and test splits ask about two images at once and are not used."""
    import pyarrow.parquet as pq
    File = pq.ParquetFile(Raw / "sat" / "SAT_static.parquet")
    Wanted = set(Rng.sample(range(File.metadata.num_rows), min(File.metadata.num_rows, Rows * 3)))
    Made, Counting, Offset = 0, 0, 0
    for Batch in File.iter_batches(batch_size=512):
        Size = Batch.num_rows
        Take = [Index for Index in range(Size) if Offset + Index in Wanted]
        Offset += Size
        if not Take:
            continue
        for Item in Batch.take(Take).to_pylist():
            if len(Item["image_bytes"]) != 1:
                continue
            IsCount = Item["question"].lower().startswith("how many")
            if IsCount and Counting >= Rows * 0.1:
                continue
            Asked = _Options(Item["question"], Item["answers"], Item["correct_answer"], Rng)
            if Asked is None:
                continue
            Data = Item["image_bytes"][0]
            Name = hashlib.sha1(Data).hexdigest()
            Image = _SaveImage(Data, Out / "sat" / "images", Name)
            Counting += IsCount
            Made += 1
            yield Row("sat", f"{Name[:12]}-{Made}", Image, "count" if IsCount else "spatial_choice", "letter", Asked[0], Asked[1], "test" if Held(Name) else "train")
            if Made >= Rows:
                return


def Robo2Vlm(Raw: Path, Out: Path, Rows: int, Rng: random.Random) -> Iterator[dict[str, Any]]:
    """Robo2VLM-1's questions on real robot frames (its train shards -> train, its test shard -> test)."""
    import pyarrow.parquet as pq
    Files = sorted((Raw / "robo2vlm" / "data").glob("*.parquet"))
    for File in Files:
        Split = "test" if File.name.startswith("test") else "train"
        Share = max(1, int(Rows * (0.12 if Split == "test" else 0.88 / max(1, sum(1 for F in Files if F.name.startswith("train"))))))
        Table = pq.ParquetFile(File)
        Wanted = set(Rng.sample(range(Table.metadata.num_rows), min(Table.metadata.num_rows, Share)))
        Offset = 0
        for Batch in Table.iter_batches(batch_size=256):
            Take = [Index for Index in range(Batch.num_rows) if Offset + Index in Wanted]
            Offset += Batch.num_rows
            for Item in (Batch.take(Take).to_pylist() if Take else []):
                try:
                    Options = [str(Option) for Option in ast.literal_eval(Item["choices"])]
                    Right = Options[int(Item["correct_answer"])]
                except (ValueError, SyntaxError, IndexError, TypeError):
                    continue
                Asked = _Options(Item["question"], Options, Right, Rng)
                Data = (Item["image"] or {}).get("bytes")
                if Asked is None or not Data:
                    continue
                Image = _SaveImage(Data, Out / "robo2vlm" / "images", re.sub(r"[^\w.-]", "_", str(Item["id"]))[:120])
                yield Row("robo2vlm", str(Item["id"]), Image, "robot_choice", "letter", Asked[0], Asked[1], Split)


# ---- RoboAfford: affordance points on COCO images (open-licensed ones only) ----------------------------------------------

def _Afford(Raw: Path) -> Iterator[tuple[dict[str, Any], str, list[tuple[float, float]]]]:
    Pixels = re.compile(r"\(\s*(-?[\d.]+)\s*,\s*(-?[\d.]+)\s*\)")
    for Item in json.loads((Raw / "roboafford" / "object_affordance_prediction_absxy_561K.json").read_text(encoding="utf-8")):
        for Question, Answer in _Pairs(Item):
            if "(x1, y1, x2, y2)" in Question:   # the bounding-box form of the same question
                continue
            Points = [(float(X), float(Y)) for X, Y in Pixels.findall(Answer)]
            if Points:
                yield Item, Question, Points


def RoboAffordList(Raw: Path, Out: Path, Rows: int, Rng: random.Random) -> Iterator[dict[str, Any]]:
    """The COCO files the affordance questions name, for FetchRound2.py coco-subset (it keeps the open-licensed ones)."""
    for Name in sorted({str(Item["image"]) for Item, _, _ in _Afford(Raw)}):
        yield {"coco_file": Name, "split": "train"}


def RoboAfford(Raw: Path, Out: Path, Rows: int, Rng: random.Random) -> Iterator[dict[str, Any]]:
    """Affordance points (the part to hold, the object to use) on the fetched COCO images, at most two per image."""
    from PIL import Image as Pil
    Kept = json.loads((Raw / "coco" / "kept.json").read_text(encoding="utf-8"))
    Seen: dict[str, int] = {}
    Every = [(Item, Question, Points) for Item, Question, Points in _Afford(Raw) if str(Item["image"]) in Kept]
    Rng.shuffle(Every)
    Made = 0
    for Item, Question, Points in Every:
        Name = str(Item["image"])
        if Seen.get(Name, 0) >= 2:
            continue
        File = Raw / "coco" / Name
        try:
            with Pil.open(File) as Opened:
                Width, Height = Opened.size
        except OSError:
            continue
        Seen[Name] = Seen.get(Name, 0) + 1
        Made += 1
        yield PointRow("roboafford", f"{Item['id']}-{Seen[Name]}", File, "affordance_point", Clean(Question), [(X / Width, Y / Height) for X, Y in Points],
                       "test" if Held(Name) else "train", coco_license=FetchLicense(Kept[Name]))
        if Made >= Rows:
            return


def FetchLicense(Id: int) -> str:
    import FetchRound2
    return FetchRound2.CocoOpen.get(int(Id), "?")


# ---- benchmarks: held out whole -----------------------------------------------------------------------------------------

def RoboSpatialHome(Raw: Path, Out: Path, Rows: int, Rng: random.Random) -> Iterator[dict[str, Any]]:
    import pandas as pd
    for File in sorted((Raw / "robospatial-home" / "data").glob("*.parquet")):
        for Number, Item in enumerate(pd.read_parquet(File).to_dict("records")):
            Kind = str(Item["category"])
            Image = _SaveImage(Item["img"]["bytes"], Out / "robospatial-home" / "images", f"{Kind}-{Number}")
            if Kind == "context":
                Mask = _SaveImage(Item["mask"]["bytes"], Out / "robospatial-home" / "masks", f"{Kind}-{Number}")
                yield PointRow("robospatial-home", f"{Kind}-{Number}", Image, "context_point", Clean(str(Item["question"])), Points01(str(Item["answer"])), "test", mask=str(Mask))
            else:
                yield Row("robospatial-home", f"{Kind}-{Number}", Image, Kind, "yesno", Clean(str(Item["question"])), str(Item["answer"]).strip().lower(), "test")


def QSpatial(Raw: Path, Out: Path, Rows: int, Rng: random.Random) -> Iterator[dict[str, Any]]:
    import pandas as pd
    Units = {"cm": 1.0, "centimeter": 1.0, "centimeters": 1.0, "m": 100.0, "meter": 100.0, "meters": 100.0, "inch": 2.54, "inches": 2.54, "in": 2.54,
             "foot": 30.48, "feet": 30.48, "ft": 30.48, "mm": 0.1}
    for File in sorted((Raw / "qspatial" / "data").glob("QSpatial_plus-*.parquet")):
        for Number, Item in enumerate(pd.read_parquet(File).to_dict("records")):
            Scale = Units.get(str(Item["answer_unit"]).strip().lower())
            if Scale is None:
                continue
            Image = _SaveImage(Item["image"]["bytes"], Out / "qspatial" / "images", f"q-{Number}")
            yield Row("qspatial", str(Number), Image, "measured_distance", "number", Clean(str(Item["question"])) + " Answer in centimeters.",
                      round(float(Item["answer_value"]) * Scale, 1), "test", question_type=str(Item["question_type"]))


def Where2Place(Raw: Path, Out: Path, Rows: int, Rng: random.Random) -> Iterator[dict[str, Any]]:
    Folder = Raw / "where2place"
    for Number, Line in enumerate((Folder / "point_questions.jsonl").read_text(encoding="utf-8").splitlines()):
        Item = json.loads(Line)
        Image = Folder / "images" / str(Item["image"])
        Mask = next((File for File in (Folder / "masks").glob(Path(str(Item["image"])).stem + ".*")), None)
        if Image.is_file() and Mask is not None:
            Question = Clean(str(Item.get("text") or Item.get("question") or ""))
            yield _MaskOnly(PointRow("where2place", str(Number), Image, "free_space_point", Question, [(0.5, 0.5)], "test", mask=str(Mask)))


def _MaskOnly(Wanted: dict[str, Any]) -> dict[str, Any]:
    Wanted["want"], Wanted["answer"] = None, ""    # no single right point: the mask decides
    return Wanted


def RefSpatialBench(Raw: Path, Out: Path, Rows: int, Rng: random.Random) -> Iterator[dict[str, Any]]:
    for Folder in sorted(Item for Item in (Raw / "refspatial-bench").iterdir() if (Item / "question.json").is_file()):
        for Item in json.loads((Folder / "question.json").read_text(encoding="utf-8")):
            Image, Mask = Folder / str(Item["rgb_path"]), Folder / str(Item["mask_path"])
            if Image.is_file() and Mask.is_file():
                yield _MaskOnly(PointRow("refspatial-bench", f"{Folder.name}-{Item['id']}", Image, f"{str(Item.get('category') or Folder.name).lower()}_point",
                                         Clean(str(Item["prompt"])), [(0.5, 0.5)], "test", mask=str(Mask), step=Item.get("step")))


def RoboAffordEval(Raw: Path, Out: Path, Rows: int, Rng: random.Random) -> Iterator[dict[str, Any]]:
    """Its two affordance categories; the third (spatial affordance) is Where2Place again and is left to that source."""
    Folder = Raw / "roboafford-eval"
    for Number, Item in enumerate(json.loads((Folder / "annotations_normxy.json").read_text(encoding="utf-8"))):
        Image = Folder / "images" / str(Item.get("img") or Item.get("image") or "")
        Mask = Folder / "masks" / str(Item.get("mask") or Item.get("mask_path") or "")
        Kind = str(Item.get("category") or Item.get("task") or "affordance").lower().replace(" ", "_")
        if not Image.is_file() or not Mask.is_file() or "spatial" in Kind:
            continue
        yield _MaskOnly(PointRow("roboafford-eval", str(Number), Image, Kind, Clean(str(Item.get("question") or Item.get("text") or "")), [(0.5, 0.5)], "test", mask=str(Mask)))


# ---- spatialvlm_qa (synthetic Blender scenes, exact metric answers) and TrashNet (waste by material) -----------------------

UnitsNote = "The scene is measured in its own units (an object is one to two units across), not centimeters: answer in those units."
FirstNumber = re.compile(r"(-?\d+(?:\.\d+)?)")


def SpatialVlmQa(Raw: Path, Out: Path, Rows: int, Rng: random.Random) -> Iterator[dict[str, Any]]:
    """Distances (straight, horizontal, vertical) and widths as numbers in scene units, front/behind as yes/no. At most
    three questions per image; an image is held out by the hash of its bytes."""
    import pyarrow.parquet as pq
    Files = sorted((Raw / "spatialvlm-qa" / "data").glob("*.parquet"))
    Rng.shuffle(Files)
    Made, PerImage = 0, {}
    for File in Files:
        for Item in pq.read_table(File).to_pylist():
            Question, Answer, Data = str(Item["question"]), str(Item["answer"]).strip(), (Item["image"] or {}).get("bytes")
            if not Data:
                continue
            Name = hashlib.sha1(Data).hexdigest()
            if PerImage.get(Name, 0) >= 3 or Rng.random() < 0.6:
                continue
            Split = "test" if Held(Name) else "train"
            if re.search(r"\b(distance|distant|far|apart|wide|width)\b", Question, re.I):
                Number = FirstNumber.search(Answer)
                if not Number:
                    continue
                Kind = "width" if re.search(r"\bwide|width\b", Question, re.I) else "vertical_distance" if re.search(r"vertical", Question, re.I) else \
                    "horizontal_distance" if re.search(r"horizontal", Question, re.I) else "distance"
                New = Row("spatialvlm-qa", f"{Name[:12]}-{PerImage.get(Name, 0)}", _SaveImage(Data, Out / "spatialvlm-qa" / "images", Name), Kind, "units",
                          Question, float(Number.group(1)), Split, Note=UnitsNote)
            elif re.match(r"(yes|no)\b", Answer, re.I):
                New = Row("spatialvlm-qa", f"{Name[:12]}-{PerImage.get(Name, 0)}", _SaveImage(Data, Out / "spatialvlm-qa" / "images", Name), "front_behind", "yesno",
                          Question, Answer[:3].lower().strip(".,"), Split, Note="Front and behind are as seen from the camera.")
            else:
                continue
            PerImage[Name] = PerImage.get(Name, 0) + 1
            Made += 1
            yield New
            if Made >= Rows:
                return


TrashNetMaterials = {"cardboard": "cardboard", "glass": "glass", "metal": "metal", "paper": "paper", "plastic": "plastic", "trash": "other"}


def TrashNet(Raw: Path, Out: Path, Rows: int, Rng: random.Random) -> Iterator[dict[str, Any]]:
    """One question per photo: what the piece of waste is made of (cardboard, glass, metal, paper, plastic, other)."""
    import zipfile
    with zipfile.ZipFile(Raw / "trashnet" / "dataset-resized.zip") as Archive:
        Names = [Name for Name in Archive.namelist() if Name.startswith("dataset-resized/") and Name.lower().endswith(".jpg") and Name.count("/") == 2]
        Rng.shuffle(Names)
        for Name in Names[:Rows]:
            Folder = Name.split("/")[1]
            if Folder not in TrashNetMaterials:
                continue
            Image = _SaveImage(Archive.read(Name), Out / "trashnet" / "images", Path(Name).stem)
            Options = "cardboard, glass, metal, paper, plastic, or other (food waste, wrappers, mixed materials)"
            yield Row("trashnet", Path(Name).stem, Image, "waste_material", "word", f"This is a piece of waste. What is it mainly made of: {Options}?",
                      TrashNetMaterials[Folder], "test" if Held(Name) else "train")


Sources = {"spatialvlm-qa": SpatialVlmQa, "trashnet": TrashNet, "refspatial-sim": RefSpatialSim, "refspatial-2d": RefSpatial2D, "sat": Sat, "robo2vlm": Robo2Vlm, "roboafford-list": RoboAffordList, "roboafford": RoboAfford,
           "robospatial-home": RoboSpatialHome, "qspatial": QSpatial, "where2place": Where2Place, "refspatial-bench": RefSpatialBench, "roboafford-eval": RoboAffordEval}


# ---- scoring ---------------------------------------------------------------------------------------------------------------

def InMask(Mask: str, Point: list[float]) -> bool:
    from PIL import Image as Pil
    with Pil.open(Mask) as Opened:
        Grey = Opened.convert("L")
        X = min(Grey.width - 1, max(0, int(Point[0] / 1000 * Grey.width)))
        Y = min(Grey.height - 1, max(0, int(Point[1] / 1000 * Grey.height)))
        return Grey.getpixel((X, Y)) > 127


def Score(Reply: str | None, Item: dict[str, Any]) -> dict[str, Any]:
    """A reply against a row of any form: {"valid", "correct", "error_cm" | "error_grid"?}."""
    import object_locator
    Form = Item.get("form")
    Parsed = object_locator._extract_json_object(Reply or "")
    Got = Parsed.get("answer") if isinstance(Parsed, dict) else None
    if Form == "letter":
        Match = re.search(r"[A-H]", str(Got).upper()) if isinstance(Got, str) else None
        return {"valid": Match is not None, "correct": Match is not None and Match.group(0) == Item["want"]}
    if Form == "word":
        return {"valid": isinstance(Got, str), "correct": isinstance(Got, str) and Got.strip().lower() == str(Item["want"]).lower()}
    if Form == "units":   # 25% of the true value, or 0.05 units for the near-zero ones
        Ok = isinstance(Got, (int, float)) and not isinstance(Got, bool) and math.isfinite(Got)
        return {"valid": Ok, "correct": Ok and abs(Got - Item["want"]) <= max(0.05, 0.25 * abs(Item["want"]))}
    if Form == "point" and Item.get("mask"):
        Ok = isinstance(Got, (list, tuple)) and len(Got) == 2 and all(isinstance(Part, (int, float)) and not isinstance(Part, bool) and math.isfinite(Part) for Part in Got)
        return {"valid": bool(Ok), "correct": bool(Ok) and InMask(Item["mask"], Got)}
    if Form == "point":
        Result = MotionQa.Score(Reply, Item)
        return {**Result, "correct": Result.get("valid", False) and Result.get("error_grid", 1e9) <= PointTolerance}
    return SpatialQa.Score(Reply, {**Item, "form": "number" if Form == "number" else "yesno"})


def Export(Source: str, Raw: Path, Out: Path, Rows: int, Seed: int = 0) -> dict[str, Any]:
    Made = list(Sources[Source](Raw, Out, Rows, random.Random(f"{Seed}-{Source}")))
    Folder = Out / Source
    Folder.mkdir(parents=True, exist_ok=True)
    Summary: dict[str, Any] = {"source": Source, "license": Licenses.get(Source.replace("-sim", "").replace("-2d", "").replace("-list", "")), "seed": Seed}
    for Split in ("train", "test"):
        Part = [Item for Item in Made if Item["split"] == Split]
        with open(Folder / f"{Split}.jsonl", "w", encoding="utf-8") as File:
            File.writelines(json.dumps(Item) + "\n" for Item in Part)
        Summary[Split] = {"rows": len(Part), "images": len({Item.get("image") for Item in Part}),
                          "by_kind": {Kind: sum(1 for Item in Part if Item.get("kind") == Kind) for Kind in sorted({str(Item.get("kind")) for Item in Part})}}
    (Folder / "summary.json").write_text(json.dumps(Summary, indent=2), encoding="utf-8")
    return Summary


def Main(Arguments: list[str] | None = None) -> int:
    Parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    Parser.add_argument("source", choices=sorted(Sources))
    Parser.add_argument("--raw", type=Path, default=Cache / "raw")
    Parser.add_argument("--out", type=Path, default=Cache / "rows")
    Parser.add_argument("--rows", type=int, default=4000)
    Parser.add_argument("--seed", type=int, default=0)
    Args = Parser.parse_args(Arguments)
    print(json.dumps(Export(Args.source, Args.raw, Args.out, Args.rows, Args.seed), indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(Main())
