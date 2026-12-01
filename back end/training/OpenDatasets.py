"""Open datasets for Clancy's pointing model and VLA work: what they are, where they come from, and converters into
the pointing rows ExportPointingSft.py writes (training/README.md, step 1). NOTHING HERE DOWNLOADS ANYTHING: this file
has no network code. Each entry's "download" line is for Aaran to run after he approves it; the converters read the
local copy. Checked against each dataset's page on 2026-11-17 (sizes and licenses as the pages state them).

  python OpenDatasets.py                                   the catalog: name, source, license, size, what for
  python OpenDatasets.py robopoint <folder> <out.jsonl>    convert a downloaded copy (pixmo, refspatial, openspaces too)

Rows for pointing: {"image", "prompt" (SpatialGrounding.Prompt), "answer" (its strict JSON), "phrase", "point",
"source"}; ExportPointingSft.py --mix takes them. OpenSpaces is spatial question answering, not pointing: its rows are
LLaMA-Factory ShareGPT rows ("messages", "images") to add as their own dataset.
"""

from __future__ import annotations

import ast
import json
import re
import sys
from pathlib import Path
from typing import Any, Iterator

import ClancyData

import SpatialGrounding  # noqa: E402

Catalog: list[dict[str, Any]] = [
    {"name": "RoboPoint", "kind": "dataset", "repo": "wentao-yuan/robopoint-data",
     "url": "https://huggingface.co/datasets/wentao-yuan/robopoint-data", "license": "Apache-2.0 (as the dataset page lists it)",
     "size": "291 GB in all (1,432K image-question pairs); the annotation JSON plus only the object- and region-reference image parts is far less",
     "for": "pointing: object and free-space reference, answers are points normalized 0-1",
     "download": "huggingface-cli download wentao-yuan/robopoint-data --repo-type dataset --local-dir <folder> --include robopoint_1432k.json \"images/object_ref*\" \"images/region_ref*\""},
    {"name": "PixMo-Points", "kind": "dataset", "repo": "allenai/pixmo-points",
     "url": "https://huggingface.co/datasets/allenai/pixmo-points", "license": "ODC-BY-1.0 (research and educational use, per its card)",
     "size": "198 MB of parquet (2.38M point rows); the images are URLs fetched one by one (tens of GB, some links dead; each row has its SHA-256)",
     "for": "pointing and counting, including rows with no instance (count 0): real negatives",
     "download": "huggingface-cli download allenai/pixmo-points --repo-type dataset --local-dir <folder>  (then fetch each image_url into <folder>/images/<image_sha256>.jpg, checking the hash)"},
    {"name": "RefSpatial", "kind": "dataset", "repo": "BAAI/RefSpatial",
     "url": "https://huggingface.co/datasets/BAAI/RefSpatial", "license": "gated: accept its terms on the page first; read its license there before use",
     "size": "not verified (the page needs a signed-in account); large: 2D, 3D and simulated parts, download only the 2D part",
     "for": "pointing with spatial relations (left of, behind, the free space between ...)",
     "download": "huggingface-cli login, accept the terms on the page, then: huggingface-cli download BAAI/RefSpatial --repo-type dataset --local-dir <folder> --include \"2D/*\""},
    {"name": "OpenSpaces (Open-Spatial-style QA)", "kind": "dataset", "repo": "remyxai/OpenSpaces",
     "url": "https://huggingface.co/datasets/remyxai/OpenSpaces", "license": "Apache-2.0",
     "size": "10.3k rows (9.26k train, 1.03k test), images in the parquet; small (well under 5 GB, not measured)",
     "for": "spatial question answering (left/right, above/below, distances, sizes), VQASynth-made",
     "download": "huggingface-cli download remyxai/OpenSpaces --repo-type dataset --local-dir <folder>"},
    {"name": "SO-101 pick and place", "kind": "lerobot dataset", "repo": "lerobot/svla_so101_pickplace",
     "url": "https://huggingface.co/datasets/lerobot/svla_so101_pickplace", "license": "Apache-2.0",
     "size": "86.1 MB: 50 episodes, 11,939 frames, 30 fps, cameras 'up' and 'side', LeRobot v2.1",
     "for": "VLA fine-tuning beside Clancy's own successes (LeRobotExport.py)",
     "download": "huggingface-cli download lerobot/svla_so101_pickplace --repo-type dataset --local-dir <folder>"},
    {"name": "SmolVLA community pretraining set", "kind": "lerobot dataset", "repo": "HuggingFaceVLA/community_dataset_v1",
     "url": "https://huggingface.co/datasets/HuggingFaceVLA/community_dataset_v1", "license": "Apache-2.0",
     "size": "119.3 GB by its statistics table (the sidebar says 259 GB): 128 datasets, 11,132 episodes, about 5.1M frames, SO-100",
     "for": "only if SmolVLA is pretrained further; fine-tuning starts from lerobot/smolvla_base, which already saw it",
     "download": "not needed for fine-tuning"},
    {"name": "SmolVLA base", "kind": "model", "repo": "lerobot/smolvla_base",
     "url": "https://huggingface.co/lerobot/smolvla_base", "license": "Apache-2.0", "size": "0.5B parameters (about 1-2 GB)",
     "for": "the VLA to fine-tune for a learned skill (SkillPolicy.py)",
     "download": "fetched by lerobot on first use, or: huggingface-cli download lerobot/smolvla_base"},
    {"name": "Qwen3-VL-8B-Instruct", "kind": "model", "repo": "Qwen/Qwen3-VL-8B-Instruct",
     "url": "https://huggingface.co/Qwen/Qwen3-VL-8B-Instruct", "license": "Apache-2.0",
     "size": "9B parameters, about 18 GB in BF16 (the QLoRA run loads it 4-bit); needs a transformers recent enough for Qwen3-VL",
     "for": "the ~8B pointer to fine-tune (recipes/pointer_8b_qlora.yaml)",
     "download": "huggingface-cli download Qwen/Qwen3-VL-8B-Instruct --local-dir <folder>"},
]

PointPattern = re.compile(r"\(\s*(-?[\d.]+)\s*,\s*(-?[\d.]+)\s*\)")


def _Nearest(Points: list[tuple[float, float]]) -> tuple[float, float]:
    """Of several points on one target, the one nearest their middle (a listed point, so it lies on the target)."""
    Cx = sum(Point[0] for Point in Points) / len(Points)
    Cy = sum(Point[1] for Point in Points) / len(Points)
    return min(Points, key=lambda Point: (Point[0] - Cx) ** 2 + (Point[1] - Cy) ** 2)


def PointRow(Image: Path | str, Phrase: str, Point01: tuple[float, float] | None, Source: str, Extra: dict[str, Any] | None = None) -> dict[str, Any]:
    """One pointing row in the stage's own words: the prompt it asks and the JSON it reads back."""
    Grid = None if Point01 is None else [int(round(min(1, max(0, Point01[0])) * 1000)), int(round(min(1, max(0, Point01[1])) * 1000))]
    Spot = None if Grid is None else {"point": Grid, "confidence": 1.0}
    return {"image": str(Image), "prompt": SpatialGrounding.Prompt(Phrase), "answer": json.dumps({"target": Spot, "grasp": Spot}),
            "phrase": Phrase, "point": Grid, "tier": "open_dataset", "source": Source, **(Extra or {})}


def RoboPoint(Folder: Path) -> Iterator[dict[str, Any]]:
    """robopoint_1432k.json (LLaVA-style conversations; answers like "[(0.461, 0.527), ...]", normalized 0-1) with its
    images extracted under Folder/images. Only rows whose image is on disk; the formatting sentence is dropped."""
    Folder = Path(Folder)
    for Item in json.loads((Folder / "robopoint_1432k.json").read_text(encoding="utf-8")):
        Image = Folder / "images" / str(Item.get("image", ""))
        if not Item.get("image") or not Image.is_file():
            continue
        Turns = Item.get("conversations") or []
        for Ask, Reply in zip(Turns[0::2], Turns[1::2]):
            Points = [(float(X), float(Y)) for X, Y in PointPattern.findall(str(Reply.get("value", "")))]
            if not Points or not all(0 <= X <= 1 and 0 <= Y <= 1 for X, Y in Points):
                continue
            Question = str(Ask.get("value", "")).replace("<image>", " ")
            Question = re.split(r"\s*Your answer should\b", Question)[0]
            Phrase = " ".join(Question.split()).rstrip(".")[:300]
            if Phrase:
                yield PointRow(Image, Phrase, _Nearest(Points), "robopoint", {"id": Item.get("id")})


def PixmoPoints(Folder: Path, MaxRows: int | None = None) -> Iterator[dict[str, Any]]:
    """The parquet rows (image_url, image_sha256, points, count, label) whose image was fetched to
    Folder/images/<image_sha256>.<ext>. Points are read as percent of the image (0-100) when every one is within 100,
    else as pixels (its card says pixels; its viewer shows 0-100 values: both are handled). Count 0: target null."""
    import pandas as pd
    from PIL import Image as PilImage
    Images = {File.stem: File for File in (Path(Folder) / "images").glob("*.*")}
    Done = 0
    for File in sorted(Path(Folder).rglob("*.parquet")):
        for Item in pd.read_parquet(File).itertuples(index=False):
            Picture = Images.get(str(Item.image_sha256))
            if Picture is None:
                continue
            Points = [(float(Point["x"]), float(Point["y"])) for Point in (Item.points if Item.points is not None else [])]
            if Points and all(X <= 100 and Y <= 100 for X, Y in Points):
                Scaled = [(X / 100, Y / 100) for X, Y in Points]
            elif Points:
                with PilImage.open(Picture) as Opened:
                    Width, Height = Opened.size
                Scaled = [(X / Width, Y / Height) for X, Y in Points]
            else:
                Scaled = []
            Count = Item.count if isinstance(Item.count, (int, float)) and Item.count == Item.count else len(Points)  # NaN in some rows
            yield PointRow(Picture, str(Item.label), _Nearest(Scaled) if Scaled else None, "pixmo-points", {"count": int(Count)})
            Done += 1
            if MaxRows and Done >= MaxRows:
                return


def RefSpatial(Folder: Path, Annotations: str = "**/*.json", ImageKey: str = "image", QuestionKeys: tuple[str, ...] = ("prompt", "question", "instruction"),
               AnswerKeys: tuple[str, ...] = ("answer", "points", "gt")) -> Iterator[dict[str, Any]]:
    """RefSpatial's 2D part, read generically because its layout could not be checked (the page is gated): every JSON
    list of records with an image path and a question, whose answer holds points as "(x, y)" pairs normalized 0-1
    (the RoboPoint convention its paper follows). Check a few converted rows against their images after download."""
    for File in sorted(Path(Folder).glob(Annotations)):
        try:
            Items = json.loads(File.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        for Item in Items if isinstance(Items, list) else []:
            if not isinstance(Item, dict):
                continue
            Image = File.parent / str(Item.get(ImageKey, ""))
            Question = next((str(Item[Key]) for Key in QuestionKeys if Item.get(Key)), "")
            Answer = next((Item[Key] for Key in AnswerKeys if Item.get(Key) is not None), None)
            if not Image.is_file() or not Question or Answer is None:
                continue
            Text = Answer if isinstance(Answer, str) else json.dumps(Answer)
            Points = [(float(X), float(Y)) for X, Y in PointPattern.findall(Text)]
            if not Points:
                try:
                    Parsed = ast.literal_eval(Text)
                    Points = [(float(Point[0]), float(Point[1])) for Point in Parsed if len(Point) == 2]
                except (ValueError, SyntaxError, TypeError):
                    Points = []
            if Points and all(0 <= X <= 1 and 0 <= Y <= 1 for X, Y in Points):
                yield PointRow(Image, " ".join(Question.replace("<image>", " ").split())[:300], _Nearest(Points), "refspatial")


def OpenSpaces(Folder: Path, ImageOut: Path) -> Iterator[dict[str, Any]]:
    """Spatial QA rows (parquet: "images", "messages") as LLaMA-Factory ShareGPT rows, the images written to ImageOut."""
    import pandas as pd
    ImageOut = Path(ImageOut)
    ImageOut.mkdir(parents=True, exist_ok=True)
    for File in sorted(Path(Folder).rglob("*.parquet")):
        for Number, Item in enumerate(pd.read_parquet(File).itertuples(index=False)):
            Paths = []
            for Index, Picture in enumerate(Item.images if Item.images is not None else []):
                Data = Picture.get("bytes") if isinstance(Picture, dict) else Picture
                if not Data:
                    continue
                Target = ImageOut / f"{File.stem}-{Number}-{Index}.png"
                if not Target.exists():
                    Target.write_bytes(bytes(Data))
                Paths.append(str(Target))
            Messages = []
            for Message in Item.messages if Item.messages is not None else []:
                Content = Message.get("content")
                if isinstance(Content, (list, tuple)) or hasattr(Content, "tolist"):
                    Content = "".join("<image>" if Part.get("type") == "image" else str(Part.get("text") or "") for Part in Content)
                Messages.append({"role": Message.get("role"), "content": str(Content)})
            if Paths and Messages:
                yield {"messages": Messages, "images": Paths, "source": "openspaces"}


def Sample(Rows: list[dict[str, Any]], Count: int, Seed: int = 0, MaxPoints: int | None = None, Negatives: float | None = None,
           PerKind: int | None = None) -> list[dict[str, Any]]:
    """A seeded sample of converted rows for a training mix. MaxPoints keeps rows whose "count" (PixMo's instances) is at
    most that; Negatives is the share of rows with no target (point null); PerKind caps each "kind" (or "source") before
    sampling, and the sample spreads over images (one row per image first, then a second, ...)."""
    import random
    Rng = random.Random(Seed)
    Rows = [Row for Row in Rows if MaxPoints is None or int(Row.get("count") or 0) <= MaxPoints]
    if PerKind:
        Groups: dict[str, list[dict[str, Any]]] = {}
        for Row in Rows:
            Groups.setdefault(str(Row.get("kind") or Row.get("source")), []).append(Row)
        Rows = [Row for Items in Groups.values() for Row in Rng.sample(Items, min(PerKind, len(Items)))]

    def Spread(Items: list[dict[str, Any]], Wanted: int) -> list[dict[str, Any]]:
        Rng.shuffle(Items)
        Seen: dict[str, int] = {}
        Ranked = []
        for Row in Items:
            Key = str(Row.get("image") or Row.get("images"))
            Ranked.append((Seen.get(Key, 0), Row))
            Seen[Key] = Seen.get(Key, 0) + 1
        return [Row for _, Row in sorted(Ranked, key=lambda Pair: Pair[0])[:max(0, Wanted)]]

    if Negatives is None:
        return Spread(Rows, Count)
    Empty = [Row for Row in Rows if "point" in Row and Row["point"] is None]
    Full = [Row for Row in Rows if not ("point" in Row and Row["point"] is None)]
    Want = min(len(Empty), int(round(Count * Negatives)))
    return Spread(Empty, Want) + Spread(Full, Count - Want)


def Main(Arguments: list[str] | None = None) -> int:
    Arguments = sys.argv[1:] if Arguments is None else Arguments
    if not Arguments:
        for Entry in Catalog:
            print(f"{Entry['name']} ({Entry['kind']}): {Entry['url']}\n  license: {Entry['license']}\n  size: {Entry['size']}\n  for: {Entry['for']}\n  download: {Entry['download']}\n")
        return 0
    if Arguments[0] == "sample":  # sample <in.jsonl> <out.jsonl> --rows N [--seed S] [--max-points K] [--negatives F] [--per-kind C]
        import argparse
        Parser = argparse.ArgumentParser(prog="OpenDatasets.py sample")
        Parser.add_argument("source", type=Path)
        Parser.add_argument("out", type=Path)
        Parser.add_argument("--rows", type=int, required=True)
        Parser.add_argument("--seed", type=int, default=0)
        Parser.add_argument("--max-points", type=int, default=None)
        Parser.add_argument("--negatives", type=float, default=None)
        Parser.add_argument("--per-kind", type=int, default=None)
        Args = Parser.parse_args(Arguments[1:])
        Picked = Sample(list(ClancyData.ReadJsonl(Args.source)), Args.rows, Args.seed, Args.max_points, Args.negatives, Args.per_kind)
        Args.out.parent.mkdir(parents=True, exist_ok=True)
        with open(Args.out, "w", encoding="utf-8") as File:
            File.writelines(json.dumps(Row) + "\n" for Row in Picked)
        print(f"{len(Picked)} rows -> {Args.out}")
        return 0 if Picked else 1
    Name, Folder, Out = Arguments[0], Path(Arguments[1]), Path(Arguments[2])
    Rows = {"robopoint": lambda: RoboPoint(Folder), "pixmo": lambda: PixmoPoints(Folder), "refspatial": lambda: RefSpatial(Folder),
            "openspaces": lambda: OpenSpaces(Folder, Out.with_suffix("") / "images")}[Name]()
    Count = 0
    Out.parent.mkdir(parents=True, exist_ok=True)
    with open(Out, "w", encoding="utf-8") as File:
        for Row in Rows:
            File.write(json.dumps(Row) + "\n")
            Count += 1
    print(f"{Count} rows -> {Out}")
    return 0 if Count else 1


if __name__ == "__main__":
    sys.exit(Main())
