"""The downloads Aaran approved on 2026-11-18 for the pointer's first fine-tune (training/README.md), each with a
size cap, all into one folder outside the app (TrainingCache/, git-ignored). OpenDatasets.py stays free of network
code: this file fetches, that one converts.

  python FetchOpenData.py pixmo <folder> [--images 6000] [--max-gb 15]      the parquet, then a sample of its images
  python FetchOpenData.py robopoint <folder> [--part-gb 3]                  the JSON, then the start of two image archives
  python FetchOpenData.py openspaces <folder>                               the parquet files (images inside)

Nothing here signs in anywhere or accepts terms: every source is public. Run it on the training venv (it needs
huggingface_hub and pandas), never on the bridge's Python.

PixMo-Points lists image URLs on other people's sites, so each image is checked against the SHA-256 the dataset
gives and dropped when it differs, is dead, is too big or is not an image. RoboPoint's image archives are 37 GB
parts of one tar.gz: only the first --part-gb of part_00 is read, as a stream, and the files inside are unpacked
as they pass (nothing but plain image files, into <folder>/images), so the archive itself is never kept.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import hashlib
import io
import json
import random
import sys
import tarfile
import time
import urllib.request
from pathlib import Path
from typing import Any

Agent = "Mozilla/5.0 (compatible; dataset-fetch/1.0)"
ImageMaxBytes = 20 * 1024 * 1024
ImageKinds = {"JPEG": ".jpg", "PNG": ".png", "WEBP": ".webp", "GIF": ".gif", "BMP": ".bmp"}
ArchiveKinds = (".jpg", ".jpeg", ".png", ".webp")
RoboPointParts = ("images/object_ref.tar.gz.part_00", "images/region_ref.tar.gz.part_00")


def _Hub(Repo: str, Folder: Path, Patterns: list[str]) -> Path:
    from huggingface_hub import snapshot_download
    return Path(snapshot_download(Repo, repo_type="dataset", local_dir=str(Folder), allow_patterns=Patterns))


def _FetchImage(Url: str, Sha: str, Out: Path) -> tuple[str, int]:
    """One linked image: ("ok" | "dead" | "too_big" | "mismatch" | "not_image", bytes kept)."""
    from PIL import Image
    try:
        with urllib.request.urlopen(urllib.request.Request(Url, headers={"User-Agent": Agent}), timeout=15) as Response:
            Data = Response.read(ImageMaxBytes + 1)
    except Exception:
        return "dead", 0
    if len(Data) > ImageMaxBytes:
        return "too_big", 0
    if hashlib.sha256(Data).hexdigest() != Sha:
        return "mismatch", 0
    try:
        with Image.open(io.BytesIO(Data)) as Opened:
            Kind = ImageKinds.get(Opened.format or "")
            Opened.verify()
    except Exception:
        return "not_image", 0
    if Kind is None:
        return "not_image", 0
    (Out / f"{Sha}{Kind}").write_bytes(Data)
    return "ok", len(Data)


def Pixmo(Folder: Path, Images: int = 6000, MaxGb: float = 15.0, Seed: int = 0, Workers: int = 32, Say=print) -> dict[str, Any]:
    """The parquet (198 MB), then up to Images of the images it links, picked by a seeded shuffle of the distinct
    URLs, stopping at MaxGb. What is already in <folder>/images counts and is not fetched again."""
    import pandas as pd
    Folder = Path(Folder)
    _Hub("allenai/pixmo-points", Folder, ["data/*.parquet", "README.md"])
    Out = Folder / "images"
    Out.mkdir(parents=True, exist_ok=True)
    Have = {File.stem: File.stat().st_size for File in Out.glob("*.*")}
    Frame = pd.concat([pd.read_parquet(File, columns=["image_url", "image_sha256"]) for File in sorted(Folder.rglob("*.parquet"))])
    Links = sorted({(str(Sha), str(Url)) for Url, Sha in zip(Frame["image_url"], Frame["image_sha256"])})
    random.Random(Seed).shuffle(Links)
    Counts = {"ok": len(Have), "dead": 0, "too_big": 0, "mismatch": 0, "not_image": 0}
    Bytes, Limit, Started = sum(Have.values()), MaxGb * 1e9, time.time()
    Todo = iter([(Sha, Url) for Sha, Url in Links if Sha not in Have])
    with concurrent.futures.ThreadPoolExecutor(Workers) as Pool:
        Running: set[concurrent.futures.Future] = set()
        Tried = 0
        while Counts["ok"] < Images and Bytes < Limit:
            while len(Running) < Workers and Counts["ok"] + len(Running) < Images:
                Next = next(Todo, None)
                if Next is None:
                    break
                Running.add(Pool.submit(_FetchImage, Next[1], Next[0], Out))
            if not Running:
                break
            Done, Running = concurrent.futures.wait(Running, return_when=concurrent.futures.FIRST_COMPLETED)
            for Future in Done:
                Result, Size = Future.result()
                Counts[Result] += 1
                Bytes += Size
                Tried += 1
                if Tried % 500 == 0:
                    Say(f"pixmo: tried {Tried}, {Counts}, {Bytes / 1e9:.2f} GB, {time.time() - Started:.0f} s")
        for Future in Running:
            Future.cancel()
    Summary = {"dataset": "allenai/pixmo-points", "links": len(Links), "images": Counts["ok"], "gb": round(Bytes / 1e9, 3), **Counts,
               "seed": Seed, "seconds": round(time.time() - Started)}
    (Folder / "fetch_summary.json").write_text(json.dumps(Summary, indent=2), encoding="utf-8")
    return Summary


class _Counted(io.RawIOBase):
    """The HTTP body as a read-only stream that says how much went by."""

    def __init__(Self, Response: Any) -> None:
        Self.Response, Self.Bytes = Response, 0

    def readable(Self) -> bool:
        return True

    def readinto(Self, Buffer: Any) -> int:
        Data = Self.Response.read(len(Buffer))
        Buffer[:len(Data)] = Data
        Self.Bytes += len(Data)
        return len(Data)


def _UnpackStart(Url: str, Out: Path, MaxBytes: int, Say=print) -> dict[str, Any]:
    """The first MaxBytes of a .tar.gz read as a stream, its image files written under Out (their own relative
    paths, never outside it). The archive is cut short on purpose, so the read ends in the middle of a file."""
    Request = urllib.request.Request(Url, headers={"User-Agent": Agent, "Range": f"bytes=0-{MaxBytes - 1}"})
    Files, Kept, Started = 0, 0, time.time()
    Root = Out.resolve()
    with urllib.request.urlopen(Request, timeout=60) as Response:
        Stream = _Counted(Response)
        try:
            with tarfile.open(fileobj=io.BufferedReader(Stream, 1 << 20), mode="r|gz") as Archive:
                for Member in Archive:
                    Target = (Root / Member.name).resolve()
                    if not Member.isfile() or not Member.name.lower().endswith(ArchiveKinds) or Root not in Target.parents:
                        continue
                    Source = Archive.extractfile(Member)
                    if Source is None:
                        continue
                    Data = Source.read()
                    if len(Data) != Member.size:
                        break
                    Target.parent.mkdir(parents=True, exist_ok=True)
                    Target.write_bytes(Data)
                    Files += 1
                    Kept += len(Data)
                    if Files % 5000 == 0:
                        Say(f"  {Files} files, {Stream.Bytes / 1e9:.2f} GB read, {time.time() - Started:.0f} s")
        except (EOFError, tarfile.ReadError, OSError) as Exc:   # the cut: expected
            Say(f"  stream ended ({type(Exc).__name__}) after {Stream.Bytes / 1e9:.2f} GB")
    return {"files": Files, "gb_read": round(Stream.Bytes / 1e9, 3), "gb_kept": round(Kept / 1e9, 3), "seconds": round(time.time() - Started)}


def RoboPoint(Folder: Path, PartGb: float = 3.0, Say=print) -> dict[str, Any]:
    """robopoint_1432k.json (1.7 GB), then the first PartGb of the object-reference and region-reference image
    archives' first parts (RoboPointParts), unpacked into <folder>/images."""
    from huggingface_hub import hf_hub_url
    Folder = Path(Folder)
    _Hub("wentao-yuan/robopoint-data", Folder, ["robopoint_1432k.json", "README.md"])
    Out = Folder / "images"
    Out.mkdir(parents=True, exist_ok=True)
    Summary: dict[str, Any] = {"dataset": "wentao-yuan/robopoint-data", "part_gb": PartGb, "parts": {}}
    for Part in RoboPointParts:
        Marker = Folder / (Path(Part).name + ".done.json")
        if Marker.exists():
            Summary["parts"][Part] = json.loads(Marker.read_text(encoding="utf-8"))
            continue
        Say(f"robopoint: the first {PartGb} GB of {Part}")
        Result = _UnpackStart(hf_hub_url("wentao-yuan/robopoint-data", Part, repo_type="dataset"), Out, int(PartGb * 1e9), Say)
        Marker.write_text(json.dumps(Result), encoding="utf-8")
        Summary["parts"][Part] = Result
    (Folder / "fetch_summary.json").write_text(json.dumps(Summary, indent=2), encoding="utf-8")
    return Summary


def OpenSpaces(Folder: Path) -> dict[str, Any]:
    Folder = Path(Folder)
    _Hub("remyxai/OpenSpaces", Folder, ["data/*.parquet", "README.md"])
    Files = sorted(Folder.rglob("*.parquet"))
    Summary = {"dataset": "remyxai/OpenSpaces", "files": len(Files), "gb": round(sum(File.stat().st_size for File in Files) / 1e9, 3)}
    (Folder / "fetch_summary.json").write_text(json.dumps(Summary, indent=2), encoding="utf-8")
    return Summary


def Main(Arguments: list[str] | None = None) -> int:
    Parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    Parser.add_argument("dataset", choices=("pixmo", "robopoint", "openspaces"))
    Parser.add_argument("folder", type=Path)
    Parser.add_argument("--images", type=int, default=6000, help="pixmo: how many images to keep")
    Parser.add_argument("--max-gb", type=float, default=15.0, help="pixmo: stop at this much image data")
    Parser.add_argument("--part-gb", type=float, default=3.0, help="robopoint: how much of each image archive to read")
    Parser.add_argument("--seed", type=int, default=0)
    Args = Parser.parse_args(Arguments)
    if Args.dataset == "pixmo":
        Summary = Pixmo(Args.folder, Args.images, Args.max_gb, Args.seed)
    elif Args.dataset == "robopoint":
        Summary = RoboPoint(Args.folder, Args.part_gb)
    else:
        Summary = OpenSpaces(Args.folder)
    print(json.dumps(Summary, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(Main())
