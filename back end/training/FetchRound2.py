"""Round 2's open downloads (training/README.md, "Round 2"): spatial and 3D data for the 27B fine-tune, each with a
size cap, all into TrainingCache/r2-data/raw/<name> (git-ignored). Approved by Aaran on 2026-12-03: openly licensed
(Apache, MIT, CC-BY, CC-BY-SA, CC0, ODC), ungated, no login. Before any byte is fetched the repo's license tag and gate
are read again from the Hugging Face API, and a source that no longer passes is refused.

  python FetchRound2.py list                 the catalog and what the API says now
  python FetchRound2.py <name> [<name> ...]  fetch (safe to run again: finished files and archives are skipped)
  python FetchRound2.py coco-subset --rows <roboafford rows.jsonl>   the COCO images those rows need, open licenses only

Nothing signs in or accepts terms (token=False). Archives are read as streams and unpacked as they pass (image files
only, never outside the folder), so no archive is kept. Run it on the system Python or the training venv.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import json
import sys
import time
import urllib.request
from pathlib import Path
from typing import Any

import FetchOpenData

Open = {"apache-2.0", "mit", "cc-by-4.0", "cc-by-sa-4.0", "cc-by-3.0", "cc-by-sa-3.0", "cc-by-2.0", "cc0-1.0", "odc-by", "odbl", "pddl"}
Root = Path(__file__).resolve().parents[2] / "TrainingCache" / "r2-data" / "raw"

# "files": patterns fetched whole; "streams": (file, GB to read, folder under the source the images land in).
Sources: dict[str, dict[str, Any]] = {
    "refspatial": {"repo": "JingkunAn/RefSpatial", "license": "apache-2.0",
                   "why": "spatial referring with reasoning: the simulated tabletop part (exact 3D) and a slice of the 2D part (OpenImages, CC-BY). "
                          "The 3D part is left out: it is built on Apple's CA-1M, which is CC-BY-NC-ND.",
                   "files": ["README.md", "SubsetVisualization/2D-*.parquet", "SubsetVisualization/Simulator-*.parquet", "Simulator/metadata.json",
                             "2D/choice_qa.json", "2D/reasoning_template_qa.json"],
                   "streams": [("Simulator/image/image.tar.gz", 4.0, "Simulator/image"), ("2D/image/image.tar.gz.part_a", 6.0, "2D/image")]},
    "sat": {"repo": "array/SAT", "license": "mit",
            "why": "Spatial Aptitude Training: multiple-choice spatial questions on synthetic indoor renders (static split), its validation split and the 150 real test questions",
            "files": ["README.md", "SAT_static.parquet", "SAT_val.parquet", "SAT_test.parquet"]},
    "robo2vlm": {"repo": "keplerccc/Robo2VLM-1", "license": "apache-2.0",
                 "why": "multiple-choice questions on real robot manipulation frames (Open X-Embodiment), ground truth from the robot's own state: 3 of 262 training shards and 1 of 3 test shards",
                 "files": ["README.md", "data/train-00003-of-00262.parquet", "data/train-00090-of-00262.parquet", "data/train-00180-of-00262.parquet",
                           "data/test-00000-of-00003.parquet"]},
    "roboafford": {"repo": "tyb197/RoboAfford", "license": "cc-by-4.0",
                   "why": "object affordance (which part to hold or use) as points: the PACO-LVIS annotation file only; its COCO images are fetched one by one, open licenses only (coco-subset)",
                   "files": ["README.md", "object_affordance_prediction_absxy_561K.json"]},
    "robospatial-home": {"repo": "chanhee-luke/RoboSpatial-Home", "license": "apache-2.0", "why": "held-out benchmark: 350 spatial questions on real RGB-D photos of homes and tabletops",
                         "files": ["README.md", "data/*.parquet"]},
    "qspatial": {"repo": "andrewliao11/Q-Spatial-Bench", "license": "apache-2.0",
                 "why": "held-out benchmark: 101 physically measured distances (the Q-Spatial++ split; the ScanNet split ships no images and ScanNet's terms are not open)",
                 "files": ["README.md", "data/QSpatial_plus-*.parquet"]},
    "where2place": {"repo": "wentao-yuan/where2place", "license": "apache-2.0", "why": "held-out benchmark: 100 free-space pointing questions with masks", "files": ["*"]},
    "refspatial-bench": {"repo": "BAAI/RefSpatial-Bench", "license": "apache-2.0", "why": "held-out benchmark: spatial referring (location, placement) in cluttered real scenes, with masks",
                         "files": ["*"]},
    "roboafford-eval": {"repo": "tyb197/RoboAfford-Eval", "license": "cc-by-4.0", "why": "held-out benchmark: object affordance points with human masks (the part to hold, the tool to use)",
                        "files": ["*"]},
    "spatialvlm-qa": {"repo": "Litian2002/spatialvlm_qa", "license": "mit",
                      "why": "synthetic Blender scenes with exact metric answers: distances (euclidean, horizontal, vertical), widths, front/behind",
                      "files": ["README.md", "data/*.parquet"]},
    "trashnet": {"repo": "garythung/trashnet", "license": "mit",
                 "why": "photos of waste by material (cardboard, glass, metal, paper, plastic, trash), taken by its authors: the resized copy only (41 MB)",
                 "files": ["README.md", "README.txt", "dataset-resized.zip"]},
}
# Looked at on 2026-12-03 and NOT fetched: airvlab/Grasp-Anything (tagged MIT, but its card asks for a download form
# and agreement to its own license first), viola77data/recycling-dataset (tagged Apache-2.0, but its images were
# scraped from a web image search, so the tag cannot cover them), GraspClutter6D (CC-BY-SA-4.0, fine, but 205 GB in
# multi-part 7z archives that cannot be read in part), BAAI/RefSpatial (gated; the authors' ungated Apache-2.0 copy,
# JingkunAn/RefSpatial, is used instead, without its 3D part built on CA-1M, CC-BY-NC-ND).


def Api(Repo: str) -> dict[str, Any]:
    Request = urllib.request.Request(f"https://huggingface.co/api/datasets/{Repo}?blobs=true", headers={"User-Agent": FetchOpenData.Agent})
    with urllib.request.urlopen(Request, timeout=30) as Response:
        return json.loads(Response.read())


def Check(Name: str) -> dict[str, Any]:
    """What the API says now: {"license", "gated", "ok", "sizes": {file: bytes}}. ok only for an open license, ungated."""
    Source = Sources[Name]
    Data = Api(Source["repo"])
    Licenses = [Tag.split(":", 1)[1] for Tag in Data.get("tags") or [] if Tag.startswith("license:")]
    Ok = bool(Licenses) and all(License in Open for License in Licenses) and Data.get("gated") in (False, None) and not Data.get("private")
    return {"license": Licenses, "gated": Data.get("gated"), "ok": Ok, "sha": Data.get("sha"),
            "sizes": {Item["rfilename"]: Item.get("size") or 0 for Item in Data.get("siblings") or []}}


def Fetch(Name: str, Say=print) -> dict[str, Any]:
    from huggingface_hub import hf_hub_url, snapshot_download
    Source, Folder = Sources[Name], Root / Name
    State = Check(Name)
    if not State["ok"]:
        raise PermissionError(f"{Source['repo']}: license {State['license']} gated {State['gated']}: not fetched")
    Folder.mkdir(parents=True, exist_ok=True)
    Started = time.time()
    snapshot_download(Source["repo"], repo_type="dataset", local_dir=str(Folder), allow_patterns=Source["files"], token=False, max_workers=4)
    Summary: dict[str, Any] = {"name": Name, "repo": Source["repo"], "license": State["license"], "gated": State["gated"], "revision": State["sha"],
                               "why": Source["why"], "streams": {}}
    for File, Gb, Sub in Source.get("streams", []):
        Marker = Folder / (File.replace("/", "__") + ".done.json")
        if not Marker.exists():
            Say(f"{Name}: the first {Gb} GB of {File}")
            Result = FetchOpenData._UnpackStart(hf_hub_url(Source["repo"], File, repo_type="dataset"), Folder / Sub, int(Gb * 1e9), Say)
            Marker.write_text(json.dumps({**Result, "of_gb": round(State["sizes"].get(File, 0) / 1e9, 2)}), encoding="utf-8")
        Summary["streams"][File] = json.loads(Marker.read_text(encoding="utf-8"))
    Files = [File for File in Folder.rglob("*") if File.is_file() and ".cache" not in File.parts]
    Summary.update(files=len(Files), gb=round(sum(File.stat().st_size for File in Files) / 1e9, 3), seconds=round(time.time() - Started),
                   fetched=time.strftime("%Y-%m-%dT%H:%M:%S"))
    (Folder / "fetch_summary.json").write_text(json.dumps(Summary, indent=2), encoding="utf-8")
    return Summary


# COCO's own license ids (its annotation file's "licenses"): 4 CC-BY 2.0, 5 CC-BY-SA 2.0, 7 no known copyright
# restrictions, 8 US government work. The non-commercial (1, 2, 3) and no-derivatives (6) ones are never fetched.
CocoOpen = {4: "CC-BY 2.0", 5: "CC-BY-SA 2.0", 7: "no known copyright restrictions", 8: "US government work"}
CocoAnnotations = "http://images.cocodataset.org/annotations/annotations_trainval2017.zip"


def CocoLicenses(Folder: Path) -> dict[str, int]:
    """{"train2017/000000403013.jpg": license id} from COCO's annotation archive (CC-BY 4.0, 241 MB; only the image
    list of its captions file is read and kept as coco_licenses.json)."""
    import io
    import zipfile
    Out = Folder / "coco_licenses.json"
    if Out.exists():
        return json.loads(Out.read_text(encoding="utf-8"))
    Folder.mkdir(parents=True, exist_ok=True)
    Local = Folder / "annotations_trainval2017.zip"   # fetched beforehand (curl -C - resumes; a one-shot read stalled on 2026-12-03)
    if Local.exists():
        Archive = zipfile.ZipFile(Local)
    else:
        with urllib.request.urlopen(urllib.request.Request(CocoAnnotations, headers={"User-Agent": FetchOpenData.Agent}), timeout=600) as Response:
            Archive = zipfile.ZipFile(io.BytesIO(Response.read()))
    Images = json.loads(Archive.read("annotations/captions_train2017.json"))["images"]
    Table = {f"train2017/{Item['file_name']}": int(Item["license"]) for Item in Images}
    Out.write_text(json.dumps(Table), encoding="utf-8")
    return Table


def CocoSubset(Rows: Path, Images: int = 3000, Seed: int = 0, Say=print) -> dict[str, Any]:
    """The COCO images the given rows name ("coco_file": "train2017/<id>.jpg"), open-licensed ones only, at most Images."""
    import random
    Folder = Root / "coco"
    Table = CocoLicenses(Folder)
    Wanted = sorted({json.loads(Line)["coco_file"] for Line in open(Rows, encoding="utf-8") if Line.strip()})
    Allowed = [Name for Name in Wanted if Table.get(Name) in CocoOpen]
    random.Random(Seed).shuffle(Allowed)
    Allowed = Allowed[:Images]

    def One(Name: str) -> int:
        Target = Folder / Name
        if Target.exists():
            return Target.stat().st_size
        try:
            with urllib.request.urlopen(urllib.request.Request(f"http://images.cocodataset.org/{Name}", headers={"User-Agent": FetchOpenData.Agent}), timeout=30) as Response:
                Data = Response.read(FetchOpenData.ImageMaxBytes)
        except Exception:
            return 0
        Target.parent.mkdir(parents=True, exist_ok=True)
        Target.write_bytes(Data)
        return len(Data)

    with concurrent.futures.ThreadPoolExecutor(16) as Pool:
        Sizes = list(Pool.map(One, Allowed))
    Kept = {Name: Table[Name] for Name, Size in zip(Allowed, Sizes) if Size}
    Summary = {"name": "coco", "source": "http://images.cocodataset.org (train2017)", "named_by_rows": len(Wanted), "open_licensed": sum(1 for Name in Wanted if Table.get(Name) in CocoOpen),
               "images": len(Kept), "gb": round(sum(Sizes) / 1e9, 3), "by_license": {CocoOpen[Id]: sum(1 for Value in Kept.values() if Value == Id) for Id in CocoOpen},
               "fetched": time.strftime("%Y-%m-%dT%H:%M:%S")}
    (Folder / "kept.json").write_text(json.dumps(Kept), encoding="utf-8")
    (Folder / "fetch_summary.json").write_text(json.dumps(Summary, indent=2), encoding="utf-8")
    Say(json.dumps(Summary))
    return Summary


def Main(Arguments: list[str] | None = None) -> int:
    Parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    Parser.add_argument("names", nargs="+", help="list, coco-subset, or source names: " + ", ".join(Sources))
    Parser.add_argument("--rows", type=Path, default=None)
    Parser.add_argument("--images", type=int, default=3000)
    Args = Parser.parse_args(Arguments)
    if Args.names == ["list"]:
        for Name, Source in Sources.items():
            State = Check(Name)
            print(f"{Name}: {Source['repo']} license {State['license']} gated {State['gated']} -> {'ok' if State['ok'] else 'REFUSED'}\n  {Source['why']}")
        return 0
    if Args.names == ["coco-subset"]:
        CocoSubset(Args.rows, Args.images)
        return 0
    for Name in Args.names:
        print(json.dumps(Fetch(Name), indent=2), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(Main())
