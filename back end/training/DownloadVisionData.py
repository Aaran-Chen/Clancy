"""Annotations (and the few image archives) for the clancy-qwen4-vision mix, into TrainingCache/datasets/<name>/.
Images of COCO, OpenImages and TACO are fetched one by one later (BuildVisionMix.py) for the rows it keeps only.

Licenses (checked 2026-12-04; only CC BY-style images are kept, per image, by BuildVisionMix.py):
  coco      annotations CC BY 4.0; images per-image Flickr licenses (kept: CC BY 2.0, no known copyright, US Gov work)
  lvis      annotations CC BY 4.0 (LVIS v1 val); images = COCO's, same per-image filter
  refcoco   RefCOCO / RefCOCO+ / RefCOCOg referring expressions (refer toolkit, Apache 2.0) on COCO train2014 images,
            same per-image filter; jxu124/* parquet mirrors on the Hub
  openimages annotations CC BY 4.0 (Google), images listed as CC BY 2.0 (V7 validation boxes)
  taco      TACO trash-in-the-wild, CC BY 4.0 (annotations.json, images on Flickr)
  objects365 Objects365 v2 val (CC BY 4.0 per its site), json + one image patch

  python DownloadVisionData.py [--only coco,lvis,...]
"""
import argparse
import subprocess
import sys
import time
import zipfile
from pathlib import Path

Cache = Path(__file__).resolve().parents[2] / "TrainingCache"
Root = Cache / "datasets"
O365 = "https://dorc.ks3-cn-beijing.ksyun.com/data-set/2020Objects365%E6%95%B0%E6%8D%AE%E9%9B%86"
Files = {
    "coco": ["http://images.cocodataset.org/annotations/annotations_trainval2017.zip"],
    "lvis": ["https://dl.fbaipublicfiles.com/LVIS/lvis_v1_val.json.zip"],
    "taco": ["https://raw.githubusercontent.com/pedropro/TACO/master/data/annotations.json"],
    "openimages": ["https://storage.googleapis.com/openimages/v5/validation-annotations-bbox.csv",
                   "https://storage.googleapis.com/openimages/v7/oidv7-class-descriptions-boxable.csv",
                   "https://storage.googleapis.com/openimages/2018_04/validation/validation-images-with-rotation.csv"],
    "objects365": [f"{O365}/val/zhiyuan_objv2_val.json", f"{O365}/val/images/v1/patch0.tar.gz", f"{O365}/val/images/v1/patch1.tar.gz"],
}
Hub = {"refcoco": ["jxu124/refcoco", "jxu124/refcocoplus", "jxu124/refcocog"]}


def Fetch(Url, Out, Tries=5):
    Part = Out.with_name(Out.name + ".part")
    for Try in range(Tries):
        Code = subprocess.run(["curl", "-sSL", "--fail", "-C", "-", "--retry", "3", "--speed-time", "60", "--speed-limit", "100000",
                               "-o", str(Part), Url]).returncode
        if Code == 0:
            Part.replace(Out)
            return
        print(f"  curl exit {Code}, retry {Try + 1}", flush=True)
        time.sleep(10)
    raise SystemExit(f"failed: {Url}")


def Main():
    Parser = argparse.ArgumentParser()
    Parser.add_argument("--only", default="")
    Args = Parser.parse_args()
    Only = set(filter(None, Args.only.split(",")))
    for Name, Urls in Files.items():
        if Only and Name not in Only:
            continue
        Folder = Root / Name
        Folder.mkdir(parents=True, exist_ok=True)
        for Url in Urls:
            Out = Folder / Url.rsplit("/", 1)[1]
            if not Out.exists():
                print(f"[{time.strftime('%H:%M:%S')}] {Name}: {Url}", flush=True)
                Fetch(Url, Out)
            if Out.suffix == ".zip" and not (Folder / (Out.stem + ".done")).exists():
                zipfile.ZipFile(Out).extractall(Folder)
                (Folder / (Out.stem + ".done")).write_text("ok")
            if Out.name.endswith(".tar.gz") and not (Folder / (Out.name + ".done")).exists():
                (Folder / "images").mkdir(exist_ok=True)
                subprocess.run(["tar", "-xzf", str(Out), "-C", str(Folder / "images")], check=True)
                (Folder / (Out.name + ".done")).write_text("ok")
    for Name, Repos in Hub.items():
        if Only and Name not in Only:
            continue
        from huggingface_hub import snapshot_download
        for Repo in Repos:
            print(f"[{time.strftime('%H:%M:%S')}] {Name}: {Repo}", flush=True)
            snapshot_download(Repo, repo_type="dataset", local_dir=str(Root / Name / Repo.split("/")[1]))
    print(f"[{time.strftime('%H:%M:%S')}] done", flush=True)


if __name__ == "__main__":
    sys.exit(Main())
