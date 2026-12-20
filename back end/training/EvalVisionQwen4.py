"""Held-out object recognition for the Qwen4 fine-tunes, in the bridge's own single call (object_locator's prompt, the
prompt then the image, think off, temperature 0, the app's num_ctx), on images BuildVisionMix.py trained on none of:
  refer   RefCOCO / RefCOCO+ / RefCOCOg validation expressions (CC BY images): the "task" row's box against the referred
          object (IoU >= 0.5), and how often the reply names no task row
  detect  Open Images test images reserved from the mix (int(id, 16) % 5 == 0): the inventory against the movable boxes
          (recall and precision at IoU >= 0.5, names ignored)
Reply tokens, parse failures and time per call too.

  python EvalVisionQwen4.py --model clancy-qwen4-vision --tag qwen4vision [--refer 150] [--detect 100]
Needs OLLAMA_BASE_URL (the app's Ollama, http://127.0.0.1:11435).
"""
from __future__ import annotations

import argparse
import base64
import json
import os
import random
import statistics
import sys
import time
import urllib.request
from pathlib import Path

Here = Path(__file__).resolve().parent
sys.path.insert(0, str(Here))
import BuildVisionMix as B  # noqa: E402

Out = B.Cache / "eval" / "vision"
Ollama = os.environ.get("OLLAMA_BASE_URL", "http://127.0.0.1:11435").rstrip("/")


def Used() -> set[str]:
    """Every image path in the training mix."""
    Paths = set()
    for File in (B.Cache / "exports" / "qwen4-vision" / "parts").glob("*.jsonl"):
        for Line in File.read_text(encoding="utf-8").splitlines():
            for M in json.loads(Line)["messages"]:
                if isinstance(M["content"], list):
                    Paths |= {Path(P["image"]).name for P in M["content"] if P["type"] == "image"}
    return Paths


def BuildSet(Args) -> list[dict]:
    """The held-out items (cached in Out/set.json so both models see the same ones)."""
    Cached = Out / "set.json"
    if Cached.exists():
        return json.loads(Cached.read_text(encoding="utf-8"))
    import pandas as pd
    Taken = Used()
    Images, ByImage, Cats = B.CocoInstances()
    Items = []
    for Name in ("refcoco", "refcocoplus", "refcocog"):
        Refs = []
        for File in sorted((B.Data / "refcoco" / Name / "data").glob("validation-*.parquet")):
            Refs += list(pd.read_parquet(File).itertuples())
        random.Random(7).shuffle(Refs)
        Got = 0
        for Item in Refs:
            ImageId = int(Item.image_id)
            Info = Images.get(ImageId)
            if not Info or Info.get("license") not in B.COCO_OK_LICENSES or f"{ImageId}.jpg" in Taken:
                continue
            Ann = json.loads(Item.raw_anns)
            if Cats.get(Ann["category_id"]) not in B.CocoSmall:
                continue
            Objects, Blocked = B.CocoObjects(Info, ByImage[ImageId], Cats)
            if Objects is None or Blocked > 0.35 or not (B.MinObjects <= len(Objects) <= B.MaxObjects) or not any(O[3] == Ann["id"] for O in Objects):
                continue
            Texts = [S["sent"] for S in Item.sentences if S.get("sent")]
            X, Y, W, H = Ann["bbox"]
            Items.append({"set": "refer-" + Name, "key": ImageId, "url": Info["coco_url"], "phrase": random.Random(ImageId).choice(Texts),
                          "truth": B.Grid(X, Y, X + W, Y + H, Info["width"], Info["height"])})
            Got += 1
            if Got >= Args.refer // 3:
                break
    # Open Images test images reserved for this eval (BuildVisionMix.OpenImagesPool: int(id, 16) % 5 == 0).
    Pool = B.OpenImagesPool(Splits=("test",), Held=True)
    random.Random(7).shuffle(Pool)
    for Split, Id, Objects in Pool[:Args.detect]:
        Items.append({"set": "detect-openimages", "key": Id, "url": f"https://open-images-dataset.s3.amazonaws.com/{Split}/{Id}.jpg",
                      "truth": [[N, *Box] for N, Box, _ in Objects]})
    Out.mkdir(parents=True, exist_ok=True)
    Fetched = B.Fetch([(I["key"], I["url"]) for I in Items if "url" in I], B.Data / "heldout-img")
    for I in Items:
        if "url" in I:
            I["path"] = str(Fetched[I["key"]]) if I["key"] in Fetched else None
    Items = [I for I in Items if I.get("path")]
    Cached.write_text(json.dumps(Items, indent=1), encoding="utf-8")
    return Items


def Ask(Model, Prompt, Image, Options):
    Body = {"model": Model, "stream": False, "think": False, "keep_alive": "10m",
            "options": {"num_ctx": Options["num_ctx"], "num_batch": Options["num_batch"], "temperature": 0, "num_predict": 4096},
            "messages": [{"role": "user", "content": Prompt}, {"role": "user", "content": "", "images": [base64.b64encode(Path(Image).read_bytes()).decode()]}]}
    Started = time.time()
    Request = urllib.request.Request(Ollama + "/api/chat", json.dumps(Body).encode(), {"Content-Type": "application/json"})
    with urllib.request.urlopen(Request, timeout=600) as Response:
        Reply = json.loads(Response.read())
    return Reply["message"]["content"], Reply.get("eval_count"), time.time() - Started


def Main():
    Parser = argparse.ArgumentParser()
    Parser.add_argument("--model", required=True)
    Parser.add_argument("--tag", required=True)
    Parser.add_argument("--refer", type=int, default=150)
    Parser.add_argument("--detect", type=int, default=100)
    Args = Parser.parse_args()
    Items = BuildSet(Args)
    Options = B.Locator.OLLAMA_OPTIONS
    import cv2
    Results = []
    for Index, Item in enumerate(Items):
        Refer = Item["set"].startswith("refer")
        Prompt = B.Locator._single_call_prompt(Item["phrase"] if Refer else None)
        Content, Tokens, Seconds = Ask(Args.model, Prompt, Item["path"], Options)
        H, W = cv2.imread(Item["path"]).shape[:2]
        Parsed = B.Locator._ParseRows(Content, W, H, Refer)
        Row = {"set": Item["set"], "key": Item["key"], "tokens": Tokens, "seconds": round(Seconds, 2), "parsed": not isinstance(Parsed, dict)}
        if Row["parsed"]:
            Detections, Absent = Parsed
            Boxes = [[round(V * 1000) for V in D["box"]] for D in Detections]
            Row["objects"] = len(Boxes)
            if Refer:
                Task = next((B_ for D, B_ in zip(Detections, Boxes) if D["task_row"]), None)
                Row["task_null"] = Task is None
                Row["hit"] = bool(Task and B.Iou(Task, Item["truth"]) >= 0.5)
            else:
                Truth = [T[1:5] for T in Item["truth"]]
                Free, Matched = list(range(len(Boxes))), 0
                for T in Truth:
                    Best = max(Free, key=lambda I: B.Iou(Boxes[I], T), default=None)
                    if Best is not None and B.Iou(Boxes[Best], T) >= 0.5:
                        Matched += 1
                        Free.remove(Best)
                Row["recall"] = Matched / len(Truth)
                Row["precision"] = Matched / len(Boxes) if Boxes else 0.0
        Results.append(Row)
        print(f"{Index + 1}/{len(Items)} {json.dumps(Row)}", flush=True)
    Summary = {"model": Args.model}
    for Set in sorted({R["set"] for R in Results}):
        Rs = [R for R in Results if R["set"] == Set]
        S = {"n": len(Rs), "parsed": round(sum(R["parsed"] for R in Rs) / len(Rs), 3),
             "tokens_median": statistics.median(R["tokens"] or 0 for R in Rs), "seconds_median": statistics.median(R["seconds"] for R in Rs)}
        if Set.startswith("refer"):
            S["task_hit"] = round(sum(R.get("hit", False) for R in Rs) / len(Rs), 3)
            S["task_null"] = round(sum(R.get("task_null", False) for R in Rs) / len(Rs), 3)
        else:
            S["recall"] = round(statistics.mean(R.get("recall", 0) for R in Rs), 3)
            S["precision"] = round(statistics.mean(R.get("precision", 0) for R in Rs), 3)
        Summary[Set] = S
    Refer = [R for R in Results if R["set"].startswith("refer")]
    Summary["refer-all"] = {"n": len(Refer), "task_hit": round(sum(R.get("hit", False) for R in Refer) / max(len(Refer), 1), 3)}
    print(json.dumps(Summary, indent=1))
    (Out / f"vision-{Args.tag}.json").write_text(json.dumps({"summary": Summary, "items": Results}, indent=1), encoding="utf-8")


if __name__ == "__main__":
    Main()
