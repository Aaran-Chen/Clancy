"""The clancy-qwen4-vision mix (base qwen4 fine-tuned for object recognition, step-following kept): rows in the format
TrainQwen4.py reads (content parts {"type": "image", "image": path} / {"type": "text", "text": ...}).

Every grounding row is the bridge's own single call (object_locator._single_call_prompt, the prompt message then the
image, as _chat_messages sends them) with the reply _ParseRows reads:
  with a task:  {"objects": [["<name>", x1, y1, x2, y2], ...], "task": N or null, "outline": [[x, y], ...]}
  without:      [["<name>", x1, y1, x2, y2], ...]
boxes as integers on the 0-1000 grid, rows top to bottom (by y1), several fitting -> the lowest in the image.

Parts (--parts, all by default):
  desk       Clancy's own frames: the recorded single calls of 2026-12-03 and 2026-12-04 before 15:00 UTC (12-04 from
             15:00 on is held out for the grounding replay, 12-02 entirely), labelled by what the bridge measured with
             depth (rows withheld as unmeasurable dropped; an object only the strict task query found added).
  refcoco    RefCOCO / RefCOCO+ / RefCOCOg expressions as "The user asked for: <expression>", the referred object's COCO
             polygon as its outline; COCO's exhaustive 80-category boxes for the rest of the inventory.
  lvis       LVIS v1 val (+ COCO boxes on the same images), inventory and category tasks.
  objects365 Objects365 v2 val: NOT in the default parts (its json marks every image CC BY-SA 2.0, share-alike).
  openimages Open Images V7 validation and test boxes (test ids with int(id, 16) % 5 == 0 held out), inventory and category tasks.
  taco       TACO (trash in the wild): inventory, "trash"/"each piece" (the lowest piece) and category tasks.
  checkins   control retention: base qwen4's own 2026-12-04 check-ins (valid replies; a NEXT STEP always copied), and
             synthetic copies of the NEXT STEP rows with the step's numbers changed in the prompt and the reply alike.
  retain     the v2 trash rows (12-03/12-04, minus held-out frames) and a sample of round 2's short mix.
Licenses: only images under CC BY (COCO license ids 4, 7, 8: CC BY 2.0, no known copyright, US Gov work), Open Images
(CC BY 2.0 listed), TACO (CC BY 4.0; OpenLitterMap ODbL images left out). See DownloadVisionData.py.

  python BuildVisionMix.py [--parts desk,refcoco,...] [--out <cache>/exports/qwen4-vision]
Writes <out>/{short.jsonl, checkins.jsonl, summary.json} (and <out>/parts/<part>.jsonl). No 2026-12-02 frame goes in.
"""
from __future__ import annotations

import argparse
import concurrent.futures as Futures
import csv
import io
import json
import math
import random
import re
import sys
import time
import urllib.request
from collections import Counter, defaultdict
from pathlib import Path

import cv2
import numpy as np

Here = Path(__file__).resolve().parent
BackEnd = Here.parent
Cache = Here.parents[1] / "TrainingCache"
Data = Cache / "datasets"
Captures = BackEnd / "captures"
sys.path.insert(0, str(BackEnd))
import object_locator as Locator  # noqa: E402

HoldOutFrom = "2026-12-04T15:00:00"   # 12-04 single calls from here on are the grounding replay's held-out set
Rng = random.Random(0)
COCO_OK_LICENSES = {4, 7, 8}          # CC BY 2.0, no known copyright restrictions, United States Government Work
MaxObjects, MinObjects = 15, 2
MinArea, MaxArea = 0.002, 0.30         # of the image, per object

# Words that make a category no movable desk/household object (people, body parts, vehicles, animals, furniture,
# fixtures, scenery). Matched against the cleaned name's words; Keep overrides.
Blocked = set("""person people man woman boy girl child baby human face hand head arm leg foot feet hair ear eye nose mouth beard
car truck bus train airplane aeroplane aircraft airliner helicopter boat ship motorcycle motorbike bicycle bike van taxi tire tyre wheel
vehicle tractor jeep cart wagon skateboard snowboard surfboard skis ski kite parachute
dog cat horse cow sheep bird elephant zebra giraffe animal duck goose chicken pig goat deer lion tiger monkey fish
dolphin whale insect butterfly squirrel rabbit mouse_(animal) pigeon seagull swan parrot
building house tower skyscraper tree palm sky cloud wall floor ceiling window door table desk chair sofa couch bed bench
stool cabinet shelf bookcase cupboard wardrobe drawer curtain blind carpet rug mat refrigerator fridge oven stove sink
toilet bathtub shower television tv monitor fireplace stairs staircase fence pole lamppost streetlight sign billboard
tent mirror countertop counter dishwasher washer dryer microwave_oven radiator column pillar road street sidewalk
grass field mountain water sea river beach snow rock land plant_(flora) flower_arrangement bush hedge flag banner
traffic hydrant parking meter crosswalk umbrella_(outdoor) poster painting picture_frame frame window_box awning
clothing shirt jacket coat dress jeans trousers pants skirt suit footwear boot sandal sock costume uniform
""".split())
Keep = {"teddy bear", "computer mouse", "mouse", "remote", "remote control", "potted plant", "cell phone", "mobile phone"}
CocoSmall = {"backpack", "umbrella", "handbag", "tie", "frisbee", "sports ball", "baseball bat", "baseball glove", "tennis racket",
             "bottle", "wine glass", "cup", "fork", "knife", "spoon", "bowl", "banana", "apple", "sandwich", "orange", "broccoli",
             "carrot", "hot dog", "pizza", "donut", "cake", "potted plant", "laptop", "mouse", "remote", "keyboard", "cell phone",
             "book", "clock", "vase", "scissors", "teddy bear", "hair drier", "toothbrush"}


def Log(Text):
    print(time.strftime("[%H:%M:%S] ") + str(Text), flush=True)


def Clean(Name: str) -> str:
    Name = re.sub(r"\(.*?\)", "", Name.replace("_", " ")).split("/")[0]
    return re.sub(r"\s+", " ", Name).strip().lower()


def Movable(Name: str) -> bool:
    if Name in Keep:
        return True
    Words = set(Name.split())
    return not (Words & Blocked) and Name not in Blocked


def Grid(X1, Y1, X2, Y2, W, H):
    """Pixel box -> integers on the 0-1000 grid."""
    Clip = lambda V: int(round(min(max(V, 0.0), 1.0) * 1000))
    return [Clip(X1 / W), Clip(Y1 / H), Clip(X2 / W), Clip(Y2 / H)]


def Octagon(Box):
    X1, Y1, X2, Y2 = Box
    W, H = X2 - X1, Y2 - Y1
    Dx, Dy = round(0.15 * W), round(0.15 * H)
    return [[X1 + Dx, Y1], [X2 - Dx, Y1], [X2, Y1 + Dy], [X2, Y2 - Dy], [X2 - Dx, Y2], [X1 + Dx, Y2], [X1, Y2 - Dy], [X1, Y1 + Dy]]


def OutlineOf(Polygons, W, H, Box):
    """The largest polygon (pixel [x, y, x, y, ...] lists) as 6-8 points on the grid along its edge; the box's octagon
    when there is none."""
    Best = None
    for Poly in Polygons or []:
        if isinstance(Poly, list) and len(Poly) >= 6:
            P = np.array(Poly, np.float32).reshape(-1, 2)
            Area = cv2.contourArea(P)
            if Best is None or Area > Best[0]:
                Best = (Area, P)
    if Best is None:
        return Octagon(Box)
    P = Best[1]
    Peri = cv2.arcLength(P, True)
    Points = P
    for Eps in np.linspace(0.005, 0.2, 40):
        Approx = cv2.approxPolyDP(P, Eps * Peri, True).reshape(-1, 2)
        if len(Approx) <= 8:
            Points = Approx
            break
    Points = [list(Q) for Q in Points]
    while len(Points) < 6:   # split the longest edge
        Lengths = [math.dist(Points[I], Points[(I + 1) % len(Points)]) for I in range(len(Points))]
        I = int(np.argmax(Lengths))
        A, B = Points[I], Points[(I + 1) % len(Points)]
        Points.insert(I + 1, [(A[0] + B[0]) / 2, (A[1] + B[1]) / 2])
    return [[int(round(min(max(X / W, 0), 1) * 1000)), int(round(min(max(Y / H, 0), 1) * 1000))] for X, Y in Points[:8]]


def Reply(Rows, Task=None, Outline=None, WithTask=True):
    """The reply _ParseRows reads. Rows: [name, x1, y1, x2, y2] on the grid, any order; Task: the index of the task's
    row in Rows (None for null). Sorted top to bottom."""
    Order = sorted(range(len(Rows)), key=lambda I: (Rows[I][2], Rows[I][1]))
    Sorted = [Rows[I] for I in Order]
    if not WithTask:
        return json.dumps(Sorted)
    Number = Order.index(Task) + 1 if Task is not None else None
    return json.dumps({"objects": Sorted, "task": Number, "outline": Outline if Number else []})


def Row(Image, Phrase, Answer, Source, Kind="ground"):
    return {"messages": [{"role": "user", "content": [{"type": "text", "text": Locator._single_call_prompt(Phrase)},
                                                      {"type": "image", "image": str(Image)}]},
                         {"role": "assistant", "content": Answer}], "kind": Kind, "source": Source}


def Lowest(Rows, Indices):
    return max(Indices, key=lambda I: (Rows[I][4], Rows[I][3]))


def DetectionRows(Image, Objects, Source, Vocabulary, TaskShare=0.5, NegativeShare=0.12, Phrases=None):
    """Objects: [(name, grid box, outline or None)]. One inventory-only row or one task row (a category phrase; the
    lowest instance when several; sometimes a category not in the image -> null)."""
    Rows = [[Name, *Box] for Name, Box, _ in Objects]
    if Rng.random() >= TaskShare:
        return [Row(Image, None, Reply(Rows, WithTask=False), Source)]
    Names = sorted({Name for Name, _, _ in Objects})
    if Rng.random() < NegativeShare:
        Absent = [V for V in Vocabulary if V not in Names and not any(V in N or N in V for N in Names)]
        if Absent:
            Phrase = Rng.choice(Absent)
            return [Row(Image, Rng.choice(["the {}", "{}", "a {}"]).format(Phrase), Reply(Rows, None), Source + "-absent")]
    Name = Rng.choice(Names)
    Hits = [I for I, R in enumerate(Rows) if R[0] == Name]
    Task = Lowest(Rows, Hits)
    Outline = Objects[Task][2] or Octagon(Objects[Task][1])
    Phrase = (Phrases or ["the {}", "{}", "a {}", "the {}", "pick up the {}"])
    return [Row(Image, Rng.choice(Phrase).format(Name), Reply(Rows, Task, Outline), Source)]


def Fetch(Jobs, Folder: Path, MaxEdge=1280, Threads=16):
    """[(key, url)] -> {key: local path} for the images that downloaded (resized to MaxEdge, JPEG)."""
    Folder.mkdir(parents=True, exist_ok=True)

    def One(Job):
        Key, Url = Job
        Out = Folder / f"{Key}.jpg"
        if Out.exists() and Out.stat().st_size > 1000:
            return Key, Out
        for Try in range(3):
            try:
                Request = urllib.request.Request(Url, headers={"User-Agent": "dataset-fetch/1.0"})
                with urllib.request.urlopen(Request, timeout=30) as Response:
                    Raw = Response.read()
                Image = cv2.imdecode(np.frombuffer(Raw, np.uint8), cv2.IMREAD_COLOR)
                if Image is None:
                    return Key, None
                H, W = Image.shape[:2]
                if max(H, W) > MaxEdge:
                    S = MaxEdge / max(H, W)
                    Image = cv2.resize(Image, (round(W * S), round(H * S)), interpolation=cv2.INTER_AREA)
                cv2.imwrite(str(Out), Image, [cv2.IMWRITE_JPEG_QUALITY, 92])
                return Key, Out
            except Exception:
                time.sleep(2 * (Try + 1))
        return Key, None
    Got = {}
    with Futures.ThreadPoolExecutor(Threads) as Pool:
        for Index, (Key, Out) in enumerate(Pool.map(One, Jobs)):
            if Out:
                Got[Key] = Out
            if Index % 500 == 499:
                Log(f"  {Folder.parent.name}: {Index + 1}/{len(Jobs)} fetched ({len(Got)} ok)")
    return Got


def SizeOk(Box):
    W, H = (Box[2] - Box[0]) / 1000, (Box[3] - Box[1]) / 1000
    return MinArea <= W * H <= MaxArea and W >= 0.012 and H >= 0.012


# ---- Clancy's desk ------------------------------------------------------------------------------------------------

def Desk(Args):
    Out, Frames = [], []
    for Day in ("2026-12-03", "2026-12-04"):
        Records = [json.loads(Line) for Line in (Captures / Day / "recording" / "grounding.jsonl").read_text(encoding="utf-8").splitlines() if Line.strip()]
        for Index, Record in enumerate(Records):
            if Record.get("kind") != "single_call" or "clancy" in str(Record.get("model")):
                continue
            if Day == "2026-12-04" and Record.get("time", "") >= HoldOutFrom:
                continue
            Locate = next((R for R in Records[Index + 1:Index + 6] if R.get("kind") == "locate"), None)
            Result = Record.get("result") or {}
            Image = Record.get("image") or {}
            if not Locate or not isinstance(Result, dict) or "detections" not in Result or not isinstance(Image, dict):
                continue
            Path_ = Captures / Day / "recording" / Image["image_file"]
            if not Path_.exists():
                continue
            Measured = {tuple(round(V, 4) for V in O["box"]): O for O in Locate.get("objects") or [] if O.get("box")}
            Rows, Outline, Task = [], None, None
            for Det in Result["detections"]:
                Key = tuple(round(V, 4) for V in Det["box"])
                if Key not in Measured:
                    continue
                Box = [int(round(V * 1000)) for V in Det["box"]]
                if Box[2] - Box[0] < 5 or Box[3] - Box[1] < 5:
                    continue
                Rows.append([Det["label"], *Box])
                if Measured[Key].get("task_match") and Task is None:
                    Task = len(Rows) - 1
                    if Det.get("outline"):
                        Outline = [[int(round(X * 1000)), int(round(Y * 1000))] for X, Y in Det["outline"]][:8]
            for O in Locate.get("objects") or []:   # found only by the strict task query: the single call missed it
                if O.get("task_query_only") and O.get("box") and Task is None:
                    Rows.append([O["label"], *[int(round(V * 1000)) for V in O["box"]]])
                    Task = len(Rows) - 1
            if len(Rows) < 1:
                continue
            Phrase = (Record.get("task_object") or {}).get("phrase")
            if Phrase and Task is not None and not (Outline and len(Outline) >= 3):
                Outline = Octagon(Rows[Task][1:5])
            Frames.append({"day": Day, "time": Record.get("time"), "image": str(Path_), "rows": Rows, "task": Task, "phrase": Phrase,
                           "outline": Outline})
    for F in Frames:
        Rows = F["rows"]
        Out.append(Row(F["image"], None, Reply(Rows, WithTask=False), "desk"))
        if F["phrase"]:
            Out.append(Row(F["image"], F["phrase"], Reply(Rows, F["task"], F["outline"]), "desk-task"))
        # One more task row per frame: a measured object by its own name (the lowest of that name).
        Names = sorted({R[0] for R in Rows})
        Name = Rng.choice(Names)
        Task = Lowest(Rows, [I for I, R in enumerate(Rows) if R[0] == Name])
        Out.append(Row(F["image"], Rng.choice(["the {}", "{}", "pick up the {}"]).format(Name), Reply(Rows, Task, Octagon(Rows[Task][1:5])), "desk-name"))
    Log(f"desk: {len(Frames)} frames -> {len(Out)} rows")
    return Out


# ---- COCO family ---------------------------------------------------------------------------------------------------

def CocoInstances():
    Folder = Data / "coco" / "annotations"
    Images, ByImage, Cats = {}, defaultdict(list), {}
    for Split in ("train2017", "val2017"):
        J = json.loads((Folder / f"instances_{Split}.json").read_text(encoding="utf-8"))
        Cats.update({C["id"]: C["name"] for C in J["categories"]})
        for I in J["images"]:
            Images[I["id"]] = {**I, "split": Split}
        for A in J["annotations"]:
            ByImage[A["image_id"]].append(A)
    return Images, ByImage, Cats


def CocoObjects(Info, Anns, Cats, Names=None):
    """(objects, blocked share): the image's movable COCO objects [(name, grid box, outline, ann id)]."""
    W, H = Info["width"], Info["height"]
    Objects, Blocked_ = [], 0.0
    for A in Anns:
        Name = (Names or {}).get(A["id"]) or Cats[A["category_id"]]
        X, Y, Bw, Bh = A["bbox"]
        if Cats[A["category_id"]] not in CocoSmall and not (Names and A["id"] in Names):
            Blocked_ += Bw * Bh / (W * H)
            continue
        if A.get("iscrowd"):
            return None, 1.0
        Box = Grid(X, Y, X + Bw, Y + Bh, W, H)
        if not SizeOk(Box):
            continue
        Seg = A.get("segmentation") if isinstance(A.get("segmentation"), list) else None
        Objects.append((Clean(Name), Box, OutlineOf(Seg, W, H, Box) if Seg else None, A["id"]))
    return Objects, Blocked_


def RefCoco(Args, Coco):
    import pandas as pd
    Images, ByImage, Cats = Coco
    Refs = []
    for Name in ("refcoco", "refcocoplus", "refcocog"):
        for File in sorted((Data / "refcoco" / Name / "data").glob("train-*.parquet")):
            Frame = pd.read_parquet(File)
            for Item in Frame.itertuples():
                Refs.append((Name, Item))
    Log(f"refcoco: {len(Refs)} train refs")
    Rng.shuffle(Refs)
    Picked, Seen = [], Counter()
    for Name, Item in Refs:
        ImageId = int(Item.image_id)
        Info = Images.get(ImageId)
        if not Info or Info.get("license") not in COCO_OK_LICENSES or Seen[ImageId] >= 2:
            continue
        Ann = json.loads(Item.raw_anns) if isinstance(Item.raw_anns, str) else dict(Item.raw_anns)
        if Cats.get(Ann["category_id"]) not in CocoSmall:
            continue
        Objects, BlockedShare = CocoObjects(Info, ByImage[ImageId], Cats)
        if Objects is None or BlockedShare > 0.35 or not (MinObjects <= len(Objects) <= MaxObjects):
            continue
        Target = next((I for I, O in enumerate(Objects) if O[3] == Ann["id"]), None)
        if Target is None:
            continue
        Sentences = json.loads(Item.sentences) if isinstance(Item.sentences, str) else list(Item.sentences)
        Texts = [S.get("sent") or S.get("raw") if isinstance(S, dict) else str(S) for S in Sentences]
        Texts = [T.strip() for T in Texts if T and len(T.strip()) > 2]
        if not Texts:
            continue
        Seen[ImageId] += 1
        Picked.append((Name, ImageId, Objects, Target, Rng.choice(Texts)))
        if len(Picked) >= Args.refcoco:
            break
    Urls = {I: Images[I]["coco_url"] for _, I, _, _, _ in Picked}
    Got = Fetch(sorted(Urls.items()), Data / "coco" / "img")
    Vocabulary = sorted(CocoSmall)
    Out = []
    for Name, ImageId, Objects, Target, Text in Picked:
        if ImageId not in Got:
            continue
        Rows = [[N, *B] for N, B, _, _ in Objects]
        Outline = Objects[Target][2] or Octagon(Objects[Target][1])
        if Rng.random() < 0.1:   # an expression for something not in the image
            Names = {O[0] for O in Objects}
            Absent = [V for V in Vocabulary if V not in Names]
            Out.append(Row(Got[ImageId], "the " + Rng.choice(Absent), Reply(Rows, None), "refcoco-absent"))
        else:
            Out.append(Row(Got[ImageId], Text, Reply(Rows, Target, Outline), Name))
    Log(f"refcoco: {len(Out)} rows")
    return Out


def Lvis(Args, Coco):
    Images, ByImage, Cats = Coco
    J = json.loads((Data / "lvis" / "lvis_v1_val.json").read_text(encoding="utf-8"))
    LCats = {C["id"]: Clean(C["name"]) for C in J["categories"]}
    ByImg = defaultdict(list)
    for A in J["annotations"]:
        ByImg[A["image_id"]].append(A)
    Infos = list(J["images"])
    Rng.shuffle(Infos)
    Picked = []
    for Info in Infos:
        Coco_ = Images.get(Info["id"])
        License = Info.get("license", (Coco_ or {}).get("license"))
        if License not in COCO_OK_LICENSES:
            continue
        W, H = Info["width"], Info["height"]
        Objects, BlockedShare = [], 0.0
        for A in ByImg[Info["id"]]:
            Name = LCats[A["category_id"]]
            X, Y, Bw, Bh = A["bbox"]
            Box = Grid(X, Y, X + Bw, Y + Bh, W, H)
            if not Movable(Name):
                BlockedShare += Bw * Bh / (W * H)
                continue
            if SizeOk(Box):
                Objects.append((Name, Box, OutlineOf(A.get("segmentation"), W, H, Box), None))
        # COCO's boxes for what LVIS (federated) left out.
        for A in (ByImage.get(Info["id"]) or []):
            Name = Cats[A["category_id"]]
            X, Y, Bw, Bh = A["bbox"]
            if Name == "person":
                BlockedShare += Bw * Bh / (W * H)
            if Name not in CocoSmall or A.get("iscrowd"):
                continue
            Box = Grid(X, Y, X + Bw, Y + Bh, W, H)
            if SizeOk(Box) and not any(Iou(Box, O[1]) > 0.5 for O in Objects):
                Objects.append((Name, Box, OutlineOf(A.get("segmentation") if isinstance(A.get("segmentation"), list) else None, W, H, Box), None))
        if BlockedShare > 0.35 or not (3 <= len(Objects) <= MaxObjects):
            continue
        Picked.append((Info["id"], Info.get("coco_url") or (Coco_ or {}).get("coco_url"), [(N, B, O) for N, B, O, _ in Objects]))
        if len(Picked) >= Args.lvis:
            break
    Got = Fetch([(I, U) for I, U, _ in Picked], Data / "coco" / "img")
    Vocabulary = sorted({N for _, _, Objs in Picked for N, _, _ in Objs})
    Out = []
    for ImageId, _, Objects in Picked:
        if ImageId in Got:
            Out += DetectionRows(Got[ImageId], Objects, "lvis", Vocabulary)
    Log(f"lvis: {len(Out)} rows")
    return Out


def Iou(A, B):
    X1, Y1, X2, Y2 = max(A[0], B[0]), max(A[1], B[1]), min(A[2], B[2]), min(A[3], B[3])
    Inter = max(0, X2 - X1) * max(0, Y2 - Y1)
    Union = (A[2] - A[0]) * (A[3] - A[1]) + (B[2] - B[0]) * (B[3] - B[1]) - Inter
    return Inter / Union if Union > 0 else 0.0


# ---- Objects365, Open Images, TACO ---------------------------------------------------------------------------------

def Objects365(Args):
    J = json.loads((Data / "objects365" / "zhiyuan_objv2_val.json").read_text(encoding="utf-8"))
    Cats = {C["id"]: Clean(C["name"]) for C in J["categories"]}
    Root = Data / "objects365" / "images"
    Local = {P.name: P for P in Root.rglob("*.jpg")}
    Log(f"objects365: {len(Local)} images on disk")
    ByImg = defaultdict(list)
    for A in J["annotations"]:
        ByImg[A["image_id"]].append(A)
    Infos = [I for I in J["images"] if Path(I["file_name"]).name in Local]
    Rng.shuffle(Infos)
    Picked = []
    for Info in Infos:
        W, H = Info["width"], Info["height"]
        Objects, BlockedShare, Crowd = [], 0.0, False
        for A in ByImg[Info["id"]]:
            Name = Cats[A["category_id"]]
            X, Y, Bw, Bh = A["bbox"]
            if A.get("iscrowd"):
                Crowd = True
            if not Movable(Name):
                BlockedShare += Bw * Bh / (W * H)
                continue
            Box = Grid(X, Y, X + Bw, Y + Bh, W, H)
            if SizeOk(Box):
                Objects.append((Name, Box, None))
        if Crowd or BlockedShare > 0.35 or not (3 <= len(Objects) <= MaxObjects):
            continue
        Picked.append((Local[Path(Info["file_name"]).name], Objects))
        if len(Picked) >= Args.objects365:
            break
    Folder = Data / "objects365" / "small"
    Folder.mkdir(exist_ok=True)
    Vocabulary = sorted({N for _, Objs in Picked for N, _, _ in Objs})
    Out = []
    for Source, Objects in Picked:
        Small = Folder / Source.name
        if not Small.exists():
            Image = cv2.imread(str(Source))
            if Image is None:
                continue
            H, W = Image.shape[:2]
            if max(H, W) > 1280:
                S = 1280 / max(H, W)
                Image = cv2.resize(Image, (round(W * S), round(H * S)), interpolation=cv2.INTER_AREA)
            cv2.imwrite(str(Small), Image, [cv2.IMWRITE_JPEG_QUALITY, 92])
        Out += DetectionRows(Small, Objects, "objects365", Vocabulary)
    Log(f"objects365: {len(Out)} rows")
    return Out


def OpenImagesPool(Splits=("validation", "test"), Held=False):
    """[(split, image id, objects)] of Open Images images that pass the filters (CC BY 2.0, unrotated, 3-15 movable
    objects, no group or depiction boxes). The test split's images with int(id, 16) % 5 == 0 are the held-out eval's
    (Held=True gives only those), never the mix's."""
    Folder = Data / "openimages"
    Names = {}
    with open(Folder / "oidv7-class-descriptions-boxable.csv", encoding="utf-8") as File:
        for Mid, Name in csv.reader(File):
            Names[Mid] = Clean(Name)
    Pool = []
    for Split in Splits:
        Meta = {}
        with open(Folder / f"{Split}-images-with-rotation.csv", encoding="utf-8") as File:
            for R in csv.DictReader(File):
                Meta[R["ImageID"]] = R
        Boxes = defaultdict(list)
        with open(Folder / f"{Split}-annotations-bbox.csv", encoding="utf-8") as File:
            for R in csv.DictReader(File):
                Boxes[R["ImageID"]].append(R)
        for Id in sorted(Boxes):
            Reserved = Split == "test" and int(Id, 16) % 5 == 0
            if Reserved != Held:
                continue
            M = Meta.get(Id)
            if not M or "creativecommons.org/licenses/by/2.0" not in M.get("License", "") or (M.get("Rotation") not in ("", "0", "0.0", None)):
                continue
            Objects, BlockedShare, Bad = [], 0.0, False
            for R in Boxes[Id]:
                Name = Names.get(R["LabelName"], "")
                X1, X2, Y1, Y2 = (float(R[K]) for K in ("XMin", "XMax", "YMin", "YMax"))
                if not Movable(Name):
                    BlockedShare += (X2 - X1) * (Y2 - Y1)
                    continue
                if R["IsGroupOf"] == "1" or R["IsDepiction"] == "1":
                    Bad = True
                    break
                Box = Grid(X1, Y1, X2, Y2, 1, 1)
                if SizeOk(Box) and not any(Iou(Box, O[1]) > 0.7 and O[0] == Name for O in Objects):
                    Objects.append((Name, Box, None))
            if Bad or BlockedShare > 0.35 or not (3 <= len(Objects) <= MaxObjects):
                continue
            Pool.append((Split, Id, Objects))
    return Pool


def OpenImages(Args):
    Pool = OpenImagesPool()
    Log(f"openimages: {len(Pool)} images pass the filters")
    Rng.shuffle(Pool)
    Picked = Pool[:Args.openimages]
    Got = Fetch([(Id, f"https://open-images-dataset.s3.amazonaws.com/{Split}/{Id}.jpg") for Split, Id, _ in Picked], Data / "openimages" / "img")
    Vocabulary = sorted({N for _, _, Objs in Picked for N, _, _ in Objs})
    Out = []
    for _, Id, Objects in Picked:
        if Id in Got:
            Out += DetectionRows(Got[Id], Objects, "openimages", Vocabulary)
    Log(f"openimages: {len(Out)} rows")
    return Out


def Taco(Args):
    J = json.loads((Data / "taco" / "annotations.json").read_text(encoding="utf-8"))
    Cats = {C["id"]: Clean(C["name"]) for C in J["categories"]}
    ByImg = defaultdict(list)
    for A in J["annotations"]:
        ByImg[A["image_id"]].append(A)
    Picked = []
    for Info in J["images"]:
        if "ODBL" in str(Info.get("license") or "").upper():   # OpenLitterMap's ODbL images: share-alike, left out
            continue
        W, H = Info["width"], Info["height"]
        Objects = []
        for A in ByImg[Info["id"]]:
            X, Y, Bw, Bh = A["bbox"]
            Box = Grid(X, Y, X + Bw, Y + Bh, W, H)
            if (Box[2] - Box[0]) * (Box[3] - Box[1]) / 1e6 >= 0.0006:
                Objects.append((Cats[A["category_id"]], Box, OutlineOf(A.get("segmentation"), W, H, Box)))
        if 1 <= len(Objects) <= MaxObjects:
            Picked.append((Info["id"], Info.get("flickr_640_url") or Info.get("flickr_url"), Objects))
    Got = Fetch([(I, U) for I, U, _ in Picked if U], Data / "taco" / "img")
    Vocabulary = sorted(set(Cats.values()))
    Out = []
    for Id, _, Objects in Picked:
        if Id not in Got:
            continue
        if Rng.random() < 0.35:   # Clancy's own words for the job: the nearest piece of trash
            Rows = [[N, *B] for N, B, _ in Objects]
            Task = Lowest(Rows, range(len(Rows)))
            Out.append(Row(Got[Id], Rng.choice(["each piece", "trash", "the trash", "a piece of trash", "the litter"]),
                           Reply(Rows, Task, Objects[Task][2] or Octagon(Objects[Task][1])), "taco-trash"))
        else:
            Out += DetectionRows(Got[Id], Objects, "taco", Vocabulary)
    Log(f"taco: {len(Out)} rows")
    return Out


# ---- check-ins (control retention) ---------------------------------------------------------------------------------

def Balanced(Text, Start):
    Depth = 0
    for J in range(Start, len(Text)):
        if Text[J] == "{":
            Depth += 1
        elif Text[J] == "}":
            Depth -= 1
            if Depth == 0:
                return Text[Start:J + 1]
    return None


def StepIn(Text):
    """The NEXT STEP's motion_proposal JSON string in the prompt (the first one on a line naming the NEXT STEP)."""
    for Match in re.finditer(r'"motion_proposal":\s*\{', Text):
        Line = Text[Text.rfind("\n", 0, Match.start()) + 1:Match.start()]
        if "NEXT STEP" in Line:
            return Balanced(Text, Match.end() - 1)
    return None


def Jitter(Step: dict) -> dict:
    Out = json.loads(json.dumps(Step))
    R = Rng.uniform
    if isinstance(Out.get("target_cm"), dict):
        for K in Out["target_cm"]:
            Out["target_cm"][K] = round(float(Out["target_cm"][K]) + R(-3.5, 3.5), 1)
    if isinstance(Out.get("move_delta_cm"), dict):
        for K in Out["move_delta_cm"]:
            V = float(Out["move_delta_cm"][K])
            Out["move_delta_cm"][K] = round(V + R(-2.0, 2.0), 1) if V else V
    if "wrist_pitch_degrees" in Out:
        Out["wrist_pitch_degrees"] = round(min(max(float(Out["wrist_pitch_degrees"]) + R(-7, 7), -90), 30), 1)
    for K in ("gripper_before", "gripper_after", "gripper"):
        if isinstance(Out.get(K), (int, float)) and not isinstance(Out.get(K), bool):
            Out[K] = round(min(max(float(Out[K]) + R(-0.15, 0.15), 0.0), 1.0), 2)
    for T in Out.get("direct_servo_targets") or []:
        if "target_raw" in T:
            T["target_raw"] = int(T["target_raw"] + Rng.randint(-60, 60))
        if "target_fraction" in T:
            T["target_fraction"] = round(min(max(float(T["target_fraction"]) + R(-0.15, 0.15), 0.0), 1.0), 2)
    return Out


def Checkins(Args):
    sys.path.insert(0, str(Cache / "eval" / "compare-2026-12-03"))
    import Common
    import TaskReplay
    Out, Real, Synthetic, Skipped = [], 0, 0, Counter()
    for R in Common.Checkins("2026-12-04"):
        if not str(R["request"].get("model", "")).startswith("qwen4"):
            continue
        Content = R["reply"]["message"]["content"]
        Parsed = Common.ParseReply(Content)
        if not Parsed["valid_action"] or "task_status" not in Content:
            Skipped["invalid or not a check-in"] += 1
            continue
        Messages = R["request"]["messages"]
        Last = [M["content"] for M in Messages if M["role"] == "user" and M.get("content")][-1]
        Step = StepIn(Last)
        Plan = json.loads(Step) if Step else None
        Motion = (Parsed["parsed"] or {}).get("motion_proposal")
        if Plan is not None and not (Parsed["status"] == "continue" and TaskReplay.Agrees(Plan, Motion, TaskReplay.CurrentTip(Last))):
            Skipped["NEXT STEP not copied"] += 1
            continue
        if isinstance(Motion, dict) and "target_cm" in Motion and not Motion["target_cm"]:
            Skipped["null target"] += 1
            continue

        def Convert(Msgs, Answer):
            Rows = []
            for M in Msgs:
                Parts = []
                if M.get("content"):
                    Parts.append({"type": "text", "text": M["content"]})
                for Image in M.get("images") or []:
                    Parts.append({"type": "image", "image": str(Captures / "2026-12-04" / "recording" / Image["image_file"])})
                if M["role"] == "assistant":
                    Rows.append({"role": "assistant", "content": M.get("content", "")})
                elif Parts:
                    Rows.append({"role": M["role"], "content": Parts})
            Rows.append({"role": "assistant", "content": Answer})
            return {"messages": Rows, "kind": "checkin", "source": "checkin-real" if Answer == Content else "checkin-synthetic"}
        Out += [Convert(Messages, Content)] * Args.real_repeat
        Real += 1
        if Plan is not None:
            for _ in range(Args.synthetic):
                New = Jitter(Plan)
                NewText = json.dumps(New, separators=(",", ":"))
                Msgs = [dict(M, content=M["content"].replace(Step, NewText)) if M.get("content") and Step in M["content"] else M for M in Messages]
                Reply_ = dict(Parsed["parsed"])
                Reply_["motion_proposal"] = New
                Out.append(Convert(Msgs, json.dumps(Reply_, ensure_ascii=False)))
                Synthetic += 1
    Log(f"checkins: {Real} real + {Synthetic} synthetic (skipped {dict(Skipped)})")
    return Out


# ---- retention ------------------------------------------------------------------------------------------------------

def Retain(Args):
    HeldImages = set()
    for Line in (Captures / "2026-12-04" / "recording" / "grounding.jsonl").read_text(encoding="utf-8").splitlines():
        R = json.loads(Line)
        if R.get("time", "") >= HoldOutFrom and isinstance(R.get("image"), dict):
            HeldImages.add(Path(R["image"]["image_file"]).name)
    Trash = [json.loads(L) for L in (Cache / "r2-data" / "rows" / "clancy-trash-v2" / "train.jsonl").read_text(encoding="utf-8").splitlines() if L.strip()]
    Kept = [T for T in Trash if Path(T["image"]).name not in HeldImages]
    Out = [{"messages": [{"role": "user", "content": [{"type": "image", "image": T["image"]}, {"type": "text", "text": T["prompt"]}]},
                         {"role": "assistant", "content": T["answer"]}], "kind": "trash-v2", "source": "trash-v2"} for T in Kept]
    sys.path.insert(0, str(Here))
    from BuildQwen4Mix import Convert, TrashMarker
    Short = json.loads((Cache / "exports" / "round2-mix" / "export" / "llamafactory" / "clancy_pointing_train.json").read_text(encoding="utf-8"))
    Short = [R for R in Short if TrashMarker not in R["messages"][0]["content"]]
    Rng.shuffle(Short)
    for R in Short[:Args.r2]:
        Row_ = Convert(R, "r2-short")
        Row_["source"] = "r2-short"
        Out.append(Row_)
    Log(f"retain: {len(Kept)} trash-v2 (of {len(Trash)}; {len(Trash) - len(Kept)} on held-out frames) + {min(Args.r2, len(Short))} r2 short")
    return Out


PublicSources = ("refcoco", "refcocoplus", "refcocog", "lvis", "objects365", "openimages", "taco")


def Phrase(Text: str) -> str | None:
    for Line in Text.splitlines():
        if Line.startswith("The user asked for: "):
            return Line[len("The user asked for: "):].split(". The image may NOT contain it.")[0]
    return None


def Reworked(R: dict) -> dict:
    """2026-12-04, after the first clancy-qwen4-vision: a public image's boxes are no complete inventory (Open Images,
    RefCOCO and TACO label a class or two an image; the first run learned to list only the asked-for kind on Clancy's
    desk). A single-call row stays only when its image has at least MinKinds kinds of object; any other becomes the
    bridge's strict task query (object_locator._task_query_prompt: one box or []), which claims no inventory."""
    Source = R.get("source", "")
    if not Source.split("-")[0] in PublicSources:
        return R
    Answer = json.loads(R["messages"][1]["content"])
    Rows = Answer if isinstance(Answer, list) else Answer["objects"]
    if len({Row[0] for Row in Rows}) >= MinKinds and len(Rows) >= 3:
        return R
    Text = R["messages"][0]["content"][0]["text"]
    Image = R["messages"][0]["content"][1]["image"]
    Asked = Phrase(Text)
    if Asked is not None:
        Number = Answer.get("task") if isinstance(Answer, dict) else None
        Hit = [Rows[Number - 1]] if Number else []
    else:
        Name = Rng.choice(sorted({Row[0] for Row in Rows}))
        Asked = Rng.choice(["the {}", "{}", "a {}"]).format(Name)
        Hit = [Rows[Lowest(Rows, [I for I, Row in enumerate(Rows) if Row[0] == Name])]]
    Reply_ = json.dumps([{"label": Row[0], "box": Row[1:5]} for Row in Hit])
    return {"messages": [{"role": "user", "content": [{"type": "text", "text": Locator._task_query_prompt(Asked)}, {"type": "image", "image": Image}]},
                         {"role": "assistant", "content": Reply_}], "kind": "ground", "source": Source.split("-")[0] + "-query" + ("-absent" if not Hit else "")}


MinKinds = 3


def Main():
    Parser = argparse.ArgumentParser()
    Parser.add_argument("--parts", default="desk,refcoco,lvis,openimages,taco,checkins,retain")
    Parser.add_argument("--out", type=Path, default=Cache / "exports" / "qwen4-vision")
    Parser.add_argument("--refcoco", type=int, default=4000)
    Parser.add_argument("--lvis", type=int, default=2000)
    Parser.add_argument("--objects365", type=int, default=2000)
    Parser.add_argument("--openimages", type=int, default=3500)
    Parser.add_argument("--synthetic", type=int, default=8, help="synthetic copies per NEXT STEP check-in")
    Parser.add_argument("--real-repeat", type=int, default=2, help="each real check-in this many times")
    Parser.add_argument("--r2", type=int, default=1500)
    Parser.add_argument("--desk-repeat", type=int, default=2, help="Clancy's desk rows this many times")
    Parser.add_argument("--no-rework", action="store_true", help="keep every public row as a single call (the first vision run)")
    Args = Parser.parse_args()
    (Args.out / "parts").mkdir(parents=True, exist_ok=True)
    Coco = None
    for Part in filter(None, Args.parts.split(",")):
        global Rng
        Rng = random.Random(hash(Part) % 1000 if False else sum(map(ord, Part)))
        Log(f"== {Part}")
        if Part in ("refcoco", "lvis") and Coco is None:
            Coco = CocoInstances()
        Rows = {"desk": lambda: Desk(Args), "refcoco": lambda: RefCoco(Args, Coco), "lvis": lambda: Lvis(Args, Coco),
                "objects365": lambda: Objects365(Args), "openimages": lambda: OpenImages(Args), "taco": lambda: Taco(Args),
                "checkins": lambda: Checkins(Args), "retain": lambda: Retain(Args)}[Part]()
        with open(Args.out / "parts" / f"{Part}.jsonl", "w", encoding="utf-8") as File:
            File.writelines(json.dumps(R) + "\n" for R in Rows)
    # Assemble whatever parts exist.
    Short, Long, Counts = [], [], Counter()
    for File in sorted((Args.out / "parts").glob("*.jsonl")):
        for Line in File.read_text(encoding="utf-8").splitlines():
            R = json.loads(Line)
            if not Args.no_rework:
                R = Reworked(R)
            Copies = Args.desk_repeat if R.get("source", "").startswith("desk") else 1
            Counts[R.get("source", File.stem)] += Copies
            (Long if R["kind"] == "checkin" else Short).extend([R] * Copies)
    Bad = [P["image"] for R in Short + Long for M in R["messages"] if isinstance(M["content"], list) for P in M["content"]
           if P["type"] == "image" and ("2026-12-02" in P["image"] or not Path(P["image"]).is_file())]
    if Bad:
        raise SystemExit(f"{len(Bad)} images held out or missing, e.g. {Bad[:3]}")
    random.Random(1).shuffle(Short)
    for Name, Items in (("short", Short), ("checkins", Long)):
        with open(Args.out / f"{Name}.jsonl", "w", encoding="utf-8") as File:
            File.writelines(json.dumps(R) + "\n" for R in Items)
    Summary = {"short": len(Short), "checkins": len(Long), "by_source": dict(sorted(Counts.items()))}
    (Args.out / "summary.json").write_text(json.dumps(Summary, indent=2))
    Log(json.dumps(Summary, indent=1))


if __name__ == "__main__":
    Main()
