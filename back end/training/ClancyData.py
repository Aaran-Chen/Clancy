"""Pointing examples from what Clancy already recorded, labelled with no person in the loop (training/README.md).

Source: the session record (captures/<day>/recording): every /locate the bridge ran (grounding.jsonl "locate": the
measured objects with their boxes, which one the task query picked, the depth frame in depth/<sha1>.png), the image it
measured (the "single_call" / "grounding" record of the same call, in images/<sha1>.jpg) and the app's events
(ai.jsonl "app": the task's prompt, its check-ins, the grasp retries and how it ended). The training-data episodes
(DatasetRecorder.py) hold the same records for everything recorded since 2026-11-17.

Each example is one image, a phrase and the point on it, with a tier saying how much the label can be trusted:
  verified_success   the task's object as the locator measured it (task match, measured in depth), in a task that
                     then ended in a strong automatic success (EpisodeOutcome: the app finished the grasp, holding it)
  task_match_depth   the same in a task that did not end in a failure that doubts the object (closed on nothing,
                     lift empty): the locator's own pick, checked in depth
  self_label         every other object the locator measured in depth, under its own label ("point at the mug")
  absent_by_locator  a task object the locator did not find (target null): weakest, off by default
The point is the measured box's centre on the 0-1000 grid the pointing prompt uses (SpatialGrounding.Prompt). The
split is by day, fixed by the date (every fifth calendar day is test, Split), so one scene never sits in both.
"""

from __future__ import annotations

import bisect
import datetime
import hashlib
import json
import os
import sys
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Iterator

Backend = Path(__file__).resolve().parent.parent
if str(Backend) not in sys.path:
    sys.path.insert(0, str(Backend))

import EpisodeOutcome  # noqa: E402

Tiers = ("verified_success", "task_match_depth", "self_label", "absent_by_locator")
DefaultTiers = ("verified_success", "task_match_depth", "self_label")
ImageKinds = ("single_call", "grounding", "task_query")
ImageWindowS = 120.0
DoubtingFailures = {"closed_on_nothing", "lift_empty", "lift_lost", "slipped"}
RobotWords = {"robot", "robotic", "arm", "gripper", "claw", "servo", "cart", "camera", "basket", "bin"}


def CapturesRoot() -> Path:
    """SO101_CAPTURES_ROOT, else the captures the replays read (in a worktree, the main checkout's; read only)."""
    if os.environ.get("SO101_CAPTURES_ROOT"):
        return Path(os.environ["SO101_CAPTURES_ROOT"])
    import RecordedCaptures
    return RecordedCaptures.Root()


def DatasetsRoot() -> Path:
    """SO101_DATASETS_ROOT, else this checkout's back end/datasets, else (a worktree) the main checkout's."""
    if os.environ.get("SO101_DATASETS_ROOT"):
        return Path(os.environ["SO101_DATASETS_ROOT"])
    Own = Backend / "datasets"
    if any(Own.glob("20*/*/episode.json")):
        return Own
    import RecordedCaptures
    Main = RecordedCaptures._MainCheckout()
    return Main / "back end" / "datasets" if Main and (Main / "back end" / "datasets").is_dir() else Own


def OutputRoot() -> Path:
    """Where exports and evaluations are written: SO101_DATASETS_ROOT, else this checkout's back end/datasets
    (git-ignored). Never the main checkout's from a worktree: that one is only read."""
    return Path(os.environ.get("SO101_DATASETS_ROOT") or Backend / "datasets")


def ReadJsonl(File: Path) -> Iterator[dict[str, Any]]:
    try:
        Handle = open(File, encoding="utf-8", errors="replace")
    except OSError:
        return
    with Handle:
        for Line in Handle:
            try:
                Record = json.loads(Line)
            except ValueError:
                continue
            if isinstance(Record, dict):
                yield Record


def Split(Day: str) -> str:
    """Every fifth calendar day is held out for testing, by the date itself, so a day never changes sides as days are
    added (on the recordings to 2026-11-17: 10-25, 10-30 and 11-14, 45 of the 301 task check-ins)."""
    try:
        Ordinal = datetime.date.fromisoformat(Day).toordinal()
    except ValueError:
        Ordinal = hashlib.sha1(Day.encode()).digest()[0]
    return "test" if Ordinal % 5 == 4 else "train"


@dataclass
class Task:
    """One AI task as the app recorded it: from its first prompt to its end, with the automatic label."""
    Day: str
    Text: str
    Start: float
    End: float
    Events: list[dict[str, Any]] = field(default_factory=list)
    Framework: str = "base"
    Outcome: dict[str, Any] = field(default_factory=dict)

    @property
    def Retries(Self) -> int:
        return sum(1 for Event in Self.Events if Event.get("type") == "grasp_retry" and Event.get("phase") == "failed")

    @property
    def ModelCalls(Self) -> int:
        return sum(1 for Event in Self.Events if Event.get("type") == "reply")


def Tasks(Day: Path) -> list[Task]:
    """The day's AI tasks from ai.jsonl's app events (a task starts at a prompt with no task running, or a new task's
    first step, and ends at its task_end), each labelled by EpisodeOutcome's rules, the recorder's."""
    Out: list[Task] = []
    Current: Task | None = None
    for Record in ReadJsonl(Day / "recording" / "ai.jsonl"):
        if Record.get("kind") != "app":
            continue
        Type, When = Record.get("type"), float(Record.get("t") or 0)
        Starts = Type == "prompt" and (Current is None or (Record.get("task_step") in (1, None) and Record.get("task") != Current.Text))
        if Starts:
            if Current is not None:
                Out.append(Current)
            Current = Task(Day.parent.name, str(Record.get("task") or Record.get("prompt") or ""), When, When)
        if Current is None:
            continue
        Current.Events.append(Record)
        Current.End = When
        if Type == "ai_framework" and Record.get("framework") in ("base", "spatial", "skills", "pi05"):
            Current.Framework = Record["framework"]
        if Type == "spatial_grounding":
            Current.Framework = "spatial"
        if Type == "task_end":
            Out.append(Current)
            Current = None
    if Current is not None:
        Out.append(Current)
    for Item in Out:
        End = next((Event for Event in reversed(Item.Events) if Event.get("type") == "task_end"), None)
        Item.Outcome = EpisodeOutcome.Label("ai_task", Item.Events, (End or {}).get("reason"))
    return Out


@dataclass
class Example:
    Id: str
    Day: str
    Image: str
    ImageSize: list[int]
    Phrase: str
    Label: str | None
    Box: list[float] | None
    Point: list[int] | None
    Tier: str
    Split: str
    DepthFile: str | None
    DepthSeq: int | None
    Mirrored: bool
    Task: str | None
    Outcome: str | None
    Framework: str
    Measured: dict[str, float] | None
    T: float

    def ToJson(Self) -> dict[str, Any]:
        return asdict(Self)


def _Images(Records: list[dict[str, Any]]) -> tuple[list[float], list[dict[str, Any]]]:
    Kept = sorted((Record for Record in Records if Record.get("kind") in ImageKinds and isinstance(Record.get("image"), dict)
                   and Record["image"].get("image_file")), key=lambda Record: float(Record.get("t") or 0))
    return [float(Record.get("t") or 0) for Record in Kept], Kept


def _ImageFor(Locate: dict[str, Any], Times: list[float], Images: list[dict[str, Any]]) -> dict[str, Any] | None:
    """The image the locate measured: the last full-frame model call of the same /locate before it."""
    When = float(Locate.get("t") or 0)
    Index = bisect.bisect_right(Times, When) - 1
    while Index >= 0 and When - Times[Index] <= ImageWindowS:
        Record = Images[Index]
        if list(Record.get("image_size") or []) == list(Locate.get("image_size") or []) \
                and (Record.get("task_object") or None) in (None, Locate.get("task_object")):
            return Record
        Index -= 1
    return None


def _TaskAt(Day: list[Task], When: float) -> Task | None:
    for Item in Day:
        if Item.Start - 2 <= When <= Item.End + 2:
            return Item
    return None


def _Mirrored(Events: list[dict[str, Any]], Seq: Any) -> bool:
    for Event in Events:
        if Event.get("type") == "vision" and Seq is not None and Event.get("depth_seq") == Seq:
            return bool(Event.get("mirrored"))
    return False


def Center(Box: list[float]) -> list[int]:
    return [int(round((Box[0] + Box[2]) / 2 * 1000)), int(round((Box[1] + Box[3]) / 2 * 1000))]


def RobotPart(Label: str) -> bool:
    return any(Word in RobotWords for Word in Label.lower().replace("-", " ").split())


def Collect(Root: Path | None = None, Tiers_: tuple[str, ...] = DefaultTiers, Days: list[str] | None = None) -> list[Example]:
    """Every pointing example in the session record under Root (module notes), oldest first."""
    Root = Path(Root) if Root else CapturesRoot()
    Out: list[Example] = []
    for Folder in sorted(Root.glob("20??-??-??")):
        if Days and Folder.name not in Days:
            continue
        Recording = Folder / "recording"
        Grounding = list(ReadJsonl(Recording / "grounding.jsonl"))
        if not Grounding:
            continue
        Times, Images = _Images(Grounding)
        DayTasks = Tasks(Folder)
        AppEvents = [Event for Item in DayTasks for Event in Item.Events]
        for Locate in Grounding:
            if Locate.get("kind") != "locate" or not Locate.get("ok") or not Locate.get("depth"):
                continue
            Image = _ImageFor(Locate, Times, Images)
            if Image is None or not (Recording / Image["image"]["image_file"]).is_file():
                continue
            When = float(Locate.get("t") or 0)
            Task_ = _TaskAt(DayTasks, When)
            Label = (Task_.Outcome.get("label") if Task_ else None)
            Strong = bool(Task_) and Task_.Outcome.get("strength") == "strong"
            Doubted = bool(Task_) and bool(DoubtingFailures & set(Task_.Outcome.get("failure_kinds") or []))
            Common = dict(Day=Folder.name, Image=str((Recording / Image["image"]["image_file"]).resolve()),
                          ImageSize=list(Locate.get("image_size") or []), Split=Split(Folder.name),
                          DepthFile=str((Recording / Locate["depth_file"]).resolve()) if Locate.get("depth_file") else None,
                          DepthSeq=Locate.get("depth_seq"), Mirrored=_Mirrored(AppEvents, Locate.get("depth_seq")),
                          Task=Task_.Text if Task_ else None, Outcome=Label, Framework=Task_.Framework if Task_ else "base", T=When)
            TaskObject = Locate.get("task_object") or None
            Objects = [Object_ for Object_ in Locate.get("objects") or [] if isinstance(Object_, dict) and Object_.get("method") == "depth"
                       and isinstance(Object_.get("box"), list) and len(Object_["box"]) == 4 and isinstance(Object_.get("label"), str)]
            Matches = [Object_ for Object_ in Objects if Object_.get("task_match")]
            Used = set()
            if TaskObject and Matches:
                Object_ = Matches[0]
                Tier = "verified_success" if Strong and Label == "success" else "task_match_depth"
                if not Doubted and Tier in Tiers_:
                    Out.append(Example(Id=f"{Folder.name}-{When:.3f}-task", Phrase=TaskObject["phrase"], Label=Object_["label"],
                                       Box=[float(Value) for Value in Object_["box"]], Point=Center(Object_["box"]), Tier=Tier,
                                       Measured={Key: Object_[Key] for Key in ("x", "y", "z", "top_z") if isinstance(Object_.get(Key), (int, float))},
                                       **Common))
                Used.add(id(Object_))
            elif TaskObject and not Matches and "absent_by_locator" in Tiers_:
                Out.append(Example(Id=f"{Folder.name}-{When:.3f}-absent", Phrase=TaskObject["phrase"], Label=None, Box=None, Point=None,
                                   Tier="absent_by_locator", Measured=None, **Common))
            if "self_label" in Tiers_:
                for Number, Object_ in enumerate(Objects):
                    if id(Object_) in Used or RobotPart(Object_["label"]):
                        continue
                    Out.append(Example(Id=f"{Folder.name}-{When:.3f}-{Number}", Phrase=Object_["label"], Label=Object_["label"],
                                       Box=[float(Value) for Value in Object_["box"]], Point=Center(Object_["box"]), Tier="self_label",
                                       Measured={Key: Object_[Key] for Key in ("x", "y", "z", "top_z") if isinstance(Object_.get(Key), (int, float))},
                                       **Common))
    return Out


def Intrinsics(Root: Path | None = None) -> dict[str, Any] | None:
    """The depth camera's intrinsics from the saved camera model (pinhole_depth_v1) of the checkout whose captures
    these are, for lifting a recorded pixel with its recorded depth."""
    Root = Path(Root) if Root else CapturesRoot()
    for File in (Root.parent / "camera_calibration.json", Backend / "camera_calibration.json"):
        try:
            Model = json.loads(File.read_text(encoding="utf-8")).get("camera_model") or {}
        except (OSError, ValueError):
            continue
        if Model.get("type") == "pinhole_depth_v1" and all(Key in Model for Key in ("fx", "fy", "cx", "cy", "image_size")):
            return {"fx": Model["fx"], "fy": Model["fy"], "cx": Model["cx"], "cy": Model["cy"], "dist": Model.get("dist"),
                    "width": Model["image_size"][0], "height": Model["image_size"][1]}
    return None


def Lift(DepthFile: str | None, Grid: list[float], Mirrored: bool, Intrinsics_: dict[str, Any] | None) -> list[float] | None:
    """A 0-1000 grid point lifted with the recorded depth PNG (uint16 mm): the camera point (cm), or None."""
    if not DepthFile or not Intrinsics_:
        return None
    import cv2
    import DepthGeometry
    Depth = cv2.imread(DepthFile, cv2.IMREAD_UNCHANGED)
    if Depth is None:
        return None
    Height, Width = Depth.shape[:2]
    Sx, Sy = Width / float(Intrinsics_.get("width") or Width), Height / float(Intrinsics_.get("height") or Height)
    Scaled = {**Intrinsics_, "fx": Intrinsics_["fx"] * Sx, "cx": Intrinsics_["cx"] * Sx, "fy": Intrinsics_["fy"] * Sy, "cy": Intrinsics_["cy"] * Sy}
    U, V = min(Grid[0] / 1000 * Width, Width - 0.5), min(Grid[1] / 1000 * Height, Height - 0.5)
    Result = DepthGeometry.PointAtPixel(Depth, U, V, Scaled, Mirrored)
    return [float(Value) for Value in Result["camera_cm"]] if Result.get("ok") else None
