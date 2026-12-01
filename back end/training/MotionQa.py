"""Training rows from Clancy's own recorded motion, labelled by forward kinematics and the automatic outcome labels,
with no person labelling anything (training/README.md, step 2c). The VLA-style half of the data Aaran approved on
2026-11-18 ("Yes, do both"): what a robot-learning dataset teaches from joint states, asked of the pointing model.

Every route the arm flew is in route_timing.jsonl (30 Hz joint frames: [seconds from the route's start, stage, the six
raw servo steps, velocities]; the record is written when the route ends, so it started run_s before "t"), and while a
task ran the depth camera's colour stream was recorded (recording/video/*_depthcam.mp4, each frame's wall time in its
.frames.jsonl). The bridge's own conversion (an unconnected BridgeController: raw steps to IK angles, CadKinematics,
WorkspaceFrame.json) gives the tool point in the display frame, and the saved camera model (camera_calibration.json,
the frame the locator measures objects in) projects it into that camera's image. Rows:

  gripper_point     where the gripper's tool point is in the frame ({"answer": [x, y]}, the 0-1000 grid)
  gripper_path      where it goes over the next 2 s, 5 points 0.4 s apart ({"answer": [[x, y], ...]})
  next_step         the task's next step from the steps so far: move across the desk, lower, lift, close or open the
                    gripper (each route's main motion: the tool point's displacement and the gripper's change)
  task_done         at a task's end, did it succeed (EpisodeOutcome's label: settled tasks only)
  progress          how far through a task that succeeded the frame is (0 to 1)
  gripper_nearer    at a /locate capture taken while the arm stood still after a route: which of two measured objects
                    is closer to the gripper, and gripper_distance: how far the gripper is from one (cm, 3D)

Only what was recorded after the saved camera model's fit (its fitted_at; CalibrationSince picks the days): before it the camera stood elsewhere. Days
before 2026-11-07 are converted with the stock gripper's tool point (StockGripperGeometry), later ones with the soft
gripper's. A point must land inside the image (Margin); every row's image is that camera's own frame (video frames
extracted to <out>/frames as JPEG, or the capture's image). The split is ClancyData.Split, the pointing set's.

  python MotionQa.py export --out <folder> [--captures <folder>] [--per-route 3] [--max-train 1500] [--seed 0] [--frames <folder>]
      writes train.jsonl, test.jsonl, summary.json and the frames (default <out>/frames) (ExportPointingSft.py --mix takes train.jsonl)
  python MotionQa.py preview --day 2026-11-13 --route 10 --out <file.png>
      draws the projected arm and tool point on five frames of one route, for checking the projection by eye
"""

from __future__ import annotations

import argparse
import bisect
import collections
import contextlib
import json
import math
import os
import random
import sys
import tempfile
import time
from pathlib import Path
from typing import Any, Iterator

import ClancyData

import SpatialQa  # noqa: E402  (ClancyData put back end on the path)

Joints = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
CalibrationSince = "2026-10-14"      # camera_calibration.json's fit (fitted_at 2026-10-14T09:33:55); the camera moved before
SoftGripperSince = "2026-11-07"      # b6329b9: the soft TPU gripper, its tool point 2.5 cm further out
FrameGapS = 0.05                     # a video frame this close to the wanted time
Margin = 0.02                        # of the image: a point this near the edge is left out
PathStepS, PathSteps = 0.4, 5
MoveCm, GripperRaw = 3.0, 150        # a route's main motion: the tool point moved this far, the jaws this many steps
NearerMarginCm = 4.0
StillAfterRouteS = 300.0             # a capture this soon after a route ended, before the next began, has its end pose
CheckinRaw = 30                      # a check-in's servo steps this far from the route's end pose: the arm moved since
PerCapture = 2                       # gripper_distance and gripper_nearer questions per capture
StillGapS = (1.0, 60.0)              # a gap between two routes in one video this long gives one still frame of the end pose
Steps = ("move across the desk", "lower", "lift", "close the gripper", "open the gripper")
Kinds = ("gripper_point", "gripper_path", "next_step", "task_done", "progress", "gripper_nearer", "gripper_distance")
PointToleranceGrid, PathToleranceGrid, ProgressTolerance = 40.0, 60.0, 0.15

Grid = "x,y are integers on a 0-1000 grid over the image: 0,0 is the top-left corner and 1000,1000 the bottom-right corner."
ToolPoint = "the robot gripper's tool point: the working point at the end of its jaws, where it closes on things"


def _Prompt(Lines: list[str], Format: str) -> str:
    return "\n".join(["You answer questions about the image from a robot arm's workspace camera.", *Lines,
                      "Reply with ONLY one line of JSON, no prose, no code fences.", Format])


def PointPrompt() -> str:
    return _Prompt([f"Point at {ToolPoint}.", Grid], 'The answer is the point: {"answer": [x, y]}')


def PathPrompt(Task: str | None, Now: list[int]) -> str:
    Doing = f'The robot is doing the task "{Task}". ' if Task else ""
    return _Prompt([f"{Doing}Its gripper's tool point (the working point at the end of its jaws) is at {Now} now. Where will it be over the next "
                    f"{PathSteps * PathStepS:g} seconds? Give {PathSteps} points, {PathStepS:g} s apart.", Grid],
                   'The answer is the list of points: {"answer": [[x, y], [x, y], [x, y], [x, y], [x, y]]}')


def StepPrompt(Task: str, Done: list[str]) -> str:
    return _Prompt([f'The robot is doing the task "{Task}". Its steps so far: {", ".join(Done) if Done else "none yet"}.',
                    f"What does the arm do next: {', '.join(Steps[:-1])} or {Steps[-1]}?"],
                   'The answer is one of the steps, as the question names it: {"answer": "lift"}')


def DonePrompt(Task: str) -> str:
    return _Prompt([f'The robot was asked: "{Task}". This is the end of its attempt. Did it succeed?'], 'The answer is "yes" or "no": {"answer": "yes"}')


def ProgressPrompt(Task: str) -> str:
    return _Prompt([f'The robot is doing the task "{Task}", and will finish it. How far through the task is it in this image?'],
                   'The answer is a fraction from 0 (just started) to 1 (done): {"answer": 0.5}')


def NearPrompt(Question: str, Form: str) -> str:
    return SpatialQa.Prompt(Question, Form)


# ---------- the arm and the camera ----------

class Arm:
    """The bridge's own raw-to-pose conversion, offline: an unconnected BridgeController (no serial port is opened, no
    thread started, nothing written). Built on first use; the session-record folder it would use points at a throwaway
    one while it is built, so nothing of the live checkout's is touched."""

    def __init__(Self) -> None:
        Saved = os.environ.get("SO101_CAPTURES_ROOT")
        try:
            with tempfile.TemporaryDirectory(prefix="motionqa-") as Folder:
                os.environ["SO101_CAPTURES_ROOT"] = Folder
                import bridge_server
                Self.Controller = bridge_server.BridgeController()
        finally:
            if Saved is None:
                os.environ.pop("SO101_CAPTURES_ROOT", None)
            else:
                os.environ["SO101_CAPTURES_ROOT"] = Saved

    def Pose(Self, Raw: list[int] | dict[str, int]) -> tuple[list[list[float]], float]:
        """Display-frame joint positions (the last is the tool point, cm) and the gripper's raw step."""
        Values = Raw if isinstance(Raw, dict) else dict(zip(Joints, Raw))
        for Name in Joints:
            Servo = Self.Controller.servos[Name]
            Servo.present_raw, Servo.gui_angle_raw = int(Values[Name]), None
        Points, _ = Self.Controller.ArmFrames(Self.Controller._current_ik_angles())
        return Points, float(Values["gripper"])

    def Tool(Self, Raw) -> list[float]:
        return Self.Pose(Raw)[0][-1]


@contextlib.contextmanager
def Gripper(Day: str) -> Iterator[None]:
    """The tool point the arm wore that day: the stock jaws before SoftGripperSince."""
    if Day >= SoftGripperSince:
        yield
        return
    import StockGripperGeometry
    with StockGripperGeometry.Active():
        yield


def CameraModel(Root: Path) -> dict[str, Any] | None:
    try:
        Model = json.loads((Path(Root).parent / "camera_calibration.json").read_text(encoding="utf-8")).get("camera_model")
    except (OSError, ValueError):
        return None
    return Model if isinstance(Model, dict) and Model.get("type") == "pinhole_depth_v1" else None


def FittedAt(Model: dict[str, Any]) -> float:
    """When the camera model was fitted (its fitted_at, the PC's local time), as wall-clock seconds; 0 if not recorded."""
    try:
        return time.mktime(time.strptime(str(Model.get("fitted_at"))[:19], "%Y-%m-%dT%H:%M:%S"))
    except (TypeError, ValueError, OverflowError):
        return 0.0


def Project(Points, Model: dict[str, Any]) -> list[tuple[float, float]]:
    """Display-frame points (cm) to the camera's native pixels (DepthGeometry, the saved model's pose and lens)."""
    import numpy as np
    import DepthGeometry
    Intrinsics = {Key: Model[Key] for Key in ("fx", "fy", "cx", "cy", "dist")}
    Camera = DepthGeometry.DisplayToCamera(np.asarray(Points, dtype=float).reshape(-1, 3), Model)
    if (Camera[:, 2] <= 1.0).any():
        return []
    return [(float(U), float(V)) for U, V in DepthGeometry.Project(Camera, Intrinsics)]


def ToGrid(Pixel: tuple[float, float], Size: tuple[int, int]) -> list[int] | None:
    U, V = Pixel[0] / Size[0], Pixel[1] / Size[1]
    if not (Margin <= U <= 1 - Margin and Margin <= V <= 1 - Margin):
        return None
    return [int(round(U * 1000)), int(round(V * 1000))]


# ---------- the record ----------

def Routes(Recording: Path) -> list[dict[str, Any]]:
    """route_timing.jsonl's routes, oldest first, each with its wall-clock start (written at its end: t - run_s).
    Calibration routes are kept (they move the arm too) but marked: no row is made from them."""
    Out = []
    for Record in ClancyData.ReadJsonl(Recording / "route_timing.jsonl"):
        Frames = Record.get("frames") or []
        if len(Frames) < 2 or list(Record.get("joints") or Joints) != list(Joints):
            continue
        Start = float(Record["t"]) - float(Record.get("run_s") or Frames[-1][0])
        Out.append({"start": Start, "end": float(Record["t"]), "frames": Frames, "fault": Record.get("fault"), "calibration": bool(Record.get("calibration"))})
    return sorted(Out, key=lambda Route: Route["start"])


def RawAt(Route: dict[str, Any], Wall: float) -> list[int]:
    """The joint state at a wall time inside a route (its last frame at or before; the end pose after it)."""
    Frames = Route["frames"]
    Offsets = [float(Frame[0]) for Frame in Frames]
    Index = max(0, bisect.bisect_right(Offsets, Wall - Route["start"]) - 1)
    return [int(Value) for Value in Frames[Index][2]]


def CheckinRaws(Recording: Path) -> list[tuple[float, list[int]]]:
    """The servo steps each model check-in quoted ("<joint>: present_raw N", as TestDeskGateGolden reads them), by time."""
    import re
    Out = []
    for Record in ClancyData.ReadJsonl(Recording / "ai.jsonl"):
        if Record.get("kind") == "model" and not Record.get("preload"):
            Raws = dict(re.findall(r"(shoulder_pan|shoulder_lift|elbow_flex|wrist_flex|wrist_roll|gripper): present_raw (\d+)", json.dumps(Record.get("request"))))
            if len(Raws) == len(Joints):
                Out.append((float(Record.get("t") or 0), [int(Raws[Name]) for Name in Joints]))
    return sorted(Out)


class Videos:
    """The day's depth-camera colour videos and their frames' wall times."""

    def __init__(Self, Recording: Path) -> None:
        Self.Items = []
        for File in sorted((Recording / "video").glob("*_depthcam.frames.jsonl")):
            Frames = [Frame for Frame in ClancyData.ReadJsonl(File) if isinstance(Frame.get("t"), (int, float))]
            Video = File.with_name(File.name.replace(".frames.jsonl", ".mp4"))
            if Frames and Video.is_file():
                Self.Items.append((Video, [float(Frame["t"]) for Frame in Frames], [int(Frame.get("i", Number)) for Number, Frame in enumerate(Frames)]))

    def Covers(Self, Start: float, End: float) -> bool:
        return any(Times[0] <= Start and End <= Times[-1] for _, Times, _ in Self.Items)

    def At(Self, Wall: float) -> tuple[Path, int] | None:
        for Video, Times, Indices in Self.Items:
            if Times[0] - FrameGapS <= Wall <= Times[-1] + FrameGapS:
                Index = bisect.bisect_left(Times, Wall)
                Best = min((Candidate for Candidate in (Index - 1, Index) if 0 <= Candidate < len(Times)), key=lambda Candidate: abs(Times[Candidate] - Wall))
                if abs(Times[Best] - Wall) <= FrameGapS:
                    return Video, Indices[Best]
        return None


class FrameStore:
    """Video frames written as JPEG once each (Out/<day>-<video>-<index>.jpg), read in index order per video."""

    def __init__(Self, Out: Path) -> None:
        Self.Out = Path(Out).resolve()
        Self.Sources: dict[str, tuple[Path, int]] = {}

    def Want(Self, Day: str, Video: Path, Index: int) -> str:
        Name = str(Self.Out / f"{Day}-{Video.stem}-{Index:06d}.jpg")
        Self.Sources[Name] = (Video, Index)
        return Name

    def Write(Self, Names: set[str]) -> int:
        """The named frames not written yet, decoded once per video in frame order."""
        import cv2
        Self.Out.mkdir(parents=True, exist_ok=True)
        ByVideo: dict[Path, list[tuple[int, str]]] = collections.defaultdict(list)
        for Name in Names:
            if Name in Self.Sources and not Path(Name).is_file():
                Video, Index = Self.Sources[Name]
                ByVideo[Video].append((Index, Name))
        Written = 0
        for Video, Items in ByVideo.items():
            Capture = cv2.VideoCapture(str(Video))
            try:
                Position = -2
                for Index, Name in sorted(Items):
                    if Index != Position + 1:
                        Capture.set(cv2.CAP_PROP_POS_FRAMES, Index)
                    Ok, Image = Capture.read()
                    Position = Index
                    if Ok:
                        cv2.imwrite(Name, Image, [cv2.IMWRITE_JPEG_QUALITY, 90])
                        Written += 1
            finally:
                Capture.release()
        return Written


def StepOf(Arm_: Arm, Route: dict[str, Any]) -> str | None:
    """A route's main motion, from the tool point's displacement and the gripper's change (None: too small to name)."""
    First, Last = Route["frames"][0][2], Route["frames"][-1][2]
    A, B = Arm_.Tool(First), Arm_.Tool(Last)
    Rise, Across = B[2] - A[2], math.hypot(B[0] - A[0], B[1] - A[1])
    Jaws = int(Last[5]) - int(First[5])
    if max(abs(Rise), Across) < MoveCm:
        return "open the gripper" if Jaws >= GripperRaw else "close the gripper" if Jaws <= -GripperRaw else None
    if abs(Rise) >= Across:
        return "lift" if Rise > 0 else "lower"
    return "move across the desk"


# ---------- the rows ----------

def _Row(Day: str, Id: str, Image: str, Kind: str, Prompt: str, Want: Any, Form: str, **Extra: Any) -> dict[str, Any]:
    return {"id": Id, "image": Image, "prompt": Prompt, "answer": json.dumps({"answer": Want}), "kind": Kind, "form": Form,
            "want": Want, "day": Day, "split": ClancyData.Split(Day), "tier": "motion_fk", "source": "clancy-motion", **Extra}


def _TaskAt(Tasks: list[ClancyData.Task], When: float) -> ClancyData.Task | None:
    return next((Item for Item in Tasks if Item.Start - 5 <= When <= Item.End + 5), None)


def DayRows(Root: Path, Day: str, Arm_: Arm, Model: dict[str, Any], Store: FrameStore, PerRoute: int, Rng: random.Random) -> list[dict[str, Any]]:
    Recording = Path(Root) / Day / "recording"
    Size = tuple(int(Value) for Value in (Model.get("image_size") or [1280, 720]))
    Clips = Videos(Recording)
    Tasks = ClancyData.Tasks(Recording.parent)
    Rows: list[dict[str, Any]] = []
    AllRoutes = Routes(Recording)
    Done: dict[int, list[str]] = collections.defaultdict(list)
    with Gripper(Day):
        for Number, Route in enumerate(AllRoutes):
            if Route["calibration"] or Route["start"] < FittedAt(Model):
                continue
            Task = _TaskAt(Tasks, Route["start"])
            Step = StepOf(Arm_, Route)
            Key = id(Task) if Task else -1
            InVideo = Clips.Covers(Route["start"], Route["end"])
            if Task and Step and InVideo:
                Frame = Clips.At(Route["start"])
                if Frame:
                    Image = Store.Want(Day, *Frame)
                    Rows.append(_Row(Day, f"{Day}-r{Number}-step", Image, "next_step", StepPrompt(Task.Text, Done[Key][-6:]), Step, "choice",
                                     choices=list(Steps), task=Task.Text))
            if Task and Step:
                Done[Key].append(Step)
            if not InVideo:
                continue
            Length = Route["end"] - Route["start"]
            Offsets = sorted({0.0, Length} | {Rng.uniform(0, Length) for _ in range(max(0, PerRoute - 2))})[:PerRoute]
            for Index, Offset in enumerate(Offsets):
                Wall = Route["start"] + Offset
                Frame = Clips.At(Wall)
                Pixels = Project([Arm_.Tool(RawAt(Route, Wall))], Model)
                Point = ToGrid(Pixels[0], Size) if Pixels else None
                if not Frame or Point is None:
                    continue
                Image = Store.Want(Day, *Frame)
                Rows.append(_Row(Day, f"{Day}-r{Number}-p{Index}", Image, "gripper_point", PointPrompt(), Point, "point"))
                if Index < 2 and Offset < Length - PathStepS:
                    Path_ = Project([Arm_.Tool(RawAt(Route, Wall + PathStepS * (Step_ + 1))) for Step_ in range(PathSteps)], Model)
                    Points = [ToGrid(Pixel, Size) for Pixel in Path_]
                    if len(Points) == PathSteps and all(Points) and math.dist(Points[0], Points[-1]) + math.dist(Point, Points[0]) >= 20:
                        Rows.append(_Row(Day, f"{Day}-r{Number}-path{Index}", Image, "gripper_path", PathPrompt(Task.Text if Task else None, Point),
                                         Points, "path", task=Task.Text if Task else None))
        for Number, (Route, Next) in enumerate(zip(AllRoutes, AllRoutes[1:])):
            # The arm holds a route's end pose until the next one starts: one still frame from the middle of each gap.
            Gap = Next["start"] - Route["end"]
            if not Route["calibration"] and Route["end"] >= FittedAt(Model) and StillGapS[0] <= Gap <= StillGapS[1] and Clips.Covers(Route["end"], Next["start"]):
                Wall = Route["end"] + Gap / 2
                Frame = Clips.At(Wall)
                Pixels = Project([Arm_.Tool(Route["frames"][-1][2])], Model)
                Point = ToGrid(Pixels[0], Size) if Pixels else None
                if Frame and Point is not None:
                    Rows.append(_Row(Day, f"{Day}-r{Number}-still", Store.Want(Day, *Frame), "gripper_point", PointPrompt(), Point, "point"))
        for Number, Task in enumerate(Tasks):
            Label = (Task.Outcome or {}).get("label")
            Inside = [Route for Route in AllRoutes if Task.Start - 5 <= Route["start"] <= Task.End + 5 and not Route["calibration"]]
            if Label not in ("success", "failure") or not Inside or Inside[0]["start"] < FittedAt(Model):
                continue
            Last = Inside[-1]["end"] + 0.5
            Frame = Clips.At(Last)
            if Frame:
                Rows.append(_Row(Day, f"{Day}-t{Number}-done", Store.Want(Day, *Frame), "task_done", DonePrompt(Task.Text),
                                 "yes" if Label == "success" else "no", "yesno", task=Task.Text, outcome=Task.Outcome))
            if Label == "success" and Task.End > Task.Start:
                for Index, Route in enumerate(Inside):
                    Frame = Clips.At(Route["start"])
                    if Frame:
                        Share = round(min(1.0, max(0.0, (Route["start"] - Task.Start) / (Task.End - Task.Start))), 2)
                        Rows.append(_Row(Day, f"{Day}-t{Number}-progress{Index}", Store.Want(Day, *Frame), "progress", ProgressPrompt(Task.Text),
                                         Share, "fraction", task=Task.Text))
        Rows += NearRows(Recording, Day, Arm_, Model, AllRoutes, Rng)
    return Rows


def NearRows(Recording: Path, Day: str, Arm_: Arm, Model: dict[str, Any], AllRoutes: list[dict[str, Any]], Rng: random.Random) -> list[dict[str, Any]]:
    """At /locate captures taken while the arm stood at a route's end pose (no route since, no check-in saw it elsewhere):
    the tool point in the capture's image, and gripper-relative questions about the measured objects."""
    Grounding = list(ClancyData.ReadJsonl(Recording / "grounding.jsonl"))
    if not Grounding or not AllRoutes:
        return []
    Times, Images = ClancyData._Images(Grounding)
    Mirrored = {Record.get("depth_seq") for Record in ClancyData.ReadJsonl(Recording / "ai.jsonl")
                if Record.get("kind") == "app" and Record.get("type") == "vision" and Record.get("mirrored")}
    Starts = [Route["start"] for Route in AllRoutes]
    Size = tuple(int(Value) for Value in (Model.get("image_size") or [1280, 720]))
    Checkins = CheckinRaws(Recording)
    Rows = []
    for Locate in Grounding:
        if Locate.get("kind") != "locate" or not Locate.get("ok") or not Locate.get("depth") or Locate.get("depth_seq") in Mirrored:
            continue
        When = float(Locate.get("t") or 0)
        Image = ClancyData._ImageFor(Locate, Times, Images)
        if Image is None or not (Recording / Image["image"]["image_file"]).is_file():
            continue
        Taken = float(Image.get("t") or When) - float(Image.get("duration_ms") or 0) / 1000  # the call's record is written at its end
        if Taken < FittedAt(Model):
            continue  # before the camera model was fitted: the camera may have stood elsewhere
        Before = bisect.bisect_right(Starts, Taken) - 1
        if Before < 0 or AllRoutes[Before]["end"] > Taken or Taken - AllRoutes[Before]["end"] > StillAfterRouteS:
            continue
        if Before + 1 < len(AllRoutes) and AllRoutes[Before + 1]["start"] <= When:
            continue
        Pose = [int(Value) for Value in AllRoutes[Before]["frames"][-1][2]]
        Until = AllRoutes[Before + 1]["start"] if Before + 1 < len(AllRoutes) else math.inf
        Seen_ = [Raws for At, Raws in Checkins if Taken - 5 <= At <= min(Until, When + 60)]
        if any(max(min(abs(A - B), 4096 - abs(A - B)) for A, B in zip(Raws[:5], Pose[:5])) > CheckinRaw for Raws in Seen_):
            continue  # a check-in between saw the arm elsewhere (moved by hand or outside a route): its pose is not known
        Tool = Arm_.Tool(Pose)
        Pixels = Project([Tool], Model)
        if not Pixels or ToGrid(Pixels[0], Size) is None:
            continue  # the gripper is out of the camera's view: questions about it would not be answerable from the image
        Objects = SpatialQa._Usable(Locate)
        Centre = lambda Object_: (float(Object_["x"]), float(Object_["y"]), (float(Object_["z"]) + float(Object_.get("top_z", Object_["z"]))) / 2)
        Ranked = sorted((math.dist(Tool, Centre(Object_)), Object_["label"].strip()) for Object_ in Objects)
        Picture = str((Recording / Image["image"]["image_file"]).resolve())
        Base = f"{Day}-{When:.3f}"
        Rows.append(_Row(Day, f"{Base}-p", Picture, "gripper_point", PointPrompt(), ToGrid(Pixels[0], Size), "point"))
        for Index, (Distance, Name) in enumerate(Ranked[:PerCapture]):
            Rows.append(_Row(Day, f"{Base}-gd{Index}", Picture, "gripper_distance",
                             NearPrompt(Rng.choice([f"How far is the tip of the robot's gripper from the {Name}?",
                                                    f"What is the distance from the robot gripper's tip to the centre of the {Name}?"]), "number"),
                             round(Distance, 1), "number"))
        Seen = {"tool_cm": [round(Value, 1) for Value in Tool], "tool_point": ToGrid(Pixels[0], Size)}
        for Row in Rows[len(Rows) - min(PerCapture, len(Ranked)):]:
            Row.update(Seen)
        Pairs = [(A, B) for Number, A in enumerate(Ranked) for B in Ranked[Number + 1:] if B[0] - A[0] >= NearerMarginCm]
        Rng.shuffle(Pairs)
        for Index, (A, B) in enumerate(Pairs[:PerCapture]):
            First, Second = (A, B) if Rng.random() < 0.5 else (B, A)
            Close = Rng.random() < 0.5
            Want = A[1] if Close else B[1]
            Rows.append(_Row(Day, f"{Base}-gn{Index}", Picture, "gripper_nearer",
                             NearPrompt(f"Which is {'closer to' if Close else 'farther from'} the robot's gripper: the {First[1]} or the {Second[1]}?", "choice"),
                             Want, "choice", choices=[First[1], Second[1]], **Seen))
    return Rows


def Collect(Root: Path | None, Store: FrameStore, PerRoute: int = 3, Seed: int = 0, Say=print) -> list[dict[str, Any]]:
    """Every row of every day on or after CalibrationSince (frames only named in Store, not written yet)."""
    Root = Path(Root) if Root else ClancyData.CapturesRoot()
    Model = CameraModel(Root)
    if Model is None:
        raise FileNotFoundError(f"no saved camera model beside {Root}")
    Arm_ = Arm()
    Rows: list[dict[str, Any]] = []
    for Folder in sorted(Path(Root).glob("20??-??-??")):
        if Folder.name < CalibrationSince or not (Folder / "recording" / "route_timing.jsonl").is_file():
            continue
        Before = len(Rows)
        Rows += DayRows(Root, Folder.name, Arm_, Model, Store, PerRoute, random.Random(f"{Seed}-{Folder.name}"))
        Say(f"{Folder.name}: {len(Rows) - Before} rows")
    return Rows


def Cap(Rows: list[dict[str, Any]], MaxRows: int, Seed: int) -> list[dict[str, Any]]:
    """At most MaxRows, the kinds in turn so no kind crowds out the rest (each kind's rows shuffled, days mixed)."""
    if len(Rows) <= MaxRows:
        return Rows
    Rng = random.Random(Seed)
    ByKind: dict[str, list[dict[str, Any]]] = collections.defaultdict(list)
    for Row in Rows:
        ByKind[Row["kind"]].append(Row)
    for Group in ByKind.values():
        Rng.shuffle(Group)
    Out: list[dict[str, Any]] = []
    while len(Out) < MaxRows and any(ByKind.values()):
        for Kind in Kinds:
            if ByKind.get(Kind) and len(Out) < MaxRows:
                Out.append(ByKind[Kind].pop())
    return sorted(Out, key=lambda Row: Row["id"])


def Score(Reply: str | None, Row: dict[str, Any]) -> dict[str, Any]:
    """A reply against the row: a point within 40 of 1000 of the grid, a path within 60 on average, a fraction within
    0.15; names, yes/no and numbers as SpatialQa scores them."""
    import object_locator
    Form = Row.get("form")
    if Form not in ("point", "path", "fraction"):
        return SpatialQa.Score(Reply, {**Row, "form": Form})
    Parsed = object_locator._extract_json_object(Reply or "")
    Got = Parsed.get("answer") if isinstance(Parsed, dict) else None
    IsNumber = lambda Value: isinstance(Value, (int, float)) and not isinstance(Value, bool) and math.isfinite(Value)
    IsPoint = lambda Value: isinstance(Value, (list, tuple)) and len(Value) == 2 and all(IsNumber(Part) for Part in Value)
    if Form == "fraction":
        if not IsNumber(Got):
            return {"valid": False, "correct": False}
        Error = abs(float(Got) - float(Row["want"]))
        return {"valid": True, "correct": Error <= ProgressTolerance, "error": round(Error, 3)}
    if Form == "point":
        if not IsPoint(Got):
            return {"valid": False, "correct": False}
        Error = math.dist(Got, Row["want"])
        return {"valid": True, "correct": Error <= PointToleranceGrid, "error_grid": round(Error, 1)}
    if not isinstance(Got, (list, tuple)) or len(Got) != len(Row["want"]) or not all(IsPoint(Point) for Point in Got):
        return {"valid": False, "correct": False}
    Error = sum(math.dist(A, B) for A, B in zip(Got, Row["want"])) / len(Got)
    return {"valid": True, "correct": Error <= PathToleranceGrid, "error_grid": round(Error, 1)}


def Export(Out: Path, Captures: Path | None = None, PerRoute: int = 3, MaxTrain: int = 1500, Seed: int = 0, Frames: Path | None = None) -> dict[str, Any]:
    Out = Path(Out)
    Out.mkdir(parents=True, exist_ok=True)
    Store = FrameStore(Frames or Out / "frames")
    Rows = Collect(Captures, Store, PerRoute, Seed)
    Kept = {Name: Cap([Row for Row in Rows if Row["split"] == Name], MaxTrain, Seed) if Name == "train" else [Row for Row in Rows if Row["split"] == Name]
            for Name in ("train", "test")}
    Written = Store.Write({Row["image"] for Items in Kept.values() for Row in Items})
    Report: dict[str, Any] = {"out": str(Out), "made": time.strftime("%Y-%m-%dT%H:%M:%S"), "captures": str(Captures or ClancyData.CapturesRoot()),
                              "per_route": PerRoute, "max_train": MaxTrain, "seed": Seed, "calibration_since": CalibrationSince,
                              "soft_gripper_since": SoftGripperSince, "rows_before_cap": len(Rows), "frames_written": Written}
    for Name in ("train", "test"):
        Items = [Row for Row in Kept[Name] if Path(Row["image"]).is_file()]
        with open(Out / f"{Name}.jsonl", "w", encoding="utf-8") as File:
            File.writelines(json.dumps(Item) + "\n" for Item in Items)
        Report[Name] = {"rows": len(Items), "images": len({Item["image"] for Item in Items}), "days": sorted({Item["day"] for Item in Items}),
                        "by_kind": dict(collections.Counter(Item["kind"] for Item in Items))}
    Report["frames"] = str(Store.Out)
    Report["frames_mb"] = round(sum(File.stat().st_size for File in Store.Out.glob("*.jpg")) / 1e6, 1) if Store.Out.is_dir() else 0
    (Out / "summary.json").write_text(json.dumps(Report, indent=2), encoding="utf-8")
    return Report


def Preview(Root: Path | None, Day: str, RouteNumber: int, Out: Path, Shift: float = 0.0) -> list[dict[str, Any]]:
    """Five frames of one route with the projected arm (cyan) and tool point (red), tiled into Out, for checking by eye."""
    import cv2
    import numpy as np
    Root = Path(Root) if Root else ClancyData.CapturesRoot()
    Model = CameraModel(Root)
    Recording = Root / Day / "recording"
    Route = Routes(Recording)[RouteNumber]
    Clips, Arm_, Tiles, Notes = Videos(Recording), Arm(), [], []
    with Gripper(Day):
        for Share in (0.0, 0.25, 0.5, 0.75, 1.0):
            Wall = Route["start"] + Share * (Route["end"] - Route["start"]) + Shift
            Frame = Clips.At(Wall)
            if not Frame:
                continue
            Capture = cv2.VideoCapture(str(Frame[0]))
            Capture.set(cv2.CAP_PROP_POS_FRAMES, Frame[1])
            Ok, Image = Capture.read()
            Capture.release()
            if not Ok:
                continue
            Points, _ = Arm_.Pose(RawAt(Route, Wall))
            Pixels = Project(Points, Model)
            for A, B in zip(Pixels, Pixels[1:]):
                cv2.line(Image, (int(A[0]), int(A[1])), (int(B[0]), int(B[1])), (255, 255, 0), 2)
            cv2.circle(Image, (int(Pixels[-1][0]), int(Pixels[-1][1])), 9, (0, 0, 255), 2)
            Notes.append({"share": Share, "pixel": [round(Pixels[-1][0], 1), round(Pixels[-1][1], 1)], "tool_cm": [round(Value, 1) for Value in Points[-1]]})
            Tiles.append(cv2.resize(Image, (640, 360)))
    if Tiles:
        while len(Tiles) % 2:
            Tiles.append(np.zeros_like(Tiles[0]))
        cv2.imwrite(str(Out), np.vstack([np.hstack(Tiles[Index:Index + 2]) for Index in range(0, len(Tiles), 2)]))
    return Notes


def Main(Arguments: list[str] | None = None) -> int:
    Parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    Commands = Parser.add_subparsers(dest="command", required=True)
    Make = Commands.add_parser("export")
    Make.add_argument("--captures", type=Path, default=None)
    Make.add_argument("--out", type=Path, default=None)
    Make.add_argument("--per-route", type=int, default=3)
    Make.add_argument("--max-train", type=int, default=1500)
    Make.add_argument("--seed", type=int, default=0)
    Make.add_argument("--frames", type=Path, default=None, help="where the extracted video frames go (default <out>/frames)")
    Look = Commands.add_parser("preview")
    Look.add_argument("--captures", type=Path, default=None)
    Look.add_argument("--day", required=True)
    Look.add_argument("--route", type=int, required=True)
    Look.add_argument("--out", type=Path, required=True)
    Look.add_argument("--shift", type=float, default=0.0, help="seconds added to the route's start (checking the timing)")
    Args = Parser.parse_args(Arguments)
    if Args.command == "preview":
        print(json.dumps(Preview(Args.captures, Args.day, Args.route, Args.out, Args.shift), indent=1))
        return 0
    Report = Export(Args.out or ClancyData.OutputRoot() / "sft" / f"motion-{time.strftime('%Y%m%d-%H%M%S')}", Args.captures,
                    Args.per_route, Args.max_train, Args.seed, Args.frames)
    print(json.dumps(Report, indent=2))
    return 0 if Report["train"]["rows"] else 1


if __name__ == "__main__":
    sys.exit(Main())
