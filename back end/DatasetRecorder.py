"""Training data from every session: each AI task, manual jog and hand-guided motion becomes an episode on disk.

Aaran, 2026-11-17: "start logging everything as training data". Fully passive: it records what happens during
normal use, labels each episode's outcome automatically (EpisodeOutcome.py) and never asks for anything. On by
default; Settings in the app turns it off and on (POST /dataset/settings, kept in datasets/settings.json).

It must never slow the arm. The bridge's 30 Hz control loop never calls into it: a sampler thread reads the arms'
last positions and goals (plain attribute reads, no lock of the bridge) and the camera's newest frame at SampleHz,
and hands them to a writer thread through a queue that never blocks: past QueueFrames frames in flight a frame is
dropped and counted (Status()["drops"]). The writer does the encoding (OpenCV and PyAV release the interpreter lock
while they work: a 30 Hz loop beside a writer encoding flat out was late by 1.1 ms at worst, 0.6 ms idle).

Episodes (one task, one attempt, or one stretch of manual motion):
  ai_task     from the page's task start to its end (POST /dataset/task: start, alive every 15 s, end), with the
              active AI framework (Frameworks: "base", "spatial", "skills" for Clancy + SmolVLA, "pi05" for
              Clancy + π0.5); a page that goes quiet ends it after LeaseS, and one past MaxEpisodeS is cut
  manual      motion with no AI task (sliders, IK, Home, jogs): from the first tick a joint moves to ManualIdleS after
              the last
  hand_guide  the same while the bridge's hand guiding runs
Between episodes nothing is written.

Layout (git-ignored, inside the project): back end/datasets/YYYY-MM-DD/HHMMSS_mmm_<kind>/
  episode.json        what the episode is: task, framework, times, arms and their servo ranges, camera intrinsics, the
                      files, the counts and drops, the automatic outcome, any thumbs up/down (SchemaVersion)
  frames.parquet      one row per tick: both arms' present and goal positions (raw servo steps), velocity commands,
                      grasp holds, torque, motion; which RGB and depth frame (index into the videos) goes with it
                      (frames.jsonl while it records: a crash leaves that, which the exporter reads too)
  rgb.mp4             the depth camera's colour view, H.264 at RgbSize, fragmented (playable after a crash), times in ms
  depth.mkv           its aligned depth, FFV1 16-bit millimetres (lossless) at DepthSize, every DepthEvery'th tick
  events.jsonl        everything the app recorded meanwhile (prompts, parsed replies and choices, the grasp plan, its
                      result, retries with their reasons, the task end) and the bridge's own task signals
  model_calls.jsonl   at the end: every model request and reply in the episode's time (captures/<day>/recording/ai.jsonl,
                      grounding.jsonl, spatial.jsonl), raw, with the images they carried in images/ and the /locate
                      depth in depth/ (hard links to the captures' copies, so no extra space)
LeRobotExport.py turns these into a LeRobotDataset v3.0 (the lerobot package is not installed here; the format is
written to its spec and checked by TestLeRobotExport.py, not by lerobot itself).

Nothing here deletes an episode. Prune.py does, by hand only. Below MinimumFreeBytes free the frames pause (the
events are still kept) and Status says why; DiskSpace.py warns well before that.
"""

from __future__ import annotations

import collections
import datetime
import json
import os
import queue
import shutil
import threading
import time
from dataclasses import dataclass
from fractions import Fraction
from pathlib import Path
from typing import Any, Callable

import cv2
import numpy as np

import EpisodeOutcome

BackendRoot = Path(__file__).resolve().parent
SchemaVersion = "clancy-episode-v1"
RecorderVersion = "dataset-recorder-v1"
SampleHz = 10.0
DepthEvery = 2                 # depth at 5 fps
RgbSize = (640, 360)
DepthSize = (320, 180)
RgbCrf = 26
QueueFrames = 40               # 4 s of ticks in flight at most: beyond that a tick's frame is dropped
QueueEvents = 20000            # events and episode boundaries; full only if the writer stopped
LeaseS = 180.0
MaxEpisodeS = 3600.0
ManualIdleS = 3.0
MoveThresholdRaw = 8           # about 0.7 degrees between ticks: noise is 1-2 steps
# The page's events and its task signals travel separately: the task_end event can arrive just after the end signal,
# and the first prompt just before the start signal. So an ended task keeps taking its events for CloseGraceS, and an
# AI task opens with the events of the PreEventsS before it.
CloseGraceS = 2.0
PreEventsS = 10.0
MinimumFreeBytes = 10e9
DiskCheckS = 30.0
FlushEveryS = 1.0
Joints = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
# The page's AI framework values (src/lib/AiFramework.ts). "skills" is Clancy + SmolVLA and "pi05" Clancy + π0.5: the
# same Qwen + Skills pipeline with another skill policy, so an episode says which policy ran. (Until 2026-11-21 only the
# first two were kept and a skills task was tagged "base".)
Frameworks = ("base", "spatial", "skills", "pi05")
SettingsName = "settings.json"
LogNames = ("ai.jsonl", "grounding.jsonl", "spatial.jsonl")


def DefaultRoot() -> Path:
    return Path(os.environ.get("SO101_DATASETS_ROOT") or BackendRoot / "datasets")


def DefaultCaptures() -> Path:
    return Path(os.environ.get("SO101_CAPTURES_ROOT") or BackendRoot / "captures")


def IsoTime(When: float) -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(When)) + f".{int(When % 1 * 1000):03d}Z"


@dataclass
class CameraSample:
    """The camera's newest frame: its sequence, time (unix s), JPEG bytes and aligned depth (uint16 mm, or None)."""
    Seq: int
    Time: float
    Jpeg: bytes | None
    DepthMm: np.ndarray | None


def ArmSample(Id: str, Present: list[int | None], Goal: list[int | None], Command: list[int | None] | None = None,
              GraspHold: list[bool] | None = None, FeedbackOk: list[bool] | None = None, Torque: bool = False,
              Route: bool = False, HandGuide: bool = False, Connected: bool = True, Fault: bool = False) -> dict[str, Any]:
    """One arm as the sampler reads it (the bridge's adapter, DatasetBridge.ReadArms, builds these). Fault: a motion
    fault or protection trip is latched now."""
    Count = len(Joints)
    return {"id": Id, "present": list(Present), "goal": list(Goal), "command": list(Command or [None] * Count),
            "grasp_hold": list(GraspHold or [False] * Count), "feedback_ok": list(FeedbackOk or [True] * Count),
            "torque": bool(Torque), "route": bool(Route), "hand_guide": bool(HandGuide), "connected": bool(Connected),
            "fault": bool(Fault)}


def _Moving(Previous: list[dict[str, Any]] | None, Arms: list[dict[str, Any]]) -> tuple[bool, bool]:
    """(any arm moving, hand guiding): a velocity command, a route, hand guiding, or a joint moved MoveThresholdRaw."""
    Guide = any(Arm["hand_guide"] for Arm in Arms)
    if Guide or any(Arm["route"] or any(Value is not None for Value in Arm["command"]) for Arm in Arms):
        return True, Guide
    if Previous:
        Before = {Arm["id"]: Arm for Arm in Previous}
        for Arm in Arms:
            Old = Before.get(Arm["id"])
            if Old and any(A is not None and B is not None and abs(A - B) >= MoveThresholdRaw
                           for A, B in zip(Arm["present"], Old["present"])):
                return True, Guide
    return False, Guide


class _Episode:
    """The sampler's view of the open episode (the writer has its own, _EpisodeFiles)."""

    def __init__(Self, Id: str, Kind: str, Started: float, TaskId: str | None = None, Task: str = "",
                 Framework: str | None = None):
        Self.Id, Self.Kind, Self.Started, Self.TaskId, Self.Task, Self.Framework = Id, Kind, Started, TaskId, Task, Framework
        Self.LastWord = Started
        Self.LastMotion = Started
        Self.Ticks = 0
        Self.Frames = 0
        Self.LastSeq = -1
        Self.LastDepthSeq = -1
        Self.HandGuide = Kind == "hand_guide"
        # Faults that began during the episode (a latched one at its start is not counted), for the outcome.
        Self.Faults = 0
        Self.FaultNow: set[str] | None = None
        Self.CloseAt: float | None = None
        Self.Why = ""


class _EpisodeFiles:
    """One episode's folder and open files, owned by the writer thread alone."""

    def __init__(Self, Folder: Path, Meta: dict[str, Any], CapturesRoot: Path, LogOffsets: dict[str, int] | None = None):
        Self.Folder, Self.Meta, Self.CapturesRoot = Folder, Meta, CapturesRoot
        Self.Started = float(Meta["started_t"])
        Self.Frames = open(Folder / "frames.jsonl", "a", encoding="utf-8")
        Self.Events = open(Folder / "events.jsonl", "a", encoding="utf-8")
        Self.EventList: list[dict[str, Any]] = []
        Self.Rgb = Self.RgbStream = Self.Depth = Self.DepthStream = None
        Self.RgbCount = Self.DepthCount = Self.Rows = 0
        Self.RgbPts = Self.DepthPts = -1
        Self.LastFlush = time.monotonic()
        Self.GraspHoldAtEnd: bool | None = None
        Self.Error: str | None = None
        # Where each day's session logs ended when the episode began: the model calls are read from there at its end.
        Self.LogOffsets = LogOffsets if LogOffsets is not None else LogOffsetsAt(CapturesRoot, Self.Started)

    def _OpenRgb(Self, Width: int, Height: int) -> None:
        import av
        Self.Rgb = av.open(str(Self.Folder / "rgb.mp4"), "w",
                           options={"movflags": "frag_keyframe+empty_moov+default_base_moof"})
        Stream = Self.Rgb.add_stream("libx264", rate=int(round(SampleHz)))
        Stream.width, Stream.height, Stream.pix_fmt = Width, Height, "yuv420p"
        Stream.time_base = Fraction(1, 1000)
        Stream.options = {"preset": "veryfast", "crf": str(RgbCrf), "tune": "zerolatency", "threads": "2"}
        Self.RgbStream = Stream

    def _OpenDepth(Self, Width: int, Height: int) -> None:
        import av
        Self.Depth = av.open(str(Self.Folder / "depth.mkv"), "w")
        Stream = Self.Depth.add_stream("ffv1", rate=max(1, int(round(SampleHz / DepthEvery))))
        Stream.width, Stream.height, Stream.pix_fmt = Width, Height, "gray16le"
        Stream.time_base = Fraction(1, 1000)
        Self.DepthStream = Stream

    def AddRgb(Self, Jpeg: bytes, When: float) -> int:
        import av
        Encoded = np.frombuffer(Jpeg, dtype=np.uint8)
        Image = cv2.imdecode(Encoded, cv2.IMREAD_REDUCED_COLOR_2)
        if Image is None:
            return -1
        if (Image.shape[1], Image.shape[0]) != RgbSize:
            Image = cv2.resize(Image, RgbSize, interpolation=cv2.INTER_AREA)
        if Self.Rgb is None:
            Self._OpenRgb(*RgbSize)
        Pts = max(int(round((When - Self.Started) * 1000)), Self.RgbPts + 1)
        Frame = av.VideoFrame.from_ndarray(np.ascontiguousarray(Image), format="bgr24")
        Frame.pts, Frame.time_base = Pts, Fraction(1, 1000)
        for Packet in Self.RgbStream.encode(Frame):
            Self.Rgb.mux(Packet)
        Self.RgbPts = Pts
        Self.RgbCount += 1
        return Self.RgbCount - 1

    def AddDepth(Self, DepthMm: np.ndarray, When: float) -> int:
        import av
        Small = cv2.resize(np.ascontiguousarray(DepthMm, dtype=np.uint16), DepthSize, interpolation=cv2.INTER_NEAREST)
        if Self.Depth is None:
            Self._OpenDepth(*DepthSize)
        Pts = max(int(round((When - Self.Started) * 1000)), Self.DepthPts + 1)
        Frame = av.VideoFrame.from_ndarray(Small, format="gray16le")
        Frame.pts, Frame.time_base = Pts, Fraction(1, 1000)
        for Packet in Self.DepthStream.encode(Frame):
            Self.Depth.mux(Packet)
        Self.DepthPts = Pts
        Self.DepthCount += 1
        return Self.DepthCount - 1

    def AddRow(Self, Row: dict[str, Any]) -> None:
        Self.Frames.write(json.dumps(Row, separators=(",", ":")) + "\n")
        Self.Rows += 1
        Holds = Row.get("grasp_hold")
        if Holds:
            Self.GraspHoldAtEnd = any(Holds)
        if time.monotonic() - Self.LastFlush >= FlushEveryS:
            Self.Frames.flush()
            Self.Events.flush()
            Self.LastFlush = time.monotonic()

    def AddEvent(Self, Record: dict[str, Any]) -> None:
        Self.Events.write(json.dumps(Record, default=str, separators=(",", ":")) + "\n")
        if len(Self.EventList) < QueueEvents:
            Self.EventList.append(Record)

    def _CloseVideo(Self) -> None:
        for Container, Stream in ((Self.Rgb, Self.RgbStream), (Self.Depth, Self.DepthStream)):
            if Container is None:
                continue
            try:
                for Packet in Stream.encode():
                    Container.mux(Packet)
            finally:
                Container.close()
        Self.Rgb = Self.Depth = None

    def _WriteParquet(Self) -> bool:
        """frames.jsonl -> frames.parquet; the jsonl is removed once the parquet reads back with every row."""
        Source = Self.Folder / "frames.jsonl"
        try:
            import pyarrow as pa
            import pyarrow.parquet as pq
        except ImportError:
            return False
        Rows = [json.loads(Line) for Line in Source.read_text(encoding="utf-8").splitlines() if Line.strip()]
        if not Rows:
            return False
        Columns: dict[str, list[Any]] = collections.defaultdict(list)
        for Row in Rows:
            for Key in Rows[0]:
                Columns[Key].append(Row.get(Key))
        Table = pa.table({Key: pa.array(Values) for Key, Values in Columns.items()})
        Target = Self.Folder / "frames.parquet"
        pq.write_table(Table, Target)
        if pq.read_metadata(Target).num_rows == len(Rows):
            Source.unlink()  # our own temporary form of the same rows
            return True
        return False

    def _JoinModelCalls(Self, Ended: float) -> int:
        """The session logs' records in the episode's time, with the images and depth they name hard-linked in."""
        Count = 0
        Out = Self.Folder / "model_calls.jsonl"
        Day = datetime.date.fromtimestamp(Self.Started)
        Last = datetime.date.fromtimestamp(Ended)
        with open(Out, "a", encoding="utf-8") as Target:
            while Day <= Last:
                Folder = Self.CapturesRoot / Day.isoformat() / "recording"
                for Name in LogNames:
                    Offset = Self.LogOffsets.get(Name, 0) if Day == datetime.date.fromtimestamp(Self.Started) else 0
                    for Record in _ReadFrom(Folder / Name, Offset):
                        When = Record.get("t")
                        if not isinstance(When, (int, float)) or not (Self.Started - 1.0 <= When <= Ended + 2.0):
                            continue
                        if Name == "ai.jsonl" and Record.get("kind") != "model":
                            continue  # the app's events came to this episode directly
                        for Relative in _FileRefs(Record):
                            _Link(Folder / Relative, Self.Folder / Relative)
                        Target.write(json.dumps({"log": Name, **Record}, default=str) + "\n")
                        Count += 1
                Day += datetime.timedelta(days=1)
        if not Count:
            Out.unlink(missing_ok=True)
        return Count

    def Close(Self, Ended: float, Why: str, Bridge: dict[str, Any], Extra: dict[str, Any]) -> dict[str, Any]:
        for File in (Self.Frames, Self.Events):
            try:
                File.close()
            except OSError:
                pass
        try:
            Self._CloseVideo()
        except Exception as Exc:
            Self.Error = f"video: {type(Exc).__name__}: {Exc}"
        Parquet = False
        try:
            Parquet = Self._WriteParquet()
        except Exception as Exc:
            Self.Error = f"parquet: {type(Exc).__name__}: {Exc}"
        Calls = 0
        try:
            Calls = Self._JoinModelCalls(Ended)
        except Exception as Exc:
            Self.Error = f"model calls: {type(Exc).__name__}: {Exc}"
        Bridge = {**Bridge, "grasp_hold_at_end": Self.GraspHoldAtEnd}
        Outcome = EpisodeOutcome.Label(Self.Meta["kind"], Self.EventList, Why, Bridge)
        Self.Meta.update(open=False, ended_t=round(Ended, 3), ended_at=IsoTime(Ended), duration_s=round(Ended - Self.Started, 3),
                         end_why=Why, outcome=Outcome, model_calls=Calls, error=Self.Error,
                         counts={"rows": Self.Rows, "rgb_frames": Self.RgbCount, "depth_frames": Self.DepthCount,
                                 "events": len(Self.EventList)},
                         files={"frames": "frames.parquet" if Parquet else "frames.jsonl",
                                "rgb": "rgb.mp4" if Self.RgbCount else None, "depth": "depth.mkv" if Self.DepthCount else None,
                                "events": "events.jsonl", "model_calls": "model_calls.jsonl" if Calls else None},
                         **Extra)
        WriteJson(Self.Folder / "episode.json", Self.Meta)
        return Self.Meta


def _RecordingFolder(Root: Path, When: float) -> Path:
    return Path(Root) / time.strftime("%Y-%m-%d", time.localtime(When)) / "recording"


def LogOffsetsAt(CapturesRoot: Path, When: float) -> dict[str, int]:
    """How long each of the day's session logs is now: an episode reads its model calls from there on."""
    return {Name: _Size(_RecordingFolder(CapturesRoot, When) / Name) for Name in LogNames}


def _Size(File: Path) -> int:
    try:
        return File.stat().st_size
    except OSError:
        return 0


def _ReadFrom(File: Path, Offset: int):
    """The JSON lines of File from byte Offset (a line cut by the offset is skipped)."""
    try:
        with open(File, "rb") as Handle:
            if Offset:
                Handle.seek(Offset - 1)
                if Handle.read(1) != b"\n":
                    Handle.readline()  # the offset fell inside a line: that line was before the episode
            for Line in Handle:
                try:
                    Record = json.loads(Line)
                except ValueError:
                    continue
                if isinstance(Record, dict):
                    yield Record
    except OSError:
        return


def _FileRefs(Value: Any) -> list[str]:
    """The images/... and depth/... files a session-log record names (SessionLog.StoreImages, StoreDepth)."""
    Found = []
    if isinstance(Value, dict):
        for Key in ("image_file", "depth_file"):
            Name = Value.get(Key)
            if isinstance(Name, str) and Name.split("/", 1)[0] in ("images", "depth") and ".." not in Name:
                Found.append(Name)
        for Item in Value.values():
            Found += _FileRefs(Item)
    elif isinstance(Value, list):
        for Item in Value:
            Found += _FileRefs(Item)
    return Found


def _Link(Source: Path, Target: Path) -> None:
    """A hard link (no space taken), a copy where links cannot be made; never overwrites."""
    if Target.exists() or not Source.is_file():
        return
    Target.parent.mkdir(parents=True, exist_ok=True)
    try:
        os.link(Source, Target)
    except OSError:
        try:
            shutil.copy2(Source, Target)
        except OSError:
            pass


def WriteJson(File: Path, Value: Any) -> None:
    Temporary = File.with_name(File.name + ".tmp")
    Temporary.write_text(json.dumps(Value, indent=2, default=str) + "\n", encoding="utf-8")
    os.replace(Temporary, File)


def EpisodeFolder(Root: Path, When: float, Kind: str) -> Path:
    """datasets/YYYY-MM-DD/HHMMSS_mmm_<kind>, made exclusively (-1, -2 when that name was taken)."""
    Day = Path(Root) / time.strftime("%Y-%m-%d", time.localtime(When))
    Day.mkdir(parents=True, exist_ok=True)
    Base = time.strftime("%H%M%S", time.localtime(When)) + f"_{int(When * 1000) % 1000:03d}"
    for Count in range(1000):
        Folder = Day / f"{Base}{f'-{Count}' if Count else ''}_{Kind}"
        try:
            Folder.mkdir()
            return Folder
        except FileExistsError:
            continue
    raise OSError(f"no free episode name for {Base}_{Kind} in {Day}")


class DatasetRecorder:
    """The bridge's training-data recorder. ReadArms() -> [ArmSample]; ReadCamera() -> CameraSample | None; Context()
    -> what an episode's episode.json keeps of the setup (intrinsics, the camera model, servo ranges, versions). None
    of them may block: they run in the sampler thread, never in the control loop, but must not hold its locks."""

    def __init__(Self, Root: Path | None = None, ReadArms: Callable[[], list[dict[str, Any]]] = lambda: [],
                 ReadCamera: Callable[[], CameraSample | None] = lambda: None,
                 Context: Callable[[], dict[str, Any]] = lambda: {}, CapturesRoot: Path | None = None,
                 Hz: float = SampleHz, Clock: Callable[[], float] = time.time, MaxFrames: int = QueueFrames):
        Self.Root = Path(Root) if Root else DefaultRoot()
        Self.CapturesRoot = Path(CapturesRoot) if CapturesRoot else DefaultCaptures()
        Self.ReadArms, Self.ReadCamera, Self.Context = ReadArms, ReadCamera, Context
        Self.Hz, Self.Clock, Self.MaxFrames = float(Hz), Clock, int(MaxFrames)
        Self.Queue: queue.SimpleQueue = queue.SimpleQueue()  # never blocks a put; bounded by the counts below
        Self.CountLock = threading.Lock()
        Self.FramesQueued = Self.EventsQueued = 0
        Self.Drops = {"frames": 0, "events": 0}
        Self.StateLock = threading.Lock()
        Self.Current: _Episode | None = None
        Self.Closing: list[_Episode] = []  # ended, still taking their late events for CloseGraceS
        Self.PreEvents: collections.deque = collections.deque(maxlen=200)  # (t, record) while no episode is open
        Self.EndedTasks: collections.deque = collections.deque(maxlen=50)  # a late "alive" never reopens these
        Self.Previous: list[dict[str, Any]] | None = None
        Self.Enabled = Self._LoadEnabled()
        Self.Stopped = threading.Event()
        Self.Threads: list[threading.Thread] = []
        Self.WriterError: str | None = None
        Self.Paused: str | None = None
        Self.DiskCheckedAt = -1e18
        Self.LastEpisode: dict[str, Any] | None = None
        Self.Closed = 0
        Self.ClosedBytes = 0
        Self.Scanned: dict[str, Any] | None = None
        Self.Tick = 0
        Self.WriterIdle = threading.Event()
        Self.WriterIdle.set()

    # -- settings ------------------------------------------------------------

    def _LoadEnabled(Self) -> bool:
        try:
            return bool(json.loads((Self.Root / SettingsName).read_text(encoding="utf-8")).get("Enabled", True))
        except (OSError, ValueError, AttributeError):
            return True

    def SetEnabled(Self, Enabled: bool) -> dict[str, Any]:
        Enabled = bool(Enabled)
        with Self.StateLock:
            Self.Enabled = Enabled
            if not Enabled and Self.Current is not None:
                Self._CloseLocked(Self.Clock(), "training-data recording was turned off")
        try:
            Self.Root.mkdir(parents=True, exist_ok=True)
            WriteJson(Self.Root / SettingsName, {"Enabled": Enabled, "Note": "Training-data recording (DatasetRecorder.py); "
                                                 "the app's Settings switches it.", "ChangedAt": IsoTime(Self.Clock())})
        except OSError as Exc:
            return {"ok": False, "enabled": Enabled, "error": f"not saved: {Exc}"}
        return {"ok": True, "enabled": Enabled}

    # -- the queue -----------------------------------------------------------

    def _Offer(Self, Item: tuple, Frame: bool) -> bool:
        """Put Item for the writer without ever waiting: False (and counted) when its bound is reached."""
        with Self.CountLock:
            if Frame:
                if Self.FramesQueued >= Self.MaxFrames:
                    Self.Drops["frames"] += 1
                    return False
                Self.FramesQueued += 1
            else:
                if Self.EventsQueued >= QueueEvents:
                    Self.Drops["events"] += 1
                    return False
                Self.EventsQueued += 1
        Self.WriterIdle.clear()
        Self.Queue.put_nowait(Item)
        return True

    # -- episodes (StateLock held) ---------------------------------------------

    def _OpenLocked(Self, Now: float, Kind: str, TaskId: str | None = None, Task: str = "",
                    Framework: str | None = None) -> _Episode:
        Id = time.strftime("%Y%m%d-%H%M%S", time.localtime(Now)) + f"-{int(Now * 1000) % 1000:03d}-{Kind}"
        Episode = _Episode(Id, Kind, Now, TaskId, Task, Framework)
        Self.Current = Episode
        try:
            Context = Self.Context() or {}
        except Exception as Exc:
            Context = {"context_error": f"{type(Exc).__name__}: {Exc}"}
        Meta = {"schema": SchemaVersion, "recorder": RecorderVersion, "id": Id, "kind": Kind, "task": Task or None,
                "task_id": TaskId, "framework": Framework, "open": True, "started_t": round(Now, 3),
                "started_at": IsoTime(Now), "sample_hz": Self.Hz, "depth_every": DepthEvery, "joints": list(Joints),
                "rgb": {"width": RgbSize[0], "height": RgbSize[1], "codec": "h264", "crf": RgbCrf,
                        "note": "the depth camera's colour view, halved; pts in ms from started_t"},
                "depth": {"width": DepthSize[0], "height": DepthSize[1], "codec": "ffv1", "pix_fmt": "gray16le",
                          "unit": "mm", "note": "aligned to the colour view, nearest-neighbour; 0 = no reading"},
                "units": {"present": "raw servo steps (0-4095, STS3215)", "goal": "raw servo steps: the commanded target",
                          "command": "raw servo steps the velocity follower is driving toward, -1 for none"},
                **Context}
        Self._Offer(("open", Id, Meta, LogOffsetsAt(Self.CapturesRoot, Now)), Frame=False)
        if Kind == "ai_task":
            # The page's events of the moments before (its first prompt can come before the start signal).
            for When, Record in Self.PreEvents:
                if When >= Now - PreEventsS:
                    Self._Offer(("event", Id, {**Record, "t": round(When, 3), "before_start": True}), Frame=False)
            Self.PreEvents.clear()
        return Episode

    def _CloseLocked(Self, Now: float, Why: str, Grace: float = 0.0) -> None:
        """Ends the open episode: no more frames; with Grace its late events are still taken until then."""
        Episode, Self.Current = Self.Current, None
        if Episode is None:
            return
        if Episode.TaskId:
            Self.EndedTasks.append(Episode.TaskId)
        Episode.Why = Why
        Episode.CloseAt = Now + Grace
        Episode.EndedAt = Now
        if Grace > 0:
            Self.Closing.append(Episode)
        else:
            Self._SendClose(Episode)

    def _SendClose(Self, Episode: _Episode) -> None:
        Extra = {"ticks": Episode.Ticks, "drops": dict(Self.Drops), "bridge_faults": Episode.Faults,
                 "hand_guided": Episode.HandGuide}
        Self._Offer(("close", Episode.Id, getattr(Episode, "EndedAt", Self.Clock()), Episode.Why, Extra), Frame=False)

    def _FinishClosingLocked(Self, Now: float, All: bool = False) -> None:
        for Episode in [Item for Item in Self.Closing if All or Item.CloseAt <= Now]:
            Self.Closing.remove(Episode)
            Self._SendClose(Episode)

    def TaskSignal(Self, Body: dict[str, Any]) -> dict[str, Any]:
        """The page's task: {"state": "start" | "alive" | "end", "task_id", "task"?, "framework"?, "reason"?}."""
        State, TaskId = Body.get("state"), str(Body.get("task_id") or "")[:80]
        if State not in ("start", "alive", "end") or not TaskId:
            return {"ok": False, "error": 'Send {"state": "start" | "alive" | "end", "task_id": ...}.'}
        Framework = Body.get("framework") if Body.get("framework") in Frameworks else None
        Now = Self.Clock()
        with Self.StateLock:
            Current = Self.Current
            Starts = State == "start" or (State == "alive" and (Current is None or Current.TaskId != TaskId)
                                          and TaskId not in Self.EndedTasks)
            if Starts:
                if not Self.Enabled:
                    return {"ok": True, "recording": False, "enabled": False}
                if Current is not None:
                    Self._CloseLocked(Now, "an AI task started" if Current.Kind != "ai_task" else "a new task replaced it",
                                      Grace=CloseGraceS if Current.Kind == "ai_task" else 0.0)
                Current = Self._OpenLocked(Now, "ai_task", TaskId, str(Body.get("task") or "")[:500], Framework or "base")
            elif Current is None or Current.TaskId != TaskId:
                return {"ok": True, "recording": False, "known": False}
            Current.LastWord = Now
            Self._Offer(("event", Current.Id, {"type": "task_signal", "state": State, "task_id": TaskId, "t": round(Now, 3),
                                               **({"reason": str(Body["reason"])[:300]} if Body.get("reason") else {}),
                                               **({"framework": Framework} if Framework else {})}), Frame=False)
            if State == "end":
                Self._CloseLocked(Now, str(Body.get("reason") or "the task ended")[:300], Grace=CloseGraceS)
            return {"ok": True, "recording": State != "end", "episode": Current.Id}

    def _Target(Self, Record: dict[str, Any]) -> _Episode | None:
        """Which episode an event belongs to: an ended task's own late events (its task_end, or naming its task) go
        to it while it is in its grace; everything else to the open episode."""
        Task, Current = Record.get("task"), Self.Current
        for Episode in reversed(Self.Closing):
            if Episode.Kind != "ai_task":
                continue
            if Current is None:
                return Episode
            if Task and Task == Episode.Task and Task != Current.Task:
                return Episode
            if Record.get("type") == "task_end" and Current.Kind != "ai_task":
                return Episode
        return Current

    def _EventLocked(Self, Record: dict[str, Any], Now: float) -> bool:
        Target = Self._Target(Record)
        if Target is None:
            Self.PreEvents.append((Now, Record))
            return False
        return Self._Offer(("event", Target.Id, {**Record, "t": round(Now, 3)}), Frame=False)

    def Event(Self, Record: dict[str, Any]) -> dict[str, Any]:
        """An app event (App.tsx recordSessionEvent: {"type", ...}) for its episode; with none open it is held a
        little (PreEventsS) for a task about to start, else not kept here (the session record, ai.jsonl, has every
        event anyway)."""
        if not isinstance(Record, dict) or not Record.get("type"):
            return {"ok": False, "error": 'Send one JSON object with a "type".'}
        with Self.StateLock:
            Clean = {Key: Value for Key, Value in Record.items() if Key != "t"}
            Kept = Self._EventLocked(Clean, Self.Clock())
            Target = Self._Target(Clean)
            return {"ok": True, "kept": Kept, "episode": Target.Id if Kept and Target else None}

    def Feedback(Self, Body: dict[str, Any]) -> dict[str, Any]:
        """Optional thumbs up or down and a note on an episode (default: the last one). Never asked for, and the
        automatic label never reads it."""
        Rating = Body.get("rating")
        if Rating not in ("up", "down", None):
            return {"ok": False, "error": 'rating is "up", "down" or null.'}
        Note = str(Body.get("note") or "")[:2000]
        Id = str(Body.get("episode_id") or "") or (Self.LastEpisode or {}).get("id") or (Self.Current.Id if Self.Current else "")
        if not Id:
            return {"ok": False, "error": "No episode yet."}
        Record = {"rating": Rating, "note": Note, "at": IsoTime(Self.Clock())}
        if not Self._Offer(("feedback", Id, Record), Frame=False):
            return {"ok": False, "error": "the writer is behind; try again"}
        if Self.LastEpisode and Self.LastEpisode.get("id") == Id:
            Self.LastEpisode["feedback"] = Record
        return {"ok": True, "episode": Id, "feedback": Record}

    # -- the sampler -----------------------------------------------------------

    def SampleOnce(Self, Now: float | None = None) -> None:
        """One tick: what moves opens or closes a manual episode, and the open episode gets a row and frames."""
        Now = Self.Clock() if Now is None else Now
        Self.Tick += 1
        try:
            Arms = Self.ReadArms() or []
        except Exception:
            Arms = []
        Moving, Guide = _Moving(Self.Previous, Arms)
        Self.Previous = Arms
        if Now - Self.DiskCheckedAt >= DiskCheckS:
            Self.DiskCheckedAt = Now
            try:
                Free = shutil.disk_usage(Self.Root if Self.Root.exists() else Self.Root.parent).free
                Self.Paused = (f"frames paused: only {Free / 1e9:.1f} GB free (needs {MinimumFreeBytes / 1e9:.0f} GB); "
                               "nothing is deleted for it") if Free < MinimumFreeBytes else None
            except OSError:
                pass
        with Self.StateLock:
            Self._FinishClosingLocked(Now)
            while Self.PreEvents and Self.PreEvents[0][0] < Now - PreEventsS:
                Self.PreEvents.popleft()
            Episode = Self.Current
            if Episode is not None:
                Faulted = {Arm["id"] for Arm in Arms if Arm.get("fault")}
                if Episode.FaultNow is not None:
                    Episode.Faults += len(Faulted - Episode.FaultNow)
                Episode.FaultNow = Faulted
            if Episode is not None and Episode.Kind == "ai_task":
                if Now - Episode.LastWord > LeaseS:
                    Self._CloseLocked(Now, f"the page went quiet for {LeaseS:g} s")
                elif Now - Episode.Started > MaxEpisodeS:
                    Self._CloseLocked(Now, f"cut at {MaxEpisodeS:g} s")
            elif Episode is not None:
                if Moving:
                    Episode.LastMotion = Now
                    Episode.HandGuide = Episode.HandGuide or Guide
                if Now - Episode.LastMotion > ManualIdleS or Now - Episode.Started > MaxEpisodeS:
                    Self._CloseLocked(Now, "the arm stopped" if Now - Episode.LastMotion > ManualIdleS else f"cut at {MaxEpisodeS:g} s")
            elif Moving and Self.Enabled:
                Self._OpenLocked(Now, "hand_guide" if Guide else "manual")
            Episode = Self.Current
            if Episode is None or not Self.Enabled:
                return
            Episode.Ticks += 1
            Camera = None
            if Self.Paused is None:
                try:
                    Camera = Self.ReadCamera()
                except Exception:
                    Camera = None
            Jpeg = Depth = None
            if Camera is not None and Camera.Seq != Episode.LastSeq and Camera.Jpeg:
                Jpeg, Episode.LastSeq = Camera.Jpeg, Camera.Seq
            if (Camera is not None and Camera.DepthMm is not None and Episode.Ticks % DepthEvery == 1 % DepthEvery
                    and Camera.Seq != Episode.LastDepthSeq):
                Depth, Episode.LastDepthSeq = Camera.DepthMm, Camera.Seq
            Row = {"t": round(Now, 4), "ts": round(Now - Episode.Started, 4), "tick": Episode.Ticks,
                   "camera_seq": Camera.Seq if Camera is not None else -1,
                   "camera_t": round(Camera.Time, 4) if Camera is not None else None,
                   "present_raw": [(-1 if V is None else int(V)) for Arm in Arms for V in Arm["present"]],
                   "goal_raw": [(-1 if V is None else int(V)) for Arm in Arms for V in Arm["goal"]],
                   "command_raw": [(-1 if V is None else int(V)) for Arm in Arms for V in Arm["command"]],
                   "grasp_hold": [bool(V) for Arm in Arms for V in Arm["grasp_hold"]],
                   "feedback_ok": [bool(V) for Arm in Arms for V in Arm["feedback_ok"]],
                   "torque": [Arm["torque"] for Arm in Arms], "route": [Arm["route"] for Arm in Arms],
                   "connected": [Arm["connected"] for Arm in Arms], "hand_guide": Guide, "moving": Moving}
            if Self._Offer(("frame", Episode.Id, Row, Jpeg, Depth, Camera.Time if Camera is not None else Now), Frame=True):
                Episode.Frames += 1

    def _SampleLoop(Self) -> None:
        Period = 1.0 / Self.Hz
        Next = time.monotonic()
        while not Self.Stopped.is_set():
            try:
                Self.SampleOnce()
            except Exception as Exc:  # the sampler must never die: it is only a recorder
                Self.WriterError = f"sampler: {type(Exc).__name__}: {Exc}"
            Next += Period
            Wait = Next - time.monotonic()
            if Wait < -Period:
                Next = time.monotonic()  # fell behind (a stall): start again from now, no burst
                Wait = 0.0
            Self.Stopped.wait(max(0.0, Wait))

    # -- the writer ------------------------------------------------------------

    def _WriterLoop(Self) -> None:
        Open: dict[str, _EpisodeFiles] = {}
        while True:
            Item = Self.Queue.get()
            if Item is None:
                break
            Kind = Item[0]
            with Self.CountLock:
                if Kind == "frame":
                    Self.FramesQueued -= 1
                else:
                    Self.EventsQueued -= 1
            try:
                Self._Write(Item, Open)
            except Exception as Exc:  # one bad episode never stops the writer
                Self.WriterError = f"{Kind}: {type(Exc).__name__}: {Exc}"
                Files = Open.get(Item[1]) if len(Item) > 1 else None
                if Files is not None:
                    Files.Error = Self.WriterError
            if Self.Queue.empty():
                Self.WriterIdle.set()
        for Id, Files in list(Open.items()):
            try:
                Self._Finish(Files, Self.Clock(), "the recorder stopped", {})
            except Exception as Exc:
                Self.WriterError = f"close: {type(Exc).__name__}: {Exc}"
        Self.WriterIdle.set()

    def _Write(Self, Item: tuple, Open: dict[str, _EpisodeFiles]) -> None:
        Kind, Id = Item[0], Item[1]
        if Kind == "open":
            Meta = Item[2]
            Folder = EpisodeFolder(Self.Root, Meta["started_t"], Meta["kind"])
            Meta["folder"] = Folder.relative_to(Self.Root).as_posix()
            WriteJson(Folder / "episode.json", Meta)
            Open[Id] = _EpisodeFiles(Folder, Meta, Self.CapturesRoot, Item[3] if len(Item) > 3 else None)
        elif Kind == "frame":
            Files = Open.get(Id)
            if Files is None:
                return
            _, _, Row, Jpeg, Depth, CameraTime = Item
            Row["rgb_index"] = Files.AddRgb(Jpeg, CameraTime) if Jpeg is not None else -1
            Row["depth_index"] = Files.AddDepth(Depth, CameraTime) if Depth is not None else -1
            Files.AddRow(Row)
        elif Kind == "event":
            Files = Open.get(Id)
            if Files is not None:
                Files.AddEvent(Item[2])
        elif Kind == "close":
            Files = Open.pop(Id, None)
            if Files is not None:
                Self._Finish(Files, Item[2], Item[3], Item[4])
        elif Kind == "feedback":
            Self._WriteFeedback(Id, Item[2], Open)

    def _Finish(Self, Files: _EpisodeFiles, Ended: float, Why: str, Extra: dict[str, Any]) -> None:
        # Faults: the bridge's own (a fault latched during the episode, counted by the sampler), or the page's
        # bridge_fault events when the sampler saw none.
        Seen = sum(1 for Event in Files.EventList if Event.get("type") == "bridge_fault" and not Event.get("seen_again"))
        Bridge = {"motion_faults": max(int(Extra.get("bridge_faults") or 0), Seen), "protection_trips": 0}
        Meta = Files.Close(Ended, Why, Bridge, Extra)
        Bytes = sum(File.stat().st_size for File in Files.Folder.rglob("*") if File.is_file())
        Self.Closed += 1
        Self.ClosedBytes += Bytes
        Self.LastEpisode = {"id": Meta["id"], "kind": Meta["kind"], "task": Meta.get("task"),
                            "framework": Meta.get("framework"), "folder": Meta.get("folder"),
                            "duration_s": Meta.get("duration_s"), "outcome": Meta["outcome"]["label"],
                            "outcome_why": Meta["outcome"]["why"], "strength": Meta["outcome"]["strength"],
                            "bytes": Bytes, "feedback": Meta.get("feedback")}

    def _FindFolder(Self, Id: str, Open: dict[str, _EpisodeFiles]) -> Path | None:
        if Id in Open:
            return Open[Id].Folder
        if Self.LastEpisode and Self.LastEpisode.get("id") == Id and Self.LastEpisode.get("folder"):
            return Self.Root / Self.LastEpisode["folder"]
        Day = f"{Id[0:4]}-{Id[4:6]}-{Id[6:8]}"
        for Folder in sorted((Self.Root / Day).glob("*")):
            try:
                if json.loads((Folder / "episode.json").read_text(encoding="utf-8")).get("id") == Id:
                    return Folder
            except (OSError, ValueError):
                continue
        return None

    def _WriteFeedback(Self, Id: str, Record: dict[str, Any], Open: dict[str, _EpisodeFiles]) -> None:
        Folder = Self._FindFolder(Id, Open)
        if Folder is None:
            return
        with open(Folder / "feedback.jsonl", "a", encoding="utf-8") as File:
            File.write(json.dumps(Record) + "\n")
        if Id in Open:
            Open[Id].Meta["feedback"] = Record
            return
        Meta = json.loads((Folder / "episode.json").read_text(encoding="utf-8"))
        Meta["feedback"] = Record
        WriteJson(Folder / "episode.json", Meta)

    # -- lifecycle and status --------------------------------------------------

    def _Scan(Self) -> None:
        """The datasets already on disk, once at start (the writer adds what it closes since)."""
        Episodes = Bytes = 0
        try:
            for Day in Self.Root.iterdir():
                if not (Day.is_dir() and len(Day.name) == 10 and Day.name[4] == "-"):
                    continue
                for Folder in Day.iterdir():
                    if (Folder / "episode.json").is_file():
                        Episodes += 1
                        Bytes += sum(File.stat().st_size for File in Folder.rglob("*") if File.is_file())
        except OSError:
            pass
        Self.Scanned = {"episodes": Episodes, "bytes": Bytes}

    def Start(Self) -> "DatasetRecorder":
        if Self.Threads:
            return Self
        Self.Stopped.clear()
        threading.Thread(target=Self._Scan, name="DatasetScan", daemon=True).start()
        Self.Threads = [threading.Thread(target=Self._WriterLoop, name="DatasetWriter", daemon=True),
                        threading.Thread(target=Self._SampleLoop, name="DatasetSampler", daemon=True)]
        for Thread in Self.Threads:
            Thread.start()
        return Self

    def Stop(Self, TimeoutS: float = 10.0) -> None:
        Self.Stopped.set()
        if len(Self.Threads) > 1:
            Self.Threads[1].join(timeout=TimeoutS)
        with Self.StateLock:
            if Self.Current is not None:
                Self._CloseLocked(Self.Clock(), "the bridge stopped")
            Self._FinishClosingLocked(Self.Clock(), All=True)
        Self.Queue.put_nowait(None)
        if Self.Threads:
            Self.Threads[0].join(timeout=TimeoutS)
        Self.Threads = []

    def Flush(Self, TimeoutS: float = 10.0) -> bool:
        """Wait until the writer has written everything queued so far (tests, and Stop)."""
        Deadline = time.monotonic() + TimeoutS
        while time.monotonic() < Deadline:
            with Self.CountLock:
                Pending = Self.FramesQueued + Self.EventsQueued
            if not Pending and Self.WriterIdle.is_set():
                return True
            time.sleep(0.01)
        return False

    def Status(Self) -> dict[str, Any]:
        with Self.StateLock:
            Current = Self.Current
            Recording = None if Current is None else {
                "id": Current.Id, "kind": Current.Kind, "task": Current.Task or None, "framework": Current.Framework,
                "since_s": round(Self.Clock() - Current.Started, 1), "ticks": Current.Ticks, "frames": Current.Frames}
        with Self.CountLock:
            Queued, Drops = Self.FramesQueued, dict(Self.Drops)
        Scanned = Self.Scanned or {"episodes": 0, "bytes": 0}
        Bytes = Scanned["bytes"] + Self.ClosedBytes
        return {"ok": True, "enabled": Self.Enabled, "schema": SchemaVersion, "version": RecorderVersion,
                "root": str(Self.Root), "recording": Recording, "episodes": Scanned["episodes"] + Self.Closed,
                "bytes": Bytes, "size_gb": round(Bytes / 1e9, 3), "size_counted": Self.Scanned is not None,
                "last_episode": dict(Self.LastEpisode) if Self.LastEpisode else None, "drops": Drops,
                "queue": {"frames": Queued, "max": Self.MaxFrames}, "writer_error": Self.WriterError,
                "paused": Self.Paused, "sample_hz": Self.Hz, "rgb_size": list(RgbSize), "depth_size": list(DepthSize),
                "running": bool(Self.Threads), "deletes": False}
