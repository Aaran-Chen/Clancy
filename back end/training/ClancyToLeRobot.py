"""Clancy's own arm routes (captures/<day>/recording) as a LeRobot v3 dataset, mainly HELD-OUT evaluation data for a
VLA fine-tuned on open SO-101 data (Clancy has no teleop demos: these are the planner's own motions).

One episode per recorded route (route_timing.jsonl, every ~30 Hz control frame of the route) that the depth camera's
colour video (video/*_depthcam.mp4 + .frames.jsonl, ~15 fps) saw. Features as the open SO-101 sets name them, so the
same training and evaluation code reads it:
  observation.state       float32 [6]  shoulder_pan.pos .. gripper.pos in LeRobot SO-101 units (SkillPolicy.ToPolicy:
                                       -100..100 per arm joint, gripper 0..100), the route's measured positions
  action                  float32 [6]  the next frame's state (the last frame repeats)
  observation.images.camera1  image [480, 640, 3]  the depth camera's colour frame nearest each frame (squashed from
                                       1280x720), none further than 0.1 s
  task                    the task's words (recorder_events task_start, else ai.jsonl's task, else "move the arm")
The route's control frames (about 32 Hz, a little uneven) are resampled to an exact 30 fps grid (linear, in policy
units) because LeRobot stamps frame k at k/30 s. A route keeps the longest stretch of grid frames that has a video
frame within 0.1 s. meta/clancy_split.json beside LeRobot's own meta holds per episode: day, split (ClancyData.Split:
every fifth calendar day is "test"), route time, task, where the task's words came from and the task's automatic
outcome when ai.jsonl had one.

A route_timing row's "t" is when the route ENDED (bridge_server.RecordRouteTiming writes it at completion); its
frames count seconds from the route's start, so frame wall time = t - run_s + seconds.

Two Pythons: stage "routes" needs the bridge's unit math (bridge_server, SkillPolicy: the system Python), stage
"write" needs lerobot (TrainingCache\\venv-vla). "all" runs both, each in its own Python. Read only on the captures.

  python ClancyToLeRobot.py [--stage all|routes|write|check] [--captures <folder>] [--out <dataset folder>]
                            [--stage-dir <folder>] [--days 2026-10-04,...] [--limit N] [--overwrite]
"""

from __future__ import annotations

import argparse
import bisect
import json
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path
from typing import Any, Iterable

Here = Path(__file__).resolve().parent
Backend = Here.parent
Checkout = Backend.parent
# In a worktree TrainingCache lives in the main checkout (git-ignored, shared): <main>\.claude\worktrees\<name>.
MainCheckout = Checkout.parents[2] if Checkout.parent.name == "worktrees" else Checkout
Cache = MainCheckout / "TrainingCache"
DefaultOut = Cache / "vla" / "datasets" / "clancy__routes"
DefaultStage = Cache / "vla" / "clancy_stage"
SystemPython = Path(r"C:\Users\Aaran\AppData\Local\Programs\Python\Python312\python.exe")
VlaPython = Cache / "venv-vla" / "Scripts" / "python.exe"

Joints = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
Names = [f"{Joint}.pos" for Joint in Joints]
Fps = 30
MaxVideoGapS = 0.1
MinFrames = 15
ImageKey = "observation.images.camera1"
ImageHeight, ImageWidth = 480, 640
FallbackTask = "move the arm"
RepoId = "clancy__routes"


# --- stage 1 helpers (pure: no bridge, no video; TestClancyToLeRobot.py checks them) ---

def ReadJsonl(File: Path) -> Iterable[dict[str, Any]]:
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


def RouteStart(Route: dict[str, Any]) -> float:
    """The route's start, wall clock: its row is written when it ends (t), run_s after it started."""
    return float(Route["t"]) - float(Route.get("run_s") or 0.0)


def RouteFrames(Route: dict[str, Any]) -> tuple[list[float], list[dict[str, int]]]:
    """Each control frame's wall time and raw positions (a dict per frame, by joint), sorted, duplicates dropped."""
    Order = list(Route.get("joints") or Joints)
    Start = RouteStart(Route)
    Times, Raws = [], []
    for Frame in Route.get("frames") or []:
        Seconds, _Stage, Positions = Frame[0], Frame[1], Frame[2]
        if Positions is None or len(Positions) != len(Order):
            continue
        When = Start + float(Seconds)
        if Times and When <= Times[-1]:
            continue
        Times.append(When)
        Raws.append({Joint: int(Value) for Joint, Value in zip(Order, Positions)})
    return Times, Raws


def Resample(Times: list[float], Values: list[list[float]], Rate: int = Fps) -> tuple[list[float], list[list[float]]]:
    """Values (one row per time) linearly interpolated onto an exact Rate grid from the first time to the last."""
    if not Times:
        return [], []
    Count = int((Times[-1] - Times[0]) * Rate + 1e-6) + 1
    Grid = [Times[0] + Index / Rate for Index in range(Count)]
    Out, Right = [], 1
    for When in Grid:
        while Right < len(Times) - 1 and Times[Right] < When:
            Right += 1
        if len(Times) == 1:
            Out.append(list(Values[0]))
            continue
        Left = Right - 1
        Span = Times[Right] - Times[Left]
        Share = 0.0 if Span <= 0 else min(1.0, max(0.0, (When - Times[Left]) / Span))
        Out.append([A + (B - A) * Share for A, B in zip(Values[Left], Values[Right])])
    return Grid, Out


def Actions(States: list[list[float]]) -> list[list[float]]:
    """action[t] = state[t+1]; the last frame repeats its own state."""
    return [list(States[Index + 1]) for Index in range(len(States) - 1)] + ([list(States[-1])] if States else [])


def LoadSegments(VideoDir: Path) -> list[dict[str, Any]]:
    """The depth camera's video segments: file, each frame's wall time and index, sorted by start."""
    Segments = []
    for Index in sorted(VideoDir.glob("*_depthcam.frames.jsonl")):
        Video = Index.with_name(Index.name.replace(".frames.jsonl", ".mp4"))
        if not Video.is_file():
            continue
        Rows = sorted((Row for Row in ReadJsonl(Index) if "t" in Row and "i" in Row), key=lambda Row: float(Row["t"]))
        if Rows:
            Segments.append({"file": str(Video), "t": [float(Row["t"]) for Row in Rows], "i": [int(Row["i"]) for Row in Rows],
                             "pts_ms": [Row.get("pts_ms") for Row in Rows]})
    return sorted(Segments, key=lambda Segment: Segment["t"][0])


def NearestFrame(Segments: list[dict[str, Any]], When: float, MaxGap: float = MaxVideoGapS) -> dict[str, Any] | None:
    """The video frame nearest When across every segment, if one is within MaxGap seconds."""
    Best = None
    for Number, Segment in enumerate(Segments):
        Times = Segment["t"]
        if When < Times[0] - MaxGap or When > Times[-1] + MaxGap:
            continue
        At = bisect.bisect_left(Times, When)
        for Index in (At - 1, At):
            if 0 <= Index < len(Times):
                Gap = abs(Times[Index] - When)
                if Gap <= MaxGap and (Best is None or Gap < Best["gap"]):
                    Best = {"segment": Number, "i": Segment["i"][Index], "pts_ms": Segment["pts_ms"][Index], "gap": round(Gap, 4)}
    return Best


def LongestRun(Matches: list[Any]) -> tuple[int, int]:
    """The longest stretch [A, B) of consecutive entries that are not None."""
    BestA = BestB = A = 0
    for Index, Match in enumerate(Matches + [None]):
        if Match is None:
            if Index - A > BestB - BestA:
                BestA, BestB = A, Index
            A = Index + 1
    return BestA, BestB


def RecorderTasks(Day: Path) -> list[tuple[float, float, str]]:
    """recorder_events task_start .. task_end windows: (start, end, words)."""
    Open: dict[str, tuple[float, str]] = {}
    Out = []
    for Event in ReadJsonl(Day / "recording" / "recorder_events.jsonl"):
        Kind, Id = Event.get("kind"), Event.get("task_id")
        if Kind == "task_start" and Event.get("task"):
            Open[Id] = (float(Event["t"]), str(Event["task"]).strip())
        elif Kind == "task_end" and Id in Open:
            Start, Words = Open.pop(Id)
            Out.append((Start, float(Event["t"]), Words))
    Out.extend((Start, float("inf"), Words) for Start, Words in Open.values())
    return sorted(Out)


def TaskFor(When: float, Windows: list[tuple[float, float, str]], Slack: float = 2.0) -> str | None:
    """The words of the task running at When (the latest one started, if several overlap)."""
    Found = None
    for Start, End, Words in Windows:
        if Start - Slack <= When <= End + Slack:
            Found = Words
    return Found


def BuildEpisode(Route: dict[str, Any], Segments: list[dict[str, Any]], ToUnits, Rate: int = Fps,
                 MaxGap: float = MaxVideoGapS) -> dict[str, Any] | None:
    """One route as an episode: its frames in policy units on the Rate grid, each with its nearest video frame,
    trimmed to the longest stretch with video. ToUnits(raw dict) -> 6 floats. None when too little is left."""
    Times, Raws = RouteFrames(Route)
    if len(Times) < 2:
        return None
    Units = [list(ToUnits(Raw)) for Raw in Raws]
    Grid, States = Resample(Times, Units, Rate)
    Matches = [NearestFrame(Segments, When, MaxGap) for When in Grid]
    A, B = LongestRun(Matches)
    if B - A < MinFrames:
        return None
    GridFrames = len(Grid)
    Grid, States, Matches = Grid[A:B], States[A:B], Matches[A:B]
    Files = sorted({Segments[Match["segment"]]["file"] for Match in Matches})
    return {"route_t": float(Route["t"]), "route_start": RouteStart(Route), "control_frames": len(Times),
            "grid_frames": GridFrames, "trimmed": [A, B],
            "times": [round(When, 4) for When in Grid], "state": [[round(V, 4) for V in Row] for Row in States],
            "action": [[round(V, 4) for V in Row] for Row in Actions(States)],
            "video": [[Segments[Match["segment"]]["file"], Match["i"], Match["pts_ms"], Match["gap"]] for Match in Matches],
            "files": Files, "fault": Route.get("fault"), "speed_percent": Route.get("speed_percent")}


# --- stage 1: routes -> intermediate (system Python, bridge unit math) ---

def StageRoutes(Args) -> int:
    os.environ.setdefault("SO101_DEPTH_CAMERA", "0")
    os.environ.setdefault("SO101_RECORDER", "0")
    sys.path.insert(0, str(Backend))
    sys.path.insert(0, str(Here))
    import bridge_server as Bridge  # noqa: E402  (no bus, no port: unit math from gui_limits.json only)
    import SkillPolicy  # noqa: E402
    import ClancyData  # noqa: E402

    Arm = Bridge.BridgeController()
    Table = SkillPolicy.LoadUnits()
    ToUnits = lambda Raw: SkillPolicy.ToPolicy(Arm, Raw, Table)  # noqa: E731
    Captures = Path(Args.captures) if Args.captures else ClancyData.CapturesRoot()
    Wanted = set(Args.days.split(",")) if Args.days else None
    StageDir = Path(Args.stage_dir)
    StageDir.mkdir(parents=True, exist_ok=True)
    OutFile = StageDir / "routes.jsonl"
    Count = Frames = Skipped = NoVideo = 0
    Sources: dict[str, int] = {}
    with open(OutFile, "w", encoding="utf-8") as Handle:
        for Day in sorted(Path(Captures).glob("20??-??-??")):
            if Wanted and Day.name not in Wanted:
                continue
            Routes = [Row for Row in ReadJsonl(Day / "recording" / "route_timing.jsonl")
                      if Row.get("kind") == "route_timing" and Row.get("frames")]
            Segments = LoadSegments(Day / "recording" / "video")
            if not Routes or not Segments:
                continue
            Windows = RecorderTasks(Day)
            try:
                AppTasks = ClancyData.Tasks(Day)
            except Exception as Exc:  # a damaged ai.jsonl must not stop the export
                print(f"[{Day.name}] ai.jsonl tasks unreadable: {Exc}", file=sys.stderr)
                AppTasks = []
            for Route in sorted(Routes, key=RouteStart):
                Episode = BuildEpisode(Route, Segments, ToUnits)
                if Episode is None:
                    NoVideo += 1
                    continue
                Start = Episode["route_start"]
                Words, Source = TaskFor(Start, Windows), "recorder_events"
                App = next((Item for Item in AppTasks if Item.Start - 2 <= Start <= Item.End + 2), None)
                if not Words and App is not None and App.Text.strip():
                    Words, Source = App.Text.strip(), "ai.jsonl"
                if not Words:
                    Words, Source = FallbackTask, "fallback"
                Sources[Source] = Sources.get(Source, 0) + 1
                Episode.update({"day": Day.name, "split": ClancyData.Split(Day.name), "task": Words, "task_source": Source,
                                "outcome": (App.Outcome.get("label") if App is not None and isinstance(App.Outcome, dict) else None),
                                "outcome_strength": (App.Outcome.get("strength") if App is not None and isinstance(App.Outcome, dict) else None)})
                Handle.write(json.dumps(Episode) + "\n")
                Count += 1
                Frames += len(Episode["times"])
                if Args.limit and Count >= Args.limit:
                    break
            if Args.limit and Count >= Args.limit:
                break
    print(f"stage routes: {Count} episodes, {Frames} frames -> {OutFile}; {NoVideo} routes without {MinFrames}+ frames of "
          f"video; task words from {Sources}")
    return 0 if Count else 1


# --- stage 2: intermediate -> LeRobot dataset (venv-vla: lerobot, pyav) ---

class VideoCursor:
    """Decodes one video forward, keeping the last frame, so frames asked in order cost one decode each."""

    def __init__(Self):
        Self.File, Self.Container, Self.Frames, Self.Index, Self.Last = None, None, None, -1, None

    def Get(Self, File: str, Index: int):
        import numpy as np
        if File != Self.File or Index < Self.Index:
            Self.Close()
            import av
            Self.Container = av.open(File)
            Self.Frames = Self.Container.decode(video=0)
            Self.File, Self.Index, Self.Last = File, -1, None
        while Self.Index < Index:
            try:
                Frame = next(Self.Frames)
            except StopIteration:
                break  # the index ran past the file (a frame the encoder dropped at the end): keep the last one
            Self.Index += 1
            if Self.Index == Index:
                Self.Last = Frame.to_ndarray(width=ImageWidth, height=ImageHeight, format="rgb24")
        if Self.Last is None:
            raise RuntimeError(f"{File}: no frame {Index}")
        return np.ascontiguousarray(Self.Last)

    def Close(Self):
        if Self.Container is not None:
            Self.Container.close()
        Self.Container = None


def Features() -> dict[str, Any]:
    return {"observation.state": {"dtype": "float32", "shape": (6,), "names": Names},
            "action": {"dtype": "float32", "shape": (6,), "names": Names},
            ImageKey: {"dtype": "image", "shape": (ImageHeight, ImageWidth, 3), "names": ["height", "width", "channels"]}}


def StageWrite(Args) -> int:
    import numpy as np
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    Out = Path(Args.out)
    if Out.exists():
        if not Args.overwrite:
            print(f"{Out} exists: pass --overwrite to rebuild it", file=sys.stderr)
            return 1
        shutil.rmtree(Out)
    Dataset = LeRobotDataset.create(RepoId, fps=Fps, features=Features(), root=Out, robot_type="so101_follower",
                                    use_videos=False, image_writer_threads=Args.threads)
    Cursor = VideoCursor()
    Meta: dict[str, Any] = {}
    Started = time.time()
    Episode = 0
    for Row in ReadJsonl(Path(Args.stage_dir) / "routes.jsonl"):
        for State, Action, (File, Index, _Pts, _Gap) in zip(Row["state"], Row["action"], Row["video"]):
            Dataset.add_frame({"observation.state": np.asarray(State, dtype=np.float32),
                               "action": np.asarray(Action, dtype=np.float32),
                               ImageKey: Cursor.Get(File, int(Index)), "task": Row["task"]})
        Dataset.save_episode()
        Meta[str(Episode)] = {"day": Row["day"], "split": Row["split"], "route_t": Row["route_t"],
                              "route_start": Row["route_start"], "task": Row["task"], "task_source": Row["task_source"],
                              "outcome": Row.get("outcome"), "outcome_strength": Row.get("outcome_strength"), "frames": len(Row["state"]), "fault": Row.get("fault"),
                              "video": sorted({Path(File).name for File, *_ in Row["video"]})}
        Episode += 1
        if Episode % 25 == 0:
            print(f"  {Episode} episodes, {time.time() - Started:.0f} s", flush=True)
    Cursor.Close()
    Dataset.finalize()
    (Out / "meta" / "clancy_split.json").write_text(json.dumps(Meta, indent=1) + "\n", encoding="utf-8")
    print(f"stage write: {Episode} episodes -> {Out} in {time.time() - Started:.0f} s")
    return 0 if Episode else 1


def StageCheck(Args) -> int:
    """Loads the dataset as training would, with an action chunk, and prints what is in it."""
    import numpy as np
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    Out = Path(Args.out)
    Dataset = LeRobotDataset(RepoId, root=Out, delta_timestamps={"action": [Index / Fps for Index in range(50)]})
    Item = Dataset[0]
    print("item keys:", sorted(Item.keys()))
    print("shapes:", {Key: tuple(Item[Key].shape) for Key in ("observation.state", "action", ImageKey)}, "task:", repr(Item["task"]))
    Last = Dataset[len(Dataset) - 1]
    print("last item action chunk:", tuple(Last["action"].shape), "padded:", int(Last["action_is_pad"].sum()))
    Meta = json.loads((Out / "meta" / "clancy_split.json").read_text(encoding="utf-8"))
    Splits: dict[str, list[int]] = {}
    for Episode in Meta.values():
        Splits.setdefault(Episode["split"], [0, 0])
        Splits[Episode["split"]][0] += 1
        Splits[Episode["split"]][1] += Episode["frames"]
    States = np.asarray(Dataset.hf_dataset.with_format(None)["observation.state"], dtype=np.float32)
    print(f"episodes {Dataset.num_episodes}, frames {Dataset.num_frames}, per split (episodes, frames) {Splits}")
    print("days:", sorted({Episode['day'] for Episode in Meta.values()}))
    Tasks: dict[str, int] = {}
    for Episode in Meta.values():
        Tasks[Episode["task"]] = Tasks.get(Episode["task"], 0) + 1
    print(f"tasks ({len(Tasks)}):", sorted(Tasks.items(), key=lambda Pair: -Pair[1])[:12])
    Outcomes: dict[str, int] = {}
    for Episode in Meta.values():
        Outcomes[str(Episode.get("outcome"))] = Outcomes.get(str(Episode.get("outcome")), 0) + 1
    print("task outcomes:", Outcomes)
    for Index, Name in enumerate(Names):
        print(f"  {Name:18s} min {States[:, Index].min():8.1f} max {States[:, Index].max():8.1f} mean {States[:, Index].mean():8.1f}")
    return 0


def Main() -> int:
    Parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    Parser.add_argument("--stage", default="all", choices=("all", "routes", "write", "check"))
    Parser.add_argument("--captures", default=None, help="captures root (default: the main checkout's, read only)")
    Parser.add_argument("--out", default=str(DefaultOut))
    Parser.add_argument("--stage-dir", default=str(DefaultStage))
    Parser.add_argument("--days", default=None, help="comma-separated days (default: every day with routes and video)")
    Parser.add_argument("--limit", type=int, default=0, help="stop after N episodes (a quick try)")
    Parser.add_argument("--threads", type=int, default=8, help="PNG writer threads")
    Parser.add_argument("--overwrite", action="store_true")
    Args = Parser.parse_args()
    if Args.stage == "routes":
        return StageRoutes(Args)
    if Args.stage == "write":
        return StageWrite(Args)
    if Args.stage == "check":
        return StageCheck(Args)
    Passed = [Arg for Arg in sys.argv[1:] if not Arg.startswith("--stage")]
    if "--stage" in sys.argv:
        Position = sys.argv.index("--stage")
        Passed = sys.argv[1:Position] + sys.argv[Position + 2:]
    for Python, Stage in ((SystemPython, "routes"), (VlaPython, "write"), (VlaPython, "check")):
        Code = subprocess.call([str(Python), str(Path(__file__)), "--stage", Stage, *Passed])
        if Code:
            print(f"stage {Stage} failed ({Code})", file=sys.stderr)
            return Code
    return 0


if __name__ == "__main__":
    sys.exit(Main())
