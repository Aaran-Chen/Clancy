"""Clancy's recorded episodes (DatasetRecorder.py) as a LeRobotDataset v3.0, for LeRobot training (SmolVLA, ACT, ...).

The lerobot package is not installed on this PC (2026-11-17: pip has no lerobot or datasets), so this writes the
format from its specification, the one lerobot's main branch reads (src/lerobot/datasets: CODEBASE_VERSION "v3.0"):

  <out>/meta/info.json                         codebase_version, fps, features, totals, path templates
  <out>/meta/stats.json                        per feature: min, max, mean, std, count, q01 q10 q50 q90 q99
  <out>/meta/tasks.parquet                     index "task" (the task's words), column task_index
  <out>/meta/episodes/chunk-000/file-000.parquet
                                               one row per episode: episode_index, tasks, length, where its rows and
                                               its video are (data/chunk_index, data/file_index, dataset_from_index,
                                               dataset_to_index, videos/<key>/chunk_index, file_index, from_timestamp,
                                               to_timestamp), its stats (stats/<feature>/<stat>) and Clancy's own
                                               columns (clancy/outcome, clancy/strength, clancy/framework, clancy/kind,
                                               clancy/source)
  <out>/data/chunk-000/file-NNN.parquet        the frames: observation.state, action, timestamp, frame_index,
                                               episode_index, index, task_index
  <out>/videos/observation.images.front/chunk-000/file-NNN.mp4
                                               the colour view at a constant fps (H.264; lerobot's own default is AV1,
                                               which this PyAV build cannot encode: both decode the same)
v3.0 packs several episodes into one file; one file per episode is the same format (every episode row says where its
frames and video are), and a crash or a later export never rewrites an earlier file. Validated by
TestLeRobotExport.py against the spec, not by lerobot itself: once lerobot is installed (awaiting Aaran's approval),
`LeRobotDataset("clancy/...", root=<out>)` is the check to run.

Units (--units): "m100" (default) is how lerobot's so101_follower reports joints (RANGE_M100_100: the servo's range
min..max as -100..100; the gripper RANGE_0_100), so the public SO-100/SO-101 community datasets and Clancy's line up;
"degrees" is its use_degrees mode ((raw - range middle) * 360 / 4095); "raw" keeps the servo steps. The ranges are
Clancy's own servo limits (episode.json "arms"), not a lerobot calibration file, so positions match the community's
only roughly: fine-tune on both, don't assume they are interchangeable.

State is every arm's present position (both arms: 12 values, "right.shoulder_pan.pos", ...), action every arm's
commanded goal. Episodes with another set of arms than the first are skipped (said in the summary). Depth (--depth)
goes beside the dataset, losslessly, in clancy/depth/episode_NNNNNN.mkv (16-bit mm FFV1): lerobot's own depth path
(12-bit log-quantized HEVC, depth_utils.py) is newer than v3.0 and not used here.

  python LeRobotExport.py [--datasets <folder>] [--out <folder>] [--kinds ai_task,manual,hand_guide]
                          [--outcomes success,failure,...] [--fps 10] [--units m100|degrees|raw] [--depth] [--limit N]
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path
from typing import Any

import numpy as np

import DatasetRecorder

CodebaseVersion = "v3.0"
ChunkSize = 1000
VideoKey = "observation.images.front"
Quantiles = (0.01, 0.10, 0.50, 0.90, 0.99)
QuantileNames = ("q01", "q10", "q50", "q90", "q99")
DataPath = "data/chunk-{chunk_index:03d}/file-{file_index:03d}.parquet"
VideoPath = "videos/{video_key}/chunk-{chunk_index:03d}/file-{file_index:03d}.mp4"
GripperName = "gripper"


def LoadEpisodes(Datasets: Path, Now: float | None = None) -> list[tuple[Path, dict[str, Any]]]:
    """Every episode under Datasets/YYYY-MM-DD/, oldest first: the closed ones, and ones a crash left open once they
    are older than the recorder's longest episode (so never the one being recorded); those have no outcome."""
    Now = time.time() if Now is None else Now
    Found = []
    for Meta in sorted(Path(Datasets).glob("*/*/episode.json")):
        try:
            Data = json.loads(Meta.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        if Data.get("schema") != DatasetRecorder.SchemaVersion:
            continue
        if Data.get("open"):
            if Now - float(Data.get("started_t", Now)) < DatasetRecorder.MaxEpisodeS + 120:
                continue
            Data["outcome"] = {"label": "unknown", "strength": "weak", "why": "the bridge stopped before the episode closed"}
        Found.append((Meta.parent, Data))
    return sorted(Found, key=lambda Item: Item[1].get("started_t", 0))


def LoadRows(Folder: Path) -> list[dict[str, Any]]:
    """frames.parquet, or frames.jsonl when the episode never closed cleanly."""
    if (Folder / "frames.parquet").is_file():
        import pyarrow.parquet as pq
        Table = pq.read_table(Folder / "frames.parquet").to_pydict()
        Keys = list(Table)
        return [{Key: Table[Key][Index] for Key in Keys} for Index in range(len(Table[Keys[0]]) if Keys else 0)]
    Rows = []
    if (Folder / "frames.jsonl").is_file():
        for Line in (Folder / "frames.jsonl").read_text(encoding="utf-8").splitlines():
            try:
                Rows.append(json.loads(Line))
            except ValueError:
                continue
    return Rows


def Convert(Raw: np.ndarray, Arms: list[dict[str, Any]], Units: str) -> np.ndarray:
    """Raw servo steps (arms x joints, flattened) in the chosen units, lerobot's way (see the module's notes)."""
    Out = np.asarray(Raw, dtype=np.float64).copy()
    if Units == "raw":
        return Out.astype(np.float32)
    Joints = DatasetRecorder.Joints
    for ArmIndex, Arm in enumerate(Arms):
        for JointIndex, Name in enumerate(Joints):
            Column = ArmIndex * len(Joints) + JointIndex
            Low, High = (Arm.get("ranges") or {}).get(Name) or (None, None)
            Value = Out[..., Column]
            Invalid = Value < 0
            if Units == "degrees":
                Middle = (Low + High) / 2 if Low is not None and High is not None else 2047.5
                Converted = (Value - Middle) * 360.0 / 4095.0
            else:
                if Low is None or High is None or High <= Low:
                    Low, High = 0, 4095
                Fraction_ = (np.clip(Value, Low, High) - Low) / (High - Low)
                Inverted = bool((Arm.get("arc_inverted") or {}).get(Name))
                if Name == GripperName:
                    Converted = Fraction_ * 100.0
                    Converted = 100.0 - Converted if Inverted else Converted
                else:
                    Converted = Fraction_ * 200.0 - 100.0
                    Converted = -Converted if Inverted else Converted
            Out[..., Column] = np.where(Invalid, np.nan, Converted)
    return Out.astype(np.float32)


def FillGaps(Values: np.ndarray) -> np.ndarray:
    """Readings the bus missed (NaN) take the last good one (the first good one before any); a joint never read is 0.
    LeRobot's policies can't train on NaN."""
    Out = np.array(Values, dtype=np.float32)
    for Column in range(Out.shape[1]):
        Good = ~np.isnan(Out[:, Column])
        if not Good.any():
            Out[:, Column] = 0.0
            continue
        Index = np.where(Good, np.arange(len(Out)), 0)
        np.maximum.accumulate(Index, out=Index)
        First = int(np.argmax(Good))
        Index[:First] = First
        Out[:, Column] = Out[Index, Column]
    return Out


def Resample(Rows: list[dict[str, Any]], Fps: float) -> list[int]:
    """For each output frame k at k / Fps seconds, the row nearest it (rows are about 1 / SampleHz apart)."""
    Times = np.array([float(Row["ts"]) for Row in Rows])
    if not len(Times):
        return []
    Count = int(math.floor(Times[-1] * Fps)) + 1
    Wanted = np.arange(Count) / Fps
    Index = np.clip(np.searchsorted(Times, Wanted), 1, len(Times) - 1) if len(Times) > 1 else np.zeros(Count, dtype=int)
    if len(Times) > 1:
        Left = Index - 1
        Index = np.where(np.abs(Times[Left] - Wanted) <= np.abs(Times[Index] - Wanted), Left, Index)
    return [int(Value) for Value in Index]


def Newest(Rows: list[dict[str, Any]], Picks: list[int], Key: str) -> list[int]:
    """For each output frame, the newest recorded video frame (Key: rgb_index or depth_index) at or before its row;
    before the first one, the first one."""
    Running, Seen = [], -1
    for Row in Rows:
        Value = Row.get(Key)
        Seen = max(Seen, int(Value) if Value is not None else -1)
        Running.append(Seen)
    return [max(Running[Pick], 0) for Pick in Picks]


def PickFrames(Source: Path, Wanted: list[int], Format: str):
    """Streams the frames Wanted (indices, never decreasing) out of Source, decoding once: an hour-long episode never
    sits in memory. Past the video's end (a crash cut it short) it stops; WriteVideo repeats the last frame."""
    import av
    if not Source.is_file():
        return
    try:
        Container = av.open(str(Source))
    except Exception:
        return
    with Container:
        Decoded = Container.decode(video=0)
        Index, Frame, Image, ImageIndex = -1, None, None, None
        for Want in Wanted:
            while Index < Want:
                try:
                    Next = next(Decoded)
                except StopIteration:
                    return
                except Exception:  # a cut-off last packet
                    return
                Frame, Index = Next, Index + 1
            if Frame is None:
                return
            if ImageIndex != Index:
                Image, ImageIndex = Frame.to_ndarray(format=Format), Index
            yield Image


def WriteVideo(Path_: Path, Frames, Length: int, Fps: int, Codec: str = "libx264", PixFmt: str = "yuv420p",
               InFormat: str = "rgb24", Options: dict[str, str] | None = None,
               Sample: int = 0) -> tuple[int, list[np.ndarray], tuple[int, int] | None]:
    """Encodes Length frames at a constant Fps (pts = frame number), padding with the last frame if Frames runs
    short. Returns how many came from Frames, up to Sample of them shrunk and spread over the episode (for the
    image stats) and the (height, width)."""
    import av
    Every = max(1, Length // Sample) if Sample else 0
    Kept, Written, Last, Size = [], 0, None, None
    Container, Stream = None, None
    Iterator = iter(Frames)
    try:
        for Index in range(Length):
            Image = next(Iterator, None)
            if Image is None:
                if Last is None:
                    return 0, [], None
                Image = Last
            else:
                Written += 1
            if Container is None:
                Path_.parent.mkdir(parents=True, exist_ok=True)
                Container = av.open(str(Path_), "w")
                Stream = Container.add_stream(Codec, rate=Fps)
                Size = tuple(Image.shape[:2])
                Stream.height, Stream.width = Size
                Stream.pix_fmt = PixFmt
                Stream.options = Options or {}
            Frame = av.VideoFrame.from_ndarray(np.ascontiguousarray(Image), format=InFormat)
            Frame.pts = Index
            for Packet in Stream.encode(Frame):
                Container.mux(Packet)
            if Every and Index % Every == 0 and len(Kept) < Sample:
                Kept.append(Shrink(Image))
            Last = Image
        if Stream is not None:
            for Packet in Stream.encode():
                Container.mux(Packet)
    finally:
        if Container is not None:
            Container.close()
    return Written, Kept, Size


def VideoFeatureInfo(Height: int, Width: int, Fps: int) -> dict[str, Any]:
    return {"video.height": Height, "video.width": Width, "video.codec": "h264", "video.pix_fmt": "yuv420p",
            "video.is_depth_map": False, "video.fps": Fps, "video.channels": 3, "has_audio": False}


def Vectors(Values: np.ndarray):
    """A (frames, n) float32 array as a fixed-size list column, what Hugging Face datasets writes and reads for a
    feature of shape [n]. (Parquet names the child "element" on the way back; the type is the same.)"""
    import pyarrow as pa
    return pa.FixedSizeListArray.from_arrays(pa.array(np.asarray(Values, dtype=np.float32).reshape(-1), pa.float32()),
                                             Values.shape[1])


def Stats(Values: np.ndarray) -> dict[str, list[float]]:
    """lerobot's per-feature statistics over axis 0 (NaN ignored)."""
    Values = np.asarray(Values, dtype=np.float64)
    if Values.ndim == 1:
        Values = Values[:, None]
    Result = {"min": np.nanmin(Values, axis=0), "max": np.nanmax(Values, axis=0), "mean": np.nanmean(Values, axis=0),
              "std": np.nanstd(Values, axis=0), "count": np.array([len(Values)])}
    for Name, Q in zip(QuantileNames, Quantiles):
        Result[Name] = np.nanquantile(Values, Q, axis=0)
    return {Key: [float(Item) for Item in np.atleast_1d(Value)] for Key, Value in Result.items()}


def ImageStats(Pick: list[np.ndarray]) -> dict[str, Any]:
    """Per channel, on 0..1, shaped (3, 1, 1) as lerobot keeps them, from frames spread over the episode."""
    Pixels = np.stack(Pick).reshape(-1, 3).astype(np.float64) / 255.0
    Basic = Stats(Pixels)
    return {Key: ([[[Value]] for Value in Values] if Key != "count" else [len(Pick)]) for Key, Values in Basic.items()}


def Shrink(Frame: np.ndarray) -> np.ndarray:
    import cv2
    return cv2.resize(Frame, (160, 90), interpolation=cv2.INTER_AREA)


def Merge(Parts: list[dict[str, Any]], Counts: list[int]) -> dict[str, Any]:
    """Whole-dataset stats from per-episode ones: min/max exact, mean/std pooled, quantiles count-weighted."""
    Weights = np.array(Counts, dtype=np.float64)
    Out: dict[str, Any] = {}
    for Key in Parts[0]:
        Values = [np.array(Part[Key], dtype=np.float64) for Part in Parts]
        if Key == "min":
            Out[Key] = np.min(np.stack(Values), axis=0)
        elif Key == "max":
            Out[Key] = np.max(np.stack(Values), axis=0)
        elif Key == "count":
            Out[Key] = np.array([float(sum(Counts))])
        elif Key == "mean":
            Out[Key] = np.tensordot(Weights, np.stack(Values), axes=1) / Weights.sum()
    Means = np.stack([np.array(Part["mean"], dtype=np.float64) for Part in Parts])
    Stds = np.stack([np.array(Part["std"], dtype=np.float64) for Part in Parts])
    Pooled = np.tensordot(Weights, Stds ** 2 + (Means - Out["mean"]) ** 2, axes=1) / Weights.sum()
    Out["std"] = np.sqrt(Pooled)
    for Name in QuantileNames:
        if Name in Parts[0]:
            Out[Name] = np.tensordot(Weights, np.stack([np.array(Part[Name], dtype=np.float64) for Part in Parts]), axes=1) / Weights.sum()
    return {Key: np.asarray(Value).tolist() for Key, Value in Out.items()}


def Export(Datasets: Path, Out: Path, Kinds: set[str] | None = None, Outcomes: set[str] | None = None, Fps: int = 10,
           Units: str = "m100", Depth: bool = False, Limit: int | None = None, RepoId: str = "clancy/so101-xlerobot",
           Say=print) -> dict[str, Any]:
    import pyarrow as pa
    import pyarrow.parquet as pq
    import pandas as pd

    Out = Path(Out)
    if (Out / "meta" / "info.json").exists():
        raise FileExistsError(f"{Out} already holds a dataset: export to a new folder (nothing is ever overwritten)")
    Episodes = [(Folder, Meta) for Folder, Meta in LoadEpisodes(Datasets)
                if (not Kinds or Meta.get("kind") in Kinds) and (not Outcomes or (Meta.get("outcome") or {}).get("label") in Outcomes)]
    Arms = Episodes[0][1].get("arms") if Episodes else None
    ArmIds = [Arm["id"] for Arm in Arms or []]
    Names = [f"{Arm}.{Joint}.pos" for Arm in ArmIds for Joint in DatasetRecorder.Joints]
    Tasks: dict[str, int] = {}
    EpisodeRows, EpisodeStats, Lengths, Skipped = [], [], [], []
    VideoInfo: dict[str, Any] | None = None
    Index = 0
    for Folder, Meta in Episodes:
        if Limit is not None and len(EpisodeRows) >= Limit:
            break
        if [Arm["id"] for Arm in Meta.get("arms") or []] != ArmIds:
            Skipped.append((Folder.name, "another set of arms"))
            continue
        Rows = LoadRows(Folder)
        if len(Rows) < 2 or not (Folder / "rgb.mp4").is_file():
            Skipped.append((Folder.name, "no video" if len(Rows) >= 2 else "too short"))
            continue
        Picks = Resample(Rows, Fps)
        Length = len(Picks)
        Number = len(EpisodeRows)
        Chunk, File = divmod(Number, ChunkSize)
        Task = Meta.get("task") or {"manual": "manual motion", "hand_guide": "hand-guided motion"}.get(Meta.get("kind"), "motion")
        TaskIndex = Tasks.setdefault(Task, len(Tasks))
        Present = np.array([Rows[Row]["present_raw"] for Row in Picks], dtype=np.float64)
        Goal = np.array([Rows[Row]["goal_raw"] for Row in Picks], dtype=np.float64)
        Goal = np.where(Goal < 0, Present, Goal)  # no goal set: the arm holds where it is
        State = FillGaps(Convert(Present, Meta["arms"], Units))  # this episode's own ranges (a recalibration moves them)
        Action = FillGaps(Convert(Goal, Meta["arms"], Units))
        Timestamps = (np.arange(Length) / Fps).astype(np.float32)
        Width = len(Names)
        Table = pa.table({
            "observation.state": Vectors(State),
            "action": Vectors(Action),
            "timestamp": pa.array(Timestamps, pa.float32()),
            "frame_index": pa.array(np.arange(Length), pa.int64()),
            "episode_index": pa.array(np.full(Length, Number), pa.int64()),
            "index": pa.array(np.arange(Index, Index + Length), pa.int64()),
            "task_index": pa.array(np.full(Length, TaskIndex), pa.int64()),
        })
        Written, Sampled, Size = WriteVideo(
            Out / VideoPath.format(video_key=VideoKey, chunk_index=Chunk, file_index=File),
            PickFrames(Folder / "rgb.mp4", Newest(Rows, Picks, "rgb_index"), "rgb24"), Length, Fps,
            Options={"preset": "medium", "crf": "23", "g": "2"}, Sample=100)  # a short GOP: lerobot seeks to every frame
        if not Written:
            Skipped.append((Folder.name, "the video has no frames"))
            continue
        if VideoInfo is None:
            VideoInfo = VideoFeatureInfo(Size[0], Size[1], Fps)
        elif (VideoInfo["video.height"], VideoInfo["video.width"]) != Size:
            Skipped.append((Folder.name, f"another image size {Size}"))
            (Out / VideoPath.format(video_key=VideoKey, chunk_index=Chunk, file_index=File)).unlink()
            continue
        Target = Out / DataPath.format(chunk_index=Chunk, file_index=File)
        Target.parent.mkdir(parents=True, exist_ok=True)
        pq.write_table(Table, Target)
        if Depth:
            WriteVideo(Out / "clancy" / "depth" / f"episode_{Number:06d}.mkv",
                       PickFrames(Folder / "depth.mkv", Newest(Rows, Picks, "depth_index"), "gray16le"),
                       Length, Fps, Codec="ffv1", PixFmt="gray16le", InFormat="gray16le")
        Episode = {"observation.state": Stats(State), "action": Stats(Action), "timestamp": Stats(Timestamps),
                   "frame_index": Stats(np.arange(Length)), "episode_index": Stats(np.full(Length, Number)),
                   "index": Stats(np.arange(Index, Index + Length)), "task_index": Stats(np.full(Length, TaskIndex)),
                   VideoKey: ImageStats(Sampled)}
        Row: dict[str, Any] = {"episode_index": Number, "tasks": [Task], "length": Length,
                               "data/chunk_index": Chunk, "data/file_index": File,
                               "dataset_from_index": Index, "dataset_to_index": Index + Length,
                               f"videos/{VideoKey}/chunk_index": Chunk, f"videos/{VideoKey}/file_index": File,
                               f"videos/{VideoKey}/from_timestamp": 0.0, f"videos/{VideoKey}/to_timestamp": Length / Fps,
                               "meta/episodes/chunk_index": 0, "meta/episodes/file_index": 0,
                               "clancy/source": Folder.relative_to(Datasets).as_posix(), "clancy/kind": Meta.get("kind"),
                               "clancy/framework": Meta.get("framework"), "clancy/outcome": (Meta.get("outcome") or {}).get("label"),
                               "clancy/strength": (Meta.get("outcome") or {}).get("strength")}
        for Feature, Values in Episode.items():
            for Stat, Value in Values.items():
                Row[f"stats/{Feature}/{Stat}"] = Value
        EpisodeRows.append(Row)
        EpisodeStats.append(Episode)
        Lengths.append(Length)
        Index += Length
        Say(f"episode {Number}: {Folder.name} ({Meta.get('kind')}, {Row['clancy/outcome']}), {Length} frames")
    if not EpisodeRows:
        return {"episodes": 0, "frames": 0, "skipped": Skipped, "out": None}
    (Out / "meta" / "episodes" / "chunk-000").mkdir(parents=True, exist_ok=True)
    pq.write_table(pa.Table.from_pylist(EpisodeRows), Out / "meta" / "episodes" / "chunk-000" / "file-000.parquet")
    pd.DataFrame({"task_index": list(Tasks.values())}, index=pd.Index(list(Tasks), name="task")).to_parquet(Out / "meta" / "tasks.parquet")
    Total = {Feature: Merge([Part[Feature] for Part in EpisodeStats], Lengths) for Feature in EpisodeStats[0]}
    (Out / "meta" / "stats.json").write_text(json.dumps(Total, indent=2), encoding="utf-8")
    Width = len(Names)
    Features = {
        "observation.state": {"dtype": "float32", "shape": [Width], "names": Names},
        "action": {"dtype": "float32", "shape": [Width], "names": Names},
        VideoKey: {"dtype": "video", "shape": [VideoInfo["video.height"], VideoInfo["video.width"], 3],
                   "names": ["height", "width", "channels"], "info": VideoInfo},
        "timestamp": {"dtype": "float32", "shape": [1], "names": None},
        "frame_index": {"dtype": "int64", "shape": [1], "names": None},
        "episode_index": {"dtype": "int64", "shape": [1], "names": None},
        "index": {"dtype": "int64", "shape": [1], "names": None},
        "task_index": {"dtype": "int64", "shape": [1], "names": None},
    }
    Info = {"codebase_version": CodebaseVersion, "robot_type": "bi_so101_follower" if len(ArmIds) == 2 else "so101_follower",
            "total_episodes": len(EpisodeRows), "total_frames": Index, "total_tasks": len(Tasks), "chunks_size": ChunkSize,
            "data_files_size_in_mb": 100, "video_files_size_in_mb": 200, "fps": Fps, "splits": {"train": f"0:{len(EpisodeRows)}"},
            "data_path": DataPath, "video_path": VideoPath, "features": Features,
            "clancy": {"repo_id": RepoId, "exported_at": time.strftime("%Y-%m-%dT%H:%M:%S"), "units": Units,
                       "arms": ArmIds, "source": str(Datasets), "depth": "clancy/depth/episode_NNNNNN.mkv (16-bit mm FFV1)" if Depth else None,
                       "note": "Written by back end/LeRobotExport.py to the LeRobotDataset v3.0 spec; outcome labels are automatic (EpisodeOutcome.py)."}}
    (Out / "meta" / "info.json").write_text(json.dumps(Info, indent=2), encoding="utf-8")
    return {"episodes": len(EpisodeRows), "frames": Index, "tasks": len(Tasks), "skipped": Skipped, "out": str(Out)}


def Main(Arguments: list[str] | None = None) -> int:
    Parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    Parser.add_argument("--datasets", type=Path, default=None)
    Parser.add_argument("--out", type=Path, default=None, help="a new folder (default datasets/lerobot/clancy-<time>)")
    Parser.add_argument("--kinds", default="ai_task,manual,hand_guide")
    Parser.add_argument("--outcomes", default="", help="only these automatic labels (e.g. success), default all")
    Parser.add_argument("--fps", type=int, default=10)
    Parser.add_argument("--units", choices=("m100", "degrees", "raw"), default="m100")
    Parser.add_argument("--depth", action="store_true")
    Parser.add_argument("--limit", type=int, default=None)
    Args = Parser.parse_args(Arguments)
    Datasets = Args.datasets or DatasetRecorder.DefaultRoot()
    Out = Args.out or Datasets / "lerobot" / f"clancy-{time.strftime('%Y%m%d-%H%M%S')}"
    Result = Export(Datasets, Out, set(filter(None, Args.kinds.split(","))), set(filter(None, Args.outcomes.split(","))) or None,
                    Args.fps, Args.units, Args.depth, Args.limit)
    print(json.dumps(Result, indent=2, default=str))
    return 0 if Result["episodes"] else 1


if __name__ == "__main__":
    sys.exit(Main())
