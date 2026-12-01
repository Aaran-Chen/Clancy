"""Clancy's episodes as a LeRobotDataset v3.0 (LeRobotExport.py), checked against the format's specification since
lerobot itself is not installed: the files and their schema, the index bookkeeping lerobot's loader relies on (each
episode row says which data and video file hold it and where), the frames decoded back at the timestamps lerobot
asks for, the stats, the unit conversions, crash leftovers, and that an export never overwrites one.

The episodes are recorded by DatasetRecorder itself, from a fake camera and fake moving arms, in a scratch folder
(TestArtifacts/LeRobotExport, git-ignored), never back end/datasets.

Run:  python TestLeRobotExport.py
"""
import json
import math
import os
import shutil
import time
import unittest
from pathlib import Path

Scratch = Path(__file__).resolve().parent / "TestArtifacts" / "LeRobotExport"
os.environ["SO101_DATASETS_ROOT"] = str(Scratch / "datasets")
os.environ["SO101_CAPTURES_ROOT"] = str(Scratch / "captures")

import av  # noqa: E402
import cv2  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402
import pyarrow.parquet as pq  # noqa: E402

import DatasetRecorder  # noqa: E402
import LeRobotExport  # noqa: E402

Ranges = {"shoulder_pan": [1000, 3000], "shoulder_lift": [800, 3200], "elbow_flex": [900, 3100],
          "wrist_flex": [1000, 3000], "wrist_roll": [0, 4095], "gripper": [2000, 3000]}
ArmsMeta = [{"id": "right", "ranges": Ranges, "arc_inverted": {Name: Name == "elbow_flex" for Name in Ranges}},
            {"id": "left", "ranges": Ranges, "arc_inverted": {Name: False for Name in Ranges}}]


class Camera:
    """A colour view whose brightness is the frame's time, so a decoded frame says when it was taken."""

    def __init__(Self):
        Self.Started = time.time()

    def Read(Self):
        Seq = int((time.time() - Self.Started) * 30) + 1
        Level = min(250, int((Seq / 30.0) * 40))  # 40 grey levels a second
        Image = np.full((720, 1280, 3), Level, dtype=np.uint8)
        Jpeg = cv2.imencode(".jpg", Image, [cv2.IMWRITE_JPEG_QUALITY, 95])[1].tobytes()
        Depth = np.full((720, 1280), 500 + Seq, dtype=np.uint16)
        return DatasetRecorder.CameraSample(Seq, Self.Started + Seq / 30.0, Jpeg, Depth)


class Arms:
    """Both arms sweeping slowly; the right one's goal leads its position."""

    def __init__(Self):
        Self.Started = time.time()
        Self.Command = 2100

    def Read(Self):
        Phase = time.time() - Self.Started
        Present = [int(2000 + 300 * math.sin(Phase + Joint)) for Joint in range(6)]
        return [DatasetRecorder.ArmSample("right", Present, [Value + 20 for Value in Present], [Self.Command] * 6, Torque=True),
                DatasetRecorder.ArmSample("left", [2000] * 6, [None] * 6, Torque=True)]


def Record(Seconds=2.5, Task="grab the tin"):
    """One AI-task episode (success: app_done) and the manual one the fake command starts after it."""
    Camera_, Arms_ = Camera(), Arms()
    Recorder = DatasetRecorder.DatasetRecorder(ReadArms=Arms_.Read, ReadCamera=Camera_.Read, Hz=20.0,
                                               Context=lambda: {"arms": ArmsMeta})
    Recorder.Start()
    try:
        Recorder.TaskSignal({"state": "start", "task_id": "k1", "task": Task, "framework": "spatial"})
        time.sleep(Seconds)
        Arms_.Command = None
        Recorder.TaskSignal({"state": "end", "task_id": "k1", "reason": "done"})
        Recorder.Event({"type": "task_end", "source": "app_done", "task": Task})
        time.sleep(DatasetRecorder.CloseGraceS + 0.4)
        assert Recorder.Flush()
    finally:
        Recorder.Stop()


def ReadEpisode(Out: Path, Number: int):
    """lerobot's way to an episode: its row in meta/episodes, the data file it names sliced by the global index,
    and the video file it names read at from_timestamp + each frame's timestamp."""
    Info = json.loads((Out / "meta" / "info.json").read_text(encoding="utf-8"))
    Episodes = pd.concat(pd.read_parquet(File) for File in sorted((Out / "meta" / "episodes").glob("chunk-*/file-*.parquet")))
    Row = Episodes[Episodes["episode_index"] == Number].iloc[0]
    Data = pd.read_parquet(Out / Info["data_path"].format(chunk_index=int(Row["data/chunk_index"]), file_index=int(Row["data/file_index"])))
    Frames = Data[(Data["index"] >= Row["dataset_from_index"]) & (Data["index"] < Row["dataset_to_index"])]
    Video = Out / Info["video_path"].format(video_key=LeRobotExport.VideoKey,
                                            chunk_index=int(Row[f"videos/{LeRobotExport.VideoKey}/chunk_index"]),
                                            file_index=int(Row[f"videos/{LeRobotExport.VideoKey}/file_index"]))
    with av.open(str(Video)) as Container:
        Stream = Container.streams.video[0]
        Decoded = {round(float(Frame.pts * Stream.time_base), 4): Frame.to_ndarray(format="rgb24") for Frame in Container.decode(Stream)}
    Wanted = [round(float(Row[f"videos/{LeRobotExport.VideoKey}/from_timestamp"]) + float(Stamp), 4) for Stamp in Frames["timestamp"]]
    return Info, Row, Frames, Wanted, Decoded


class ExportTests(unittest.TestCase):
    @classmethod
    def setUpClass(Class):
        shutil.rmtree(Scratch, ignore_errors=True)
        (Scratch / "captures").mkdir(parents=True)
        Record()
        Class.Datasets = Scratch / "datasets"
        Class.Recorded = sorted(Folder for Folder in Class.Datasets.glob("*/*") if (Folder / "episode.json").is_file())

    @classmethod
    def tearDownClass(Class):
        shutil.rmtree(Scratch, ignore_errors=True)

    def Export(Self, Name, **Options):
        return LeRobotExport.Export(Self.Datasets, Scratch / "out" / Name, Say=lambda Line: None, **Options)

    def TestTheFilesAndTheirSchemaAreV3(Self):
        Result = Self.Export("schema", Kinds={"ai_task"}, Depth=True)
        Out = Path(Result["out"])
        Self.assertEqual(Result["episodes"], 1)
        Info = json.loads((Out / "meta" / "info.json").read_text(encoding="utf-8"))
        Self.assertEqual((Info["codebase_version"], Info["fps"], Info["robot_type"], Info["total_episodes"], Info["total_tasks"]),
                         ("v3.0", 10, "bi_so101_follower", 1, 1))
        Self.assertEqual(Info["data_path"], "data/chunk-{chunk_index:03d}/file-{file_index:03d}.parquet")
        Self.assertEqual(Info["video_path"], "videos/{video_key}/chunk-{chunk_index:03d}/file-{file_index:03d}.mp4")
        Features = Info["features"]
        Self.assertEqual(Features["observation.state"]["shape"], [12])
        Self.assertEqual(Features["observation.state"]["names"][:2], ["right.shoulder_pan.pos", "right.shoulder_lift.pos"])
        Self.assertEqual(Features["action"]["names"][-1], "left.gripper.pos")
        Self.assertEqual((Features[LeRobotExport.VideoKey]["dtype"], Features[LeRobotExport.VideoKey]["shape"]), ("video", [360, 640, 3]))
        for Name in ("timestamp", "frame_index", "episode_index", "index", "task_index"):
            Self.assertIn(Name, Features)
        # The frames: lerobot's columns and types.
        Table = pq.read_table(Out / "data" / "chunk-000" / "file-000.parquet")
        for Name in ("observation.state", "action"):
            Type = Table.schema.field(Name).type
            Self.assertEqual((type(Type).__name__, Type.list_size, str(Type.value_type)), ("FixedSizeListType", 12, "float"))
        for Name, Type in (("timestamp", "float"), ("frame_index", "int64"), ("episode_index", "int64"), ("index", "int64"), ("task_index", "int64")):
            Self.assertEqual(str(Table.schema.field(Name).type), Type)
        Self.assertEqual(Table.num_rows, Info["total_frames"])
        # The tasks: the task's words are the index.
        Tasks = pd.read_parquet(Out / "meta" / "tasks.parquet")
        Self.assertEqual((Tasks.index.name, list(Tasks.index), list(Tasks["task_index"])), ("task", ["grab the tin"], [0]))
        # The episode row: its files, its outcome, its stats.
        Episodes = pd.read_parquet(Out / "meta" / "episodes" / "chunk-000" / "file-000.parquet")
        Row = Episodes.iloc[0]
        Self.assertEqual(list(Row["tasks"]), ["grab the tin"])
        Self.assertEqual((Row["clancy/outcome"], Row["clancy/strength"], Row["clancy/framework"], Row["clancy/kind"]),
                         ("success", "strong", "spatial", "ai_task"))
        Self.assertEqual(Row["length"], Info["total_frames"])
        Self.assertIn("stats/observation.state/mean", Episodes.columns)
        Self.assertIn("stats/observation.state/q99", Episodes.columns)
        # The whole dataset's stats.
        Stats = json.loads((Out / "meta" / "stats.json").read_text(encoding="utf-8"))
        State = Stats["observation.state"]
        Self.assertEqual(set(State), {"min", "max", "mean", "std", "count", "q01", "q10", "q50", "q90", "q99"})
        Self.assertTrue(all(Low <= Mean <= High for Low, Mean, High in zip(State["min"], State["mean"], State["max"])))
        Self.assertEqual(np.array(Stats[LeRobotExport.VideoKey]["mean"]).shape, (3, 1, 1))
        Self.assertTrue(0.0 <= float(np.min(Stats[LeRobotExport.VideoKey]["min"])) <= float(np.max(Stats[LeRobotExport.VideoKey]["max"])) <= 1.0)
        # Depth beside it, lossless, one frame per row.
        with av.open(str(Out / "clancy" / "depth" / "episode_000000.mkv")) as Container:
            Depth = [Frame.to_ndarray() for Frame in Container.decode(video=0)]
        Self.assertEqual(len(Depth), Info["total_frames"])
        Self.assertEqual((Depth[0].dtype, Depth[0].shape), (np.dtype("uint16"), (180, 320)))
        Self.assertTrue(all(500 < int(Frame[0, 0]) < 1000 for Frame in Depth))
        Self.assertTrue(all(int(B[0, 0]) >= int(A[0, 0]) for A, B in zip(Depth, Depth[1:])), "depth frames stay in time order")

    def TestLerobotsLookupFindsEveryFrameAtItsTimestamp(Self):
        Result = Self.Export("lookup", Kinds={"ai_task", "manual"})
        Out = Path(Result["out"])
        Self.assertEqual(Result["episodes"], 2, Result)
        Total, Previous = 0, None
        for Number in range(Result["episodes"]):
            Info, Row, Frames, Wanted, Decoded = ReadEpisode(Out, Number)
            Self.assertEqual(list(Frames["frame_index"]), list(range(len(Frames))))
            Self.assertEqual(set(Frames["episode_index"]), {Number})
            Self.assertEqual(int(Row["dataset_from_index"]), Total, "the global index runs on across episodes")
            Self.assertTrue(np.allclose(Frames["timestamp"], np.arange(len(Frames)) / 10.0, atol=1e-6))
            Self.assertEqual(len(Decoded), len(Frames), "one video frame per row")
            Self.assertTrue(all(Stamp in Decoded for Stamp in Wanted), "every timestamp lerobot asks for is a frame")
            Self.assertAlmostEqual(float(Row[f"videos/{LeRobotExport.VideoKey}/to_timestamp"]), len(Frames) / 10.0)
            # The picture at each timestamp is the camera's at that moment (its brightness is its time).
            Levels = [float(Decoded[Stamp].mean()) for Stamp in Wanted]
            Self.assertTrue(all(B >= A - 3 for A, B in zip(Levels, Levels[1:])), "frames stay in time order")
            if Previous is not None:
                Self.assertGreaterEqual(Levels[0], Previous - 3, "the second episode starts where the first ended")
            Previous = Levels[-1]
            Total += len(Frames)
        Self.assertEqual(Info["total_frames"], Total)
        Self.assertEqual(Info["total_tasks"], 2)

    def TestStateAndActionInLerobotsUnits(Self):
        Out = Path(Self.Export("units", Kinds={"ai_task"})["out"])
        Data = pd.read_parquet(Out / "data" / "chunk-000" / "file-000.parquet")
        State, Action = np.stack(Data["observation.state"]), np.stack(Data["action"])
        Self.assertFalse(np.isnan(State).any() or np.isnan(Action).any(), "no NaN for a policy to choke on")
        Self.assertTrue((np.abs(State[:, :5]) <= 100).all() and (State[:, 5] >= 0).all() and (State[:, 5] <= 100).all())
        # The left arm has no goal: its action is where it is (raw 2000 is the middle of 1000..3000 and of 800..3200).
        Self.assertTrue(np.allclose(Action[:, 6:], State[:, 6:]))
        Self.assertAlmostEqual(float(State[0, 6]), 0.0, places=4)
        Self.assertAlmostEqual(float(State[0, 7]), (1200 / 2400) * 200 - 100, places=4)
        Self.assertAlmostEqual(float(State[0, 11]), 0.0, places=4, msg="2000 on the gripper's 2000..3000 is 0")
        # The right arm's goal leads its position by 20 steps: 2 units on a 2000-step range, inverted on the elbow.
        Self.assertTrue(np.allclose(Action[:, 0] - State[:, 0], 2.0, atol=0.05))
        Self.assertTrue(np.allclose(Action[:, 2] - State[:, 2], -20 / 2200 * 200, atol=0.05))
        Raw = Path(Self.Export("raw", Kinds={"ai_task"}, Units="raw")["out"])
        Self.assertEqual(float(np.stack(pd.read_parquet(Raw / "data" / "chunk-000" / "file-000.parquet")["observation.state"])[0, 6]), 2000.0)
        Degrees = Path(Self.Export("degrees", Kinds={"ai_task"}, Units="degrees")["out"])
        Left = np.stack(pd.read_parquet(Degrees / "data" / "chunk-000" / "file-000.parquet")["observation.state"])[0, 6:]
        Self.assertAlmostEqual(float(Left[0]), 0.0, places=4)
        Self.assertAlmostEqual(float(Left[1]), (2000 - 2000) * 360 / 4095, places=4)
        Self.assertAlmostEqual(float(Left[5]), (2000 - 2500) * 360 / 4095, places=3)

    def TestFilters(Self):
        Self.assertEqual(Self.Export("success", Outcomes={"success"})["episodes"], 1)
        Self.assertEqual(Self.Export("failures", Outcomes={"failure"})["episodes"], 0)
        Self.assertEqual(Self.Export("limit", Limit=1)["episodes"], 1)

    def TestCrashLeftoversAndOtherArmsAndNoOverwrite(Self):
        Root = Scratch / "crash"
        shutil.rmtree(Root, ignore_errors=True)
        Source = next(Folder for Folder in Self.Recorded if "ai_task" in Folder.name)
        Day = Root / Source.parent.name
        # A crash: the episode was never closed, its frames still jsonl. Old ones are exported, a fresh one is not.
        for Name, Age in (("100000_000_ai_task", 2 * 3600), ("235959_000_ai_task", 5)):
            Folder = Day / Name
            shutil.copytree(Source, Folder)
            Rows = LeRobotExport.LoadRows(Folder)
            (Folder / "frames.parquet").unlink()
            (Folder / "frames.jsonl").write_text("".join(json.dumps(Row) + "\n" for Row in Rows) + '{"cut off', encoding="utf-8")
            Meta = json.loads((Folder / "episode.json").read_text(encoding="utf-8"))
            Meta.update(open=True, started_t=time.time() - Age)
            Meta.pop("outcome", None)
            (Folder / "episode.json").write_text(json.dumps(Meta), encoding="utf-8")
        # Another set of arms: skipped, said why.
        Other = Day / "120000_000_manual"
        shutil.copytree(Source, Other)
        Meta = json.loads((Other / "episode.json").read_text(encoding="utf-8"))
        Meta.update(arms=[ArmsMeta[0]], started_t=time.time() - 3600, kind="manual")
        (Other / "episode.json").write_text(json.dumps(Meta), encoding="utf-8")
        Out = Scratch / "out" / "crash"
        Result = LeRobotExport.Export(Root, Out, Say=lambda Line: None)
        Self.assertEqual(Result["episodes"], 1, Result)
        Self.assertEqual([Why for _, Why in Result["skipped"]], ["another set of arms"])
        Row = pd.read_parquet(Out / "meta" / "episodes" / "chunk-000" / "file-000.parquet").iloc[0]
        Self.assertEqual((Row["clancy/source"], Row["clancy/outcome"]), (f"{Day.name}/100000_000_ai_task", "unknown"))
        with Self.assertRaises(FileExistsError):
            LeRobotExport.Export(Root, Out, Say=lambda Line: None)

    def TestTheCommandLine(Self):
        Out = Scratch / "out" / "cli"
        Self.assertEqual(LeRobotExport.Main(["--datasets", str(Self.Datasets), "--out", str(Out), "--kinds", "ai_task"]), 0)
        Self.assertTrue((Out / "meta" / "info.json").is_file())
        Self.assertEqual(LeRobotExport.Main(["--datasets", str(Self.Datasets), "--out", str(Scratch / "out" / "none"), "--outcomes", "failure"]), 1)


Cases = [ExportTests]


def load_tests(Loader, Tests, Pattern):
    """`python -m unittest TestLeRobotExport` runs the Test* methods too (unittest names this hook)."""
    Prefixed = unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return unittest.TestSuite(Prefixed.loadTestsFromTestCase(Case) for Case in Cases)


if __name__ == "__main__":
    Loader = unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    Result = unittest.TextTestRunner(verbosity=2).run(unittest.TestSuite(Loader.loadTestsFromTestCase(Case) for Case in Cases))
    raise SystemExit(not Result.wasSuccessful())
