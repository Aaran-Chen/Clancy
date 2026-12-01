"""Training data from every session (DatasetRecorder.py, DatasetBridge.py, EpisodeOutcome.py): the episode schema,
the automatic outcome labels, manual and hand-guided episodes, the writer under load (frames dropped and counted,
never a wait), and a 30 Hz loop that is never held up by it.

Everything is written to a scratch folder (TestArtifacts/DatasetRecorder, git-ignored), never to back end/datasets.
No camera or arm: a fake camera hands out 1280x720 JPEGs and aligned depth, fake arms move when told.

Run:  python TestDatasetRecorder.py
"""
import json
import os
import shutil
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

Scratch = Path(__file__).resolve().parent / "TestArtifacts" / "DatasetRecorder"
os.environ["SO101_DATASETS_ROOT"] = str(Scratch / "datasets")
os.environ["SO101_CAPTURES_ROOT"] = str(Scratch / "captures")

import av  # noqa: E402
import cv2  # noqa: E402
import numpy as np  # noqa: E402
import pyarrow.parquet as pq  # noqa: E402

import DatasetBridge  # noqa: E402
import DatasetRecorder  # noqa: E402
import EpisodeOutcome  # noqa: E402

Rng = np.random.default_rng(7)
Picture = cv2.resize((Rng.random((90, 160, 3)) * 255).astype(np.uint8), (1280, 720), interpolation=cv2.INTER_CUBIC)
JpegBytes = cv2.imencode(".jpg", Picture, [cv2.IMWRITE_JPEG_QUALITY, 85])[1].tobytes()
DepthMap = cv2.resize((Rng.random((45, 80)) * 1500 + 300).astype(np.uint16), (1280, 720), interpolation=cv2.INTER_NEAREST)


class FakeCamera:
    """A camera whose newest frame changes at its own rate, as OrbbecCamera.DepthCamera's history does."""

    def __init__(Self, Fps=30.0):
        Self.Fps, Self.Started = Fps, time.time()

    def Read(Self):
        Seq = int((time.time() - Self.Started) * Self.Fps) + 1
        return DatasetRecorder.CameraSample(Seq, Self.Started + Seq / Self.Fps, JpegBytes, DepthMap)


class FakeArms:
    def __init__(Self):
        Self.Present = {"right": [2048] * 6, "left": [2000] * 6}
        Self.Command = None
        Self.Guide = False
        Self.Hold = False
        Self.Fault = False

    def Read(Self):
        return [DatasetRecorder.ArmSample(Id, list(Values), [Value + 5 for Value in Values],
                                          [Self.Command] * 6 if Id == "right" else None,
                                          [False] * 5 + [Self.Hold and Id == "right"], Torque=True,
                                          HandGuide=Self.Guide and Id == "right", Fault=Self.Fault and Id == "right")
                for Id, Values in Self.Present.items()]


def MakeRecorder(Hz=20.0, **Options):
    Arms, Camera = FakeArms(), FakeCamera()
    Recorder = DatasetRecorder.DatasetRecorder(ReadArms=Arms.Read, ReadCamera=Camera.Read, Hz=Hz,
                                               Context=lambda: {"intrinsics": {"fx": 900.0, "fy": 900.0, "cx": 640.0, "cy": 360.0,
                                                                               "width": 1280, "height": 720}}, **Options)
    return Recorder, Arms, Camera


def Episodes(Kind=None):
    Root = Scratch / "datasets"
    Found = sorted(Folder for Folder in Root.glob("*/*") if (Folder / "episode.json").is_file())
    Metas = [(Folder, json.loads((Folder / "episode.json").read_text(encoding="utf-8"))) for Folder in Found]
    return [(Folder, Meta) for Folder, Meta in Metas if Kind is None or Meta["kind"] == Kind]


def Clean():
    shutil.rmtree(Scratch, ignore_errors=True)
    (Scratch / "captures").mkdir(parents=True)


class SchemaTests(unittest.TestCase):
    def setUp(Self):
        Clean()

    def tearDown(Self):
        shutil.rmtree(Scratch, ignore_errors=True)

    def TestAnAiTaskEpisodeHasEverythingAndAnAutomaticLabel(Self):
        # The session log the dev server and the bridge write: one model call in the episode, one long before.
        Day = time.strftime("%Y-%m-%d")
        Recording = Scratch / "captures" / Day / "recording"
        (Recording / "images").mkdir(parents=True)
        (Recording / "images" / "abc.jpg").write_bytes(JpegBytes)
        (Recording / "ai.jsonl").write_text(json.dumps({"kind": "model", "t": time.time() - 3600, "request": "old"}) + "\n", encoding="utf-8")
        Recorder, Arms, _ = MakeRecorder()
        Recorder.Start()
        try:
            Recorder.Event({"type": "prompt", "text": "grab the tin", "task": "grab the tin"})  # before the start signal
            Self.assertTrue(Recorder.TaskSignal({"state": "start", "task_id": "k1", "task": "grab the tin", "framework": "spatial"})["recording"])
            Arms.Command = 2100
            with open(Recording / "ai.jsonl", "a", encoding="utf-8") as File:
                File.write(json.dumps({"kind": "model", "t": time.time(), "request": {"messages": [{"images": [{"image_file": "images/abc.jpg"}]}]},
                                       "reply": {"message": {"content": "{\"object\": \"tin\"}"}}}) + "\n")
                File.write(json.dumps({"kind": "app", "t": time.time(), "type": "reply"}) + "\n")
            time.sleep(1.0)
            Recorder.Event({"type": "grasp_choice", "wrist_preset": "top", "grip_strength": "firm", "task": "grab the tin"})
            Recorder.Event({"type": "grasp_retry", "phase": "failed", "kind": "closed_on_nothing", "rehomes": 0, "task": "grab the tin"})
            Arms.Hold = True
            time.sleep(0.6)
            Arms.Command = None  # still after the task: no manual episode follows it
            Recorder.TaskSignal({"state": "end", "task_id": "k1", "reason": "the app finished the grasp"})
            # The task_end event comes after the end signal: the ended episode still takes it (CloseGraceS).
            Recorder.Event({"type": "task_end", "source": "app_done", "reason": "lift done", "task": "grab the tin"})
            time.sleep(DatasetRecorder.CloseGraceS + 0.5)
            Self.assertTrue(Recorder.Flush())
        finally:
            Recorder.Stop()
        [(Folder, Meta)] = Episodes("ai_task")
        Self.assertEqual((Meta["schema"], Meta["task"], Meta["framework"], Meta["open"]), ("clancy-episode-v1", "grab the tin", "spatial", False))
        Self.assertRegex(Folder.name, r"^\d{6}_\d{3}_ai_task$")
        Self.assertEqual(Meta["outcome"]["label"], "success")
        Self.assertEqual((Meta["outcome"]["strength"], Meta["outcome"]["by"], Meta["outcome"]["failed_attempts"]), ("strong", "auto", 1))
        Self.assertEqual(Meta["outcome"]["failure_kinds"], ["closed_on_nothing"])
        Self.assertTrue(Meta["outcome"]["evidence"]["grasp_hold_at_end"])
        Self.assertEqual(Meta["intrinsics"]["fx"], 900.0)
        Self.assertEqual(Meta["files"], {"frames": "frames.parquet", "rgb": "rgb.mp4", "depth": "depth.mkv",
                                         "events": "events.jsonl", "model_calls": "model_calls.jsonl"})
        # Frames: one row per tick, both arms (12 joints), an index into each video.
        Table = pq.read_table(Folder / "frames.parquet").to_pydict()
        Rows = len(Table["t"])
        Self.assertGreater(Rows, 20)
        Self.assertEqual(Rows, Meta["counts"]["rows"])
        Self.assertFalse((Folder / "frames.jsonl").exists(), "the jsonl is the parquet's crash-safe form only")
        for Column in ("t", "ts", "tick", "camera_seq", "present_raw", "goal_raw", "command_raw", "grasp_hold", "feedback_ok",
                       "torque", "route", "connected", "hand_guide", "moving", "rgb_index", "depth_index"):
            Self.assertIn(Column, Table)
        Self.assertEqual(len(Table["present_raw"][0]), 12)
        Self.assertEqual(Table["goal_raw"][0][:2], [2053, 2053])
        Self.assertIn(2100, Table["command_raw"][-1])
        Self.assertEqual(sorted(set(Table["rgb_index"]) - {-1}), list(range(Meta["counts"]["rgb_frames"])))
        # The colour video decodes, at 640x360, every frame the rows name.
        with av.open(str(Folder / "rgb.mp4")) as Video:
            Frames = [Frame.to_ndarray(format="bgr24") for Frame in Video.decode(video=0)]
        Self.assertEqual(len(Frames), Meta["counts"]["rgb_frames"])
        Self.assertEqual(Frames[0].shape, (360, 640, 3))
        # The depth is lossless 16-bit millimetres at 320x180.
        with av.open(str(Folder / "depth.mkv")) as Video:
            Depth = [Frame.to_ndarray() for Frame in Video.decode(video=0)]
        Self.assertEqual(len(Depth), Meta["counts"]["depth_frames"])
        Self.assertEqual((Depth[0].dtype, Depth[0].shape), (np.dtype("uint16"), (180, 320)))
        Self.assertTrue(np.array_equal(Depth[0], cv2.resize(DepthMap, (320, 180), interpolation=cv2.INTER_NEAREST)))
        # Events: the prompt from before the start, the choices, the retry, the late task end, the task signals.
        Events = [json.loads(Line) for Line in (Folder / "events.jsonl").read_text(encoding="utf-8").splitlines()]
        Types = [Event["type"] for Event in Events]
        Self.assertEqual(Types[0], "prompt")
        Self.assertTrue(Events[0]["before_start"])
        for Type in ("task_signal", "grasp_choice", "grasp_retry", "task_end"):
            Self.assertIn(Type, Types)
        # The model call in the episode's time, with its image linked in (not the old one, nor the app's own event).
        Calls = [json.loads(Line) for Line in (Folder / "model_calls.jsonl").read_text(encoding="utf-8").splitlines()]
        Self.assertEqual(len(Calls), 1)
        Self.assertEqual(Calls[0]["log"], "ai.jsonl")
        Self.assertEqual((Folder / "images" / "abc.jpg").read_bytes(), JpegBytes)
        Status = Recorder.Status()
        Self.assertEqual(Status["last_episode"]["outcome"], "success")
        Self.assertEqual(Status["drops"]["frames"], 0)
        Self.assertFalse(Status["deletes"])

    def TestManualAndHandGuidedMotionAreEpisodesToo(Self):
        Recorder, Arms, _ = MakeRecorder()
        with patch.object(DatasetRecorder, "ManualIdleS", 0.4):
            Recorder.Start()
            try:
                time.sleep(0.4)
                Self.assertIsNone(Recorder.Status()["recording"], "a still arm records nothing")
                Arms.Present["left"][0] += 50  # moved by hand, torque or not
                time.sleep(0.3)
                Self.assertEqual(Recorder.Status()["recording"]["kind"], "manual")
                time.sleep(0.8)
                Self.assertIsNone(Recorder.Status()["recording"], "closed after the arm stopped")
                Arms.Guide = True
                time.sleep(0.3)
                Self.assertEqual(Recorder.Status()["recording"]["kind"], "hand_guide")
                Arms.Guide = False
                time.sleep(0.8)
                # An AI task while a manual episode runs: that one ends, the task gets its own.
                Arms.Command = 2100
                time.sleep(0.3)
                Recorder.TaskSignal({"state": "start", "task_id": "k2", "task": "wave"})
                Self.assertEqual(Recorder.Status()["recording"]["kind"], "ai_task")
                Self.assertEqual(Recorder.Status()["recording"]["framework"], "base", "no framework said: base")
                Recorder.TaskSignal({"state": "end", "task_id": "k2", "reason": "stop"})
                Arms.Command = None
                time.sleep(DatasetRecorder.CloseGraceS + 0.6)
                Self.assertTrue(Recorder.Flush())
            finally:
                Recorder.Stop()
        Kinds = [Meta["kind"] for _, Meta in Episodes()]
        Self.assertEqual(sorted(Kinds), ["ai_task", "hand_guide", "manual", "manual"])
        for _, Meta in Episodes("manual") + Episodes("hand_guide"):
            Self.assertEqual(Meta["outcome"]["label"], "demo")
        Self.assertEqual(Episodes("ai_task")[0][1]["outcome"]["label"], "unknown", "no task_end event: not judged")

    def TestAnEpisodeSaysWhichOfTheFourFrameworksRan(Self):
        # "skills" is Clancy + SmolVLA and "pi05" Clancy + π0.5: the tag says which skill policy ran. Anything else is Base.
        Self.assertEqual(DatasetRecorder.Frameworks, ("base", "spatial", "skills", "pi05"))
        Recorder, Arms, _ = MakeRecorder()
        Recorder.Start()
        try:
            for Number, (Said, Kept) in enumerate((("skills", "skills"), ("pi05", "pi05"), ("spatial", "spatial"), ("base", "base"),
                                                  ("smolvla", "base"), (None, "base"))):
                Id = f"f{Number}"
                Recorder.TaskSignal({"state": "start", "task_id": Id, "task": "grab the tin", **({"framework": Said} if Said else {})})
                Self.assertEqual(Recorder.Status()["recording"]["framework"], Kept, Said)
                Recorder.TaskSignal({"state": "end", "task_id": Id, "reason": "stop"})
            time.sleep(DatasetRecorder.CloseGraceS + 0.5)
            Self.assertTrue(Recorder.Flush())
        finally:
            Recorder.Stop()
        Self.assertEqual(sorted(Meta["framework"] for _, Meta in Episodes("ai_task")), ["base", "base", "base", "pi05", "skills", "spatial"])

    def TestOffMeansNothingIsWrittenAndItIsRemembered(Self):
        Recorder, Arms, _ = MakeRecorder()
        Self.assertTrue(Recorder.Enabled, "on by default")
        Self.assertEqual(Recorder.SetEnabled(False), {"ok": True, "enabled": False})
        Recorder.Start()
        try:
            Self.assertFalse(Recorder.TaskSignal({"state": "start", "task_id": "k3", "task": "x"})["recording"])
            Arms.Command = 2100
            time.sleep(0.4)
            Self.assertIsNone(Recorder.Status()["recording"])
        finally:
            Recorder.Stop()
        Self.assertEqual(Episodes(), [])
        Self.assertFalse(DatasetRecorder.DatasetRecorder().Enabled, "kept in datasets/settings.json")
        Self.assertTrue(DatasetRecorder.DatasetRecorder(Root=Scratch / "other").Enabled)

    def TestTheOptionalThumbsAreKeptBesideTheLabelNeverInIt(Self):
        Recorder, Arms, _ = MakeRecorder()
        Recorder.Start()
        try:
            Recorder.TaskSignal({"state": "start", "task_id": "k4", "task": "grab"})
            time.sleep(0.3)
            Recorder.Event({"type": "task_end", "source": "model_done", "task": "grab"})
            Recorder.TaskSignal({"state": "end", "task_id": "k4"})
            time.sleep(DatasetRecorder.CloseGraceS + 0.5)
            Self.assertTrue(Recorder.Flush())
            Self.assertTrue(Recorder.Feedback({"rating": "down", "note": "it dropped it"})["ok"])
            Self.assertFalse(Recorder.Feedback({"rating": "meh"})["ok"])
            Self.assertTrue(Recorder.Flush())
        finally:
            Recorder.Stop()
        [(Folder, Meta)] = Episodes("ai_task")
        Self.assertEqual(Meta["feedback"]["rating"], "down")
        Self.assertEqual((Meta["outcome"]["label"], Meta["outcome"]["strength"]), ("success", "weak"), "the label is the automatic one")
        Self.assertTrue((Folder / "feedback.jsonl").is_file())

    def TestAQuietPageLosesItsEpisodeAfterTheLease(Self):
        Recorder, _, _ = MakeRecorder()
        with patch.object(DatasetRecorder, "LeaseS", 0.5):
            Recorder.Start()
            try:
                Recorder.TaskSignal({"state": "start", "task_id": "k5", "task": "grab"})
                time.sleep(0.3)
                Recorder.TaskSignal({"state": "alive", "task_id": "k5"})
                time.sleep(0.3)
                Self.assertIsNotNone(Recorder.Status()["recording"])
                time.sleep(0.6)
                Self.assertIsNone(Recorder.Status()["recording"])
                # A late alive for the task that ended does not open it again.
                Self.assertFalse(Recorder.TaskSignal({"state": "alive", "task_id": "k5"})["recording"])
                Self.assertTrue(Recorder.Flush())
            finally:
                Recorder.Stop()
        [(_, Meta)] = Episodes("ai_task")
        Self.assertIn("went quiet", Meta["end_why"])


class LoadTests(unittest.TestCase):
    def setUp(Self):
        Clean()

    def tearDown(Self):
        shutil.rmtree(Scratch, ignore_errors=True)

    def TestASlowWriterDropsFramesAndTheSamplerNeverWaits(Self):
        Recorder, Arms, _ = MakeRecorder(Hz=100.0, MaxFrames=10)
        Original = DatasetRecorder._EpisodeFiles.AddRgb
        Release = threading.Event()

        def Slow(Self_, Jpeg, When):
            Release.wait(0.05)  # a writer 5 times slower than the ticks
            return Original(Self_, Jpeg, When)

        Durations, Peak = [], 0
        with patch.object(DatasetRecorder._EpisodeFiles, "AddRgb", Slow):
            Recorder.Threads = [threading.Thread(target=Recorder._WriterLoop, daemon=True)]
            Recorder.Threads[0].start()
            Recorder.TaskSignal({"state": "start", "task_id": "load", "task": "load"})
            Camera = FakeCamera(Fps=1000.0)
            Recorder.ReadCamera = Camera.Read
            for _ in range(300):
                Started = time.perf_counter()
                Recorder.SampleOnce()
                Durations.append(time.perf_counter() - Started)
                Peak = max(Peak, Recorder.FramesQueued)
                time.sleep(0.002)
            Status = Recorder.Status()
            Recorder.TaskSignal({"state": "end", "task_id": "load"})
            Recorder._FinishClosingLocked(time.time(), All=True)
            Recorder.Queue.put_nowait(None)
            Recorder.Threads[0].join(timeout=60)
            Recorder.Threads = []
        Self.assertGreater(Status["drops"]["frames"], 100, "most ticks dropped: the writer is slow")
        Self.assertLessEqual(Peak, 10, "never more than MaxFrames in flight")
        Self.assertLess(max(Durations), 0.02, f"a tick never waits for the writer ({max(Durations) * 1000:.1f} ms)")
        [(_, Meta)] = Episodes("ai_task")
        Self.assertEqual(Meta["counts"]["rows"] + Meta["drops"]["frames"], 300, "every tick written or counted as dropped")

    def TestA30HzLoopIsNeverHeldUpByTheRecorder(Self):
        # The bridge's control loop never calls the recorder; the recorder's threads must not starve it of the
        # interpreter either. A loop doing a little Python work every 33 ms, beside the recorder encoding flat out
        # (100 Hz ticks, every frame new) and with a bridge lock held throughout (the recorder never takes one).
        Recorder, Arms, _ = MakeRecorder(Hz=100.0)
        Camera = FakeCamera(Fps=1000.0)
        Recorder.ReadCamera = Camera.Read
        BridgeLock = threading.Lock()
        BridgeLock.acquire()
        Controller = SimpleNamespace(lock=BridgeLock, servos={Name: SimpleNamespace(present_raw=2048, target_raw=2050,
                                     command_raw=2050, GraspHold=False, FeedbackOk=True) for Name in DatasetRecorder.Joints},
                                     torque_enabled=True, MotionRoute=object(), HandGuide=None, bus=object(), MotionFault=None, ProtectionTrip=None)
        Recorder.ReadArms = lambda: DatasetBridge.ReadArms(lambda: {"right": Controller})

        def Lateness(Seconds):
            Worst, Next = 0.0, time.perf_counter()
            End = Next + Seconds
            while Next < End:
                Next += 1 / 30
                sum(range(3000))
                Wait = Next - time.perf_counter()
                if Wait > 0:
                    time.sleep(Wait)
                Worst = max(Worst, time.perf_counter() - Next)
            return Worst

        Idle = Lateness(2.0)
        Recorder.Start()
        try:
            Recorder.TaskSignal({"state": "start", "task_id": "busy", "task": "busy"})
            Loaded = Lateness(4.0)
            Status = Recorder.Status()
            Recorder.TaskSignal({"state": "end", "task_id": "busy"})
        finally:
            Recorder.Stop()
            BridgeLock.release()
        Self.assertGreater(Status["recording"]["frames"], 100, "it really was recording")
        Self.assertLess(Loaded, max(0.015, Idle * 3), f"30 Hz loop late by {Loaded * 1000:.1f} ms recording ({Idle * 1000:.1f} idle)")


class OutcomeTests(unittest.TestCase):
    def TestTheLabels(Self):
        End = lambda Source: {"type": "task_end", "source": Source}  # noqa: E731
        Retry = lambda Phase, Kind="lift_empty": {"type": "grasp_retry", "phase": Phase, "kind": Kind, "rehomes": 2}  # noqa: E731
        Cases = [
            (("ai_task", [End("app_done")]), ("success", "strong")),
            (("ai_task", [End("model_done")], None, {"grasp_hold_at_end": True}), ("success", "weak")),
            (("ai_task", [End("model_done")]), ("success", "weak")),
            (("ai_task", [Retry("failed"), Retry("failed"), Retry("stopped"), End("app")]), ("failure", "strong")),
            (("ai_task", [End("motion_fault")]), ("failure", "strong")),
            (("ai_task", [End("timeout")]), ("failure", "strong")),
            (("ai_task", [End("block")]), ("failure", "weak")),
            (("ai_task", [End("model_done")], None, {"motion_faults": 1}), ("failure", "strong")),
            (("ai_task", [End("stop_task")]), ("interrupted", None)),
            (("ai_task", [End("new_task")], None, {"motion_faults": 1}), ("interrupted", None)),
            (("ai_task", [End("model_ask")]), ("unknown", None)),
            (("ai_task", []), ("unknown", None)),
            (("manual", []), ("demo", None)),
            (("hand_guide", [End("app_done")]), ("demo", None)),
        ]
        for Arguments, Expected in Cases:
            Label = EpisodeOutcome.Label(*Arguments)
            Self.assertEqual((Label["label"], Label["strength"]), Expected, Arguments)
            Self.assertEqual(Label["by"], "auto")
        Label = EpisodeOutcome.Label("ai_task", [Retry("failed", "overshoot"), Retry("stopped", "object_moved")])
        Self.assertEqual((Label["failed_attempts"], Label["failure_kinds"], Label["rehomes"]), (2, ["overshoot", "object_moved"], 2))

    def TestTheLabelNeverReadsTheThumbs(Self):
        Events = [{"type": "task_end", "source": "model_done"}, {"type": "feedback", "rating": "down"}]
        Self.assertEqual(EpisodeOutcome.Label("ai_task", Events)["label"], "success")


class BridgeTests(unittest.TestCase):
    def TestItRunsOnlyInTheRealBridge(Self):
        with patch.dict(os.environ, {"SO101_DATASETS": ""}):
            os.environ.pop("SO101_DATASETS")
            Self.assertFalse(DatasetBridge.ShouldRun(), "a test script is not the bridge under uvicorn")
        with patch.dict(os.environ, {"SO101_DATASETS": "1"}):
            Self.assertTrue(DatasetBridge.ShouldRun())
        with patch.dict(os.environ, {"SO101_DATASETS": "0"}):
            Self.assertFalse(DatasetBridge.ShouldRun())

    def TestTheBridgeHooksAreSmall(Self):
        Source = (Path(__file__).resolve().parent / "bridge_server.py").read_text(encoding="utf-8")
        Self.assertEqual(Source.count("DatasetLog"), 3, "Install, Start and Stop: nothing else in the bridge")
        Start = Source.index("class ControlLoop")
        Body = Source[Start:Source.index("\nclass ", Start + 10)]
        Self.assertNotIn("Dataset", Body, "the control loop never calls the recorder")

    def TestTheRoutes(Self):
        from fastapi import FastAPI
        from fastapi.testclient import TestClient
        Clean()
        App = FastAPI()
        Camera = SimpleNamespace(History=[], Intrinsics=lambda: None, Info={})
        Recorder = DatasetBridge.Install(App, lambda: {}, Camera)
        Client = TestClient(App)
        Self.assertTrue(Client.get("/dataset/status").json()["enabled"])
        Self.assertEqual(Client.post("/dataset/settings", json={"enabled": "yes"}).json()["ok"], False)
        Self.assertEqual(Client.post("/dataset/settings", json={"enabled": False}).json(), {"ok": True, "enabled": False})
        Self.assertFalse(Client.get("/dataset/status").json()["enabled"])
        Self.assertTrue(Client.post("/dataset/settings", json={"enabled": True}).json()["enabled"])
        Self.assertTrue(Client.post("/dataset/task", json={"state": "start", "task_id": "r1", "task": "t"}).json()["recording"])
        Self.assertTrue(Client.post("/dataset/event", json={"type": "reply", "x": 1}).json()["kept"])
        Self.assertFalse(Client.post("/dataset/event", json={"x": 1}).json()["ok"])
        Self.assertEqual(Client.get("/dataset/status").json()["recording"]["kind"], "ai_task")
        Self.assertIsNone(DatasetBridge.ReadCamera(Camera))
        shutil.rmtree(Scratch, ignore_errors=True)


Cases = (SchemaTests, LoadTests, OutcomeTests, BridgeTests)


def load_tests(Loader, Tests, Pattern):
    """`python -m unittest TestDatasetRecorder` runs the Test* methods too (unittest names this hook)."""
    Prefixed = unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return unittest.TestSuite(Prefixed.loadTestsFromTestCase(Case) for Case in Cases)


if __name__ == "__main__":
    Loader = unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    Result = unittest.TextTestRunner(verbosity=2).run(unittest.TestSuite(Loader.loadTestsFromTestCase(Case) for Case in Cases))
    raise SystemExit(not Result.wasSuccessful())
