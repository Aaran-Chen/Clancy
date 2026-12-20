"""WristCamera.py: the C920 wrist camera service, with fake device lists and fake ffmpeg children (no camera opened)."""

from __future__ import annotations

import io
import os
import queue
import sys
import threading
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import WristCamera  # noqa: E402

FakeJpeg = b"\xff\xd8" + b"\x01\x02\xff\x00\x03" + b"\xff\xd9"


class FakeStdout:
    """A pipe the test writes chunks into; read1 blocks until a chunk or the end."""

    def __init__(Self):
        Self.Chunks: queue.Queue[bytes] = queue.Queue()

    def read1(Self, _Size: int) -> bytes:
        return Self.Chunks.get()


class FakeProc:
    def __init__(Self, ExitCode: int | None = None, Stderr: bytes = b""):
        Self.stdout = FakeStdout()
        Self.stderr = io.BytesIO(Stderr)
        Self.Code = ExitCode
        Self.Killed = False
        if ExitCode is not None:
            Self.stdout.Chunks.put(b"")

    def poll(Self):
        return Self.Code

    def kill(Self):
        Self.Killed = True
        Self.Code = -9
        Self.stdout.Chunks.put(b"")

    def wait(Self, timeout=None):
        return Self.Code


def Fast(Camera: WristCamera.WristCamera) -> WristCamera.WristCamera:
    Camera.Timing.update({"first_frame_s": 0.3, "stall_s": 0.3, "reconnect_s": 0.05, "reconnect_max_s": 0.1, "poll_s": 0.02})
    return Camera


def WaitFor(Check, TimeoutS: float = 3.0) -> bool:
    End = time.time() + TimeoutS
    while time.time() < End:
        if Check():
            return True
        time.sleep(0.02)
    return False


class EnvOn(unittest.TestCase):
    def setUp(Self):
        Self.Saved = {Key: os.environ.get(Key) for Key in ("SO101_WRIST_CAMERA", "SO101_DEPTH_CAMERA")}
        os.environ["SO101_WRIST_CAMERA"] = "1"

    def tearDown(Self):
        for Key, Value in Self.Saved.items():
            if Value is None:
                os.environ.pop(Key, None)
            else:
                os.environ[Key] = Value


class TestParsing(unittest.TestCase):
    def test_device_list_and_pick(Self):
        Text = ('[dshow @ 0] "Orbbec Gemini 335L Depth Camera" (video)\n[dshow @ 0]   Alternative name "@device_pnp_x"\n'
                '[dshow @ 0] "Orbbec Gemini 335L RGB Camera" (video)\n[dshow @ 0] "HD Pro Webcam C920" (video)\n'
                '[dshow @ 0] "Microphone (HD Pro Webcam C920)" (audio)\n')
        Names = WristCamera.ParseVideoDevices(Text)
        Self.assertEqual(Names, ["Orbbec Gemini 335L Depth Camera", "Orbbec Gemini 335L RGB Camera", "HD Pro Webcam C920"])
        Self.assertEqual(WristCamera.PickDevice(Names, "C920"), "HD Pro Webcam C920")
        Self.assertIsNone(WristCamera.PickDevice(Names[:2], "C920"))
        # The head camera's devices are never picked, whatever the filter.
        Self.assertIsNone(WristCamera.PickDevice(Names[:2], "camera"))

    def test_capture_command_names_the_device(Self):
        Command = WristCamera.CaptureCommand("ffmpeg", "HD Pro Webcam C920", WristCamera.Formats[0])
        Self.assertIn("video=HD Pro Webcam C920", Command)
        Self.assertEqual(Command[-3:], ["-f", "image2pipe", "pipe:1"])

    def test_jpeg_splitter_across_chunks(Self):
        Splitter = WristCamera.JpegSplitter()
        Stream = b"junk" + FakeJpeg + FakeJpeg
        Out = []
        for Index in range(0, len(Stream), 3):
            Out += Splitter.Feed(Stream[Index:Index + 3])
        Self.assertEqual(Out, [FakeJpeg, FakeJpeg])


class TestService(EnvOn):
    def test_no_device_reports_unavailable_and_keeps_looking(Self):
        Calls = []
        Camera = Fast(WristCamera.WristCamera(ListDevices=lambda: Calls.append(1) or ["Orbbec Gemini 335L RGB Camera"],
                                              Spawn=lambda Cmd: Self.fail("no device: nothing may be spawned")))
        Camera.Start()
        try:
            Self.assertTrue(WaitFor(lambda: len(Calls) >= 2))
            Status = Camera.Status()
            Self.assertFalse(Status["available"])
            Self.assertIn("no wrist camera", Status["error"])
            Self.assertIsNone(Camera.Latest())
            Began = time.time()
            Self.assertIsNone(Camera.WaitJpeg(0, 1.0))
            Self.assertLess(time.time() - Began, 0.5, "no camera: answered at once, no long-poll")
        finally:
            Camera.Stop()

    def test_listing_failure_is_reported(Self):
        def Broken():
            raise RuntimeError("ffmpeg not found")
        Camera = Fast(WristCamera.WristCamera(ListDevices=Broken, Spawn=lambda Cmd: Self.fail("never spawned")))
        Camera.Start()
        try:
            Self.assertTrue(WaitFor(lambda: Camera.Error and "ffmpeg not found" in Camera.Error))
        finally:
            Camera.Stop()

    def test_frames_then_stall_then_reopen(Self):
        Procs: list[FakeProc] = []

        def Spawn(Command):
            Self.assertIn("video=HD Pro Webcam C920", Command)
            Proc = FakeProc()
            Procs.append(Proc)
            return Proc
        Camera = Fast(WristCamera.WristCamera(ListDevices=lambda: ["HD Pro Webcam C920"], Spawn=Spawn))
        Camera.Start()
        try:
            Self.assertTrue(WaitFor(lambda: len(Procs) == 1))
            Procs[0].stdout.Chunks.put(FakeJpeg[:4])
            Procs[0].stdout.Chunks.put(FakeJpeg[4:] + FakeJpeg)
            Self.assertTrue(WaitFor(lambda: Camera.Seq == 2))
            Latest = Camera.Latest()
            Self.assertIsNotNone(Latest)
            Self.assertEqual(Latest[0], 2)
            Self.assertEqual(Latest[2], FakeJpeg)
            Self.assertTrue(Camera.Status()["available"])
            # The stream stops: the child is killed and a new one started.
            Self.assertTrue(WaitFor(lambda: len(Procs) >= 2))
            Self.assertTrue(Procs[0].Killed)
            Procs[-1].stdout.Chunks.put(FakeJpeg)
            Self.assertTrue(WaitFor(lambda: Camera.Seq == 3))
        finally:
            Camera.Stop()

    def test_failed_open_is_reported_and_retried_with_the_other_format(Self):
        Commands = []

        def Spawn(Command):
            Commands.append(Command)
            return FakeProc(ExitCode=1, Stderr=b"[dshow @ 0] Could not run graph\n")
        Camera = Fast(WristCamera.WristCamera(ListDevices=lambda: ["HD Pro Webcam C920"], Spawn=Spawn))
        Camera.Start()
        try:
            Self.assertTrue(WaitFor(lambda: len(Commands) >= 2))
            Self.assertTrue(WaitFor(lambda: Camera.Error and "Could not run graph" in Camera.Error))
            Self.assertIn("mjpeg", Commands[0])
            Self.assertIn("yuyv422", Commands[1])
            Self.assertFalse(Camera.Status()["available"])
        finally:
            Camera.Stop()

    def test_waits_for_the_head_camera(Self):
        Allowed = threading.Event()
        Spawned = []
        Camera = Fast(WristCamera.WristCamera(ListDevices=lambda: ["HD Pro Webcam C920"],
                                              Spawn=lambda Cmd: Spawned.append(Cmd) or FakeProc()))
        Camera.MayOpen = Allowed.is_set
        Camera.Start()
        try:
            time.sleep(0.3)
            Self.assertEqual(Spawned, [])
            Self.assertIn("head camera", Camera.Status()["error"])
            Allowed.set()
            Self.assertTrue(WaitFor(lambda: len(Spawned) == 1))
        finally:
            Camera.Stop()

    def test_stale_frame_is_not_served(Self):
        Camera = WristCamera.WristCamera()
        Camera.Push(FakeJpeg)
        Self.assertIsNotNone(Camera.Latest())
        Camera.LastTime -= WristCamera.FreshS + 1
        Self.assertIsNone(Camera.Latest())
        Self.assertFalse(Camera.Status()["available"])


class TestOff(unittest.TestCase):
    def test_off_with_the_depth_camera_off(Self):
        Saved = {Key: os.environ.get(Key) for Key in ("SO101_WRIST_CAMERA", "SO101_DEPTH_CAMERA")}
        try:
            os.environ.pop("SO101_WRIST_CAMERA", None)
            os.environ["SO101_DEPTH_CAMERA"] = "0"
            Camera = WristCamera.WristCamera(ListDevices=lambda: Self.fail("off: never listed"))
            Camera.Start()
            Self.assertFalse(Camera.Running)
            Self.assertIsNone(Camera.Thread)
        finally:
            for Key, Value in Saved.items():
                if Value is None:
                    os.environ.pop(Key, None)
                else:
                    os.environ[Key] = Value


if __name__ == "__main__":
    unittest.main()
