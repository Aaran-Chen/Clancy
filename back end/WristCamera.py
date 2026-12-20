"""The wrist camera (a Logitech C920 on the right arm's hand, 2026-12-14), owned by the bridge.

An extra close-up view for Qwen (Clancy Quick): whether an item is between or near the jaws, what it is, whether a grasp
held. It never sets a coordinate: every point and measurement stays on the Orbbec head camera (OrbbecCamera.py).

The camera is read by an ffmpeg child process (DirectShow, the device picked by its name, so the Orbbec's own RGB device,
which its SDK owns, is never opened), re-encoded to small JPEGs on its stdout. Nothing here holds this process's
interpreter lock for long: the open, the format negotiation and the decode all happen in the child, so the 30 Hz servo
loop never waits on this camera (an in-process OpenCV Media Foundation open of the C920 took 13 s, its set-up 52 s, on
2026-12-14). A child that exits or stops sending frames is killed and started again, backing off while it keeps failing.
Without the camera (or ffmpeg) the service just reports itself unavailable; nothing else in the bridge changes.
SO101_WRIST_CAMERA=0 leaves it closed (so does SO101_DEPTH_CAMERA=0 unless SO101_WRIST_CAMERA=1); SO101_WRIST_CAMERA_NAME picks another device (default "C920").
"""

from __future__ import annotations

import collections
import os
import re
import shutil
import subprocess
import sys
import threading
import time
from typing import Any, Callable, Iterable

Version = "wristcam-v1"
DefaultNameMatch = "C920"
# Never these, whatever the name filter says: the head camera's devices belong to the Orbbec SDK.
ExcludedNames = ("orbbec",)
ReconnectDelayS = 2.0
ReconnectMaxDelayS = 30.0
# An open that has sent nothing by then, or a stream that stops for this long, is killed and started again.
FirstFrameTimeoutS = 15.0
StallTimeoutS = 5.0
ListTimeoutS = 10.0
# A frame older than this is not served (the camera stopped and the child has not been restarted yet).
FreshS = 3.0
# Capture formats tried in turn, one per failed open: MJPG is light on the shared USB hub; raw YUYV is the fallback.
Formats = (
    ("-vcodec", "mjpeg", "-video_size", "640x480", "-framerate", "15"),
    ("-pixel_format", "yuyv422", "-video_size", "640x480", "-framerate", "10"),
)
OutputFps = 5
# The C920 sits upside down on the right gripper at the normal wrist roll (Aaran 2026-12-16): turn it 180 deg so
# image 2 reaches Qwen upright. SO101_WRIST_ROTATE=0 turns this off.
RotateFilter = "" if os.environ.get("SO101_WRIST_ROTATE", "180") == "0" else ",hflip,vflip"
JpegQ = 4  # ffmpeg's mjpeg -q:v, 2 (best) to 31


def FindFfmpeg() -> str | None:
    """SO101_FFMPEG, else ffmpeg on PATH, else the one imageio-ffmpeg bundles."""
    Named = os.environ.get("SO101_FFMPEG")
    if Named and os.path.exists(Named):
        return Named
    Found = shutil.which("ffmpeg")
    if Found:
        return Found
    try:
        import imageio_ffmpeg

        return imageio_ffmpeg.get_ffmpeg_exe()
    except Exception:
        return None


def _Flags() -> int:
    if sys.platform == "win32":
        return subprocess.CREATE_NO_WINDOW | subprocess.BELOW_NORMAL_PRIORITY_CLASS
    return 0


DeviceLine = re.compile(r'"(?P<Name>[^"]+)"\s+\(video\)')


def ParseVideoDevices(Text: str) -> list[str]:
    """The DirectShow video device names in ffmpeg's -list_devices output, in order."""
    return [Match.group("Name") for Match in DeviceLine.finditer(Text)]


def ListDshowVideoDevices(Ffmpeg: str) -> list[str]:
    Done = subprocess.run([Ffmpeg, "-hide_banner", "-list_devices", "true", "-f", "dshow", "-i", "dummy"],
                          capture_output=True, text=True, timeout=ListTimeoutS, creationflags=_Flags(),
                          stdin=subprocess.DEVNULL)
    return ParseVideoDevices((Done.stderr or "") + (Done.stdout or ""))


def PickDevice(Names: Iterable[str], Match: str = DefaultNameMatch) -> str | None:
    """The first device whose name contains Match (any case), never one of the head camera's."""
    for Name in Names:
        Lower = Name.lower()
        if Match.lower() in Lower and not any(Each in Lower for Each in ExcludedNames):
            return Name
    return None


def CaptureCommand(Ffmpeg: str, Device: str, Format: tuple[str, ...]) -> list[str]:
    return [Ffmpeg, "-hide_banner", "-loglevel", "error", "-f", "dshow", "-rtbufsize", "32M", *Format,
            "-i", f"video={Device}", "-an", "-vf", f"fps={OutputFps}{RotateFilter}", "-c:v", "mjpeg", "-q:v", str(JpegQ),
            "-f", "image2pipe", "pipe:1"]


class JpegSplitter:
    """Whole JPEGs out of a byte stream of back-to-back JPEGs (ffmpeg's image2pipe): SOI ... EOI. Entropy-coded data
    stuffs every 0xFF byte, so the first EOI after an SOI ends the image (ffmpeg writes no embedded thumbnail)."""

    MaxBuffer = 8_000_000

    def __init__(Self):
        Self.Buffer = bytearray()

    def Feed(Self, Data: bytes) -> list[bytes]:
        Self.Buffer += Data
        Out = []
        while True:
            Start = Self.Buffer.find(b"\xff\xd8")
            if Start < 0:
                # Keep a trailing 0xFF: it may be the first half of the next SOI.
                del Self.Buffer[:max(0, len(Self.Buffer) - 1)]
                break
            End = Self.Buffer.find(b"\xff\xd9", Start + 2)
            if End < 0:
                if Start:
                    del Self.Buffer[:Start]
                if len(Self.Buffer) > Self.MaxBuffer:
                    Self.Buffer.clear()
                break
            Out.append(bytes(Self.Buffer[Start:End + 2]))
            del Self.Buffer[:End + 2]
        return Out


class WristCamera:
    def __init__(Self, Spawn: Callable[[list[str]], Any] | None = None, ListDevices: Callable[[], list[str]] | None = None,
                 NameMatch: str | None = None, Ffmpeg: str | None = None):
        # Spawn(command) -> a Popen-like object (stdout.read1/read, stderr, poll, kill, wait); tests pass fakes.
        Self.Spawn = Spawn
        Self.ListDevices = ListDevices
        Self.NameMatch = NameMatch or os.environ.get("SO101_WRIST_CAMERA_NAME") or DefaultNameMatch
        Self.Ffmpeg = Ffmpeg
        Self.Condition = threading.Condition()
        Self.Thread: threading.Thread | None = None
        Self.Running = False
        Self.Seq = 0
        Self.LastJpeg: bytes | None = None
        Self.LastTime = 0.0
        Self.Times: collections.deque[float] = collections.deque(maxlen=20)
        Self.Device: str | None = None
        Self.Error: str | None = None
        Self.FailedOpens = 0
        Self.Opens = 0
        Self.Proc: Any = None
        Self.StderrTail: collections.deque[str] = collections.deque(maxlen=4)
        # Whether an open may start now (the bridge: once the head camera streams, so the two never race for the shared USB
        # hub's bandwidth and the head camera, which every coordinate needs, always wins). Polled; never waits.
        Self.MayOpen: Callable[[], bool] = lambda: True
        Self.Timing = {"first_frame_s": FirstFrameTimeoutS, "stall_s": StallTimeoutS, "reconnect_s": ReconnectDelayS,
                       "reconnect_max_s": ReconnectMaxDelayS, "poll_s": 0.25}

    # -- lifecycle ---------------------------------------------------------

    def Start(Self) -> None:
        # Off with SO101_WRIST_CAMERA=0, and by default whenever the head camera is off (SO101_DEPTH_CAMERA=0, as every
        # bridge test suite sets it), so no suite opens the real camera.
        Setting = os.environ.get("SO101_WRIST_CAMERA", "")
        if Setting == "0" or (Setting != "1" and os.environ.get("SO101_DEPTH_CAMERA", "1") == "0"):
            Self.Error = "turned off (SO101_WRIST_CAMERA=0 or SO101_DEPTH_CAMERA=0)"
            return
        if Self.Running:
            return
        Self.Running = True
        Self.Thread = threading.Thread(target=Self._Run, name="WristCamera", daemon=True)
        Self.Thread.start()

    def Stop(Self) -> None:
        Self.Running = False
        Self._Kill()
        with Self.Condition:
            Self.Condition.notify_all()
        if Self.Thread is not None:
            Self.Thread.join(timeout=3.0)
        Self.Thread = None

    def _Sleep(Self, Seconds: float) -> None:
        with Self.Condition:
            Self.Condition.wait_for(lambda: not Self.Running, timeout=Seconds)

    def _Kill(Self) -> None:
        Proc = Self.Proc
        if Proc is None:
            return
        try:
            if Proc.poll() is None:
                Proc.kill()
            Proc.wait(timeout=3.0)
        except Exception:
            pass

    def _Backoff(Self) -> None:
        Self.FailedOpens += 1
        Self._Sleep(min(Self.Timing["reconnect_max_s"], Self.Timing["reconnect_s"] * 2 ** (Self.FailedOpens - 1)))

    def _FindDevice(Self) -> str | None:
        if Self.ListDevices is not None:
            Names = Self.ListDevices()
        else:
            Ffmpeg = Self.Ffmpeg or FindFfmpeg()
            if not Ffmpeg:
                raise RuntimeError("ffmpeg not found (pip install imageio-ffmpeg, or set SO101_FFMPEG)")
            Self.Ffmpeg = Ffmpeg
            Names = ListDshowVideoDevices(Ffmpeg)
        return PickDevice(Names, Self.NameMatch)

    def _MayOpen(Self) -> bool:
        try:
            return bool(Self.MayOpen())
        except Exception:
            return True

    def _Run(Self) -> None:
        while Self.Running:
            if not Self._MayOpen():
                Self.Error = "waiting for the head camera to stream first"
                Self._Sleep(0.5)
                continue
            try:
                Device = Self._FindDevice()
            except Exception as Exc:
                Device, Self.Error = None, f"{type(Exc).__name__}: {Exc}"
            else:
                if Device is None:
                    Self.Error = f"no wrist camera connected (no video device named like {Self.NameMatch!r})"
            Self.Device = Device
            if Device is None:
                Self._Backoff()
                continue
            Format = Formats[(Self.FailedOpens) % len(Formats)]
            Command = CaptureCommand(Self.Ffmpeg or "ffmpeg", Device, Format)
            Delivered = Self._Stream(Command)
            if not Self.Running:
                break
            if Delivered:
                Self.FailedOpens = 0
                Self._Sleep(Self.Timing["reconnect_s"])
            else:
                Self._Backoff()

    def _Stream(Self, Command: list[str]) -> bool:
        """Runs one capture child until it exits, stalls or the camera stops; whether it delivered any frame."""
        Self.StderrTail.clear()
        try:
            Spawn = Self.Spawn or (lambda Cmd: subprocess.Popen(Cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                                                 stdin=subprocess.DEVNULL, creationflags=_Flags(), bufsize=0))
            Proc = Spawn(Command)
        except Exception as Exc:
            Self.Error = f"wrist camera capture did not start ({type(Exc).__name__}: {Exc})"
            return False
        Self.Proc = Proc
        Self.Opens += 1
        Started = time.time()
        SeqAtOpen = Self.Seq
        Reader = threading.Thread(target=Self._ReadFrames, args=(Proc,), name="WristCameraRead", daemon=True)
        Errors = threading.Thread(target=Self._ReadErrors, args=(Proc,), name="WristCameraErr", daemon=True)
        Reader.start()
        Errors.start()
        Why = None
        while Self.Running:
            Now = time.time()
            if Proc.poll() is not None:
                Why = f"capture exited ({Proc.poll()})"
                break
            if Self.Seq == SeqAtOpen and Now - Started > Self.Timing["first_frame_s"]:
                Why = f"no frame within {Self.Timing['first_frame_s']:g} s of the open"
                break
            if Self.Seq != SeqAtOpen and Now - Self.LastTime > Self.Timing["stall_s"]:
                Why = f"the camera stopped sending frames for {Self.Timing['stall_s']:g} s"
                break
            Self._Sleep(Self.Timing["poll_s"])
        Self._Kill()
        Reader.join(timeout=2.0)
        Errors.join(timeout=2.0)
        Self.Proc = None
        Delivered = Self.Seq != SeqAtOpen
        if Why and Self.Running:
            Tail = " | ".join(Line for Line in Self.StderrTail if Line)
            Self.Error = Why + (f": {Tail[:300]}" if Tail else "")
        return Delivered

    def _ReadFrames(Self, Proc: Any) -> None:
        Splitter = JpegSplitter()
        Stream = Proc.stdout
        Read = getattr(Stream, "read1", None) or Stream.read
        try:
            while True:
                Data = Read(65536)
                if not Data:
                    break
                for Jpeg in Splitter.Feed(Data):
                    Self.Push(Jpeg)
        except Exception:
            pass

    def _ReadErrors(Self, Proc: Any) -> None:
        try:
            for Raw in iter(Proc.stderr.readline, b""):
                Line = Raw.decode("utf-8", "replace").strip() if isinstance(Raw, bytes) else str(Raw).strip()
                if Line:
                    Self.StderrTail.append(Line)
        except Exception:
            pass

    def Push(Self, Jpeg: bytes) -> int:
        Now = time.time()
        with Self.Condition:
            Self.Seq += 1
            Self.LastJpeg, Self.LastTime = Jpeg, Now
            Self.Times.append(Now)
            Self.Error = None
            Self.Condition.notify_all()
            return Self.Seq

    # -- queries -----------------------------------------------------------

    @property
    def Available(Self) -> bool:
        return Self.LastJpeg is not None and time.time() - Self.LastTime < FreshS

    def Latest(Self) -> tuple[int, float, bytes] | None:
        """(seq, age in s, jpeg) of the newest frame, None when there is no fresh one."""
        with Self.Condition:
            if Self.LastJpeg is None:
                return None
            Age = time.time() - Self.LastTime
            return (Self.Seq, Age, Self.LastJpeg) if Age < FreshS else None

    def WaitJpeg(Self, After: int = 0, TimeoutS: float = 1.5) -> tuple[int, float, bytes] | None:
        """The newest fresh frame with a sequence above After, waiting briefly for one (After beyond the newest: an
        earlier bridge's number, no wait). None when there is no fresh frame at all."""
        with Self.Condition:
            # After 0 (a capture wanting the newest now) or no frame yet: answer at once, never wait out the timeout.
            if After > 0 and After == Self.Seq:
                Self.Condition.wait_for(lambda: Self.Seq > After or not Self.Running, timeout=TimeoutS)
        return Self.Latest()

    def Status(Self) -> dict[str, Any]:
        with Self.Condition:
            Times = list(Self.Times)
            Seq, Last = Self.Seq, Self.LastTime
        Recent = [Each for Each in Times if time.time() - Each < 5.0]
        Fps = (len(Recent) - 1) / (Recent[-1] - Recent[0]) if len(Recent) >= 2 and Recent[-1] > Recent[0] else 0.0
        return {"ok": True, "version": Version, "available": Self.Available, "running": Self.Running,
                "device": Self.Device, "seq": Seq, "age_s": round(time.time() - Last, 3) if Seq else None,
                "fps": round(Fps, 1), "opens": Self.Opens, "error": Self.Error,
                "role": "wrist camera on the right gripper: evidence for Qwen only, never a coordinate frame"}
