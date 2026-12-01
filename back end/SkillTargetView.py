"""WHAT SYSTEM 1 IS SHOWN OF SYSTEM 2'S TARGET (the "Qwen + Skills" framework, SkillRunner.py; Aaran 2026-11-19: SmolVLA
missed objects with only a flat image and a sentence to go on, so what Qwen hands it is made explicit, spatial and
visible).

While SkillPolicy.AnnotateTarget is on, every policy call (SkillPolicy.VlaSkill.Propose) goes through Prepare:
- the camera frame gets the target drawn on it: its 3D box as a wireframe, projected through the camera calibration
  (the display frame's point -> the camera -> the pixel, the way SpatialGrounding.Lift went the other way), and a
  crosshair on the target point. The box is the measured one when the target carries it ("box": a located object's x,
  y, z, sizeCm, heightCm, topZ, yawDeg, orientedSizeCm, as the app's wireframe reads them, AiMeasurements.ts
  MeasuredObjectBox); with only a point, a CubeCm cube around it, standing on the table when the point is near it.
- the task's words say where it is: "Pick up the red candy wrapper (outlined in green) at X 10.6, Y 33.2, Z -2.0 cm."

Without a calibration fitted to this camera, a 3D point, or a frame that decodes, the raw frame goes as before with the
plain sentence (and why is kept): drawing never stops a chunk.

Keep stores what went: recording/skills/<time>_<skill>_<chunk>.jpg and one line of recording/skills/sent.jsonl per
chunk (the exact words, the image's file, the target, where the box landed), and the newest in memory for the app
(the bridge's GET /skills/view.jpg, and "view" in the state's skills block).

The target is where Qwen pointed when it planned the subtask: an object that has moved since is still outlined where
it was.
"""

from __future__ import annotations

import json
import math
import threading
import time
from dataclasses import dataclass
from typing import Any

import numpy as np

import SessionLog

ColourName = "green"
ColourBgr = (0, 255, 0)
EdgeBgr = (0, 0, 0)          # a dark line under the bright one, so it reads on any background
CubeCm = 4.0                 # the box drawn around a target that is only a point
JpegQuality = 90
MinDepthCm = 2.0             # a corner nearer the camera than this (or behind it) cannot be drawn
Folder = "skills"            # in the day's recording folder (SessionLog.RecordingDirectory)
LinesName = "sent.jsonl"
BoxEdges = ((0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4), (0, 4), (1, 5), (2, 6), (3, 7))


@dataclass
class Sent:
    """What one policy call is sent: the frame (annotated, or the raw one and why), the words, and where the target
    landed in the frame (pixels; None when nothing was drawn)."""
    Jpeg: bytes
    Text: str
    Annotated: bool = False
    Why: str = ""
    PointPx: list[float] | None = None
    BoxPx: list[list[float]] | None = None
    Box: dict[str, Any] | None = None


def _Number(Value: Any) -> float | None:
    return float(Value) if isinstance(Value, (int, float)) and not isinstance(Value, bool) and math.isfinite(Value) else None


def _Pair(Value: Any) -> tuple[float, float] | None:
    if not isinstance(Value, (list, tuple)) or len(Value) < 2:
        return None
    First, Second = _Number(Value[0]), _Number(Value[1])
    return (First, Second) if First is not None and Second is not None and First > 0 and Second > 0 else None


def PointOf(Target: dict[str, Any] | None) -> tuple[float, float, float] | None:
    """The target's 3D point in the display frame (cm), or None."""
    Point = (Target or {}).get("display_cm")
    if not isinstance(Point, dict):
        return None
    Values = [_Number(Point.get(Axis)) for Axis in "xyz"]
    return None if any(Value is None for Value in Values) else (Values[0], Values[1], Values[2])


def BoxOf(Target: dict[str, Any] | None, TableZ: float | None = None) -> dict[str, Any] | None:
    """The target's box in the display frame: {"centre": [x, y, z], "size": [along, across, height], "yaw_deg",
    "source"}. "measured": the target's own box (a located object's fields); "cube": CubeCm around its point, from
    the table up when the point is within CubeCm of it (TableZ, the calibration's), else hanging from the point,
    which lies on the object's top. None without either."""
    Measured = (Target or {}).get("box")
    if isinstance(Measured, dict):
        X, Y, Z = (_Number(Measured.get(Axis)) for Axis in "xyz")
        Height, Top = _Number(Measured.get("heightCm")), _Number(Measured.get("topZ"))
        Turned = _Pair(Measured.get("orientedSizeCm")) if _Number(Measured.get("yawDeg")) is not None else None
        Size = Turned or _Pair(Measured.get("sizeCm"))
        if X is not None and Y is not None and Size and Height is not None and Height > 0 and (Top is not None or Z is not None):
            Bottom = Top - Height if Top is not None else Z
            return {"centre": [X, Y, Bottom + Height / 2], "size": [Size[0], Size[1], Height],
                    "yaw_deg": float(Measured["yawDeg"]) if Turned else 0.0, "source": "measured"}
    Point = PointOf(Target)
    if Point is None:
        return None
    Bottom = max(float(TableZ), Point[2] - CubeCm) if TableZ is not None else Point[2] - CubeCm / 2
    return {"centre": [Point[0], Point[1], Bottom + CubeCm / 2], "size": [CubeCm, CubeCm, CubeCm], "yaw_deg": 0.0, "source": "cube"}


def Corners(Box: dict[str, Any]) -> np.ndarray:
    """The box's 8 corners (display frame, cm): the bottom face round, then the top face round."""
    Half = np.array(Box["size"], dtype=float) / 2
    Yaw = math.radians(float(Box.get("yaw_deg") or 0.0))
    Along, Across = np.array([math.cos(Yaw), math.sin(Yaw), 0.0]), np.array([-math.sin(Yaw), math.cos(Yaw), 0.0])
    Centre, Up = np.array(Box["centre"], dtype=float), np.array([0.0, 0.0, 1.0])
    Round = ((-1, -1), (1, -1), (1, 1), (-1, 1))
    return np.array([Centre + A * Half[0] * Along + B * Half[1] * Across + Level * Half[2] * Up
                     for Level in (-1, 1) for A, B in Round])


def ToPixels(Points: np.ndarray, Camera: dict[str, Any], Width: int, Height: int) -> np.ndarray | None:
    """Display-frame points (N x 3, cm) as pixels of a Width x Height frame of this camera (N x 2), or None when any
    lies behind the camera (or within MinDepthCm of it)."""
    import DepthGeometry
    Model, Intrinsics = Camera["model"], Camera["intrinsics"]
    Seen = DepthGeometry.DisplayToCamera(np.asarray(Points, dtype=float), Model)
    if not np.all(np.isfinite(Seen)) or np.any(Seen[:, 2] < MinDepthCm):
        return None
    # Native OpenCV pixels (centres at whole numbers) to the capture's (SpatialGrounding.Lift's "pixel"), unmirrored
    # as the skills' frames are (bridge_server.SkillPlan), at this frame's size.
    Native = DepthGeometry.Project(Seen, Intrinsics) + 0.5
    return Native * np.array([Width / float(Intrinsics["width"]), Height / float(Intrinsics["height"])])


def CameraProblem(Camera: dict[str, Any] | None) -> str:
    """Why this camera's calibration cannot place a display-frame point in the frame ("" when it can)."""
    import DepthGeometry
    if not isinstance(Camera, dict) or not Camera.get("model") or not Camera.get("intrinsics"):
        return "no camera calibration"
    if not DepthGeometry.ModelUsesDepthCamera(Camera["model"], Camera["intrinsics"]):
        return "the saved calibration is not this camera's"
    return ""


def Annotate(Jpeg: bytes | None, Target: dict[str, Any] | None, Camera: dict[str, Any] | None) -> tuple[bytes | None, dict[str, Any]]:
    """Jpeg with the target's box and a crosshair on its point drawn in, and {"annotated": True, "point_px", "box_px",
    "box"}; or Jpeg as it came and {"annotated": False, "why"}. Never raises."""
    try:
        import cv2
        Why = CameraProblem(Camera)
        if Why:
            return Jpeg, {"annotated": False, "why": Why}
        Box = BoxOf(Target, _Number(Camera["model"].get("table_z")))
        if Box is None:
            return Jpeg, {"annotated": False, "why": "the target has no 3D point"}
        Image = cv2.imdecode(np.frombuffer(Jpeg, np.uint8), cv2.IMREAD_COLOR) if Jpeg else None
        if Image is None:
            return Jpeg, {"annotated": False, "why": "the frame is not a JPEG"}
        Height, Width = Image.shape[:2]
        Point = PointOf(Target) or (Box["centre"][0], Box["centre"][1], Box["centre"][2] + Box["size"][2] / 2)
        Pixels = ToPixels(np.vstack([Corners(Box), [Point]]), Camera, Width, Height)
        if Pixels is None:
            return Jpeg, {"annotated": False, "why": "the target is behind the camera"}
        BoxPx, PointPx = Pixels[:8], Pixels[8]
        if not (0 <= PointPx[0] < Width and 0 <= PointPx[1] < Height):
            return Jpeg, {"annotated": False, "why": "the target is outside the view"}
        # The policy server squashes the frame to 640 x 480 (SkillPolicyServer.Policy.Image): lines that stay 2 px there.
        Thick = max(2, round(Width / 320))
        Whole = lambda Pixel: (int(round(float(Pixel[0]))), int(round(float(Pixel[1]))))
        # The crosshair: a dot on the point and four ticks aimed at it from just outside the box, so the object inside
        # the box stays in view.
        Centre, Arm, Clear = Whole(PointPx), max(12, round(Width / 40)), 2 * Thick
        Low, High = BoxPx.min(axis=0), BoxPx.max(axis=0)
        Cross = []
        for Axis, Sign in ((0, -1), (0, 1), (1, -1), (1, 1)):
            Edge = (min(Low[Axis], PointPx[Axis]) - Clear) if Sign < 0 else (max(High[Axis], PointPx[Axis]) + Clear)
            Start, End = list(PointPx), list(PointPx)
            Start[Axis], End[Axis] = Edge, Edge + Sign * Arm
            Cross.append((Whole(Start), Whole(End)))
        for Colour, Extra in ((EdgeBgr, 2), (ColourBgr, 0)):
            for Start, End in BoxEdges:
                cv2.line(Image, Whole(BoxPx[Start]), Whole(BoxPx[End]), Colour, Thick + Extra, cv2.LINE_AA)
            for Start, End in Cross:
                cv2.line(Image, Start, End, Colour, Thick + Extra, cv2.LINE_AA)
            cv2.circle(Image, Centre, Thick + Extra // 2, Colour, -1, cv2.LINE_AA)
        Ok, Encoded = cv2.imencode(".jpg", Image, [cv2.IMWRITE_JPEG_QUALITY, JpegQuality])
        if not Ok:
            return Jpeg, {"annotated": False, "why": "the annotated frame could not be encoded"}
        return Encoded.tobytes(), {"annotated": True, "why": "", "point_px": [round(float(Value), 1) for Value in PointPx],
                                   "box_px": [[round(float(U), 1), round(float(V), 1)] for U, V in BoxPx], "box": Box}
    except Exception as Exc:  # the drawing must never stop a chunk: the raw frame goes
        return Jpeg, {"annotated": False, "why": f"could not draw the target ({type(Exc).__name__}: {Exc})"}


def TaskText(Words: str, Target: dict[str, Any] | None, Task: str, Outlined: bool) -> str:
    """The skill's words with the target's name, that it is outlined (when it was drawn), and where it is (the display
    frame, cm, when it has a 3D point): "Pick up the red candy wrapper (outlined in green) at X 10.6, Y 33.2, Z -2.0 cm."""
    Parts = [str((Target or {}).get("phrase") or Task)]
    if Outlined:
        Parts.append(f"(outlined in {ColourName})")
    Point = PointOf(Target)
    if Point is not None:
        X, Y, Z = (f"{round(Value, 1) + 0.0:.1f}" for Value in Point)   # + 0.0: never "-0.0"
        Parts.append(f"at X {X}, Y {Y}, Z {Z} cm")
    return Words.format(object=" ".join(Parts))


def Prepare(Words: str, Seen: Any) -> Sent:
    """What a policy call for this observation (SkillPolicy.Observation) is sent. Never raises."""
    Target = getattr(Seen, "Target", None)
    Jpeg, Drawn = Annotate(Seen.Jpeg, Target, getattr(Seen, "Camera", None))
    return Sent(Jpeg, TaskText(Words, Target, Seen.Task, bool(Drawn.get("annotated"))), bool(Drawn.get("annotated")),
                str(Drawn.get("why") or ""), Drawn.get("point_px"), Drawn.get("box_px"), Drawn.get("box"))


# --- what went, kept: the newest in memory (the app), every one on disk (the session record)

_Lock = threading.Lock()
_FileLock = threading.Lock()
_Latest: dict[str, Any] | None = None
_Count = 0


def Keep(Each: Sent, Skill: str, Arm: str, Chunk: int | None = None, Target: dict[str, Any] | None = None) -> None:
    """Remember what this policy call is sent, and store it in the day's recording. Never raises."""
    global _Latest, _Count
    try:
        Now = time.time()
        with _Lock:
            _Count += 1
            Seq = _Count
            _Latest = {"seq": Seq, "jpeg": Each.Jpeg, "task": Each.Text, "annotated": Each.Annotated, "why": Each.Why,
                       "skill": Skill, "arm": Arm, "chunk": Chunk, "time": round(Now, 3)}
        Directory = SessionLog.RecordingDirectory(Now) / Folder
        Directory.mkdir(parents=True, exist_ok=True)
        Millis = int(Now % 1 * 1000)
        Name = f"{time.strftime('%H%M%S', time.localtime(Now))}_{Millis:03d}_{Skill}_{Chunk if Chunk is not None else Seq}.jpg"
        (Directory / Name).write_bytes(Each.Jpeg or b"")
        # Stamped as SessionLog.Append stamps the recording's other lines; written here so the line and its image share
        # a folder whatever the clock does between them.
        Line = {"kind": "skill_sent", "skill": Skill, "arm": Arm, "chunk": Chunk, "task": Each.Text,
                "image_file": f"{Folder}/{Name}", "bytes": len(Each.Jpeg or b""), "annotated": Each.Annotated, "why": Each.Why,
                "colour": ColourName if Each.Annotated else None, "target": Target, "point_px": Each.PointPx,
                "box_px": Each.BoxPx, "box": Each.Box, "t": round(Now, 3),
                "time": time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(Now)) + f".{Millis:03d}Z"}
        with _FileLock, open(Directory / LinesName, "a", encoding="utf-8") as File:
            File.write(json.dumps(Line, default=str) + "\n")
    except Exception as Exc:  # the record must never stop a chunk
        print(f"[skills] could not keep what the policy was sent: {Exc}", flush=True)


def Latest() -> dict[str, Any] | None:
    """The newest call's {"seq", "jpeg", "task", "annotated", "why", "skill", "arm", "chunk", "time"}, or None."""
    with _Lock:
        return dict(_Latest) if _Latest else None


def Forget() -> None:
    """A new run starts with nothing shown (the count goes on, so the app never takes a new frame for an old one)."""
    global _Latest
    with _Lock:
        _Latest = None


def LatestInfo() -> dict[str, Any] | None:
    """Latest without the image: what the bridge's state carries (the app fetches the image by its seq)."""
    Newest = Latest()
    return {Key: Value for Key, Value in Newest.items() if Key != "jpeg"} if Newest else None
