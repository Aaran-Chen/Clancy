"""The bridge's side of the training-data recorder (DatasetRecorder.py): what it reads, and its routes.

Kept out of bridge_server.py so the bridge needs only three lines for it (Install, Start in the lifespan, Stop).

What it reads, from the sampler thread and never under a bridge lock (plain attribute reads, as fast as the state
the page gets): each arm's servos (present_raw, target_raw: the commanded goal, command_raw: what the velocity
follower drives toward, GraspHold, FeedbackOk), whether its torque is on, a route runs, hand guiding runs, a fault is
latched; and the depth camera's newest frame from its history (the JPEG it already encoded and the aligned depth).

Routes (behind the bridge's access rule, RemoteAccess, like every other):
  GET  /dataset/status     enabled, the episode being recorded, episodes and size on disk, drops, the last episode
                           with its automatic outcome
  POST /dataset/task       the page's task: {"state": "start" | "alive" | "end", "task_id", "task", "framework", "reason"}
  POST /dataset/event      one app event (App.tsx recordSessionEvent), {"type": ..., ...}
  POST /dataset/feedback   optional thumbs: {"episode_id"?, "rating": "up" | "down" | null, "note"?}
  POST /dataset/settings   {"enabled": true | false}

It runs only in the real bridge (python -m uvicorn bridge_server:app, as every launcher starts it), so the test
suites that run the bridge's lifespan never write into back end/datasets. SO101_DATASETS=0 turns it off there too,
SO101_DATASETS=1 on anywhere; SO101_DATASETS_ROOT puts the datasets elsewhere.
"""

from __future__ import annotations

import os
import sys
import time
from typing import Any, Callable

from fastapi import APIRouter

import DatasetRecorder


def ShouldRun() -> bool:
    Setting = os.environ.get("SO101_DATASETS")
    if Setting in ("0", "1"):
        return Setting == "1"
    Main = sys.modules.get("__main__")
    Spec = getattr(Main, "__spec__", None)
    return bool(Spec is not None and str(getattr(Spec, "name", "")).startswith("uvicorn"))


def ReadArms(Controllers: Callable[[], dict[str, Any]]) -> list[dict[str, Any]]:
    """Every arm as DatasetRecorder.ArmSample, from attributes alone (no lock is taken: a value may be one control
    frame old, which a 10 Hz record does not mind)."""
    Arms = []
    for Id, Arm in Controllers().items():
        Servos = getattr(Arm, "servos", None) or {}
        Rows = [Servos.get(Name) for Name in DatasetRecorder.Joints]
        Guide = getattr(Arm, "HandGuide", None)
        Arms.append(DatasetRecorder.ArmSample(
            str(Id),
            [getattr(Servo, "present_raw", None) for Servo in Rows],
            [getattr(Servo, "target_raw", None) for Servo in Rows],
            [getattr(Servo, "command_raw", None) for Servo in Rows],
            [bool(getattr(Servo, "GraspHold", False)) for Servo in Rows],
            [bool(getattr(Servo, "FeedbackOk", False)) for Servo in Rows],
            Torque=bool(getattr(Arm, "torque_enabled", False)),
            Route=getattr(Arm, "MotionRoute", None) is not None,
            HandGuide=Guide is not None and getattr(Guide, "Mode", "") == "guide",
            Connected=getattr(Arm, "bus", None) is not None,
            Fault=bool(getattr(Arm, "MotionFault", None) or getattr(Arm, "ProtectionTrip", None))))
    return Arms


def ReadCamera(Camera: Any, StaleS: float = 2.0) -> DatasetRecorder.CameraSample | None:
    """The camera's newest frame (OrbbecCamera.DepthCamera.History[-1]), None when it has none or it is stale."""
    History = getattr(Camera, "History", None)
    if not History:
        return None
    try:
        Last = History[-1]
    except IndexError:
        return None
    if time.time() - float(Last.Time) > StaleS:
        return None
    return DatasetRecorder.CameraSample(int(Last.Seq), float(Last.Time), Last.Jpeg, Last.DepthMm)


def ArmsContext(Controllers: Callable[[], dict[str, Any]]) -> list[dict[str, Any]]:
    """What episode.json keeps of each arm: its joints' servo ranges (for converting raw steps the way LeRobot does),
    which ones run inverted, and its Home."""
    Out = []
    for Id, Arm in Controllers().items():
        Servos = getattr(Arm, "servos", None) or {}
        Out.append({"id": str(Id), "label": str(getattr(Arm, "_Label", "") or Id),
                    "ranges": {Name: [getattr(Servos.get(Name), "range_min", None), getattr(Servos.get(Name), "range_max", None)]
                               for Name in DatasetRecorder.Joints},
                    "arc_inverted": {Name: bool(getattr(Servos.get(Name), "arc_inverted", False)) for Name in DatasetRecorder.Joints},
                    "home_raw": dict(getattr(Arm, "home_preset", {}) or {})})
    return Out


def Install(App: Any, Controllers: Callable[[], dict[str, Any]], Camera: Any,
            Extra: Callable[[], dict[str, Any]] = lambda: {}, Disk: Any = None) -> DatasetRecorder.DatasetRecorder:
    """Make the recorder for this bridge and add its routes to App. Start() it in the lifespan, when ShouldRun()."""

    def Context() -> dict[str, Any]:
        Out: dict[str, Any] = {"arms": ArmsContext(Controllers)}
        try:
            Out["intrinsics"] = Camera.Intrinsics()
            Out["camera_info"] = dict(getattr(Camera, "Info", {}) or {})
        except Exception as Exc:
            Out["camera_error"] = f"{type(Exc).__name__}: {Exc}"
        try:
            Out.update(Extra() or {})
        except Exception as Exc:
            Out["context_error"] = f"{type(Exc).__name__}: {Exc}"
        return Out

    Recorder = DatasetRecorder.DatasetRecorder(ReadArms=lambda: ReadArms(Controllers), ReadCamera=lambda: ReadCamera(Camera),
                                               Context=Context)
    Router = APIRouter()

    @Router.get("/dataset/status")
    def DatasetStatus() -> dict[str, Any]:
        Status = Recorder.Status()
        if Disk is not None:
            try:
                Status["disk"] = Disk.Status()
            except Exception:
                pass
        return Status

    @Router.post("/dataset/task")
    def DatasetTask(Payload: dict[str, Any]) -> dict[str, Any]:
        return Recorder.TaskSignal(Payload)

    @Router.post("/dataset/event")
    def DatasetEvent(Payload: dict[str, Any]) -> dict[str, Any]:
        return Recorder.Event(Payload)

    @Router.post("/dataset/feedback")
    def DatasetFeedback(Payload: dict[str, Any]) -> dict[str, Any]:
        return Recorder.Feedback(Payload)

    @Router.post("/dataset/settings")
    def DatasetSettings(Payload: dict[str, Any]) -> dict[str, Any]:
        if not isinstance(Payload.get("enabled"), bool):
            return {"ok": False, "error": 'Send {"enabled": true | false}.'}
        return Recorder.SetEnabled(Payload["enabled"])

    App.include_router(Router)
    return Recorder
