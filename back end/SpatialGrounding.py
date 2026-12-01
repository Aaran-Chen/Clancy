"""The "Qwen + Spatial" framework's pointing stage (Settings > AI framework; the app's half is
src/lib/SpatialGrounding.ts): a pointing model names the task object's pixel and its grasp spot, and the aligned depth
lifts both to 3D, so the app can check the object locator's measurement against it or pick among its measurements.

Aaran, 2026-11-17: "a branch so that I can choose to either do like base Qwen framework or Qwen plus this current new
framework". With "Base Qwen" the app never calls this: nothing here runs and nothing the locator does changes.

  POST /spatial/point {"image": data URL, "depth_seq": int, "mirrored": bool, "phrase": the task's object as the user
                       said it, "label"?: the app's short name, "model"?: Ollama model (default DefaultModel)}
  -> {"ok": true, "model", "seq", "found": bool,
      "target": {"grid": [x, y], "confidence", "pixel": [u, v], "depth_cm", "camera_cm", "display_cm": {x, y, z} | null,
                 "lift_error": null | why} | null,
      "grasp":  the same, or null,
      "duration_ms"}
  or {"ok": false, "error_code": "bad_request" | "no_depth" | "model_failed" | "unreadable_reply", "error"}

The model replies in strict JSON on the same 0-1000 grid as the locator's boxes (object_locator.py), each point with
a confidence; anything else is "unreadable_reply" and the app falls back to Base. Points lift with the capture's own
pinned depth frame (OrbbecCamera.Depth(seq), the frame /locate measured) through DepthGeometry.PointAtPixel, and into
the AI's frame with the saved camera model only when it was fitted to this depth camera. Every call is kept in the
session record (captures/<day>/recording/spatial.jsonl: prompt, image, raw reply, result, the depth it lifted with),
which the training-data episodes take in (DatasetRecorder.LogNames).

What it never does: move anything, touch the measured scene, or stand in for a bridge check. It only reads; the app
uses the result to pick among the objects the locator measured, and every plan and motion still goes through the
bridge's own checks (reach, collision routes, motor protection) as in Base. SkillPolicy.py is the interface a future
learned skill (a VLA such as SmolVLA for "unscrew_cap") would sit behind, under the same rule.
"""

from __future__ import annotations

import math
import os
import time
import urllib.error
from typing import Any, Callable

import numpy as np

import DepthGeometry
import SessionLog
import object_locator

# The pointing model: the task's own vision model by default (the app sends it), this when none is sent. A pointer
# fine-tuned on Clancy's episodes (training/README.md) is selected in Settings > AI framework > Pointing model.
DefaultModel = os.environ.get("SO101_SPATIAL_MODEL", "qwen3.8:27b")
TimeoutS = 45.0
NumPredict = 256
PhraseMaxChars = object_locator.TASK_PHRASE_MAX_CHARS
ModelMaxChars = 200
LogName = "spatial.jsonl"
Grid = 1000.0


def Prompt(Phrase: str) -> str:
    """The pointing prompt: one object, two points, strict JSON, null allowed (a forced choice points at something)."""
    return "\n".join([
        "You point at things for a robot arm's workspace camera.",
        f"The user asked for: {Phrase}.",
        "Reply with ONLY one line of JSON, no prose, no code fences:",
        '{"target": {"point": [x, y], "confidence": c}, "grasp": {"point": [x, y], "confidence": c}}',
        '"target" is one point on the object the user asked for, near the middle of its visible top surface.',
        '"grasp" is where a two-finger gripper coming from above should close on that object.',
        "x,y are integers on a 0-1000 grid over the image: 0,0 is the top-left corner and 1000,1000 the bottom-right corner.",
        '"confidence" is how sure you are that it is the object the user asked for, from 0 to 1.',
        'The image may NOT contain it: then reply {"target": null, "grasp": null}. Never point at a different kind of '
        "object, the robot arm, its gripper or the basket instead.",
    ])


class ReplyError(ValueError):
    pass


def _ReadPoint(Value: Any, Name: str) -> dict[str, Any] | None:
    if Value is None:
        return None
    if not isinstance(Value, dict):
        raise ReplyError(f'"{Name}" is neither an object nor null')
    Point, Confidence = Value.get("point"), Value.get("confidence")
    if not (isinstance(Point, list) and len(Point) == 2 and all(isinstance(Item, (int, float)) and not isinstance(Item, bool) for Item in Point)):
        raise ReplyError(f'"{Name}.point" is not [x, y]')
    X, Y = float(Point[0]), float(Point[1])
    if not (math.isfinite(X) and math.isfinite(Y) and 0.0 <= X <= Grid and 0.0 <= Y <= Grid):
        raise ReplyError(f'"{Name}.point" is off the 0-1000 grid')
    if not (isinstance(Confidence, (int, float)) and not isinstance(Confidence, bool) and 0.0 <= float(Confidence) <= 1.0):
        raise ReplyError(f'"{Name}.confidence" is not a number from 0 to 1')
    return {"grid": [X, Y], "confidence": float(Confidence)}


def ParseReply(Content: str | None) -> dict[str, Any]:
    """The reply's two points ({"target", "grasp"}, each {"grid", "confidence"} or None); ReplyError when the reply is
    not that shape. A grasp spot without a target means nothing and is dropped."""
    Parsed = object_locator._extract_json_object(Content or "")
    if Parsed is None:
        raise ReplyError("no JSON object in the reply")
    if "target" not in Parsed:
        raise ReplyError('no "target" in the reply')
    Target = _ReadPoint(Parsed.get("target"), "target")
    Grasp = _ReadPoint(Parsed.get("grasp"), "grasp") if Target is not None else None
    return {"target": Target, "grasp": Grasp}


NearbyPx = 32


def Lift(Point: dict[str, Any], DepthMm: np.ndarray, Intrinsics: dict[str, Any], Mirrored: bool,
         CameraModel: dict[str, Any] | None) -> dict[str, Any]:
    """A grid point lifted with the depth: its capture pixel (at the depth image's size, which the colour view shares),
    the depth there, the camera point and, with a model fitted to this camera, the AI-frame point (cm)."""
    Height, Width = DepthMm.shape[:2]
    U, V = Point["grid"][0] / Grid * Width, Point["grid"][1] / Grid * Height
    Out = {**Point, "pixel": [round(U, 1), round(V, 1)], "depth_cm": None, "camera_cm": None, "display_cm": None, "lift_error": None}
    Measured = DepthGeometry.PointAtPixel(DepthMm, min(U, Width - 0.5), min(V, Height - 0.5), Intrinsics, Mirrored)
    if not Measured.get("ok"):
        # Shiny wrappers often return no depth at the exact pixel: take the nearest pixel within NearbyPx that has some.
        for Radius in range(4, NearbyPx + 1, 4):
            for Du, Dv in ((Radius, 0), (-Radius, 0), (0, Radius), (0, -Radius), (Radius, Radius), (-Radius, Radius), (Radius, -Radius), (-Radius, -Radius)):
                Nu, Nv = min(max(U + Du, 0.5), Width - 0.5), min(max(V + Dv, 0.5), Height - 0.5)
                Tried = DepthGeometry.PointAtPixel(DepthMm, Nu, Nv, Intrinsics, Mirrored)
                if Tried.get("ok"):
                    Measured, Out["nearby_px"] = Tried, [Du, Dv]
                    break
            if Measured.get("ok"):
                break
    if not Measured.get("ok"):
        Out["lift_error"] = Measured.get("error") or "no depth there"
        return Out
    Out["depth_cm"], Out["camera_cm"] = Measured["depth_cm"], [round(float(Value), 2) for Value in Measured["camera_cm"]]
    if DepthGeometry.ModelUsesDepthCamera(CameraModel, Intrinsics):
        X, Y, Z = DepthGeometry.CameraToDisplay(np.array(Measured["camera_cm"]), CameraModel)[0]
        Out["display_cm"] = {"x": round(float(X), 2), "y": round(float(Y), 2), "z": round(float(Z), 2)}
    else:
        Out["lift_error"] = "the saved calibration is not this depth camera's: no position in the AI's frame"
    return Out


def OllamaChat(Model: str, PromptText: str, Image: str) -> tuple[str, dict[str, Any]]:
    """One call through Ollama's native /api/chat, with the num_ctx, num_batch and keep_alive every caller shares
    (OllamaOptions.json: anything else reloads the model) and Ollama's JSON mode."""
    Response = object_locator._http_json(f"{object_locator.OLLAMA_BASE}/api/chat", {
        "model": Model, "stream": False, "think": False, "format": "json",
        "keep_alive": object_locator.OLLAMA_OPTIONS["keep_alive"],
        "options": {"num_ctx": object_locator.OLLAMA_OPTIONS["num_ctx"], "num_batch": object_locator.OLLAMA_OPTIONS["num_batch"],
                    "temperature": 0, "num_predict": NumPredict},
        "messages": object_locator._chat_messages(PromptText, Image),
    }, timeout=TimeoutS)
    Stats = {Key: Response.get(Key) for Key in ("done_reason", "prompt_eval_count", "eval_count")}
    if isinstance(Response.get("load_duration"), (int, float)):
        Stats["load_ms"] = round(Response["load_duration"] / 1e6)
    return Response["message"]["content"], Stats


def _Request(Payload: Any) -> dict[str, Any] | str:
    """The request's fields, or why it is not one."""
    if not isinstance(Payload, dict):
        return "Send one JSON object."
    Image, Seq = Payload.get("image"), Payload.get("depth_seq")
    if not isinstance(Image, str) or not Image.startswith("data:image/"):
        return '"image" must be a data-URL image.'
    if not isinstance(Seq, int) or isinstance(Seq, bool) or Seq <= 0:
        return '"depth_seq" must be the capture\'s depth frame (a positive integer).'
    Phrase = Payload.get("phrase")
    if not isinstance(Phrase, str) or not Phrase.strip() or len(Phrase) > PhraseMaxChars:
        return f'"phrase" must be the task\'s object, 1-{PhraseMaxChars} characters.'
    Label, Model = Payload.get("label"), Payload.get("model")
    if Label is not None and not isinstance(Label, str):
        return '"label" must be text.'
    if Model is not None and (not isinstance(Model, str) or len(Model) > ModelMaxChars or any(Char.isspace() for Char in Model.strip())):
        return '"model" must be an Ollama model name.'
    return {"image": Image, "seq": Seq, "mirrored": Payload.get("mirrored") is True, "phrase": Phrase.strip(),
            "label": (Label or "").strip() or None, "model": (Model or "").strip() or DefaultModel}


def Point(Payload: Any, Camera: Any, CameraModel: Callable[[], dict[str, Any] | None],
          Chat: Callable[[str, str, str], tuple[str, dict[str, Any]]] = OllamaChat, Log: bool = True) -> dict[str, Any]:
    """The /spatial/point request (see the module's notes). Chat is the model call (tests replace it)."""
    Request = _Request(Payload)
    if isinstance(Request, str):
        return {"ok": False, "error_code": "bad_request", "error": Request}
    Pin = Camera.Depth(Request["seq"])
    Intrinsics = Camera.Intrinsics()
    if Pin is None or Intrinsics is None:
        return {"ok": False, "error_code": "no_depth", "error": "No depth frame for that capture: the pointing stage needs the depth camera."}
    Started = time.time()
    PromptText = Prompt(Request["phrase"])
    Content, Stats, Parsed = None, {}, None
    try:
        Content, Stats = Chat(Request["model"], PromptText, Request["image"])
        Parsed = ParseReply(Content)
        Model = CameraModel()
        Result = {"ok": True, "model": Request["model"], "seq": Pin["seq"], "found": Parsed["target"] is not None,
                  **{Name: (Lift(Parsed[Name], Pin["depth_mm"], Intrinsics, Request["mirrored"], Model) if Parsed[Name] else None)
                     for Name in ("target", "grasp")}}
    except ReplyError as Exc:
        Result = {"ok": False, "error_code": "unreadable_reply", "error": f"The pointing model's reply was not the JSON asked for: {Exc}."}
    except (urllib.error.URLError, OSError, TimeoutError) as Exc:
        Result = {"ok": False, "error_code": "model_failed", "error": f"Ollama request failed: {Exc}"}
    except (KeyError, IndexError, TypeError) as Exc:
        Result = {"ok": False, "error_code": "model_failed", "error": f"Ollama returned an unreadable response ({type(Exc).__name__})."}
    Result["duration_ms"] = round((time.time() - Started) * 1000)
    if Log:
        Stored = SessionLog.StoreDepth(Pin["depth_mm"])
        SessionLog.Append(LogName, {"kind": "spatial_point", "model": Request["model"], "prompt": PromptText, "image": Request["image"],
                                    "reply": Content, "parsed": Parsed, "result": Result, "task_object": {"phrase": Request["phrase"], "label": Request["label"]},
                                    "depth_seq": Pin["seq"], "mirrored": Request["mirrored"], "intrinsics": Intrinsics, "endpoint": "/api/chat",
                                    **Stats, **(Stored or {})})
    return Result


def Install(App: Any, Camera: Any, CameraModel: Callable[[], dict[str, Any] | None]) -> None:
    """Add POST /spatial/point and GET /spatial/skills to the bridge (bridge_server.py, one line)."""
    from fastapi import APIRouter

    import SkillPolicy

    Router = APIRouter()

    @Router.post("/spatial/point")
    def SpatialPoint(Payload: dict[str, Any]) -> dict[str, Any]:
        return Point(Payload, Camera, CameraModel)

    @Router.get("/spatial/skills")
    def SpatialSkills() -> dict[str, Any]:
        return {"ok": True, "skills": SkillPolicy.Describe()}

    App.include_router(Router)
