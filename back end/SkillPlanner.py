"""System 2 of the "Qwen + Skills" framework (SkillRunner.py; Settings > AI framework, off by default): Qwen looks at the
camera frame once per subtask, splits the task, names the next skill and the arm, and points at the object to act on
(and, for a place, where), on the same 0-1000 grid as the Qwen + Spatial stage. The depth lifts each point to 3D
(SpatialGrounding.Lift). The tuned pointer (clancy-pointer:27b, training/README.md) is asked when Ollama has it, else
the task's own model.

Anything it is unsure of hands the task back to the Base Qwen loop with the reason: an unreadable reply, "planner"
(a step no skill covers), a target it is unsure of (confidence under ConfidenceFloor), a point with no depth. It never
moves anything: SkillRunner runs the skill it names, through the bridge's checks.
"""

from __future__ import annotations

import time
import urllib.error
from typing import Any, Callable

import SpatialGrounding
import object_locator

PointerModel = "clancy-pointer:27b"
DefaultModel = SpatialGrounding.DefaultModel
SkillNames = ("pick", "place", "push", "open_gripper", "close_gripper", "hand_over", "planner", "done")
NeedsTarget = ("pick", "push")
ConfidenceFloor = 0.5
NumPredict = 320
HistoryLines = 6


def Prompt(Task: str, History: list[str], Arms: list[str], Holding: dict[str, bool]) -> str:
    Done = "\n".join(f"- {Line}" for Line in History[-HistoryLines:]) or "- nothing yet"
    # Aaran 2026-11-20 ("qwen should have identified this"): a flat wrapper squeezes the jaws shut, so the sensor said
    # "holds nothing" while the image plainly showed it in the gripper. The sensor is a hint; the image decides.
    Held = ", ".join(f"the {Arm} arm's sensors say it {'holds something' if Holding.get(Arm) else 'may hold nothing'}" for Arm in Arms)
    return "\n".join([
        "You plan the next step for Clancy, a robot with " + (" and ".join(f"a {Arm} arm" for Arm in Arms)) + ", seen from its camera.",
        f"The user's task: {Task}",
        "Done so far:",
        Done,
        f"Now {Held}. LOOK at each gripper in the image first: a thin, soft object (a wrapper) can sit in closed jaws "
        "without the sensors noticing. If a gripper visibly holds something, the next step is \"place\" with that arm "
        "(the app drops it in the basket), not another pick.",
        "Choose the NEXT step only, as one of these skills:",
        '"pick": grasp the object and lift it; "place": put the held object down at a place; "push": push the object a short way;',
        '"open_gripper", "close_gripper"; "hand_over": pass the held object to the other arm;',
        '"planner": any other kind of step (the full planner does it); "done": the task is finished.',
        "Reply with ONLY one line of JSON, no prose, no code fences:",
        '{"skill": "pick", "arm": "right", "object": "red cup", "subtask": "pick up the red cup", '
        '"target": {"point": [x, y], "confidence": c}, "place": null}',
        '"target" is one point on the object to act on, near the middle of its visible top surface (null for open_gripper, '
        'close_gripper, done). "place" is the point on the surface where the object goes (place only, else null).',
        "x,y are integers on a 0-1000 grid over the image: 0,0 is the top-left corner and 1000,1000 the bottom-right corner.",
        '"confidence" is how sure you are, from 0 to 1. Never point at the robot itself.',
        "Use the arm nearer the object. If you cannot see the object, reply with skill \"planner\".",
    ])


class ReplyError(ValueError):
    pass


def ParseReply(Content: str | None, Arms: list[str]) -> dict[str, Any]:
    Parsed = object_locator._extract_json_object(Content or "")
    if Parsed is None:
        raise ReplyError("no JSON object in the reply")
    Skill = str(Parsed.get("skill", "")).strip().lower()
    if Skill not in SkillNames:
        raise ReplyError(f'unknown skill "{Skill}"')
    Arm = str(Parsed.get("arm") or (Arms[0] if Arms else "")).strip().lower()
    if Skill not in ("planner", "done") and Arm not in Arms:
        raise ReplyError(f'unknown arm "{Arm}"')
    Out = {"skill": Skill, "arm": Arm, "object": str(Parsed.get("object") or "").strip()[:80],
           "subtask": str(Parsed.get("subtask") or "").strip()[:160]}
    for Name in ("target", "place"):
        Out[Name] = SpatialGrounding._ReadPoint(Parsed.get(Name), Name) if Parsed.get(Name) is not None else None
    return Out


def ChooseModel(Default: str, Tags: Callable[[], list[str]] | None = None) -> str:
    """The tuned pointer when Ollama lists it, else Default."""
    try:
        Names = Tags() if Tags else [Model.get("name", "") for Model in
                                    object_locator._http_json(f"{object_locator.OLLAMA_BASE}/api/tags", timeout=2).get("models", [])]
    except (urllib.error.URLError, OSError, ValueError, AttributeError):
        return Default
    return PointerModel if any(Name == PointerModel or Name.startswith(PointerModel + "-") for Name in Names) else Default


def Decide(Task: str, Image: str, Pin: dict[str, Any] | None, Intrinsics: dict[str, Any] | None, Mirrored: bool,
           CameraModel: dict[str, Any] | None, History: list[str], Arms: list[str], Holding: dict[str, bool], Model: str,
           Chat: Callable[[str, str, str], tuple[str, dict[str, Any]]] = SpatialGrounding.OllamaChat) -> dict[str, Any]:
    """The next step: {"skill", "arm", "object", "subtask", "target", "place" (lifted points or None), "hand_back"
    (None, or why the Base loop must take over), "model", "reply", "duration_ms"}."""
    Started = time.time()
    Text = Prompt(Task, History, Arms, Holding)
    Out: dict[str, Any] = {"skill": "planner", "arm": "", "object": "", "subtask": "", "target": None, "place": None,
                           "hand_back": None, "model": Model, "reply": None, "prompt": Text}
    try:
        Content, Stats = Chat(Model, Text, Image)
        Out["reply"], Out["stats"] = Content, Stats
        Out.update(ParseReply(Content, Arms))
    except ReplyError as Exc:
        Out["hand_back"] = f"Qwen's plan was not the JSON asked for ({Exc})"
    except (urllib.error.URLError, OSError, TimeoutError, KeyError, IndexError, TypeError) as Exc:
        Out["hand_back"] = f"Qwen could not be asked ({type(Exc).__name__}: {Exc})"
    Out["duration_ms"] = round((time.time() - Started) * 1000)
    if Out["hand_back"]:
        return Out
    Skill = Out["skill"]
    if Skill == "planner":
        Out["hand_back"] = "Qwen chose the planner for this step"
        return Out
    if Skill == "done":
        return Out
    for Name in ("target", "place"):
        Point = Out[Name]
        if Point is None:
            continue
        if Point["confidence"] < ConfidenceFloor:
            Out["hand_back"] = f"Qwen is unsure of the {Name} (confidence {Point['confidence']:.2f})"
            return Out
        if Pin is None or Intrinsics is None:
            Out["hand_back"] = "no depth frame to place the point in 3D"
            return Out
        Out[Name] = {**SpatialGrounding.Lift(Point, Pin["depth_mm"], Intrinsics, Mirrored, CameraModel), "phrase": Out["object"]}
        if Out[Name].get("depth_cm") is None:
            Out["hand_back"] = f"no depth at the {Name} point ({Out[Name].get('lift_error')})"
            return Out
    if Skill in NeedsTarget and Out["target"] is None:
        Out["hand_back"] = f"Qwen gave no target to {Skill}"
    if Skill == "place" and Out["place"] is None:
        Out["hand_back"] = "Qwen gave no place to put it"
    return Out


def DataUrl(Jpeg: bytes) -> str:
    import base64
    return "data:image/jpeg;base64," + base64.b64encode(Jpeg).decode("ascii")
