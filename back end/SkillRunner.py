"""THE "QWEN + SKILLS" FRAMEWORK'S RUNNER (Settings > AI framework, off by default; Aaran 2026-11-18: "another
architecture with Qwen that has much better spatial reasoning and a VLA model that can do simple tasks and interface
faster with the AI while still drawing on qwen intelligence").

Two systems:
- System 2, slow (SkillPlanner.py): Qwen looks at the frame once per subtask, names the next skill (pick, place, push,
  open or close the jaws, hand over, or "planner"), the arm, and points at the target, lifted to 3D by the depth.
- System 1, fast (SkillPolicy.VlaSkill): the learned policy runs that skill closed-loop, one action chunk per look
  (SkillPolicy.ExecuteActions of its 30 Hz actions, about 0.8 s), and Qwen is asked again only when the skill ends,
  stalls or fails. Which policy is the start command's "policy" (SkillPolicy.Policies: "smolvla", the default, for the
  framework "Clancy + SmolVLA"; "pi05" for "Clancy + π0.5"): it picks whose policy server proposes and whose sign-off
  counts, and nothing else. Every line below runs the same for both.

Every chunk is gated (SkillPolicy.CheckChunk: limits, steps, travel, the workspace box, confidence, unseen input), then
sent ONLY as the arm's own checked commands: SendJointMotion through the chunk's waypoints (PlanWaypointRoute
certifies each stage against the basket, the body, the floor and the other arm; motor protection, the route monitor
and the two-arm checks apply as to any move) at the skill speed cap, and move_servo for the jaws. A chunk that fails
any of it is dropped, the arm is held where it is, and the task goes back to the Base Qwen loop with the reason
(state "handed_back": the app runs Base). Stop, Hold, Coast, disconnect and the emergency stop bump the bridge's
preempt generation: the runner sees it at once (its next move is refused under the motor lock anyway) and ends.

Without Aaran's hardware sign-off for the running checkpoint (SkillPolicy.SignedOff) it runs dry: Qwen plans, the
policy proposes, the gate and the route certification run, and nothing is sent.

Split reach (SkillReach.py; the start command's "split_reach", on unless it says false, and "standoff_cm", 2 unless it
says otherwise, kept within 1 to 6): before a pick, place or push whose target System 2 placed in 3D, the bridge's own
IK takes the hand to a pre-pose a short standoff from where contact begins, and the policy's chunks start from there
(Reach). The pre-pose is planned by the bridge (PrePlanIk) and sent as the arm's ordinary tip move (the send_ik command,
as a page's own: the route planner, the limits, the basket, the body, the floor, the other arm, motor protection, the
throttle, Stop), and its tool point must lie in the skill workspace box. A pre-pose that is out of reach or refused by
any of it hands back to Base with the reason, nothing sent: it is never forced. The policy's first look is taken as the
reach settles when the reach ended as planned at the pre-pose (BlendReach), else after a short settle (Settle). A dry
run plans the pre-pose, shows it (the state's "reach") and sends nothing. With it off, or with no 3D target, a skill
runs as it did before. Each skill's phases (planning, reach, settle, looks, chunks) are timed and kept (Timed: the
state's "phases", Hooks.Record).

Queued messages (the app's lib/QueuedMessages.ts; Aaran 2026-11-22): what the user types while a run is under way comes
as {"action": "notes", "notes": [{"id", "text"}]}, the whole list still waiting (a removed one goes). The runner holds
it and tells System 2 at its next planning step, in the task's words, as the user's latest instructions; it tells
those again at every later step of the run. The state's "notes_told" says which ids the planner was told this run. A
note never moves anything: it only changes what Qwen reads.

What the app's skills card shows (Aaran 2026-11-22: more detail, live): beside the above the state carries "now" (the
bridge's clock, so a page on another device can tick the phase's elapsed time), "phase_at" and "step_at" (when the run's
current stage, its state and phase, began, and when the running skill began), "plan" (System 2's newest decision: the
skill, the object, the target's pixel, depth, 3D point and confidence, the pointer model and its time), "chunk_log"
(each of the run's policy chunks: its confidence, spread, out-of-distribution signs, inference time, waypoints and
whether it was certified, sent, cut, skipped or dropped, and why) and "live" (the running arm's tool point's distance to
the target and the pre-pose, and its jaws' opening). All of it is read only, and a page that does not know it ignores it.

The runner knows the arms only through Hooks, so its tests run it on fake-bus controllers and a stub policy.
"""
from __future__ import annotations

import threading
import re
import time
from contextlib import contextmanager
from dataclasses import dataclass, field
from typing import Any, Callable

import numpy as np

import SkillPolicy
import SkillReach
import SkillTargetView

Version = "skills-v1"
MaxSubtasks = 6
MaxChunks = 24            # per skill, before Qwen is asked again
StepGraceS = 5.0
PollS = 0.05
# How long a chunk waits for the arm to take a new motion: after a route ends, a joint that sagged off its hold point
# is re-armed (hold_rearm, a short stream back to it) and the bridge refuses a move until that ends. 2026-11-20 02:47
# "grab the tape measure": chunk 1's route ended 02:47:34.98, the elbow was re-armed 14 steps out at 02:47:35.05, and
# chunk 2, sent then, was refused ("Wait for this motion to finish") and the run handed back to Base.
ReadyWaitS = 4.0
# The demo's drop (Drop): the right arm's model frame for display X -8, Y 20, Z 0 (inside the basket tray; Aaran
# 2026-11-20 "y=20 and z=0"), tried this much higher in turn where the IK refuses it; open fraction; wait before Home.
DropSkills = ("place", "open_gripper", "drop")
DropModelCm = {"x": -5.3, "y": 20.0, "z": -4.73}
DropRiseCm = (0.0, 4.0, 8.0)
DropOpenFraction = 0.85
DropWaitS = 1.0
SkipChunksMax = 3
LockWristRoll = True
HeldFractionLow, HeldFractionHigh = 0.04, 0.45
StallRaw = 12             # a chunk moving no joint more than this is the policy standing still
StallChunks = 2
LiftCm = 3.0              # a pick is done once the jaws hold something and the tool point rose this far
PushChunks = 6
MaxTimings = 200
# Split reach (SkillReach.py). On unless a start says "split_reach": false (Settings > AI framework's toggle).
SplitReachDefault = True
# Queued messages (the module's note): at most this many wait, each at most this long (the app's limits too).
MaxNotes, MaxNoteChars = 8, 300


def WithNotes(Task: str, New: list[str], Earlier: list[str]) -> str:
    """The task's words for System 2 with the user's messages said during the run: New since the planner last read any,
    Earlier ones again (the app's QueuedMessagesBlock, in the planner's words)."""
    if not New and not Earlier:
        return Task
    Quote = lambda Text: '"' + " ".join(Text.split()).replace('"', "'") + '"'
    Lines = [Task]
    if New:
        Lines.append("The user said during the task (new since the last step, in order): " + ", then ".join(map(Quote, New)) + ".")
    if Earlier:
        Lines.append("Earlier in this task the user said: " + ", then ".join(map(Quote, Earlier)) + ".")
    Lines.append('These are the user\'s latest instructions: where they differ from the task, follow them. If they ask to stop, '
                 'reply with skill "done"; if they need the full planner, reply with skill "planner".')
    return "\n".join(Lines)
# The policy's first look is taken as the reach settles, the way each chunk's look follows the chunk before it, with no
# wait of its own (the benchmark's "blended": about 1 s a skill). Only when the reach ended as planned with the tool
# point within BlendNearCm of the pre-pose; else, or with this off, a settle first: until the arm would take a new
# motion (WaitReady) and SettleS more (the benchmark's 0.3 s). Either way the chunk is gated against where the arm
# stands when it is ready (CheckChunk) and its route planned from there, as every chunk's is.
BlendReach = True
BlendNearCm = 1.0
SettleS = 0.3
MaxPhases = 40            # skills' phase records kept in the status (the state carries the last 6)
MaxChunkLog = 40          # policy chunks kept in the status for the app (the state carries the last 12)
# The bridge's own words for a point its IK reaches at another wrist pitch (send_ik, PrePlanIk).
PitchHint = r"wrist (-?[\d.]+) deg reaches this point"


class Stopped(Exception):
    """The skill run ends here: Stop or a preempting command."""


class HandBack(Exception):
    """Control goes back to the Base Qwen loop (with why)."""


@dataclass
class Hooks:
    """What the runner needs of the bridge. Arms: {"right": controller, "left": controller} by mount (or why not).
    Needs: why skills may not run now ([] when they may). Frame: the newest camera frame {"seq", "jpeg", "time"} or None.
    Planner: System 2 (task, frame, history, arms, holding, model) -> SkillPlanner.Decide's dict. Generation: the bridge's
    preempt generation. Enter: run first in the runner's thread (the bridge's command context). SignOff: (may move, why
    not) for the default policy's running checkpoint; Skills: the default policy's skills.
    Policy: one policy's own state by name, {"needs": [why its server is not ready], "signed_off", "sign_off_why", ...
    whatever else the state should say of it (label, trained, note)}. None (a caller from before pi0.5): the default
    policy is Needs and SignOff as they are, and any other policy is not on this bridge. SkillSets: every other
    policy's skills by policy name. Needs covers what no policy changes (arms, camera, the bottle demo).
    ModelPoint: (arm, a display-frame point {"x", "y", "z"}: the frame System 2's depth put the target in) -> the point
    in that arm's own model frame, or why it cannot be placed there (a str: split reach is left out for that skill).
    None: DefaultModelPoint, right for the arm the camera calibration's frame belongs to. Record: one skill's phases
    when it ends (Timed), for the session record and the training-data episode; None: kept in the status only."""
    Arms: Callable[[], dict[str, Any] | str]
    Needs: Callable[[], list[str]]
    Frame: Callable[[], dict[str, Any] | None]
    Planner: Callable[..., dict[str, Any]]
    Generation: Callable[[], int]
    Enter: Callable[[int], None] = lambda Generation: None
    SignOff: Callable[[], tuple[bool, str]] = lambda: (False, "no sign-off")
    Skills: dict[str, Any] = field(default_factory=lambda: SkillPolicy.Skills)
    Workspace: Callable[[], dict[str, Any] | None] = SkillPolicy.LoadWorkspace
    Policy: Callable[[str], dict[str, Any]] | None = None
    SkillSets: dict[str, dict[str, Any]] = field(default_factory=dict)
    ModelPoint: Callable[[Any, dict[str, float]], dict[str, float] | str] | None = None
    Record: Callable[[dict[str, Any]], None] | None = None


def PointSummary(Point: dict[str, Any] | None) -> dict[str, Any] | None:
    """System 2's target or place point for the app: its pixel (and the 0-1000 grid point Qwen gave), confidence, the
    depth there and the 3D point in the display frame (cm), or why it could not be lifted."""
    if not isinstance(Point, dict):
        return None
    return {Key: Point.get(Key) for Key in ("pixel", "grid", "confidence", "depth_cm", "display_cm", "nearby_px", "lift_error")}


def PlanSummary(Decision: dict[str, Any], Ms: int) -> dict[str, Any]:
    """System 2's decision for one step as the app's skills card shows it (the state's "plan")."""
    return {"skill": Decision.get("skill") or "", "arm": Decision.get("arm") or "", "object": Decision.get("object") or "",
            "subtask": Decision.get("subtask") or "", "model": Decision.get("model") or "", "ms": Ms,
            "pointer_ms": Decision.get("duration_ms"), "hand_back": Decision.get("hand_back") or "",
            "target": PointSummary(Decision.get("target")), "place": PointSummary(Decision.get("place")), "at": round(time.time(), 3)}


def DefaultModelPoint(Arm: Any, Display: dict[str, float]) -> dict[str, float] | str:
    """A display-frame point (cm) in Arm's model frame, for the arm the display frame is fitted to (the primary arm): the
    display frame is the arm's model frame with x mirrored and the origin moved (BridgeController.WorkspaceOffset,
    ModelPointFromVisualPoint, whose "visual" x is the display's negated)."""
    Convert = getattr(Arm, "ModelPointFromVisualPoint", None)
    if not callable(Convert):
        return "this arm's frame is not known here"
    return Convert({"x": -float(Display["x"]), "y": float(Display["y"]), "z": float(Display["z"])})


@dataclass
class Status:
    State: str = "idle"          # idle, planning, running, dry_run, done, handed_back, stopped, failed
    # Where the running skill is: "" (none, or a scripted one), "reach" (split reach: the bridge's IK plans and makes
    # the reach), "settle" (the short wait after it), "policy" (the policy's chunks).
    Phase: str = ""
    SplitReach: bool = SplitReachDefault          # this run's split reach, its standoff (cm) and wrist preset
    StandoffCm: float = SkillReach.StandoffDefaultCm
    WristPreset: str = "auto"
    Reach: dict | None = None    # the run's newest pre-pose: where, how, whether it was planned and sent (Reach)
    Phases: list = field(default_factory=list)   # each ended skill's phases and times (Timed)
    Policy: str = ""             # which of SkillPolicy.Policies this run's System 1 is ("" before any run)
    Task: str = ""
    Skill: str = ""
    Arm: str = ""
    Subtask: str = ""
    Text: str = ""
    HandBack: str = ""
    Chunks: int = 0
    Moved: bool = False
    DryRun: bool = True
    Timings: list = field(default_factory=list)
    History: list = field(default_factory=list)
    StartedAt: float | None = None
    EndedAt: float | None = None
    # For the app's skills card (the module's note): when the current stage (state and phase) and the running skill began,
    # System 2's newest decision and each policy chunk of the run.
    PhaseAt: float | None = None
    StepAt: float | None = None
    Plan: dict | None = None
    ChunkLog: list = field(default_factory=list)


class Runner:
    def __init__(Self, Hooks_: Hooks):
        Self.Hooks = Hooks_
        Self.Carrying: set[str] = set()
        Self.Lock = threading.Lock()
        Self.Status = Status()
        Self.Thread: threading.Thread | None = None
        Self.Cancelled = threading.Event()
        Self.Generation = 0
        Self.Sent: list[tuple[str, str]] = []   # (arm, what) of every command sent this run (tests read it)
        Self.Now: dict[str, Any] | None = None   # the running skill's phase record (Timed)
        # How far below the tool point what an arm carries is taken to hang (cm), from the pick that took it (a place's
        # pre-pose stands that much higher).
        Self.CarriedDrop: dict[str, float] = {}
        # Queued messages (the module's note): those waiting for the planner, and those it was told this run.
        Self.Notes: list[dict[str, Any]] = []
        Self.NotesTold: list[dict[str, Any]] = []
        # The running skill's arm, and its target and pre-pose in that arm's model frame (cm), for the state's "live".
        Self.LiveArm: Any = None
        Self.LiveTarget: np.ndarray | None = None
        Self.LivePrePose: np.ndarray | None = None

    # --- the bridge's side

    def Busy(Self) -> bool:
        Thread = Self.Thread
        return Thread is not None and Thread.is_alive()

    def PolicyState(Self, Policy: str) -> dict[str, Any]:
        """One policy's own state: {"needs": [why its server is not ready], "signed_off", "sign_off_why", ...}."""
        if Self.Hooks.Policy is not None:
            Own = dict(Self.Hooks.Policy(Policy))
            return {**Own, "needs": list(Own.get("needs") or []), "signed_off": Own.get("signed_off") is True,
                    "sign_off_why": str(Own.get("sign_off_why") or "")}
        if Policy == SkillPolicy.DefaultPolicy:
            SignedOff, Why = Self.Hooks.SignOff()
            return {"needs": [], "signed_off": SignedOff is True, "sign_off_why": Why}
        Why = f"this bridge runs no {SkillPolicy.PolicyLabels.get(Policy, Policy)} policy"
        return {"needs": [Why], "signed_off": False, "sign_off_why": Why}

    def SkillsOf(Self, Policy: str) -> dict[str, Any]:
        """The skills Policy runs (the default policy's are Hooks.Skills); none for a policy this bridge has no set for."""
        return Self.Hooks.Skills if Policy == SkillPolicy.DefaultPolicy else Self.Hooks.SkillSets.get(Policy, {})

    def Live(Self) -> dict[str, Any] | None:
        """The running skill's arm now: its tool point's distance (cm) to the target and to the pre-pose (each None when
        not known), its jaws' opening (0 shut to 1 open) and whether they hold something. None when no skill is running
        or the arm cannot be read; it never fails the state."""
        Arm, Target, PrePose = Self.LiveArm, Self.LiveTarget, Self.LivePrePose
        if Arm is None:
            return None
        try:
            Tip = SkillPolicy.TipOf(Arm, {})
            Servo = Arm.servos["gripper"]
            Distance = lambda Point: None if Point is None else round(float(np.linalg.norm(Tip - Point)), 2)
            return {"arm": Self.Status.Arm, "to_target_cm": Distance(Target), "to_pre_pose_cm": Distance(PrePose),
                    "gripper": round(float(Arm._raw_to_track_fraction(Servo, Servo.present_raw)), 3),
                    "grasp_hold": bool(getattr(Servo, "GraspHold", False))}
        except Exception:
            return None

    def State(Self) -> dict[str, Any]:
        with Self.Lock:
            Now = Self.Status
            Out = {"version": Version, "state": Now.State, "policy": Now.Policy, "task": Now.Task, "skill": Now.Skill, "arm": Now.Arm,
                   "subtask": Now.Subtask, "text": Now.Text, "hand_back": Now.HandBack, "chunks": Now.Chunks,
                   "moved": Now.Moved, "dry_run": Now.DryRun, "busy": Self.Busy(), "history": list(Now.History[-8:]),
                   "timings": list(Now.Timings[-12:]), "started_at": Now.StartedAt, "ended_at": Now.EndedAt,
                   # Split reach: the running skill's phase ("reach", "settle", "policy" or ""), the run's setting, its
                   # newest pre-pose and each ended skill's phases and times.
                   "phase": Now.Phase, "split_reach": Now.SplitReach, "standoff_cm": Now.StandoffCm,
                   "wrist_preset": Now.WristPreset, "reach": None if Now.Reach is None else dict(Now.Reach),
                   "phases": [dict(Each) for Each in Now.Phases[-6:]],
                   # Queued messages: the ids the planner was told this run, and how many still wait.
                   "notes_told": [Each["id"] for Each in Self.NotesTold], "notes_waiting": len(Self.Notes),
                   # The app's skills card (the module's note).
                   "now": round(time.time(), 3), "phase_at": Now.PhaseAt, "step_at": Now.StepAt,
                   "plan": None if Now.Plan is None else dict(Now.Plan),
                   "chunk_log": [dict(Each) for Each in Now.ChunkLog[-12:]]}
        Out["live"] = Self.Live() if Out["busy"] else None
        # "needs", "signed_off" and "sign_off_why" are the default policy's, as before pi0.5 (a page from then reads
        # them); "common_needs" is what no policy changes, and "policies" says each policy's own.
        try:
            Common = list(Self.Hooks.Needs())
            Each = {Policy: Self.PolicyState(Policy) for Policy in SkillPolicy.Policies}
            Default = Each[SkillPolicy.DefaultPolicy]
            Out["common_needs"], Out["policies"] = Common, Each
            Out["needs"] = Common + Default["needs"]
            Out["signed_off"], Out["sign_off_why"] = Default["signed_off"], Default["sign_off_why"]
        except Exception as Exc:  # the state must never fail on the runner's account
            Out["needs"], Out["signed_off"], Out["sign_off_why"] = [f"the skill checks failed: {Exc}"], False, str(Exc)
            Out["common_needs"], Out["policies"] = list(Out["needs"]), {}
        return Out

    def Command(Self, Message: dict[str, Any]) -> tuple[bool, str]:
        """{"type": "skill", "action": "start", "task": words, "model"?: Ollama model, "policy"?: "smolvla" | "pi05",
        "split_reach"?: bool, "standoff_cm"?: number, "wrist_preset"?: "auto" | "horizontal" | "angled" | "above"} or
        {"action": "stop"}. No policy named: SmolVLA, as before pi0.5. A policy this bridge does not know is refused.
        Split reach is on unless "split_reach" is false, its standoff 2 cm unless "standoff_cm" says otherwise (kept
        within 1 to 6), and a pick's pre-pose tries the wrist preset named (the app's, else Auto)."""
        Action = str(Message.get("action", ""))
        if Action == "stop":
            Self.Cancel("Stop pressed")
            return True, "Skill run stopped"
        if Action == "notes":
            return Self.TakeNotes(Message.get("notes"))
        if Action != "start":
            return False, f"Unknown skill step {Action!r} (start, stop or notes): nothing done"
        Task = str(Message.get("task") or "").strip()
        if not Task or len(Task) > 300:
            return False, "A skill run needs the task's words (1-300 characters): nothing done"
        Policy = SkillPolicy.NormalizePolicy(Message.get("policy"))
        if Policy is None:
            return False, f"Unknown skill policy {Message.get('policy')!r} ({' or '.join(SkillPolicy.Policies)}): nothing done"
        Split = Message.get("split_reach")
        if Split is not None and not isinstance(Split, bool):
            return False, f"split_reach is true or false, not {Split!r}: nothing done"
        Split = SplitReachDefault if Split is None else Split
        if Self.Busy():
            return False, f"A skill run is already {Self.Status.State}: wait for it, or press Stop"
        Own = Self.PolicyState(Policy)
        Needs = list(Self.Hooks.Needs()) + Own["needs"]
        if Needs:
            return False, "Skills cannot run yet: " + "; ".join(Needs) + ". Nothing moved."
        Model = str(Message.get("model") or "").strip()
        Self.Cancelled.clear()
        Self.Sent = []
        Self.Now = None
        Self.LiveArm = Self.LiveTarget = Self.LivePrePose = None
        with Self.Lock:
            Self.Notes, Self.NotesTold = [], []
        Self.Generation = Self.Hooks.Generation()
        SignedOff, Why = Own["signed_off"], Own["sign_off_why"]
        Dry = (not SignedOff) or Message.get("dry_run") is True
        with Self.Lock:
            Self.Status = Status(State="planning", Policy=Policy, Task=Task, Text="Qwen is choosing the first skill", StartedAt=time.time(),
                                 PhaseAt=time.time(),
                                 DryRun=Dry, SplitReach=Split, StandoffCm=SkillReach.ClampStandoff(Message.get("standoff_cm")),
                                 WristPreset=SkillReach.NormalizePreset(Message.get("wrist_preset")))
        Self.Thread = threading.Thread(target=Self.Run, args=(Task, Model, Self.Generation, Dry, Policy), name="skill-run", daemon=True)
        Self.Thread.start()
        Label = SkillPolicy.PolicyLabels.get(Policy, Policy)
        return True, (f"Skill run started on {Label} (dry: " + (Why or "asked for a dry run") + ")") if Dry else f"Skill run started on {Label}"

    def TakeNotes(Self, Raw: Any) -> tuple[bool, str]:
        """{"action": "notes", "notes": [{"id": n, "text": words}]}: the user's messages still waiting, the whole list (one
        the planner was already told is not told twice). Only while a run is under way; never moves anything."""
        if not Self.Busy():
            return False, "No skill run is under way to take the message: nothing done"
        if not isinstance(Raw, list) or len(Raw) > MaxNotes:
            return False, f"notes is a list of at most {MaxNotes} messages: nothing done"
        Notes = []
        for Each in Raw:
            Id, Text = (Each.get("id"), str(Each.get("text") or "").strip()) if isinstance(Each, dict) else (None, "")
            if not isinstance(Id, int) or isinstance(Id, bool) or not Text or len(Text) > MaxNoteChars:
                return False, f"each note is {{id: a whole number, text: 1-{MaxNoteChars} characters}}: nothing done"
            Notes.append({"id": Id, "text": Text})
        with Self.Lock:
            Told = {Each["id"] for Each in Self.NotesTold}
            Self.Notes = [Each for Each in Notes if Each["id"] not in Told]
            Waiting = len(Self.Notes)
        return True, f"{Waiting} message{'' if Waiting == 1 else 's'} wait{'s' if Waiting == 1 else ''} for the skill planner"

    def PlannerTask(Self, Task: str) -> str:
        """Task for System 2 with the user's messages: those waiting are told now (and count as told), the earlier ones again."""
        with Self.Lock:
            New, Self.Notes = Self.Notes, []
            Earlier = [Each["text"] for Each in Self.NotesTold]
            Self.NotesTold = Self.NotesTold + New
        return WithNotes(Task, [Each["text"] for Each in New], Earlier)

    def Cancel(Self, Why: str) -> None:
        if Self.Busy():
            Self.Cancelled.set()
            Self.Say(Text=f"Stopping: {Why}")

    # --- running

    def Say(Self, **Changes) -> None:
        with Self.Lock:
            if any(Key in ("State", "Phase") and getattr(Self.Status, Key) != Value for Key, Value in Changes.items()):
                Self.Status.PhaseAt = time.time()
            for Key, Value in Changes.items():
                setattr(Self.Status, Key, Value)

    def LogChunk(Self, Entry: dict[str, Any], **Changes) -> None:
        """One policy chunk's record for the app (the state's "chunk_log"): added the first time, then updated in place."""
        with Self.Lock:
            Entry.update(Changes)
            if not any(Each is Entry for Each in Self.Status.ChunkLog):
                Self.Status.ChunkLog.append(Entry)
                del Self.Status.ChunkLog[:-MaxChunkLog]

    def Time(Self, **Entry) -> None:
        with Self.Lock:
            Self.Status.Timings.append({"at": round(time.time(), 3), **Entry})
            del Self.Status.Timings[:-MaxTimings]

    def Check(Self) -> None:
        if Self.Cancelled.is_set():
            raise Stopped("stopped")
        if Self.Hooks.Generation() != Self.Generation:
            raise Stopped("Stop, Hold, Coast, a disconnect or the emergency stop was pressed")

    # --- each skill's phases, timed

    @contextmanager
    def Timed(Self, Skill: str, Decision: dict[str, Any], Dry: bool):
        """One skill of a run, timed: the record its steps add to (Self.Now), kept however the skill ends (Keep). Times
        are milliseconds. plan_ms: the bridge planning the pre-pose (every try). reach_ms: the reach, from its send to
        its route's end. settle_ms: the wait after it (0 when blended). handoff_ms: from the reach's end to the first
        chunk's route starting. looks, look_ms, gate_ms: the policy's proposals and the gate. chunks, chunk_ms: the
        chunks sent, each from its send to its route's end. jaws_ms: the jaws' own moves. policy_ms: the whole policy
        phase. "ended": ended, handed_back, stopped or failed."""
        Started = time.monotonic()
        Now = Self.Now = {"task": Self.Status.Task, "policy": Self.Status.Policy, "skill": Skill, "arm": Decision.get("arm") or "",
                          "object": Decision.get("object") or "", "dry_run": Dry, "split_reach": False,
                          "standoff_cm": Self.Status.StandoffCm, "reach": None, "plan_ms": 0, "reach_ms": None, "settle_ms": 0,
                          "blended": None, "handoff_ms": None, "looks": 0, "look_ms": 0, "gate_ms": 0, "chunks": 0, "chunk_ms": 0,
                          "jaws_ms": 0, "policy_ms": None, "outcome": "", "ended": "ended"}
        Self.Say(Reach=None, Phase="", StepAt=time.time())   # the pre-pose the state shows is the running skill's, or the last one's once it ended
        Self.LiveTarget = Self.LivePrePose = None
        try:
            yield Now
        except Stopped as Why:
            Now.update(ended="stopped", outcome=str(Why))
            raise
        except HandBack as Why:
            Now.update(ended="handed_back", outcome=str(Why))
            raise
        except Exception as Exc:
            Now.update(ended="failed", outcome=str(Exc))
            raise
        finally:
            Ended = time.monotonic()
            if Now.get("_policy_started") is not None:
                Now["policy_ms"] = round((Ended - Now["_policy_started"]) * 1000)
            Now["total_ms"] = round((Ended - Started) * 1000)
            Self.Now = None
            Self.Keep({Key: Value for Key, Value in Now.items() if not Key.startswith("_")})

    def Keep(Self, Entry: dict[str, Any]) -> None:
        """An ended skill's phases: in the status (the state's "phases") and the bridge's records (Hooks.Record)."""
        with Self.Lock:
            if Self.Status.Phase:
                Self.Status.PhaseAt = time.time()
            Self.Status.Phase = ""
            Self.Status.Phases.append(Entry)
            del Self.Status.Phases[:-MaxPhases]
        if Self.Hooks.Record is not None:
            try:
                Self.Hooks.Record(dict(Entry))
            except Exception as Exc:  # the record must never stop a run
                print(f"[skills] could not record the skill's phases: {Exc}", flush=True)

    def Add(Self, Key: str, Amount: float) -> None:
        if Self.Now is not None:
            Self.Now[Key] = (Self.Now.get(Key) or 0) + Amount

    def Set(Self, **Values) -> None:
        if Self.Now is not None:
            Self.Now.update(Values)

    def Run(Self, Task: str, Model: str, Generation: int, Dry: bool, Policy: str = SkillPolicy.DefaultPolicy) -> None:
        Self.Hooks.Enter(Generation)
        Arms: dict[str, Any] | str | None = None
        Skills = Self.SkillsOf(Policy)
        try:
            Arms = Self.Hooks.Arms()
            if isinstance(Arms, str):
                raise HandBack(Arms)
            History: list[str] = []
            for _ in range(MaxSubtasks):
                Self.Check()
                Frame = Self.Hooks.Frame()
                if Frame is None:
                    raise HandBack("no camera frame")
                Self.Say(State="planning", Skill="", Text="Qwen is choosing the next skill")
                Holding = {Name: Holds(Arm) or Name in Self.Carrying for Name, Arm in Arms.items()}
                Started = time.monotonic()
                Decision = Self.Hooks.Planner(Self.PlannerTask(Task), Frame, History, list(Arms), Holding, Model)
                Planned = round((time.monotonic() - Started) * 1000)
                Self.Time(stage="system2", ms=Planned, model=Decision.get("model"), skill=Decision.get("skill"))
                Self.Say(Plan=PlanSummary(Decision, Planned))
                Self.LiveArm = Arms.get(Decision.get("arm")) if Decision.get("arm") else None
                Self.Check()
                if Decision.get("hand_back"):
                    raise HandBack(Decision["hand_back"])
                if Decision["skill"] == "done":
                    Self.Say(State="done", Skill="", Text=f"Done: {Task}", EndedAt=time.time())
                    return
                if Decision["skill"] in DropSkills and Holding.get(Decision["arm"]) and not Dry:
                    Self.Say(State="running", Skill="drop", Arm=Decision["arm"], Subtask="drop it in the basket",
                             Text=f"Drop: {Decision.get('object') or 'it'} into the basket")
                    with Self.Timed("drop", Decision, Dry) as Kept:
                        Outcome = Kept["outcome"] = Self.Drop(Arms[Decision["arm"]])
                    Line = f"drop ({Decision['arm']} arm) {Decision.get('object') or ''}: {Outcome}".replace("  ", " ")
                    History.append(Line)
                    with Self.Lock:
                        Self.Status.History.append(Line)
                    continue
                Skill = Skills.get(Decision["skill"])
                if Skill is None:
                    raise HandBack(f"no {Decision['skill']} skill: the planner does it")
                Ready, Why = Skill.Ready()
                if not Ready:
                    raise HandBack(f"the {Decision['skill']} skill is not ready ({Why})")
                Self.Say(State="running", Skill=Decision["skill"], Arm=Decision["arm"], Subtask=Decision.get("subtask", ""),
                         Text=f"{Decision['skill'].replace('_', ' ').capitalize()}: {Decision.get('subtask') or Decision.get('object')}")
                with Self.Timed(Decision["skill"], Decision, Dry) as Kept:
                    Outcome = Kept["outcome"] = Self.RunSkill(Skill, Arms[Decision["arm"]], Decision, Task, Dry, Frame)
                Line = f"{Decision['skill']} ({Decision['arm']} arm) {Decision.get('object') or ''}: {Outcome}".replace("  ", " ")
                History.append(Line)
                with Self.Lock:
                    Self.Status.History.append(Line)
                if Dry:
                    Self.Say(State="dry_run", EndedAt=time.time(),
                             Text=f"Dry run (nothing sent): {Line}. Sign off in Settings > AI framework to let skills move the arm")
                    return
            raise HandBack(f"the task did not finish in {MaxSubtasks} skills")
        except Stopped as Why:
            Self.Halt(Arms, f"Skill run stopped: {Why}")
            Self.Say(State="stopped", Text=f"Skill run stopped: {Why}", EndedAt=time.time())
        except HandBack as Why:
            Self.Halt(Arms, f"Skill run handed back: {Why}")
            Self.Say(State="handed_back", HandBack=str(Why), Text=f"Back to Base Clancy: {Why}", EndedAt=time.time())
        except Exception as Exc:  # a bug must still leave the arms held, and hand back
            Self.Halt(Arms, f"Skill run stopped on an error: {Exc}")
            Self.Say(State="failed", HandBack=f"an error in the skill runner: {Exc}", Text=f"Skill run stopped on an error: {Exc}",
                     EndedAt=time.time())

    def Halt(Self, Arms, Why: str) -> None:
        """Every arm held where it is (StopMotion), unless a preempting command already stopped it."""
        if not isinstance(Arms, dict):
            return
        for Arm in Arms.values():
            try:
                if Arm.arm_connected and Arm.torque_enabled and Arm.MotionInProgress():
                    Arm.StopMotion(Why)
            except Exception as Exc:
                print(f"[skills] could not hold the {Arm.Label()}: {Exc}", flush=True)

    # --- one skill

    def Observe(Self, Task: str, Decision: dict[str, Any], Arms: dict[str, Any]) -> SkillPolicy.Observation:
        Frame = Self.Hooks.Frame()
        if Frame is None:
            raise HandBack("no camera frame")
        State = {Name: {Joint: int(Servo.present_raw) for Joint, Servo in Arm.servos.items()} for Name, Arm in Arms.items()}
        Target = dict(Decision["target"] or {}) if Decision.get("target") else {"phrase": Decision.get("object") or Task}
        Target.setdefault("phrase", Decision.get("object") or Task)
        if Decision["skill"] == "place" and Decision.get("place"):
            # A place is shown where the object goes (SkillTargetView outlines the target), not where it was picked up.
            Target = {**Decision["place"], "phrase": Decision.get("subtask") or "where it goes"}
        return SkillPolicy.Observation(None, None, State, Task, time.time(), Jpeg=Frame["jpeg"], Target=Target,
                                       FrameTime=Frame.get("time"), Camera=Frame.get("camera"), Chunk=Self.Status.Chunks + 1)

    def RunSkill(Self, Skill: Any, Arm: Any, Decision: dict[str, Any], Task: str, Dry: bool, Frame: dict[str, Any] | None = None) -> str:
        """One skill. Frame: the camera frame System 2 planned it on (its calibration says where the desk is)."""
        if getattr(Skill, "Kind", "") == "scripted":
            return Self.RunGripper(Skill, Arm, Dry)
        Arms = Self.Hooks.Arms()
        Skill.Arm, Skill.ArmName = Arm, Decision["arm"]
        Workspace = Self.Hooks.Workspace()
        # Split reach: the bridge's IK does the reach to the pre-pose first (None: off, or no 3D target, and the policy
        # does the whole motion as before). Refused, it hands back from in there, nothing sent.
        Reached = Self.Reach(Skill, Arm, Decision, Dry, Workspace, Frame) if Self.Status.SplitReach else None
        Self.Say(Phase="policy")
        Self.Set(_policy_started=time.monotonic())
        Still, StartTip, Closed = 0, SkillPolicy.TipOf(Arm, {}), False
        Skipped = 0
        for Chunk in range(MaxChunks):
            Self.Check()
            Seen = Self.Observe(Task, Decision, Arms if isinstance(Arms, dict) else {Decision["arm"]: Arm})
            Started = time.monotonic()
            Proposal = Skill.Propose(Seen)
            Proposed = time.monotonic()
            # Demo band-aid (Aaran 2026-11-20 06:47: "chunk 1 of pick dropped: goal 0: wrist_roll jumps 281 steps (at most
            # 228)"): the wrist roll stays where it is through a skill (flat wrappers need no roll; Base does the same).
            if LockWristRoll and "wrist_roll" in Arm.servos:
                Roll = int(Arm.servos["wrist_roll"].present_raw)
                for Goal in Proposal.Goals:
                    if "wrist_roll" in Goal:
                        Goal["wrist_roll"] = Roll
            Problems = SkillPolicy.CheckChunk(Proposal, Arm, Workspace)
            Gated = time.monotonic()
            Extra = Proposal.Extra or {}
            Logged: dict[str, Any] = {}
            Self.LogChunk(Logged, skill=Skill.Name, n=Chunk + 1, confidence=Proposal.Confidence, spread=Extra.get("spread"),
                          ood=Extra.get("ood"), infer_ms=Extra.get("infer_ms"), propose_ms=round((Proposed - Started) * 1000),
                          gate_ms=round((Gated - Proposed) * 1000), goals=len(Proposal.Goals), waypoints=None,
                          checkpoint_sha=Extra.get("checkpoint_sha"), outcome="proposed", why="", jaws="", at=round(time.time(), 3))
            Self.Time(stage="system1", chunk=Chunk, propose_ms=round((Proposed - Started) * 1000),
                      infer_ms=Proposal.Extra.get("infer_ms"), gate_ms=round((Gated - Proposed) * 1000),
                      confidence=Proposal.Confidence, goals=len(Proposal.Goals))
            Self.Add("looks", 1)
            Self.Add("look_ms", round((Proposed - Started) * 1000))
            Self.Add("gate_ms", round((Gated - Proposed) * 1000))
            Self.Check()
            # Demo band-aid (Aaran 2026-11-20 06:49:26 "goal 14: the tool point's z -3.6 cm is outside the skill workspace"):
            # a chunk that leaves the workspace at a later goal runs up to the goal before it, checked again.
            First = min((int(M.group(1)) for M in (re.match(r"goal (\d+): the tool point", P) for P in Problems) if M), default=None)
            if Problems and First and all("outside the skill workspace" in P for P in Problems):
                Proposal.Goals = Proposal.Goals[:First]
                Problems = SkillPolicy.CheckChunk(Proposal, Arm, Workspace)
                Self.LogChunk(Logged, cut_at=First, why=f"cut before goal {First} (left the workspace)")
                print(f"[skills] chunk {Chunk + 1} cut before goal {First} (left the workspace)", flush=True)
            if Problems and First == 0 and all("outside the skill workspace" in P for P in Problems) and Skipped + 1 < SkipChunksMax:
                # Demo band-aid (07:27:17 "goal 0: the tool point's z -4.9 cm is outside"): nothing to run before it;
                # skip the chunk, nothing sent, and the policy proposes again (3 in a row hand back).
                Skipped += 1
                print(f"[skills] chunk {Chunk + 1} starts outside the workspace; skipped ({Skipped})", flush=True)
                Self.LogChunk(Logged, outcome="skipped", why=Problems[0])
                continue
            if Problems:
                Self.LogChunk(Logged, outcome="dropped", why="; ".join(Problems[:3]))
                raise HandBack(f"chunk {Chunk + 1} of {Skill.Name} dropped: " + "; ".join(Problems[:3]))
            ArmGoals = Thin([{Joint: Goal[Joint] for Joint in SkillPolicy.ArmJoints if Joint in Goal} for Goal in Proposal.Goals], Arm)
            Self.LogChunk(Logged, waypoints=len(ArmGoals))
            if Dry:
                try:
                    Self.Certify(Arm, ArmGoals)
                except HandBack as Why:
                    Self.LogChunk(Logged, outcome="refused", why=str(Why))
                    raise
                Self.LogChunk(Logged, outcome="certified")
                Self.Say(Chunks=Chunk + 1)
                # The pre-pose was planned and not sent, so the chunk is the policy's from where the arm stands.
                Planned = (f"pre-pose planned ({Reached['words']}, wrist {Reached['wrist_pitch']:.0f} deg, {Reached['stages']} route stages; "
                           "not sent), ") if Reached else ""
                return f"dry run: {Planned}chunk 1 certified ({len(ArmGoals)} waypoints, confidence {Proposal.Confidence})"
            # Demo band-aid (Aaran 2026-11-20): a chunk the bridge refuses on a "could contact" estimate (06:25:45 the
            # moving jaw near the basket) is skipped, nothing sent, and the policy proposes again; 3 in a row hand back.
            try:
                Moved = Self.Move(Arm, f"{Skill.Name} chunk {Chunk + 1}", ArmGoals)
                Skipped = 0
                Self.LogChunk(Logged, outcome="sent" if Moved > 2 else "held", why="" if Moved > 2 else "under 2 steps from where the arm is: nothing to send")
            except HandBack as Why:
                Skipped += 1
                Contact = "could contact" in str(Why) and Skipped < SkipChunksMax
                Self.LogChunk(Logged, outcome="skipped" if Contact else "refused", why=str(Why))
                if not Contact:
                    raise
                print(f"[skills] {Why}; skipped, the policy proposes again ({Skipped})", flush=True)
                continue
            Gripper = Proposal.Goals[-1].get("gripper")
            Sending = time.monotonic()
            Jaws = Self.MoveJaws(Arm, Skill.Name, Gripper) if Gripper is not None else ""
            if Jaws:
                Self.Add("jaws_ms", round((time.monotonic() - Sending) * 1000))
                Self.LogChunk(Logged, jaws=Jaws)
            Self.Say(Chunks=Self.Status.Chunks + 1, Moved=True)
            Closed = Closed or Jaws == "closed"
            Still = Still + 1 if Moved <= StallRaw and not Jaws else 0
            if Still >= StallChunks:
                return f"the policy stood still after {Chunk + 1} chunks"
            Rose = float(SkillPolicy.TipOf(Arm, {})[2] - StartTip[2])
            # A flat wrapper squeezes the jaws nearly shut (06:52: 1.4% open, read as "on nothing" while it held the
            # wrapper): a pick whose jaws closed and lifted counts as carrying it until the drop.
            if Skill.Name == "pick" and (Holds(Arm) or Closed) and Rose >= LiftCm:
                Self.Carrying.add(Decision["arm"])
                # What it carries hangs at most its own height below the tool point (a place's pre-pose counts it).
                Height = HeightOf(Decision.get("target"), Frame)
                Self.CarriedDrop[Decision["arm"]] = (SkillReach.HeldDropCm if Height is None
                                                     else min(SkillReach.HeldDropMaxCm, max(1.0, Height)))
                return f"holding it, lifted {Rose:.1f} cm"
            if Skill.Name == "place" and Jaws == "opened":
                return "let go of it"
            if Skill.Name == "push" and Chunk + 1 >= PushChunks:
                return f"pushed for {Chunk + 1} chunks"
        return f"not finished after {MaxChunks} chunks"

    # --- split reach

    def Reach(Self, Skill: Any, Arm: Any, Decision: dict[str, Any], Dry: bool, Workspace: dict[str, Any] | None,
              Frame: dict[str, Any] | None) -> dict[str, Any] | None:
        """Split reach for one skill (SkillReach.py): the pre-pose from System 2's 3D target, planned by the bridge
        (PrePlanIk: its IK and route planner, nothing sent), then, signed off, sent as the arm's own tip move (the send_ik
        command, every gate a page's own move has) and waited for, with the jaws as the skill wants them (a pick: opened
        on the way; a push: shut first, their own checked move). Returns the pre-pose's record (the state's "reach"), or
        None when there is no 3D target to reach for (the policy then does the whole motion, as before). A pre-pose
        outside the skill workspace, out of reach or refused by the bridge at every wrist pitch tried raises HandBack
        with the bridge's reason, nothing sent for it."""
        Name = Skill.Name
        if Name not in SkillReach.Skills:
            return None
        Display = SkillTargetView.PointOf(Decision.get("place") if Name == "place" else Decision.get("target"))
        if Display is None:
            Self.Set(reach={"skipped": "no 3D target"})
            return None
        try:
            Model = (Self.Hooks.ModelPoint or DefaultModelPoint)(Arm, dict(zip("xyz", Display)))
        except Exception as Exc:
            Model = f"the target could not be placed in the arm's frame ({Exc})"
        if isinstance(Model, str):
            Self.Set(reach={"skipped": Model})
            return None
        Target = np.array([float(Model[Axis]) for Axis in "xyz"])
        Self.LiveTarget = Target
        Standoff, ArmName = Self.Status.StandoffCm, Decision["arm"]
        Self.Set(split_reach=True)
        Self.Say(Phase="reach", Text=f"Reaching (IK): planning the pre-pose for the {Name}")
        Record = {"skill": Name, "arm": ArmName, "ok": False, "why": "", "standoff_cm": Standoff, "target_cm": dict(zip("xyz", Display)),
                  "planned": False, "sent": False, "dry_run": Dry, "tried": []}

        def Refuse(Why: str, Said: str) -> HandBack:
            Record.update(ok=False, why=Why)
            Self.Set(reach=dict(Record))
            Self.Say(Reach=dict(Record))
            return HandBack(Said)
        # Another arm's own gate for a tip move (its zero pose, its mount, its servos' offsets), as its send_ik command
        # checks it: asked first, so a dry run says so too.
        Gate = getattr(Arm, "MotionGate", None)
        Refusal = Gate("send_ik") if callable(Gate) else None
        if Refusal:
            raise Refuse(str(Refusal), f"the reach to the {Name}'s pre-pose was refused: {Refusal}")
        Held = Holds(Arm) or ArmName in Self.Carrying
        Jaws = None if Held else {"pick": "open", "push": "shut"}.get(Name)
        Record["jaws"] = Jaws
        Fraction = {"open": SkillReach.OpenFraction, "shut": 0.0}.get(Jaws)
        Toward = None
        if Name == "push" and SkillTargetView.PointOf(Decision.get("place")) is not None:
            Point = (Self.Hooks.ModelPoint or DefaultModelPoint)(Arm, dict(zip("xyz", SkillTargetView.PointOf(Decision["place"]))))
            Toward = None if isinstance(Point, str) else [float(Point[Axis]) for Axis in "xyz"]
        HeldDrop = min(SkillReach.HeldDropMaxCm, Self.CarriedDrop.get(ArmName, SkillReach.HeldDropCm)) if Name == "place" and Held else 0.0
        Box = None if Workspace is None else Workspace.get(getattr(Arm, "MountSide", lambda: "Right")(), Workspace.get("default"))
        Pitches = SkillReach.Pitches(Name, Self.Status.WristPreset, HeightOf(Decision.get("target"), Frame), SkillReach.NowPitch(Arm))
        # A pick's jaws open on the way where the arm's tip move takes a gripper goal (the primary arm's); else, and a
        # push's shutting, they are their own move, made once the pre-pose is planned (below).
        OnTheWay = Jaws == "open" and getattr(Arm, "TipMoveOpensGripper", False)
        GripperRaw = None
        if OnTheWay:
            Servo = Arm.servos["gripper"]
            if float(Arm._raw_to_track_fraction(Servo, Servo.present_raw)) < SkillReach.OpenFraction - SkillPolicy.GripperMoveFraction:
                GripperRaw = int(Arm._fraction_to_raw(Servo, SkillReach.OpenFraction))
        Self.WaitReady(Arm, f"{Name} reach")
        Chosen, Last = None, "no wrist pitch to try"
        while Pitches and len(Record["tried"]) < SkillReach.MaxAttempts:
            Self.Check()
            Pitch = Pitches.pop(0)
            Pose = SkillReach.PrePose(Arm, Name, Target, Standoff, Pitch, Fraction, HeldDrop, Toward)
            # The pre-pose is where the policy starts: its tool point must lie in the skill workspace, as every chunk's.
            Why = None if Box is None else SkillPolicy.OutsideWorkspace(np.array([Pose["point"][Axis] for Axis in "xyz"]), Box)
            if Why:
                Record["tried"].append({"wrist_pitch": Pitch, "ok": False, "why": Why})
                Last = Why.replace("the tool point", "the pre-pose's tool point", 1)
                continue
            Started = time.monotonic()
            Plan = Arm.PrePlanIk({**Pose["point"], "wrist_pitch": Pitch}, GripperRaw)
            Ms = round((time.monotonic() - Started) * 1000)
            Why = None if Plan.get("ok") else str(Plan.get("error") or Plan.get("skipped") or "no route")
            Self.Add("plan_ms", Ms)
            Self.Time(stage="reach_plan", ms=Ms, ok=Why is None, wrist_pitch=Pitch, stages=Plan.get("stages"))
            Record["tried"].append({"wrist_pitch": Pitch, "ok": Why is None, "why": Why or "", "plan_ms": Ms})
            if Why is None:
                Chosen = (Pose, Plan)
                break
            Last = Why
            if Plan.get("skipped"):
                break   # the arm takes no move now (hand guiding, a fault, no feedback): no pitch changes that
            Hint = re.search(PitchHint, Why)
            if Hint and not any(abs(float(Hint.group(1)) - Each["wrist_pitch"]) < 1.0 for Each in Record["tried"]):
                Pitches.insert(0, float(Hint.group(1)))   # the bridge names the wrist pitch that reaches the point
        Self.Check()
        if Chosen is None:
            raise Refuse(Last, f"the {Name}'s pre-pose ({SkillReach.Words(Name, Standoff)}) was refused: {Last}")
        Pose, Plan = Chosen
        Pitch = Pose["wrist_pitch"]
        Self.LivePrePose = np.array([float(Pose["point"][Axis]) for Axis in "xyz"])
        Shift = np.array([Pose["point"][Axis] for Axis in "xyz"]) - Target
        Record.update(ok=True, planned=True, words=Pose["words"], wrist_pitch=Pitch, model_cm=dict(Pose["point"]),
                      # The pre-pose in the display frame, beside the target's: the model frame's x is mirrored there.
                      point_cm={"x": round(Display[0] - float(Shift[0]), 2), "y": round(Display[1] + float(Shift[1]), 2),
                                "z": round(Display[2] + float(Shift[2]), 2)},
                      approach=Pose["approach"], hang_cm=Pose["hang_cm"], stages=Plan.get("stages"),
                      plan_ms=int((Self.Now or {}).get("plan_ms") or 0))
        Self.Set(reach=dict(Record))
        Self.Say(Reach=dict(Record), Text=f"Reaching (IK): {Pose['words']}, wrist {Pitch:.0f} deg" + (" (dry run: planned, not sent)" if Dry else ""))
        if Dry:
            return Record
        # The jaws where they are their own checked move, only now that the pre-pose is known to plan (a refused
        # pre-pose leaves them as they were): shut for a push, opened for a pick on an arm whose tip move does not open
        # them. The reach is then planned again from there by its own send.
        if Jaws and not OnTheWay:
            Self.ReachJaws(Arm, Name, Jaws)
        Self.WaitReady(Arm, f"{Name} reach")
        Message = {"type": "send_ik", "target": {**Pose["point"], "wrist_pitch": Pitch}}
        if GripperRaw is not None:
            Message["gripper_raw"] = GripperRaw
        Started = time.monotonic()
        # The arm's own command for a tip move, as a page sends it (a route planned ahead for exactly this move starts
        # without planning again, through the same checks).
        Ok, Text = Self.Retried(Arm, lambda: Arm.handle_command(dict(Message), "local"))
        Self.Sent.append((Arm.Label(), f"{Name} reach"))
        Self.Time(stage="reach_send", ms=round((time.monotonic() - Started) * 1000), ok=Ok)
        if not Ok:
            Self.Check()   # a Stop that landed as it was sent ends the run as a Stop, not as a hand-back to Base
            raise Refuse(str(Text), f"the bridge refused the reach to the {Name}'s pre-pose: {Text}")
        Token = (Arm.LastRoute or {}).get("Token")
        Self.Wait(Arm, Token, f"{Name} reach")
        Ended = time.monotonic()
        ReachMs = round((Ended - Started) * 1000)
        Self.Set(reach_ms=ReachMs, _reach_ended=Ended)
        Self.Time(stage="reach", ms=ReachMs)
        Self.Say(Moved=True)
        Why = Self.SettleWhy(Arm, Token, Pose)
        if Why is not None:
            Self.Settle(Arm)
        Record.update(sent=True, reach_ms=ReachMs, blended=Why is None, settle_why=Why or "",
                      settle_ms=int((Self.Now or {}).get("settle_ms") or 0))
        Self.Set(reach=dict(Record), blended=Why is None)
        Self.Say(Reach=dict(Record))
        return Record

    def ReachJaws(Self, Arm: Any, Name: str, Want: str) -> None:
        """The jaws' own checked move before a reach (move_servo at the skill speed cap, as the gripper skills'): shut for
        a push, opened for a pick on an arm whose tip move does not open them on the way. Nothing where they already are."""
        Servo = Arm.servos["gripper"]
        Fraction = SkillReach.OpenFraction if Want == "open" else 0.0
        Now = float(Arm._raw_to_track_fraction(Servo, Servo.present_raw))
        if (Now >= Fraction - SkillPolicy.GripperMoveFraction) if Want == "open" else (Now <= SkillPolicy.GripperMoveFraction):
            return
        Self.Check()
        Self.WaitReady(Arm, f"{Name} reach jaws")
        Started = time.monotonic()
        Goal = int(Arm._fraction_to_raw(Servo, Fraction))
        Ok, Text = Self.Retried(Arm, lambda: Arm.move_servo("gripper", Goal, Grip="normal" if Want == "shut" else None,
                                                             SpeedCap=SkillPolicy.SpeedCapPercent))
        Self.Sent.append((Arm.Label(), f"{Name} reach jaws"))
        if not Ok:
            raise HandBack(f"the bridge refused the {Name} reach's jaws: {Text}")
        Self.Wait(Arm, (Arm.LastRoute or {}).get("Token"), f"{Name} reach jaws")
        Self.Add("jaws_ms", round((time.monotonic() - Started) * 1000))
        Self.Say(Moved=True)

    def SettleWhy(Self, Arm: Any, Token: Any, Pose: dict[str, Any]) -> str | None:
        """Why the policy's first look waits for a settle after the reach, or None: it is taken as the reach settles
        (BlendReach) only when the reach's route ended as planned, no fault is latched and the tool point is within
        BlendNearCm of the pre-pose."""
        if not BlendReach:
            return "blending is off"
        Last = Arm.LastRoute or {}
        if Last.get("Token") != Token or not Last.get("Done"):
            return "the reach did not end as planned"
        if Arm.MotionFault:
            return "a motion fault is latched"
        Off = float(np.linalg.norm(SkillPolicy.TipOf(Arm, {}) - np.array([Pose["point"][Axis] for Axis in "xyz"])))
        if Off > BlendNearCm:
            return f"the tool point is {Off:.1f} cm from the pre-pose"
        return None

    def Settle(Self, Arm: Any) -> None:
        """The short settle between the reach and the policy's first look: until the arm would take a new motion (a hold
        re-arm after the route has ended: WaitReady), then SettleS more."""
        Self.Say(Phase="settle")
        Started = time.monotonic()
        Self.WaitReady(Arm, "settle")
        Deadline = time.monotonic() + SettleS
        while time.monotonic() < Deadline:
            Self.Check()
            time.sleep(PollS)
        Ms = round((time.monotonic() - Started) * 1000)
        Self.Add("settle_ms", Ms)
        Self.Time(stage="settle", ms=Ms)

    def Drop(Self, Arm: Any) -> str:
        """The demo's drop (Aaran 2026-11-20): the tip to a fixed point over the basket by the bridge's own checked IK
        route, the jaws open, a second's wait with them open, then Home. Tries a little higher where the point fails."""
        Last = ""
        for Up in DropRiseCm:
            Self.Check()
            Self.WaitReady(Arm, "drop")
            Goal = {**DropModelCm, "z": DropModelCm["z"] + Up}
            Ok, Text = Self.Retried(Arm, lambda: Arm.send_ik(Target=Goal))
            Hint = re.search(r"wrist (-?[\d.]+) deg reaches this point", Text or "")
            if not Ok and Hint:  # the bridge names a wrist pitch that reaches the point: use it
                Self.WaitReady(Arm, "drop")
                Ok, Text = Self.Retried(Arm, lambda: Arm.send_ik(Target={**Goal, "wrist_pitch": float(Hint.group(1))}))
            Self.Sent.append((Arm.Label(), "drop"))
            if Ok:
                Self.Wait(Arm, (Arm.LastRoute or {}).get("Token"), "drop")
                break
            Last = Text
        else:
            raise HandBack(f"the drop over the basket was refused: {Last}")
        Self.Say(Moved=True)
        Self.Check()
        Self.WaitReady(Arm, "drop jaws")
        Ok, Text = Arm.move_servo("gripper", int(Arm._fraction_to_raw(Arm.servos["gripper"], DropOpenFraction)),
                                  SpeedCap=SkillPolicy.SpeedCapPercent)
        if not Ok:
            raise HandBack(f"the drop's jaws: {Text}")
        Self.Wait(Arm, (Arm.LastRoute or {}).get("Token"), "drop jaws")
        Deadline = time.monotonic() + DropWaitS
        while time.monotonic() < Deadline:
            Self.Check()
            time.sleep(PollS)
        Self.WaitReady(Arm, "Home")
        Ok, Text = Self.Retried(Arm, Arm.go_home)
        if not Ok:
            raise HandBack(f"Home after the drop: {Text}")
        Self.Wait(Arm, (Arm.LastRoute or {}).get("Token"), "Home")
        Self.Carrying.clear()
        Self.CarriedDrop.clear()
        return "dropped it in the basket and went back to Home"

    def RunGripper(Self, Skill: Any, Arm: Any, Dry: bool) -> str:
        Target = int(Arm._fraction_to_raw(Arm.servos["gripper"], Skill.Fraction))
        if Dry:
            return f"dry run: the jaws would go to {Skill.Fraction:.0%} open"
        Closing = Skill.Fraction < 0.3
        Self.Check()
        Self.WaitReady(Arm, f"{Skill} jaws")
        Ok, Text = Self.Retried(Arm, lambda: Arm.move_servo("gripper", Target, Grip="normal" if Closing else None, SpeedCap=SkillPolicy.SpeedCapPercent))
        Self.Sent.append((Arm.Label(), Skill.Name))
        if not Ok:
            raise HandBack(f"{Skill.Name}: {Text}")
        Self.Wait(Arm, (Arm.LastRoute or {}).get("Token"), Skill.Name)
        Self.Say(Moved=True)
        return "holding something" if Closing and Holds(Arm) else "done"

    def Certify(Self, Arm: Any, Goals: list[dict[str, int]]) -> None:
        """A dry run's route check: the waypoint route planned and certified as SendJointMotion would, nothing sent."""
        Started = time.monotonic()
        with Arm.lock:
            Snapshot = Arm.PlanningSnapshot()
        try:
            Snapshot.PlanWaypointRoute(Goals)
        except ValueError as Exc:
            raise HandBack(f"the bridge refused the chunk's route: {Exc}")
        Self.Time(stage="certify", ms=round((time.monotonic() - Started) * 1000), waypoints=len(Goals))

    def Move(Self, Arm: Any, What: str, Goals: list[dict[str, int]]) -> float:
        """One gated chunk as the arm's own checked waypoint route at the skill speed cap, waited for. Returns how far
        it asked the arm to go (the largest joint's travel, raw). A refusal hands back."""
        Self.Check()
        Track = lambda Joint, Raw: float(Arm._slider_track_pos(Arm.servos[Joint], int(Raw)))
        Start = {Joint: int(Arm.servos[Joint].present_raw) for Joint in SkillPolicy.ArmJoints}
        Far = max(abs(Track(Joint, Goals[-1].get(Joint, Start[Joint])) - Track(Joint, Start[Joint])) for Joint in SkillPolicy.ArmJoints)
        if Far <= 2:
            return Far
        Began = time.monotonic()
        Self.WaitReady(Arm, What)
        Started = time.monotonic()
        Ok, Text = Self.Retried(Arm, lambda: Arm.SendJointMotion(Goals[-1], What, Waypoints=Goals, SpeedCap=SkillPolicy.SpeedCapPercent))
        Self.Sent.append((Arm.Label(), What))
        Self.Time(stage="route", ms=round((time.monotonic() - Started) * 1000), ok=Ok)
        if not Ok:
            raise HandBack(f"the bridge refused {What}: {Text}")
        # The hand-off after a split reach: from the reach's end to the first chunk's route starting.
        if Self.Now is not None and Self.Now.get("_reach_ended") is not None and Self.Now.get("handoff_ms") is None:
            Self.Now["handoff_ms"] = round((time.monotonic() - Self.Now["_reach_ended"]) * 1000)
        Self.Wait(Arm, (Arm.LastRoute or {}).get("Token"), What)
        # A chunk sent, from the wait for the arm to take it to its route's end (the skill's phase record, Timed).
        Self.Add("chunks", 1)
        Self.Add("chunk_ms", round((time.monotonic() - Began) * 1000))
        return Far

    def MoveJaws(Self, Arm: Any, Skill: str, Goal: int) -> str:
        """The chunk's last gripper goal as its own move when it differs enough from where the jaws are: "closed",
        "opened" or "" (no move)."""
        Servo = Arm.servos["gripper"]
        Now = float(Arm._raw_to_track_fraction(Servo, Servo.present_raw))
        Want = float(Arm._raw_to_track_fraction(Servo, Goal))
        if abs(Want - Now) <= SkillPolicy.GripperMoveFraction:
            return ""
        Closing = Want < Now
        Self.Check()
        Ok, Text = Self.Retried(Arm, lambda: Arm.move_servo("gripper", int(Goal), Grip="normal" if Closing else None, SpeedCap=SkillPolicy.SpeedCapPercent))
        Self.Sent.append((Arm.Label(), f"{Skill} jaws"))
        if not Ok:
            raise HandBack(f"the bridge refused the {Skill} jaws: {Text}")
        Self.Wait(Arm, (Arm.LastRoute or {}).get("Token"), f"{Skill} jaws")
        return "closed" if Closing else "opened"

    def WaitReady(Self, Arm: Any, What: str) -> None:
        """Until the arm would take a new motion (no route, resume or stream, the bridge's own refusal test): a hold
        re-arm after the last route is a moment's stream. Past ReadyWaitS the move is sent anyway and the bridge's
        answer decides."""
        Deadline = time.monotonic() + ReadyWaitS
        while time.monotonic() < Deadline:
            Self.Check()
            if not (Arm.MotionRoute or Arm.RouteResumePending() or any(S.command_raw is not None for S in Arm.servos.values())):
                return
            time.sleep(PollS)

    def Retried(Self, Arm: Any, Send: Any) -> tuple[bool, str]:
        """A bridge command sent again (up to 4 times, a moment apart) while it is refused only because the arm was still
        settling ("moved during planning", "wait for this motion"): demo band-aid, 06:13 the pick jaws refused for 3 steps."""
        for Attempt in range(4):
            Ok, Text = Send()
            if Ok or not re.search(r"moved during planning|Wait for this motion", str(Text), re.I) or Attempt == 3:
                return Ok, Text
            Self.Check()
            time.sleep(0.4)
            Self.WaitReady(Arm, "retry")
        return Ok, Text

    def Wait(Self, Arm: Any, Token: Any, What: str) -> None:
        """Until Arm's route Token ends as planned; a Stop raises Stopped, any other end hands back."""
        Deadline = time.monotonic() + Arm.MotionTimeoutMs / 1000 + StepGraceS
        while True:
            Self.Check()
            if not (Arm.MotionInProgress() or Arm.RouteResumePending()):
                Last = Arm.LastRoute or {}
                if Last.get("Token") != Token or not Last.get("Done"):
                    Self.Check()
                    # Demo band-aid (Aaran 2026-11-20): a route that ended short with no fault (06:11:07 "pick chunk 1 did
                    # not finish: Bridge live") goes on; the next chunk sees where the arm is.
                    if not Arm.MotionFault:
                        print(f"[skills] {What} ended short with no fault ({Arm.status}); going on", flush=True)
                        return
                    raise HandBack(f"{What} did not finish: {Arm.MotionFault or Arm.status}")
                return
            if time.monotonic() > Deadline:
                raise HandBack(f"{What} took too long")
            time.sleep(PollS)


def HeightOf(Target: dict[str, Any] | None, Frame: dict[str, Any] | None) -> float | None:
    """How tall a target is taken to be (cm): its 3D point, which lies on its top, above the desk the frame's calibration
    names (its model's table_z; both in the display frame). None when either is not known."""
    Point = SkillTargetView.PointOf(Target)
    Table = (((Frame or {}).get("camera") or {}).get("model") or {}).get("table_z")
    if Point is None or isinstance(Table, bool) or not isinstance(Table, (int, float)):
        return None
    return max(0.0, float(Point[2]) - float(Table))


def Holds(Arm: Any) -> bool:
    """The jaws hold something: the bridge's grasp hold, or (demo band-aid, 2026-11-20 06:57: a soft wrapper in the jaws
    never set it, so Qwen picked another wrapper instead of placing) jaws stopped partway closed."""
    Servo = Arm.servos["gripper"]
    if Servo.GraspHold:
        return True
    Fraction = float(Arm._raw_to_track_fraction(Servo, Servo.present_raw))
    return HeldFractionLow <= Fraction <= HeldFractionHigh


def Thin(Goals: list[dict[str, int]], Arm: Any) -> list[dict[str, int]]:
    """The chunk's goals with the ones in between dropped while every kept step stays under 80% of MaxStepRaw (fewer
    route stages; the gate already checked every step), the last always kept."""
    if len(Goals) <= 2:
        return list(Goals)
    Track = lambda Joint, Raw: float(Arm._slider_track_pos(Arm.servos[Joint], int(Raw)))
    Kept = [Goals[0]]
    for Index in range(1, len(Goals)):
        Next = Goals[Index + 1] if Index + 1 < len(Goals) else None
        if Next is None:
            Kept.append(Goals[Index])
            break
        Step = max(abs(Track(Joint, Next[Joint]) - Track(Joint, Kept[-1][Joint])) for Joint in Next if Joint in Kept[-1])
        if Step > 0.8 * SkillPolicy.MaxStepRaw:
            Kept.append(Goals[Index])
    return Kept
