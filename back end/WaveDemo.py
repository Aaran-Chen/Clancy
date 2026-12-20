"""THE WAVE (2026-11-30: a friendly "wave hello" from one button). Clancy raises both hands, opens them, waves three times
(the two arms a half-beat apart), the shoulder swivelling and the jaws opening and closing with the wrist, and puts each
arm back where it started.
Modeled on the bottle demo's runner (BottleDemoRun.py), and as safe: every move is the arm's own checked command and
nothing else.

- a move is the arm's SendJointMotion (a planned route, or with Waypoints a route through the wave's poses, certified
  stage by stage: PlanWaypointRoute), so the basket, the body, the other arm, the slider limits, the motor protection, the
  route monitor and both arms' checks against each other (TwoArmMotion: the second arm's route starts beside the first's
  only when their stage boxes are certified apart) all apply as to any move, and a move they refuse ends the wave;
- every move but the swings runs at SpeedCapPercent at most (the bridge's normal throttle), and never faster than the
  throttle; the swings run SwingSpeedBoost times that (Aaran, 2026-12-02: it replaces "never faster than the throttle" for
  them), so they still slow down with it, and never over a joint's own ceiling (bridge_server RouteSpeedPercent). Braking,
  not this ceiling, sets much of a swing's pace: each joint must be able to stop inside its checked room at each turn;
- jaws stopped by something (a finger) end the wave with both arms held (JawStopped, after JawStoppedS), before the
  bridge's own stall trip (3 s), which would coast that arm: mid-route a stopped jaw is no grasp hold. They run at the
  "gentle" torque limit for the whole swing phase and never past HiFraction there, so a finger is only pressed lightly;
- every phase waits for each arm's route to end as planned (LastRoute "Done"), watching both arms the whole time: a
  hold, a fault, a trip, torque going off or a disconnect on either arm ends the wave with both arms held where they are
  (StopMotion);
- Stop, Hold, Coast, disconnect and the emergency stop bump the bridge's preempt generation: the runner sees it at once
  (and its next move is refused under the motor lock anyway, QueuedCommandStale), and ends.

Which arms wave: each arm that is ready (Hooks.Arms: connected, holding, fault-free, zero pose recorded, not guided or
calibrating, not holding anything; the left arm also set up and touch-calibrated, the bottle demo's gates). The left arm
not ready: the right waves alone and the status says why. Neither ready: refused, nothing moves.

The poses are joint angles (degrees) for the right arm; the left arm's are the same with the pan mirrored (its limits are
the right arm's carried over with the pan mirrored, bridge_server MapArmLimits). Each is clamped into that arm's own
slider limits before it is converted to raw. The wrist roll is never moved (the live right arm's roll window is narrow).

The runner knows the arms only through the hooks the bridge gives it (Hooks), so its tests can run it on fake arms and on
the bridge's own controllers on fake buses (TestWaveDemo.py).
"""
from __future__ import annotations

import threading
import time
from dataclasses import dataclass, field
from typing import Any, Callable

# The page shows the Wave button only for a bridge reporting this (the state's wave_demo.version).
Version = "wave-demo-v1"
StepGraceS = 5.0
PollS = 0.05
# Never faster than this percent (bridge_server DefaultMotionSpeedPercent, the normal throttle), and never faster than the
# throttle either (a route's SpeedCap is a ceiling under it: RouteSpeedPercent); the swings run at SwingSpeedBoost times it.
SpeedCapPercent = 18
# The swings' speed over every other move's (Aaran 2026-12-13: double the wave's speed): 6 * 18% = 108%, so the swings
# run at 100%, each joint's own ceiling (RouteSpeedPercent), about twice the old 3 * 18% = 54%.
SwingSpeedBoost = 6
# Joints kept this far inside each arm's slider limits when a pose is clamped (degrees).
LimitMarginDegrees = 2.0

# THE CHOREOGRAPHY (the right arm's angles; the left's pan is mirrored). The hand up: the arm turned 40 deg out to its own
# side, upper arm and forearm raised, the fingers pointing straight up, about 42 cm above the shoulder.
RaisedPose = {"shoulder_pan": -40.0, "shoulder_lift": 15.0, "elbow_flex": 15.0, "wrist_flex": 60.0}
# The wave: the shoulder pan sweeps from the hand up's pan to its mirror about straight ahead and back (-40 to +40 deg on
# the right arm, Aaran 2026-12-04: so someone facing Clancy sees it best), PanSweeps times. Each sweep is SweepSegments
# waypoints, the wrist flicking WristSwingDegrees either way on each one and the elbow a little the other way. The joints
# of a route arrive together, so each segment runs at the wrist's flick pace (944 steps/s) while the pan covers only its
# share of the sweep: 80/6 deg a segment, 286 steps/s, inside the other moves' 315.
WristSwingDegrees = 22.0
ElbowSwingDegrees = 7.0
PanSweeps = 4
SweepSegments = 6
# How far across the pan goes, past straight ahead (degrees; the right arm's sign): the hand up's mirror, as far as the
# bridge's body and camera-head contact check allows the jaws.
PanAcrossDegrees = 24.0  # 27 already trips it
# The jaws (fractions of their travel, 1 = fully open): open like an open hand as the arm rises, then half-closing ("hi")
# and opening again during the swings, one joint more of each waypoint: closed over two waypoints, open over the next
# two (JawCycle). Over two, because at the "gentle" limit (30% of the servo's output) the jaws cannot keep up with the
# wrist's full pace. The first eases off the open hand, and the last ends less open than they started, which makes the
# whole route a close, so that limit holds for all of it (bridge_server SetGripStrength).
OpenFraction = 0.8
HiFraction = 0.45
JawCycle = (0.625, HiFraction, 0.625, OpenFraction)
FirstJaws = 0.66
LastJaws = 0.55
# Jaws commanded to move that have not for this long (s) are stopped by something: the bridge's grasp rule (2 steps, its
# goal tolerance), a little slower, and well before its 3 s stall trip.
JawStoppedS = 1.0
JawProgressRaw = 2
JawCommandMin = 8
# The second arm starts each phase this long after the first (s): half its first stage's expected time, within these.
HalfBeatS = (0.3, 1.5)
HalfBeatDefaultS = 0.6
# A refused start that only says the other arm is moving (or moved while it planned): waited for, then tried once more.
RetryWhen = ("one arm moves at a time", "which is moving", "while this route planned", "moved during planning", "try again")
SettlingWhen = "arm moved during planning"
SettleS = 0.4


class Stopped(Exception):
    """The wave ends here: Stop or a preempting command, or a move the bridge refused or that did not end as planned."""


@dataclass
class Hooks:
    """What the runner needs of the bridge. Arms: (the arms that may wave now, the right first; why each other arm sits
    out). Blocked: another task under way (the bottle demo, a skill run), or None. Generation: the bridge's preempt
    generation. Enter: run first in the runner's thread (the bridge's command context, so a Stop refuses its next move
    under the lock)."""
    Arms: Callable[[], tuple[list, list[str]]]
    Generation: Callable[[], int]
    Blocked: Callable[[], str | None] = lambda: None
    Enter: Callable[[int], None] = lambda Generation: None


@dataclass
class Status:
    State: str = "idle"          # idle, running, done, stopped, failed
    Step: str = ""
    StepIndex: int = 0
    Steps: int = 0
    Text: str = ""
    Arms: list = field(default_factory=list)
    Solo: str = ""
    StartedAt: float | None = None
    EndedAt: float | None = None


def Mirror(Arm, Angles: dict[str, float]) -> dict[str, float]:
    """Angles (the right arm's) for Arm: the pan mirrored on any arm not on the right mount."""
    if Arm.MountSide() == "Right":
        return dict(Angles)
    return {**Angles, "shoulder_pan": -Angles["shoulder_pan"]}


def Clamp(Arm, Angles: dict[str, float]) -> dict[str, float]:
    """Angles kept LimitMarginDegrees inside Arm's own slider limits (its _ik_joint_limits)."""
    Limits = Arm._ik_joint_limits()
    Out = {}
    for Name, Angle in Angles.items():
        Low, High = Limits[Name]
        Margin = min(LimitMarginDegrees, (High - Low) / 2)
        Out[Name] = min(High - Margin, max(Low + Margin, float(Angle)))
    return Out


def Choreography(Arm) -> dict[str, Any]:
    """Arm's wave, in degrees (clamped to its limits): "raised" (the hand up) and "swings" (every waypoint of the
    sweeps, ending back at the hand up)."""
    Raised = Clamp(Arm, Mirror(Arm, RaisedPose))
    Across = Clamp(Arm, Mirror(Arm, {"shoulder_pan": PanAcrossDegrees}))["shoulder_pan"]
    Ends = (Across, Raised["shoulder_pan"])  # across, then back
    Swings = []
    Pan = Raised["shoulder_pan"]
    Index = 0
    for Sweep in range(PanSweeps):
        # The wrist's travel on each segment (half a flick on the very first, from the hand up), and the pan's share of
        # the sweep in step with it, so the pan never outpaces the other moves' 315 steps/s.
        Travel = [1 if Index + Segment == 0 else 2 for Segment in range(SweepSegments)]
        Start, End, Done = Pan, Ends[Sweep % 2], 0
        for Segment in range(SweepSegments):
            Index += 1
            Done += Travel[Segment]
            Side = 1 if Index % 2 else -1
            Swings.append(Clamp(Arm, {**Raised, "wrist_flex": Raised["wrist_flex"] + Side * WristSwingDegrees,
                                      "elbow_flex": Raised["elbow_flex"] - Side * ElbowSwingDegrees,
                                      "shoulder_pan": Start + (End - Start) * Done / sum(Travel)}))
        Pan = End
    Swings.append(dict(Raised))
    return {"raised": Raised, "swings": Swings}


def SwingJaws(Count: int) -> list[float]:
    """The jaws' part of each of Count swing waypoints (fractions of their travel)."""
    return [FirstJaws, *(JawCycle[Index % len(JawCycle)] for Index in range(1, Count - 1)), LastJaws]


def Raw(Arm, Angles: dict[str, float]) -> dict[str, int]:
    return {Name: int(Arm._ik_raw_from_angle(Arm.servos[Name], Angle)) for Name, Angle in Angles.items()}


def GripperRaw(Arm, Fraction: float) -> int:
    return int(Arm._fraction_to_raw(Arm.servos["gripper"], Fraction))


def SwingWaypoints(Arm, Plan: dict[str, Any]) -> list[dict[str, int]]:
    """Arm's swing phase (raw): each swing with the jaws' part of it (SwingJaws)."""
    return [{**Raw(Arm, Pose), "gripper": GripperRaw(Arm, Jaws)} for Pose, Jaws in zip(Plan["swings"], SwingJaws(len(Plan["swings"])), strict=True)]


class Runner:
    def __init__(Self, Hooks_: Hooks):
        Self.Hooks = Hooks_
        Self.Lock = threading.Lock()
        Self.Status = Status()
        Self.Thread: threading.Thread | None = None
        Self.Cancelled = threading.Event()
        Self.Generation = 0
        Self.Arms: list = []
        Self.Jaws: dict[Any, tuple] = {}

    # --- the bridge's side

    def Busy(Self) -> bool:
        """The wave is under way (the bridge then refuses other moves: bridge_server WaveRefusal)."""
        Thread = Self.Thread
        return Thread is not None and Thread.is_alive()

    def Readiness(Self) -> tuple[list, list[str], list[str]]:
        """(the arms that would wave now, why each other arm sits out, why the wave may not start: [] when it may)."""
        Blocked = Self.Hooks.Blocked()
        Arms, Out = Self.Hooks.Arms()
        Needs = [Blocked] if Blocked else []
        if not Arms:
            Needs.extend(Out or ["connect an arm"])
        return Arms, Out, Needs

    def State(Self) -> dict[str, Any]:
        """The state's wave_demo: where it is, which arms would wave, and why it may not run now."""
        with Self.Lock:
            Now = Self.Status
            Out = {"version": Version, "state": Now.State, "step": Now.Step, "step_index": Now.StepIndex, "steps": Now.Steps,
                   "text": Now.Text, "busy": Self.Busy(), "waving": list(Now.Arms), "solo": Now.Solo}
        try:
            Arms, SitOut, Needs = Self.Readiness()
            Out.update(needs=Needs, arms=[Arm.Label() for Arm in Arms], sitting_out=SitOut)
        except Exception as Exc:  # the state must never fail on the wave's account
            Out.update(needs=[f"the wave's checks failed: {Exc}"], arms=[], sitting_out=[])
        return Out

    def Command(Self, Message: dict[str, Any]) -> tuple[bool, str]:
        """{"type": "wave_demo", "action": "start" | "stop" | "finish", "loop": bool}. loop (Aaran 2026-12-13: the Wave
        button is a toggle): the waving repeats until a "finish", which ends the current swing and goes back to the start."""
        Action = str(Message.get("action", ""))
        if Action == "stop":
            Self.Cancel("Stop pressed")
            return True, "Wave stopped"
        if Action == "finish":
            Self.Looping = False
            if Self.Busy():
                Self.Say(Text="Finishing the wave: back to the start after this swing")
            return True, "Finishing the wave"
        if Action != "start":
            return False, f"Unknown wave step {Action!r} (start or stop): nothing done"
        if Self.Busy():
            return False, f"Already waving ({Self.Status.Step or Self.Status.State}): wait for it, or press Stop"
        Arms, SitOut, Needs = Self.Readiness()
        if Needs:
            return False, "The wave cannot run yet: " + "; ".join(Needs) + ". Nothing moved."
        Solo = "" if len(Arms) > 1 else f"{Arms[0].Label()} only" + (f": {'; '.join(SitOut)}" if SitOut else "")
        Self.Cancelled.clear()
        Self.Looping = bool(Message.get("loop"))
        Self.Generation = Self.Hooks.Generation()
        Self.Arms = list(Arms)
        with Self.Lock:
            Self.Status = Status(State="running", Text="Waving hello" + (f" ({Solo})" if Solo else ""), StartedAt=time.time(),
                                 Arms=[Arm.Label() for Arm in Arms], Solo=Solo)
        Self.Thread = threading.Thread(target=Self.Run, args=(list(Arms), Self.Generation), name="wave-demo", daemon=True)
        Self.Thread.start()
        return True, "Waving hello" + (f" with the {Solo}" if Solo else "")

    def Cancel(Self, Why: str) -> None:
        """End the wave (a Stop, a preempting command, the emergency stop): the running step sees it within PollS."""
        if Self.Busy():
            Self.Cancelled.set()
            Self.Say(Text=f"Stopping: {Why}")

    # --- running

    def Say(Self, **Changes) -> None:
        with Self.Lock:
            for Key, Value in Changes.items():
                setattr(Self.Status, Key, Value)

    def Check(Self, Arms: list) -> None:
        """Raise Stopped when the wave must end: cancelled, a Stop, Hold, Coast, disconnect or emergency stop since it
        began (the preempt generation moved on), or either arm faulted, tripped, went limp or dropped off."""
        if Self.Cancelled.is_set():
            raise Stopped("stopped")
        if Self.Hooks.Generation() != Self.Generation:
            raise Stopped("Stop, Hold, Coast, a disconnect or the emergency stop was pressed")
        for Arm in Arms:
            Name = Arm.Label()
            if not Arm.arm_connected:
                raise Stopped(f"the {Name} disconnected")
            if getattr(Arm, "MotionFault", None):
                raise Stopped(f"the {Name}: {Arm.MotionFault}")
            if getattr(Arm, "ProtectionTrip", None):
                raise Stopped(f"the {Name}'s protection tripped")
            if not Arm.torque_enabled:
                raise Stopped(f"the {Name}'s torque went off")

    def Run(Self, Arms: list, Generation: int) -> None:
        Self.Hooks.Enter(Generation)
        try:
            Self.Wave(Arms)
            Self.Say(State="done", Step="", EndedAt=time.time(),
                     Text="Waved hello" + (f" ({Self.Status.Solo})" if Self.Status.Solo else "") + ": back where it started")
        except Stopped as Why:
            Self.Halt(Arms, f"Wave stopped: {Why}")
            Self.Say(State="stopped" if Self.Cancelled.is_set() or "pressed" in str(Why) else "failed",
                     Text=f"Wave stopped: {Why}", EndedAt=time.time())
        except Exception as Exc:  # a bug must still leave both arms held
            Self.Halt(Arms, f"Wave stopped on an error: {Exc}")
            Self.Say(State="failed", Text=f"Wave stopped on an error: {Exc}", EndedAt=time.time())

    def Halt(Self, Arms: list, Why: str) -> None:
        """Every waving arm held where it is (StopMotion), unless a preempting command already stopped it."""
        for Arm in Arms:
            try:
                if Arm.arm_connected and Arm.torque_enabled and (Arm.MotionInProgress() or Arm.RouteResumePending()):
                    Arm.StopMotion(Why)
            except Exception as Exc:
                print(f"[wave] could not hold the {Arm.Label()}: {Exc}", flush=True)

    # --- the phases

    def Step(Self, Arms: list, Name: str) -> None:
        Self.Check(Arms)
        with Self.Lock:
            Self.Status.StepIndex += 1
            Self.Status.Step = Name
            Self.Status.Text = Name[0].upper() + Name[1:] + (f" ({Self.Status.Solo})" if Self.Status.Solo else "")

    def JawStopped(Self, Arm) -> bool:
        """Whether Arm's jaws are commanded toward a goal and have got no nearer for JawStoppedS (something is in them)."""
        Servo = Arm.servos["gripper"]
        Goal, Present = Servo.target_raw, Servo.present_raw
        Left = abs(Arm._slider_track_pos(Servo, Goal) - Arm._slider_track_pos(Servo, Present))
        if abs(Servo.command_speed) < JawCommandMin or Left <= Arm._slider_goal_tolerance_raw("gripper"):
            Self.Jaws.pop(Arm, None)
            return False
        Before, Now = Self.Jaws.get(Arm), time.monotonic()
        if Before is None or Before[0] != Goal or Left <= Before[1] - JawProgressRaw:
            Self.Jaws[Arm] = (Goal, Left, Now)
            return False
        return Now - Before[2] >= JawStoppedS

    def Running(Self, Arm, Token: Any) -> bool:
        """Whether Arm's route Token is still under way; Stopped when it ended other than as planned, or its jaws stopped
        on something."""
        if Arm.MotionInProgress() or Arm.RouteResumePending():
            if Self.JawStopped(Arm):
                raise Stopped(f"something is in the {Arm.Label()}'s jaws (they stopped moving); holding")
            return True
        Last = Arm.LastRoute or {}
        if Last.get("Token") != Token or not Last.get("Done"):
            raise Stopped(f"the {Arm.Label()}'s move did not finish: {getattr(Arm, 'MotionFault', None) or Arm.status}")
        return False

    def WaitAll(Self, Arms: list, Started: list[tuple[Any, Any, float]], Until: float | None = None) -> None:
        """Until every started route (arm, token, deadline) ends as planned, watching every waving arm (Check), or only
        until Until (monotonic) when given."""
        while True:
            Self.Check(Arms)
            Busy = [Each for Each in Started if Self.Running(Each[0], Each[1])]
            if not Busy:
                return
            Now = time.monotonic()
            if Until is not None and Now >= Until:
                return
            for Arm, _, Deadline in Busy:
                if Now > Deadline:
                    raise Stopped(f"the {Arm.Label()}'s move took too long")
            time.sleep(PollS)

    @staticmethod
    def HalfBeat(Arm, Swings: bool = False) -> float:
        """How long the second arm waits after the first starts: half the first's first stage, within HalfBeatS. Swings:
        less what its own plan will take (as long as the first's did): the swings are short enough (about 1.1 s) that the
        planning on top made the arms a whole swing apart."""
        Route = getattr(Arm, "MotionRoute", None) or {}
        Expect = Route.get("StageExpectS")
        Wait = min(HalfBeatS[1], max(HalfBeatS[0], Expect / 2)) if isinstance(Expect, (int, float)) else HalfBeatDefaultS
        return max(0.0, Wait - (Route.get("PlanSeconds") or 0.0)) if Swings else Wait

    def Together(Self, Arms: list, What: str, Send: Callable[[Any], tuple[bool, str]], Swings: bool = False) -> None:
        """One phase on every waving arm: the first starts (Send(arm)), the next a half-beat later beside it (both arms at
        once, each route certified apart from the other's by the bridge), then both are waited for. With the bridge moving
        one arm at a time, or a start refused only because the other arm is moving, the next arm waits for the first to
        finish and starts then. A start refused because the arm itself moved while it planned (still settling from the
        last phase) is tried once more too, SettleS later."""
        Started: list[tuple[Any, Any, float]] = []
        for Index, Arm in enumerate(Arms):
            if Started:
                Leader = Started[-1][0]
                if getattr(Leader, "TwoArmMotion", lambda: "concurrent")() == "concurrent":
                    Self.WaitAll(Arms, Started, Until=time.monotonic() + Self.HalfBeat(Leader, Swings))
                else:
                    Self.WaitAll(Arms, Started)
            for Attempt in range(2):
                Self.Check(Arms)
                Ok, Text = Send(Arm)
                if Ok:
                    break
                Settling = Text.lower().startswith(SettlingWhen)  # this arm, not the other
                if Attempt or not (Settling or (Started and any(Words in Text.lower() for Words in RetryWhen))):
                    raise Stopped(f"{What} ({Arm.Label()}): {Text}")
                if Settling:
                    time.sleep(SettleS)
                else:
                    Self.WaitAll(Arms, Started)
            Token = (Arm.LastRoute or {}).get("Token")
            Started.append((Arm, Token, time.monotonic() + Arm.MotionTimeoutMs / 1000 + StepGraceS))
        Self.WaitAll(Arms, Started)

    @staticmethod
    def Send(Arm, Targets: dict[str, int], What: str, Waypoints: list[dict[str, int]] | None = None,
             SpeedBoost: int = 1) -> tuple[bool, str]:
        """One checked move of Arm (SendJointMotion) at SpeedCapPercent at most (times SpeedBoost, the swings); a move that closes the jaws closes them
        gently (GripStrength "gentle": a finger in the way is only pressed lightly)."""
        Grip = None
        if "gripper" in Targets:
            Servo = Arm.servos["gripper"]
            if Arm._slider_track_pos(Servo, Targets["gripper"]) < Arm._slider_track_pos(Servo, Servo.present_raw):
                Grip = "gentle"
        return Arm.SendJointMotion(Targets, What, Waypoints=Waypoints, Grip=Grip, SpeedCap=SpeedCapPercent, SpeedBoost=SpeedBoost)

    def Wave(Self, Arms: list) -> None:
        """The whole wave (the module's docstring), then each arm back where it started."""
        Plans = {Arm: Choreography(Arm) for Arm in Arms}
        Starts = {Arm: {Name: Servo.present_raw for Name, Servo in Arm.servos.items()} for Arm in Arms}
        Swings = {Arm: SwingWaypoints(Arm, Plans[Arm]) for Arm in Arms}
        Self.Jaws = {}
        Self.Say(Steps=3, StepIndex=0)

        Self.Step(Arms, "raising a hand and opening it")
        Self.Together(Arms, "Wave: hand up", lambda Arm: Self.Send(
            Arm, {**Raw(Arm, Plans[Arm]["raised"]), "gripper": GripperRaw(Arm, OpenFraction)}, "Wave: hand up"))
        Self.Step(Arms, "waving")
        while True:
            Self.Together(Arms, "Wave: waving", lambda Arm: Self.Send(
                Arm, Swings[Arm][-1], "Wave: waving", Waypoints=Swings[Arm], SpeedBoost=SwingSpeedBoost), Swings=True)
            if not getattr(Self, "Looping", False):
                break
            Self.Check(Arms)
        Self.Step(Arms, "closing the hand, back to where it started")
        Self.Together(Arms, "Wave: back to the start", lambda Arm: Self.Send(Arm, dict(Starts[Arm]), "Wave: back to the start"))
