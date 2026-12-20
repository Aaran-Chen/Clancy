"""CLANCY QUICK (2026-12-11, for the 2026-12-13 booth demo): the AI writes a pick's whole motion route as a list of
Cartesian waypoints, and POST /run_route runs it. The code only translates (IK), refuses a route only when one of the
arm's own certain checks says it collides or cannot be reached, and runs it as one continuous chain. It never changes
the AI's numbers.

Request: {"arm": "right" (default), "frame": "model" (default, send_ik's target frame) | "display" (the app's AI frame),
          "speed_percent": optional (a SpeedCap: never faster than the bridge's throttle), "holding": optional, true
          when an item is already held as the route starts (its first open is then a release in place), "released":
          optional, true when the item was released just before this route (its ready pose then closes the jaws to Home's
          on the way, as after an open in the route: JAWS WHILE MOVING), "waypoints": [...]}
A waypoint is one of:
  move       {"x", "y", "z" (cm), "pitch" (deg, send_ik's wrist pitch), "jaws": optional, cm between the pads 0..10,
              "wrist": optional, "normal" | "flipped" (WRIST FLIP below), "look_after": optional, "pitch_auto": optional,
              true: when the pitch does not reach the point, the nearest pitch that does (PITCH AUTO below)}
  jaw action {"action": "close", "grip": "gentle" | "normal"} or {"action": "open", "jaws": cm (default 10)}, look_after;
             an open never narrows the jaws (OPEN NEVER CLOSES below)
  press down {"action": "press_down", "max_cm": optional (default 5, at most PressMaxCm), "x", "y", "z", "pitch":
              optional, all four or none (move there first; none: from where the arm stands)}, look_after: the tool point
              straight down in z (x, y and the wrist pitch kept) until it touches the desk or the item, or max_cm below
              where it started (PRESS DOWN below). Its result adds {"contact", "contact_z_cm" (the request's frame),
              "pressed_cm", "reason"}. "hold": optional, true: the tool stays where it met the item, pressing (no
              back-off): a hold-down (HOLD DOWN below).
  push       {"action": "push", "dx", "dy", "dz" (cm, the request's frame: the direction, and its length the most it
              goes, at most PressMaxCm), "hold": optional (default true)}, look_after: the press along that line instead
              of straight down, from where the arm stands, until the tool meets something (PUSH below). Its result is the
              press's, with "contact_cm" (the tool point at contact, the request's frame).
  move by    {"dx", "dy", "dz" (cm, the request's frame; any left out is 0), "pitch": optional}, look_after: a move
              from where the arm STANDS when its leg starts (MOVE BY below), e.g. the lift after a push.
  sync       {"sync": "<name>", "lockstep": optional}: only in a two-arm route (POST /run_dual, DualRoute.py): the arm
              waits there until the other arm has reached the same sync.
  named pose {"pose": "basket" | "ready" | "home"}, look_after
             basket: the saved BasketDrop pose (AI Controlled WebApp/src/lib/BasketDrop.ts BasketDropPose.Raw, placed by
             hand on the right arm), the jaws as they are; ready: Home's arm joints (out of the camera's view of the desk
             and basket: lib/HoldPrompt.ts), the jaws as they are (a held object stays held); home: the arm's Home
             command (SendJointMotion Home=True: HomeGripperPlan keeps a held object held).

How it moves (every move is the arm's own checked command, as the wave's: WaveDemo.py):
  - consecutive moves and opens are ONE waypoint route (SendJointMotion Waypoints -> PlanWaypointRoute, certified stage by
    stage: the body and camera head, the basket, the other arm, the joint limits);
  - a close is the gripper's move_servo with its grip strength (GripStrength.py), sent only through the CLOSE GATE (the
    jaws read where they were sent after the descent: lib/AiChain.ts ChainCloseGateIssue); jaws that close all the way
    (no grasp hold, or one within EmptyCloseFraction of the full close: the soft pads met) end the route there
    (empty_grasp: no carrying air);
  - a named pose is a planned route (PlanMotionRoute, round anything in the way), Home is Home;
  - the route stops after any waypoint with look_after.
WRIST FLIP (Aaran 2026-12-14: the wrist camera sits on the gripper's upper side at the normal roll; flipped, it looks
from below): "wrist": "flipped" sets the wrist roll to the normal roll (Home's, home_preset.json) +/- 180 deg, whichever
lies inside the wrist_roll joint limits (the nearer one when both do; neither: refused); "normal" sets Home's roll.
Left out, the roll stays as the step before left it (the arm's own roll for the first move, as before). The pose
"ready" (and "home") brings a flipped wrist back to the normal roll; "basket" leaves it. The IK solves the tool point
with that roll and every check (IK, body, camera head, other arm, joint limits, each leg's certification) runs on the
pose with it. A move to the same x, y, z with only the wrist changed is a valid waypoint.
PITCH AUTO (Test Record 6, 2026-12-16: the lifts and shakes Qwen wrote over the cube were refused "wrist -41.2 deg
reaches this point" / "-22.8"): a move with "pitch_auto": true (the app's lift-away after a release) that its pitch does
not reach is solved at the nearest pitch that does (the arm's NearestReachablePitch), with a warning; none: refused.
OPEN NEVER CLOSES (Test Record 6, 06:23:55: a re-planned pick's first {"action": "open", "jaws": 6} narrowed the fully
open jaws 1700 -> 1231 raw right over the released ball): an open's goal is the wider of what it asks and the jaws before it.
Before anything moves the whole list is checked on a planning snapshot from where the arm stands: IK per move (the CAD
solver within the joint limits, a pose clear of the body, basket and other arm), every leg certified. Any refusal:
{"ok": false, "refused": {"index", "reason"}}, nothing moves. Each leg is planned and certified again when it is sent.
Stop, Hold, Coast, disconnect and the emergency stop (the preempt generation), a motion fault, a trip, torque off or a
disconnect end it at once. The red-line keep-out is the app's, not the bridge's: nothing here applies it.
"""
from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass
from typing import Any, Callable

import CadKinematics as Cad
import ContactStop
from arm_geometry import forward_tip_position, wrist_tip_pitch_degrees

Version = "run-route-v8-dual"
IkJoints = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex")
Gripper = "gripper"
PollS = 0.03
StepGraceS = 5.0
SettleS = 0.4
CertifyUpFront = False  # True: every leg certified before anything moves (6-7 s per route); False: each leg as it is sent
MotionWaitS = 2.0  # a request arriving while the last move settles waits this long before "wait for the arm to stop"
IdleWaitS = 8.0  # before a leg: how long a hold re-arm or a held route resuming is waited for (Run.WaitIdle)
# lib/BasketDrop.ts BasketDropPose.Raw (the right arm, placed by hand 2026-12-04 00:25).
BasketDropRaw = {"shoulder_pan": 2755, "shoulder_lift": 3166, "elbow_flex": 2217, "wrist_flex": 1222}
# CLOSE GATE (lib/AiChain.ts ThreeLegRules.GripperOffFraction): the jaws read within this of where they were sent.
CloseGateOffFraction = 0.05
# EMPTY GRASP (2026-12-11 live run): the soft fingers meet before a full close, so a gentle close on air stalls a few steps
# short (present 616 for a commanded 595: 1.5% of the jaw's 1400-step track) and the bridge calls that a grasp hold.
# Jaws that stopped within this fraction of the full close hold nothing (about 0.3 cm of item between the pads).
EmptyCloseFraction = 0.03
# After a close the next leg waits for the jaws to stop: still within JawsStillSteps for JawsStillS, at most JawsSettleS.
JawsSettleS = 1.0
JawsStillS = 0.15
JawsStillSteps = 2
# SHOW POSE ({"pose": "show"}): display frame, in front of the right arm 14 cm over the desk, the wrist level; in the
# camera's view (about pixel 725, 245) and clear of the body and camera head from a grasp on the desk (sim-checked
# 2026-12-11 for x -13..-8, y 34..38, z 10..14 at pitch 0 and -15).
ShowPointCm = {"x": -10.0, "y": 35.0, "z": 12.0}
ShowPitchDeg = 0.0
GripLevels = ("gentle", "normal")
Roll = "wrist_roll"
WristSettings = ("normal", "flipped")
# A roll within this of the normal (or flipped) roll counts as it (the result's "wrist"; "ready" restores a flipped wrist
# only when the roll is more than WristFlippedDeg from the normal one).
WristTellDeg, WristFlippedDeg = 30.0, 90.0
# PRESS DOWN (2026-12-11, Aaran: "move to a point and then push down (in terms of z position) until it hits the desk or
# after a cutoff of, say, 5 cm"). One contact advance (ContactStop.py: the bridge's own slow, watched tip move, at
# ContactStop.SpeedPercent at most, ended holding where the arm meets something it cannot push) aimed straight down past
# the cutoff, and stopped here, holding, the moment the tip reaches the cutoff. Aimed past it because the advance's stall
# rule only calls a stall with a joint more than ContactStop.StallMinRemainingRaw steps short of the advance's end (nearer
# is the route's own settling): aimed exactly at the cutoff, a desk met in its last centimetre or two would go unseen.
PressDefaultCm, PressMaxCm = 5.0, 6.0
# How far past the cutoff the advance is aimed (cm): the first of these the arm reaches (an advance goes at most
# ContactStop.MaxTravelCm in all).
PressOvershootCm = (2.0, 1.0, 0.0)
# This runner's own watch, behind the advance's: the tip has gone no lower by PressStallCm for PressStallS while sent down:
# contact (the advance's stall rule needs 1 s; the bridge's stall trip, which would coast the arm, 3 s).
PressStallS, PressStallCm = 1.5, 0.05
# After contact the tool comes back up this far (cm), slowly, so it is not left pressing into the desk (0.3 offline came
# back only 0.07: within the route's arrival band).
PressBackOffCm = 0.5
# The cutoff is called this far ahead (s, at the tip's descent speed): the poll, the stop and the arm's braking (offline,
# the brake). Its speed is measured over PressSpeedWindowS, never one poll's jump.
PressStopLeadS, PressSpeedWindowS = 0.05, 0.3
# PRESS LOAD RULE (live 2026-12-11 05:33, display (-4, 36, 0.7) pitch -55: the soft fingers met the desk at about -3.1,
# bent and slid, and the tip went on to -4.69 "progressing", so no position rule saw it; nothing tripped). The press's
# own load rule, on its advance only (PressMonitor; ContactStop.LoadStop, every other advance's, stays off): each watched
# joint's Present_Load (read by the bridge every ContactStop.LoadEveryFrames control frames, about 15 Hz) against its own
# baseline FROZEN over the free descent's first centimetre (readings while the tip has gone PressSkipCm..PressWarmCm down,
# the runner telling the monitor how far, Descended: the start's burst skipped; by time it would be the first 1 to 3 cm at
# the advance's speed, 2 to 4.5 cm/s), not following the load as ContactStop's does (a bending finger's force rises
# slowly and a following baseline would chase it). So a press should start 2 cm or more above what it meets. Contact: any
# watched joint PressRiseUnits or more off its baseline, either sign, PressRiseSamples readings in a row (about 0.13 s).
# 150 units (15 % of stall output) is under the 200 of ContactStop's untuned rule and near the largest deviation free
# advances showed (49..161 over five logged push-ins, 2026-12-03/04, against a following baseline): a stop that comes
# early only means the press stopped early. Every press reports the loads it read (load_trace, against pressed_trace) so
# the figures can be tuned on the arm.
PressLoadJoints = ("shoulder_lift", "elbow_flex", "wrist_flex")
PressSkipCm, PressWarmCm, PressWarmMaxS = 0.2, 0.8, 1.5
PressRiseUnits, PressRiseSamples = 150, 2
# HOLD DOWN (CLANCY DUAL, 2026-12-17: one arm holds a bag down while the other pulls its zipper): a press with "hold": true
# ends where the tool met the item and stays there, pressing with whatever its contact stop left on the joints (the load
# rule stops it about PressRiseUnits over the free descent's load; the soft fingers bent): no PressBackOffCm. The arm holds
# position from then on (its hold, the gravity feedforward), so the hold-down lasts until its next move.
# MOVE BY (CLANCY DUAL): where a push or a hold-down ends is not known when the list is written (that is the point of
# them), so the moves after it cannot be written as positions: a lift written as x, y, z would drive the tool back to
# where the item was thought to be, into it or off it. A move by dx, dy, dz starts from where the arm stands when its
# leg starts: consecutive ones are one leg, anchored once (each adds to the one before, so their errors do not add up),
# solved then (Reanchor) at the pitch the wrist stands at unless one is given, the nearest pitch that reaches otherwise
# (PITCH AUTO). The up-front check solves them from where the plan expects the arm (a press or push: its start).
# PUSH (CLANCY DUAL: two arms squeeze a large item between them; the item's measured width and the left arm's mount are
# each good to about a centimetre, so a squeeze written as positions either misses or overloads): the same contact
# advance along any direction. Its load rule also watches the shoulder pan when the push has a sideways part
# (PushPanAbove of its direction horizontal), since a sideways push loads the pan, not the lift.
PushLoadJoints = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex")
PushPanAbove = 0.3
_Busy = threading.Lock()  # guards _BusyArms
# ONE ROUTE PER ARM, BOTH ARMS AT ONCE (CLANCY DUAL, Aaran 2026-12-17 ~15:45: "a framework that allows Qwen to control both
# arms ... holding down a bag with one arm and then opening the zipper with another arm, or ... grabbing a larger item"):
# each arm has its own route lock, so the right and left arm's /run_route may run at the same time (each a request of its
# own; the bridge's concurrent two-arm motion, TwoArmMotion.py, certifies each leg beside the other arm's route, CAD-exact:
# refused only where they meet in the CAD). A second route on the same arm is still refused "another route is running".
_BusyArms: dict[Any, threading.Lock] = {}
# A leg refused only because the other arm is moving (its route could meet this one's in the CAD, it moved while this leg
# planned, or Arms.json runs one arm at a time) waits up to PeerWaitS for the other arm to stand still, then is sent again
# (WaveDemo's RetryWhen rule), at most PeerRetries times.
PeerRetryWhen = ("which is moving", "while this route planned", "one arm moves at a time", "is moving or about to",
                 "not checked against")
PeerWaitS = 10.0
PeerRetries = 2
# ONE DISPATCH AT A TIME (2026-12-17): the bridge refuses a move while the other arm is "about to move" (its move is being
# checked and planned: bridge_server PeerMotionRefusal, MotionsStarting), and two route threads that send a leg in the
# same 15 to 30 ms (route_timing plan_s) each see the other's and are both refused. So a leg's dispatch (the check, the
# plan and the start: Move() in Run.Send, not the motion itself) takes this lock: the second arm's leg plans as soon as the
# first's has started, beside its now-known route. No stagger between the arms is needed.
_Dispatch = threading.Lock()
# What is left after that is the other arm busy for a moment in a way that is no route (PeerBriefWhen: its hold re-arming
# a sagged joint, a held route about to resume, another client's move being planned): waited out for up to PeerBriefS
# (until it neither moves without a route nor is about to), then sent again, at most PeerBriefRetries times.
PeerBriefWhen = ("is about to move", "is moving without a checked route")
PeerBriefS = 3.0
PeerBriefRetries = 3
# TAKING TURNS (2026-12-17, the hold_and_pull recipe on the fake arms: as both arms let go, the left arm's lift was
# refused "its route could meet the right arm's, which is moving" three legs running, each time the right arm having
# started its next leg while the left waited for it to stand still; one more and its route would have ended): an arm
# whose leg waits for the other arm to stand still is in _ClashWaiting until that leg is sent again, and the other arm's
# next leg lets it go first (Run.YieldToPeers). In a two-arm route such a leg is tried DualPeerRetries times.
_ClashWaiting: set[int] = set()
DualPeerRetries = 6


def BusyLock(Arm) -> threading.Lock:
    """The arm's own route lock (ONE ROUTE PER ARM)."""
    Key = getattr(Arm, "ArmId", None) or id(Arm)
    with _Busy:
        return _BusyArms.setdefault(Key, threading.Lock())


def PeerRefusal(Text: str) -> bool:
    """Whether a refused move was refused only because the other arm is moving (PeerRetryWhen)."""
    return any(Words in (Text or "").lower() for Words in PeerRetryWhen)


def PeerBrief(Text: str) -> bool:
    """Whether a refused move was refused only because the other arm is busy for a moment (PeerBriefWhen)."""
    return any(Words in (Text or "").lower() for Words in PeerBriefWhen)


def Dispatch(Move: Callable[[], tuple[bool, str]]) -> tuple[bool, str]:
    """One of the arm's checked moves sent in its turn (ONE DISPATCH AT A TIME)."""
    with _Dispatch:
        return Move()
# NO PRE-EMPTIVE CONTACT REFUSALS (Aaran 2026-12-14: "just remove all preemptive contact issues and simply do a risk score
# for how likely it is to contact. And if that risk score is decently high, make it more likely to hit emergency stop once
# the motor is detected fault"; that morning every stacking route was refused "moving jaw could contact the basket" at the
# ready pose, the CAD's jaw stale after the wrist was turned half a turn and saved as Home). False: while a route is checked
# and run the arm's collision worlds hold nothing to contact (Frame["NoContact"]: no basket, body, camera head, other arm,
# measured scene or rearward limit), so nothing is refused or re-routed for contact; each waypoint and the leg to it are
# scored instead (RouteRisk: BasketCollision.CollisionWorld.ContactRisk on the full world) and returned as "contact_risk",
# with warnings. A leg whose risk is RiskSensitiveAt or more runs with the bridge's stall trip at RiskStallSeconds
# (Arm.RouteContactRisk, bridge_server CheckMotorProtection). Joint limits, IK reach, the wrist-roll limits, servo
# protection (overload, heat, stall) and Stop / E-stop are not contact checks and stay. True: the refusals as before.
ContactRefusals = False
RiskSensitiveAt = 0.5
RiskWarnAt = 0.25
# The leg to each waypoint is scored at poses along the straight joint-space line from the one before, at most
# RiskStepDeg apart (largest joint travel), at most RiskMaxSamples per leg.
RiskStepDeg = 5.0
RiskMaxSamples = 12


class PressMonitor(ContactStop.Monitor):
    """ContactStop's monitor (the stall rule as it is; its following-baseline load rule only recorded) with the press's
    own load rule (PRESS LOAD RULE) on top, and a trace of every reading."""

    def __init__(Self, *Arguments, **Options) -> None:
        super().__init__(*Arguments, **Options)
        Self.Trace: list[list] = []            # [s since start, load per PressLoadJoints (None: not read)]
        Self.WarmLoads: dict[str, list[float]] = {}
        Self.Frozen: dict[str, float] = {}
        Self.PressOver: dict[str, int] = {}
        Self.PressPeak: dict[str, float] = {}
        Self.PressVerdict: dict[str, Any] | None = None
        Self.Descended = 0.0                   # cm the tip has gone down (set by Run.Press as it watches)
        Self.Joints = PressLoadJoints          # the joints its load rule watches (a sideways push: PushLoadJoints)

    def Load(Self, Now: float, Loads: dict[str, float]) -> dict[str, Any] | None:
        Base = super().Load(Now, Loads)
        After = Now - Self.Started
        Self.Trace.append([round(After, 2), *[None if Loads.get(Joint) is None else int(Loads[Joint]) for Joint in Self.Joints]])
        if not Self.Frozen:
            # The baseline: readings from PressSkipCm to PressWarmCm down (or, on a slow start, up to PressWarmMaxS).
            if Self.Descended < PressSkipCm and After < PressWarmMaxS:
                return Base
            for Joint in Self.Joints:
                if Loads.get(Joint) is not None:
                    Self.WarmLoads.setdefault(Joint, []).append(float(Loads[Joint]))
            if (Self.Descended >= PressWarmCm or After >= PressWarmMaxS) and Self.WarmLoads and \
                    min(len(Values) for Values in Self.WarmLoads.values()) >= 2:
                Self.Frozen = {Joint: sum(Values) / len(Values) for Joint, Values in Self.WarmLoads.items()}
            return Base
        Verdict = None
        for Joint in Self.Joints:
            if Loads.get(Joint) is None or Joint not in Self.Frozen:
                continue
            Rise = float(Loads[Joint]) - Self.Frozen[Joint]
            Self.PressPeak[Joint] = max(Self.PressPeak.get(Joint, 0.0), abs(Rise))
            Self.PressOver[Joint] = Self.PressOver.get(Joint, 0) + 1 if abs(Rise) >= PressRiseUnits else 0
            if Self.PressOver[Joint] >= PressRiseSamples and Verdict is None:
                Verdict = {"cause": "load", "joint": Joint, "load": round(float(Loads[Joint])),
                           "baseline": round(Self.Frozen[Joint]), "rise": round(Rise), "readings": Self.PressOver[Joint]}
        if Verdict is not None and Self.PressVerdict is None:
            Self.PressVerdict = {**Verdict, "after_s": round(After, 3)}
        return Verdict or Base

    def Summary(Self) -> dict[str, Any]:
        return {**super().Summary(), **Self.PressSummary()}

    def PressSummary(Self) -> dict[str, Any]:
        return {"press_baseline": {Joint: round(Value) for Joint, Value in Self.Frozen.items()},
                "press_peak": {Joint: round(Value) for Joint, Value in Self.PressPeak.items()},
                "press_rise_units": PressRiseUnits, "press_load_stop": Self.PressVerdict,
                "load_joints": list(Self.Joints), "load_trace": Self.Trace[-200:]}


@dataclass
class Hooks:
    """What the runner needs of the bridge. Arm(name) -> controller or None; Generation() the preempt generation;
    Blocked() -> why no route may run now (the wave, the bottle demo, a skill run) or None; Enter(generation) /
    Leave() run in the runner's thread around the route (the bridge's command context: a Stop refuses its next move
    under the motor lock, QueuedCommandStale)."""
    Arm: Callable[[str], Any]
    Generation: Callable[[], int]
    Blocked: Callable[[], str | None] = lambda: None
    Enter: Callable[[int], None] = lambda Generation: None
    Leave: Callable[[], None] = lambda: None


class Refused(Exception):
    def __init__(Self, Index: int | None, Reason: str):
        super().__init__(Reason)
        Self.Index, Self.Reason = Index, Reason


class Ended(Exception):
    """The route ends here: StopReason ("stopped", "fault: ...")."""

    def __init__(Self, StopReason: str):
        super().__init__(StopReason)
        Self.StopReason = StopReason


# ---- reading the request --------------------------------------------------------------------------------------------

def Number(Value: Any, What: str, Index: int) -> float:
    try:
        Out = float(Value)
    except (TypeError, ValueError):
        raise Refused(Index, f"{What} must be a number (got {Value!r})") from None
    if not math.isfinite(Out):
        raise Refused(Index, f"{What} must be finite")
    return Out


# "jaws" is the opening between the pads in cm (the app loop's contract, 2026-12-11), converted with the soft gripper's
# profile (AI Controlled WebApp/src/lib/GripperProfile.ts soft): a commanded full close leaves ClosedGapCm, fully open is
# about OpenGapCm. Linear between the two: an approximation of the CAD jaw outlines (GraspPlan.ts JawTipGapCm).
ClosedGapCm, OpenGapCm, MaxJawsCm = 1.06, 11.0, 10.0


def Fraction(Value: Any, Index: int) -> float:
    """A waypoint's "jaws" (cm between the pads, 0..MaxJawsCm) as the gripper's fraction open."""
    Out = Number(Value, "jaws", Index)
    if not 0.0 <= Out <= MaxJawsCm:
        raise Refused(Index, f"jaws must be 0..{MaxJawsCm:g} cm between the pads, got {Out:g}")
    return max(0.0, min(1.0, (Out - ClosedGapCm) / (OpenGapCm - ClosedGapCm)))


def Parse(Waypoints: Any) -> list[dict[str, Any]]:
    """The waypoints as steps: {"Kind": "move" | "open" | "close" | "pose", ...}. Raises Refused on a malformed one."""
    if not isinstance(Waypoints, list) or not Waypoints:
        raise Refused(None, "waypoints must be a non-empty list")
    Steps = []
    for Index, Point in enumerate(Waypoints):
        if not isinstance(Point, dict):
            raise Refused(Index, "each waypoint must be an object")
        Look = bool(Point.get("look_after", False))
        if "sync" in Point:
            # A two-arm route's barrier (DualRoute.py): the arm waits there for the other arm.
            Steps.append({"Kind": "sync", "Name": str(Point["sync"]), "Lockstep": Point.get("lockstep") is True, "Look": False})
        elif "pose" in Point:
            Pose = str(Point["pose"]).lower()
            if Pose == "show":
                # SHOW (Aaran 2026-12-11 21:50): the held item up in front of the camera, the jaws level, then a stop
                # ("show_check") so the app asks Qwen whether it is in the jaws. A move to ShowPointCm (display frame).
                Steps.append({"Kind": "move", "Target": dict(ShowPointCm), "Pitch": ShowPitchDeg, "Jaws": None, "Look": True,
                              "Show": True})
                continue
            if Pose not in ("basket", "ready", "home"):
                raise Refused(Index, f"unknown pose {Point['pose']!r} (basket, ready, home or show)")
            Steps.append({"Kind": "pose", "Pose": Pose, "Look": Look})
        elif "action" in Point:
            Action = str(Point["action"]).lower()
            if Action == "close":
                Grip = str(Point.get("grip", "gentle")).lower()
                if Grip not in GripLevels:
                    raise Refused(Index, f"grip must be gentle or normal (got {Point.get('grip')!r})")
                Steps.append({"Kind": "close", "Grip": Grip, "Look": Look})
            elif Action == "open":
                Steps.append({"Kind": "open", "Jaws": Fraction(Point.get("jaws", MaxJawsCm), Index), "Look": Look})
            elif Action == "press_down":
                MaxCm = Number(Point.get("max_cm", PressDefaultCm), "max_cm", Index)
                if not 0.0 < MaxCm <= PressMaxCm:
                    raise Refused(Index, f"max_cm must be more than 0 and at most {PressMaxCm:g} cm, got {MaxCm:g}")
                Given = [Axis for Axis in ("x", "y", "z", "pitch") if Point.get(Axis) is not None]
                if Given and len(Given) < 4:
                    raise Refused(Index, "press_down's start needs x, y, z and pitch together (or none of them: it "
                                         "presses from where the arm stands)")
                Steps.append({"Kind": "press", "MaxCm": MaxCm, "Look": Look, "Hold": Point.get("hold") is True,
                              "Target": {Axis: Number(Point[Axis], Axis, Index) for Axis in ("x", "y", "z")} if Given else None,
                              "Pitch": Number(Point["pitch"], "pitch", Index) if Given else None})
            elif Action == "push":
                Along = {Axis: Number(Point.get("d" + Axis, 0.0), "d" + Axis, Index) for Axis in ("x", "y", "z")}
                MaxCm = math.sqrt(sum(Value * Value for Value in Along.values()))
                if not 0.2 <= MaxCm <= PressMaxCm:
                    raise Refused(Index, f"a push's dx, dy, dz must be 0.2 to {PressMaxCm:g} cm long together, got {MaxCm:.2f}")
                Steps.append({"Kind": "press", "MaxCm": MaxCm, "Look": Look, "Hold": Point.get("hold") is not False,
                              "Along": Along, "Target": None, "Pitch": None})
            else:
                raise Refused(Index, f"unknown action {Point['action']!r} (close, open, press_down or push)")
        elif "x" not in Point and any(Key in Point for Key in ("dx", "dy", "dz")):
            # MOVE BY: from where the arm stands when its leg starts.
            Steps.append({"Kind": "move", "Rel": {Axis: Number(Point.get("d" + Axis, 0.0), "d" + Axis, Index) for Axis in ("x", "y", "z")},
                          "Target": None, "Pitch": None, "Jaws": None, "Look": Look, "Wrist": None, "PitchAuto": True,
                          "RelPitch": None if Point.get("pitch") is None else Number(Point["pitch"], "pitch", Index)})
        else:
            for Axis in ("x", "y", "z", "pitch"):
                if Axis not in Point:
                    raise Refused(Index, f"a move needs x, y, z and pitch ({Axis} missing)")
            Steps.append({"Kind": "move", "Target": {Axis: Number(Point[Axis], Axis, Index) for Axis in ("x", "y", "z")},
                          "Pitch": Number(Point["pitch"], "pitch", Index),
                          "Jaws": None if Point.get("jaws") is None else Fraction(Point["jaws"], Index), "Look": Look,
                          "Wrist": WristSetting(Point, Index), "PitchAuto": Point.get("pitch_auto") is True})
    return Steps


def WristSetting(Point: dict[str, Any], Index: int) -> str | None:
    """A move's "wrist" (WRIST FLIP): "normal", "flipped" or None (left out: the roll stays as it is)."""
    Value = Point.get("wrist", Point.get("roll"))
    if Value is None:
        return None
    Wrist = str(Value).strip().lower()
    if Wrist not in WristSettings:
        raise Refused(Index, f"waypoint {Index}: wrist must be \"normal\" or \"flipped\" (got {Value!r})")
    return Wrist


def NormalRollDeg(Arm) -> float:
    """The normal wrist roll (IK degrees): Home's (home_preset.json), the roll the routes have always run at."""
    return float(Arm._ik_angle_from_raw(Arm.servos[Roll], Arm.HomeTargets(Arm._load_home())[Roll]))


def RollLimitsDeg(Arm) -> tuple[float, float]:
    """The wrist_roll joint limits (IK degrees, gui_limits.json motor_raw_limits, along the joint's arc)."""
    Servo = Arm.servos[Roll]
    return tuple(sorted((float(Arm._ik_angle_from_raw(Servo, Servo.range_min)),
                         float(Arm._ik_angle_from_raw(Servo, Servo.range_max)))))


def WristRollRaw(Arm, Wrist: str, FromRaw: int, Index: int) -> int:
    """The wrist_roll raw target for a move's "wrist" (WRIST FLIP): normal, or normal +/- 180 deg inside the joint limits
    (the nearer to FromRaw when both are). Raises Refused when none is inside them."""
    Normal, (Low, High) = NormalRollDeg(Arm), RollLimitsDeg(Arm)
    Best = ChooseRollDeg(Wrist, Normal, Low, High, float(Arm._ik_angle_from_raw(Arm.servos[Roll], FromRaw)))
    if Best is None:
        Said = " or ".join(f"{Angle:.1f}" for Angle in RollOptionsDeg(Wrist, Normal))
        raise Refused(Index, f"waypoint {Index}: the {Wrist} wrist (roll {Said} deg) is outside the wrist_roll joint "
                             f"limits ({Low:.1f} to {High:.1f} deg); write this waypoint without \"wrist\": \"{Wrist}\"")
    return int(Arm._ik_raw_from_angle(Arm.servos[Roll], Best))


def RollOptionsDeg(Wrist: str, Normal: float) -> list[float]:
    return [Normal] if Wrist == "normal" else [Normal - 180.0, Normal + 180.0]


def ChooseRollDeg(Wrist: str, Normal: float, Low: float, High: float, From: float) -> float | None:
    """The roll (IK degrees) for a wrist setting: the options inside [Low, High], the nearest to From; None: none is."""
    Inside = [Angle for Angle in RollOptionsDeg(Wrist, Normal) if Low <= Angle <= High]
    return min(Inside, key=lambda Angle: abs(Angle - From)) if Inside else None


def WristOf(Arm, Raw: int) -> str:
    """"normal" or "flipped" (within WristTellDeg of either), else "other": the result's "wrist"."""
    Angle = float(Arm._ik_angle_from_raw(Arm.servos[Roll], Raw))
    Off = abs((Angle - NormalRollDeg(Arm) + 180.0) % 360.0 - 180.0)
    return "normal" if Off <= WristTellDeg else "flipped" if Off >= 180.0 - WristTellDeg else "other"


# ---- the pre-check --------------------------------------------------------------------------------------------------

def Stand(Snapshot, Raw: dict[str, int]) -> None:
    for Name, Value in Raw.items():
        Snapshot.servos[Name].present_raw = int(Value)


def SolveOptions(Snapshot) -> dict[str, Any]:
    Current = Snapshot._current_ik_angles()
    return dict(elbow=Snapshot.elbow_mode, joint_limits=Snapshot._ik_joint_limits(), initial_angles=dict(Current),
                preferred_angles=dict(Current), max_iterations=70)


def SolveMove(Arm, Snapshot, Index: int, Requested: dict[str, float], Pitch: float,
              Shown: dict[str, float] | None = None) -> tuple[dict[str, int], float, dict]:
    """(IK joints' raw targets, error_cm, joint angles) for a tip target from where the snapshot stands: the arm's own CAD
    solver within its joint limits (PlanCartesianMotion's), the first candidate whose servo-step pose is clear of the
    body, basket and other arm (PoseReason). The AI's target and pitch as given. Refused when none is."""
    World = Snapshot.CollisionWorld()
    Reason = World.TargetReason(Requested)
    if Reason:
        raise Refused(Index, f"waypoint {Index}: {Reason}")
    Options = SolveOptions(Snapshot)
    Candidates = Cad.SolveCandidates(Snapshot.arm_geometry, Requested["x"], Requested["y"], Requested["z"],
                                     wrist_pitch_deg=Pitch, **Options)
    Failures = []
    for Candidate in Candidates:
        if not Candidate.get("reachable"):
            continue
        try:
            Targets, Quantized = Snapshot.QuantizeCartesianPose(Candidate["joint_angles_degrees"], Requested, Pitch)
            Reason = World.PoseReason(Quantized)
            if Reason:
                raise ValueError(Reason)
        except ValueError as Error:
            Failures.append(str(Error))
            continue
        Tip = forward_tip_position(Snapshot.arm_geometry, Quantized)
        Error = math.dist([Tip[Axis] for Axis in "xyz"], [Requested[Axis] for Axis in "xyz"])
        return {Name: int(Targets[Name]) for Name in IkJoints}, Error, Quantized
    try:
        Why = Snapshot.EndpointRefusal(Requested, Pitch, Candidates, Failures, World, Options)
    except Exception:
        Why = "; ".join(Failures) or "out of reach (no IK solution within the joint limits)"
    # The numbers as the request wrote them (Shown: its display-frame point), not the model frame's.
    Said = Shown or Requested
    raise Refused(Index, f"waypoint {Index} (x {Said['x']:g}, y {Said['y']:g}, z {Said['z']:g}, pitch "
                         f"{Pitch:g}): {Why}")


def Basket(Arm, Checked: bool) -> None:
    """NO BASKET CHECK FOR A ROUTE'S MOVES (Aaran 2026-12-11 21:25, "the basket check is too safe, just remove it for
    now": the straight descent from a hover to a bill at the desk's front edge clipped the CAD basket every time):
    while a route's moves, opens and closes are checked and sent, the arm's collision worlds leave the basket out
    (bridge_server.ArmFrame Frame["NoBasket"], BasketCollision._NoSurface). The robot body and camera head, the other
    arm, the joint limits and every motion-time stop stay. The named poses (basket, ready, home) keep the basket.
    Execute turns it back on when the route ends, so nothing else the bridge does ever plans without it."""
    Arm.RouteIgnoresBasket = not Checked


def Advisory(Arm, On: bool) -> None:
    """NO PRE-EMPTIVE CONTACT REFUSALS (ContactRefusals): while On, the arm's collision worlds hold nothing to contact
    (bridge_server.ArmFrame Frame["NoContact"]). Execute turns it off when the route ends."""
    Arm.RouteContactAdvisory = bool(On)


def FullWorld(Snapshot):
    """The snapshot's collision world with everything in it (basket, body, camera head, other arm, scene), whatever the
    route's own checks leave out: the world the contact risk is scored on."""
    Saved = {Key: getattr(Snapshot, Key, False) for Key in ("RouteIgnoresBasket", "RouteContactAdvisory")}
    for Key in Saved:
        setattr(Snapshot, Key, False)
    Snapshot.ScoringFullWorld = True  # bridge_server.ArmFrame: keep everything in, even with ContactRefusals off
    try:
        return Snapshot.CollisionWorld()
    finally:
        Snapshot.ScoringFullWorld = False
        for Key, Value in Saved.items():
            setattr(Snapshot, Key, Value)


def Angles(Arm, Raw: dict[str, int]) -> dict[str, float]:
    return {Name: float(Arm._ik_angle_from_raw(Arm.servos[Name], Raw[Name])) for Name in Raw}


def RouteRisk(Arm, World, Steps: list[dict[str, Any]], Start: dict[str, int]) -> list[dict[str, Any]]:
    """Each step's contact risk (CONTACT RISK): the most of its goal pose and the poses along the straight joint-space
    line to it from the step before (Start for the first), on World. Per step: {"index", "risk", "distance_cm", "part",
    "what", "at"} ("at": "goal" or "leg"). Data only."""
    Out = []
    Before = Angles(Arm, Start)
    for Index, Step_ in enumerate(Steps):
        Goal = Step_.get("Goal")
        if not Goal or Step_["Kind"] == "sync":
            Out.append({"index": Index, "risk": 0.0, "distance_cm": None, "part": None, "what": None, "at": None})
            continue
        After = Angles(Arm, Goal)
        Travel = max((abs(After[Name] - Before.get(Name, After[Name])) for Name in After), default=0.0)
        Count = max(1, min(RiskMaxSamples, math.ceil(Travel / RiskStepDeg)))
        Worst = None
        for K in range(1, Count + 1):
            F = K / Count
            Pose = {Name: Before.get(Name, After[Name]) + (After[Name] - Before.get(Name, After[Name])) * F for Name in After}
            Risk = World.ContactRisk(Pose)
            if Worst is None or Risk["risk"] > Worst["risk"]:
                Worst = {**Risk, "at": "goal" if K == Count else "leg"}
        Out.append({"index": Index, **Worst})
        Before = After
    return Out


def RiskSummary(Risks: list[dict[str, Any]]) -> dict[str, Any]:
    """The route's contact_risk: its highest step's risk, every step's, and whether contact refusals were on."""
    Top = max((Each["risk"] for Each in Risks), default=0.0)
    return {"route": round(Top, 3), "sensitive_at": RiskSensitiveAt, "refusals": ContactRefusals,
            "waypoints": [{Key: Each[Key] for Key in ("index", "risk", "distance_cm", "part", "what", "at")} for Each in Risks]}


def RiskWarnings(Risks: list[dict[str, Any]]) -> list[str]:
    Out = []
    for Each in Risks:
        if Each["risk"] < RiskWarnAt:
            continue
        D = Each["distance_cm"]
        Where = (f"{-D:.1f} cm into" if D is not None and D < 0 else f"{D:.1f} cm from") if D is not None else "near"
        Out.append(f"waypoint {Each['index']}: contact risk {Each['risk']:.2f} ({Each['part']} {Where} the {Each['what']} in the CAD"
                   f"{', on the way there' if Each['at'] == 'leg' else ''}): not refused"
                   + (f"; the stall trip is at {RiskStallSecondsText()} on this leg" if Each["risk"] >= RiskSensitiveAt else ""))
    return Out


def RiskStallSecondsText() -> str:
    try:
        import bridge_server
        return f"{bridge_server.RiskStallSeconds:g} s"
    except Exception:
        return "a shorter stall"


def DisplayToModel(Arm, Point: dict[str, float]) -> dict[str, float]:
    """A display-frame point (the app's AI frame, /point_to_object's) in the arm's model frame. The bridge's "visual"
    frame is the display frame with x negated (BridgeController._display_point; SkillRunner.DefaultModelPoint): passing
    a display point to ModelPointFromVisualPoint as it is mirrors it about display x 0 (2026-12-11: the bill at x -4.1
    was approached at +4.1)."""
    # ANOTHER ARM (CLANCY DUAL, 2026-12-17): the display frame is the primary arm's (its WorkspaceOffset); an arm on another
    # mount has its own model frame, the mounts' pan offset away (26.6 cm for the left arm) or where its touch calibration
    # put it. Such an arm answers for itself (bridge_server SecondArmController.DeskToModel / ModelToDesk). Before this a
    # left arm's display-frame waypoint was solved as if it stood on the right arm's mount.
    Own = getattr(Arm, "DeskToModel", None)
    if callable(Own):
        return Own(Point)
    return Arm.ModelPointFromVisualPoint({"x": -float(Point["x"]), "y": float(Point["y"]), "z": float(Point["z"])})


def ModelToDisplay(Arm, Point: dict[str, float]) -> dict[str, float]:
    """DisplayToModel's inverse."""
    Own = getattr(Arm, "ModelToDesk", None)
    if callable(Own):
        return Own(Point)
    Visual = Arm.VisualPointFromModelPoint(Point)
    return {"x": -float(Visual["x"]), "y": float(Visual["y"]), "z": float(Visual["z"])}


def SteepestPitch(Arm, Model: dict[str, float]) -> float | None:
    """The steepest wrist pitch (nearest -90) that reaches a model-frame tip point clear of the body, basket and other
    arm, from where the arm stands; None: none found. Data only: nothing moves."""
    with Arm.lock:
        Snapshot = Arm.PlanningSnapshot()
    Basket(Snapshot, False)  # as the route's moves are checked
    Advisory(Snapshot, not ContactRefusals)
    try:
        SolveMove(Arm, Snapshot, 0, dict(Model), -90.0)
        return -90.0
    except Refused:
        pass
    try:
        return Snapshot.NearestReachablePitch(dict(Model), -90.0, Snapshot.CollisionWorld(), SolveOptions(Snapshot))
    except Exception:
        return None


def ReachFacts(Arm, Center: dict[str, float], TopZ: float | None, LiftCm: float = 10.0) -> dict[str, Any]:
    """CLANCY QUICK's reach facts for an item measured in the display frame (/point_to_object): the pan axis there, the
    item's horizontal distance from it, and the steepest usable wrist pitch at the grasp (the item's mid height) and at
    a lift LiftCm over its top. Facts for the AI, never applied to its numbers."""
    from arm_geometry import forward_joint_positions
    # The display frame is the bridge's visual frame with x negated (bridge_server._display_point, ArmFrames
    # diag(-1, 1, 1)): the right arm's pan axis is at display X about -13.3, not +13.3.
    Axis0 = forward_joint_positions(Arm.arm_geometry, {})[0]
    Pan = ModelToDisplay(Arm, {Axis: float(Axis0[Axis]) for Axis in "xyz"})
    Top = Center["z"] if TopZ is None else float(TopZ)
    Grasp = {"x": Center["x"], "y": Center["y"], "z": (Center["z"] + Top) / 2}
    Lift = {**Grasp, "z": Top + LiftCm}
    return {"frame": "display", "pan_axis_cm": {Axis: round(Pan[Axis], 2) for Axis in "xyz"},
            "distance_cm": round(math.hypot(Center["x"] - Pan["x"], Center["y"] - Pan["y"]), 2),
            "grasp": {"z": round(Grasp["z"], 2), "steepest_pitch": SteepestPitch(Arm, DisplayToModel(Arm, Grasp))},
            "lift": {"z": round(Lift["z"], 2), "steepest_pitch": SteepestPitch(Arm, DisplayToModel(Arm, Lift))}}


def PoseTargets(Arm, Pose: str, Index: int) -> dict[str, int]:
    """A named pose's arm joints (raw), the jaws left out."""
    if Pose == "basket":
        if Arm.MountSide() != "Right":
            raise Refused(Index, "the basket drop pose is the right arm's (placed by hand on it)")
        return dict(BasketDropRaw)
    Home = Arm.HomeTargets(Arm._load_home())
    return {Name: int(Home[Name]) for Name in IkJoints}


def Legs(Steps: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """The steps grouped into the moves the arm runs: "route" (consecutive moves and opens, one waypoint route),
    "close", "pose". A leg ends at any step with look_after."""
    Out: list[dict[str, Any]] = []
    for Index, Step in enumerate(Steps):
        Kind = "route" if Step["Kind"] in ("move", "open") else Step["Kind"]
        # MOVE BY: a run of them is a leg of its own (anchored where the arm stands as it starts); an open goes with either.
        Rel = Step.get("Rel") is not None
        if (Kind == "route" and Out and Out[-1]["Kind"] == "route" and not Out[-1]["Closed"]
                and (Step["Kind"] == "open" or Out[-1]["Rel"] == Rel)):
            Out[-1]["Indices"].append(Index)
        else:
            Out.append({"Kind": Kind, "Indices": [Index], "Closed": Kind != "route", "Rel": Rel})
        if Step["Look"]:
            Out[-1]["Closed"] = True
    return Out


def Check(Arm, Steps: list[dict[str, Any]], Frame: str) -> tuple[list[dict[str, Any]], list[str]]:
    """Plan the whole list from where the arm stands, nothing sent: each step's goal (raw, every servo), each leg
    certified by the arm's own planners. Returns (legs with "Goals" per step, warnings). Raises Refused."""
    Warnings: list[str] = []
    # JAWS AFTER A CLOSE (live 2026-12-11, route 4): a move's "jaws" between a close and the next open would open the
    # jaws and drop what they hold. Ignored, with a warning: only an open action opens them after a close.
    Holding = False
    for Index, Step_ in enumerate(Steps):
        if Step_["Kind"] == "close":
            Holding = True
        elif Step_["Kind"] == "open":
            Holding = False
        elif Step_["Kind"] == "move" and Holding and Step_["Jaws"] is not None:
            Step_["Jaws"] = None
            Warnings.append(f"waypoint {Index}: its jaws were ignored (after the close they would drop the item; "
                            "use an open action to drop it)")
    with Arm.lock:
        Snapshot = Arm.PlanningSnapshot()
        State = {Name: Servo.present_raw for Name, Servo in Arm.servos.items()}
    Begin = dict(State)
    Advisory(Snapshot, not ContactRefusals)
    Jaw = Arm.servos[Gripper]
    for Step_, Index in zip(Steps, range(len(Steps))):
        if Step_["Kind"] == "move" and Step_.get("Wrist"):
            # WRIST FLIP: the roll set before the solve, so the IK, the pose checks and the legs all use it.
            Step_["Roll"] = WristRollRaw(Arm, Step_["Wrist"], State[Roll], Index)
            State = {**State, Roll: Step_["Roll"]}
        elif Step_["Kind"] == "pose" and Step_["Pose"] == "ready" and WristOf(Arm, State[Roll]) != "normal":
            Off = abs((float(Arm._ik_angle_from_raw(Arm.servos[Roll], State[Roll])) - NormalRollDeg(Arm) + 180.0) % 360.0 - 180.0)
            if Off > WristFlippedDeg:
                # Ready brings a flipped wrist back to the normal roll (the next route starts as every route did).
                Step_["Roll"] = WristRollRaw(Arm, "normal", State[Roll], Index)
        Stand(Snapshot, State)
        Basket(Snapshot, Step_["Kind"] == "pose")
        if Step_["Kind"] == "move":
            if Step_.get("Rel") is not None:
                # MOVE BY, checked from where the plan expects the arm; solved again where it stands when sent (Reanchor).
                Tip, Stood = TipAndPitch(Arm, State)
                Base = ModelToDisplay(Arm, Tip) if Frame == "display" else Tip
                Step_["Target"] = {Axis: float(Base[Axis]) + Step_["Rel"][Axis] for Axis in "xyz"}
                Step_["Pitch"] = Stood if Step_["RelPitch"] is None else Step_["RelPitch"]
            Requested = dict(Step_["Target"])
            if Frame == "display" or Step_.get("Show"):
                Requested = DisplayToModel(Arm, Requested)
            Step_["Model"] = Requested
            try:
                Joints, Error, Angles = SolveMove(Arm, Snapshot, Index, Requested, Step_["Pitch"],
                                                  Step_["Target"] if Frame == "display" else None)
            except Refused:
                if not Step_.get("PitchAuto"):
                    raise
                # PITCH AUTO: the nearest pitch that reaches it (None: refused as asked).
                try:
                    Hint = Snapshot.NearestReachablePitch(dict(Requested), Step_["Pitch"], Snapshot.CollisionWorld(),
                                                          SolveOptions(Snapshot))
                except Exception:
                    Hint = None
                if Hint is None:
                    raise
                if Step_.get("Rel") is None:  # a move by takes whatever pitch reaches, unsaid
                    Warnings.append(f"waypoint {Index}: pitch {Step_['Pitch']:g} does not reach it; pitch_auto used {Hint:g}")
                Step_["Pitch"] = float(Hint)
                Joints, Error, Angles = SolveMove(Arm, Snapshot, Index, Requested, Step_["Pitch"],
                                                  Step_["Target"] if Frame == "display" else None)
            Step_["ErrorCm"] = Error
            State = {**State, **Joints}
            if Step_["Jaws"] is not None:
                State[Gripper] = Arm._fraction_to_raw(Jaw, Step_["Jaws"])
        elif Step_["Kind"] == "open":
            # OPEN NEVER CLOSES: never narrower than the jaws before it.
            Asked = Arm._fraction_to_raw(Jaw, Step_["Jaws"])
            Now_ = State[Gripper]
            State = {**State, Gripper: Asked if Arm._raw_to_track_fraction(Jaw, Asked) >= Arm._raw_to_track_fraction(Jaw, Now_) else Now_}
        elif Step_["Kind"] == "close":
            State = {**State, Gripper: Arm._fraction_to_raw(Jaw, 0.0)}
        elif Step_["Kind"] == "press":
            State = CheckPress(Arm, Snapshot, Index, Step_, State, Frame)
        elif Step_["Kind"] == "sync":
            pass  # the arm waits where it stands
        else:
            State = {**State, **PoseTargets(Arm, Step_["Pose"], Index)}
            if Step_.get("Roll") is not None:
                State[Roll] = Step_["Roll"]
            elif Step_["Pose"] == "home":
                State[Roll] = Arm.HomeTargets(Arm._load_home())[Roll]
        Step_["Goal"] = dict(State)
        if Step_["Kind"] not in ("move", "sync"):
            # A jaw action or named pose: its end pose clear of the body, basket and other arm (a move's is SolveMove's).
            Reason = EndPoseReason(Arm, Snapshot, State)
            if Reason:
                raise Refused(Index, f"waypoint {Index}: {Reason}")
    Plan = Legs(Steps)
    if not ContactRefusals:
        # CONTACT RISK: every waypoint and the leg to it scored on the full world (nothing refused for it).
        Stand(Snapshot, Begin)
        Risks = RouteRisk(Arm, FullWorld(Snapshot), Steps, Begin)
        for Step_, Risk in zip(Steps, Risks):
            Step_["Risk"] = Risk
        Warnings = Warnings + RiskWarnings(Risks)
    if not CertifyUpFront:
        # SPEED (2026-12-11: 6-7 s of every route went here, each leg then planned again when sent): the legs are not
        # certified up front. Each is planned and certified by the arm's own planner as it is sent (SendJointMotion,
        # move_servo); a leg refused there stops the route at it ("refused: ...").
        return Plan, Warnings + MoveWarnings(Steps)
    # Each leg certified from where the one before it ends (the snapshot standing there).
    Start = {Name: Servo.present_raw for Name, Servo in Arm.servos.items()}
    for Leg in Plan:
        Stand(Snapshot, Start)
        First = Leg["Indices"][0]
        try:
            if Leg["Kind"] == "pose" or (Leg["Kind"] == "press" and Steps[First]["Target"] is not None):
                Snapshot.PlanMotionRoute({Name: Steps[First]["Goal"][Name] for Name in IkJoints})
            elif Leg["Kind"] == "press":
                pass  # the descent's straight line is certified by the advance itself when it is sent (send_ik)
            elif Steps[First]["Kind"] == "move" and Leg["Kind"] == "route":
                # A route's first move is planned (round anything, as send_ik's), the rest run straight through.
                Snapshot.PlanMotionRoute(dict(Steps[First]["Goal"]))
                if len(Leg["Indices"]) > 1:
                    Stand(Snapshot, Steps[First]["Goal"])
                    Snapshot.PlanWaypointRoute([Steps[Index]["Goal"] for Index in Leg["Indices"][1:]])
            else:
                Snapshot.PlanWaypointRoute([Steps[Index]["Goal"] for Index in Leg["Indices"]])
        except ValueError as Error:
            # Which waypoint: each leg of the route certified on its own from the one before.
            Where, Why = First, str(Error)
            if len(Leg["Indices"]) > 1:
                Stand(Snapshot, Steps[First]["Goal"])
                for Index in Leg["Indices"][1:]:
                    try:
                        Snapshot.PlanWaypointRoute([Steps[Index]["Goal"]])
                    except ValueError as Each:
                        Where, Why = Index, str(Each)
                        break
                    Stand(Snapshot, Steps[Index]["Goal"])
            raise Refused(Where, f"waypoint {Where}: {Why}") from None
        Start = dict(Steps[Leg["Indices"][-1]]["Goal"])
    return Plan, Warnings + MoveWarnings(Steps)


def MoveWarnings(Steps) -> list[str]:
    # No desk or floor check here: a tool point a little under the desk top is the soft fingers pressing into it
    # (Aaran 2026-12-11: scoop low, flat items), never refused for that.
    if not ContactRefusals:
        return ["no pre-emptive contact refusals: contact with the basket, the robot's body and camera head, the other arm "
                "and measured obstacles is scored (contact_risk), not refused; joint limits and reach are still checked"]
    if any(Step_["Kind"] in ("move", "press") for Step_ in Steps):
        return ["checked against the robot's body and camera head, the basket and the other arm only: "
                "the desk and the camera's measured obstacles are not part of this route"]
    return []


def EndPoseReason(Arm, Snapshot, Raw: dict[str, int]) -> str | None:
    """Why a pose (raw, every servo) is not clear of the body, basket and other arm, or None."""
    Angles = {Name: Arm._ik_angle_from_raw(Arm.servos[Name], Raw[Name]) for Name in Raw}
    return Snapshot.CollisionWorld().PoseReason(Angles)


def TipAndPitch(Arm, Raw: dict[str, int]) -> tuple[dict[str, float], float]:
    """The model-frame tip point and wrist pitch of a pose (raw, every servo)."""
    Angles = {Name: Arm._ik_angle_from_raw(Arm.servos[Name], Value) for Name, Value in Raw.items()}
    Tip = forward_tip_position(Arm.arm_geometry, Angles)
    return {Axis: float(Tip[Axis]) for Axis in "xyz"}, float(wrist_tip_pitch_degrees(Arm.arm_geometry, Angles))


def CheckPress(Arm, Snapshot, Index: int, Step_: dict[str, Any], State: dict[str, int], Frame: str) -> dict[str, int]:
    """A press_down's pre-check from State (the pose before it, raw): its start (x, y, z, pitch given: solved as a move)
    and the bottom of its descent (max_cm straight down from the start, the same x, y and pitch) within reach. Returns
    where the press starts (the pose the next step is checked from). Raises Refused."""
    if Step_["Target"] is not None:
        Requested = dict(Step_["Target"])
        if Frame == "display":
            Requested = DisplayToModel(Arm, Requested)
        Step_["Model"] = Requested
        Joints, Step_["ErrorCm"], _ = SolveMove(Arm, Snapshot, Index, Requested, Step_["Pitch"],
                                                Step_["Target"] if Frame == "display" else None)
        State = {**State, **Joints}
    Start, Pitch = TipAndPitch(Arm, State)
    Pitch = Pitch if Step_["Pitch"] is None else Step_["Pitch"]
    Stand(Snapshot, State)
    Step_["Dir"] = Dir = PressDirection(Arm, Step_, Frame)
    try:
        SolveMove(Arm, Snapshot, Index, {Axis: Start[Axis] + Dir[Axis] * Step_["MaxCm"] for Axis in "xyz"}, Pitch)
    except Refused as Why:
        What = "push" if Step_.get("Along") else "press_down"
        How = "along its direction" if Step_.get("Along") else "straight down"
        raise Refused(Index, f"waypoint {Index}: {What} cannot go {Step_['MaxCm']:g} cm {How} from its start "
                             f"(the {'end' if Step_.get('Along') else 'bottom'} is out of reach: {Why.Reason.split(': ', 1)[-1]})") from None
    return State


def PressDirection(Arm, Step_: dict[str, Any], Frame: str) -> dict[str, float]:
    """The unit direction (model frame) a press advances along: straight down, or a push's dx, dy, dz (the request's
    frame; the display frame's x runs against the model's)."""
    Along = Step_.get("Along")
    if not Along:
        return {"x": 0.0, "y": 0.0, "z": -1.0}
    if Frame == "display":
        Zero, Tip = DisplayToModel(Arm, {"x": 0.0, "y": 0.0, "z": 0.0}), DisplayToModel(Arm, Along)
        Along = {Axis: float(Tip[Axis]) - float(Zero[Axis]) for Axis in "xyz"}
    Length = math.sqrt(sum(float(Along[Axis]) ** 2 for Axis in "xyz")) or 1.0
    return {Axis: float(Along[Axis]) / Length for Axis in "xyz"}


def Reanchor(Arm, Steps: list[dict[str, Any]], Indices: list[int], Frame: str) -> None:
    """MOVE BY: a leg of moves by solved from where the arm stands now (their targets, goals and pitches set). Raises
    Ended("refused: ...") when one cannot be reached from here."""
    with Arm.lock:
        Snapshot = Arm.PlanningSnapshot()
        State = {Name: Servo.present_raw for Name, Servo in Arm.servos.items()}
    Advisory(Snapshot, not ContactRefusals)
    Basket(Snapshot, False)
    Tip, Stood = TipAndPitch(Arm, State)
    Base = ModelToDisplay(Arm, Tip) if Frame == "display" else dict(Tip)
    for Index in Indices:
        Step_ = Steps[Index]
        if Step_.get("Rel") is None:
            State = {**State, Gripper: Step_["Goal"][Gripper]}  # an open in the leg: its jaws, the arm as it then is
            Step_["Goal"] = dict(State)
            continue
        Base = {Axis: float(Base[Axis]) + Step_["Rel"][Axis] for Axis in "xyz"}
        Requested = DisplayToModel(Arm, Base) if Frame == "display" else dict(Base)
        Step_["Target"], Step_["Model"] = dict(Base), Requested
        Pitch = Stood if Step_["RelPitch"] is None else Step_["RelPitch"]
        Stand(Snapshot, State)
        try:
            try:
                Joints, Error, _ = SolveMove(Arm, Snapshot, Index, Requested, Pitch, Base if Frame == "display" else None)
            except Refused:
                try:
                    Hint = Snapshot.NearestReachablePitch(dict(Requested), Pitch, Snapshot.CollisionWorld(), SolveOptions(Snapshot))
                except Exception:
                    Hint = None
                if Hint is None:
                    raise
                Pitch = float(Hint)
                Joints, Error, _ = SolveMove(Arm, Snapshot, Index, Requested, Pitch, Base if Frame == "display" else None)
        except Refused as Why:
            raise Ended(f"refused: {Why.Reason}") from None
        Step_["Pitch"], Step_["ErrorCm"] = Pitch, Error
        State = {**State, **Joints}
        Step_["Goal"] = dict(State)


def EndAsPlanned(Arm, Reason: str) -> None:
    """Stop the arm's route, holding, as an end that was planned (a press at its cutoff, or at the contact this runner
    saw): the other arm moving beside it carries on. A plain StopMotion leaves the route "stopped before its end", which
    holds an arm moving beside it too (bridge_server PeersApartConcurrent; with two arms at once the manipulator's
    approach would stop every time the stabilizer's press reached its cutoff)."""
    with Arm.lock:
        Ended_ = getattr(Arm, "RouteEndedAsPlanned", None)
        if callable(Ended_) and Arm.MotionRoute is not None:
            Ended_(Arm.MotionRoute)
        Arm.StopMotion(Reason)


# ---- running --------------------------------------------------------------------------------------------------------

class Run:
    def __init__(Self, Arm, Hooks_: Hooks, Generation: int, SpeedCap: int | None):
        Self.Arm, Self.Hooks, Self.Generation, Self.SpeedCap = Arm, Hooks_, Generation, SpeedCap
        Self.BaseSpeed = SpeedCap       # the route's own speed cap (a lockstep leg may run under it: RunPlan)
        Self.At: int | None = None      # the waypoint the leg being sent is moving to (a stop or refusal is there)
        Self.Reached: list[int] = []    # this leg's waypoints reached so far
        Self.Pressed: dict[str, Any] | None = None  # the press under way (Press), as it stands
        Self.Sync = None                # a two-arm route's link to the other arm (DualRoute.ArmSync), or None

    def Watch(Self) -> None:
        Arm = Self.Arm
        if Self.Hooks.Generation() != Self.Generation:
            raise Ended("stopped")
        if Self.Sync is not None:
            # TWO ARMS, ONE TASK: the other arm's route ended early (a fault, a refused leg, a stop): this one ends too.
            Other = Self.Sync.Stopped()
            if Other:
                raise Ended(Other)
        if not Arm.arm_connected:
            raise Ended("fault: the arm disconnected")
        if getattr(Arm, "MotionFault", None):
            raise Ended(f"fault: {Arm.MotionFault}")
        if getattr(Arm, "ProtectionTrip", None):
            raise Ended(f"fault: protection tripped ({Arm.ProtectionTrip})")
        if not Arm.torque_enabled:
            raise Ended("fault: the arm's torque went off")

    def Send(Self, Move: Callable[[], tuple[bool, str]], Optional: bool = False) -> bool:
        """One of the arm's own checked moves, waited for. A start refused only because the arm still settled from the
        last move while this one planned is tried once more, SettleS later (WaveDemo's rule). A move the arm refuses
        (its planner's certification, nothing sent) ends the route "refused: ..."; Optional: returns False instead."""
        Self.WaitIdle()
        Self.YieldToPeers()
        Sent, Move = Move, lambda: Dispatch(Sent)  # ONE DISPATCH AT A TIME
        Ok, Text = Move()
        if not Ok and Text.lower().startswith("arm moved during planning"):
            Self.Watch()
            time.sleep(SettleS)
            Ok, Text = Move()
        if not Ok and (Self.Busy() or Text.lower().startswith("wait for this motion")):
            # BUSY, NOT REFUSED (live 2026-12-16 04:57:49, the ball dropped): the carry after the lift was held at its
            # start by the route-exit guard (RouteHeld: the route stopped, its resume pending), the leg's fallback was
            # then refused "Wait for this motion to finish" and the route ended mid-carry. A move refused only because
            # the arm is still moving (a hold re-arm, a held route resuming) waits for it to stop, then is sent again.
            Self.WaitIdle()
            Ok, Text = Move()
        Ok, Text = Self.PeerRetry(Move, Ok, Text)
        if not Ok:
            Self.Watch()
            if Optional:
                return False
            raise Ended(f"refused: {Text}")
        Token = (Self.Arm.LastRoute or {}).get("Token")
        Deadline = time.monotonic() + Self.Arm.MotionTimeoutMs / 1000 + StepGraceS
        while True:
            Self.Watch()
            if not (Self.Arm.MotionInProgress() or Self.Arm.RouteResumePending()):
                break
            if time.monotonic() > Deadline:
                Self.Arm.StopMotion("Route took too long")
                raise Ended("fault: the move took too long")
            time.sleep(PollS)
        Last = Self.Arm.LastRoute or {}
        if Last.get("Token") != Token or not Last.get("Done"):
            Self.Watch()
            raise Ended(f"fault: the move did not finish ({Self.Arm.status})")
        return True

    def Busy(Self) -> bool:
        return bool(Self.Arm.MotionInProgress() or Self.Arm.RouteResumePending())

    def PeerRetry(Self, Move: Callable[[], tuple[bool, str]], Ok: bool, Text: str) -> tuple[bool, str]:
        """A leg refused only because of the other arm, sent again: THE OTHER ARM IS MOVING (CLANCY DUAL: its route could
        meet this one's, or one arm moves at a time: wait for it to stand still, PeerRetries times at most), or it is
        busy for a moment (PeerBriefWhen: waited out, PeerBriefRetries times at most)."""
        Tries = Brief = 0
        Most = PeerRetries if Self.Sync is None else DualPeerRetries
        try:
            while not Ok:
                if PeerBrief(Text) and Brief < PeerBriefRetries:
                    Brief += 1
                    Self.WaitPeers(Brief=True)
                elif PeerRefusal(Text) and Tries < Most:
                    Tries += 1
                    _ClashWaiting.add(id(Self.Arm))  # TAKING TURNS: the other arm's next leg waits for this one
                    Self.WaitPeers()
                else:
                    break
                Ok, Text = Move()
        finally:
            _ClashWaiting.discard(id(Self.Arm))
        return Ok, Text

    def YieldToPeers(Self) -> None:
        """TAKING TURNS: while another arm's leg waits for this arm to stand still, this arm's next leg waits for that
        leg to be sent (PeerWaitS at most)."""
        if not _ClashWaiting or id(Self.Arm) in _ClashWaiting:
            return
        Until = time.monotonic() + PeerWaitS
        Peers = getattr(Self.Arm, "PeerArms", lambda: [])
        while time.monotonic() < Until and any(id(Peer) in _ClashWaiting for Peer in Peers()):
            Self.Watch()
            time.sleep(PollS)

    def WaitPeers(Self, Brief: bool = False) -> None:
        """Until every other connected arm stands still (PeerArms), PeerWaitS at most, watching this one; then SettleS.
        Brief: only until none of them moves without a route or is about to move (PeerBriefS at most), then one poll."""
        Until = time.monotonic() + (PeerBriefS if Brief else PeerWaitS)
        Peers = getattr(Self.Arm, "PeerArms", lambda: [])

        def Busy(Peer) -> bool:
            if not Brief:
                return bool(Peer.MotionInProgress() or Peer.RouteResumePending())
            return bool(getattr(Peer, "MotionsStarting", None) or Peer.RouteResumePending()
                        or (Peer.MotionInProgress() and getattr(Peer, "MotionRoute", None) is None))
        while time.monotonic() < Until:
            Self.Watch()
            if not any(Busy(Peer) for Peer in Peers()):
                break
            time.sleep(PollS)
        time.sleep(PollS if Brief else SettleS)

    def WaitIdle(Self) -> None:
        """Until the arm has no motion in progress (a hold re-arm, a held route resuming), at most IdleWaitS: then the
        route ends with a clear fault instead of a refused move."""
        Deadline = time.monotonic() + IdleWaitS
        while Self.Busy():
            Self.Watch()
            if time.monotonic() > Deadline:
                raise Ended(f"fault: the arm was still moving {IdleWaitS:.0f} s after the last move ({Self.Arm.status})")
            time.sleep(PollS)

    def Route(Self, Steps: list[dict[str, Any]], Indices: list[int], Holding: bool = False) -> None:
        """Consecutive moves and opens as one waypoint route. The jaws are left out of the waypoints until one sets them
        (a held object is never squeezed by a move). Holding: an item is held (a close earlier in the route): the first
        open after a straight move opens during that move (BlendRelease). An open already done during the leg before
        (Blended: the basket pose's) is not sent again."""
        Done = [Index for Index in Indices if Steps[Index].get("Blended")]
        Self.Reached.extend(Done)
        Indices = [Index for Index in Indices if not Steps[Index].get("Blended")]
        if not Indices:
            return
        Open = next((K for K, Index in enumerate(Indices) if Steps[Index]["Kind"] == "open"), None)
        if Holding and Open is not None and not BlendPlaceRelease:
            # RELEASE IN PLACE (live 2026-12-16 05:16: the open blended into the move down to the cube reached its 5 cm
            # just as the lift began, the paper ball stayed in the jaws, the way home closed them on it again and it fell
            # into the basket): the moves down, then the open as a gripper move of its own at the release point, waited
            # until the jaws are open, then the rest (the lift) from there.
            if Open:
                Self.Route(Steps, Indices[:Open], Holding)
            # SAG RELIEF (Test Record 4, 05:45:03-06: the release's gripper move was refused "Arm moved during planning
            # (shoulder_lift 3 steps, allowed 2)" while the held arm's hold re-armed 13-15 steps off its hold point):
            # the release and the lift after it allow the arm joints a few steps of drift while they plan.
            with SagRelief(Self.Arm):
                Self.Release(Steps, Indices[Open])
                if Open + 1 < len(Indices):
                    Self.Route(Steps, Indices[Open + 1:], False)
            return
        Arm, Points, Jaws, Rolled = Self.Arm, [], None, False
        for Index in Indices:
            Step_ = Steps[Index]
            if Step_["Kind"] == "open" or (Step_["Kind"] == "move" and Step_["Jaws"] is not None):
                Jaws = Step_["Goal"][Gripper]
            # WRIST FLIP: the roll goes in once a step sets it (before that, as ever, the roll is left where it is).
            Rolled = Rolled or Step_.get("Roll") is not None
            Point = {Name: Step_["Goal"][Name] for Name in IkJoints}
            if Rolled:
                Point[Roll] = Step_["Goal"][Roll]
            if Jaws is not None:
                Point[Gripper] = Jaws
            Points.append(Point)
        Jaw = Arm.servos[Gripper]
        if (Steps[Indices[0]]["Kind"] == "move" and Points[0].get(Gripper) is not None
                and Arm._raw_to_track_fraction(Jaw, Points[0][Gripper]) > Arm._raw_to_track_fraction(Jaw, Jaw.present_raw) + 0.02):
            # SPEED (2026-12-11: the hover leg's 16 stages took 7.5 s with the jaws opening across them): the jaws open
            # first, on their own (about 1 s), where the arm stands; refused there, they open along the move as before.
            Self.Send(lambda: Arm.move_servo(Gripper, Points[0][Gripper], SpeedCap=Self.SpeedCap), Optional=True)
        # Each waypoint sent and the steps it completes.
        Rest = [[Index] for Index in Indices]
        if Holding:
            Points, Rest = BlendRelease(Arm, Steps, Indices, Points, Rest)
        if Steps[Indices[0]]["Kind"] == "move":
            # The first move planned (round anything, as send_ik's), then the rest straight through as one route.
            Self.At = Indices[0]
            Self.Send(lambda: Arm.SendJointMotion(dict(Points[0]), "Route", SpeedCap=Self.SpeedCap))
            Self.Reached.extend(Rest[0])
            Points, Rest = Points[1:], Rest[1:]
        if not Points:
            return
        Self.At = next((Each[0] for Each in Rest if Each), Indices[-1])
        if Self.Send(lambda: Arm.SendJointMotion(dict(Points[-1]), "Route", Waypoints=Points, SpeedCap=Self.SpeedCap),
                     Optional=True):
            Self.Reached.extend(Index for Each in Rest for Index in Each)
            return
        # STRAIGHT LEG REFUSED (live 2026-12-11: the straight joint path from the hover down to the bill clipped the CAD
        # basket though both poses were clear, and the planned move finds a way): each remaining waypoint is sent as its
        # own planned move (round anything, every leg certified by the arm's planner, as the first move's).
        for Each, Point in zip(Rest, Points):
            if Each:
                Self.At = Each[0]
            Self.Send(lambda Point=Point: Arm.SendJointMotion(dict(Point), "Route", SpeedCap=Self.SpeedCap))
            Self.Reached.extend(Each)

    def Release(Self, Steps: list[dict[str, Any]], Index: int) -> None:
        """A held item's open where the arm stands (full strength: no Grip), then until the gripper is within
        ReleaseOpenSteps of its open goal or has stopped moving (at most ReleaseOpenS), then ReleaseDwellS for the item
        to fall clear of the pads before the arm moves on. AT LEAST AS WIDE AS THE PICK (Test Record 2, 05:16: a 5.28 x
        5.47 cm paper ball picked with the jaws at 7.23 cm, released at the 5 cm Qwen asked, stayed on the pads): the open
        goal is the wider of the open's own and the jaws the item was picked with (the last open or move jaws before the
        close)."""
        Arm, Goal = Self.Arm, int(Steps[Index]["Goal"][Gripper])
        Jaw = Arm.servos[Gripper]
        AtBasket = Index > 0 and Steps[Index - 1]["Kind"] == "pose" and Steps[Index - 1]["Pose"] == "basket"
        if ReleaseFullOpen and not AtBasket:
            # FULL OPEN (Aaran 2026-12-16 ~21:50: "Just let it just fully open up the gripper"; Test Record 4: the ball
            # released at 5 cm stayed on the pads twice): a place's release opens the jaws all the way (the top of the
            # gripper's limits), whatever the open asked. The basket drop keeps its own open (the moving jaw meets the
            # body past 7 cm there).
            Goal = int(Arm._fraction_to_raw(Jaw, 1.0))
        Close = next((K for K in range(Index - 1, -1, -1) if Steps[K]["Kind"] == "close"), None)
        Picked = next((Steps[K]["Goal"][Gripper] for K in range(Close - 1, -1, -1) if Steps[K]["Kind"] == "open"
                       or (Steps[K]["Kind"] == "move" and Steps[K]["Jaws"] is not None)), None) if Close is not None else None
        if Picked is not None and not (ReleaseFullOpen and not AtBasket) and Arm._raw_to_track_fraction(Jaw, Picked) > Arm._raw_to_track_fraction(Jaw, Goal):
            Goal = int(Picked)
        Self.At = Index
        Self.Send(lambda: Arm.move_servo(Gripper, Goal, SpeedCap=Self.SpeedCap))
        Deadline = time.monotonic() + ReleaseOpenS
        Last, Since = Jaw.present_raw, time.monotonic()
        while time.monotonic() < Deadline and abs(Jaw.present_raw - Goal) > ReleaseOpenSteps:
            Self.Watch()
            time.sleep(PollS)
            Now_ = Jaw.present_raw
            if abs(Now_ - Last) > JawsStillSteps:
                Last, Since = Now_, time.monotonic()
            elif time.monotonic() - Since >= ReleaseStillS:
                break
        time.sleep(ReleaseDwellS)
        Self.Watch()
        Self.Reached.append(Index)

    def JawsSettle(Self) -> None:
        """After a close: until the gripper has stopped moving (two readings JawsStillSteps apart for JawsStillS), at most
        JawsSettleS."""
        Jaw = Self.Arm.servos[Gripper]
        Deadline = time.monotonic() + JawsSettleS
        Last, Since = Jaw.present_raw, time.monotonic()
        while time.monotonic() < Deadline:
            Self.Watch()
            time.sleep(PollS)
            Now_ = Jaw.present_raw
            if abs(Now_ - Last) > JawsStillSteps:
                Last, Since = Now_, time.monotonic()
            elif time.monotonic() - Since >= JawsStillS:
                return

    def CloseGate(Self) -> str | None:
        Jaw = Self.Arm.servos[Gripper]
        Commanded = Self.Arm._raw_to_track_fraction(Jaw, Jaw.target_raw)
        Present = Self.Arm._raw_to_track_fraction(Jaw, Jaw.present_raw)
        if abs(Present - Commanded) > CloseGateOffFraction:
            return (f"the jaws read {Present:.0%} open before the close, not the {Commanded:.0%} they were set to: "
                    "something pushed them, so the close was not sent")
        return None

    def Present(Self) -> tuple[dict[str, float], float]:
        return TipAndPitch(Self.Arm, {Name: Servo.present_raw for Name, Servo in Self.Arm.servos.items()})

    def Press(Self, Step_: dict[str, Any], Frame: str) -> dict[str, Any]:
        """PRESS DOWN (or a PUSH along Step_["Dir"]) from where the arm stands: one contact advance (send_ik until_contact)
        along the line past the cutoff, watched here every PollS: stopped, holding, at the cutoff (max_cm from the start)
        or when the tip has gone no further for PressStallS; ended by the bridge itself on the advance's contact. On
        contact the tool comes back PressBackOffCm, unless the step holds (HOLD DOWN). Returns the press's result fields;
        Self.Pressed keeps them as they stand (a Stop or a fault mid-press reports how far it got). Raises Ended."""
        Arm, MaxCm = Self.Arm, Step_["MaxCm"]
        Dir = Step_.get("Dir") or {"x": 0.0, "y": 0.0, "z": -1.0}
        Push, Keep = bool(Step_.get("Along")), bool(Step_.get("Hold"))
        What = "push" if Push else "press_down"
        Start, Pitch = Self.Present()
        Pitch = Pitch if Step_["Pitch"] is None else Step_["Pitch"]
        Shown = (lambda Point: ModelToDisplay(Arm, Point)) if Frame == "display" else (lambda Point: Point)
        Gone = lambda Tip: sum((Tip[Axis] - Start[Axis]) * Dir[Axis] for Axis in "xyz")  # cm along the line
        Self.Pressed = {"contact": False, "contact_z_cm": None, "pressed_cm": 0.0, "reason": "stopped before it began",
                        "start_z_cm": round(Shown(Start)["z"], 2)}
        Monitors: list[PressMonitor] = []
        Sideways = math.hypot(Dir["x"], Dir["y"]) > PushPanAbove

        def Watching(*Arguments) -> PressMonitor:
            # The advance's monitor (send_ik builds it as its route starts): ContactStop's with the press's load rule.
            Monitors.append(PressMonitor(*Arguments))
            if Sideways:
                Monitors[-1].Joints = PushLoadJoints
            return Monitors[-1]

        def Sent() -> tuple[bool, str]:
            # Aimed past the cutoff (PressOvershootCm), the farthest the arm reaches within the advance's own travel bound.
            Text = f"the {What}'s straight line could not be planned"
            for Extra in PressOvershootCm:
                Far = MaxCm + max(0.0, min(Extra, ContactStop.MaxTravelCm - 0.05 - MaxCm))
                Target = {**{Axis: Start[Axis] + Dir[Axis] * Far for Axis in "xyz"}, "wrist_pitch": Pitch}
                Ok, Text = Dispatch(lambda: Arm.send_ik(Target=Target, UntilContact=True, ContactMonitor=Watching))
                if Ok or Text.lower().startswith("arm moved during planning") or PeerRefusal(Text) or PeerBrief(Text):
                    return Ok, Text
            return False, Text

        Ok, Text = Sent()
        if not Ok and Text.lower().startswith("arm moved during planning"):
            Self.Watch()
            time.sleep(SettleS)
            Start, _ = Self.Present()
            Ok, Text = Sent()
        Ok, Text = Self.PeerRetry(Sent, Ok, Text)
        if not Ok:
            Self.Watch()
            raise Ended(f"fault: {What}: {Text}")
        Deadline = time.monotonic() + Arm.MotionTimeoutMs / 1000 + StepGraceS
        Farthest, FarthestAt, Why = 0.0, time.monotonic(), None
        Track: list[tuple[float, float]] = []  # (time, cm along the line) over the last PressSpeedWindowS
        Began = Monitors[-1].Started if Monitors else time.monotonic()
        Path: list[list[float]] = []  # [s since the advance started, cm pressed], for tuning against load_trace
        while True:
            Self.Watch()
            Tip, _ = Self.Present()
            At = Gone(Tip)
            Path.append([round(time.monotonic() - Began, 2), round(At, 2)])
            if Monitors:
                Monitors[-1].Descended = max(Monitors[-1].Descended, At)
            Self.Pressed.update(pressed_cm=round(max(0.0, At), 2), reason=f"stopped mid-{'push' if Push else 'press'}",
                                pressed_trace=Path[-200:], **(Monitors[-1].PressSummary() if Monitors else {}))
            if not (Arm.MotionInProgress() or Arm.RouteResumePending()):
                break
            Now = time.monotonic()
            # The tip's speed along the line (cm/s, over the last PressSpeedWindowS), to call the cutoff PressStopLeadS
            # ahead: the stop's own latency.
            Track = [Sample for Sample in Track if Now - Sample[0] <= PressSpeedWindowS] + [(Now, At)]
            Span = Now - Track[0][0]
            Speed = max(0.0, (At - Track[0][1]) / Span) if Span >= PressSpeedWindowS / 2 else 0.0
            if At > Farthest + PressStallCm:
                Farthest, FarthestAt = At, Now
            if At + Speed * PressStopLeadS >= MaxCm:
                Why = "max_cm"
            elif Now - FarthestAt > PressStallS:
                Why = "contact"
            elif Now > Deadline:
                Why = "timeout"
            if Why:
                Name = "Push" if Push else "Press down"
                if Why == "timeout":
                    Arm.StopMotion(f"{Name} took too long")
                else:
                    EndAsPlanned(Arm, f"{Name}: " + ("reached max_cm" if Why == "max_cm" else
                                                     f"no {'further' if Push else 'lower'} for a while: contact"))
                break
            time.sleep(PollS)
        Self.Watch()
        Record = Arm.ContactAdvance or {}
        if Why is None and Record.get("contact"):
            Cause = (f"{Record.get('joint')} made no progress for {Record.get('stalled_s')} s" if Record.get("cause") == "stall"
                     else f"{Record.get('joint')} load rose {Record.get('rise')} over its baseline")
            Why, Said = "contact", f"contact: {Cause}"
        elif Why == "contact":
            Said = f"contact: the tip went no {'further' if Push else 'lower'} for {PressStallS:g} s"
        elif Why == "timeout":
            raise Ended(f"fault: {What} took too long")
        elif Why == "max_cm" or Gone(Self.Present()[0]) >= MaxCm - PressStallCm:
            Why, Said = "max_cm", f"no contact within {MaxCm:g} cm"
        else:
            # The advance ended short of the cutoff without calling it contact (held: the bridge's status says why).
            raise Ended(f"fault: {What} ended {Gone(Self.Present()[0]):.1f} cm {'along' if Push else 'down'}: {Arm.status}")
        Tip, Stood = Self.Present()
        Pressed = round(max(0.0, Gone(Tip)), 2)
        Self.Pressed = {**Self.Pressed, "contact": Why == "contact", "pressed_cm": Pressed, "reason": Said,
                        "contact_z_cm": round(Shown(Tip)["z"], 2) if Why == "contact" else None,
                        "end_z_cm": round(Shown(Tip)["z"], 2), "holding": Keep and Why == "contact",
                        **(Monitors[-1].PressSummary() if Monitors else {})}
        if Push:
            Self.Pressed["contact_cm"] = ({Axis: round(Value, 2) for Axis, Value in Shown(Tip).items()}
                                          if Why == "contact" else None)
        try:
            # For tuning PRESS LOAD RULE on the arm: what the loads did against how far the tip went, in bridge_events.
            Arm.RecordBridgeEvent(What, f"{What}: {Said}, {Pressed:g} cm", None,
                                  {Key: Value for Key, Value in Self.Pressed.items()}, Diagnostic=True)
        except Exception:
            pass
        if Why == "contact" and Keep:
            # HOLD DOWN: it stays where it met the item, pressing.
            Self.Pressed["back_off"] = "not backed off: holding there (hold)"
        elif Why == "contact" and PressBackOffCm > 0:
            # Back off what it met, slowly, straight back along the line at the pitch the wrist stands at (pressed against
            # the desk it may have flexed off the asked one): not left grinding into it.
            with Arm.lock:
                Snapshot = Arm.PlanningSnapshot()
            try:
                Joints, _, _ = SolveMove(Arm, Snapshot, 0, {Axis: Tip[Axis] - Dir[Axis] * PressBackOffCm for Axis in "xyz"}, Stood)
            except Refused as Why_:
                Self.Pressed["back_off"] = f"not backed off: {Why_.Reason}"
            else:
                Cap = ContactStop.SpeedPercent if Self.SpeedCap is None else min(Self.SpeedCap, ContactStop.SpeedPercent)
                Self.Send(lambda: Arm.SendJointMotion(Joints, f"Route: {What} back off", SpeedCap=Cap))
                Self.Pressed["back_off"] = f"backed off {PressBackOffCm:g} cm"
                Self.Pressed["end_z_cm"] = round(Shown(Self.Present()[0])["z"], 2)
        return Self.Pressed


# JAWS WHILE MOVING (Aaran 2026-12-15: "make it so that it opens WHILE it's moving and closes WHILE it's moving before it
# gets near home"; the open jaws left over the basket hit its inside wall on the way back): a release opens the jaws over
# the last BlendFraction of the move into it (the basket pose's planned route, or the straight move down to a place's
# release point), and the ready pose after a release closes them to Home's value over the first BlendFraction of its
# route (bridge_server.BlendGripper, GRIPPER_BLEND_FRACTION). The grasp's own close is unchanged (after arriving, then
# JawsSettle). False: the stop-and-open and the jaws left open until Home, as before.
BlendJaws = True
BlendFraction = 0.4
# RELEASE IN PLACE (live 2026-12-16 05:16, Aaran: "half opened the gripper, but not enough to actually drop anything"):
# a held item's open after a straight move is no longer blended into that move (BlendRelease); it runs where the arm
# stands and is waited for (Run.Release): within ReleaseOpenSteps of its goal, or still for ReleaseStillS, at most
# ReleaseOpenS, then ReleaseDwellS. True: the blended open, as in ae96df5. The basket pose's blended drop and the way
# back's blended close are unchanged.
BlendPlaceRelease = False
ReleaseOpenSteps = 15
ReleaseStillS = 0.3
ReleaseOpenS = 1.5
ReleaseDwellS = 0.3
# FULL OPEN (Aaran 2026-12-16): a held item's release at a place opens the jaws fully (Run.Release). False: the wider of
# the open's own jaws and the pick's (dcc308f).
ReleaseFullOpen = True


class SagRelief:
    """While in it, the arm's "Arm moved during planning" check allows the arm joints a few steps of drift
    (bridge_server PlanningDrift, PLANNING_SAG_RELIEF_RAW) instead of 2: a held arm's hold re-arms move it 13-15 steps."""

    def __init__(Self, Arm):
        Self.Arm = Arm

    def __enter__(Self):
        Self.Was = getattr(Self.Arm, "PlanningSagRelief", False)
        Self.Arm.PlanningSagRelief = True

    def __exit__(Self, *Exc):
        Self.Arm.PlanningSagRelief = Self.Was


def BlendRelease(Arm, Steps, Indices, Points, Rest):
    """Route's points with the first open of a held item merged into the straight move before it: a waypoint on that
    move's line at 1 - BlendFraction (the jaws as they were), then the move's own point with the open's jaws. Not when
    the move is the leg's first (a planned move, not a straight line) or BlendJaws is off. Returns (Points, Rest)."""
    if not BlendJaws:
        return Points, Rest
    for K in range(2, len(Indices)):
        Step_ = Steps[Indices[K]]
        if Step_["Kind"] == "move" and Step_["Jaws"] is not None:
            return Points, Rest  # the jaws were set by a move (ignored after a close): nothing blended
        if Step_["Kind"] != "open":
            continue
        if Steps[Indices[K - 1]]["Kind"] != "move" or any(Steps[Index]["Kind"] == "open" for Index in Indices[:K]):
            return Points, Rest
        Before, At = Points[K - 2], Points[K - 1]
        Split = {}
        for Name, Raw in At.items():
            if Name == Gripper:
                continue
            Servo = Arm.servos[Name]
            if Name not in Before or Before[Name] == Raw:
                Split[Name] = Raw
                continue
            A, B = float(Arm._ik_angle_from_raw(Servo, Before[Name])), float(Arm._ik_angle_from_raw(Servo, Raw))
            Split[Name] = int(Arm._ik_raw_from_angle(Servo, A + (B - A) * (1.0 - BlendFraction)))
        if Gripper in Before:
            Split[Gripper] = Before[Gripper]
        Opened = {**At, Gripper: Points[K][Gripper]}
        Points = Points[:K - 1] + [Split, Opened] + Points[K + 1:]
        Rest = Rest[:K - 1] + [[], Rest[K - 1] + Rest[K]] + Rest[K + 1:]
        return Points, Rest
    return Points, Rest


def GripLoad(Arm) -> float | None:
    Telemetry = (getattr(Arm, "ProtectionTelemetry", None) or {}).get(Gripper) or {}
    Load = Telemetry.get("load")
    return None if Load is None else float(Load)


def Result(Arm, Steps, Index: int, Reached: bool, Actual: bool) -> dict[str, Any]:
    """A waypoint's result: where the arm is (Actual, the leg's end) or where the route passed (its planned goal)."""
    Step_ = Steps[Index]
    if Actual:
        Raw = {Name: Servo.present_raw for Name, Servo in Arm.servos.items()}
    else:
        Raw = Step_["Goal"]
    Angles = {Name: round(Arm._ik_angle_from_raw(Arm.servos[Name], Raw[Name]), 2) for Name in Raw}
    Error = None
    if Step_["Kind"] == "move":
        if Actual:
            Tip = forward_tip_position(Arm.arm_geometry, Angles)
            Error = math.dist([Tip[Axis] for Axis in "xyz"], [Step_["Model"][Axis] for Axis in "xyz"])
        else:
            Error = Step_.get("ErrorCm")
    return {"index": Index, "reached": Reached, "error_cm": None if Error is None else round(Error, 3), "joints_deg": Angles,
            "grip_load": GripLoad(Arm) if Actual else None, "jaws_empty": None,
            "wrist": WristOf(Arm, Raw[Roll]) if Roll in Raw else None}


def Execute(Payload: dict[str, Any], Hooks_: Hooks, Generation: int, Sync=None) -> dict[str, Any]:
    """POST /run_route (the module's docstring). Generation: the preempt generation the request arrived under.
    Sync: a two-arm route's link to the other arm (DualRoute.ArmSync: POST /run_dual), or None. "check_only": true in
    the request: the whole list is checked from where the arm stands and nothing moves ({"ok": true, "checked": true})."""
    Began = time.monotonic()

    def Answer(**Fields) -> dict[str, Any]:
        Base = {"ok": False, "refused": None, "stopped_at": None, "stop_reason": None, "results": [], "warnings": [],
                "version": Version}
        return {**Base, **Fields, "elapsed_s": round(time.monotonic() - Began, 3)}

    if not isinstance(Payload, dict):
        return Answer(refused={"index": None, "reason": "the request must be a JSON object"})
    Name = str(Payload.get("arm") or "right")
    Arm = Hooks_.Arm(Name)
    if Arm is None:
        return Answer(refused={"index": None, "reason": f"no {Name} arm on this bridge"})
    Frame = str(Payload.get("frame") or "model").lower()
    if Frame not in ("model", "display"):
        return Answer(refused={"index": None, "reason": "frame must be model or display"})
    Speed = Payload.get("speed_percent")
    if Speed is not None:
        try:
            Speed = int(max(1, min(100, float(Speed))))
        except (TypeError, ValueError):
            return Answer(refused={"index": None, "reason": "speed_percent must be a number"})
    Blocked = Hooks_.Blocked()
    if Blocked:
        return Answer(refused={"index": None, "reason": Blocked})
    Lock = BusyLock(Arm)
    if not Lock.acquire(blocking=False):
        return Answer(refused={"index": None, "reason": "another route is running"})
    try:
        # A route that just stopped (an empty grasp, look_after) may still be settling: wait for it, up to MotionWaitS.
        Until = time.monotonic() + MotionWaitS
        while (Arm.MotionInProgress() or Arm.RouteResumePending()) and time.monotonic() < Until:
            time.sleep(PollS)
        Problem = Ready(Arm)
        if Problem:
            return Answer(refused={"index": None, "reason": Problem})
        try:
            Steps = Parse(Payload.get("waypoints"))
            Plan, Warnings = Check(Arm, Steps, Frame)
        except Refused as Why:
            return Answer(refused={"index": Why.Index, "reason": Why.Reason})
        if Sync is None and any(Step_["Kind"] == "sync" for Step_ in Steps):
            return Answer(refused={"index": next(Index for Index, Step_ in enumerate(Steps) if Step_["Kind"] == "sync"),
                                   "reason": "a sync waypoint belongs to a two-arm route (POST /run_dual)"})
        Risks = [Step_["Risk"] for Step_ in Steps if "Risk" in Step_]
        if Risks:
            Plain = Answer
            Summary = RiskSummary(Risks)
            print(f"[run_route] contact risk {Summary['route']:.2f} (" + ", ".join(
                f"{Each['index']}: {Each['risk']:.2f}" for Each in Risks if Each["risk"] > 0) + ")", flush=True)

            def Answer(**Fields) -> dict[str, Any]:
                return Plain(contact_risk=Summary, **Fields)
        if Sync is not None:
            # TWO ARMS, ONE TASK: nothing moves until the other arm's list has passed its check too.
            Other = Sync.Checked(Arm, Steps, Plan, Speed)
            if Other:
                return Answer(refused={"index": None, "reason": Other, "peer": True}, warnings=Warnings)
        if Hooks_.Generation() != Generation:
            return Answer(stop_reason="stopped", refused={"index": None, "reason": "Stop was pressed while the route was checked"})
        if Payload.get("check_only") is True:
            return Answer(ok=True, checked=True, warnings=Warnings)
        Hooks_.Enter(Generation)
        Kept = KeepPeersHolding(Arm) if Sync is not None else None
        # A TWO-ARM ROUTE PLANS LONGER (a leg planned beside the other arm's running route takes about half a second, not
        # 15 to 30 ms: TwoArmMotion.RouteMeeting), long enough for a joint that just stopped to settle a few steps:
        # its legs allow that drift while they plan (SagRelief), as a held item's release does.
        Relief = SagRelief(Arm) if Sync is not None else None
        if Relief is not None:
            Relief.__enter__()
        try:
            Advisory(Arm, not ContactRefusals)
            # HELD AT THE START (Test Record 4, 05:45:11 and 05:46:55: the route re-planned after a stop while holding has
            # no close, so its open ran blended into the moves at the asked 5 cm and the ball fell or stayed on the pads):
            # "holding": true (the app's held state) releases in place, as after a close in the route.
            # RELEASED BEFORE IT (stack run 2026-12-17 15:38:11-15:38:17 UTC: the app's lift-away after a release has no
            # open of its own, so ready kept the jaws fully open (1701 raw) and Home closed them to 720 right over the
            # basket rim, the jaw catching it and swinging the pan 82 steps): "released": true closes them on the way.
            return RunPlan(Arm, Hooks_, Generation, Speed, Steps, Plan, Warnings, Answer, Frame,
                           Holding=Payload.get("holding") is True, Released=Payload.get("released") is True, Sync=Sync)
        finally:
            if Relief is not None:
                Relief.__exit__(None, None, None)
            Arm.PeerClashBudget = None
            LetPeersCoast(Kept)
            Basket(Arm, True)
            Advisory(Arm, False)
            Arm.RouteContactRisk = 0.0
            Hooks_.Leave()
    finally:
        Lock.release()


def KeepPeersHolding(Arm) -> tuple[object, list] | None:
    """NO COAST IN A TWO-ARM TASK: while this arm's two-arm route runs, the other arms are not coasted for its close passes
    (bridge_server CoastRefusal reads NoPeerCoast; PeerCoast.py would turn a standing arm's torque off for the length of
    a move that passes within its 24-step margin, and in a two-arm task that arm is holding a bag down, or the item).
    The pass still warns, and a contact in the CAD still refuses. Returns what LetPeersCoast undoes."""
    Token, Peers = object(), []
    for Peer in getattr(Arm, "PeerArms", lambda: [])():
        Held = getattr(Peer, "NoPeerCoast", None)
        if Held is None:
            Held = Peer.NoPeerCoast = set()
        Held.add(Token)
        Peers.append(Peer)
    return Token, Peers


def LetPeersCoast(Kept: tuple[object, list] | None) -> None:
    if Kept is not None:
        for Peer in Kept[1]:
            Peer.NoPeerCoast.discard(Kept[0])


def Ready(Arm) -> str | None:
    if not Arm.arm_connected:
        return f"connect the {Arm.Label()}"
    if not Arm.torque_enabled:
        return f"hold the {Arm.Label()} (torque on)"
    if Arm.MotionFault or Arm.ProtectionTrip or getattr(Arm, "TripsToAcknowledge", None):
        return f"clear the {Arm.Label()}'s fault"
    if Arm.HandGuide is not None or Arm.CalibrationActive:
        return f"end the {Arm.Label()}'s hand guiding or calibration"
    if Arm.MotionInProgress() or Arm.RouteResumePending():
        return f"wait for the {Arm.Label()} to stop moving"
    # ANOTHER ARM'S OWN GATE (bridge_server SecondArmController.MotionGate: its zero pose recorded, its mount confirmed,
    # its servos' Position Correction 0): every move of it is refused there anyway (MotionPreflight); said here, before
    # anything moves, a two-arm route does not start the right arm and then stop it on the left arm's first leg.
    Gate = getattr(Arm, "MotionGate", None)
    if callable(Gate):
        return Gate("move_servo")
    return None


def CarryRetryReason(StopReason: str) -> bool:
    """A carry leg stopped by the arm's own small-deviation guard (live 2026-12-12 17:34: "shoulder_lift left the checked
    basket route by 1 step ... Not resumed: the gripper was still moving"): retried once while holding."""
    Text = StopReason.lower()
    return "left the checked" in Text or "not resumed" in Text


def PoseBlend(Arm, Steps, Plan, Number: int, Holding: bool, Released: bool) -> tuple[tuple[str, int] | None, int | None]:
    """JAWS WHILE MOVING for named pose leg Number: ("end", open raw) when it carries a held item into a release (the
    next leg is an open: the basket drop), with that open's step index; ("start", Home's jaws) for the ready pose after
    a release while the jaws stand wider than that; else (None, None)."""
    if not BlendJaws:
        return None, None
    Step_ = Steps[Plan[Number]["Indices"][-1]]
    Next = Plan[Number + 1] if Number + 1 < len(Plan) else None
    if Holding and Next and Next["Kind"] == "route" and Steps[Next["Indices"][0]]["Kind"] == "open":
        Open = Next["Indices"][0]
        return ("end", int(Steps[Open]["Goal"][Gripper])), Open
    if Released and Step_["Pose"] == "ready":
        Jaw = Arm.servos[Gripper]
        Shut = int(Arm.HomeTargets(Arm._load_home())[Gripper])
        if Arm._raw_to_track_fraction(Jaw, Jaw.present_raw) > Arm._raw_to_track_fraction(Jaw, Shut) + 0.02:
            return ("start", Shut), None
    return None, None


def RunPlan(Arm, Hooks_, Generation, Speed, Steps, Plan, Warnings, Answer, Frame="model", Holding=False,
            Released=False, Sync=None) -> dict[str, Any]:
    Runner = Run(Arm, Hooks_, Generation, Speed)
    Runner.Sync = Sync
    Results: list[dict[str, Any]] = []
    for Step_ in Steps:
        Step_.pop("Blended", None)
    for Number, Leg in enumerate(Plan):
        Indices, Last = Leg["Indices"], Leg["Indices"][-1]
        Runner.At, Runner.Reached = None, []
        if Sync is not None:
            # LOCKSTEP: a leg both arms run together goes at the speed that makes them take the same time (DualRoute),
            # and is dispatched quickly (its check beside the other arm's route: bridge_server PeerClashBudget).
            Runner.SpeedCap = Speed = Sync.LegSpeed(Number, Runner.BaseSpeed)
            Arm.PeerClashBudget = Sync.LegBudget(Number)
        # The basket is checked for the named poses (basket, ready, home: planned routes over it) only.
        Basket(Arm, Leg["Kind"] == "pose")
        # RISK-SCALED PROTECTION: this leg's highest contact risk (its waypoints' and the legs to them) sets how soon the
        # bridge's stall trip acts while it runs (bridge_server CheckMotorProtection, RiskSensitiveAt).
        Arm.RouteContactRisk = max((Steps[Index].get("Risk", {}).get("risk", 0.0) for Index in Indices), default=0.0)
        Retried = False
        try:
            if Leg["Kind"] == "route":
                if Leg.get("Rel"):
                    Runner.At = Indices[0]
                    Runner.WaitIdle()
                    Reanchor(Arm, Steps, Indices, Frame)  # MOVE BY: from where the arm stands now
                try:
                    Runner.Route(Steps, Indices, Holding)
                except Ended as Why:
                    # CARRY RETRY: holding (a close done earlier in this route), a 1-step deviation stop is retried once
                    # from where it stopped (the rest of the leg; its first move planned from here).
                    if not (Holding and CarryRetryReason(Why.StopReason)):
                        raise
                    Retried = True
                    if Arm.arm_connected and Arm.torque_enabled and (Arm.MotionInProgress() or Arm.RouteResumePending()):
                        Arm.StopMotion(f"Route stopped: {Why.StopReason}")
                    time.sleep(SettleS)
                    Runner.Watch()
                    From = Indices.index(Runner.At) if Runner.At in Indices else 0
                    Warnings = Warnings + [f"waypoint {Indices[From]}: retried once while holding ({Why.StopReason})"]
                    Runner.Route(Steps, Indices[From:], Holding)
            elif Leg["Kind"] == "close":
                Gate = Runner.CloseGate()
                if Gate:
                    Results.append({**Result(Arm, Steps, Last, False, True), "reached": False})
                    return Answer(stopped_at=Last, stop_reason=f"fault: close gate: {Gate}", results=Results, warnings=Warnings)
                Step_ = Steps[Last]
                Runner.Send(lambda: Arm.move_servo(Gripper, Step_["Goal"][Gripper], Grip=Step_["Grip"], SpeedCap=Speed))
                # The jaws settled before the next leg (live 2026-12-12 17:34: the carry was stopped and "Not resumed:
                # the gripper was still moving on the route").
                Runner.JawsSettle()
                Holding = True
            elif Leg["Kind"] == "sync":
                Runner.At = Last
                if Sync is not None:
                    Sync.Wait(Steps[Last], Runner.Watch)  # until the other arm is there too (Watch ends it on a stop)
            elif Leg["Kind"] == "press":
                Step_ = Steps[Last]
                if Step_["Target"] is not None:
                    Targets = {Name: Step_["Goal"][Name] for Name in IkJoints}
                    Runner.Send(lambda: Arm.SendJointMotion(Targets, "Route: press_down start", SpeedCap=Speed))
                # A CONTACT ADVANCE STALLS ON PURPOSE (2026-12-17, the lift_together recipe on the fake arms with the live
                # calibration: both pushes met the box and, before either stall rule called it contact (the advance's
                # needs 1 s, this runner's PressStallS 1.5 s), the bridge's stall trip fired on the pan after 1 s, "contact
                # risk 0.54 on this route leg": the hands stood 0.2 cm inside the CAD basket's rim, which put the leg over
                # RiskSensitiveAt and its trip at RiskStallSeconds). PRESS DOWN was designed against the bridge's own 3 s
                # trip. So the advance itself runs with no contact risk on the arm (the 3 s trip; overload, heat and Stop
                # as ever); the move to its start above keeps its own.
                Arm.RouteContactRisk = 0.0
                Runner.Press(Step_, Frame)
            else:
                Step_ = Steps[Last]
                if Step_["Pose"] == "home":
                    Runner.Send(lambda: Arm.SendJointMotion(Arm.HomeTargets(Arm._load_home()), "Route: Home", Home=True,
                                                    SpeedCap=Speed))
                else:
                    Targets = {Name: Step_["Goal"][Name] for Name in IkJoints}
                    if Step_.get("Roll") is not None:
                        Targets[Roll] = Step_["Goal"][Roll]  # ready bringing a flipped wrist back (WRIST FLIP)
                    Blend, Opens = PoseBlend(Arm, Steps, Plan, Number, Holding, Released)
                    try:
                        if not (Blend and Runner.Send(lambda: Arm.SendJointMotion(
                                Targets, f"Route: {Step_['Pose']}", SpeedCap=Speed, GripperBlend=Blend), Optional=True)):
                            Runner.Send(lambda: Arm.SendJointMotion(Targets, f"Route: {Step_['Pose']}", SpeedCap=Speed))
                        elif Opens is not None:
                            Steps[Opens]["Blended"] = True  # opened on the way: the open leg after it is not sent again
                    except Ended as Why:
                        if not (Holding and CarryRetryReason(Why.StopReason)):
                            raise
                        if Arm.arm_connected and Arm.torque_enabled and (Arm.MotionInProgress() or Arm.RouteResumePending()):
                            Arm.StopMotion(f"Route stopped: {Why.StopReason}")
                        time.sleep(SettleS)
                        Warnings = Warnings + [f"waypoint {Last}: retried once while holding ({Why.StopReason})"]
                        Runner.Send(lambda: Arm.SendJointMotion(Targets, f"Route: {Step_['Pose']}", SpeedCap=Speed))
        except Ended as Why:
            if Arm.arm_connected and Arm.torque_enabled and (Arm.MotionInProgress() or Arm.RouteResumePending()):
                Arm.StopMotion(f"Route stopped: {Why.StopReason}")
            # Where it stopped: the waypoint it was moving to (not the leg's first: live 2026-12-11 a refused descent
            # read "waypoint 0" and Qwen kept changing the hover); the leg's waypoints already reached are listed.
            At = Indices[0] if Runner.At is None else Runner.At
            for Index in Runner.Reached:
                if Index != At:
                    Results.append(Result(Arm, Steps, Index, True, False))
            Results.append(Result(Arm, Steps, At, False, True))
            if Leg["Kind"] == "press" and Runner.Pressed is not None:
                Results[-1].update(Runner.Pressed)
            return Answer(stopped_at=At, stop_reason=Why.StopReason, results=Results, warnings=Warnings)
        for Index in Indices:
            Results.append(Result(Arm, Steps, Index, True, Index == Last))
        if any(Steps[Index]["Kind"] == "open" for Index in Indices):
            Released, Holding = Released or Holding, False
        if Leg["Kind"] == "close":
            Released = False
        if Leg["Kind"] == "press":
            Results[-1].update(Runner.Pressed or {})
        if Leg["Kind"] == "close":
            Jaw = Arm.servos[Gripper]
            Shut = Arm._raw_to_track_fraction(Jaw, Jaw.present_raw)
            # Empty only when nothing stopped the jaws (no grasp hold). Jaws that stalled within EmptyCloseFraction of the
            # full close may hold a thin item or nothing (live 2026-12-11 21:35: a folded bill held at 1.12 cm read empty,
            # the route stopped and the arm parked holding it; the soft pads meeting on air stall there too): the route
            # carries on, jaws_empty null (unknown), and the next look tells whether the item went.
            Thin = bool(Jaw.GraspHold) and Shut <= EmptyCloseFraction
            Empty = not Jaw.GraspHold
            Results[-1]["jaws_empty"] = None if Thin else Empty
            Results[-1]["jaws_cm"] = round(ClosedGapCm + Shut * (OpenGapCm - ClosedGapCm), 2)
            Load = getattr(Arm, "GripperLoad", None) or {}
            Results[-1]["grip_load_percent"] = Load.get("percent")
            if Thin:
                Warnings = Warnings + [f"waypoint {Last}: the jaws closed to {Results[-1]['jaws_cm']} cm: a thin item or "
                                       "nothing; carried on (the next look tells)"]
            if Empty:
                # A hint only (Aaran 2026-12-11: never a stop): the show check (or the next look) decides.
                Warnings = Warnings + [f"waypoint {Last}: the jaws closed with nothing stopping them (probably empty)"]
        if Steps[Last]["Look"]:
            Why = "show_check" if Steps[Last].get("Show") else "look_after"
            return Answer(ok=True, stopped_at=Last, stop_reason=Why, results=Results, warnings=Warnings)
    return Answer(ok=True, results=Results, warnings=Warnings)


def PressDown(Payload: Any, Hooks_: Hooks, Generation: int) -> dict[str, Any]:
    """POST /press_down {"arm", "x"?, "y"?, "z"?, "pitch"? (all four or none), "max_cm"?, "frame"?, "speed_percent"?}:
    one press_down waypoint run as a route (Execute), its result fields also at the top level, for manual testing."""
    if not isinstance(Payload, dict):
        return Execute(Payload, Hooks_, Generation)
    Point = {"action": "press_down", **{Key: Payload[Key] for Key in ("x", "y", "z", "pitch", "max_cm") if Key in Payload}}
    Out = Execute({**{Key: Payload[Key] for Key in ("arm", "frame", "speed_percent") if Key in Payload},
                   "waypoints": [Point]}, Hooks_, Generation)
    Press = (Out.get("results") or [{}])[-1]
    return {**Out, **{Key: Press.get(Key) for Key in ("contact", "contact_z_cm", "pressed_cm", "reason")}}
