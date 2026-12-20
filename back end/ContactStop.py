"""THE CONTACT ADVANCE: a tip move that stops, holding, where the arm meets something that resists (2026-11-13, Aaran: "start
by getting to the object's Y level and then pushing into the object to the point where you actually move the object a
little. So you can actually guarantee that the object is resting closest to the gripper, instead of going above and
then down").

The page plans a grasp's push-in (AI Controlled WebApp/src/lib/GraspPlan.ts GraspRules.PushIn): the open jaws come down
short of the object, and one move then takes the tip level along the fingers to a stop a little past the grasp point.
That move is a send_ik with "until_contact": true. The bridge plans and checks its route as any move's, and runs it
- slowly: at SpeedPercent of full speed at most (the throttle's own minimum), whatever the throttle is set to; and
- watched (Monitor, every control frame): the route ends, the arm holding where it is, as soon as it meets something
  that resists. Nothing is latched and nothing coasts: it is the move's planned end, not a fault.

What "resists" can mean on this arm (STS3215 servos, no force sensor):
- STALL: the arm stops making progress. Every moving arm joint's distance to the route's end, added up, has not fallen
  StallProgressRaw steps in StallSeconds, with some joint still more than StallMinRemainingRaw short (nearer than that is
  the route's own settling at its end). That is something the arm cannot push: the desk, a heavy or wedged object. It
  comes well before the bridge's own stall trip (ProtectionStallSeconds, 3 s), which would coast the whole arm.
  The figures are from the arm: over the 269 straight arm routes recorded 2026-10-01..11-13 (route_timing.jsonl, every
  one a free move), the longest a route went without that much progress while more than 40 steps short of its end was
  0.66 s (0.30 s on the 19 with tight waypoints, 0.36 s on the 18 at a throttle of 25 % or less); within 24 to 40 steps
  of their end five of them sat for up to 2.45 s (a joint in stiction as the route settles). So 1 s and 40 steps call
  none of them stalled.
- LOAD (measured on every advance; it ends one only with LoadStop True, and LoadStop is False until the rule is tuned
  on the arm): a moving joint's Present_Load (the duty its servo applies: 0.1 % of its stall output a unit, signed)
  stands RiseUnits or more off its own running baseline for RiseSamples readings in a row. The baseline is the joint's
  load on this very move (a mean over the first WarmupS, then following slowly, BaselineS, and not at all while the load
  is over the threshold), so gravity and friction, which change slowly along a 5 cm advance, are in it. 200 units is a
  fifth of a servo's stall output: about 1.5 N at the tip with the arm 35 cm out, the push a full drink can takes to
  slide.
What neither sees: a light object (an empty tube, a pill bottle, a bag) slides at a few tenths of a newton, under the
servos' own friction. Such an object is simply carried along to the move's target, which is why that target is the
bound: the page never asks for more than its push stop, 1.5 cm past the grasp point. So the object is pushed "a little"
either way, and ends against the gripper.

Why the load rule only records for now: RiseUnits and RiseSamples are from the servos' data sheet and the hand-guiding
law's load tolerance (HandGuide.py load_check_units 140), not from a run on the arm. And this near the desk the planner's
stages are short and each is arrived at (eight of them over the tube's 5 cm), so every stage starts with a burst of drive
that may well stand 200 units off the baseline for a few readings. A free advance stopped early by that would close the
jaws short of the object, on every grasp. So until a few real advances show how far a free move's loads wander and how
high a real contact stands, each advance records what the rule saw (Summary, in the route's timing record and the
state's contact_advance: each joint's baseline, its largest deviation, and load_would_stop: where the rule would have
ended it) and goes on. The stall rule needs no tuning of that kind: its figures are the arm's own.

The page asks for it only from a bridge that reports Version (the state's contact_stop_version); the state's
contact_advance tells how the last one ended (bridge_server.py EndContactAdvance) until the next motion starts.
"""
from __future__ import annotations

from typing import Any

# Reported by /health and the state (contact_stop_version): the page plans a push-in only for a bridge that reports it.
Version = "contact-advance-v1"
# The arm joints a contact advance moves and watches (the wrist roll and the gripper stay where they are).
Joints = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex")
# The route's speed ceiling, percent of full speed (the throttle's own minimum: SetMotionSpeed takes 10 to 100).
SpeedPercent = 10
# The farthest a contact advance's target may be from the tip (cm): the page's push-in is 5 (3.5 short and 1.5 past).
MaxTravelCm = 8.0
# STALL.
StallSeconds = 1.0
StallProgressRaw = 3
StallMinRemainingRaw = 40
# A contact advance's route is one straight run: every waypoint within this many steps of the joint-space line from its
# start to its end, each farther along it than the one before (the planner's stages along the line; a detour is refused).
StraightRaw = 6
# When the planner's route for an advance is not straight (its 6 degree gates went round something), the straight line is
# certified through gates this many degrees apart instead, the coarsest that certifies (bridge_server.py send_ik,
# BasketCollision.py StraightLeg): the same edge check, each edge's box nearer the line itself.
StraightGateDegrees = (3.0, 2.0, 1.5, 1.0, 0.5)
# LOAD. Read every LoadEveryFrames control frames (each read is a bus transaction: four joints at 15 Hz), and recorded.
# LoadStop: whether a load contact ends the advance. False until RiseUnits and RiseSamples are tuned on the arm.
LoadStop = False
LoadEveryFrames = 2
WarmupS = 0.4
BaselineS = 1.0
RiseUnits = 200
RiseSamples = 3
# A joint is watched for load only when the route moves it at least this far.
MovingMinRaw = 12


def StraightRun(Start: dict[str, float], Path: list[dict[str, float]]) -> bool:
    """Whether a route (Start and each waypoint: every joint's position along its track, steps) is one straight run of
    the arm joints: every waypoint on the joint-space line from Start to the last, no nearer the start than the one
    before, and the other joints (the wrist roll, the gripper) where they are."""
    if not Path:
        return False
    End = Path[-1]
    Span = {Name: End[Name] - Start[Name] for Name in Joints}
    Lead = max(Joints, key=lambda Name: abs(Span[Name]))
    if not Span[Lead]:
        return False
    Last = 0.0
    for Point in Path:
        Fraction = (Point[Lead] - Start[Lead]) / Span[Lead]
        if Fraction < Last or Fraction > 1.0 + 1e-9:
            return False
        Last = Fraction
        if any(abs(Point[Name] - (Start[Name] + Fraction * Span[Name])) > StraightRaw for Name in Joints):
            return False
        if any(abs(Point[Name] - Start[Name]) > StraightRaw for Name in Start if Name not in Joints):
            return False
    return True


class Monitor:
    """One contact advance, watched from Started (a monotonic time). Pure: fed the clock and the readings, it changes
    nothing and reads nothing itself."""

    def __init__(Self, Started: float, Target: dict[str, float] | None = None, Pitch: float | None = None) -> None:
        Self.Started = Started
        # Where the advance was sent (the tip target and wrist pitch of its send_ik), for the record of how it ended.
        Self.Target, Self.Pitch = Target, Pitch
        Self.Best: float | None = None      # the least total distance to the route's end seen, and when
        Self.BestAt = Started
        Self.LoadAt = Started               # the last load reading's time
        Self.Frames = 0
        Self.Warm: dict[str, list[float]] = {}
        Self.Baseline: dict[str, float] = {}
        Self.Over: dict[str, int] = {}      # readings in a row over the threshold, by joint
        Self.Peak: dict[str, float] = {}    # the largest deviation from the baseline, by joint
        Self.Readings = 0
        Self.WouldStop: dict[str, Any] | None = None  # the first load contact the rule found, and when (s from Started)

    def Progress(Self, Now: float, Remaining: dict[str, float]) -> dict[str, Any] | None:
        """The stall rule. Remaining: each watched joint's distance to the route's end (steps along its track, >= 0).
        A contact verdict {"cause": "stall", ...}, or None."""
        Total, Longest = sum(Remaining.values()), max(Remaining.values(), default=0.0)
        if Self.Best is None or Total <= Self.Best - StallProgressRaw:
            Self.Best, Self.BestAt = Total, Now
            return None
        if Longest <= StallMinRemainingRaw or Now - Self.BestAt < StallSeconds:
            return None
        Joint = max(Remaining, key=Remaining.get)
        return {"cause": "stall", "joint": Joint, "stalled_s": round(Now - Self.BestAt, 3), "remaining_raw": round(Longest),
                "remaining_total_raw": round(Total)}

    def LoadDue(Self) -> bool:
        """Whether this control frame reads the loads (every LoadEveryFrames frames, the first included), acted on or
        only recorded."""
        Self.Frames += 1
        return (Self.Frames - 1) % LoadEveryFrames == 0

    def Load(Self, Now: float, Loads: dict[str, float]) -> dict[str, Any] | None:
        """The load rule. Loads: the Present_Load just read of each watched joint the route moves (signed duty units;
        a joint whose read failed is left out: no reading is no contact). A contact verdict {"cause": "load", ...} when
        the rule ends advances (LoadStop), else None: what it found is kept either way (Summary's load_would_stop)."""
        Step = max(0.0, Now - Self.LoadAt)
        Self.LoadAt = Now
        Self.Readings += 1
        Warming = Now - Self.Started < WarmupS
        Verdict = None
        for Joint, Load in Loads.items():
            if Warming or Joint not in Self.Baseline:
                Self.Warm.setdefault(Joint, []).append(float(Load))
                Self.Baseline[Joint] = sum(Self.Warm[Joint]) / len(Self.Warm[Joint])
                continue
            Rise = float(Load) - Self.Baseline[Joint]
            Self.Peak[Joint] = max(Self.Peak.get(Joint, 0.0), abs(Rise))
            if abs(Rise) < RiseUnits:
                Self.Over[Joint] = 0
                # The baseline follows the load slowly: gravity and friction change along the way.
                Self.Baseline[Joint] += Rise * min(1.0, Step / BaselineS)
                continue
            Self.Over[Joint] = Self.Over.get(Joint, 0) + 1
            if Self.Over[Joint] >= RiseSamples and Verdict is None:
                Verdict = {"cause": "load", "joint": Joint, "load": round(float(Load)), "baseline": round(Self.Baseline[Joint]),
                           "rise": round(Rise), "readings": Self.Over[Joint]}
        if Verdict is not None and Self.WouldStop is None:
            Self.WouldStop = {**Verdict, "after_s": round(Now - Self.Started, 3)}
        return Verdict if LoadStop else None

    def Summary(Self) -> dict[str, Any]:
        """What the advance's loads did, for the record: each joint's baseline and largest deviation from it (units), and
        the first load contact the rule found (load_would_stop; it ended the advance only where load_stop is true)."""
        return {"speed_percent": SpeedPercent, "load_readings": Self.Readings,
                "load_baseline": {Joint: round(Value) for Joint, Value in Self.Baseline.items()},
                "load_peak": {Joint: round(Value) for Joint, Value in Self.Peak.items()},
                "load_would_stop": Self.WouldStop, "rise_units": RiseUnits, "load_stop": LoadStop}
