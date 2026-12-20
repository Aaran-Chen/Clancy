"""CLANCY DUAL (Aaran 2026-12-17 ~15:45 UTC: "a framework that allows Quan to control both arms in order to do more
advanced tasks (like grabbing, holding down a bag with one arm and then opening the zipper with another arm, or, say,
grabbing a larger item)"; ~15:50: "It needs to be actually efficient and time-effective"): POST /run_dual runs BOTH
arms' waypoint lists as one task.

Request: {"frame": "display" (default here: the AI's desk frame, the same for both arms) | "model",
          "speed_percent": optional, "check_only": optional (true: both lists checked, nothing moves),
          "arms": {"right": {"waypoints": [...], "holding": optional, "released": optional},
                   "left":  {"waypoints": [...], ...}}}
An arm left out, or with an empty list, stays where it is, holding (torque on: a press stays pressed, a grip closed).
Each list is a /run_route list (RouteRunner.py: moves, jaw actions, press_down, push, named poses), plus
  {"sync": "<name>", "lockstep": optional}   a barrier: the arm waits there until the other arm has reached the sync of
                                             the same name. Both lists must name the same syncs in the same order.
                                             lockstep: true: the legs from here to the next sync are one move the two
                                             arms make together (two hands on one item): LOCKSTEP below.

How it runs (each arm's list is RouteRunner.Execute in its own thread: every move is the arm's own checked command):
  - BOTH CHECKED FIRST: each list is checked whole from where its arm stands (IK, reach, joint limits, the contact risk
    score); either refused: nothing moves on either arm, and both refusals come back. So a plan that cannot run costs no
    motion and leaves the desk as the camera saw it.
  - AT THE SAME TIME: between syncs each arm runs its own legs as fast as it would alone. A leg's dispatch (its plan and
    start, 15 to 30 ms) takes its turn (RouteRunner ONE DISPATCH AT A TIME); the motions overlap. The bridge certifies
    each leg beside the other arm's running route (TwoArmMotion.py, CAD-exact: refused only where the two meet in the
    CAD, and then it waits for the other arm and goes after it).
  - SYNC: an arm that reaches a sync first holds there; when the other arrives both go on, a dispatch apart.
  - ONE STOPS, BOTH STOP: an arm whose route ends early (a refused leg, a fault, a trip, Stop) ends the other arm's
    route at once, holding where it is (a hold-down or a two-hand carry never goes on alone). The reply says which arm
    ended first and why ("stopped_by").
  - NO COAST: neither arm is coasted for the other's close pass while the task runs (RouteRunner.KeepPeersHolding).
LOCKSTEP: the two arms' moves between a lockstep sync and the next sync should take the same time, so an item held by
both stays level. Each arm's time for them is estimated as the route monitor does (each stage's longest joint travel at
that joint's ceiling: TwoArmMotion.StageExpectS without its ramp), at LockstepCapPercent of full speed at most; the
faster arm then runs at the speed that makes its time the slower arm's (RouteRunner RunPlan: Sync.LegSpeed). An
estimate, not a servo loop: what holds the item level over a longer move is short stages (a waypoint every few cm) and
the next sync.

Reply: {"ok", "arms": {"right": <the /run_route reply>, "left": ...}, "stopped_by": "right" | "left" | None,
        "stop_reason", "sync": [{"name", "at_s": {arm: s since the start}, "waited_s": {arm: s}}],
        "lockstep": [{"name", "seconds": {arm: estimate}, "speed_percent": {arm: percent}}], "version", "elapsed_s"}.

POST /dual_measure (Measure): every target Qwen pointed at in one call: the item's shape once (PointToObject), the
surface point under the pixel (a zipper pull, a spot on a bag: the item's centre is the wrong place for those), and each
arm's reach facts for both. Data only.

The runner knows the bridge only through RouteRunner's hooks: TestDualRoute.py runs it on the bridge's own controllers
on fake buses.
"""
from __future__ import annotations

import threading
import time
from typing import Any, Callable

import RouteRunner

Version = "run-dual-v1"
Sides = ("right", "left")
# How long an arm's check waits for the other arm's (s): a check is IK and scoring only, well under a second a list.
CheckWaitS = 30.0
# LOCKSTEP: never faster than this percent of full speed (ASSUMED, to tune on the arms: two position loops share one
# item, so their tracking errors pull on it; 40% keeps a 3 cm stage near half a second).
LockstepCapPercent = 40
LockstepMinPercent = 5
# The faster arm's time is matched to within this share of the slower arm's.
LockstepMatch = 0.97
# A leg's check beside the other arm's running route (TwoArmMotion.RouteMeeting) spends up to ClashBudget subdivisions
# (800, about half a second) trying to certify the two apart, and two arms working close never are: so the second arm
# of a pair starts that much after the first. In a lockstep leg that lag tilts the item, and there the arms are close by
# design, moving the same way with the item between them: its check stops at LockstepClashBudget (about 30 ms; a contact
# found in the CAD within it still refuses the leg). Every other leg keeps the bridge's own budget (ClashBudget None).
LockstepClashBudget = 40
ClashBudget: int | None = None


class Shared:
    """What the two arms' route threads share: who has checked, who has ended, how far each has come."""

    def __init__(Self, Active: list[str]):
        Self.Lock = threading.Condition()
        Self.Active = list(Active)
        Self.Began = time.monotonic()
        Self.Checked: dict[str, dict[str, Any]] = {}
        Self.Verdict: dict[str, str | None] | None = None   # per arm: why it may not start (set once, for both)
        Self.Ended: dict[str, dict[str, Any]] = {}
        Self.At = {Side: 0 for Side in Active}               # syncs reached
        Self.Stop: tuple[str, str] | None = None             # (arm, why): the first route that ended early
        Self.Speeds: dict[str, dict[int, int]] = {}                # per arm: {leg number: lockstep speed percent}
        Self.Barriers: list[dict[str, Any]] = []
        Self.Lockstep: list[dict[str, Any]] = []

    def End(Self, Side: str, Reply: dict[str, Any]) -> None:
        with Self.Lock:
            Self.Ended[Side] = Reply
            if not Reply.get("ok") and Self.Stop is None and not (Reply.get("refused") or {}).get("peer"):
                Self.Stop = (Side, EarlyEnd(Reply))
            Self.Lock.notify_all()


def EarlyEnd(Reply: dict[str, Any]) -> str:
    """Why a route ended early, in a few words."""
    Refused = Reply.get("refused")
    if Refused:
        Where = "" if Refused.get("index") is None else f" at waypoint {Refused['index']}"
        return f"refused{Where}: {Refused.get('reason')}"
    return str(Reply.get("stop_reason") or Reply.get("error") or "it did not finish")


def SyncNames(Steps: list[dict[str, Any]]) -> list[str]:
    return [Step_["Name"] for Step_ in Steps if Step_["Kind"] == "sync"]


class ArmSync:
    """One arm's link to the other (RouteRunner.Execute's Sync)."""

    def __init__(Self, Shared_: Shared, Side: str):
        Self.Shared, Self.Side = Shared_, Side

    def Others(Self) -> list[str]:
        return [Side for Side in Self.Shared.Active if Side != Self.Side]

    def Checked(Self, Arm, Steps, Plan, Speed) -> str | None:
        """This arm's list passed its check. Waits for the other arm's; why this route may not start, or None."""
        S = Self.Shared
        with S.Lock:
            S.Checked[Self.Side] = {"Arm": Arm, "Steps": Steps, "Plan": Plan, "Speed": Speed}
            S.Lock.notify_all()
            Until = time.monotonic() + CheckWaitS
            while S.Verdict is None and not all(Side in S.Checked or Side in S.Ended for Side in S.Active):
                Left = Until - time.monotonic()
                if Left <= 0:
                    # Neither arm starts: the arm still checking gets the same answer when it comes here.
                    Why = "the other arm's route was still being checked after {:.0f} s: nothing moved".format(CheckWaitS)
                    S.Verdict = {Side: Why for Side in S.Active}
                    break
                S.Lock.wait(min(Left, 0.05))
            if S.Verdict is None:
                S.Verdict = Verdict(S)
                if not any(S.Verdict.values()):
                    try:
                        S.Speeds, S.Lockstep = LockstepSpeeds(S.Checked)
                    except Exception as Exc:  # an estimate that fails leaves each arm at its own speed
                        S.Speeds, S.Lockstep = {}, [{"error": f"{type(Exc).__name__}: {Exc}"}]
            return S.Verdict.get(Self.Side)

    def Stopped(Self) -> str | None:
        Stop = Self.Shared.Stop
        if Stop is None or Stop[0] == Self.Side:
            return None
        return f"stopped: the {Stop[0]} arm's route ended early ({Stop[1]})"

    def LegSpeed(Self, Number: int, Speed: int | None) -> int | None:
        return Self.Shared.Speeds.get(Self.Side, {}).get(Number, Speed)

    def LegBudget(Self, Number: int) -> int | None:
        """The leg's budget for its check beside the other arm's route (None: the bridge's own)."""
        return LockstepClashBudget if Number in Self.Shared.Speeds.get(Self.Side, {}) else ClashBudget

    def Wait(Self, Step_: dict[str, Any], Watch: Callable[[], None]) -> None:
        """This arm is at its next sync: until every other arm is there too. Watch (the runner's) raises on a stop."""
        S = Self.Shared
        with S.Lock:
            S.At[Self.Side] += 1
            Index = S.At[Self.Side]
            Arrived = time.monotonic()
            while len(S.Barriers) < Index:
                S.Barriers.append({"name": Step_["Name"], "at_s": {}, "waited_s": {}})
            S.Barriers[Index - 1]["at_s"][Self.Side] = round(Arrived - S.Began, 3)
            S.Lock.notify_all()
        while True:
            Watch()
            with S.Lock:
                # An arm that ended as planned has no more syncs to reach (its list was the shorter one in moves only).
                if all(S.At[Side] >= Index or (Side in S.Ended and S.Ended[Side].get("ok")) for Side in Self.Others()):
                    S.Barriers[Index - 1]["waited_s"][Self.Side] = round(time.monotonic() - Arrived, 3)
                    return
                S.Lock.wait(RouteRunner.PollS)


def Verdict(S: Shared) -> dict[str, str | None]:
    """Once every arm has checked or ended: per arm, why its route may not start (None: it may). The other arm's refusal
    refuses this one too, and the two lists must share their syncs."""
    Out: dict[str, str | None] = {Side: None for Side in S.Active}
    for Side in S.Active:
        if Side not in S.Checked:
            Why = EarlyEnd(S.Ended[Side])
            for Other in S.Active:
                if Other != Side and Other in S.Checked:
                    Out[Other] = f"the {Side} arm's route was {Why}; nothing moved on either arm"
    if any(Out.values()) or len(S.Checked) < 2:
        return Out
    Names = {Side: SyncNames(S.Checked[Side]["Steps"]) for Side in S.Active}
    First, Second = S.Active[0], S.Active[1]
    if Names[First] != Names[Second]:
        Why = (f"the two arms' sync points differ ({First}: {', '.join(Names[First]) or 'none'}; {Second}: "
               f"{', '.join(Names[Second]) or 'none'}): both lists need the same syncs in the same order; nothing moved")
        return {Side: Why for Side in S.Active}
    for Side in S.Active:
        if any(Step_.get("Look") for Step_ in S.Checked[Side]["Steps"]):
            Why = f"the {Side} arm's list has a look_after or show pose: a two-arm route runs to its end; nothing moved"
            return {Each: Why for Each in S.Active}
    return Out


def Segments(Steps, Plan) -> list[dict[str, Any]]:
    """The legs between syncs: [{"Name" (the sync before it; None before the first), "Lockstep", "Legs": [leg number],
    "Moves": [step index]}]."""
    Out = [{"Name": None, "Lockstep": False, "Legs": [], "Moves": []}]
    for Number, Leg in enumerate(Plan):
        if Leg["Kind"] == "sync":
            Step_ = Steps[Leg["Indices"][-1]]
            Out.append({"Name": Step_["Name"], "Lockstep": bool(Step_.get("Lockstep")), "Legs": [], "Moves": []})
            continue
        Out[-1]["Legs"].append(Number)
        Out[-1]["Moves"] += [Index for Index in Leg["Indices"] if Steps[Index]["Kind"] == "move"]
    return Out


def MoveSeconds(Arm, Steps, Moves: list[int], Percent: float) -> float:
    """How long the moves take at Percent of full speed, as the route monitor expects (each stage's longest joint travel
    at that joint's ceiling), ramps left out."""
    Ceilings = Arm.MotionSpeedCeilings(Percent)
    Total = 0.0
    for Index in Moves:
        Goal, Before = Steps[Index]["Goal"], Steps[Index - 1]["Goal"] if Index else None
        if Before is None:
            continue
        Total += max((abs(Arm._slider_track_pos(Arm.servos[Name], Goal[Name]) - Arm._slider_track_pos(Arm.servos[Name], Before[Name]))
                      / max(1.0, float(Ceilings[Name])) for Name in RouteRunner.IkJoints), default=0.0)
    return Total


def LockstepSpeeds(Checked: dict[str, dict[str, Any]]) -> tuple[dict[str, dict[int, int]], list[dict[str, Any]]]:
    """LOCKSTEP: per arm, {leg number: speed percent} for the legs both arms run together, and what was estimated."""
    Speeds: dict[str, dict[int, int]] = {Side: {} for Side in Checked}
    Log: list[dict[str, Any]] = []
    if len(Checked) != 2:
        return Speeds, Log
    Parts = {Side: Segments(Each["Steps"], Each["Plan"]) for Side, Each in Checked.items()}
    A, B = list(Checked)
    for Number in range(1, min(len(Parts[A]), len(Parts[B]))):
        if not (Parts[A][Number]["Lockstep"] or Parts[B][Number]["Lockstep"]):
            continue
        Base, Seconds = {}, {}
        for Side in (A, B):
            Arm, Speed = Checked[Side]["Arm"], Checked[Side]["Speed"]
            Base[Side] = min(LockstepCapPercent, int(Arm.RouteSpeedPercent(Speed)))
            Seconds[Side] = MoveSeconds(Arm, Checked[Side]["Steps"], Parts[Side][Number]["Moves"], Base[Side])
        Slow = A if Seconds[A] >= Seconds[B] else B
        Fast = B if Slow == A else A
        Cap = Base[Fast]
        if Seconds[Slow] > 0 and Seconds[Fast] > 0:
            Arm = Checked[Fast]["Arm"]
            while Cap > LockstepMinPercent and MoveSeconds(Arm, Checked[Fast]["Steps"], Parts[Fast][Number]["Moves"], Cap) < LockstepMatch * Seconds[Slow]:
                Cap -= 1
            Seconds[Fast] = MoveSeconds(Arm, Checked[Fast]["Steps"], Parts[Fast][Number]["Moves"], Cap)
        Percent = {Slow: Base[Slow], Fast: Cap}
        for Side in (A, B):
            for Leg in Parts[Side][Number]["Legs"]:
                Speeds[Side][Leg] = Percent[Side]
        Log.append({"name": Parts[A][Number]["Name"], "seconds": {Side: round(Seconds[Side], 3) for Side in (A, B)},
                    "speed_percent": Percent})
    return Speeds, Log


def Execute(Payload: Any, Hooks_: RouteRunner.Hooks, Generation: int) -> dict[str, Any]:
    """POST /run_dual (the module's docstring). Generation: the preempt generation the request arrived under."""
    Began = time.monotonic()

    def Answer(**Fields) -> dict[str, Any]:
        Base = {"ok": False, "arms": {}, "stopped_by": None, "stop_reason": None, "refused": None, "sync": [], "lockstep": [],
                "version": Version, "run_route_version": RouteRunner.Version}
        return {**Base, **Fields, "elapsed_s": round(time.monotonic() - Began, 3)}

    if not isinstance(Payload, dict) or not isinstance(Payload.get("arms"), dict):
        return Answer(refused={"arm": None, "reason": 'the request must be {"arms": {"right": {"waypoints": [...]}, "left": {...}}}'})
    Unknown = [Name for Name in Payload["arms"] if Name not in Sides]
    if Unknown:
        return Answer(refused={"arm": None, "reason": f"unknown arm {Unknown[0]!r} (right or left)"})
    Lists: dict[str, dict[str, Any]] = {}
    for Side in Sides:
        Entry = Payload["arms"].get(Side)
        if Entry is None:
            continue
        if not isinstance(Entry, dict) or not isinstance(Entry.get("waypoints", []), list):
            return Answer(refused={"arm": Side, "reason": f'the {Side} arm needs {{"waypoints": [...]}}'})
        if Entry.get("waypoints"):
            Lists[Side] = Entry
    if not Lists:
        return Answer(refused={"arm": None, "reason": "no waypoints for either arm"})
    for Side in Lists:
        if Hooks_.Arm(Side) is None:
            return Answer(refused={"arm": Side, "reason": f"no {Side} arm on this bridge"})
    Active = [Side for Side in Sides if Side in Lists]
    if len(Active) == 1:
        # One arm works while the other holds: syncs it alone names are passed at once.
        pass
    Shared_ = Shared(Active)
    Frame = Payload.get("frame") or "display"

    def Side_(Side: str) -> None:
        Entry = Lists[Side]
        Request = {"arm": Side, "frame": Frame, "waypoints": Entry["waypoints"],
                   **{Key: Entry[Key] for Key in ("holding", "released") if Key in Entry},
                   **{Key: Payload[Key] for Key in ("speed_percent", "check_only") if Key in Payload}}
        try:
            Reply = RouteRunner.Execute(Request, Hooks_, Generation, Sync=ArmSync(Shared_, Side))
        except Exception as Exc:  # a route thread never dies silently: the other arm must stop
            Reply = {"ok": False, "refused": None, "stopped_at": None, "stop_reason": f"fault: {type(Exc).__name__}: {Exc}",
                     "results": [], "warnings": [], "version": RouteRunner.Version}
        Shared_.End(Side, Reply)

    Threads = [threading.Thread(target=Side_, args=(Side,), name=f"so101-dual-{Side}", daemon=True) for Side in Active]
    for Thread in Threads:
        Thread.start()
    for Thread in Threads:
        Thread.join()
    Stop = Shared_.Stop
    Replies = dict(Shared_.Ended)
    Refusals = {Side: Reply["refused"] for Side, Reply in Replies.items() if Reply.get("refused")}
    return Answer(ok=all(Reply.get("ok") for Reply in Replies.values()) and len(Replies) == len(Active), arms=Replies,
                  stopped_by=None if Stop is None else Stop[0], stop_reason=None if Stop is None else Stop[1],
                  refused=Refusals or None, checked=bool(Payload.get("check_only") is True and not Refusals) or None,
                  sync=Shared_.Barriers, lockstep=Shared_.Lockstep)


# ---- measuring ------------------------------------------------------------------------------------------------------

def Measure(Payload: Any, Hooks_: RouteRunner.Hooks, Item: Callable[[dict[str, Any]], dict[str, Any]],
            Point: Callable[[dict[str, Any]], dict[str, Any]]) -> dict[str, Any]:
    """POST /dual_measure: {"seq"?, "mirrored"?, "image_width"?, "image_height"?, "targets": [{"label", "u", "v",
    "kind"?: "item" (default) | "spot"}]}. Item(request) is /point_to_object's measure, Point(request) the surface point
    under a capture pixel (/depthcam/point). Per target: {"label", "kind", "item": the measure (or its failure),
    "point_cm": the surface point (display frame) or None, "reach": {arm: RouteRunner.ReachFacts or {"error"}}}; a
    spot's reach is taken at its surface point, an item's at its centre. Also "ready": per arm the bridge has, None
    when a route may start on it now, else why not (RouteRunner.Ready: not connected, torque off, a fault, moving), so
    the planner knows which arms it has before it plans; "targets": [] asks only that. Data only: nothing moves."""
    Began = time.monotonic()
    if not isinstance(Payload, dict) or not isinstance(Payload.get("targets"), list):
        return {"ok": False, "reason": 'the request must be {"targets": [{"label", "u", "v"}]}', "targets": []}
    Common = {Key: Payload[Key] for Key in ("seq", "mirrored", "image_width", "image_height") if Payload.get(Key) is not None}
    Arms = {Side: Hooks_.Arm(Side) for Side in Sides}
    Out = []
    for Target in Payload["targets"]:
        Target = Target if isinstance(Target, dict) else {}
        Kind = "spot" if str(Target.get("kind") or "item").lower() == "spot" else "item"
        Entry: dict[str, Any] = {"label": str(Target.get("label") or ""), "kind": Kind, "item": None, "point_cm": None, "reach": {}}
        Request = {**Common, "u": Target.get("u"), "v": Target.get("v")}
        try:
            Entry["item"] = Item(dict(Request))
        except Exception as Exc:
            Entry["item"] = {"ok": False, "reason": f"measure failed: {type(Exc).__name__}: {Exc}"}
        try:
            Under = Point(dict(Request))
            if isinstance(Under, dict) and Under.get("ok") and Under.get("display_cm"):
                Entry["point_cm"] = Under["display_cm"]
            elif isinstance(Under, dict):
                Entry["point_error"] = Under.get("error") or "no calibrated point"
        except Exception as Exc:
            Entry["point_error"] = f"{type(Exc).__name__}: {Exc}"
        Measured = Entry["item"] if isinstance(Entry["item"], dict) and Entry["item"].get("ok") else None
        if Kind == "spot" and Entry["point_cm"]:
            Center, Top = dict(Entry["point_cm"]), None
        elif Measured and Measured.get("center_cm") and not Measured.get("in_basket"):
            Center, Top = Measured["center_cm"], Measured.get("top_z_cm")
        elif Entry["point_cm"]:
            Center, Top = dict(Entry["point_cm"]), None
        else:
            Center = None
        for Side, Arm in Arms.items():
            if Arm is None or Center is None:
                continue
            try:
                # A spot is worked on where it is (a pull along the desk), so its "lift" is asked 5 cm over it.
                Entry["reach"][Side] = RouteRunner.ReachFacts(Arm, Center, Top, **({"LiftCm": 5.0} if Top is None else {}))
            except Exception as Exc:
                Entry["reach"][Side] = {"error": f"{type(Exc).__name__}: {Exc}"}
        Entry["ok"] = Center is not None
        Out.append(Entry)
    Ready = {}
    for Side, Arm in Arms.items():
        if Arm is not None:
            try:
                Ready[Side] = RouteRunner.Ready(Arm)
            except Exception as Exc:
                Ready[Side] = f"{type(Exc).__name__}: {Exc}"
    return {"ok": True, "targets": Out, "arms": [Side for Side, Arm in Arms.items() if Arm is not None], "ready": Ready,
            "version": Version, "elapsed_ms": round((time.monotonic() - Began) * 1000)}
