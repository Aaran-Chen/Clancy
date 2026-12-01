"""THE BOTTLE DEMO'S RUNNER (Aaran 2026-11-17: "open the water bottle"; "run the whole bounded sequence from one press,
every step still bridge-checked, Stop/e-stop always work"). BottleDemo.PlanStance plans it; this runs it, step by step,
through each arm's own checked commands and nothing else:

- a move is the arm's SendJointMotion (a planned route, or with Waypoints a route through the plan's poses, certified
  stage by stage: PlanWaypointRoute), so the basket, the body, the other arm, the desk and the bottle (DemoSolids, the
  held bottle as DemoCarried), the slider limits, the motor protection, the route monitor and both arms' checks against
  each other all apply as to any move, and a move they refuse ends the demo;
- a gripper move is move_servo; a close must end in a grasp hold (the jaws stopped on the bottle or the cap);
- the squeeze is SetGraspSqueeze (bridge_server DemoSqueezeRaw: under the servo's own overload limit, eased on any Stop,
  and on its own after DemoSqueezeMaxS), on both grippers only while the left twists;
- every step waits for its route to end as planned (LastRoute "Done"); anything else (a hold, a fault, a trip, a lag)
  ends the demo with both arms held where they are (StopMotion), the squeeze eased;
- Stop, Hold, Coast, disconnect and the emergency stop all bump the bridge's preempt generation: the runner sees it at
  once (and its next move is refused under the motor lock anyway, QueuedCommandStale), and ends.

Two presses, because the bottle goes in by hand: "place" folds the left arm out of the way (BottleDemo.LeftRest: where
the plan checked the right's moves against it) and moves the right arm's open jaws to where the bottle stands on the
desk (Aaran stands it in them, against the fixed finger); "start" runs everything else (and the placing first when the
jaws are not there: a bottle already standing where they go, the AI's "open the water bottle"): the right closes on it,
lifts it, holds it up to the left tilted onto the left wrist's axis; the left comes down its axis onto the cap and
ratchets (close, squeeze both, twist RatchetDegrees about the cap's axis, ease, judge, open, turn back) until the cap
comes free (BottleDemo.CapFree), lifts it away and folds back holding it; the right stands the bottle back on the desk,
opens and backs off. It refuses to start until the left arm's mount is touch-calibrated (MountCalibration).

The runner knows the arms only through the hooks the bridge gives it (Hooks), so its tests can run it on the fake-bus
controllers.
"""
from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass, field
from typing import Any, Callable

import numpy as np

import BottleDemo as Demo

# The page shows the demo's controls only for a bridge reporting this (the state's bottle_demo.version).
Version = "bottle-demo-v1"
# How long a step may take beyond its route's own timeout before the runner gives up on it (s), and how often it looks.
StepGraceS = 5.0
PollS = 0.05
# The jaws settle on the cap or the bottle this long after a squeeze is set, before the twist is planned from there.
SqueezeSettleS = 0.4
# A plan takes at most this long (BottleDemo.PlanStance's search).
PlanSeconds = 120.0
# Joints within this of a pose (degrees) count as standing at it (the place step need not be run twice).
AtPoseDegrees = 2.0


class Stopped(Exception):
    """The demo ends here: Stop or a preempting command (Why), or a step the bridge refused or that did not end as
    planned."""


@dataclass
class Hooks:
    """What the runner needs of the bridge. Arms: (right, left) controllers, or why not. Needs: why the demo may not run
    now ([] when it may). Fit: the left mount's saved touch calibration. Generation: the bridge's preempt generation.
    Enter: run first in the runner's thread (the bridge's command context, so a Stop refuses its next move under the
    lock). Fingerprint: what a plan depends on (both arms' zero poses and limits, the fit)."""
    Arms: Callable[[], tuple[Any, Any] | str]
    Needs: Callable[[], list[str]]
    Fit: Callable[[], dict | None]
    Generation: Callable[[], int]
    Enter: Callable[[int], None] = lambda Generation: None
    Fingerprint: Callable[[], Any] = lambda: None
    Planner: Callable[..., tuple[dict | None, str]] = Demo.PlanStance


@dataclass
class Status:
    State: str = "idle"          # idle, planning, placing, placed, running, done, stopped, failed
    Step: str = ""
    StepIndex: int = 0
    Steps: int = 0
    Text: str = ""
    Twists: list = field(default_factory=list)
    StartedAt: float | None = None
    EndedAt: float | None = None


class Runner:
    def __init__(Self, Hooks_: Hooks):
        Self.Hooks = Hooks_
        Self.Lock = threading.Lock()
        Self.Status = Status()
        Self.Plan: dict | None = None
        Self.PlanKey: Any = None
        Self.PlanText = ""
        Self.Thread: threading.Thread | None = None
        Self.Cancelled = threading.Event()
        Self.Generation = 0
        Self.LeftStart: dict[str, int] | None = None

    # --- the bridge's side

    def Busy(Self) -> bool:
        """A plan, a place or a run is under way (the bridge then refuses other moves: bridge_server DemoBlocks)."""
        Thread = Self.Thread
        return Thread is not None and Thread.is_alive()

    def State(Self) -> dict[str, Any]:
        """The state's bottle_demo: where it is, the plan's summary, and why it may not run now."""
        with Self.Lock:
            Now = Self.Status
            Plan = Self.Plan
            Out = {"version": Version, "state": Now.State, "step": Now.Step, "step_index": Now.StepIndex, "steps": Now.Steps,
                   "text": Now.Text, "twists": list(Now.Twists), "busy": Self.Busy()}
        try:
            Out["needs"] = Self.Hooks.Needs()
        except Exception as Exc:  # the state must never fail on the demo's account
            Out["needs"] = [f"the demo's checks failed: {Exc}"]
        Out["plan"] = None if Plan is None else {
            "desk_spot_cm": Plan["pick"]["spot_cm"], "cap_top_cm": [round(V, 1) for V in Plan["present"]["cap_top_cm"]],
            "tilt_deg": Plan["present"]["tilt_deg"], "left_pitch": Plan["left"]["pitch"], "bottle": Plan["bottle"],
            "fit": Plan["fit"], "text": Self.PlanText}
        return Out

    def Command(Self, Message: dict[str, Any]) -> tuple[bool, str]:
        """{"type": "bottle_demo", "action": "plan" | "place" | "start" | "stop"}."""
        Action = str(Message.get("action", ""))
        if Action == "stop":
            Self.Cancel("Stop pressed")
            return True, "Bottle demo stopped"
        if Action not in ("plan", "place", "start"):
            return False, f"Unknown bottle demo step {Action!r} (plan, place, start or stop): nothing done"
        if Self.Busy():
            return False, f"The bottle demo is already {Self.Status.State}: wait for it, or press Stop"
        Needs = Self.Hooks.Needs()
        if Needs and Action != "plan":
            return False, "The bottle demo cannot run yet: " + "; ".join(Needs) + ". Nothing moved."
        Self.Cancelled.clear()
        Self.Generation = Self.Hooks.Generation()
        Self.Thread = threading.Thread(target=Self.Run, args=(Action, Self.Generation), name=f"bottle-demo-{Action}", daemon=True)
        with Self.Lock:
            Self.Status = Status(State="planning" if Action == "plan" else "placing" if Action == "place" else "running",
                                 Text="Planning the bottle demo", StartedAt=time.time(), Twists=[])
        Self.Thread.start()
        return True, {"plan": "Planning the bottle demo", "place": "Showing where the bottle goes",
                      "start": "Opening the bottle"}[Action]

    def Cancel(Self, Why: str) -> None:
        """End the demo (a Stop, a preempting command, the emergency stop): the running step sees it within PollS."""
        if Self.Busy():
            Self.Cancelled.set()
            Self.Say(Text=f"Stopping: {Why}")

    # --- running

    def Say(Self, **Changes) -> None:
        with Self.Lock:
            for Key, Value in Changes.items():
                setattr(Self.Status, Key, Value)

    def Check(Self) -> None:
        """Raise Stopped when the demo must end: cancelled, or a Stop, Hold, Coast, disconnect or emergency stop since it
        began (the preempt generation moved on)."""
        if Self.Cancelled.is_set():
            raise Stopped("stopped")
        if Self.Hooks.Generation() != Self.Generation:
            raise Stopped("Stop, Hold, Coast, a disconnect or the emergency stop was pressed")

    def Run(Self, Action: str, Generation: int) -> None:
        Self.Hooks.Enter(Generation)
        Arms = None
        try:
            Plan = Self.EnsurePlan()
            if Action == "plan":
                Self.Say(State="idle", Text=f"Planned: {Self.PlanText}", EndedAt=time.time())
                return
            Arms = Self.Hooks.Arms()
            if isinstance(Arms, str):
                raise Stopped(Arms)
            if Action == "place":
                Self.Place(*Arms, Plan)
                Self.Say(State="placed", Step="", EndedAt=time.time(),
                         Text=("Stand the bottle upright in the right arm's open jaws, on the desk, against its fixed finger "
                               "(the taped one), then press Open the bottle"))
                return
            Self.Open(*Arms, Plan)
            Self.Say(State="done", Step="", EndedAt=time.time(),
                     Text="The bottle is open: the left jaws hold its cap, and the bottle stands back on the desk")
        except Stopped as Why:
            Self.Halt(Arms, f"Bottle demo stopped: {Why}")
            Self.Say(State="stopped" if Self.Cancelled.is_set() or "pressed" in str(Why) else "failed",
                     Text=f"Bottle demo stopped: {Why}", EndedAt=time.time())
        except Exception as Exc:  # a bug must still leave both arms held
            Self.Halt(Arms, f"Bottle demo stopped on an error: {Exc}")
            Self.Say(State="failed", Text=f"Bottle demo stopped on an error: {Exc}", EndedAt=time.time())
        finally:
            for Arm in (Arms if isinstance(Arms, tuple) else ()):
                Arm.LoadWatch = None
                Arm.DemoSolids = []
                Arm.DemoCarried = None
                Arm.DemoPeerTolerance = None

    def Halt(Self, Arms, Why: str) -> None:
        """Both arms held where they are (StopMotion: any squeeze eased), unless a preempting command already stopped them."""
        if not isinstance(Arms, tuple):
            return
        for Arm in Arms:
            try:
                if Arm.arm_connected and Arm.torque_enabled and (Arm.MotionInProgress() or Arm.SqueezeSince is not None):
                    Arm.StopMotion(Why)
            except Exception as Exc:
                print(f"[bottle demo] could not hold the {Arm.Label()}: {Exc}", flush=True)

    def EnsurePlan(Self) -> dict:
        """The plan for today's arms and fit (planned again when either changed: Hooks.Fingerprint)."""
        Key = Self.Hooks.Fingerprint()
        if Self.Plan is not None and Self.PlanKey == Key:
            return Self.Plan
        Arms = Self.Hooks.Arms()
        if isinstance(Arms, str):
            raise Stopped(Arms)
        Self.Say(Step="planning", Text="Planning the bottle demo (both arms' poses, every one checked)")
        Plan, Text = Self.Hooks.Planner(*Arms, Fit=Self.Hooks.Fit(), Deadline=time.monotonic() + PlanSeconds)
        Self.Check()
        if Plan is None:
            raise Stopped(f"no plan: {Text}")
        with Self.Lock:
            Self.Plan, Self.PlanKey, Self.PlanText = Plan, Key, Text
        return Plan

    # --- the steps

    @staticmethod
    def Raw(Arm, Angles: dict[str, float]) -> dict[str, int]:
        return {Name: int(Arm._ik_raw_from_angle(Arm.servos[Name], Angle)) for Name, Angle in Angles.items()}

    @staticmethod
    def GripperRaw(Arm, Fraction: float) -> int:
        Servo = Arm.servos["gripper"]
        return int(Arm._fraction_to_raw(Servo, Fraction))

    def Step(Self, Name: str) -> None:
        Self.Check()
        with Self.Lock:
            Self.Status.StepIndex += 1
            Self.Status.Step = Name
            Self.Status.Text = Name[0].upper() + Name[1:]

    def Wait(Self, Arm, Token: Any, What: str) -> None:
        """Until Arm's route Token ends: as planned, or Stopped with why (its status: the hold, the fault, the trip)."""
        Deadline = time.monotonic() + Arm.MotionTimeoutMs / 1000 + StepGraceS
        while True:
            Self.Check()
            if not (Arm.MotionInProgress() or Arm.RouteResumePending()):
                Last = Arm.LastRoute or {}
                if Last.get("Token") != Token or not Last.get("Done"):
                    raise Stopped(f"{What} did not finish: {Arm.MotionFault or Arm.status}")
                return
            if time.monotonic() > Deadline:
                raise Stopped(f"{What} took too long")
            time.sleep(PollS)

    def Move(Self, Arm, What: str, Targets: dict[str, int] | None = None, Waypoints: list[dict[str, int]] | None = None,
             Retries: int = 1) -> None:
        """One checked move of Arm (SendJointMotion: planned to Targets, or through Waypoints), waited for. A refusal ends
        the demo, except "moved during planning" (a squeezed jaw creeping), tried once more."""
        for Attempt in range(Retries + 1):
            Self.Check()
            Ok, Text = Arm.SendJointMotion(Targets if Targets is not None else Waypoints[-1], What, Waypoints=Waypoints)
            if Ok:
                Self.Wait(Arm, (Arm.LastRoute or {}).get("Token"), What)
                return
            if "moved during planning" not in Text or Attempt == Retries:
                raise Stopped(f"{What}: {Text}")
            time.sleep(SqueezeSettleS)

    def Gripper(Self, Arm, What: str, Fraction: float, Close: bool = False) -> None:
        """The jaws to Fraction of their travel (move_servo), waited for; a close (Close, "firm") must end holding something."""
        Self.Check()
        Servo = Arm.servos["gripper"]
        Target = Self.GripperRaw(Arm, Fraction)
        if not Close and abs(Arm._slider_track_pos(Servo, Servo.present_raw) - Arm._slider_track_pos(Servo, Target)) <= 8:
            return  # already there
        Ok, Text = Arm.move_servo("gripper", Target, Grip="firm" if Close else None)
        if not Ok:
            raise Stopped(f"{What}: {Text}")
        Self.Wait(Arm, (Arm.LastRoute or {}).get("Token"), What)
        if Close and not Servo.GraspHold:
            raise Stopped(f"{What}: the jaws closed on nothing")

    def Squeeze(Self, Arm, On: bool) -> None:
        Self.Check()
        Ok, Text = Arm.SetGraspSqueeze(On)
        if not Ok:
            raise Stopped(Text)

    def AtPose(Self, Arm, Angles: dict[str, float]) -> bool:
        Now = Arm._current_ik_angles()
        return all(abs(Now[Name] - Angle) <= AtPoseDegrees for Name, Angle in Angles.items())

    def LeftToRest(Self, Left, Plan: dict) -> None:
        """The left arm to its waiting pose first (folded, the wrist up: BottleDemo.LeftRest), where the plan checked the
        right arm's pick and carry against it (and where it comes back to at the end); nothing when it is there."""
        Rest = {Name: Angle for Name, Angle in Plan["left_rest"].items() if Name != "gripper"}
        if Self.AtPose(Left, Rest):
            return
        Self.Step("folding the left arm out of the way first")
        Self.Move(Left, "Left arm to its waiting pose", Targets=Self.Raw(Left, Rest))

    def Place(Self, Right, Left, Plan: dict) -> None:
        """The left arm at its waiting pose (LeftToRest), then the right arm's open jaws where the bottle stands on the
        desk (the plan's pick hold), in along the fingers."""
        Pick = Plan["pick"]
        Self.Say(Steps=4, StepIndex=0)
        Right.DemoSolids = [{"label": "the desk", "bounds": Demo.DeskBox(Plan["desk_z_cm"] - Demo.DeskSlackCm).tolist()}]
        Self.LeftToRest(Left, Plan)
        if Self.AtPose(Right, Pick["hold"]) and Right._raw_to_track_fraction(Right.servos["gripper"], Right.servos["gripper"].present_raw) >= Plan["right_open"] - 0.1:
            return
        Self.Step("opening the right jaws")
        Self.Gripper(Right, "Opening the right jaws", Plan["right_open"])
        Self.Step("bringing the right jaws to the bottle's place")
        Self.Move(Right, "Right arm to the bottle's place", Targets=Self.Raw(Right, Pick["approach"]))
        Self.Step("right jaws in along their fingers")
        Self.Move(Right, "Right jaws in", Waypoints=[Self.Raw(Right, Pose) for Pose in Pick["in"]])

    def Open(Self, Right, Left, Plan: dict) -> None:
        """Everything after the bottle is placed (the module's docstring)."""
        Pick, Present, Cap = Plan["pick"], Plan["present"], Plan["left"]
        Mount = Demo.Frames(Self.Hooks.Fit())
        Desk = Demo.DeskBox(Plan["desk_z_cm"])
        Bottle = Plan["bottle"]
        if not Self.AtPose(Right, Pick["hold"]):
            # Not placed first (the AI's "open the water bottle", or a second run): the jaws go in round where it stands.
            Self.Place(Right, Left, Plan)
        Self.Say(Steps=Self.Status.StepIndex + 13 + 5 * Demo.MaxRatchetCycles)
        Right.DemoSolids = [{"label": "the desk", "bounds": Demo.DeskBox(Plan["desk_z_cm"] - Demo.DeskSlackCm).tolist()}]
        Self.LeftToRest(Left, Plan)  # (placed earlier, and the left moved since)
        Self.LeftStart = Self.Raw(Left, {Name: Angle for Name, Angle in Plan["left_rest"].items() if Name != "gripper"})

        Self.Step("closing the right jaws on the bottle")
        Self.Gripper(Right, "Closing the right jaws on the bottle", 0.0, Close=True)
        Right.DemoCarried = {"bounds": Pick["held_box"], "label": "the bottle"}
        Self.Step("lifting the bottle off the desk")
        Self.Move(Right, "Lifting the bottle", Waypoints=[Self.Raw(Right, Pose) for Pose in Pick["up"]])
        Self.Step("holding the bottle up to the left arm")
        Self.Move(Right, "Holding the bottle up", Targets=Self.Raw(Right, Present["hold"]))

        # The bottle, held up, is a solid to the left arm (its body below the shoulder), as is the desk.
        Body = Demo.BottleItem(Present["cap_top_cm"], Present["axis"], Bottle, Bottle["ShoulderBelowCapCm"])
        Left.DemoSolids = [Mount.Item(Body), {"label": "the desk", "bounds": Mount.Box(Desk).tolist()}]
        Self.Step("opening the left jaws")
        Self.Gripper(Left, "Opening the left jaws", Plan["left_open"])
        # Beside the right's jaws the left is checked against the right grown by the tighter tolerance (the usual one
        # keeps it off the cap), and stops if the right settles further (bridge_server PeerTolerances).
        Left.DemoPeerTolerance = dict(Demo.DemoPeerToleranceRaw)
        Self.Step("left jaws above the cap")
        Self.Move(Left, "Left jaws above the cap", Targets=Self.Raw(Left, Cap["above"]))
        Self.Step("left jaws down onto the cap")
        Self.Move(Left, "Left jaws down onto the cap", Waypoints=[Self.Raw(Left, Pose) for Pose in Cap["descent"]])

        Axis = np.asarray(Plan["axis_left"], dtype=float)
        Twists: list[dict[str, Any]] = []
        Free = False
        for Cycle in range(Demo.MaxRatchetCycles):
            Self.Step(f"twist {Cycle + 1}: closing on the cap")
            Self.Gripper(Left, "Closing the left jaws on the cap", 0.0, Close=True)
            Self.Step(f"twist {Cycle + 1}: squeezing")
            Self.Squeeze(Right, True)
            Self.Squeeze(Left, True)
            time.sleep(SqueezeSettleS)
            Self.Step(f"twist {Cycle + 1}: turning the cap")
            Left.LoadWatch = {"wrist_roll": 0}
            try:
                Self.Move(Left, "Turning the cap", Waypoints=[Self.Raw(Left, Pose) for Pose in Cap["twist"][1:]])
                Peak = int((Left.LoadWatch or {}).get("wrist_roll", 0))
            finally:
                Left.LoadWatch = None
            Self.Squeeze(Left, False)
            Self.Squeeze(Right, False)
            Tip = Demo.GripperAxes(Left.arm_geometry, Left._current_ik_angles())[2]
            # How far the tip rose up the cap's axis since the first twist: the cap riding its thread.
            Along = float(-(Tip @ Axis))
            Twists.append({"peak_load": Peak, "tip_z": Along})
            Free, Why = Demo.CapFree([{**Twist, "tip_z": Twist["tip_z"]} for Twist in Twists])
            with Self.Lock:
                Self.Status.Twists = [{**Twist, "tip_z": round(Twist["tip_z"] - Twists[0]["tip_z"], 2)} for Twist in Twists]
                Self.Status.Text = f"Twist {Cycle + 1}: {Why}"
            if Free:
                break
            Self.Step(f"twist {Cycle + 1}: letting go of the cap")
            Self.Gripper(Left, "Opening the left jaws", Plan["left_open"])
            Self.Step(f"twist {Cycle + 1}: turning back")
            Self.Move(Left, "Turning the left jaws back", Waypoints=[Self.Raw(Left, Pose) for Pose in Cap["untwist"]])
        if not Free:
            raise Stopped(f"the cap did not come free in {Demo.MaxRatchetCycles} twists ({Why})")

        Self.Step("lifting the cap away")
        Self.Move(Left, "Lifting the cap away", Waypoints=[Self.Raw(Left, Pose) for Pose in Cap["away"]])
        Self.Step("left arm folding back, holding the cap")
        Left.DemoSolids = [{"label": "the desk", "bounds": Mount.Box(Desk).tolist()}]
        Self.Move(Left, "Left arm back", Targets=dict(Self.LeftStart))
        Left.DemoPeerTolerance = None

        Self.Step("carrying the bottle back down")
        Self.Move(Right, "Carrying the bottle back", Targets=Self.Raw(Right, Pick["up"][-1]))
        Self.Step("standing the bottle on the desk")
        Down = [Self.Raw(Right, Pose) for Pose in reversed(Pick["up"][:-1])] + [Self.Raw(Right, Pick["hold"])]
        Self.Move(Right, "Standing the bottle down", Waypoints=Down)
        Self.Step("opening the right jaws")
        Self.Gripper(Right, "Letting go of the bottle", Plan["right_open"])
        Right.DemoCarried = None
        Self.Step("right jaws out along their fingers")
        Out = [Self.Raw(Right, Pose) for Pose in reversed(Pick["in"][:-1])] + [Self.Raw(Right, Pick["approach"])]
        Self.Move(Right, "Right jaws out", Waypoints=Out)
