"""The wave (WaveDemo.py, 2026-11-30): a friendly "wave hello" from one button. Offline: fake arms for the runner's
sequence, and the bridge's own controllers on fake motor buses (TestTwoArms.Pair) with the buses stepping toward their
goals in a thread of the test's own, as the servos would; no serial port, camera or live bridge is touched.

Poses      every pose of both arms is inside that arm's slider limits, the left's the right's with the pan mirrored,
           and passes the bridge's own planners (the basket, the body, the other arm where it stands); the second arm's
           wave starts beside the first's, certified apart by the bridge (both at once).
Runner     the whole wave in order, both arms a half-beat apart, the jaws moving with the swings, each back where it started; one ready arm waves alone;
           none ready refuses, nothing moves; Stop at any step holds both arms and ends it; a fault on one arm holds
           both; a refused move ends it; with the bridge moving one arm at a time the arms take turns.
Run        the same on the bridge's controllers: the full wave runs and both arms end where they started; Stop and
           hold mid-swing at the swings' speed, a fault on one arm and a jaw stopped mid-swing hold both.
Bridge     its commands reach the runner; the right waves alone while the left is not ready; other commands, the
           bottle demo and skills wait while it runs; Stop, Hold and the emergency stop end it.

Run:  python TestWaveDemo.py
"""
import os
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

os.environ.setdefault("SO101_DEPTH_CAMERA", "0")
os.environ.setdefault("SO101_RECORDER", "0")

import TestTwoArms  # noqa: E402  (sets up its scratch folder and fixtures)
import bridge_server as Bridge  # noqa: E402
import WaveDemo as Wave  # noqa: E402
from TestTwoArms import Pair, Pose  # noqa: E402

Names = Bridge.MOTOR_NAMES
ArmJoints = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex")


def Concurrent(*Arms, Mode="concurrent"):
    for Arm in Arms:
        Arm.ArmsConfig = {**Arm.ArmsConfig, "Motion": Mode}


# ---- the poses on the bridge's own planners ------------------------------------------------------------------------

class PoseTests(unittest.TestCase):
    def setUp(Self):
        Self.Right, Self.RightBus, Self.Left, Self.LeftBus = Pair()
        Concurrent(Self.Right, Self.Left)

    def TestEveryPoseIsInsideEachArmsLimitsAndTheLeftsIsTheRightsMirrored(Self):
        for Arm in (Self.Right, Self.Left):
            Limits = Arm._ik_joint_limits()
            Plan = Wave.Choreography(Arm)
            for Pose_ in [Plan["raised"], *Plan["swings"]]:
                Self.assertEqual(set(Pose_), set(ArmJoints), "the wrist roll and the jaws stay out of the arm's poses")
                for Joint, Angle in Pose_.items():
                    Low, High = Limits[Joint]
                    Self.assertTrue(Low + Wave.LimitMarginDegrees - 1e-9 <= Angle <= High - Wave.LimitMarginDegrees + 1e-9,
                                    f"{Arm.Label()} {Joint} {Angle} outside {Low}..{High}")
                    Raw = Arm._ik_raw_from_angle(Arm.servos[Joint], Angle)
                    Self.assertEqual(Arm._clamp_raw(Arm.servos[Joint], Raw), Raw, f"{Arm.Label()} {Joint} raw {Raw} clamped")
            Self.assertEqual(len(Plan["swings"]), Wave.PanSweeps * Wave.SweepSegments + 1)
            # The pan sweeps from the hand up's pan to its mirror and back, the wrist flicking on every waypoint.
            Pan = Plan["raised"]["shoulder_pan"]
            Pans = [Each["shoulder_pan"] for Each in Plan["swings"]]
            Self.assertAlmostEqual(abs(Pan), 40.0)
            for Sweep in range(Wave.PanSweeps):
                Self.assertAlmostEqual(Pans[(Sweep + 1) * Wave.SweepSegments - 1], (Wave.PanAcrossDegrees * (1 if Arm is Self.Right else -1)) if Sweep % 2 == 0 else Pan)
            Wrists = [Plan["raised"]["wrist_flex"], *(Each["wrist_flex"] for Each in Plan["swings"])]
            Self.assertTrue(all(abs(B - A) >= Wave.WristSwingDegrees - 1e-9 for A, B in zip(Wrists, Wrists[1:])))
            # The pan and elbow stay within twice the other moves' pace (Aaran 2026-12-13: the wave at double speed) while the wrist
            # runs at the swings' (a route's joints arrive together).
            Cap = Bridge.BridgeController.MotionSpeedCeilings(min(100, Wave.SpeedCapPercent * Wave.SwingSpeedBoost))["wrist_flex"]
            Poses = [Plan["raised"], *Plan["swings"]]
            for Before, After in zip(Poses, Poses[1:]):
                Lead = abs(After["wrist_flex"] - Before["wrist_flex"])
                for Joint in ("shoulder_pan", "elbow_flex"):
                    Self.assertLessEqual(Cap * abs(After[Joint] - Before[Joint]) / Lead, 2 * 315)
            # The jaws move on every waypoint, never past "hi", and end less open than they began: a close, gentle throughout.
            Fractions = Wave.SwingJaws(len(Plan["swings"]))
            Jaws = [Each["gripper"] for Each in Wave.SwingWaypoints(Arm, Plan)]
            Self.assertTrue(all(abs(A - B) > 50 for A, B in zip([Wave.GripperRaw(Arm, Wave.OpenFraction), *Jaws], Jaws)))
            Self.assertEqual((min(Fractions), max(Fractions)), (Wave.HiFraction, Wave.OpenFraction))
            Self.assertLess(Fractions[-1], Wave.OpenFraction)
            Self.assertEqual(Plan["swings"][-1], Plan["raised"], "the wave ends with the hand up")
        Right, Left = Wave.Choreography(Self.Right), Wave.Choreography(Self.Left)
        Self.assertLess(Right["raised"]["shoulder_pan"], 0, "the right arm turns out to its own side")
        for A, B in zip([Right["raised"], *Right["swings"]], [Left["raised"], *Left["swings"]]):
            Self.assertAlmostEqual(A["shoulder_pan"], -B["shoulder_pan"])
            for Joint in ArmJoints[1:]:
                Self.assertAlmostEqual(A[Joint], B[Joint])
        for Arm in (Self.Right, Self.Left):
            for Fraction in (Wave.OpenFraction, Wave.HiFraction):
                Raw = Wave.GripperRaw(Arm, Fraction)
                Self.assertEqual(Arm._clamp_raw(Arm.servos["gripper"], Raw), Raw)

    def TestTheSwingsRunThreeTimesAsFastScalingWithTheThrottle(Self):
        """The swings' cap: three times what the other moves run at (945 steps/s at the normal throttle), lower with the
        throttle, no higher above it, and never over a joint's own ceiling."""
        Arm = Self.Right
        Self.Stand(Arm, Self.RightBus, Wave.Choreography(Arm)["raised"], Wave.OpenFraction)
        Goals = Wave.SwingWaypoints(Arm, Wave.Choreography(Arm))
        for Throttle in (Bridge.DefaultMotionSpeedPercent, 100, 10, 14):
            Arm.SetMotionSpeed(Throttle)
            Ok, Text = Wave.Runner.Send(Arm, Goals[-1], "Wave: waving", Waypoints=Goals, SpeedBoost=Wave.SwingSpeedBoost)
            Self.assertTrue(Ok, Text)
            Self.assertEqual(Arm.GripStrength["level"], "gentle", "the jaws move gently through the whole phase")
            Ceilings = Arm.MotionSpeedCeilings(Arm.ActiveMotionSpeedPercent())
            Speed = Arm.MotionSpeedCeilings(min(100, round(min(Throttle, Wave.SpeedCapPercent) * Wave.SwingSpeedBoost)))["wrist_flex"]
            Self.assertEqual(Ceilings["wrist_flex"], Speed, Throttle)
            for Name, Ceiling in Ceilings.items():
                Self.assertLessEqual(Ceiling, Arm.MotionSpeedCeilings(100)[Name])
            Arm.StopMotion("test")
        Self.assertEqual(Arm.RouteSpeedPercent(60, 3), 42)
        Arm.SetMotionSpeed(100)
        Self.assertEqual(Arm.RouteSpeedPercent(60, 3), 100, "never past 100%")

    def TestEveryOtherMoveIsNeverFasterThanTheNormalThrottle(Self):
        Self.assertLessEqual(Wave.SpeedCapPercent, Bridge.DefaultMotionSpeedPercent)
        Arm = Self.Right
        Arm.MotionSpeedPercent = 80  # the throttle turned up: the wave stays at its cap
        Ok, Text = Wave.Runner.Send(Arm, {"gripper": Wave.GripperRaw(Arm, Wave.OpenFraction)}, "Wave: test")
        Self.assertTrue(Ok, Text)
        Self.assertEqual(Arm.ActiveMotionSpeedPercent(), Wave.SpeedCapPercent)
        Arm.StopMotion("test")
        Arm.MotionSpeedPercent = 10  # the throttle turned down: the wave goes slower too
        Ok, Text = Wave.Runner.Send(Arm, {"gripper": Wave.GripperRaw(Arm, 0.0)}, "Wave: test")
        Self.assertTrue(Ok, Text)
        Self.assertEqual(Arm.ActiveMotionSpeedPercent(), 10)
        Self.assertEqual(Arm.GripStrength["level"], "gentle", "a close is gentle")

    def TestAPoseOutsideAnArmsLimitsIsClampedIntoThem(Self):
        Arm = Self.Right
        Low, High = Arm._ik_joint_limits()["wrist_flex"]
        with patch.dict(Wave.RaisedPose, {"wrist_flex": High + 40}):
            Plan = Wave.Choreography(Arm)
        Self.assertAlmostEqual(Plan["raised"]["wrist_flex"], High - Wave.LimitMarginDegrees)
        Self.assertTrue(all(Pose_["wrist_flex"] <= High - Wave.LimitMarginDegrees + 1e-9 for Pose_ in Plan["swings"]))

    @staticmethod
    def Up(Arm, Plan):
        """The hand-up move's goal, as the runner sends it: the raised pose, the jaws open."""
        return {**Wave.Raw(Arm, Plan["raised"]), "gripper": Wave.GripperRaw(Arm, Wave.OpenFraction)}

    @staticmethod
    def Stand(Arm, Bus, Angles, Fraction=None):
        Pose(Arm, Bus, {Joint: Angles[Joint] for Joint in ArmJoints})
        if Fraction is not None:
            Bus.position["gripper"] = Arm._fraction_to_raw(Arm.servos["gripper"], Fraction)
            Arm.refresh()

    def To(Self, Arm, Goal, What):
        try:
            Path = Arm.PlanMotionRoute(Goal)
        except ValueError as Refused:
            Self.fail(f"{What}: {Refused}")
        Self.assertTrue(len(Path), What)

    def Through(Self, Arm, Poses, What):
        try:
            Path = Arm.PlanWaypointRoute(Poses)
        except ValueError as Refused:
            Self.fail(f"{What}: {Refused}")
        Self.assertGreaterEqual(len(Path), len(Poses), What)

    def TestEveryMovePassesTheBridgesChecksWithTheOtherArmWhereItStands(Self):
        """Each arm's hand up, wave and return, planned by the bridge, with the other arm at its start (Home) and at
        its hand up (where it stands as each phase starts, either order)."""
        Right, Left = Self.Right, Self.Left
        Buses = {Right: Self.RightBus, Left: Self.LeftBus}
        Starts = {Arm: {Joint: Servo.present_raw for Joint, Servo in Arm.servos.items()} for Arm in Buses}
        Homes = {Arm: Arm._current_ik_angles() for Arm in Buses}
        Plans = {Arm: Wave.Choreography(Arm) for Arm in Buses}
        for Arm, Other in ((Right, Left), (Left, Right)):
            for OtherAt, Fraction in ((Homes[Other], None), (Plans[Other]["raised"], Wave.OpenFraction)):
                Self.Stand(Other, Buses[Other], OtherAt, Fraction)
                Self.Stand(Arm, Buses[Arm], Homes[Arm], 0.07)
                Self.To(Arm, Self.Up(Arm, Plans[Arm]), f"the {Arm.Label()}'s hand up")
                Self.Stand(Arm, Buses[Arm], Plans[Arm]["raised"], Wave.OpenFraction)
                Self.Through(Arm, Wave.SwingWaypoints(Arm, Plans[Arm]), f"the {Arm.Label()}'s wave")
                Self.Stand(Arm, Buses[Arm], Plans[Arm]["raised"], Wave.LastJaws)
                Self.To(Arm, dict(Starts[Arm]), f"the {Arm.Label()} back to its start")

    def TestTheSecondArmsMovesStartBesideTheFirstsCertifiedApart(Self):
        """The right's hand up, wave and return under way: the left's is dispatched beside it (the runner's own Send),
        its route checked against the right's (the bridge's RouteClash), at the wave's speed cap."""
        Starts = {}
        for Phase in ("up", "wave", "back"):
            Right, RightBus, Left, LeftBus = Pair()
            Concurrent(Right, Left)
            Starts = Starts or {Arm.MountSide(): {Joint: Servo.present_raw for Joint, Servo in Arm.servos.items()} for Arm in (Right, Left)}
            Plans = {Arm: Wave.Choreography(Arm) for Arm in (Right, Left)}
            if Phase != "up":
                Self.Stand(Right, RightBus, Plans[Right]["raised"], Wave.OpenFraction)
                Self.Stand(Left, LeftBus, Plans[Left]["raised"], Wave.OpenFraction)
            # Nothing steps the fake buses here: the right's route stands still while the left plans, which its timeline
            # (TwoArmMotion.LagReason) would call behind. The timeline is checked where the arms move (RunTests).
            Right.RouteLagReason = lambda Route: None
            for Arm in (Right, Left):
                if Phase == "up":
                    Ok, Text = Wave.Runner.Send(Arm, Self.Up(Arm, Plans[Arm]), "Wave: hand up")
                elif Phase == "wave":
                    Swings = Wave.SwingWaypoints(Arm, Plans[Arm])
                    Ok, Text = Wave.Runner.Send(Arm, Swings[-1], "Wave: waving", Waypoints=Swings, SpeedBoost=Wave.SwingSpeedBoost)
                else:
                    Ok, Text = Wave.Runner.Send(Arm, Starts[Arm.MountSide()], "Wave: back to the start")
                Self.assertTrue(Ok, f"{Phase}, {Arm.Label()}: {Text}")
            Self.assertEqual(Left.MotionRoute["CheckedAgainst"], {"right": Right.MotionRoute["Token"]}, Phase)
            Self.assertEqual(Left.MotionRoute["SpeedCap"], Wave.SpeedCapPercent, Phase)


# ---- the runner on fake arms ----------------------------------------------------------------------------------------

class FakeArm:
    """What the runner uses of a controller: angles are raw / 10, moves end at once as planned (LastRoute Done) unless
    Hang (the route keeps running), and every move is logged."""

    def __init__(Self, Name: str, Side: str, Log: list):
        Self.Name, Self.Side, Self.Log = Name, Side, Log
        Self.servos = {Joint: SimpleNamespace(present_raw=0, target_raw=0, command_speed=0, GraspHold=False) for Joint in Names}
        Self.servos["gripper"].present_raw = 100
        for Joint, Angle in {"shoulder_pan": 5, "shoulder_lift": 100, "elbow_flex": -95, "wrist_flex": -20, "wrist_roll": -88}.items():
            Self.servos[Joint].present_raw = Angle * 10
        Self.Start = {Joint: Servo.present_raw for Joint, Servo in Self.servos.items()}
        Self.LastRoute, Self.MotionTimeoutMs, Self.MotionFault, Self.ProtectionTrip, Self.status = None, 1000, None, None, ""
        Self.MotionRoute = None
        Self.arm_connected = Self.torque_enabled = True
        Self.Token, Self.Refuse, Self.During, Self.Hang, Self.Moving, Self.Mode = 0, {}, {}, set(), False, "concurrent"

    def Label(Self):
        return Self.Name

    def MountSide(Self):
        return Self.Side

    def TwoArmMotion(Self):
        return Self.Mode

    def _ik_joint_limits(Self):
        return {Joint: (-100.0, 100.0) for Joint in ArmJoints}

    def _ik_raw_from_angle(Self, Servo, Angle):
        return int(round(Angle * 10))

    def _fraction_to_raw(Self, Servo, Fraction):
        return int(round(Fraction * 1000))

    def _slider_track_pos(Self, Servo, Raw):
        return float(Raw)

    def _slider_goal_tolerance_raw(Self, Name):
        return 8

    def MotionInProgress(Self):
        return Self.Moving

    def RouteResumePending(Self):
        return False

    def SendJointMotion(Self, Targets, Label, Waypoints=None, Grip=None, SpeedCap=None, SpeedBoost=1):
        Self.Log.append((Self.Name, Label, dict(Targets), [dict(Each) for Each in Waypoints or ()], Grip, SpeedCap, SpeedBoost))
        if Label in Self.Refuse:
            Refusal = Self.Refuse[Label]
            if isinstance(Refusal, list):
                Refusal = Refusal.pop(0) if Refusal else None
            if Refusal:
                return False, Refusal
        for Joint, Raw in Targets.items():
            Self.servos[Joint].present_raw = Raw
        Self.Token += 1
        Self.LastRoute = {"Token": Self.Token, "Done": False}
        Self.During.get(Label, lambda: None)()
        if Label in Self.Hang:
            Self.Moving = True
        elif Self.MotionFault is None:
            Self.LastRoute = {"Token": Self.Token, "Done": True}
        return True, "ok"

    def StopMotion(Self, Reason=""):
        Self.Log.append((Self.Name, "stop"))
        Self.Moving = False
        return True, Reason


class RunnerTests(unittest.TestCase):
    def setUp(Self):
        Self.Log, Self.Generation, Self.Blocked = [], [0], [None]
        Self.Right, Self.Left = FakeArm("right arm", "Right", Self.Log), FakeArm("left arm", "Left", Self.Log)
        Self.Ready = [Self.Right, Self.Left]
        Self.SitOut = []
        Self.Runner = Wave.Runner(Wave.Hooks(Arms=lambda: (list(Self.Ready), list(Self.SitOut)),
                                             Generation=lambda: Self.Generation[0], Blocked=lambda: Self.Blocked[0]))

    def Press(Self) -> dict:
        Ok, Text = Self.Runner.Command({"type": "wave_demo", "action": "start"})
        Self.assertTrue(Ok, Text)
        Self.Runner.Thread.join(20)
        Self.assertFalse(Self.Runner.Busy())
        return Self.Runner.State()

    def Steps(Self) -> list:
        return [Entry[:2] for Entry in Self.Log]

    def TestTheWholeWaveRunsInOrderAndEachArmEndsWhereItStarted(Self):
        State = Self.Press()
        Self.assertEqual(State["state"], "done", State)
        Self.assertEqual(State["waving"], ["right arm", "left arm"])
        Phases = ["Wave: hand up", "Wave: waving", "Wave: back to the start"]  # no jaw phase of its own
        Self.assertEqual(Self.Steps(), [(Arm, Phase) for Phase in Phases for Arm in ("right arm", "left arm")],
                         "each phase: the right first, the left beside it")
        for Arm in (Self.Right, Self.Left):
            Self.assertEqual({Joint: Servo.present_raw for Joint, Servo in Arm.servos.items()}, Arm.Start,
                             f"the {Arm.Label()} is back where it started, its jaws too")
            Plan = Wave.Choreography(Arm)
            Mine = [Entry for Entry in Self.Log if Entry[0] == Arm.Label()]
            Self.assertEqual(Mine[0][2], {**Wave.Raw(Arm, Plan["raised"]), "gripper": 800}, "the hand up, opening as it rises")
            Self.assertEqual(Mine[1][3], Wave.SwingWaypoints(Arm, Plan), "the wave is one route through its swings")
            Self.assertEqual([Each["gripper"] for Each in Mine[1][3]], [660, *([450, 625, 800, 625] * 6)[:23], 550], "the jaws move with the swings")
            Self.assertEqual([Entry[2]["gripper"] for Entry in Mine], [800, 550, 100], "open, waved, closed again as it was")
            Self.assertEqual([Entry[4] for Entry in Mine], [None, "gentle", "gentle"], "closes gently")
            Self.assertTrue(all(Entry[5] == Wave.SpeedCapPercent for Entry in Mine), "never faster than the normal throttle")
            Self.assertEqual([Entry[6] for Entry in Mine], [1, Wave.SwingSpeedBoost, 1], "but for the swings, SwingSpeedBoost times that")
            Self.assertTrue(all("wrist_roll" not in Entry[2] or Entry[2]["wrist_roll"] == Arm.Start["wrist_roll"] for Entry in Mine),
                            "the wrist roll never moves")
        Left = [Entry for Entry in Self.Log if Entry[0] == "left arm"]
        Self.assertGreater(Left[0][2]["shoulder_pan"], 0, "the left arm turns out to its own side")
        Self.assertIn("back where it started", State["text"])

    def TestTheRightWavesAloneWhenTheLeftIsNotReady(Self):
        Self.Ready = [Self.Right]
        Self.SitOut = ["the left arm is not ready (connect the left arm)"]
        Self.assertEqual(Self.Runner.State()["needs"], [], "one ready arm is enough")
        Ok, Text = Self.Runner.Command({"action": "start"})
        Self.assertTrue(Ok, Text)
        Self.assertIn("right arm only", Text)
        Self.Runner.Thread.join(20)
        State = Self.Runner.State()
        Self.assertEqual(State["state"], "done", State)
        Self.assertEqual(State["waving"], ["right arm"])
        Self.assertIn("right arm only: the left arm is not ready (connect the left arm)", State["solo"])
        Self.assertIn("right arm only", State["text"])
        Self.assertEqual({Arm for Arm, _ in Self.Steps()}, {"right arm"}, "the left arm never moved")
        Self.assertEqual(len(Self.Log), 3)

    def TestNoArmReadyOrAnotherTaskRunningRefusesAndNothingMoves(Self):
        Self.Ready, Self.SitOut = [], ["the right arm is not ready (connect the right arm)",
                                       "the left arm is not ready (hold the left arm (torque on))"]
        Ok, Text = Self.Runner.Command({"action": "start"})
        Self.assertFalse(Ok)
        Self.assertIn("cannot run yet: the right arm is not ready (connect the right arm)", Text)
        Self.assertIn("Nothing moved", Text)
        Self.assertEqual(Self.Runner.State()["needs"], Self.SitOut)
        Self.Ready = [Self.Right, Self.Left]
        Self.Blocked[0] = "wait for the bottle demo"
        Ok, Text = Self.Runner.Command({"action": "start"})
        Self.assertFalse(Ok)
        Self.assertIn("wait for the bottle demo", Text)
        Self.assertFalse(Self.Runner.Command({"action": "jump"})[0])
        Self.assertEqual(Self.Log, [])
        Self.assertIsNone(Self.Runner.Thread)

    def TestStopMidWaveHoldsBothArmsAndEndsIt(Self):
        # Stop pressed while both arms wave (the bridge bumps its preempt generation).
        Self.Right.Hang.add("Wave: waving")
        Self.Left.Hang.add("Wave: waving")
        Self.Left.During["Wave: waving"] = lambda: Self.Generation.__setitem__(0, 1)
        State = Self.Press()
        Self.assertEqual(State["state"], "stopped", State)
        Self.assertIn(("right arm", "stop"), Self.Steps())
        Self.assertIn(("left arm", "stop"), Self.Steps())
        Self.assertNotIn(("right arm", "Wave: back to the start"), Self.Steps())
        # The page's Stop for the wave itself, mid-wave.
        Self.setUp()
        Self.Right.Hang.add("Wave: waving")
        Self.Right.During["Wave: waving"] = lambda: threading.Timer(0.2, lambda: Self.Runner.Command({"action": "stop"})).start()
        State = Self.Press()
        Self.assertEqual(State["state"], "stopped", State)
        Self.assertIn(("right arm", "stop"), Self.Steps())
        Self.assertNotIn(("right arm", "Wave: back to the start"), Self.Steps())

    def TestAFaultOnOneArmHoldsBoth(Self):
        def Fault():
            Self.Left.MotionFault = "Left arm test fault: elbow flex stalled"
            Self.Left.torque_enabled = False
        Self.Right.Hang.add("Wave: waving")
        Self.Left.During["Wave: waving"] = Fault
        State = Self.Press()
        Self.assertEqual(State["state"], "failed", State)
        Self.assertIn("elbow flex stalled", State["text"])
        Self.assertIn(("right arm", "stop"), Self.Steps(), "the healthy arm holds")
        Self.assertNotIn(("left arm", "stop"), Self.Steps(), "the faulted arm is left as its fault left it")
        # Torque going off alone (a trip that coasts it) holds the other too.
        Self.setUp()
        Self.Right.Hang.add("Wave: hand up")
        Self.Left.During["Wave: hand up"] = lambda: setattr(Self.Left, "torque_enabled", False)
        State = Self.Press()
        Self.assertEqual(State["state"], "failed", State)
        Self.assertIn("torque went off", State["text"])
        Self.assertIn(("right arm", "stop"), Self.Steps())

    def TestARefusedMoveEndsIt(Self):
        Self.Right.Refuse["Wave: waving"] = "Motion refused: the basket is in the way. No motion sent"
        State = Self.Press()
        Self.assertEqual(State["state"], "failed", State)
        Self.assertIn("the basket is in the way", State["text"])
        Self.assertNotIn(("left arm", "Wave: waving"), Self.Steps())

    def TestAnArmStillSettlingAsItPlansIsTriedOnceMore(Self):
        Moved = "Arm moved during planning (wrist_flex 12 steps, allowed 2); retry from its new position"
        Self.Right.Refuse["Wave: back to the start"] = [Moved]
        Self.assertEqual(Self.Press()["state"], "done")
        Self.assertEqual(Self.Steps().count(("right arm", "Wave: back to the start")), 2)
        Self.setUp()
        Self.Right.Refuse["Wave: back to the start"] = Moved
        Self.assertEqual(Self.Press()["state"], "failed", "once")

    def TestTheSwingsHalfBeatCountsTheSecondArmsPlanning(Self):
        for Plan, Expect, Wait in ((0.1, 0.8, 0.3), (0.7, 0.8, 0.0), (None, 0.8, 0.4)):
            Self.Right.MotionRoute = {"StageExpectS": Expect, "PlanSeconds": Plan}
            Self.assertAlmostEqual(Self.Runner.HalfBeat(Self.Right, Swings=True), Wait)
            Self.assertAlmostEqual(Self.Runner.HalfBeat(Self.Right), 0.4, msg="the other phases as before")

    def TestOneArmAtATimeTheArmsTakeTurns(Self):
        """With the bridge moving one arm at a time the left starts each phase only once the right's move ended; a start
        refused because the other arm moves is tried once more when it has stopped."""
        Self.Right.Mode = Self.Left.Mode = "one-at-a-time"
        Ended = []
        Self.Right.Hang.add("Wave: waving")
        Self.Right.During["Wave: waving"] = lambda: threading.Timer(0.3, lambda: (
            Ended.append(time.monotonic()), Self.Right.LastRoute.__setitem__("Done", True),
            setattr(Self.Right, "Moving", False))).start()
        Started = []
        Self.Left.During["Wave: waving"] = lambda: Started.append(time.monotonic())
        Self.Left.Refuse["Wave: back to the start"] = ["Cannot move the left arm now: One arm moves at a time", None]
        State = Self.Press()
        Self.assertEqual(State["state"], "done", State)
        Self.assertGreaterEqual(Started[0], Ended[0], "the left waited for the right to finish")
        Self.assertEqual(Self.Steps().count(("left arm", "Wave: back to the start")), 2, "tried once more")


# ---- the runner on the bridge's controllers -------------------------------------------------------------------------

class Servos:
    """The fake buses stepping toward their goals and both controllers' control loops, in a thread, as on the cart."""

    def __init__(Self, *Pairs, Step=6, Period=1 / 120):
        Self.Pairs, Self.StepRaw, Self.Period = Pairs, Step, Period
        Self.Blocked = set()  # (bus, joint) standing still whatever it is commanded
        Self.Stopped = threading.Event()
        Self.Thread = threading.Thread(target=Self.Loop, daemon=True)

    def Loop(Self):
        while not Self.Stopped.is_set():
            for Arm, Bus in Self.Pairs:
                if Bus.torque_enabled:
                    for Name in Names:
                        if (Bus, Name) not in Self.Blocked:
                            Bus.step(Name, steps_per_tick=Self.StepRaw)
                Arm.refresh()
            time.sleep(Self.Period)

    def __enter__(Self):
        Self.Thread.start()
        return Self

    def __exit__(Self, *Exc):
        Self.Stopped.set()
        Self.Thread.join(5)


class RunTests(unittest.TestCase):
    def setUp(Self):
        Self.Right, Self.RightBus, Self.Left, Self.LeftBus = Pair()
        Concurrent(Self.Right, Self.Left)
        Self.Generation = [0]
        Self.Ready = [Self.Right, Self.Left]
        Self.Runner = Wave.Runner(Wave.Hooks(Arms=lambda: (list(Self.Ready), []), Generation=lambda: Self.Generation[0]))
        # Faster than on the cart, so the run takes seconds (the cap is the throttle's ceiling: never faster than it).
        for Arm in (Self.Right, Self.Left):
            Arm.MotionSpeedPercent = 60
        Patcher = patch.object(Wave, "SpeedCapPercent", 60)
        Patcher.start()
        Self.addCleanup(Patcher.stop)

    def Where(Self, Arm):
        return {Joint: Servo.present_raw for Joint, Servo in Arm.servos.items()}

    def Start(Self):
        Ok, Text = Self.Runner.Command({"type": "wave_demo", "action": "start"})
        Self.assertTrue(Ok, Text)

    def Finish(Self, TimeoutS=240.0):
        Self.Runner.Thread.join(TimeoutS)
        Self.assertFalse(Self.Runner.Busy(), "the wave ended")
        return Self.Runner.State()

    def AssertHolding(Self, Arm):
        Self.assertIsNone(Arm.MotionRoute, f"the {Arm.Label()} stopped")
        Self.assertTrue(Arm.torque_enabled, f"the {Arm.Label()} holds, torque on")

    def TestTheFullWaveRunsAndBothArmsEndWhereTheyStarted(Self):
        Starts = {Arm: Self.Where(Arm) for Arm in (Self.Right, Self.Left)}
        Seen = {Arm: [] for Arm in (Self.Right, Self.Left)}
        Raised = {Arm: Wave.Raw(Arm, Wave.Choreography(Arm)["raised"]) for Arm in Seen}
        Together = {Arm: 0 for Arm in Seen}  # samples in the swings with the jaws, pan and wrist all driven at once
        Offset = []                          # how far behind the right's the left's swings run (stages)
        with Servos((Self.Right, Self.RightBus), (Self.Left, Self.LeftBus)):
            Self.Start()
            # Both arms are seen moving at once (the left's wave beside the right's).
            Both = False
            while Self.Runner.Busy():
                Moving = [Arm for Arm in Seen if Arm.MotionRoute is not None]
                Both = Both or len(Moving) == 2
                for Arm in Seen:
                    Seen[Arm].append(Self.Where(Arm))
                    Together[Arm] += Self.Runner.Status.Step == "waving" and all(
                        Arm.servos[Joint].command_speed for Joint in ("gripper", "shoulder_pan", "wrist_flex"))
                if Self.Runner.Status.Step == "waving" and len(Moving) == 2:
                    Routes = [Arm.MotionRoute for Arm in (Self.Right, Self.Left)]
                    if None not in Routes:
                        Offset.append(Routes[0]["Index"] - Routes[1]["Index"])
                time.sleep(0.02)
            State = Self.Finish()
        Self.assertEqual(State["state"], "done", State)
        Self.assertTrue(Both, "both arms moved at once")
        Self.assertGreater(max(Offset), 0, "the left swings a half-beat behind the right")
        for Arm, Samples in Together.items():
            Self.assertGreater(Samples, 20, f"the {Arm.Label()}'s jaws move while its pan and wrist do")
        for Arm in Seen:
            Self.assertIsNone(Arm.MotionFault, Arm.status)
            Self.assertTrue(Arm.torque_enabled)
            Tolerance = Bridge.Collision.Model["JointTrackingAllowanceRaw"] + 4
            for Joint, Raw in Starts[Arm].items():
                Self.assertLessEqual(abs(Arm._slider_track_pos(Arm.servos[Joint], Arm.servos[Joint].present_raw)
                                         - Arm._slider_track_pos(Arm.servos[Joint], Raw)), max(Tolerance, 12),
                                     f"the {Arm.Label()}'s {Joint} is back where it started")
            # It did put its hand up and open it.
            Lift = Arm.servos["shoulder_lift"]
            Self.assertTrue(any(abs(Arm._slider_track_pos(Lift, Each["shoulder_lift"]) - Arm._slider_track_pos(Lift, Raised[Arm]["shoulder_lift"])) < 20
                                for Each in Seen[Arm]), f"the {Arm.Label()}'s hand went up")
            Jaws = Arm.servos["gripper"]
            Self.assertTrue(any(Arm._raw_to_track_fraction(Jaws, Each["gripper"]) > Wave.OpenFraction - 0.05 for Each in Seen[Arm]),
                            f"the {Arm.Label()}'s hand opened")
        Self.assertTrue(Self.Right.LastRoute["Done"] and Self.Left.LastRoute["Done"])

    def TestTheRightWavesAloneAndTheLeftNeverMoves(Self):
        Self.Ready = [Self.Right]
        Starts = {Arm: Self.Where(Arm) for Arm in (Self.Right, Self.Left)}
        Writes = len(Self.LeftBus.writes)
        with Servos((Self.Right, Self.RightBus), (Self.Left, Self.LeftBus)):
            Self.Start()
            State = Self.Finish()
        Self.assertEqual(State["state"], "done", State)
        Self.assertEqual(State["waving"], ["right arm"])
        Self.assertEqual(Self.Where(Self.Left), Starts[Self.Left], "the left arm stood still")
        Self.assertFalse([Write for Write in Self.LeftBus.writes[Writes:] if Write[0] == "Goal_Position"], "no goal sent to the left")
        for Joint, Raw in Starts[Self.Right].items():
            Servo = Self.Right.servos[Joint]
            Self.assertLessEqual(abs(Self.Right._slider_track_pos(Servo, Servo.present_raw) - Self.Right._slider_track_pos(Servo, Raw)), 12, Joint)

    def TestStopAndHoldMidWaveHoldsBothArms(Self):
        with patch.object(Bridge, "controller", Self.Right), patch.dict(Bridge.SecondArms, {"left": Self.Left}, clear=True), \
                patch.object(Bridge, "WaveRunner", Self.Runner):
            Self.Runner.Hooks.Generation = Bridge.PreemptGeneration
            with Servos((Self.Right, Self.RightBus), (Self.Left, Self.LeftBus)):
                Self.Start()
                Deadline = time.monotonic() + 120
                while Self.Runner.Status.Step != "waving" or Self.Left.MotionRoute is None:
                    Self.assertTrue(Self.Runner.Busy(), Self.Runner.State())
                    Self.assertLess(time.monotonic(), Deadline)
                    time.sleep(0.02)
                Self.assertEqual(Self.Right.ActiveMotionSpeedPercent(), 100, "mid-swing at the swings' speed")
                while not all(Arm.servos["wrist_flex"].command_speed for Arm in (Self.Right, Self.Left)):
                    Self.assertTrue(Self.Runner.Busy(), Self.Runner.State())
                    time.sleep(0.005)
                # The page's Stop and hold: a preempting stop_motion naming no arm (the socket bumps the generation first).
                Bridge.BumpPreemptGeneration()
                Ok, Text = Bridge.RunArmCommand({"type": "stop_motion"})
                Self.assertTrue(Ok, Text)
                State = Self.Finish()
                time.sleep(0.2)
                Self.assertEqual(State["state"], "stopped", State)
                Self.AssertHolding(Self.Right)
                Self.AssertHolding(Self.Left)
                Self.assertIsNone(Self.Right.MotionFault)
                Self.assertIsNone(Self.Left.MotionFault)

    def TestAJawStoppedMidSwingHoldsBothArmsNeverCoastingThem(Self):
        """Something in the left's jaws mid-swing: the wave ends with both arms held, torque on, no trip and no fault, well
        before the bridge's own stall trip, which would coast the arm."""
        Self.assertLess(Wave.JawStoppedS + 1, Bridge.ProtectionStallSeconds)
        with Servos((Self.Right, Self.RightBus), (Self.Left, Self.LeftBus)) as Motors:
            Self.Start()
            Deadline = time.monotonic() + 120
            while Self.Runner.Status.Step != "waving" or not (Self.Left.MotionRoute and Self.Left.servos["gripper"].command_speed):
                Self.assertTrue(Self.Runner.Busy(), Self.Runner.State())
                Self.assertLess(time.monotonic(), Deadline)
                time.sleep(0.01)
            Motors.Blocked.add((Self.LeftBus, "gripper"))
            State = Self.Finish()
            time.sleep(0.3)
        Self.assertEqual(State["state"], "failed", State)
        Self.assertIn("in the left arm's jaws", State["text"])
        for Arm in (Self.Right, Self.Left):
            Self.AssertHolding(Arm)
            Self.assertIsNone(Arm.MotionFault)
            Self.assertIsNone(Arm.ProtectionTrip)

    def TestAFaultOnOneArmMidWaveHoldsBoth(Self):
        with Servos((Self.Right, Self.RightBus), (Self.Left, Self.LeftBus)):
            Self.Start()
            Deadline = time.monotonic() + 120
            while Self.Runner.Status.Step != "waving" or Self.Right.MotionRoute is None or Self.Left.MotionRoute is None:
                Self.assertTrue(Self.Runner.Busy(), Self.Runner.State())
                Self.assertLess(time.monotonic(), Deadline)
                time.sleep(0.02)
            Self.Left.LatchMotionFault("left arm test fault", Joint="elbow_flex")
            State = Self.Finish()
            time.sleep(0.2)
        Self.assertEqual(State["state"], "failed", State)
        Self.assertIn("left arm", State["text"])
        Self.AssertHolding(Self.Right)
        Self.assertIsNone(Self.Right.MotionFault, "the healthy arm holds without a fault of its own")
        Self.assertIsNone(Self.Left.MotionRoute)


# ---- the bridge's side ----------------------------------------------------------------------------------------------

class BridgeTests(unittest.TestCase):
    def setUp(Self):
        Self.Right, Self.RightBus, Self.Left, Self.LeftBus = Pair()
        for Patcher in (patch.object(Bridge, "controller", Self.Right), patch.dict(Bridge.SecondArms, {"left": Self.Left}, clear=True)):
            Patcher.start()
            Self.addCleanup(Patcher.stop)

    def TestTheRightWavesAloneWhileTheLeftIsNotReadyAndBothOnceItIs(Self):
        Ready, Out = Bridge.WaveArms()
        Self.assertEqual(Ready, [Self.Right], "the left arm's mount is not touch-calibrated: the bottle demo's gate")
        Self.assertTrue(any("touch-calibrate the left arm's mount" in Each for Each in Out), Out)
        State = Bridge.StateMessage()["wave_demo"]
        Self.assertEqual(State["version"], Wave.Version)
        Self.assertEqual((State["needs"], State["arms"]), ([], ["right arm"]))
        with patch.object(Self.Left, "MountFitProblem", lambda *Args: None):
            Self.assertEqual(Bridge.WaveArms(), ([Self.Right, Self.Left], []))
            Self.Left.servos["gripper"].GraspHold = True
            Ready, Out = Bridge.WaveArms()
            Self.assertEqual(Ready, [Self.Right])
            Self.assertIn("holding something", Out[0])
        Self.Right.torque_enabled = False
        Ready, Out = Bridge.WaveArms()
        Self.assertEqual(Ready, [])
        Ok, Text = Bridge.RunArmCommand({"type": "wave_demo", "action": "start"})
        Self.assertFalse(Ok)
        Self.assertIn("hold the right arm (torque on)", Text)
        Self.assertFalse(Bridge.WaveRunner.Busy())

    def TestWithOneArmOnTheBridgeTheRightWaves(Self):
        with patch.dict(Bridge.SecondArms, {}, clear=True):
            Self.assertEqual(Bridge.WaveArms(), ([Self.Right], []))
            Self.assertEqual(Bridge.StateMessage()["wave_demo"]["arms"], ["right arm"])

    def TestWhileItRunsOtherCommandsWaitAndAStopEndsIt(Self):
        Self.assertTrue(Bridge.Preempts({"type": "wave_demo", "action": "stop"}))
        Self.assertFalse(Bridge.Preempts({"type": "wave_demo", "action": "start"}))
        with patch.object(Bridge.WaveRunner, "Busy", lambda: True), patch.object(Bridge.WaveRunner, "Cancel") as Cancel:
            Ok, Text = Bridge.RunArmCommand({"type": "move_servo", "name": "elbow_flex", "raw": 2000})
            Self.assertFalse(Ok)
            Self.assertIn("The wave is running", Text)
            Self.assertFalse(Bridge.RunArmCommand({"type": "go_home", "arm": "left"})[0])
            Self.assertIn("The wave is running", Bridge.RunArmCommand({"type": "bottle_demo", "action": "start"})[1])
            Self.assertIn("wait for the wave", Bridge.SkillNeeds())
            Self.assertTrue(Bridge.TaskUnderWay(), "neither arm coasts for the other while it waves")
            Self.assertNotIn("wave is running", Bridge.RunArmCommand({"type": "hand_guide", "enable": False})[1])
            Ok, Text = Bridge.RunArmCommand({"type": "stop_motion"})
            Self.assertTrue(Ok, Text)
            Cancel.assert_called()
            Cancel.reset_mock()
            Bridge.RunArmCommand({"type": "toggle_torque", "enable": False, "arm": "left"})
            Cancel.assert_called()
            Cancel.reset_mock()
            Bridge.EmergencyStopAll()
            Cancel.assert_called_with("the emergency stop")
        with patch.object(Bridge.DemoRunner, "Busy", lambda: True):
            Self.assertEqual(Bridge.WaveBlocked(), "wait for the bottle demo")
            Ok, Text = Bridge.RunArmCommand({"type": "wave_demo", "action": "start"})
            Self.assertFalse(Ok)
            Self.assertIn("wait for the bottle demo", Text)


Cases = (PoseTests, RunnerTests, RunTests, BridgeTests)


def load_tests(Loader, Tests, Pattern):
    """`python -m unittest TestWaveDemo` runs the Test* methods too (unittest names this hook)."""
    Prefixed = unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return unittest.TestSuite(Prefixed.loadTestsFromTestCase(Case) for Case in Cases)


def tearDownModule():
    TestTwoArms.tearDownModule()


if __name__ == "__main__":
    Loader = unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    try:
        Result = unittest.TextTestRunner(verbosity=2).run(unittest.TestSuite(Loader.loadTestsFromTestCase(Case) for Case in Cases))
    finally:
        tearDownModule()
    raise SystemExit(0 if Result.wasSuccessful() else 1)
