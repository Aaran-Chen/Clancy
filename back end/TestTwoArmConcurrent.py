"""Both arms moving at once (TwoArmMotion.py; Aaran 2026-11-17: "I want to be able to have the two arms at once").
Offline: the right arm on TestSafety's fake bus with the real planner, the left on its own fake bus (TestTwoArms.Pair);
no serial port, camera or live bridge is touched, and nothing moves on its own (each route stays where the test puts it).

Clash       the pure check: stage boxes apart are certified; ones whose poses meet in the CAD refused; ones only too
            close to certify apart (out of budget, or within the leaf size) a near miss, a warning (Aaran 2026-11-18:
            refuse only when sure it collides).
Together    two routes clear of each other run together; each is watched against the other's route, not its pose.
Crossing    a route whose stage boxes hold a pose meeting the moving arm's in the CAD is refused before anything is
            sent; one that only passes close runs, with a warning.
Hold both   one arm far behind its timeline, a fault on one, one stopped before its end, one leaving its route: both
            hold (torque on, no fault on the healthy arm). A route that ends as planned lets the other carry on.
Dispatch    a route is never started beside a moving arm unless it was certified against that very route.
Fallback    Arms.json "Motion": "one-at-a-time": a move waits for the other arm to stand still, as before.
Stop        Stop with no arm named stops both.

Run:  python TestTwoArmConcurrent.py
"""
import os
import unittest
from unittest.mock import patch

os.environ.setdefault("SO101_DEPTH_CAMERA", "0")
os.environ.setdefault("SO101_RECORDER", "0")

import TestTwoArms  # noqa: E402  (sets up its scratch folder and fixtures)
from TestTwoArms import Bridge, Pair, Names  # noqa: E402
import TwoArmMotion  # noqa: E402

Np = TwoArmMotion.Np


def Goal(Arm, Changes):
    """A joint goal (raw) Changes degrees from where Arm stands."""
    Angles = Arm._current_ik_angles()
    return {Name: Arm._ik_raw_from_angle(Arm.servos[Name], Angles[Name] + Delta) for Name, Delta in Changes.items()}


def Move(Arm, Changes):
    """Start a joint move on Arm (the route command every manual move sends), one joint at a time as the panel does."""
    (Name, Raw), = Goal(Arm, Changes).items()
    if Arm.ArmId == "left":
        return Arm.handle_command({"type": "move_servo", "name": Name, "raw": Raw})
    return Arm.move_servo(Name, Raw)


def Concurrent(*Arms, Mode="concurrent"):
    for Arm in Arms:
        Arm.ArmsConfig = {**Arm.ArmsConfig, "Motion": Mode}


class ClashTests(unittest.TestCase):
    def setUp(Self):
        Self.Right, _, Self.Left, _ = Pair()

    def Stages(Self, Arm, Changes):
        Start = {Name: Servo.present_raw for Name, Servo in Arm.servos.items()}
        return Arm.RouteEnvelopes([{**Start, **Goal(Arm, Changes)}], Start)

    def TestStageBoxesApartAreCertifiedAndMeetingOnesRefused(Self):
        Right, Left = Self.Right, Self.Left
        # Panned away from each other: apart.
        Self.assertIsNone(TwoArmMotion.RouteClash(Right.arm_geometry, Self.Stages(Right, {"shoulder_pan": -40}), "Right",
                                                  Left.arm_geometry, Self.Stages(Left, {"shoulder_pan": 40}), "Left", "left arm"))
        # Panned toward each other, into the space between the mounts: refused, naming the parts that meet in the CAD.
        Reason = TwoArmMotion.RouteClash(Right.arm_geometry, Self.Stages(Right, {"shoulder_pan": 60}), "Right",
                                         Left.arm_geometry, Self.Stages(Left, {"shoulder_pan": -30}), "Left", "left arm")
        Self.assertIsNotNone(Reason)
        Self.assertIn("left arm's", Reason)
        Self.assertIn("meet in the CAD", Reason)

    def TestOutOfBudgetIsANearMissNeverAPass(Self):
        # No pair of poses found meeting in the CAD, none certified apart either: not knowing warns (it refused before).
        Right, Left = Self.Right, Self.Left
        Clash, Near = TwoArmMotion.RouteMeeting(Right.arm_geometry, Self.Stages(Right, {"shoulder_pan": 15}), "Right",
                                                Left.arm_geometry, Self.Stages(Left, {"shoulder_pan": -15}), "Left",
                                                "left arm", Budget=0)
        Self.assertIsNone(Clash)
        Self.assertIn("too close to be certified apart", Near)

    def TestPanningCloseWithoutAContactIsANearMiss(Self):
        # Toward each other, but no pose of either meets the other in the CAD (a 31 x 31 grid over both pans found none):
        # a near miss, never a clash. It was refused while each arm's link boxes carried a 1 cm clearance.
        Right, Left = Self.Right, Self.Left
        Clash, Near = TwoArmMotion.RouteMeeting(Right.arm_geometry, Self.Stages(Right, {"shoulder_pan": 25}), "Right",
                                                Left.arm_geometry, Self.Stages(Left, {"shoulder_pan": -30}), "Left",
                                                "left arm")
        Self.assertIsNone(Clash)
        Self.assertIsNotNone(Near)
        Self.assertIsNone(TwoArmMotion.RouteClash(Right.arm_geometry, Self.Stages(Right, {"shoulder_pan": 25}), "Right",
                                                  Left.arm_geometry, Self.Stages(Left, {"shoulder_pan": -30}), "Left"))

    def TestEachStageBoxHoldsWhatTheRouteMonitorAllows(Self):
        """A stage box is the monitor's envelope (start to goal, reach, allowance) plus the hold margin, in degrees."""
        Right = Self.Right
        Start = {Name: Servo.present_raw for Name, Servo in Right.servos.items()}
        Target = {**Start, **Goal(Right, {"shoulder_pan": -20})}
        (Low, High), = Right.RouteEnvelopes([Target], Start)
        Pad = (Bridge.Collision.Model["JointTrackingAllowanceRaw"] + Bridge.ROUTE_EXIT_HOLD_MARGIN_RAW) * 360 / 4096
        Pan = Names.index("shoulder_pan")
        Angles = Right._current_ik_angles()
        Self.assertAlmostEqual(Low[Pan], Angles["shoulder_pan"] - 20 - Pad, delta=0.2)
        Self.assertAlmostEqual(High[Pan], Angles["shoulder_pan"] + Pad, delta=0.2)
        Elbow = Names.index("elbow_flex")
        Self.assertAlmostEqual(High[Elbow] - Low[Elbow], 2 * Pad, delta=0.2, msg="a joint that holds still keeps the pad only")


class ConcurrentTests(unittest.TestCase):
    def setUp(Self):
        Self.Right, Self.RightBus, Self.Left, Self.LeftBus = Pair()
        Concurrent(Self.Right, Self.Left)

    def Together(Self):
        """The left arm panning out to its side, then the right arm out to its own: both running."""
        Ok, Text = Move(Self.Left, {"shoulder_pan": 15})
        Self.assertTrue(Ok, Text)
        Ok, Text = Move(Self.Right, {"shoulder_pan": -15})
        Self.assertTrue(Ok, Text)
        Self.assertIsNotNone(Self.Left.MotionRoute)
        Self.assertIsNotNone(Self.Right.MotionRoute)
        return Self.Right.MotionRoute, Self.Left.MotionRoute

    def AssertHolding(Self, Arm, Why):
        Self.assertIsNone(Arm.MotionRoute, f"the {Arm.Label()} stopped")
        Self.assertTrue(Arm.torque_enabled, "holding, not coasting")
        Self.assertIsNone(Arm.MotionFault)
        Self.assertIn(Why, Arm.status)

    def TestTwoClearRoutesRunTogether(Self):
        Right, Left = Self.Right, Self.Left
        RightRoute, LeftRoute = Self.Together()
        Self.assertEqual(RightRoute["CheckedAgainst"], {"left": LeftRoute["Token"]}, "certified beside the left arm's route")
        Self.assertEqual(LeftRoute["CheckedAgainst"], {}, "the left arm started beside a standing right arm")
        # Each arm moving along its route (the left's pan well past the 24-step tolerance a standing arm gets): no hold.
        for Step in range(5):
            for Arm, Bus in ((Left, Self.LeftBus), (Right, Self.RightBus)):
                Pan = Arm.servos["shoulder_pan"]
                Toward = Arm.MotionRoute["Path"][-1]["shoulder_pan"]
                Pan.present_raw = Bus.position["shoulder_pan"] = round(Pan.present_raw + (Toward - Pan.present_raw) * 0.3)
            Right.CheckMotionRoute()
            Left.CheckMotionRoute()
            Self.assertIsNotNone(Right.MotionRoute, Right.status)
            Self.assertIsNotNone(Left.MotionRoute, Left.status)
        # The left arm's route ends as planned: the right arm carries on beside where it stopped.
        Left.RouteEndedAsPlanned(Left.MotionRoute)
        Left.MotionRoute = None
        Right.CheckMotionRoute()
        Self.assertIsNotNone(Right.MotionRoute, Right.status)
        # The state says which mode the bridge runs.
        with patch.object(Bridge, "controller", Right), patch.dict(Bridge.SecondArms, {"left": Left}, clear=True):
            Self.assertEqual(Bridge.StateMessage()["two_arm_motion"], "concurrent")

    def TestTwoCrossingRoutesAreRefused(Self):
        Right, Left = Self.Right, Self.Left
        Ok, Text = Move(Left, {"shoulder_pan": -30})  # toward the right arm, into the space between the mounts
        Self.assertTrue(Ok, Text)
        Writes = len(Self.RightBus.writes)
        Ok, Text = Move(Right, {"shoulder_pan": 60})  # toward the left arm, across its route (clear of where it stands)
        Self.assertFalse(Ok)
        Self.assertIn("its route could meet the left arm's, which is moving", Text)
        Self.assertIn("meet in the CAD", Text)
        Self.assertIn("No motion sent", Text)
        Self.assertIsNone(Right.MotionRoute)
        Self.assertEqual(len(Self.RightBus.writes), Writes, "nothing reached the right arm's servos")
        Self.assertIsNotNone(Left.MotionRoute, "the left arm's route goes on")

    def TestTwoRoutesPassingCloseRunTogetherWithAWarning(Self):
        # Aaran 2026-11-18: a pass close to the other arm's route that never meets it in the CAD runs, and says so.
        Right, Left = Self.Right, Self.Left
        Ok, Text = Move(Left, {"shoulder_pan": -30})
        Self.assertTrue(Ok, Text)
        Ok, Text = Move(Right, {"shoulder_pan": 25})
        Self.assertTrue(Ok, Text)
        Self.assertIn("Warning: passes close to the left arm's route", Text)
        Self.assertIn("no contact in the CAD", Text)
        Self.assertEqual(Right.MotionRoute["CheckedAgainst"], {"left": Left.MotionRoute["Token"]})

    def TestOneArmLaggingHoldsBoth(Self):
        Right, Left = Self.Right, Self.Left
        Self.Together()
        Stall = lambda Arm: Arm.MotionRoute.__setitem__(
            "StageStartedAt", Arm.MotionRoute["StageStartedAt"] - (3 * TwoArmMotion.LagFactor * Arm.MotionRoute["StageExpectS"] + 60))
        # The left arm stalls: its stage has run far longer than its timeline allows. The right arm's monitor sees it
        # first: it holds, and the left (whose companion's route then ended before its end) holds too.
        Stall(Left)
        Self.assertIn("has run", Left.RouteLagReason(Left.MotionRoute))
        Right.CheckMotionRoute()
        Self.AssertHolding(Right, "the left arm fell behind its route's timeline")
        Left.CheckMotionRoute()
        Self.AssertHolding(Left, "both arms hold")
        # The other way round: the lagging arm's own monitor sees it first and holds; then the other holds.
        Self.Together()
        Stall(Left)
        Left.CheckMotionRoute()
        Self.AssertHolding(Left, "the left arm fell behind its route's timeline")
        Right.CheckMotionRoute()
        Self.AssertHolding(Right, "the left arm's route stopped before its end")
        # One arm moving alone is never judged on its timeline (a slow single move holds nothing).
        Self.assertTrue(Move(Left, {"shoulder_pan": 15})[0])
        Stall(Left)
        Left.CheckMotionRoute()
        Self.assertIsNotNone(Left.MotionRoute, Left.status)

    def TestAFaultOnOneHoldsBoth(Self):
        Right, Left = Self.Right, Self.Left
        Self.Together()
        # A latched fault coasts the arm: said as its torque going off, as with one arm at a time (PeersApart).
        Left.LatchMotionFault("left arm test fault", Joint="elbow_flex")
        Self.assertIsNotNone(Left.MotionFault)
        Self.assertFalse(Left.torque_enabled)
        Right.CheckMotionRoute()
        Self.AssertHolding(Right, "the left arm's torque went off")

    def TestAFaultThatKeepsItsTorqueHoldsBothToo(Self):
        Right, Left = Self.Right, Self.Left
        Self.Together()
        Left.MotionFault = "left arm test fault"
        Right.CheckMotionRoute()
        Self.AssertHolding(Right, "the left arm latched a fault")

    def TestOneStoppedBeforeItsEndHoldsTheOther(Self):
        Right, Left = Self.Right, Self.Left
        Self.Together()
        Left.StopMotion("Stop pressed on the left arm")  # its own Stop, holding: still not as planned
        Self.assertTrue(Left.torque_enabled)
        Right.CheckMotionRoute()
        Self.AssertHolding(Right, "the left arm's route stopped before its end")

    def TestTheOtherArmTorqueOffOrStaleHoldsBoth(Self):
        Right, Left = Self.Right, Self.Left
        Self.Together()
        # Aaran 2026-11-18 ("TS DOES NOT MATTER"): a feedback dropout on the other arm no longer holds both; its torque
        # going off still does (TestTheOtherArmTorqueOff...).
        Left.servos["wrist_flex"].FeedbackOk = False
        Right.CheckMotionRoute()
        Self.assertIsNotNone(Right.MotionRoute, "the right arm keeps running through the left arm's dropout")

    def TestALeftArmLeavingItsRouteHoldsItAndThenTheRight(Self):
        """The left arm's own monitor holds it when a joint leaves its checked route; the right sees that route end
        other than as planned."""
        Right, Left = Self.Right, Self.Left
        Self.Together()
        Servo = Left.servos["elbow_flex"]
        Servo.present_raw = Self.LeftBus.position["elbow_flex"] = (Servo.present_raw + 60) % 4096  # 60 steps off its route
        Left.CheckMotionRoute()
        Self.assertIsNone(Left.MotionRoute)
        Right.CheckMotionRoute()
        Self.assertIsNone(Right.MotionRoute)
        Self.assertIn("left arm", Right.status)

    def TestARouteIsNeverDispatchedBesideAMovingArmItWasNotCheckedAgainst(Self):
        Right, Left = Self.Right, Self.Left
        Self.assertTrue(Move(Left, {"shoulder_pan": 15})[0])
        with Right.lock:
            Snapshot = Right.PlanningSnapshot()
        Self.assertIsNotNone(Snapshot.PlannedPeers["left"]["Reservation"])
        Start = {Name: Servo.present_raw for Name, Servo in Right.servos.items()}
        Path = [{**Start, **Goal(Right, {"shoulder_pan": -15})}]
        Self.assertIn("was not checked against this one", Right.PeerPlanRefusal(Snapshot, Path))
        Self.assertIsNone(Snapshot.PeerRouteClash(Path, Start))
        Self.assertIsNone(Right.PeerPlanRefusal(Snapshot, Path), "certified beside the left arm's route: it may start")
        Self.assertIn("was not checked against this one", Right.PeerPlanRefusal(Snapshot, list(Path)), "only that very route")
        # The left arm's route stopped while this one planned: not started.
        Left.StopMotion("Stop pressed on the left arm")
        Self.assertIn("the left arm's route stopped before its end while this route planned", Right.PeerPlanRefusal(Snapshot, Path))

    def TestNeverBesideAnArmPlanningOrMovingWithoutARoute(Self):
        Right, Left = Self.Right, Self.Left
        Token = object()
        Left.MotionsStarting.add(Token)  # the left arm planning: its route is not known yet
        Ok, Text = Move(Right, {"shoulder_pan": -40})
        Self.assertFalse(Ok)
        Self.assertIn("the left arm is about to move", Text)
        Left.MotionsStarting.discard(Token)
        Left.servos["elbow_flex"].command_raw = Left.servos["elbow_flex"].present_raw + 50  # a stream that is no route
        Ok, Text = Move(Right, {"shoulder_pan": -40})
        Self.assertFalse(Ok)
        Self.assertIn("moving without a checked route", Text)

    def TestAStopNamingNoArmStopsBoth(Self):
        Right, Left = Self.Right, Self.Left
        Self.Together()
        with patch.object(Bridge, "controller", Right), patch.dict(Bridge.SecondArms, {"left": Left}, clear=True):
            Ok, Text = Bridge.RunArmCommand({"type": "stop_motion"})
        Self.assertIsNone(Right.MotionRoute)
        Self.assertIsNone(Left.MotionRoute)
        Self.assertTrue(Right.torque_enabled and Left.torque_enabled)


class FallbackTests(unittest.TestCase):
    def TestOneAtATimeWaitsForTheOtherArm(Self):
        Right, _, Left, _ = Pair()
        Concurrent(Right, Left, Mode="one-at-a-time")
        Self.assertTrue(Move(Left, {"shoulder_pan": 40})[0])
        Ok, Text = Move(Right, {"shoulder_pan": -40})
        Self.assertFalse(Ok)
        Self.assertIn("One arm moves at a time", Text)
        Self.assertEqual(Right.TwoArmMotion(), "one-at-a-time")

    def TestAnUnknownOrMissingSettingIsOneAtATime(Self):
        Right, _, Left, _ = Pair()
        Concurrent(Right, Mode="both please")
        Self.assertEqual(Right.TwoArmMotion(), "one-at-a-time")
        Right.ArmsConfig = {key: value for key, value in Right.ArmsConfig.items() if key != "Motion"}
        Self.assertEqual(Right.TwoArmMotion(), "one-at-a-time")
        Self.assertEqual(Bridge.ArmPorts.LoadArms().get("Motion"), "concurrent", "Arms.json asks for both at once")


Cases = (ClashTests, ConcurrentTests, FallbackTests)


def load_tests(Loader, Tests, Pattern):
    """`python -m unittest TestTwoArmConcurrent` runs the Test* methods too (unittest names this hook)."""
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
