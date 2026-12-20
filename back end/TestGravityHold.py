"""Gravity feedforward and the hold integral (bridge_server.GravityFeedforward, HoldIntegral; gravity-ff-v1), offline on a
fake bus whose position hold is P-only: a joint parked at goal G rests at G + its sag, as the lift and elbow did in Test
Record 2 (2026-12-16 05:16 UTC: 13-17 steps off, every hold re-arm a lurch).

  python -m unittest TestGravityHold -v
"""
import unittest
from unittest.mock import patch

import bridge_server as Bridge
from feetech_simple import OperatingMode
from test_bridge_home import FakeBus, make_controller

Joint = "shoulder_lift"
Move = 300  # raw steps the joint is moved before it holds


class SaggingBus(FakeBus):
    """FakeBus whose position mode comes to rest Sag[name] steps from its goal (a P-only hold under a load)."""

    def __init__(Self) -> None:
        super().__init__()
        Self.Sag: dict[str, int] = {}
        Self.Stuck: set[str] = set()  # held by friction: its position hold does not move it

    def step(Self, name: str, steps_per_tick: int = 40) -> None:
        if Self.reg(name, "Operating_Mode") == OperatingMode.POSITION.value and name in Self.Stuck:
            return
        if Self.reg(name, "Operating_Mode") != OperatingMode.POSITION.value or not Self.Sag.get(name):
            return super().step(name, steps_per_tick)
        Speed = abs(Self.reg(name, "Goal_Speed"))
        Limit = min(steps_per_tick, Speed) if Speed else steps_per_tick
        Rest = Self.reg(name, "Goal_Position") + Self.Sag[name]
        Delta = (Rest - Self.position[name] + 2048) % 4096 - 2048
        Self.position[name] = (Self.position[name] + max(-Limit, min(Limit, Delta))) % 4096


def SaggingController():
    """make_controller (planner mocked) on a SaggingBus, recording bridge events."""
    with patch("test_bridge_home.FakeBus", SaggingBus):
        Controller, Bus = make_controller()
    Controller.refresh()
    Events = []
    Controller.EventSink = Events.append
    return Controller, Bus, Events


def Run(Controller, Bus, Seconds, Clock):
    """The 30 Hz control loop on a simulated clock (the integral's period is time.monotonic's)."""
    Clock["now"] = max(Clock.get("now", 0.0), Bridge.time.monotonic())
    with patch.object(Bridge.time, "monotonic", lambda: Clock["now"]):
        for _ in range(round(Seconds * 30)):
            Clock["now"] += 1 / 30
            for Name in Bridge.MOTOR_NAMES:
                Bus.step(Name, steps_per_tick=12)
            Controller.refresh()


def Error(Controller, Bus, Name=Joint):
    return (Bus.position[Name] - Controller.servos[Name].target_raw + 2048) % 4096 - 2048


def MoveAndHold(Controller, Bus, Seconds=12.0):
    Servo = Controller.servos[Joint]
    Target = Controller._clamp_raw(Servo, Servo.present_raw + Move)
    if Target == Servo.present_raw:
        Target = Controller._clamp_raw(Servo, Servo.present_raw - Move)
    Ok, Why = Controller.move_servo(Joint, Target)
    assert Ok, Why
    Clock = {}
    Run(Controller, Bus, Seconds, Clock)
    return Target


def Kinds(Events, Kind):
    return [Event for Event in Events if Event.get("kind") == Kind and Event.get("joint") == Joint]


class GravityHoldTests(unittest.TestCase):
    def TestASaggingJointEndsOnItsTargetWithNoHoldRearm(Self):
        # Sags 15 steps under the P-only hold: today's tolerance (12) is crossed on every stop, so the hold re-armed it.
        for Sag in (15, -15):
            with Self.subTest(Sag=Sag):
                Controller, Bus, Events = SaggingController()
                Bus.Sag[Joint] = Sag
                Target = MoveAndHold(Controller, Bus)
                Servo = Controller.servos[Joint]
                Self.assertIsNone(Controller.MotionFault, Controller.status)
                Self.assertIsNone(Servo.command_raw)
                Self.assertEqual(Kinds(Events, "hold_rearm"), [])
                Self.assertLess(abs(Error(Controller, Bus)), Bridge.HoldIntegralMinErrorRaw)
                # The goal register carries the offset; the target (what reached, the stall trip and the UI see) does not.
                Self.assertEqual(Servo.target_raw, Target)
                Goal = Bus.reg(Joint, "Goal_Position")
                Self.assertLess(abs(Goal - Target + Sag), Bridge.HoldIntegralMinErrorRaw)
                Self.assertLessEqual(abs(Servo.HoldFfRaw + Servo.HoldIntegralRaw), Bridge.HoldOffsetLimitRaw)
                Self.assertEqual(Controller.state_snapshot()["hold_offsets"][Joint]["target_raw"], Target)

    def TestTheIntegralStaysWithinItsCap(Self):
        # A sag past the cap (here 10): the offset stops at HoldOffsetLimitRaw and the joint rests off by the rest, inside
        # the band, on its position hold (no re-arm, no fault).
        with patch.object(Bridge, "HoldOffsetLimitRaw", 10), patch.object(Bridge, "GravityFeedforward", False):
            Controller, Bus, Events = SaggingController()
            Bus.Sag[Joint] = 20
            Target = MoveAndHold(Controller, Bus, Seconds=20.0)
        Servo = Controller.servos[Joint]
        Self.assertIsNone(Controller.MotionFault, Controller.status)
        Self.assertEqual(abs(Servo.HoldFfRaw + Servo.HoldIntegralRaw), 10)
        Self.assertEqual(abs(Error(Controller, Bus)), 10)
        Self.assertEqual(Servo.target_raw, Target)
        Self.assertEqual(Kinds(Events, "hold_rearm"), [])

    def TestAGoalSomethingElseWroteIsNotTrimmed(Self):
        # A torque re-assert writes the goal at the present position: the integral does not trim a goal it did not write;
        # the hold's re-arm (the behaviour before) takes the joint back, and its park offsets the goal afresh.
        Controller, Bus, Events = SaggingController()
        Bus.Sag[Joint] = 8
        MoveAndHold(Controller, Bus)
        Servo = Controller.servos[Joint]
        Self.assertEqual(Kinds(Events, "hold_rearm"), [])
        Bus.write("Goal_Position", Joint, Bus.position[Joint] + 10)  # rests past the tolerance
        Run(Controller, Bus, 6.0, {})
        Self.assertIsNone(Controller.MotionFault, Controller.status)
        Self.assertEqual(len(Kinds(Events, "hold_rearm")), 1)
        Self.assertEqual(Servo.HoldOffsetTarget, Servo.target_raw)
        Self.assertLess(abs(Error(Controller, Bus)), Bridge.HoldIntegralMinErrorRaw)

    def TestAJointFrictionHoldsDoesNotWindUp(Self):
        # Test Record 5 (06:22:19-06:22:30 UTC): the lift rested +7 steps off and never moved while the integral wound its
        # goal 22 steps further and its load climbed 208 -> 304. Now, inside the tolerance and not following, it freezes
        # after HoldIntegralStallSteps steps and unwinds to the offset it last moved with; moved again, it follows again.
        Controller, Bus, Events = SaggingController()
        Target = MoveAndHold(Controller, Bus)
        Servo = Controller.servos[Joint]
        Parked = Servo.HoldFfRaw + Servo.HoldIntegralRaw
        Bus.Stuck.add(Joint)
        Bus.position[Joint] = Target + 7
        Run(Controller, Bus, 6.0, {})
        Self.assertEqual(Servo.HoldIntegralFrozen, 7)
        # Unwound to the offset it last moved with (the park's, or a step after it that it followed), not past it.
        Self.assertEqual(Servo.HoldFfRaw + Servo.HoldIntegralRaw, Servo.HoldMovedOffsetRaw)
        Self.assertLessEqual(abs(Servo.HoldMovedOffsetRaw - Parked), Bridge.HoldIntegralStepRaw)
        Self.assertEqual(Bus.reg(Joint, "Goal_Position") - Target, Servo.HoldMovedOffsetRaw)
        Self.assertTrue(Kinds(Events, "hold_integral_frozen"))
        Self.assertEqual(Kinds(Events, "hold_rearm"), [])
        Self.assertIsNone(Controller.MotionFault, Controller.status)
        Self.assertEqual(Controller.state_snapshot()["hold_offsets"][Joint]["frozen_error_raw"], 7)
        # Loaded further (it now rests 3+ steps from where it froze), and free to move: the integral follows it in.
        Bus.Stuck.discard(Joint)
        Bus.Sag[Joint] = 20
        Bus.position[Joint] = Target + 20
        Run(Controller, Bus, 8.0, {})
        Self.assertIsNone(Servo.HoldIntegralFrozen)
        Self.assertLess(abs(Error(Controller, Bus)), Bridge.HoldIntegralMinErrorRaw)

    def TestAStuckJointPastTheToleranceWindsOnAsBefore(Self):
        # Past SLIDER_GOAL_TOLERANCE_RAW the integral is not frozen: it winds on to the cap (gravity-ff-v1's rule).
        Controller, Bus, Events = SaggingController()
        Target = MoveAndHold(Controller, Bus)
        Servo = Controller.servos[Joint]
        Bus.Stuck.add(Joint)
        Bus.position[Joint] = Target + 20
        Run(Controller, Bus, 12.0, {})
        Self.assertIsNone(Servo.HoldIntegralFrozen)
        Self.assertEqual(Servo.HoldFfRaw + Servo.HoldIntegralRaw, -Bridge.HoldOffsetLimitRaw)
        Self.assertEqual(Kinds(Events, "hold_rearm"), [])

    def TestAParkHoldsWhereTheJointStoppedNotOnTheTarget(Self):
        # 2026-12-17 06:35:49 UTC (forward reach): the velocity stop left the lift at 820 for 830, the park's goal on the
        # target + feedforward made it drop to 834 in one go, Aaran's "one singular jerk". The park now holds where the
        # joint stopped (+ the feedforward) when that is within the tolerance and short against gravity; further out, or
        # on the sag side, on the target as before. Only at a velocity flight's last stop.
        Controller, Bus, Events = SaggingController()
        Servo = Controller.servos[Joint]
        Servo.target_raw = Target = Controller._ik_raw_from_angle(Servo, 0.0)
        Ff = Controller.HoldFeedforwardRaw(Servo)
        Self.assertNotEqual(Ff, 0)
        Against = 1 if Ff > 0 else -1  # the feedforward's side: short of the target against gravity
        Controller.MotionRoute = {"Index": 1, "Path": [{}, {}]}  # its last stage (no "Start": no stage box clip)
        for Stopped, Expected in ((10 * Against, 10 * Against + Ff), (4 * Against, 4 * Against + Ff),
                                  # on the sag side it sags on past the target anyway: on the target, as before
                                  (-7 * Against, Ff),
                                  ((Bridge.SLIDER_GOAL_TOLERANCE_RAW + 5) * Against, Ff)):
            with Self.subTest(Stopped=Stopped):
                Servo.HoldOffsetTarget, Servo.present_raw = None, Target + Stopped
                Self.assertEqual(Controller.ParkGoalOffset(Servo, Target, True), Expected)
        for Flag in ("HoldIntegral", "ParkWhereStopped"):
            with Self.subTest(Off=Flag), patch.object(Bridge, Flag, False):
                Servo.HoldOffsetTarget, Servo.present_raw = None, Target + 10 * Against
                Self.assertEqual(Controller.ParkGoalOffset(Servo, Target, True), Ff)
        # A stage the route flies on from, and a park with no route (a hold re-arm): on the target, as before.
        for Route in ({"Index": 0, "Path": [{}, {}]}, None):
            Stopped = 10 * Against
            with Self.subTest(Route=Route):
                Controller.MotionRoute = Route
                Servo.HoldOffsetTarget, Servo.present_raw = None, Target + Stopped
                Self.assertEqual(Controller.ParkGoalOffset(Servo, Target, True), Ff)
        Controller.MotionRoute = None

    def TestFlagsOffHoldAsBefore(Self):
        # Both flags off: the park writes the target itself, and a 15-step sag is re-armed as before (hold-settle-v2).
        with patch.object(Bridge, "GravityFeedforward", False), patch.object(Bridge, "HoldIntegral", False):
            Controller, Bus, Events = SaggingController()
            Bus.Sag[Joint] = 15
            Target = MoveAndHold(Controller, Bus)
            Servo = Controller.servos[Joint]
            Self.assertIsNone(Servo.HoldOffsetTarget)
            Self.assertEqual((Servo.HoldFfRaw, Servo.HoldIntegralRaw), (0, 0))
            Self.assertEqual(Bus.reg(Joint, "Goal_Position") % 4096, Target)
            Self.assertEqual(Kinds(Events, "hold_integral"), [])
            Self.assertEqual(len(Kinds(Events, "hold_rearm")), Bridge.HOLD_SETTLE_REARMS)
            Self.assertEqual(Kinds(Events, "hold_settled")[-1]["details"]["error_raw"], 15)
            Self.assertEqual(Controller.state_snapshot()["hold_offsets"], {})

    def TestFeedforwardAimsAgainstThePredictedSag(Self):
        # The lift held out level carries the most torque: its feedforward is non-zero, opposite the sag the fit predicts,
        # grows with a held item, and is 0 during a calibration and for the gripper.
        Controller, Bus, Events = SaggingController()
        Servo = Controller.servos[Joint]
        Servo.target_raw = Controller._ik_raw_from_angle(Servo, 0.0)
        Plain = Controller.HoldFeedforwardRaw(Servo)
        Self.assertNotEqual(Plain, 0)
        Controller.servos["gripper"].GraspHold = True
        Self.assertGreater(abs(Controller.HoldFeedforwardRaw(Servo)), abs(Plain))
        Self.assertEqual(Controller.ParkGoalOffset(Controller.servos["gripper"], 700, True), 0)
        Controller.CalibrationActive = True
        Self.assertEqual(Controller.ParkGoalOffset(Servo, Servo.target_raw, True), 0)
        Self.assertIsNone(Servo.HoldOffsetTarget)


def load_tests(Loader, Tests, Pattern):
    Loader.testMethodPrefix = "Test"
    return Loader.loadTestsFromTestCase(GravityHoldTests)


if __name__ == "__main__":
    unittest.main()
