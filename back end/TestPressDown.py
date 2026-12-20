"""PRESS DOWN (RouteRunner.py): the tool straight down until it touches the desk or the item, or max_cm, as a route waypoint
({"action": "press_down"}) and as POST /press_down. Offline: the bridge's own controller on a fake motor bus
(TestSafety.MakeController) stepped in a thread (TestRouteRunner.Servos), a desk simulated by the bus refusing any step
that would take the tool point under its z (the whole arm stops there, as against a real desk); no serial port, camera or
live bridge is touched.

Run:  python TestPressDown.py
"""
import math
import random
import threading
import time
import unittest

import TestRouteRunner  # noqa: F401  (sets up the scratch folder, fixtures and the fake bus harness)
from TestRouteRunner import GraspRaw, RouteTests, Servos  # noqa: E402
import bridge_server as Bridge  # noqa: E402
import RouteRunner  # noqa: E402
from arm_geometry import forward_tip_position  # noqa: E402

Names = Bridge.MOTOR_NAMES


class Desk(Servos):
    """The fake bus with a desk at DeskZ (model frame, cm): a joint's tick that would take the tool point down under it is
    undone (the arm cannot push through it). Each joint moves at its commanded Goal_Speed in steps/s (the real servo's
    unit; the plain fake bus takes it per tick), at most StepRaw a tick, so the slow press runs at a real arm's pace."""

    # Present_Load as the arm reads it on a free descent (2026-12-03/04 push-ins' baselines: lift 34..65, elbow 144..196,
    # wrist -24..-34), wandering +-Noise a reading and drifting Drift units per cm of tip height (gravity as the pose changes).
    FreeLoad = {"shoulder_lift": 50, "elbow_flex": 170, "wrist_flex": -30}
    Noise, Drift = 45, 12
    # SOFT FINGERS (live 2026-12-11): past the desk top the fingers bend and the arm keeps moving, the joints' loads rising
    # by Stiffness units a cm under the desk (signed per joint as the push opposes its holding load).
    Stiffness = {"shoulder_lift": -260, "elbow_flex": -220, "wrist_flex": 120}

    def __init__(Self, Arm, Bus, DeskZ=None, Soft=False, **Options):
        super().__init__(Arm, Bus, **Options)
        Self.DeskZ, Self.Soft = DeskZ, Soft
        Self.Blocked = 0
        Self.Random = random.Random(7)
        Self.Deepest = 0.0  # the farthest under the desk top the tip went (cm), soft fingers bending

    def TipZ(Self):
        Angles = {Name: Self.Arm._ik_angle_from_raw(Self.Arm.servos[Name], Self.Bus.position[Name]) for Name in Names}
        return forward_tip_position(Self.Arm.arm_geometry, Angles)["z"]

    def Loads(Self):
        Tip = Self.TipZ()
        Under = 0.0 if Self.DeskZ is None else max(0.0, Self.DeskZ - Tip)
        Self.Deepest = max(Self.Deepest, Under)
        for Joint, Base in Self.FreeLoad.items():
            Value = Base + Self.Drift * Tip + Self.Random.uniform(-Self.Noise, Self.Noise) + Self.Stiffness[Joint] * Under
            Self.Bus.registers[("Present_Load", Joint)] = int(max(-1000, min(1000, Value)))

    def Loop(Self):
        while not Self.Stopped.is_set():
            if Self.Bus.torque_enabled:
                for Name in Names:
                    Was, Before = Self.TipZ(), Self.Bus.position[Name]
                    Rate = abs(Self.Bus.reg(Name, "Goal_Speed"))
                    Self.Bus.step(Name, steps_per_tick=min(Self.StepRaw, max(1, math.ceil(Rate * Self.Period))) if Rate
                                  else Self.StepRaw)
                    # A hard desk resists a joint's step only where it takes the tool point down under its top; soft
                    # fingers let it through (they bend) and the loads say so.
                    if not Self.Soft and Self.DeskZ is not None and Self.TipZ() < Self.DeskZ and Self.TipZ() < Was:
                        Self.Bus.position[Name] = Before
                        Self.Blocked += 1
                Self.Loads()
            Self.Arm.refresh()
            time.sleep(Self.Period)


class PressTests(RouteTests):
    """RouteTests' setUp (the controller, the hooks), the press starting 6 cm over the desk top in front of the arm
    (display frame x -10, y 35, the desk at lib/ClancyQuick.ts QuickFacts.DeskZCm -2.3), the wrist pitched -60."""

    def setUp(Self):
        super().setUp()
        Self.Grasp = RouteRunner.DisplayToModel(Self.Arm, {"x": -10.0, "y": 35.0, "z": -2.3 + 6})  # in front of the right arm
        Self.Pitch = -60.0

    def Press(Self, Waypoints, DeskZ=None, During=None, Soft=False, **Fields):
        with Desk(Self.Arm, Self.Bus, DeskZ, Soft=Soft) as Sim:
            if During is None:
                Out = RouteRunner.Execute({"waypoints": Waypoints, **Fields}, Self.Hooks, Self.Generation[0])
            else:
                Out = {}
                Thread = threading.Thread(target=lambda: Out.update(RouteRunner.Execute(
                    {"waypoints": Waypoints, **Fields}, Self.Hooks, Self.Generation[0])))
                Thread.start()
                During()
                Thread.join(120)
                Self.assertFalse(Thread.is_alive(), "the route returned")
            Self.Sim = Sim
            return Out

    def TipZ(Self):
        Angles = {Name: Self.Arm._ik_angle_from_raw(Servo, Servo.present_raw) for Name, Servo in Self.Arm.servos.items()}
        return forward_tip_position(Self.Arm.arm_geometry, Angles)["z"]

    def AssertHeldCleanly(Self):
        Self.assertIsNone(Self.Arm.MotionRoute)
        Self.assertTrue(Self.Arm.torque_enabled)
        Self.assertIsNone(Self.Arm.MotionFault)
        Self.assertFalse(Self.Arm.ProtectionTrip)

    def TestContactWithTheDeskStopsBacksOffAndReportsItsZ(Self):
        Desk = Self.Grasp["z"] - 2.5
        Result = Self.Press([Self.Move(0, jaws=5.533), {"action": "press_down", "max_cm": 5}], DeskZ=Desk)
        Self.assertTrue(Result["ok"], Result)
        Press = Result["results"][-1]
        Self.assertEqual(Press["index"], 1)
        Self.assertIs(Press["contact"], True, Press)
        Self.assertTrue(Press["reason"].startswith("contact"), Press)
        Self.assertAlmostEqual(Press["contact_z_cm"], Desk, delta=0.4)
        Self.assertAlmostEqual(Press["pressed_cm"], 2.5, delta=0.5)
        Self.assertGreater(Self.Sim.Blocked, 0, "the desk stopped the arm")
        Self.assertTrue(Press["back_off"].startswith("backed off"), Press)
        Self.assertGreater(Self.TipZ(), Press["contact_z_cm"] + 0.15, "backed off the desk")
        Self.AssertHeldCleanly()

    def TestContactJustAboveTheCutoffIsStillSeen(Self):
        """The advance is aimed past the cutoff so its stall rule is still armed there: a desk 4.6 cm down on a 5 cm press."""
        Desk = Self.Grasp["z"] - 4.6
        Result = Self.Press([Self.Move(0), {"action": "press_down"}], DeskZ=Desk)
        Press = Result["results"][-1]
        Self.assertIs(Press["contact"], True, Result)
        Self.assertAlmostEqual(Press["contact_z_cm"], Desk, delta=0.4)
        Self.AssertHeldCleanly()

    def TestNoContactStopsAtMaxCm(Self):
        Result = Self.Press([Self.Move(0), {"action": "press_down", "max_cm": 3}])
        Self.assertTrue(Result["ok"], Result)
        Press = Result["results"][-1]
        Self.assertIs(Press["contact"], False, Press)
        Self.assertIsNone(Press["contact_z_cm"])
        Self.assertIn("no contact within 3 cm", Press["reason"])
        Self.assertGreaterEqual(Press["pressed_cm"], 2.65)
        Self.assertLessEqual(Press["pressed_cm"], 3.4, "stopped at the cutoff, not at the advance's aim past it")
        Self.assertAlmostEqual(Self.TipZ(), Self.Grasp["z"] - Press["pressed_cm"], delta=0.3)
        Self.assertTrue(Press["press_baseline"], "the free descent's loads were read and frozen as the baseline")
        Self.assertLess(max(Press["press_peak"].values()), RouteRunner.PressRiseUnits, "free loads stayed under the rule")
        Self.assertGreater(len(Press["load_trace"]), 5)
        Self.AssertHeldCleanly()

    def TestSoftFingersThatBendOnTheDeskAreStoppedByTheirLoad(Self):
        """Live 2026-12-11: the soft fingers met the desk, bent, and the arm kept moving (the tip 1.5 cm under the desk top,
        no stall); only the joints' loads rose. The press's load rule stops it within a few millimetres of bending."""
        Desk = Self.Grasp["z"] - 2.0
        # To the start first with no desk: from the rest pose the tip may start under that plane (the live home preset puts
        # it 4.8 cm under it), and Deepest is to measure the press alone.
        Self.assertTrue(Self.Press([Self.Move(0)])["ok"])
        Result = Self.Press([{"action": "press_down", "max_cm": 5}], DeskZ=Desk, Soft=True)
        Self.assertTrue(Result["ok"], Result)
        Press = Result["results"][-1]
        Self.assertIs(Press["contact"], True, Press)
        Self.assertIn("load rose", Press["reason"])
        Self.assertEqual(Self.Sim.Blocked, 0, "nothing blocked the arm: only the loads told")
        Self.assertLess(Self.Sim.Deepest, 1.25, "stopped before the 1.5 cm the live fingers bent")
        Self.assertLess(Press["pressed_cm"], 2.0 + 1.25, "the press's own report agrees")
        Self.assertAlmostEqual(Press["contact_z_cm"], Desk, delta=1.0)
        Self.assertIsNotNone(Press["press_load_stop"])
        Self.assertEqual(Press["press_load_stop"]["cause"], "load")
        Self.assertTrue(Press["back_off"].startswith("backed off"), Press["back_off"])
        Self.AssertHeldCleanly()

    def TestTheGlobalContactLoadRuleIsUntouched(Self):
        Self.assertFalse(Bridge.ContactStop.LoadStop, "every other contact advance only records its loads")

    def TestPressFromItsOwnStartPointAndTheStandaloneEndpoint(Self):
        """x, y, z, pitch on the waypoint (display frame): moved there first, then pressed; /press_down runs the same."""
        Start = RouteRunner.ModelToDisplay(Self.Arm, {Axis: Self.Grasp[Axis] for Axis in "xyz"})
        Desk = Self.Grasp["z"] - 1.5
        # From rest the tip starts under that desk plane (the sim's desk is a plane everywhere): place it over it first.
        Self.assertTrue(Self.Press([Self.Move(1)])["ok"])
        with Desk_(Self, Desk):
            Out = RouteRunner.PressDown({"frame": "display", **Start, "pitch": Self.Pitch, "max_cm": 4}, Self.Hooks,
                                        Self.Generation[0])
        Self.assertTrue(Out["ok"], Out)
        Self.assertIs(Out["contact"], True, Out)
        Display = Self.Arm.VisualPointFromModelPoint({"x": 0, "y": 0, "z": Desk})["z"]
        Self.assertAlmostEqual(Out["contact_z_cm"], Display, delta=0.4, msg="reported in the request's frame")
        Self.assertAlmostEqual(Out["pressed_cm"], 1.5, delta=0.5)
        Self.AssertHeldCleanly()

    def TestStopMidPressHalts(Self):
        def Stop():
            Deadline = time.monotonic() + 60
            while Self.Arm.MotionRoute is None or Self.Arm.MotionRoute.get("Contact") is None:
                Self.assertLess(time.monotonic(), Deadline)
                time.sleep(0.01)
            time.sleep(0.1)
            Self.Generation[0] += 1  # the page's Stop
            Self.Arm.StopMotion("Stop pressed")
        Result = Self.Press([Self.Move(0), {"action": "press_down"}], During=Stop)
        Self.assertFalse(Result["ok"])
        Self.assertEqual((Result["stopped_at"], Result["stop_reason"]), (1, "stopped"), Result)
        Press = Result["results"][-1]
        Self.assertIs(Press["contact"], False)
        Self.assertLess(Press["pressed_cm"], 4.5, "halted before the cutoff")
        Self.AssertHeldCleanly()

    def TestUnreachableIsRefusedAndNothingMoves(Self):
        Before, Writes = Self.Where(), len(Self.Bus.writes)
        Far = {**Self.Move(0), "y": Self.Grasp["y"] + 80}
        Result = Self.Press([{"action": "press_down", **Far}])
        Self.assertEqual(Result["refused"]["index"], 0, Result)
        Self.AssertNothingMoved(Before, Writes)
        # A start the arm reaches whose bottom it does not: out along its reach at the shoulder's height.
        Found = None
        for Out in range(20, 60, 2):
            Point = {"x": Self.Grasp["x"], "y": float(Out), "z": 12.0, "pitch": 0.0}
            try:
                RouteRunner.Check(Self.Arm, RouteRunner.Parse([Point]), "model")
            except RouteRunner.Refused:
                continue
            try:
                RouteRunner.Check(Self.Arm, RouteRunner.Parse([{"action": "press_down", "max_cm": 6, **Point}]), "model")
            except RouteRunner.Refused as Why:
                Found = Why
                break
        Self.assertIsNotNone(Found, "some reachable start has an unreachable bottom")
        Self.assertIn("press_down cannot go 6 cm straight down", Found.Reason)
        Self.AssertNothingMoved(Before, Writes)

    def TestBadPressWaypointsAreRefused(Self):
        for Point in ({"action": "press_down", "max_cm": 0}, {"action": "press_down", "max_cm": 7},
                      {"action": "press_down", "x": 1, "y": 2}, {"action": "press_down", "max_cm": "deep"}):
            Result = RouteRunner.Execute({"waypoints": [Point]}, Self.Hooks, 0)
            Self.assertFalse(Result["ok"])
            Self.assertEqual(Result["refused"]["index"], 0, (Point, Result))

    def TestTheBridgeServesIt(Self):
        Self.assertTrue(any(getattr(Route, "path", None) == "/press_down" for Route in Bridge.app.routes))
        Result = Bridge.PressDown({"arm": "nowhere"})
        Self.assertFalse(Result["ok"])
        Self.assertIn("contact", Result)


class Desk_:
    def __init__(Self, Test, DeskZ):
        Self.Sim = Desk(Test.Arm, Test.Bus, DeskZ)

    def __enter__(Self):
        return Self.Sim.__enter__()

    def __exit__(Self, *Exc):
        return Self.Sim.__exit__(*Exc)


def load_tests(Loader, Tests, Pattern):
    Prefixed = unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    Names_ = [Name for Name in Prefixed.getTestCaseNames(PressTests) if Name not in dir(RouteTests) or Name == "TestTheBridgeServesIt"]
    return unittest.TestSuite(PressTests(Name) for Name in Names_ if Name in PressTests.__dict__)


def tearDownModule():
    TestRouteRunner.tearDownModule()


if __name__ == "__main__":
    unittest.main()
