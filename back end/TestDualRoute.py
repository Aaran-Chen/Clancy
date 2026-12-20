"""CLANCY DUAL's POST /run_dual and /dual_measure (DualRoute.py), and what RouteRunner.py gained for them: both arms'
lists run as one task. Offline: the right arm on TestSafety's fake bus with the real planner and the left on its own
(TestTwoArms.Pair), each bus stepped toward its goals in a thread (TestRouteRunner.Servos); no serial port, camera or live
bridge is touched.

Frame      a display-frame point means the same desk point to both arms: the left arm solves it from its own mount
           (26.6 cm from the right's), and its reach facts name its own pan axis.
Together   both arms' lists run at the same time (their motions overlap), each leg dispatched in its turn.
Sync       an arm that reaches a sync first waits there for the other.
Checked    either list refused: nothing moves on either arm. Lists whose syncs differ are refused.
Stops      one arm's route ending early ends the other's at once, holding.
Lockstep   the faster arm's legs run slower so both take the same time.
Hold, push a press with hold stays where it met the desk; a push advances along its line until something stops it; a
           press that ends at its cutoff ended as planned (the other arm's route goes on).
No coast   while a two-arm route runs, the other arm refuses to coast for a close pass.
Measure    one call measures every target, with the surface point and each arm's reach.

Run:  python TestDualRoute.py
"""
import json
import os
import pathlib
import threading
import time
import unittest
from unittest.mock import patch as Patch

os.environ.setdefault("SO101_DEPTH_CAMERA", "0")
os.environ.setdefault("SO101_RECORDER", "0")

import TestTwoArms  # noqa: E402,F401  (sets up its scratch folder and fixtures)
from TestTwoArms import Bridge, Pair  # noqa: E402
import DualRoute  # noqa: E402
import RouteRunner  # noqa: E402
from TestRouteRunner import Servos  # noqa: E402
from TestPressDown import Desk  # noqa: E402
from arm_geometry import forward_tip_position  # noqa: E402

Names = Bridge.MOTOR_NAMES
# The /run_dual requests the app's recipes write (AI Controlled WebApp/src/lib/ClancyDualRecipes.ts), kept in step with
# them by TestClancyDual.mjs.
Recipes = json.loads((pathlib.Path(__file__).parent / "TestFixtures" / "DualRecipes.json").read_text(encoding="utf-8"))


def Move(X, Y, Z, Pitch=-45.0, **Extra):
    return {"x": X, "y": Y, "z": Z, "pitch": Pitch, **Extra}


class Wall(Servos):
    """The fake bus with a wall: a joint's tick that takes the tool point further past Limit along Axis (model frame,
    Sign +1: toward larger values) is undone, as against something the arm cannot push."""

    def __init__(Self, Arm, Bus, Axis="x", Limit=0.0, Sign=1, **Options):
        super().__init__(Arm, Bus, **Options)
        Self.Axis, Self.Limit, Self.Sign, Self.Blocked = Axis, Limit, Sign, 0

    def Tip(Self):
        Angles = {Name: Self.Arm._ik_angle_from_raw(Self.Arm.servos[Name], Self.Bus.position[Name]) for Name in Names}
        return forward_tip_position(Self.Arm.arm_geometry, Angles)[Self.Axis]

    def Loop(Self):
        while not Self.Stopped.is_set():
            if Self.Bus.torque_enabled:
                for Name in Names:
                    Was, Before = Self.Tip(), Self.Bus.position[Name]
                    Rate = abs(Self.Bus.reg(Name, "Goal_Speed"))
                    Self.Bus.step(Name, steps_per_tick=min(Self.StepRaw, max(1, -(-int(Rate * Self.Period) // 1))) if Rate else Self.StepRaw)
                    Now = Self.Tip()
                    if (Now - Self.Limit) * Self.Sign > 0 and (Now - Was) * Self.Sign > 0:
                        Self.Bus.position[Name] = Before
                        Self.Blocked += 1
            Self.Arm.refresh()
            time.sleep(Self.Period)


def Paced(Arm, Bus):
    """The fake bus moving each joint at its commanded Goal_Speed (steps/s), as the arm does: a leg takes about as long
    as on the cart (the plain harness steps 8 a tick whatever the speed, so a leg is over before the other arm's is
    planned beside it)."""
    return Wall(Arm, Bus, Limit=float("inf"), Step=16)


class DualTests(unittest.TestCase):
    def setUp(Self):
        Self.Right, Self.RightBus, Self.Left, Self.LeftBus = Pair()
        for Arm in (Self.Right, Self.Left):
            Arm.ArmsConfig = {**Arm.ArmsConfig, "Motion": "concurrent"}
            Arm.MotionSpeedPercent = 60  # faster than on the cart, so a run takes seconds
        Self.Generation = [0]
        Self.Arms = {"right": Self.Right, "left": Self.Left}
        Self.Hooks = RouteRunner.Hooks(Arm=Self.Arms.get, Generation=lambda: Self.Generation[0], Enter=Bridge.DemoEnter,
                                       Leave=Bridge.RouteRunnerLeave)

    def Where(Self, Arm):
        return {Name: Servo.present_raw for Name, Servo in Arm.servos.items()}

    def Tip(Self, Arm):
        """The arm's tool point in the display frame."""
        Angles = {Name: Arm._ik_angle_from_raw(Servo, Servo.present_raw) for Name, Servo in Arm.servos.items()}
        Tip = forward_tip_position(Arm.arm_geometry, Angles)
        return RouteRunner.ModelToDisplay(Arm, {Axis: float(Tip[Axis]) for Axis in "xyz"})

    def Run(Self, Arms, During=None, Harness=None, **Fields):
        """POST /run_dual on the two fake arms, their buses stepping. Harness: {arm: its Servos-like harness}."""
        Harness = Harness or {}
        Rigs = [Harness.get(Side) or Servos(Arm, Bus) for Side, Arm, Bus in (("right", Self.Right, Self.RightBus),
                                                                              ("left", Self.Left, Self.LeftBus))]
        Out = {}
        with Rigs[0], Rigs[1]:
            Thread = threading.Thread(target=lambda: Out.update(DualRoute.Execute({"arms": Arms, **Fields}, Self.Hooks,
                                                                                  Self.Generation[0])))
            Thread.start()
            if During is not None:
                During()
            Thread.join(180)
            Self.assertFalse(Thread.is_alive(), "the dual route returned")
        return Out

    # ---- the desk frame is one frame for both arms

    def TestADeskPointMeansTheSamePlaceToBothArms(Self):
        Point = {"x": 6.0, "y": 27.0, "z": 4.0}
        Mine, Theirs = RouteRunner.DisplayToModel(Self.Left, Point), RouteRunner.DisplayToModel(Self.Right, Point)
        Shift = Bridge.BottleDemo.MountShift("Right", "Left")
        Self.assertAlmostEqual(Mine["x"] - Theirs["x"], float(Shift[0]), places=6, msg="the mounts' pan offset (26.6 cm)")
        Self.assertAlmostEqual(abs(float(Shift[0])), 26.6, places=3)
        Self.assertAlmostEqual(Mine["y"], Theirs["y"], places=6)
        Back = RouteRunner.ModelToDisplay(Self.Left, Mine)
        for Axis in "xyz":
            Self.assertAlmostEqual(Back[Axis], Point[Axis], places=6)
        # Each arm's reach facts name its own pan axis: the right's at display X -13.3, the left's at +13.3.
        Facts = {Side: RouteRunner.ReachFacts(Arm, {"x": 0.0, "y": 28.0, "z": 0.0}, 3.0) for Side, Arm in Self.Arms.items()}
        Self.assertAlmostEqual(Facts["right"]["pan_axis_cm"]["x"], -13.3, places=1)
        Self.assertAlmostEqual(Facts["left"]["pan_axis_cm"]["x"], 13.3, places=1)
        Self.assertAlmostEqual(Facts["right"]["distance_cm"], Facts["left"]["distance_cm"], places=1, msg="a point on the midline")
        # A left-arm waypoint on the left of the desk ends there (before: solved as if on the right arm's mount).
        Out = Self.Run({"left": {"waypoints": [Move(9.0, 27.0, 6.0)]}})
        Self.assertTrue(Out["ok"], Out)
        Tip = Self.Tip(Self.Left)
        Self.assertLess(abs(Tip["x"] - 9.0) + abs(Tip["y"] - 27.0) + abs(Tip["z"] - 6.0), 1.5, Tip)

    def TestTheTouchCalibrationIsUndoneExactly(Self):
        Left = Self.Left
        Fit = {"yaw_deg": 2.5, "offset_cm": [0.7, -0.4, 0.3]}
        with Patch.object(Left, "MountFit", Fit), Patch.object(Left, "MountFitProblem", lambda *A: None):
            Point = {"x": 4.0, "y": 30.0, "z": 2.0}
            Model = Left.DeskToModel(Point)
            Back = Left.ModelToDesk(Model)
        Plain = Left.DeskToModel(Point)
        Self.assertGreater(abs(Model["x"] - Plain["x"]) + abs(Model["y"] - Plain["y"]), 0.3, "the fit moved it")
        for Axis in "xyz":
            Self.assertAlmostEqual(Back[Axis], Point[Axis], places=6)

    # ---- both arms at once

    def Sample(Self, Until):
        """[(time, right moving, left moving)] every 10 ms until Until() is true."""
        Out = []
        while not Until():
            Out.append((time.monotonic(), Self.Right.MotionRoute is not None, Self.Left.MotionRoute is not None))
            time.sleep(0.01)
        return Out

    def TestBothArmsRunAtTheSameTime(Self):
        Seen = []
        Done = threading.Event()
        Watcher = threading.Thread(target=lambda: Seen.extend(Self.Sample(Done.is_set)))
        Watcher.start()
        try:
            Out = Self.Run({"right": {"waypoints": [Move(-9, 27, 8), Move(-9, 27, 3), Move(-9, 27, 8)]},
                            "left": {"waypoints": [Move(9, 27, 8), Move(9, 27, 3), Move(9, 27, 8)]}},
                           Harness={"right": Paced(Self.Right, Self.RightBus), "left": Paced(Self.Left, Self.LeftBus)})
        finally:
            Done.set()
            Watcher.join(5)
        Self.assertTrue(Out["ok"], Out)
        Self.assertEqual(Out["version"], DualRoute.Version)
        for Side in ("right", "left"):
            Reply = Out["arms"][Side]
            Self.assertTrue(Reply["ok"], Reply)
            Self.assertEqual([Each["reached"] for Each in Reply["results"]], [True] * 3, Reply)
        Both = sum(1 for _, R, L in Seen if R and L)
        Either = sum(1 for _, R, L in Seen if R or L)
        Self.assertGreater(Both / max(1, Either), 0.5, f"the arms moved together {Both} of {Either} samples")
        # Together: about as long as the slower arm alone, far from one arm after the other.
        Alone = max(Out["arms"][Side]["elapsed_s"] for Side in ("right", "left"))
        Self.assertLess(Out["elapsed_s"], Alone + 0.2)
        Self.assertLess(abs(Self.Tip(Self.Right)["x"] + 9) + abs(Self.Tip(Self.Left)["x"] - 9), 1.5)

    def TestAnArmWaitsAtASyncForTheOther(Self):
        Events = []
        Wait = DualRoute.ArmSync.Wait

        def Logged(Sync, Step_, Watch):
            Events.append((Sync.Side, "at", Step_["Name"], time.monotonic()))
            Wait(Sync, Step_, Watch)
            Events.append((Sync.Side, "past", Step_["Name"], time.monotonic()))
        with Patch.object(DualRoute.ArmSync, "Wait", Logged):
            Out = Self.Run({"right": {"waypoints": [Move(-9, 27, 8), Move(-9, 31, 8), Move(-9, 27, 8), {"sync": "both there"}, Move(-9, 27, 4)]},
                            "left": {"waypoints": [Move(9, 27, 8), {"sync": "both there"}, Move(9, 27, 4)]}})
        Self.assertTrue(Out["ok"], Out)
        Time = {(Side, What): At for Side, What, _, At in Events}
        Self.assertLess(Time[("left", "at")], Time[("right", "at")], "the left arm got there first")
        Self.assertGreaterEqual(Time[("left", "past")], Time[("right", "at")], "and went on only once the right arm was there")
        Barrier, = Out["sync"]
        Self.assertEqual(Barrier["name"], "both there")
        Self.assertGreater(Barrier["waited_s"]["left"], 0.3, Barrier)
        Self.assertLess(Barrier["waited_s"]["right"], 0.2, Barrier)
        # The sync is a waypoint of its own in each arm's results, reached.
        Self.assertEqual([Each["reached"] for Each in Out["arms"]["left"]["results"]], [True, True, True])

    def TestOneArmAloneRunsWhileTheOtherHolds(Self):
        Before = Self.Where(Self.Left)
        Out = Self.Run({"right": {"waypoints": [Move(-9, 27, 8), {"sync": "alone"}, Move(-9, 27, 5)]}, "left": {"waypoints": []}})
        Self.assertTrue(Out["ok"], Out)
        Self.assertEqual(list(Out["arms"]), ["right"])
        Self.assertEqual(Self.Where(Self.Left), Before, "the left arm stayed where it was")
        Self.assertFalse(getattr(Self.Left, "NoPeerCoast", None), "its coast is its own again after the route")

    # ---- both checked before either moves

    def AssertNothingMoved(Self, Before):
        for Side, Arm in Self.Arms.items():
            Self.assertEqual(Self.Where(Arm), Before[Side], Side)
            Self.assertIsNone(Arm.MotionRoute)
        for Bus in (Self.RightBus, Self.LeftBus):
            Self.assertFalse([Write for Write in Bus.writes if Write[0] == "Goal_Position"], "no goal sent")

    def TestOneListRefusedMovesNeitherArm(Self):
        Before = {Side: Self.Where(Arm) for Side, Arm in Self.Arms.items()}
        Out = Self.Run({"right": {"waypoints": [Move(-9, 27, 8), Move(-9, 27, 3)]},
                        "left": {"waypoints": [Move(9, 27, 8), Move(9, 75, 8)]}})  # 75 cm out: no arm reaches it
        Self.assertFalse(Out["ok"])
        Self.assertEqual(Out["stopped_by"], "left")
        Self.assertEqual(Out["arms"]["left"]["refused"]["index"], 1, Out["arms"]["left"])
        Self.assertIn("left arm's route was refused at waypoint 1", Out["arms"]["right"]["refused"]["reason"])
        Self.assertTrue(Out["arms"]["right"]["refused"]["peer"])
        Self.assertIn("nothing moved", Out["arms"]["right"]["refused"]["reason"])
        Self.AssertNothingMoved(Before)

    def TestTheLeftArmsOwnGateRefusesBeforeEitherArmMoves(Self):
        # Its mount not confirmed (or no zero pose, or a nonzero Position Correction): said before anything moves, and by
        # /dual_measure's "ready", so the planner gives it nothing to do.
        Self.Left.MountVerified = False
        Before = {Side: Self.Where(Arm) for Side, Arm in Self.Arms.items()}
        Out = Self.Run({"right": {"waypoints": [Move(-9, 27, 8)]}, "left": {"waypoints": [Move(9, 27, 8)]}})
        Self.assertFalse(Out["ok"])
        Self.assertEqual(Out["stopped_by"], "left")
        Self.assertIn("mount is not confirmed", Out["arms"]["left"]["refused"]["reason"])
        Self.assertTrue(Out["arms"]["right"]["refused"]["peer"])
        Self.AssertNothingMoved(Before)
        Ready = DualRoute.Measure({"targets": []}, Self.Hooks, None, None)["ready"]
        Self.assertIsNone(Ready["right"])
        Self.assertIn("mount is not confirmed", Ready["left"])

    def TestListsWhoseSyncsDifferAreRefused(Self):
        Before = {Side: Self.Where(Arm) for Side, Arm in Self.Arms.items()}
        Out = Self.Run({"right": {"waypoints": [Move(-9, 27, 8), {"sync": "a"}, Move(-9, 27, 5)]},
                        "left": {"waypoints": [Move(9, 27, 8), {"sync": "b"}, Move(9, 27, 5)]}})
        Self.assertFalse(Out["ok"])
        for Side in ("right", "left"):
            Self.assertIn("sync points differ", Out["arms"][Side]["refused"]["reason"])
        Self.AssertNothingMoved(Before)

    def TestAnArmWhoseCheckNeverComesStartsNeither(Self):
        Shared = DualRoute.Shared(["right", "left"])
        with Patch.object(DualRoute, "CheckWaitS", 0.1):
            Why = DualRoute.ArmSync(Shared, "right").Checked(Self.Right, [], [], None)
            Self.assertIn("still being checked", Why)
            # The late arm gets the same answer when its check does come: neither starts alone.
            Self.assertEqual(DualRoute.ArmSync(Shared, "left").Checked(Self.Left, [], [], None), Why)

    def TestCheckOnlyMovesNothing(Self):
        Before = {Side: Self.Where(Arm) for Side, Arm in Self.Arms.items()}
        Out = Self.Run({"right": {"waypoints": [Move(-9, 27, 8)]}, "left": {"waypoints": [Move(9, 27, 8)]}}, check_only=True)
        Self.assertTrue(Out["ok"], Out)
        Self.assertTrue(Out["checked"])
        Self.assertTrue(all(Reply["checked"] for Reply in Out["arms"].values()))
        Self.AssertNothingMoved(Before)

    def TestASyncOutsideADualRouteIsRefused(Self):
        Hooks = RouteRunner.Hooks(Arm=Self.Arms.get, Generation=lambda: 0, Enter=Bridge.DemoEnter, Leave=Bridge.RouteRunnerLeave)
        Out = RouteRunner.Execute({"arm": "right", "frame": "display", "waypoints": [Move(-9, 27, 8), {"sync": "a"}]}, Hooks, 0)
        Self.assertEqual(Out["refused"]["index"], 1)
        Self.assertIn("/run_dual", Out["refused"]["reason"])

    def TestBadRequests(Self):
        Say = lambda Payload: DualRoute.Execute(Payload, Self.Hooks, 0)["refused"]["reason"]
        Self.assertIn("arms", Say({"waypoints": []}))
        Self.assertIn("unknown arm", Say({"arms": {"middle": {"waypoints": [Move(0, 27, 8)]}}}))
        Self.assertIn("no waypoints", Say({"arms": {"right": {"waypoints": []}}}))
        Hooks = RouteRunner.Hooks(Arm={"right": Self.Right}.get, Generation=lambda: 0)
        Self.assertIn("no left arm", DualRoute.Execute({"arms": {"left": {"waypoints": [Move(9, 27, 8)]}}}, Hooks, 0)["refused"]["reason"])

    # ---- one stops, both stop

    def TestOneArmEndingEarlyStopsTheOther(Self):
        def During():
            # Once both move: the left arm's route is stopped under it (a hold, as a fault short of a trip would).
            Until = time.monotonic() + 20
            while time.monotonic() < Until and not (Self.Left.MotionRoute is not None and Self.Right.MotionRoute is not None):
                time.sleep(0.005)
            Self.Left.StopMotion("test: the left arm's route was stopped")
        Out = Self.Run({"right": {"waypoints": [Move(-9, 27, 8), Move(-9, 33, 8), Move(-9, 27, 8), Move(-9, 33, 8), Move(-9, 27, 4)]},
                        "left": {"waypoints": [Move(9, 27, 8), Move(9, 33, 8), Move(9, 27, 8), Move(9, 33, 8), Move(9, 27, 4)]}},
                       During=During)
        Self.assertFalse(Out["ok"])
        Self.assertEqual(Out["stopped_by"], "left", Out)
        Self.assertIn("did not finish", Out["stop_reason"])
        Right = Out["arms"]["right"]
        Self.assertFalse(Right["ok"])
        # Either its own monitor held it (the bridge: "both arms hold") or the runner's watch ended it: it stopped early.
        Self.assertIsNotNone(Right["stopped_at"], Right)
        Self.assertLess(Right["stopped_at"], 4, Right)
        for Arm in (Self.Right, Self.Left):
            Self.assertIsNone(Arm.MotionRoute)
            Self.assertTrue(Arm.torque_enabled, "holding, not coasting")

    def TestStopEndsBoth(Self):
        def During():
            Until = time.monotonic() + 20
            while time.monotonic() < Until and not (Self.Left.MotionRoute is not None and Self.Right.MotionRoute is not None):
                time.sleep(0.005)
            Self.Generation[0] += 1  # Stop: the preempt generation moves on
        Out = Self.Run({"right": {"waypoints": [Move(-9, 27, 8), Move(-9, 33, 8), Move(-9, 27, 8), Move(-9, 33, 8)]},
                        "left": {"waypoints": [Move(9, 27, 8), Move(9, 33, 8), Move(9, 27, 8), Move(9, 33, 8)]}}, During=During)
        Self.assertFalse(Out["ok"])
        for Side in ("right", "left"):
            Self.assertIn("stopped", Out["arms"][Side]["stop_reason"], Out["arms"][Side])
        for Arm in (Self.Right, Self.Left):
            Self.assertIsNone(Arm.MotionRoute)

    def TestTheWatchSeesTheOtherArmsEarlyEnd(Self):
        Shared = DualRoute.Shared(["right", "left"])
        Mine, Theirs = DualRoute.ArmSync(Shared, "right"), DualRoute.ArmSync(Shared, "left")
        Self.assertIsNone(Mine.Stopped())
        Shared.End("left", {"ok": False, "stopped_at": 2, "stop_reason": "fault: protection tripped (overload)"})
        Self.assertEqual(Mine.Stopped(), "stopped: the left arm's route ended early (fault: protection tripped (overload))")
        Self.assertIsNone(Theirs.Stopped(), "the arm that ended first is not stopped by itself")
        Runner = RouteRunner.Run(Self.Right, Self.Hooks, 0, None)
        Runner.Sync = Mine
        with Self.assertRaises(RouteRunner.Ended) as Raised:
            Runner.Watch()
        Self.assertIn("the left arm's route ended early", Raised.exception.StopReason)
        # A route that ends as planned stops nobody; a refusal that only echoes the other arm's is not the first cause.
        Fresh = DualRoute.Shared(["right", "left"])
        Fresh.End("left", {"ok": True})
        Fresh.End("right", {"ok": False, "refused": {"index": None, "reason": "the left arm's ...", "peer": True}})
        Self.assertIsNone(Fresh.Stop)

    # ---- one dispatch at a time, and the other arm busy for a moment

    def TestALegRefusedWhileTheOtherArmIsBusyForAMomentIsSentAgain(Self):
        Runner = RouteRunner.Run(Self.Right, Self.Hooks, 0, None)
        About = "Cannot move the right arm yet: the left arm is about to move. Try again in a moment"
        NoRoute = ("Cannot move the right arm: the left arm is moving without a checked route (a calibration, hand guiding "
                   "or a stream). Wait for it to stop (or press its Stop)")
        Self.assertTrue(RouteRunner.PeerBrief(About))
        Self.assertTrue(RouteRunner.PeerBrief(NoRoute))
        Self.assertFalse(RouteRunner.PeerBrief("IK found no solution"))
        for Text in (About, NoRoute):
            Calls = []

            def Refuse():
                Calls.append(1)
                return False, Text
            with Patch.object(RouteRunner, "PeerBriefS", 0.05):
                Self.assertFalse(Runner.Send(Refuse, Optional=True))
            Self.assertEqual(len(Calls), 1 + RouteRunner.PeerBriefRetries, Text)
        # And once the other arm is free the leg goes: refused once, then sent.
        Calls = []

        def Once():
            Calls.append(1)
            return (False, About) if len(Calls) == 1 else Self.Right.move_servo("gripper", Self.Right.servos["gripper"].present_raw + 40)
        with Servos(Self.Right, Self.RightBus):
            Self.assertTrue(Runner.Send(Once))
        Self.assertEqual(len(Calls), 2)

    def TestAnArmLetsTheOtherGoFirstWhenItsLegWaitsOnIt(Self):
        # The left arm's leg was refused because its route could meet the right arm's, and waits for the right arm to stand
        # still: the right arm's next leg is held back until the left's has been sent again.
        Runner = RouteRunner.Run(Self.Right, Self.Hooks, 0, None)
        Order = []
        RouteRunner._ClashWaiting.add(id(Self.Left))

        def LeftGoes():
            time.sleep(0.25)
            Order.append("left")
            RouteRunner._ClashWaiting.discard(id(Self.Left))
        Thread = threading.Thread(target=LeftGoes)
        Thread.start()
        try:
            with Servos(Self.Right, Self.RightBus):
                Gripper = Self.Right.servos["gripper"].present_raw + 40
                Self.assertTrue(Runner.Send(lambda: (Order.append("right"), Self.Right.move_servo("gripper", Gripper))[1]))
        finally:
            Thread.join(5)
            RouteRunner._ClashWaiting.clear()
        Self.assertEqual(Order, ["left", "right"])
        # An arm that is itself the one waiting does not wait for itself, and a two-arm route tries such a leg longer.
        Clash = "Cannot move the right arm now: its route could meet the left arm's, which is moving (x). Wait"
        Calls = []
        Runner.Sync = DualRoute.ArmSync(DualRoute.Shared(["right", "left"]), "right")
        with Patch.object(RouteRunner, "SettleS", 0.0):
            Self.assertFalse(Runner.Send(lambda: (Calls.append(1), (False, Clash))[1], Optional=True))
        Self.assertEqual(len(Calls), 1 + RouteRunner.DualPeerRetries)
        Self.assertFalse(RouteRunner._ClashWaiting, "it left the queue when it gave up")

    def TestDispatchesTakeTurns(Self):
        Inside, Most = [0], [0]

        def Move_():
            Inside[0] += 1
            Most[0] = max(Most[0], Inside[0])
            time.sleep(0.02)
            Inside[0] -= 1
            return True, "ok"
        Threads = [threading.Thread(target=lambda: RouteRunner.Dispatch(Move_)) for _ in range(6)]
        for Thread in Threads:
            Thread.start()
        for Thread in Threads:
            Thread.join(5)
        Self.assertEqual(Most[0], 1, "never two dispatches at once")

    # ---- lockstep

    def Checked(Self, Arm, Waypoints, Speed=None):
        Steps = RouteRunner.Parse(Waypoints)
        Plan, _ = RouteRunner.Check(Arm, Steps, "display")
        return {"Arm": Arm, "Steps": Steps, "Plan": Plan, "Speed": Speed}

    def TestLockstepMatchesTheTwoArmsTimes(Self):
        # The right arm lifts 3 cm while the left goes 3 cm up and 8 cm forward: more joint travel, so the right is slowed.
        Right = Self.Checked(Self.Right, [Move(-9, 27, 4), {"sync": "lift", "lockstep": True}, Move(-9, 27, 7), {"sync": "up"}, Move(-9, 27, 9)])
        Left = Self.Checked(Self.Left, [Move(9, 27, 4), {"sync": "lift", "lockstep": True}, Move(9, 35, 7), {"sync": "up"}, Move(9, 35, 9)])
        Speeds, Log = DualRoute.LockstepSpeeds({"right": Right, "left": Left})
        Entry, = Log
        Self.assertEqual(Entry["name"], "lift")
        Self.assertEqual(Entry["speed_percent"]["left"], DualRoute.LockstepCapPercent, "the slower arm at the lockstep cap")
        Self.assertLess(Entry["speed_percent"]["right"], DualRoute.LockstepCapPercent, "the faster arm slowed")
        Self.assertGreater(Entry["seconds"]["left"], 0)
        Self.assertAlmostEqual(Entry["seconds"]["right"] / Entry["seconds"]["left"], 1.0, delta=0.12)
        # Only the legs between the lockstep sync and the next one: leg 2 (the move after sync "lift").
        Self.assertEqual(Speeds["right"], {2: Entry["speed_percent"]["right"]})
        Self.assertEqual(Speeds["left"], {2: DualRoute.LockstepCapPercent})
        Sync = DualRoute.ArmSync(DualRoute.Shared(["right", "left"]), "right")
        Sync.Shared.Speeds = Speeds
        Self.assertEqual(Sync.LegSpeed(2, None), Entry["speed_percent"]["right"])
        Self.assertIsNone(Sync.LegSpeed(0, None), "other legs at the route's own speed")
        # Mirror-image moves need no slowing: both at the cap.
        Same = DualRoute.LockstepSpeeds({"right": Right, "left": Self.Checked(Self.Left, [Move(9, 27, 4), {"sync": "lift", "lockstep": True}, Move(9, 27, 7), {"sync": "up"}, Move(9, 27, 9)])})[1][0]
        Self.assertGreaterEqual(min(Same["speed_percent"].values()), DualRoute.LockstepCapPercent - 3, Same)

    def TestALockstepLiftRunsBothArmsTogether(Self):
        Lift = [{"sync": "lift", "lockstep": True}]
        Out = Self.Run({"right": {"waypoints": [Move(-9, 27, 3)] + Lift + [Move(-9, 27, 6), Move(-9, 27, 9), {"sync": "up"}, Move(-9, 27, 10)]},
                        "left": {"waypoints": [Move(9, 27, 3)] + Lift + [Move(9, 27, 6), Move(9, 27, 9), {"sync": "up"}, Move(9, 27, 10)]}})
        Self.assertTrue(Out["ok"], Out)
        Entry, = Out["lockstep"]
        Self.assertEqual(Entry["name"], "lift")
        Self.assertEqual([Each["name"] for Each in Out["sync"]], ["lift", "up"])
        # Both left the first sync within a moment of each other and reached the second about together.
        First, Second = Out["sync"]
        Self.assertLess(abs(Second["at_s"]["right"] - Second["at_s"]["left"]), 1.0, Out["sync"])
        Self.assertLess(abs(Self.Tip(Self.Right)["z"] - Self.Tip(Self.Left)["z"]), 1.0)

    # ---- hold down, push, a press that ends as planned

    def TestAPressWithHoldStaysWhereItMetTheDesk(Self):
        Start = RouteRunner.DisplayToModel(Self.Right, {"x": -10.0, "y": 35.0, "z": -2.3 + 4})
        DeskZ = Start["z"] - 2.5
        Press = {"action": "press_down", "max_cm": 5, "x": -10.0, "y": 35.0, "z": 1.7, "pitch": -60.0}
        Hooks = RouteRunner.Hooks(Arm=Self.Arms.get, Generation=lambda: 0, Enter=Bridge.DemoEnter, Leave=Bridge.RouteRunnerLeave)
        Self.Right.MotionSpeedPercent = 18
        with Desk(Self.Right, Self.RightBus, DeskZ=DeskZ, Step=8):
            Kept = RouteRunner.Execute({"arm": "right", "frame": "display", "waypoints": [{**Press, "hold": True}]}, Hooks, 0)
        Result = Kept["results"][-1]
        Self.assertTrue(Kept["ok"], Kept)
        Self.assertTrue(Result["contact"], Result)
        Self.assertTrue(Result["holding"])
        Self.assertIn("not backed off: holding there", Result["back_off"])
        Self.assertAlmostEqual(Result["end_z_cm"], Result["contact_z_cm"], places=2, msg="it stayed at the contact")
        Self.assertIsNone(Self.Right.MotionRoute)
        Self.assertTrue(Self.Right.torque_enabled)

    def TestAPressEndingAtItsCutoffEndedAsPlanned(Self):
        # No desk: the press runs to max_cm and the runner stops it there. The other arm's route beside it must go on,
        # so the bridge is told the route ended as planned (LastRoute Done), not "stopped before its end".
        Hooks = RouteRunner.Hooks(Arm=Self.Arms.get, Generation=lambda: 0, Enter=Bridge.DemoEnter, Leave=Bridge.RouteRunnerLeave)
        Self.Right.MotionSpeedPercent = 18
        with Servos(Self.Right, Self.RightBus):
            Out = RouteRunner.Execute({"arm": "right", "frame": "display",
                                       "waypoints": [{"action": "press_down", "max_cm": 2, "x": -10.0, "y": 35.0, "z": 4.0, "pitch": -60.0}]}, Hooks, 0)
        Self.assertTrue(Out["ok"], Out)
        Self.assertFalse(Out["results"][-1]["contact"])
        Self.assertIn("no contact within 2 cm", Out["results"][-1]["reason"])
        Self.assertTrue((Self.Right.LastRoute or {}).get("Done"), Self.Right.LastRoute)

    def TestAPushAdvancesAlongItsLineUntilSomethingStopsIt(Self):
        Hooks = RouteRunner.Hooks(Arm=Self.Arms.get, Generation=lambda: 0, Enter=Bridge.DemoEnter, Leave=Bridge.RouteRunnerLeave)
        Self.Right.MotionSpeedPercent = 18
        Start = {"x": -9.0, "y": 30.0, "z": 3.0}
        # A wall 2 cm toward +X in the display frame (the model's x runs the other way: its Sign is -1 there).
        Model = RouteRunner.DisplayToModel(Self.Right, {**Start, "x": Start["x"] + 2.0})
        Push = {"action": "push", "dx": 5.0, "dy": 0.0, "dz": 0.0}
        with Wall(Self.Right, Self.RightBus, Axis="x", Limit=Model["x"], Sign=-1, Step=8):
            Out = RouteRunner.Execute({"arm": "right", "frame": "display", "waypoints": [{**Start, "pitch": -60.0}, Push]}, Hooks, 0)
        Result = Out["results"][-1]
        Self.assertTrue(Out["ok"], Out)
        Self.assertTrue(Result["contact"], Result)
        Self.assertTrue(Result["holding"], "a push holds where it met the item unless told not to")
        Self.assertAlmostEqual(Result["pressed_cm"], 2.0, delta=0.7)
        Self.assertAlmostEqual(Result["contact_cm"]["x"], Start["x"] + 2.0, delta=0.7)
        Self.assertAlmostEqual(Result["contact_cm"]["y"], Start["y"], delta=0.7)
        Self.assertIn("shoulder_pan", Result["load_joints"], "a sideways push watches the pan's load too")
        # Nothing there: it goes its length and says so.
        Self.Right, Self.RightBus, Self.Left, Self.LeftBus = Pair()
        Self.Arms = {"right": Self.Right, "left": Self.Left}
        Self.Right.MotionSpeedPercent = 18
        with Paced(Self.Right, Self.RightBus):
            Free = RouteRunner.Execute({"arm": "right", "frame": "display", "waypoints": [{**Start, "pitch": -60.0}, {**Push, "dx": 3.0}]},
                                       RouteRunner.Hooks(Arm=Self.Arms.get, Generation=lambda: 0, Enter=Bridge.DemoEnter, Leave=Bridge.RouteRunnerLeave), 0)
        Self.assertTrue(Free["ok"], Free)
        Self.assertFalse(Free["results"][-1]["contact"])
        Self.assertAlmostEqual(Free["results"][-1]["pressed_cm"], 3.0, delta=0.5)
        Self.assertAlmostEqual(Self.Tip(Self.Right)["x"], Start["x"] + 3.0, delta=0.6)

    def TestAMoveByStartsWhereThePushEnded(Self):
        # The lift after a push: written as "3 cm up from wherever you are", it starts at the contact (2 cm in), not at
        # the push's start nor at its full length.
        Hooks = RouteRunner.Hooks(Arm=Self.Arms.get, Generation=lambda: 0, Enter=Bridge.DemoEnter, Leave=Bridge.RouteRunnerLeave)
        Self.Right.MotionSpeedPercent = 18
        Start = {"x": -9.0, "y": 30.0, "z": 3.0}
        Model = RouteRunner.DisplayToModel(Self.Right, {**Start, "x": Start["x"] + 2.0})
        with Wall(Self.Right, Self.RightBus, Axis="x", Limit=Model["x"], Sign=-1, Step=8) as Rig:
            Out = RouteRunner.Execute({"arm": "right", "frame": "display", "waypoints": [
                {**Start, "pitch": -60.0}, {"action": "push", "dx": 5.0}, {"dz": 1.5}, {"dz": 1.5}]}, Hooks, 0)
            Rig.Limit = float("-inf") if Rig.Sign > 0 else float("inf")
        Self.assertTrue(Out["ok"], Out)
        Contact = Out["results"][1]["contact_cm"]
        Self.assertAlmostEqual(Contact["x"], Start["x"] + 2.0, delta=0.7)
        Tip = Self.Tip(Self.Right)
        Self.assertAlmostEqual(Tip["x"], Contact["x"], delta=0.5, msg="straight up from the contact, not back to the plan's x")
        Self.assertAlmostEqual(Tip["z"], Contact["z"] + 3.0, delta=0.5)
        Self.assertEqual([Each["reached"] for Each in Out["results"]], [True] * 4)
        Self.assertLess(Out["results"][-1]["error_cm"], 0.5, Out["results"][-1])

    def TestMovesByAreLegsOfTheirOwn(Self):
        Steps = RouteRunner.Parse([Move(-9, 27, 6), {"dz": 2}, {"dx": 1, "dz": 2, "pitch": -50}, Move(-9, 27, 9), {"action": "open", "jaws": 6}, {"dy": -2}])
        Self.assertEqual([Step_.get("Rel") for Step_ in Steps], [None, {"x": 0.0, "y": 0.0, "z": 2.0}, {"x": 1.0, "y": 0.0, "z": 2.0}, None, None, {"x": 0.0, "y": -2.0, "z": 0.0}])
        Self.assertEqual(Steps[2]["RelPitch"], -50.0)
        Legs = RouteRunner.Legs(Steps)
        Self.assertEqual([(Leg["Indices"], Leg["Rel"]) for Leg in Legs], [([0], False), ([1, 2], True), ([3, 4], False), ([5], True)])
        # Checked from where the plan expects the arm: each adds to the one before.
        Plan, _ = RouteRunner.Check(Self.Right, Steps, "display")
        Self.assertAlmostEqual(Steps[1]["Target"]["z"], 8.0, delta=0.2)
        Self.assertAlmostEqual(Steps[2]["Target"]["z"], 10.0, delta=0.3)
        Self.assertAlmostEqual(Steps[2]["Target"]["x"], -8.0, delta=0.2)
        with Self.assertRaises(RouteRunner.Refused):
            RouteRunner.Parse([{"dz": "up"}])

    def TestPushRequestsAreChecked(Self):
        Parse = RouteRunner.Parse
        Step_, = Parse([{"action": "push", "dx": 3, "dy": 0, "dz": -1}])
        Self.assertEqual(Step_["Kind"], "press")
        Self.assertAlmostEqual(Step_["MaxCm"], 10 ** 0.5, places=6)
        Self.assertTrue(Step_["Hold"])
        Self.assertFalse(Parse([{"action": "push", "dx": 3, "hold": False}])[0]["Hold"])
        Self.assertFalse(Parse([{"action": "press_down"}])[0]["Hold"], "a press_down backs off unless told to hold")
        for Bad in ({"action": "push"}, {"action": "push", "dx": 9}, {"action": "push", "dx": "far"}):
            with Self.assertRaises(RouteRunner.Refused):
                Parse([Bad])
        # The display frame's x runs against the model's: a push toward display +X goes toward model -X on either arm.
        for Arm in (Self.Right, Self.Left):
            Dir = RouteRunner.PressDirection(Arm, {"Along": {"x": 2.0, "y": 0.0, "z": 0.0}}, "display")
            Self.assertAlmostEqual(Dir["x"], -1.0, places=6)
        Self.assertEqual(RouteRunner.PressDirection(Self.Right, {}, "display"), {"x": 0.0, "y": 0.0, "z": -1.0})

    # ---- no coast in a two-arm task

    def TestTheOtherArmIsNotCoastedWhileADualRouteRuns(Self):
        Seen = []

        def During():
            Until = time.monotonic() + 20
            while time.monotonic() < Until and Self.Right.MotionRoute is None:
                time.sleep(0.005)
            Seen.append((bool(getattr(Self.Left, "NoPeerCoast", None)), Self.Left.CoastRefusal()))
        Out = Self.Run({"right": {"waypoints": [Move(-9, 27, 8), Move(-9, 31, 8)]}}, During=During)
        Self.assertTrue(Out["ok"], Out)
        Self.assertEqual(Seen, [(True, "it holds for a two-arm task")])
        Self.assertFalse(Self.Left.NoPeerCoast, "released when the route ended")
        Self.assertNotEqual(Self.Left.CoastRefusal(), "it holds for a two-arm task")

    # ---- the app's recipes, as it sends them

    # A route's ready leg ends when the bridge calls its last stage arrived, and with a joint parked where it stopped
    # (gravity-ff-v3, Bridge.ParkWhereStopped) that is before the hold has walked it in: on the live calibration the right
    # elbow stood 17 steps from Home as /run_dual answered in 2 runs of 6 (10 in the others; every goal on Home, nothing
    # commanded) and 4 to 9 a second later. "At ready" here is the pose, not the last step: within ReadyRaw of Home (the
    # work poses are hundreds of steps away). At 16 this check failed 2 runs in 4 in the main checkout (2026-12-17).
    ReadyRaw = 3 * Bridge.SLIDER_GOAL_TOLERANCE_RAW

    def AtReady(Self, Arm):
        Home = Arm.HomeTargets(Arm._load_home())
        return all(abs(Arm._circular_raw_distance(Arm.servos[Name].present_raw, int(Home[Name]))) <= Self.ReadyRaw for Name in RouteRunner.IkJoints)

    def FromHome(Self):
        """Each arm joint's steps from Home, for a failed AtReady."""
        return {Side: {Name: Arm._circular_raw_distance(Arm.servos[Name].present_raw, int(Arm.HomeTargets(Arm._load_home())[Name]))
                       for Name in RouteRunner.IkJoints} for Side, Arm in Self.Arms.items()}

    def TestTheHoldAndPullRecipeRunsOnBothArms(Self):
        """The zipper: the left arm comes down on the bag and stays, the right pinches the pull and drags it 12 cm; the
        right arm's descent waits for the hold; both leave. One request."""
        Request, = Recipes["hold_and_pull"]["requests"]
        Hold = Recipes["hold_and_pull"]["targets"][0]["point_cm"]
        for Arm in (Self.Right, Self.Left):
            Arm.MotionSpeedPercent = 40
        # The bag's top under the left hand (its surface point), as a desk the press meets.
        Surface = RouteRunner.DisplayToModel(Self.Left, Hold)["z"]
        Events = []
        Wait = DualRoute.ArmSync.Wait

        def Logged(Sync, Step_, Watch):
            Events.append((Sync.Side, Step_["Name"], round(Self.Tip(Self.Right)["z"], 1)))
            Wait(Sync, Step_, Watch)
        with Patch.object(DualRoute.ArmSync, "Wait", Logged):
            Out = Self.Run(Request["arms"], Harness={"left": Desk(Self.Left, Self.LeftBus, DeskZ=Surface, Step=16),
                                                     "right": Servos(Self.Right, Self.RightBus, Object=0.12)})
        Self.assertTrue(Out["ok"], Out)
        Self.assertEqual([Each["name"] for Each in Out["sync"]], ["2 pull", "3 let go"])
        Left, Right = Out["arms"]["left"], Out["arms"]["right"]
        Press = Left["results"][1]
        Self.assertTrue(Press["contact"], Press)
        Self.assertTrue(Press["holding"], "the hold-down stays where it met the bag")
        Self.assertAlmostEqual(Press["contact_z_cm"], Hold["z"], delta=0.8)
        # The right hand was still up over the pull (sent to z 7.8; the grab is at 2.2) whenever an arm reached the first
        # sync: it went down only once the hold was on.
        Self.assertTrue(all(Z > 5.0 for Side, Name, Z in Events if Name == "2 pull"), Events)
        Close = next(Each for Each in Right["results"] if Each.get("jaws_empty") is not None)
        Self.assertFalse(Close["jaws_empty"], "it closed on the pull")
        Self.assertEqual([Each["reached"] for Each in Right["results"]], [True] * len(Request["arms"]["right"]["waypoints"]))
        Self.assertTrue(Self.AtReady(Self.Right) and Self.AtReady(Self.Left), f"both arms back at ready: {Self.FromHome()}")

    def TestTheLiftTogetherRecipeRunsOnBothArms(Self):
        """The big box: both hands come down beside it, push in until they meet its sides (the contact check's part), then
        lift 8 cm in lockstep, lower and let go (the second request)."""
        Squeeze, Lift = Recipes["lift_together"]["requests"]
        Item = Recipes["lift_together"]["item"]
        Half = Item["size_cm"]["length"] / 2  # yaw 0: its long side along X
        for Arm in (Self.Right, Self.Left):
            Arm.MotionSpeedPercent = 40
        # The box's side faces as walls: the right hand pushing toward display +X (its model -X), the left toward -X.
        Faces = {"right": RouteRunner.DisplayToModel(Self.Right, {**Item["center_cm"], "x": Item["center_cm"]["x"] - Half})["x"],
                 "left": RouteRunner.DisplayToModel(Self.Left, {**Item["center_cm"], "x": Item["center_cm"]["x"] + Half})["x"]}
        Out = Self.Run(Squeeze["arms"], Harness={"right": Wall(Self.Right, Self.RightBus, Limit=Faces["right"], Sign=-1, Step=16),
                                                 "left": Wall(Self.Left, Self.LeftBus, Limit=Faces["left"], Sign=1, Step=16)})
        Self.assertTrue(Out["ok"], Out)
        for Side, Face in (("right", Item["center_cm"]["x"] - Half), ("left", Item["center_cm"]["x"] + Half)):
            Push = Out["arms"][Side]["results"][-1]
            Self.assertTrue(Push["contact"], (Side, Push))
            Self.assertTrue(Push["holding"])
            Self.assertAlmostEqual(Push["contact_cm"]["x"], Face, delta=0.8, msg=f"the {Side} hand stopped on the box's side")
            Self.assertAlmostEqual(Push["pressed_cm"], 3.0, delta=0.9, msg="3 cm of standoff, then the box")
        Before = {Side: Self.Tip(Arm) for Side, Arm in Self.Arms.items()}
        Heights = []

        def During():
            # The two hands' heights while they lift and lower (the box goes with them: no wall in the way now).
            Until = time.monotonic() + 60
            while time.monotonic() < Until and not (Self.AtReady(Self.Right) and Self.AtReady(Self.Left)):
                Heights.append((Self.Tip(Self.Right)["z"] - Before["right"]["z"], Self.Tip(Self.Left)["z"] - Before["left"]["z"],
                                Self.Tip(Self.Right)["x"] - Before["right"]["x"]))
                time.sleep(0.02)
        Out = Self.Run(Lift["arms"], During=During, Harness={"right": Paced(Self.Right, Self.RightBus), "left": Paced(Self.Left, Self.LeftBus)})
        Self.assertTrue(Out["ok"], Out)
        Self.assertEqual([Each["name"] for Each in Out["sync"]], ["3 lift together", "4 lower together", "5 let go"])
        Self.assertEqual([Each["name"] for Each in Out["lockstep"]], ["3 lift together", "4 lower together"])
        for Entry in Out["lockstep"]:
            Self.assertLessEqual(max(Entry["speed_percent"].values()), DualRoute.LockstepCapPercent)
        # It went up 8 cm from where the pushes ended (not from where the plan thought the box was), both hands together.
        Lifting = [Each for Each in Heights if abs(Each[2]) < 1.5]  # while still on the box (before backing off outward)
        Top = max(Lifting, key=lambda Each: Each[0] + Each[1])
        Self.assertAlmostEqual(Top[0], 8.0, delta=1.0, msg=Top)
        Self.assertAlmostEqual(Top[1], 8.0, delta=1.0, msg=Top)
        Self.assertLess(max(abs(Right - Left) for Right, Left, _ in Lifting), 2.5, "the two hands stayed level with each other")
        Self.assertTrue(Self.AtReady(Self.Right) and Self.AtReady(Self.Left), f"both arms back at ready: {Self.FromHome()}")

    def TestTheRecipesPassTheBridgesCheck(Self):
        """Every request the recipes write is a list the bridge accepts whole (check_only: IK, reach, limits), on both arms."""
        for Name, Recipe in Recipes.items():
            if Name == "Note":
                continue
            Out = DualRoute.Execute({**Recipe["requests"][0], "check_only": True}, Self.Hooks, 0)
            Self.assertTrue(Out["ok"], (Name, Out.get("refused")))
            Self.assertTrue(Out["checked"])

    # ---- measuring

    def TestOneCallMeasuresEveryTargetForBothArms(Self):
        Asked = []

        def Item(Request):
            Asked.append(("item", Request))
            if Request["u"] == 999:
                return {"ok": False, "reason": "nothing raised near the point"}
            return {"ok": True, "reason": "raised", "center_cm": {"x": 1.0, "y": 28.0, "z": 0.5}, "top_z_cm": 3.0,
                    "size_cm": {"width": 12.0, "length": 20.0, "height": 5.3}, "yaw_deg": 0.0, "in_basket": False}

        def Point(Request):
            Asked.append(("point", Request))
            return {"ok": True, "display_cm": {"x": float(Request["u"]) / 100 - 3.0, "y": 27.0, "z": 1.2}}
        Out = DualRoute.Measure({"seq": 41, "mirrored": False, "image_width": 1280, "image_height": 720,
                                 "targets": [{"label": "the bag", "u": 600, "v": 400},
                                             {"label": "the zipper pull", "u": 700, "v": 380, "kind": "spot"},
                                             {"label": "bare desk", "u": 999, "v": 10, "kind": "spot"}]}, Self.Hooks, Item, Point)
        Self.assertTrue(Out["ok"])
        Self.assertEqual(Out["arms"], ["right", "left"])
        Bag, Pull, Bare = Out["targets"]
        Self.assertEqual(Asked[0][1], {"seq": 41, "mirrored": False, "image_width": 1280, "image_height": 720, "u": 600, "v": 400})
        Self.assertEqual(Bag["item"]["center_cm"], {"x": 1.0, "y": 28.0, "z": 0.5})
        Self.assertEqual(Bag["point_cm"], {"x": 3.0, "y": 27.0, "z": 1.2})
        for Side in ("right", "left"):
            Self.assertIn("distance_cm", Bag["reach"][Side], Bag["reach"])
        Self.assertLess(Bag["reach"]["left"]["distance_cm"], Bag["reach"]["right"]["distance_cm"], "x 1: nearer the left arm")
        # A spot's reach is taken at the surface point under the pixel, not at the centre of the item it lies on.
        Self.assertEqual(Pull["kind"], "spot")
        Self.assertAlmostEqual(Pull["reach"]["right"]["grasp"]["z"], 1.2, places=2)
        Self.assertTrue(Pull["ok"])
        # A spot on the bare desk has no item, and is still a place to work at.
        Self.assertFalse(Bare["item"]["ok"])
        Self.assertTrue(Bare["ok"])
        Self.assertIn("distance_cm", Bare["reach"]["right"])
        Self.assertIn("targets", DualRoute.Measure({"nothing": 1}, Self.Hooks, Item, Point)["reason"])
        # Which arms can move, asked on its own (no targets) before the planner plans: both now; the left once coasting.
        Self.assertEqual(Out["ready"], {"right": None, "left": None})
        Self.Left.torque_enabled = False
        Only = DualRoute.Measure({"targets": []}, Self.Hooks, Item, Point)
        Self.assertEqual(Only["targets"], [])
        Self.assertEqual(Only["ready"], {"right": None, "left": "hold the left arm (torque on)"})
        Alone = DualRoute.Measure({"targets": []}, RouteRunner.Hooks(Arm={"right": Self.Right}.get, Generation=lambda: 0), Item, Point)
        Self.assertEqual((Alone["arms"], Alone["ready"]), (["right"], {"right": None}))

    def TestTheBridgeServesThem(Self):
        Paths = {getattr(Route, "path", None) for Route in Bridge.app.routes}
        Self.assertIn("/run_dual", Paths)
        Self.assertIn("/dual_measure", Paths)
        Out = Bridge.RunDual({"arms": {"middle": {}}})
        Self.assertFalse(Out["ok"])
        Self.assertEqual(Out["version"], DualRoute.Version)
        Health = Bridge.health()
        Self.assertEqual(Health["run_dual_version"], DualRoute.Version)
        Self.assertEqual(Health["run_route_version"], RouteRunner.Version)


def load_tests(Loader, Tests, Pattern):
    Loader.testMethodPrefix = "Test"
    return Loader.loadTestsFromTestCase(DualTests)


def tearDownModule():
    Cleanup = getattr(TestTwoArms, "tearDownModule", None)
    if callable(Cleanup):
        Cleanup()


if __name__ == "__main__":
    unittest.main(verbosity=1)
