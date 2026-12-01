"""The bottle demo's bridge side (2026-11-18): the runner and what it stands on. Offline: fake motor buses and scratch
folders (TestTwoArms), fake arms for the runner's sequence; no serial port, camera or live bridge is touched.

Boxes      the other arm's boxes are checked as they lie (oriented), never missing an overlap and never looser than
           their axis-aligned bound.
Peers      the demo's tighter tolerance grows the other arm less and stops a route sooner; the gripper keeps the usual.
Squeeze    only on a grasp hold, only on a cool gripper; written at its torque limit; eased by any Stop and after
           DemoSqueezeMaxS; the twist's load peak is kept.
Waypoints  a route through given poses is certified like any other: the demo's solids refuse it.
Touch      both tips touching, recorded, fitted, saved with what they were measured with; stale once a zero pose changes.
Runner     the whole sequence in order from two presses; Stop at any step holds both arms and ends it; a close on nothing
           ends it; it refuses to move until both arms are ready and the mount is touch-calibrated.
Bridge     its commands reach the runner; other commands wait while it runs; Stop, Hold and the emergency stop end it.

Run:  python TestBottleDemoRun.py
"""
import json
import os
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

os.environ.setdefault("SO101_DEPTH_CAMERA", "0")
os.environ.setdefault("SO101_RECORDER", "0")

import numpy as np  # noqa: E402

import BasketCollision as Collision  # noqa: E402
import BottleDemo as Demo  # noqa: E402
import BottleDemoRun as Run  # noqa: E402
import bridge_server as Bridge  # noqa: E402
from TestSafety import MakeController  # noqa: E402
from TestTwoArms import MakeLeft, Pair, Pose  # noqa: E402

Names = Bridge.MOTOR_NAMES


def Turn(Rng) -> np.ndarray:
    Q, R = np.linalg.qr(Rng.normal(size=(3, 3)))
    return Q * np.sign(np.diag(R))


class OrientedBoxTests(unittest.TestCase):
    def TestAnAxisAlignedBoxGivesTheSameAnswerAsBefore(Self):
        Rng = np.random.default_rng(1)
        for _ in range(400):
            Centre, Rotation, Half = Rng.uniform(-4, 4, 3), Turn(Rng), Rng.uniform(0.2, 3, 3)
            Bounds = np.sort(Rng.uniform(-4, 4, (2, 3)), axis=0)
            Self.assertEqual(Collision.OrientedOverlap(Centre, Rotation, Half, Bounds.mean(axis=0), np.eye(3),
                                                       (Bounds[1] - Bounds[0]) / 2, 0.3),
                             Collision.BoxesOverlap(Centre, Rotation, Half, Bounds, 0.3))

    def TestItNeverMissesAnOverlapAndIsNeverLooserThanTheAxisAlignedBound(Self):
        Rng = np.random.default_rng(2)
        Overlaps = 0
        for _ in range(400):
            A = (Rng.uniform(-3, 3, 3), Turn(Rng), Rng.uniform(0.3, 2.5, 3))
            B = (Rng.uniform(-3, 3, 3), Turn(Rng), Rng.uniform(0.3, 2.5, 3))
            Oriented = Collision.OrientedOverlap(*A, *B)
            Corners = B[0] + (np.array(np.meshgrid(*[[-1, 1]] * 3)).reshape(3, -1).T * B[2]) @ B[1].T
            if Oriented:
                Overlaps += 1
                Self.assertTrue(Collision.BoxesOverlap(*A, np.array([Corners.min(axis=0), Corners.max(axis=0)])))
            Points = A[0] + (Rng.uniform(-1, 1, (600, 3)) * A[2]) @ A[1].T
            Inside = np.all(np.abs((Points - B[0]) @ B[1]) <= B[2], axis=1)
            if np.any(Inside):
                Self.assertTrue(Oriented, "a point of one box lies in the other")
        Self.assertGreater(Overlaps, 40)

    def TestASlantedGripperIsCheckedAsItLies(Self):
        Right = Bridge.BridgeController()
        Angles = {"shoulder_pan": 40.0, "shoulder_lift": -20.0, "elbow_flex": 30.0, "wrist_flex": 45.0, "wrist_roll": 45.0,
                  "gripper": 10.0}
        Items = Collision.OtherArmBoxes(Right.arm_geometry, Angles, "Left", "Right", 0.5, "right arm")
        Item = next(Each for Each in Items if "gripper link" in Each["label"] and
                    np.prod(np.subtract(*Each["bounds"][::-1])) > 200)
        Box, Bounds = Item["box"], np.array(Item["bounds"])
        # A corner of the bound the slanted box does not reach: clear as it lies, refused by the bound alone; and a point
        # in the link itself refused either way.
        Frame = {"RobotFrame": {"ControlledArm": "Left"}}
        Oriented = Collision.CollisionWorld(Right.arm_geometry, {**Frame, "OtherArmBoxes": [Item]}).OtherArm[0]
        Bound = Collision.CollisionWorld(Right.arm_geometry, {**Frame, "OtherArmBoxes": [{"label": Item["label"], "bounds": Item["bounds"]}]}).OtherArm[0]
        Small = (np.eye(3), np.full(3, 0.1))
        Found = 0
        for Corner in np.ndindex(2, 2, 2):
            Point = np.where(np.array(Corner, dtype=bool), Bounds[1] - 0.2, Bounds[0] + 0.2)
            if np.any(np.abs((Point - Box["center"]) @ np.array(Box["rotation"])) > np.array(Box["half"]) + 0.3):
                Self.assertFalse(Collision.OtherArmOverlap(Oriented, Point, *Small))
                Self.assertTrue(Collision.OtherArmOverlap(Bound, Point, *Small))
                Found += 1
        Self.assertGreater(Found, 0)
        Self.assertTrue(Collision.OtherArmOverlap(Oriented, np.array(Box["center"]), *Small))


class PeerToleranceTests(unittest.TestCase):
    def setUp(Self):
        Self.Right, Self.RightBus, Self.Left, Self.LeftBus = Pair()

    def TestTheDemosToleranceGrowsTheOtherArmLessAndTheGripperKeepsTheUsual(Self):
        Left = Self.Left
        Self.assertEqual(Left.PeerTolerances(), dict.fromkeys(Names, Bridge.PeerToleranceRaw))
        Usual = Left.PeerBoxes(Left.PeerPoses())
        Left.DemoPeerTolerance = dict(Demo.DemoPeerToleranceRaw)
        Self.assertEqual(Left.PeerTolerances()["elbow_flex"], 10)
        Self.assertEqual(Left.PeerTolerances()["gripper"], Bridge.PeerToleranceRaw)
        Tight = Left.PeerBoxes(Left.PeerPoses())
        for A, B in zip(Usual, Tight):
            Self.assertTrue(np.all(np.array(B["box"]["half"]) < np.array(A["box"]["half"])), A["label"])

    def TestARouteBesideTheHeldArmStopsWhenItSettlesFurther(Self):
        Left, Right = Self.Left, Self.Right
        Left.DemoPeerTolerance = dict(Demo.DemoPeerToleranceRaw)
        with Left.lock:
            Snapshot = Left.PlanningSnapshot()
        Right.servos["gripper"].present_raw += 20  # a squeeze creeping: inside the gripper's usual tolerance
        Self.assertIsNone(Left.PeerPlanRefusal(Snapshot))
        Right.servos["elbow_flex"].present_raw += 11
        Self.assertIn("the right arm moved (elbow flex 11 steps) while this route planned", Left.PeerPlanRefusal(Snapshot))
        Left.DemoPeerTolerance = None
        Self.assertIsNone(Left.PeerPlanRefusal(Snapshot), "the usual 24 steps")


class SqueezeTests(unittest.TestCase):
    def setUp(Self):
        Self.Arm, Self.Bus = MakeController()
        Self.Servo = Self.Arm.servos["gripper"]
        Self.Bus.position["gripper"] = Self.Arm._fraction_to_raw(Self.Servo, 0.4)
        Self.Arm.refresh()

    def Goal(Self) -> int:
        return Self.Bus.registers[("Goal_Position", "gripper")]

    def TestOnlyOnAGraspHoldAndACoolGripperAtItsTorqueLimit(Self):
        Arm, Servo = Self.Arm, Self.Servo
        Ok, Text = Arm.SetGraspSqueeze(True)
        Self.assertFalse(Ok)
        Self.assertIn("hold nothing", Text)
        Servo.GraspHold = True
        Arm.ProtectionTelemetry["gripper"] = {"temperature_c": 55, "at_s": time.time()}
        Ok, Text = Arm.SetGraspSqueeze(True)
        Self.assertFalse(Ok)
        Self.assertIn("55 C", Text)
        Self.assertNotIn(("Torque_Limit", "gripper"), Self.Bus.registers, "nothing written")
        Arm.ProtectionTelemetry["gripper"]["temperature_c"] = 35
        Ok, Text = Arm.SetGraspSqueeze(True)
        Self.assertTrue(Ok, Text)
        Self.assertEqual(Self.Bus.registers[("Torque_Limit", "gripper")], Bridge.DemoSqueezeTorqueLimit)
        Self.assertEqual(abs(Self.Goal() - Servo.present_raw), Bridge.DemoSqueezeRaw)
        Ok, Text = Arm.SetGraspSqueeze(False)
        Self.assertTrue(Ok, Text)
        Self.assertEqual(abs(Self.Goal() - Servo.present_raw), Bridge.GRIPPER_GRASP_SQUEEZE_RAW)
        Servo.GraspHold = False
        Self.assertTrue(Arm.SetGraspSqueeze(False)[0], "nothing to ease: fine")

    def TestAnyStopAndTimeEaseIt(Self):
        Arm, Servo = Self.Arm, Self.Servo
        Servo.GraspHold = True
        Arm.ProtectionTelemetry["gripper"] = {"temperature_c": 30, "at_s": time.time()}
        Self.assertTrue(Arm.SetGraspSqueeze(True)[0])
        Arm.StopMotion("test stop")
        Self.assertEqual((Arm.GraspSqueezeRaw, Arm.SqueezeSince), (Bridge.GRIPPER_GRASP_SQUEEZE_RAW, None))
        Self.assertEqual(abs(Self.Goal() - Servo.present_raw), Bridge.GRIPPER_GRASP_SQUEEZE_RAW)
        Self.assertTrue(Arm.SetGraspSqueeze(True)[0])
        Arm.SqueezeSince = time.monotonic() - Bridge.DemoSqueezeMaxS - 1
        Arm.CheckDemoWatch()
        Self.assertIsNone(Arm.SqueezeSince)
        Self.assertEqual(abs(Self.Goal() - Servo.present_raw), Bridge.GRIPPER_GRASP_SQUEEZE_RAW)

    def TestTheTwistsLoadPeakIsKept(Self):
        Arm = Self.Arm
        Arm.LoadWatch = {"wrist_roll": 0}
        for Raw, Peak in ((1024 + 300, 300), (200, 300), (420, 420), (5000, 420)):
            Self.Bus.registers[("Present_Load", "wrist_roll")] = Raw
            Arm.CheckDemoWatch()
            Self.assertEqual(Arm.LoadWatch["wrist_roll"], Peak)


class WaypointTests(unittest.TestCase):
    def TestARouteThroughGivenPosesIsCertifiedAndTheDemosSolidsRefuseIt(Self):
        Arm, Bus = MakeController()
        Start = {Name: Servo.present_raw for Name, Servo in Arm.servos.items()}
        Points = [{"wrist_flex": Start["wrist_flex"] + 30}, {"wrist_flex": Start["wrist_flex"] + 60, "wrist_roll": Start["wrist_roll"] + 40}]
        Path = Arm.PlanWaypointRoute(Points)
        Self.assertGreaterEqual(len(Path), 2)
        Self.assertEqual(Path[-1]["wrist_roll"], Start["wrist_roll"] + 40)
        # A solid where the gripper is: no route through it.
        Tip = Bridge.forward_tip_position(Arm.arm_geometry, Arm._current_ik_angles())
        Here = np.array([Tip["x"], Tip["y"], Tip["z"]])
        Arm.DemoSolids = [{"label": "the test solid", "bounds": [(Here - 25).tolist(), (Here + 25).tolist()]}]
        with Self.assertRaises(ValueError) as Refused:
            Arm.PlanWaypointRoute(Points)
        Self.assertIn("the test solid", str(Refused.exception))
        Ok, Text = Arm.SendJointMotion(Points[-1], "Test waypoints", Waypoints=Points)
        Self.assertFalse(Ok)
        Self.assertIsNone(Arm.MotionRoute)


class TouchTests(unittest.TestCase):
    def setUp(Self):
        Self.Right, Self.RightBus, Self.Left, Self.LeftBus = Pair()

    def TouchAt(Self, Point, Shift) -> None:
        """Both tips at one point (right frame): the right's IK there, the left's at the point in its frame."""
        for Pitch in (-30.0, -45.0, -15.0, -60.0, 0.0):
            R = Demo.Solve(Self.Right.arm_geometry, np.asarray(Point), Pitch, Self.Right._ik_joint_limits())
            L = Demo.Solve(Self.Left.arm_geometry, np.asarray(Point) + Shift, Pitch, Self.Left._ik_joint_limits())
            if R and L:
                Pose(Self.Right, Self.RightBus, {Joint: R[Joint] for Joint in Names if Joint != "gripper"})
                Pose(Self.Left, Self.LeftBus, {Joint: L[Joint] for Joint in Names if Joint != "gripper"})
                return
        Self.fail(f"no pitch reaches {Point} with both arms")

    def TestTouchesFitSaveAndGoStaleWithAZeroPose(Self):
        Left = Self.Left
        Self.assertIn("not touch-calibrated", Left.MountFitProblem())
        Shift = Demo.MountShift("Right", "Left") + [0.6, -0.4, 0.0]  # the mount sits a little off its CAD place
        for Point in ((-13.0, 22.0, 4.0), (-6.0, 18.0, 0.0), (-20.0, 18.0, 0.0), (-13.0, 26.0, 8.0)):
            Self.TouchAt(Point, Shift)
            Ok, Text = Left.handle_command({"type": "mount_touch", "action": "record"})
            Self.assertTrue(Ok, Text)
        Status = Left.ArmState()["mount_touch"]
        Self.assertEqual(Status["count"], 4)
        Self.assertTrue(Status["fit"]["ok"], Status["fit"])
        np.testing.assert_allclose(Status["fit"]["offset_cm"][:2], [0.6, -0.4], atol=0.15)
        Ok, Text = Left.handle_command({"type": "mount_touch", "action": "save"})
        Self.assertTrue(Ok, Text)
        Self.assertIsNone(Left.MountFitProblem())
        Self.assertTrue((Left.DataFolder / "MountFit.json").is_file())
        Saved = json.loads((Left.DataFolder / "MountFit.json").read_text(encoding="utf-8"))
        Self.assertEqual(Saved["Fingerprint"]["Mount"], "Left")
        Left.arm_geometry["CadAlignment"]["ReferenceRaw"] = {**Left.arm_geometry["CadAlignment"]["ReferenceRaw"], "elbow_flex": 2100}
        Self.assertIn("zero pose was recorded again", Left.MountFitProblem())

    def TestUndoClearAndNothingWithoutTheRightArm(Self):
        Left = Self.Left
        Left.PeerSource = lambda: []
        Ok, Text = Left.MountTouch("record")
        Self.assertFalse(Ok)
        Self.assertIn("Connect the right arm too", Text)
        Left.PeerSource = lambda: [Self.Right]
        Self.assertTrue(Left.MountTouch("record")[0])
        Self.assertTrue(Left.MountTouch("undo")[0])
        Self.assertFalse(Left.MountTouch("undo")[0])
        Self.assertTrue(Left.MountTouch("record")[0])
        Self.assertTrue(Left.MountTouch("clear")[0])
        Self.assertEqual(Left.MountTouchStatus()["count"], 0)
        Ok, Text = Left.MountTouch("save")
        Self.assertFalse(Ok)
        Self.assertIn("Not saved", Text)


# ---- the runner on fake arms ----------------------------------------------------------------------------------------

def Joints(Value: float) -> dict[str, float]:
    return {Joint: float(Value) for Joint in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")}


def FakePlan() -> dict:
    return {"bottle": dict(Demo.StandingBottle), "desk_z_cm": Demo.DeskZCm, "fit": True,
            "pick": {"spot_cm": [-20.0, 30.0], "cap_top_cm": [-20.0, 30.0, 3.0], "side": 1.0, "pitch": 0.0, "closing": [1, 0, 0],
                     "approach": Joints(1), "in": [Joints(3), Joints(5)], "hold": Joints(5), "up": [Joints(6), Joints(7)],
                     "held_box": [[-3, -3, -1], [3, 3, 9]]},
            "present": {"cap_top_cm": [-26.0, 20.0, 3.5], "axis": [0.0, 0.1, -0.995], "tilt_deg": 5.7, "pitch": 6.0,
                        "hold": Joints(20)},
            "left": {"yaw": 0.0, "pitch": -80.0, "above": Joints(30), "descent": [Joints(31), Joints(32)],
                     "twist": [Joints(32), Joints(33), Joints(34)], "untwist": [Joints(33), Joints(32)], "away": [Joints(35)]},
            "left_rest": {**Joints(0), "gripper": 0.0},
            "cap_centre_left_cm": [0.6, 20.0, 2.8], "axis_left": [0.0, 0.1, -0.995], "right_open": 0.85, "left_open": 0.55}


class FakeArm:
    """What the runner uses of a controller: moves end at once as planned (LastRoute Done), and are logged."""

    def __init__(Self, Name: str, Log: list, Geometry: dict):
        Self.Name, Self.Log, Self.arm_geometry = Name, Log, Geometry
        Self.servos = {Joint: SimpleNamespace(present_raw=0, GraspHold=False) for Joint in Names}
        Self.Angles = Joints(0)
        Self.LastRoute, Self.MotionTimeoutMs, Self.MotionFault, Self.status = None, 1000, None, ""
        Self.arm_connected = Self.torque_enabled = True
        Self.SqueezeSince = Self.LoadWatch = Self.DemoCarried = Self.DemoPeerTolerance = None
        Self.DemoSolids = []
        Self.Token, Self.Refuse, Self.Closes, Self.Loads, Self.During = 0, {}, True, [], {}

    def Label(Self):
        return Self.Name

    def _ik_raw_from_angle(Self, Servo, Angle):
        return int(round(Angle * 10))

    def _current_ik_angles(Self):
        return dict(Self.Angles)

    def _fraction_to_raw(Self, Servo, Fraction):
        return int(round(Fraction * 1000))

    def _slider_track_pos(Self, Servo, Raw):
        return float(Raw)

    def _raw_to_track_fraction(Self, Servo, Raw):
        return Raw / 1000

    def MotionInProgress(Self):
        return False

    def RouteResumePending(Self):
        return False

    def Ended(Self):
        Self.Token += 1
        Self.LastRoute = {"Token": Self.Token, "Done": True}

    def SendJointMotion(Self, Targets, Label, Waypoints=None):
        Self.Log.append((Self.Name, Label, Self.DemoPeerTolerance is not None, bool(Self.DemoSolids), Self.DemoCarried is not None))
        if Label in Self.Refuse:
            return False, Self.Refuse[Label]
        for Joint, Raw in (Waypoints[-1] if Waypoints else Targets).items():
            Self.Angles[Joint] = Raw / 10
        if Label == "Turning the cap" and Self.LoadWatch is not None:
            Self.LoadWatch["wrist_roll"] = Self.Loads.pop(0)
        Self.During.get(Label, lambda: None)()
        Self.Ended()
        return True, "ok"

    def move_servo(Self, Name, Raw, Grip=None):
        Self.Log.append((Self.Name, "close" if Grip == "firm" else "open"))
        Self.servos["gripper"].present_raw = Raw
        Self.servos["gripper"].GraspHold = Grip == "firm" and Self.Closes
        Self.Ended()
        return True, "ok"

    def SetGraspSqueeze(Self, On):
        Self.Log.append((Self.Name, "squeeze on" if On else "squeeze off"))
        Self.SqueezeSince = 1.0 if On else None
        return True, "ok"

    def StopMotion(Self, Reason=""):
        Self.Log.append((Self.Name, "stop"))
        Self.SqueezeSince = None
        return True, Reason


class RunnerTests(unittest.TestCase):
    def setUp(Self):
        Self.Log, Self.Needs, Self.Generation = [], [], [0]
        Geometry = Bridge.BridgeController().arm_geometry
        Self.Right, Self.Left = FakeArm("right arm", Self.Log, Geometry), FakeArm("left arm", Self.Log, Geometry)
        Self.Left.Loads = [400, 380, 100]
        Self.Runner = Run.Runner(Run.Hooks(Arms=lambda: (Self.Right, Self.Left), Needs=lambda: list(Self.Needs),
                                           Fit=lambda: None, Generation=lambda: Self.Generation[0],
                                           Planner=lambda Right, Left, Fit=None, Deadline=None: (FakePlan(), "the test plan")))

    def Press(Self, Action: str) -> dict:
        Ok, Text = Self.Runner.Command({"type": "bottle_demo", "action": Action})
        Self.assertTrue(Ok, Text)
        Self.Runner.Thread.join(10)
        Self.assertFalse(Self.Runner.Busy())
        return Self.Runner.State()

    def Steps(Self) -> list:
        return [Entry[:2] for Entry in Self.Log]

    def TestTwoPressesRunTheWholeSequenceInOrder(Self):
        State = Self.Press("place")
        Self.assertEqual(State["state"], "placed", State)
        Self.assertEqual(Self.Steps(), [("right arm", "open"), ("right arm", "Right arm to the bottle's place"),
                                        ("right arm", "Right jaws in")])
        Self.Log.clear()
        State = Self.Press("start")
        Self.assertEqual(State["state"], "done", State)
        Cycle = [("left arm", "close"), ("right arm", "squeeze on"), ("left arm", "squeeze on"), ("left arm", "Turning the cap"),
                 ("left arm", "squeeze off"), ("right arm", "squeeze off")]
        Back = [("left arm", "open"), ("left arm", "Turning the left jaws back")]
        Self.assertEqual(Self.Steps(), [
            ("right arm", "close"), ("right arm", "Lifting the bottle"), ("right arm", "Holding the bottle up"),
            ("left arm", "open"), ("left arm", "Left jaws above the cap"), ("left arm", "Left jaws down onto the cap"),
            *Cycle, *Back, *Cycle, *Back, *Cycle,
            ("left arm", "Lifting the cap away"), ("left arm", "Left arm back"),
            ("right arm", "Carrying the bottle back"), ("right arm", "Standing the bottle down"), ("right arm", "open"),
            ("right arm", "Right jaws out")])
        Self.assertEqual([Twist["peak_load"] for Twist in State["twists"]], [400, 380, 100], "free once nothing holds it")
        # The tighter tolerance only for the left's moves beside the right's jaws; the bottle a solid to the left there.
        for Arm, Label, Tight, Solids, Carried in (Entry for Entry in Self.Log if len(Entry) == 5):
            if Arm == "left arm" and Label not in ("open", "close", "squeeze on", "squeeze off"):
                Self.assertTrue(Tight, Label)
                Self.assertTrue(Solids, Label)
            if Label == "Holding the bottle up":
                Self.assertTrue(Carried, "the right carries the bottle")
        Self.assertIsNone(Self.Left.DemoPeerTolerance)
        Self.assertEqual((Self.Left.DemoSolids, Self.Right.DemoCarried), ([], None), "cleared at the end")

    def TestStopAtAnyStepHoldsBothArmsAndEndsIt(Self):
        Self.Press("place")
        Self.Log.clear()
        Self.Left.During["Turning the cap"] = lambda: Self.Generation.__setitem__(0, 1)  # Stop pressed mid-twist
        State = Self.Press("start")
        Self.assertEqual(State["state"], "stopped", State)
        Self.assertIn(("right arm", "stop"), Self.Steps())
        Self.assertIn(("left arm", "stop"), Self.Steps())
        Self.assertNotIn(("left arm", "Lifting the cap away"), Self.Steps())
        Self.assertIsNone(Self.Left.DemoPeerTolerance)

    def TestACloseOnNothingOrARefusedMoveEndsIt(Self):
        Self.Press("place")
        Self.Right.Closes = False
        State = Self.Press("start")
        Self.assertEqual(State["state"], "failed")
        Self.assertIn("closed on nothing", State["text"])
        Self.Right.Closes = True
        Self.Right.Angles = Joints(5)
        Self.Right.Refuse["Holding the bottle up"] = "Motion refused: the left arm is in the way"
        State = Self.Press("start")
        Self.assertEqual(State["state"], "failed")
        Self.assertIn("the left arm is in the way", State["text"])

    def TestItRefusesToMoveUntilReadyAndOnePressPlacesTheJawsToo(Self):
        Self.Needs.append("touch-calibrate the left arm's mount")
        Ok, Text = Self.Runner.Command({"action": "place"})
        Self.assertFalse(Ok)
        Self.assertIn("touch-calibrate", Text)
        Self.assertEqual(Self.Log, [])
        Self.assertEqual(Self.Press("plan")["state"], "idle", "planning moves nothing and needs nothing")
        Self.assertEqual(Self.Log, [])
        Self.Needs.clear()
        State = Self.Press("start")  # the AI's "open the water bottle": the bottle already standing where the jaws go
        Self.assertEqual(State["state"], "done", State)
        Self.assertEqual(Self.Steps()[:4], [("right arm", "open"), ("right arm", "Right arm to the bottle's place"),
                                            ("right arm", "Right jaws in"), ("right arm", "close")])

    def TestTheLeftFoldsAwayFirstAndComesBackThere(Self):
        """The plan checks the right's pick and carry against the left at its waiting pose: the left goes there before the
        right moves (or before the lift, when it moved since the bottle was placed), and back there at the end."""
        Self.Left.Angles = Joints(9)
        Self.Press("place")
        Self.assertEqual(Self.Steps()[0], ("left arm", "Left arm to its waiting pose"))
        Self.assertEqual(Self.Left.Angles, Joints(0))
        Self.Log.clear()
        Self.Left.Angles = Joints(4)
        State = Self.Press("start")
        Self.assertEqual(State["state"], "done", State)
        Self.assertEqual(Self.Steps()[:2], [("left arm", "Left arm to its waiting pose"), ("right arm", "close")])
        Self.assertEqual(Self.Left.Angles, Joints(0), "back at its waiting pose")


class PlanTests(unittest.TestCase):
    """The planner's stance on the CAD models, and every move of it put to the bridge's own planners (the arms on fake
    buses, posed at each move's start as the runner leaves them; nothing is driven)."""

    def setUp(Self):
        Self.Right, Self.RightBus, Self.Left, Self.LeftBus = Pair()

    def Stand(Self, Arm, Bus, Angles, Fraction=None):
        Pose(Arm, Bus, {Joint: Value for Joint, Value in Angles.items() if Joint != "gripper"})
        if Fraction is not None:
            Bus.position["gripper"] = Arm._fraction_to_raw(Arm.servos["gripper"], Fraction)
            Arm.refresh()

    def Raw(Self, Arm, Angles):
        return {Joint: int(Arm._ik_raw_from_angle(Arm.servos[Joint], Value)) for Joint, Value in Angles.items()}

    def Through(Self, Arm, Poses, What):
        try:
            Path = Arm.PlanWaypointRoute([Self.Raw(Arm, Each) for Each in Poses])
        except ValueError as Refused:
            Self.fail(f"{What}: {Refused}")
        Self.assertGreaterEqual(len(Path), len(Poses), What)

    def To(Self, Arm, Angles, What):
        try:
            Path = Arm.PlanMotionRoute(Self.Raw(Arm, Angles))
        except ValueError as Refused:
            Self.fail(f"{What}: {Refused}")
        Self.assertTrue(len(Path), What)

    def TestThePlanFoundAndEveryMovePassesTheBridgesChecks(Self):
        Right, Left = Self.Right, Self.Left
        Plan, Why = Demo.PlanStance(Right, Left, Deadline=time.monotonic() + 120)
        Self.assertIsNotNone(Plan, Why)
        Pick, Present, Cap = Plan["pick"], Plan["present"], Plan["left"]
        Mount = Demo.Frames(None)
        Desk = {"label": "the desk", "bounds": Demo.DeskBox(Plan["desk_z_cm"] - Demo.DeskSlackCm).tolist()}
        # The left at its waiting pose (the runner takes it there first); the right picks the bottle up and holds it up.
        Start = {Joint: Angle for Joint, Angle in Plan["left_rest"].items() if Joint != "gripper"}
        Self.Stand(Left, Self.LeftBus, Start)
        Right.DemoSolids = [Desk]
        Self.Stand(Right, Self.RightBus, Right._current_ik_angles(), Plan["right_open"])
        Self.To(Right, Pick["approach"], "the right to the bottle's place")
        Self.Stand(Right, Self.RightBus, Pick["approach"])
        Self.Through(Right, Pick["in"], "the right jaws in")
        Self.Stand(Right, Self.RightBus, Pick["hold"], 0.2)
        Right.DemoCarried = {"bounds": Pick["held_box"], "label": "the bottle"}
        Self.Through(Right, Pick["up"], "lifting the bottle")
        Self.Stand(Right, Self.RightBus, Pick["up"][-1])
        Self.To(Right, Present["hold"], "holding the bottle up")
        Self.Stand(Right, Self.RightBus, Present["hold"])
        # The left on the cap, beside the right's jaws (the demo's tolerance), the bottle a solid.
        Body = Demo.BottleItem(Present["cap_top_cm"], Present["axis"], Plan["bottle"], Plan["bottle"]["ShoulderBelowCapCm"])
        Left.DemoSolids = [Mount.Item(Body), {"label": "the desk", "bounds": Mount.Box(Demo.DeskBox(Plan["desk_z_cm"])).tolist()}]
        Left.DemoPeerTolerance = dict(Demo.DemoPeerToleranceRaw)
        Self.Stand(Left, Self.LeftBus, Start, Plan["left_open"])
        Self.To(Left, Cap["above"], "the left above the cap")
        Self.Stand(Left, Self.LeftBus, Cap["above"])
        Self.Through(Left, Cap["descent"], "the left down onto the cap")
        Self.Stand(Left, Self.LeftBus, Cap["descent"][-1])
        Self.Through(Left, Cap["twist"][1:], "turning the cap")
        Self.Stand(Left, Self.LeftBus, Cap["twist"][-1])
        Self.Through(Left, Cap["untwist"], "turning back")
        Self.Through(Left, Cap["away"], "lifting the cap away")
        Self.Stand(Left, Self.LeftBus, Cap["away"][-1])
        Left.DemoSolids = Left.DemoSolids[1:]
        Self.To(Left, {Joint: Start[Joint] for Joint in Cap["above"]}, "the left back")
        Self.Stand(Left, Self.LeftBus, Start)
        Left.DemoPeerTolerance = None
        # The right stands the bottle back and lets go.
        Self.To(Right, Pick["up"][-1], "carrying the bottle back")
        Self.Stand(Right, Self.RightBus, Pick["up"][-1])
        Self.Through(Right, list(reversed(Pick["up"][:-1])) + [Pick["hold"]], "standing the bottle down")
        Self.Stand(Right, Self.RightBus, Pick["hold"], Plan["right_open"])
        Right.DemoCarried = None
        Self.Through(Right, list(reversed(Pick["in"][:-1])) + [Pick["approach"]], "the right jaws out")


class BridgeDemoTests(unittest.TestCase):
    def setUp(Self):
        Self.Right, Self.RightBus, Self.Left, Self.LeftBus = Pair()
        for Patcher in (patch.object(Bridge, "controller", Self.Right), patch.dict(Bridge.SecondArms, {"left": Self.Left}, clear=True)):
            Patcher.start()
            Self.addCleanup(Patcher.stop)

    def TestTheStateSaysWhatItNeedsAndItRefusesUntilThen(Self):
        Self.assertEqual(Bridge.DemoArms(), (Self.Right, Self.Left))
        State = Bridge.StateMessage()["bottle_demo"]
        Self.assertEqual(State["version"], Run.Version)
        Self.assertTrue(any("touch-calibrate the left arm's mount" in Need for Need in State["needs"]), State["needs"])
        Ok, Text = Bridge.RunArmCommand({"type": "bottle_demo", "action": "start"})
        Self.assertFalse(Ok)
        Self.assertIn("cannot run yet", Text)
        Self.assertFalse(Bridge.DemoRunner.Busy())

    def TestWhileItRunsOtherCommandsWaitAndAStopEndsIt(Self):
        Self.assertTrue(Bridge.Preempts({"type": "bottle_demo", "action": "stop"}))
        with patch.object(Bridge.DemoRunner, "Busy", lambda: True), patch.object(Bridge.DemoRunner, "Cancel") as Cancel:
            Ok, Text = Bridge.RunArmCommand({"type": "move_servo", "name": "elbow_flex", "raw": 2000})
            Self.assertFalse(Ok)
            Self.assertIn("The bottle demo is running", Text)
            Ok, Text = Bridge.RunArmCommand({"type": "go_home", "arm": "left"})
            Self.assertFalse(Ok)
            Self.assertNotIn("bottle demo is running", Bridge.RunArmCommand({"type": "hand_guide", "enable": False})[1])
            Ok, Text = Bridge.RunArmCommand({"type": "stop_motion"})
            Self.assertTrue(Ok, Text)
            Cancel.assert_called()
            Cancel.reset_mock()
            Bridge.EmergencyStopAll()
            Cancel.assert_called_with("the emergency stop")


Cases = (OrientedBoxTests, PeerToleranceTests, SqueezeTests, WaypointTests, TouchTests, RunnerTests, PlanTests, BridgeDemoTests)


def load_tests(Loader, Tests, Pattern):
    """`python -m unittest TestBottleDemoRun` runs the Test* methods too (unittest names this hook)."""
    Prefixed = unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return unittest.TestSuite(Prefixed.loadTestsFromTestCase(Case) for Case in Cases)


if __name__ == "__main__":
    Loader = unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    Result = unittest.TextTestRunner(verbosity=2).run(unittest.TestSuite(Loader.loadTestsFromTestCase(Case) for Case in Cases))
    raise SystemExit(not Result.wasSuccessful())
