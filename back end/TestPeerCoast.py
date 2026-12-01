"""The check between two arms, CAD-exact, and the other arm's coast for a close pass (Aaran, 2026-11-18 22:00: "It's
refusing too often because gripper or something may contact the left arm ... if you think it may contact the other arm,
I guess you should make the other arm coast if it's in a safe position. It doesn't seem to contact it in the CAD
preview"). .claude/PeerArmRefusals-2026-11-18.md has the diagnosis.

Offline: fake motor buses, scratch copies of TestFixtures/PeerArms-2026-11-18 (both arms' Home, limits and the left arm's
zero pose, mount and Home as they were at 21:49), events kept in memory. No serial port, camera, live bridge
or live back-end JSON is touched; nothing moves.

Today       the four right-arm moves refused at 21:49-22:19 for the left arm's padded boxes plan, with a warning naming
            the close pass, and the left arm is asked to coast.
Contact     a pose whose links meet the other arm's CAD is still refused, by the planner and by the concurrent check.
Coast       the left arm (idle, holding, resting on its elbow stop) coasts in its own control frame; the right arm's route
            runs on beside it; a small push leaves it coasting; it holds again where it then stands once the route ends
            (after the linger), never driven back.
Guard       a joint swinging past the swing guard holds it again at once (and the right arm's route holds).
Never       not when it would sag (gravity, not a limit, holds the elbow), holds an object, moves, has a fault, the
            setting is off; its own Hold or Coast ends the coast as pressed.
Gravity     PeerCoast's gravity torque matches the energy's slope and the URDF's masses.

Run:  python TestPeerCoast.py
"""
import json
import os
import shutil
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

os.environ.setdefault("SO101_DEPTH_CAMERA", "0")
os.environ.setdefault("SO101_RECORDER", "0")
Scratch = Path(tempfile.mkdtemp(prefix="TestPeerCoast"))
os.environ.setdefault("SO101_REMOTE_PASSWORD_FILE", str(Scratch / "RemotePassword.json"))
os.environ.setdefault("SO101_CONNECT_INTENT_FILE", str(Scratch / "ConnectIntent.json"))
os.environ["SO101_CAPTURES_ROOT"] = str(Scratch / "captures")

import TestTwoArms  # noqa: E402  (its fixtures: the right arm on TestSafety's fake bus, a scratch left arm)
from TestTwoArms import IntoTheLeftArm, Pair  # noqa: E402
import bridge_server as Bridge  # noqa: E402
import PeerCoast  # noqa: E402
import TwoArmMotion  # noqa: E402
from test_bridge_home import FakeBus  # noqa: E402

Fixture = Path(__file__).resolve().parent / "TestFixtures" / "PeerArms-2026-11-18"
# Both arms at 21:49:29 (214929_457_vision.json): the right arm reaching over the basket's middle, the left at its Home.
RightRaw = {"shoulder_pan": 3470, "shoulder_lift": 3204, "elbow_flex": 2689, "wrist_flex": 610, "wrist_roll": 1524, "gripper": 700}
LeftRaw = {"shoulder_pan": 309, "shoulder_lift": 3310, "elbow_flex": 582, "wrist_flex": 138, "wrist_roll": 2865, "gripper": 2}
# The jaws opened to 1291 before 21:50:12 (the right arm otherwise as at 21:49).
OpenedRaw = {**RightRaw, "gripper": 1291, "wrist_flex": 611, "wrist_roll": 1528}
# Both arms at 22:19:26 (221926_371_vision.json).
Right2219 = {"shoulder_pan": 3471, "shoulder_lift": 3210, "elbow_flex": 2689, "wrist_flex": 611, "wrist_roll": 1520, "gripper": 700}
Left2219 = {"shoulder_pan": 320, "shoulder_lift": 3313, "elbow_flex": 580, "wrist_flex": 97, "wrist_roll": 2870, "gripper": 2}
# The four moves refused for the left arm (ai.jsonl 21:49:29, 21:50:12, 21:51:12, 22:19:26): the target in the page's
# display frame (cm), the wrist pitch, the gripper goal chained with it, and where each arm stood.
Cases = (("21:49:29 open to 50% while moving to X 0, Y 28.5, Z 8.3", {"x": 0.0, "y": 28.5, "z": 8.3}, -5.5, 1295, RightRaw, LeftRaw),
         ("21:50:12 move to X 0, Y 28.5, Z 8.3", {"x": 0.0, "y": 28.5, "z": 8.3}, -5.5, None, OpenedRaw, LeftRaw),
         ("21:51:12 move to X 0.1, Y 28.4, Z 8.3", {"x": 0.1, "y": 28.4, "z": 8.3}, -5.7, None, OpenedRaw, LeftRaw),
         ("22:19:26 open to 50% while moving to X 2.5, Y 31.7, Z 7.3", {"x": 2.5, "y": 31.7, "z": 7.3}, -9.4, 1295, Right2219,
          Left2219))
# Every bridge event either arm records (its EventSink; bridge_events.jsonl in the running bridge).
Recorded: list[dict] = []


def Stand(Arm, Raw, Bus=None):
    """Arm on a fake bus (a new one unless Bus), holding at Raw."""
    Bus = Bus or FakeBus()
    Arm.bus, Arm.port, Arm.torque_enabled = Bus, "FAKE", True
    Bus.torque_enabled = True
    for Name, Value in Raw.items():
        Bus.position[Name] = Value
        Servo = Arm.servos[Name]
        Servo.present_raw = Servo.target_raw = Value
    Bus.configure_motors()
    Arm.refresh()
    Bus.writes.clear()
    return Bus


def TodaysPair(RightStart=RightRaw, LeftStart=LeftRaw):
    """Both arms as they stood at 21:49 (scratch copies of the fixture's files), each the other's peer."""
    Folder = Path(tempfile.mkdtemp(prefix="pair-", dir=Scratch))  # monotonic_ns repeats on Windows: two pairs, one folder
    shutil.copytree(Fixture, Folder, dirs_exist_ok=True)
    Right = Bridge.BridgeController(home_path=Folder / "right/home_preset.json", limits_path=Folder / "right/gui_limits.json")
    Right.RouteResumeThreaded = False
    Stand(Right, RightStart)
    Left = Bridge.SecondArmController("left", {"Data": str(Folder / "left"), "Mount": "Left", "Label": "left arm"})
    Left.RouteResumeThreaded = False
    Left.MountVerified = True
    Stand(Left, LeftStart)
    Left.ServoOffsets = dict.fromkeys(Bridge.MOTOR_NAMES, 0)
    Left.ServoAngleLimits = dict.fromkeys(Bridge.MOTOR_NAMES, (0, 4095))
    Right.PeerSource = lambda: [Left]
    Left.PeerSource = lambda: [Right]
    for Arm in (Right, Left):
        Arm.ArmsConfig = {**Arm.ArmsConfig, "Motion": "one-at-a-time"}  # as on the cart at 21:49
        Arm.EventSink = Recorded.append
    return Right, Left


def ModelTarget(Display, Pitch):
    """A display-frame target (the page's X, Y, Z) as send_ik's model-frame target."""
    Base = Bridge._load_json(Bridge.BACKEND_ROOT / "WorkspaceFrame.json")["RobotFrame"]["ArmBasePositionCm"]
    return {"x": -Display["x"] - Base["x"], "y": Display["y"] - Base["y"], "z": Display["z"] - Base["z"], "wrist_pitch": Pitch}


def Events(Kind):
    return [Record for Record in Recorded if Record.get("kind") == Kind]


class Fresh(unittest.TestCase):
    def setUp(Self):
        Self.Setting = dict(Bridge.PeerCoastSetting)
        Bridge.PeerCoastSetting["Enabled"] = True
        Self.addCleanup(Bridge.PeerCoastSetting.update, Self.Setting)


class TodayTests(Fresh):
    def TestTheFourRefusedMovesPlanWithAWarningAndCoastTheLeftArm(Self):
        for Name, Display, Pitch, Gripper, RightStart, LeftStart in Cases:
            with Self.subTest(Name):
                Right, Left = TodaysPair(RightStart, LeftStart)
                Ok, Text = Right.send_ik(Target=ModelTarget(Display, Pitch), GripperRaw=Gripper)
                Self.assertTrue(Ok, Text)
                # The old check (the left arm's link boxes grown by 24 steps on every joint) still finds the close pass:
                # it is said, never refused.
                Self.assertIn("Warning: passes the left arm closer than its 24-step margin", Text)
                Self.assertIn("no contact in the CAD", Text)
                Self.assertIn("the left arm coasts for this move", Text)
                Self.assertTrue(Right.MotionRoute["PeerNotes"])
                Self.assertEqual(Left.PeerCoastRequest["Token"], Right.MotionRoute["Token"])
                Self.assertTrue(Left.torque_enabled, "nothing coasts the left arm but its own control frame")
        Self.assertTrue(any(Event["details"].get("coast") for Event in Events("peer_near_miss")))


class ContactTests(Fresh):
    def TestAPoseMeetingTheOtherArmsCadIsStillRefused(Self):
        Right, RightBus, Left, _ = Pair()
        Angles = {**Right._current_ik_angles(), **IntoTheLeftArm}
        Reason = Right.CollisionWorld().PoseReason(Angles)
        Self.assertIn("left arm (", Reason, "met by a part of the left arm's CAD")
        Targets = {Name: Right._ik_raw_from_angle(Right.servos[Name], Angles[Name]) for Name in IntoTheLeftArm}
        Writes = len(RightBus.writes)
        Ok, Text = Right.SendJointMotion(Targets, "Test")
        Self.assertFalse(Ok)
        Self.assertIn("left arm", Text)
        Self.assertIsNone(Right.MotionRoute)
        Self.assertEqual(len(RightBus.writes), Writes, "nothing sent")
        # The same pose with the left arm gone is clear: only the left arm was in the way.
        Left.bus.is_connected = False
        Self.assertIsNone(Right.CollisionWorld().PoseReason(Angles))

    def TestTwoRoutesMeetingInTheCadAreAClash(Self):
        Right, _, Left, _ = Pair()

        def Stages(Arm, Pan):
            Start = {Name: Servo.present_raw for Name, Servo in Arm.servos.items()}
            Goal = {**Start, "shoulder_pan": Arm._ik_raw_from_angle(Arm.servos["shoulder_pan"], Arm._current_ik_angles()["shoulder_pan"] + Pan)}
            return Arm.RouteEnvelopes([Goal], Start)
        Clash, _ = TwoArmMotion.RouteMeeting(Right.arm_geometry, Stages(Right, 60), "Right", Left.arm_geometry, Stages(Left, -30),
                                             "Left", "left arm")
        Self.assertIn("meet in the CAD", Clash)


class CoastTests(Fresh):
    def Started(Self, Hold=True):
        """Today's 21:50:12 move started beside the left arm; the left arm's control frame has run (it coasts)."""
        Right, Left = TodaysPair(OpenedRaw)
        Name, Display, Pitch, Gripper, *_ = Cases[1]
        Ok, Text = Right.send_ik(Target=ModelTarget(Display, Pitch), GripperRaw=Gripper)
        Self.assertTrue(Ok, Text)
        if Hold:
            Left.refresh()
        return Right, Left

    def TestItCoastsThenHoldsAgainWhereItStands(Self):
        Right, Left = Self.Started()
        Self.assertFalse(Left.torque_enabled)
        Self.assertFalse(Left.bus.torque_enabled, "torque off on its bus")
        Self.assertIn("Coasting for the right arm's close pass", Left.status)
        Self.assertEqual(Events("peer_coast")[-1]["details"]["by"], "right")
        with patch.object(Bridge, "controller", Right), patch.dict(Bridge.SecondArms, {"left": Left}, clear=True):
            Self.assertEqual(Bridge.StateMessage()["peer_coast"]["coasting"]["left"]["for"], "right")
        # Its torque going off is no reason for the right arm's route to stop: it coasts for that very route.
        Right.CheckMotionRoute()
        Self.assertIsNotNone(Right.MotionRoute, Right.status)
        # A small push (inside the swing guard) leaves it coasting.
        Left.bus.position["wrist_flex"] += 10
        Left.refresh()
        Self.assertFalse(Left.torque_enabled)
        # The right arm's route ends: it lingers (the next move may keep it), then holds where it stands now.
        Right.RouteEndedAsPlanned(Right.MotionRoute)
        Right.MotionRoute = None
        Left.refresh()
        Self.assertFalse(Left.torque_enabled, "lingering")
        Left.PeerCoast["EndedAt"] -= Bridge.PeerCoastLingerS + 0.1
        Left.refresh()
        Self.assertTrue(Left.torque_enabled)
        Self.assertTrue(Left.bus.torque_enabled)
        Self.assertIsNone(Left.PeerCoast)
        Self.assertEqual(Left.servos["wrist_flex"].target_raw, LeftRaw["wrist_flex"] + 10, "held where it stands, not driven back")
        Self.assertTrue(all(Servo.target_raw == Servo.present_raw for Servo in Left.servos.values()))
        Self.assertIn("Holding again where it stands after the right arm's close pass", Left.status)
        Self.assertTrue(Events("peer_coast_end"))

    def TestTheSwingGuardHoldsItAtOnceAndTheRouteToo(Self):
        Right, Left = Self.Started()
        Left.bus.position["elbow_flex"] = (Left.bus.position["elbow_flex"] + PeerCoast.SwingGuardRaw + 6) % 4096
        Left.refresh()
        Self.assertTrue(Left.torque_enabled)
        Self.assertIn("the swing guard", Left.status)
        Right.CheckMotionRoute()
        Self.assertIsNone(Right.MotionRoute)
        Self.assertTrue(Right.torque_enabled, "the right arm holds")
        Self.assertIn("the left arm moved (elbow flex 30 steps) during the route", Right.status)

    def TestItsOwnHoldOrCoastEndsItAsPressed(Self):
        Right, Left = Self.Started()
        Left.toggle_torque(False)  # Coast pressed: it stays coasting, and is not held again when the route ends
        Self.assertIsNone(Left.PeerCoast)
        Right.MotionRoute = None
        Left.refresh()
        Self.assertFalse(Left.torque_enabled)
        Right, Left = Self.Started()
        Self.assertTrue(Left.toggle_torque(True)[0])  # Hold pressed
        Left.refresh()
        Self.assertIsNone(Left.PeerCoast)
        Self.assertTrue(Left.torque_enabled)

    def TestAMoveOfItsOwnWaitsForTheCloseMoveThenHoldsFirst(Self):
        Right, Left = Self.Started()
        Command = {"type": "move_servo", "name": "wrist_flex", "raw": LeftRaw["wrist_flex"] + 40}
        Ok, Text = Left.handle_command(Command)
        Self.assertFalse(Ok)
        Self.assertIn("is moving or about to", Text, "one arm at a time: the right arm still moves")
        Right.RouteEndedAsPlanned(Right.MotionRoute)
        Right.StopMotion("test: the route ended")
        Ok, Text = Left.handle_command(Command)
        Self.assertTrue(Ok, Text)
        Self.assertTrue(Left.torque_enabled)
        Self.assertIsNone(Left.PeerCoast)
        Self.assertIsNotNone(Left.MotionRoute)


class NeverTests(Fresh):
    def Requested(Self, Right, Left):
        """Post a coast request to the left arm by hand, as a route's start does, for a route the right arm runs (one
        that is over asks nothing: TestARequestForAMoveAlreadyOverIsDropped)."""
        Running = Right.MotionRoute
        if Running is None:
            Right.MotionRoute = {"Token": "right-test"}  # (the request is checked against the running route's token)
        Left.PeerCoastRequest = {"By": Right, "Token": Right.MotionRoute["Token"], "Why": "a test pass", "Carry": False,
                                 "At": time.monotonic()}
        Left.refresh()
        Right.MotionRoute = Running

    def TestARequestForAMoveAlreadyOverIsDropped(Self):
        Right, Left = TodaysPair()
        Left.PeerCoastRequest = {"By": Right, "Token": "right-gone", "Why": "a test pass", "Carry": False, "At": time.monotonic()}
        Left.refresh()
        Self.assertTrue(Left.torque_enabled)
        Self.assertIsNone(Left.PeerCoast)
        Self.assertIsNone(Left.PeerCoastRequest)

    def TestNotWhenItWouldSag(Self):
        Right, Left = TodaysPair()
        Self.assertIsNone(Left.CoastRefusal(), "at its Home the elbow rests on its stop")
        # The elbow raised 400 steps off its stop (35 degrees), inside its arc: gravity would turn it back down onto it.
        Stand(Left, {**LeftRaw, "elbow_flex": (LeftRaw["elbow_flex"] - 400) % 4096}, Left.bus)
        Why = Left.CoastRefusal()
        Self.assertIn("elbow flex is not resting on its limit", Why)
        Self.assertIn("it would sag when coasted", Why)
        # 800 steps up the forearm stands near upright: gravity hardly turns it, here or a swing guard either way.
        Stand(Left, {**LeftRaw, "elbow_flex": (LeftRaw["elbow_flex"] - 800) % 4096}, Left.bus)
        Self.assertIsNone(Left.CoastRefusal())
        Stand(Left, {**LeftRaw, "elbow_flex": (LeftRaw["elbow_flex"] - 400) % 4096}, Left.bus)
        Self.Requested(Right, Left)
        Self.assertTrue(Left.torque_enabled)
        Self.assertIsNone(Left.PeerCoast)
        Self.assertIn("Not coasted for the right arm's close pass", Left.status)

    def TestNotWhileHoldingAnObjectMovingOrFaulted(Self):
        Right, Left = TodaysPair(OpenedRaw)
        Left.servos["gripper"].GraspHold = True
        Name, Display, Pitch, Gripper, *_ = Cases[1]
        Ok, Text = Right.send_ik(Target=ModelTarget(Display, Pitch), GripperRaw=Gripper)
        Self.assertTrue(Ok, Text)
        Self.assertIn("the left arm is not coasted (it is holding an object)", Text)
        Self.assertIsNone(Left.PeerCoastRequest)
        Self.Requested(Right, Left)
        Self.assertTrue(Left.torque_enabled, "nor when asked anyway")
        Left.servos["gripper"].GraspHold = False
        Left.servos["elbow_flex"].command_raw = Left.servos["elbow_flex"].present_raw + 30
        Self.assertEqual(Left.CoastRefusal(), "it is moving")
        Left.servos["elbow_flex"].command_raw = None
        Left.MotionFault = "test fault"
        Self.assertEqual(Left.CoastRefusal(), "it has a fault or a trip to acknowledge")
        Left.MotionFault = None
        with patch.object(Bridge, "TaskUnderWay", lambda: True):
            Self.assertIn("a task is under way", Left.CoastRefusal())
        Self.assertIsNone(Left.CoastRefusal())

    def TestTheSettingTurnsItOff(Self):
        with patch.object(Bridge, "PeerCoastPath", Scratch / "PeerCoast.json"):
            Ok, Text = Bridge.SetPeerCoast(False)
            Self.assertTrue(Ok, Text)
            Self.assertEqual(json.loads((Scratch / "PeerCoast.json").read_text(encoding="utf-8")), {"Enabled": False})
            Self.assertFalse(Bridge.SetPeerCoast("off")[0])
            Right, Left = TodaysPair(OpenedRaw)
            Name, Display, Pitch, Gripper, *_ = Cases[1]
            Ok, Text = Right.send_ik(Target=ModelTarget(Display, Pitch), GripperRaw=Gripper)
            Self.assertTrue(Ok, Text)
            Self.assertIn("not coasted (coasting the other arm is turned off", Text)
            Self.Requested(Right, Left)
            Self.assertTrue(Left.torque_enabled)
            Self.assertTrue(Bridge.SetPeerCoast(True)[0])
            Self.assertTrue(Bridge.PeerCoastSetting["Enabled"])


class GravityTests(unittest.TestCase):
    def TestTheTorqueIsTheEnergysSlopeAndTheMassesTheUrdfs(Self):
        Right, Left = TodaysPair()
        Angles = Left._current_ik_angles()
        Self.assertAlmostEqual(sum(Mass for Mass, _ in PeerCoast.LinkMasses.values()), 0.485, places=3)
        for Joint in PeerCoast.GravityJoints:
            Torque = PeerCoast.GravityTorque(Left.arm_geometry, Angles, Joint)
            Step = {**Angles, Joint: Angles[Joint] + 0.5}
            Drop = PeerCoast.Energy(Left.arm_geometry, Angles) - PeerCoast.Energy(Left.arm_geometry, Step)
            Self.assertAlmostEqual(Torque * 0.5 * 3.141592653589793 / 180, Drop, delta=abs(Drop) * 0.05 + 1e-5)
            Self.assertLess(abs(Torque), 1.0, "a few tenths of a N m at most for this arm")
        # Turning the pan moves nothing up or down.
        Self.assertAlmostEqual(PeerCoast.GravityTorque(Left.arm_geometry, Angles, "shoulder_pan"), 0.0, places=6)


Cases_ = (TodayTests, ContactTests, CoastTests, NeverTests, GravityTests)


def load_tests(Loader, Tests, Pattern):
    """`python -m unittest TestPeerCoast` runs the Test* methods too (unittest names this hook)."""
    Prefixed = unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return unittest.TestSuite(Prefixed.loadTestsFromTestCase(Case) for Case in Cases_)


def tearDownModule():
    TestTwoArms.tearDownModule()
    shutil.rmtree(Scratch, ignore_errors=True)


if __name__ == "__main__":
    Loader = unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    Result = unittest.TextTestRunner(verbosity=2).run(unittest.TestSuite(Loader.loadTestsFromTestCase(Case) for Case in Cases_))
    tearDownModule()
    raise SystemExit(not Result.wasSuccessful())
