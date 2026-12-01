"""Two arms on one cart (2026-11-17): the second arm's own controller (SecondArmController), the two arms checked against
each other, one moving at a time, and the bridge routing commands and state by arm. Offline: fake motor buses, fake port
listings, a scratch folder for the second arm's files; no serial port, camera or live bridge is touched.

Limits    the primary arm's limits carried to the second through the two zero poses keep each joint's angles (the pan
          mirrored for the other mount) and each arc's direction, which the joint angles depend on.
Gates     the second arm takes joint-level commands only; nothing moves it before its zero pose is recorded and its
          servos' Position Correction reads 0; Home needs its own saved Home; its files are its own.
Connect   only on a click, only on its own adapter (found by USB serial), never the right arm's; it joins the right arm's
          connect only once set up (its servos surveyed clean, kept across restarts; its zero pose; its mount), only
          beside the connected right arm, and by itself never after a Disconnect or from another device.
Peers     each arm's collision world holds the other where it stands; one arm moves at a time; a route stops holding
          when the other arm moves; a route planned while the other moved does not start; faults stay per arm.
Bridge    commands go to the arm they name; the state carries "arms"; the emergency stop coasts both.

Run:  python TestTwoArms.py
"""
import json
import os
import shutil
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

os.environ.setdefault("SO101_DEPTH_CAMERA", "0")
os.environ.setdefault("SO101_RECORDER", "0")
Scratch = Path(tempfile.mkdtemp(prefix="TestTwoArms"))
os.environ.setdefault("SO101_REMOTE_PASSWORD_FILE", str(Scratch / "RemotePassword.json"))
os.environ.setdefault("SO101_CONNECT_INTENT_FILE", str(Scratch / "ConnectIntent.json"))

import ArmPorts  # noqa: E402
import BasketCollision as Collision  # noqa: E402
import bridge_server as Bridge  # noqa: E402
from TestSafety import LocalClient, MakeController  # noqa: E402
from test_bridge_home import FakeBus  # noqa: E402

Names = Bridge.MOTOR_NAMES
RightSerial, LeftSerial = "5AE6083452", "5AE6085304"
Hub = [SimpleNamespace(device=Device, serial_number=Serial, vid=0x1A86, pid=0x55D3, description="CH343", location=None)
       for Device, Serial in (("COM4", RightSerial), ("COM3", LeftSerial))]
# A right-arm pose that only the left arm (at its mirrored Home) is in the way of (found by a grid search over pan, lift
# and elbow: clear of the basket and body, refused with the left arm there).
IntoTheLeftArm = {"shoulder_pan": -120.0, "shoulder_lift": 100.0, "elbow_flex": 80.0}


class ConnectingBus(FakeBus):
    def connect(Self):
        Self.is_connected = True

    def configure_motors(Self, acceleration: int = 0, goal_speed: int = 0) -> None:
        super().configure_motors(acceleration, goal_speed)
        Self.torque_enabled = True


def Folder(Name: str) -> Path:
    Path_ = Scratch / Name
    if Path_.exists():
        shutil.rmtree(Path_)
    Path_.mkdir(parents=True)
    return Path_


def RecordedAlignment(Reference: int = 2048) -> dict:
    """A recorded zero pose for the second arm: the primary arm's directions, its own reference."""
    Primary = json.loads((Bridge.BACKEND_ROOT / "CadAlignment.json").read_text(encoding="utf-8"))
    return {**Primary, "Version": 1, "Verified": True, "ReferenceRaw": dict.fromkeys(Names, Reference),
            "AnchorRaw": dict.fromkeys(Names, Reference)}


def MirroredHome(Right) -> dict[str, int]:
    """The right arm's Home as the left arm stands it (MapArmLimits' rule: shifted, the pan mirrored)."""
    Home, Reference = Right.home_preset, Right.arm_geometry["CadAlignment"]["ReferenceRaw"]
    return {Name: ((2048 - (Home[Name] - Reference[Name])) if Name == "shoulder_pan" else (Home[Name] - Reference[Name] + 2048))
            % 4096 for Name in Names}


def MakeLeft(Name="left", Recorded=True, Connected=True, Offsets=0, MountOk=True):
    """A second arm on a fake bus in a scratch folder, standing at the right arm's Home mirrored: its zero pose recorded
    (Recorded), its mount confirmed (MountOk), its servos surveyed at connect (Offsets; windows cleared)."""
    Data = Folder(Name)
    if Recorded:
        (Data / "CadAlignment.json").write_text(json.dumps(RecordedAlignment()), encoding="utf-8")
    Left = Bridge.SecondArmController(Name, {"Data": str(Data), "Mount": "Left", "Label": "left arm"})
    Left.RouteResumeThreaded = False
    Left.MountVerified = MountOk
    if Connected:
        Bus = FakeBus()
        Left.bus, Left.port, Left.torque_enabled = Bus, "COM3", True
        Bus.torque_enabled = True
        Pose = MirroredHome(Bridge.BridgeController())
        for Joint, Servo in Left.servos.items():
            Bus.position[Joint] = Pose[Joint]
        Bus.configure_motors()
        Left.ServoOffsets = dict.fromkeys(Names, Offsets)
        Left.ServoAngleLimits = dict.fromkeys(Names, (0, 4095))
        Left.refresh()
        Bus.writes.clear()
        return Left, Bus
    return Left, None


def Pair():
    """The right arm (TestSafety's: the real planner on a fake bus) and the left, each the other's peer."""
    Right, RightBus = MakeController()
    Left, LeftBus = MakeLeft()
    Right.PeerSource = lambda: [Left]
    Left.PeerSource = lambda: [Right]
    return Right, RightBus, Left, LeftBus


def Pose(Arm, Bus, Angles):
    """Stand Arm at these IK angles (the rest as they are)."""
    for Joint, Angle in Angles.items():
        Servo = Arm.servos[Joint]
        Raw = Arm._ik_raw_from_angle(Servo, Angle)
        Bus.position[Joint] = Servo.present_raw = Servo.target_raw = Raw
    Arm.refresh()


class LimitTests(unittest.TestCase):
    def TestCarriedLimitsKeepEachJointsAnglesAndArcDirection(Self):
        Right = Bridge.BridgeController()
        Left, _ = MakeLeft(Connected=False)
        for Joint in Names:
            R, L = Right.servos[Joint], Left.servos[Joint]
            Self.assertEqual(L.arc_inverted, R.arc_inverted, Joint)
            Self.assertEqual(Right._arc_span(R), Left._arc_span(L), Joint)
            Ends = [Right._ik_angle_from_raw(R, Raw) for Raw in (R.range_min, R.range_max)]
            Carried = [Left._ik_angle_from_raw(L, Raw) for Raw in (L.range_min, L.range_max)]
            if Joint in Bridge.MirroredLimitJoints:
                Self.assertEqual(sorted(round(-Each, 6) for Each in Ends), sorted(round(Each, 6) for Each in Carried), Joint)
            else:
                Self.assertEqual([round(Each, 6) for Each in Ends], [round(Each, 6) for Each in Carried], Joint)

    def TestAPoseMeansTheSameAnglesOnBothArms(Self):
        # The left arm at the right arm's Home carried over (pan mirrored) reads the same joint angles, the pan negated.
        Right = Bridge.BridgeController()
        Left, _ = MakeLeft(Connected=False)
        Home = MirroredHome(Right)
        for Joint in Names:
            Was = Right._ik_angle_from_raw(Right.servos[Joint], Right.home_preset[Joint])
            Is = Left._ik_angle_from_raw(Left.servos[Joint], Home[Joint])
            Self.assertAlmostEqual(Is, -Was if Joint == "shoulder_pan" else Was, places=6, msg=Joint)

    def TestItsOwnLimitsWinJointByJoint(Self):
        Left, _ = MakeLeft(Connected=False)
        (Left.DataFolder / "gui_limits.json").write_text(json.dumps(
            {"motor_raw_limits": {"elbow_flex": {"min": 100, "max": 200, "arc_inverted": False}}}), encoding="utf-8")
        Left.gui_limits = Bridge._load_json(Left.limits_path)
        Left._reload_persistent_data()
        Self.assertEqual((Left.servos["elbow_flex"].range_min, Left.servos["elbow_flex"].range_max), (100, 200))
        Self.assertEqual(Left.ArmState()["servos"]["elbow_flex"]["limits"], "own")
        Self.assertEqual(Left.ArmState()["servos"]["wrist_flex"]["limits"], "derived")

    def TestMapArmLimitsWrapsAndMirrors(Self):
        Limits = {"shoulder_pan": {"min": 4000, "max": 100, "arc_inverted": False},
                  "gripper": {"min": 10, "max": 10}}  # an empty arc stays out
        Self.assertEqual(Bridge.MapArmLimits(Limits, {"shoulder_pan": 0}, {"shoulder_pan": 50}, Mirror=False),
                         {"shoulder_pan": (4050, 150, False)})
        # Offsets -96..+100 from the zero pose, reflected: -100..+96, the same way round.
        Self.assertEqual(Bridge.MapArmLimits(Limits, {"shoulder_pan": 0}, {"shoulder_pan": 50}, Mirror=True),
                         {"shoulder_pan": (4046, 146, False)})


class GateTests(unittest.TestCase):
    def TestOnlyJointLevelCommandsRunOnTheSecondArm(Self):
        Left, Bus = MakeLeft()
        # Its tip moves (send_ik, set_target, toggle_elbow) are TestArmIk's (ArmIkVersion, 2026-11-18).
        for Command in ("set_gui_angle", "hand_guide", "hand_guide_calibrate", "nonsense"):
            Ok, Text = Left.handle_command({"type": Command, "arm": "left"})
            Self.assertFalse(Ok, Command)
            Self.assertIn("is not available on the left arm", Text)
        Ok, Text = Left.handle_command({"type": "move_servo", "name": "elbow_flex", "raw": 1000, "scene_id": "x"})
        Self.assertIn("Measured scenes are the primary arm's", Text)
        Self.assertFalse(Bus.writes)

    def TestNothingMovesItBeforeItsZeroPoseIsRecorded(Self):
        Left, Bus = MakeLeft(Recorded=False)
        Self.assertTrue(Left.arm_geometry["CadAlignment"]["Placeholder"])
        for Message in ({"type": "move_servo", "name": "elbow_flex", "raw": 1000}, {"type": "go_home"}):
            Ok, Text = Left.handle_command(Message)
            Self.assertFalse(Ok)
            Self.assertIn("no recorded zero pose", Text)
        Self.assertFalse(Bus.writes)
        Self.assertIn("no recorded zero pose", Left.ArmState()["motion_gate"])
        # Hold, Coast and Stop work all the same.
        Self.assertTrue(Left.handle_command({"type": "toggle_torque", "enable": False})[0])
        Self.assertFalse(Left.torque_enabled)
        Self.assertTrue(Left.handle_command({"type": "toggle_torque", "enable": True})[0])
        Self.assertTrue(Left.torque_enabled)
        Self.assertTrue(Left.handle_command({"type": "stop_motion"})[0])

    def TestNothingMovesItWithANonzeroPositionCorrection(Self):
        Left, Bus = MakeLeft(Offsets=85)
        Ok, Text = Left.handle_command({"type": "move_servo", "name": "elbow_flex", "raw": 1000})
        Self.assertFalse(Ok)
        Self.assertIn("nonzero Position Correction (register 31: shoulder pan 85", Text)
        Left.ServoOffsets["wrist_roll"] = None
        Left.ServoOffsets.update(dict.fromkeys([Joint for Joint in Names if Joint != "wrist_roll"], 0))
        Self.assertIn("could not be read on wrist roll", Left.handle_command({"type": "go_home"})[1])
        Self.assertFalse(Bus.writes)

    def TestHomeWaitsForItsOwnSavedHomeAndItsFilesAreItsOwn(Self):
        Left, Bus = MakeLeft()
        PrimaryHome = (Bridge.BACKEND_ROOT / "home_preset.json").read_text(encoding="utf-8")
        Ok, Text = Left.handle_command({"type": "go_home"})
        Self.assertFalse(Ok)
        Self.assertIn("no saved Home yet", Text)
        Self.assertTrue(Left.handle_command({"type": "set_home"})[0])
        Self.assertTrue((Left.DataFolder / "home_preset.json").is_file())
        Self.assertTrue(Left.ArmState()["home_saved"])
        Self.assertEqual((Bridge.BACKEND_ROOT / "home_preset.json").read_text(encoding="utf-8"), PrimaryHome)
        Self.assertIsNone(Left.MotionGate("go_home"))

    def TestRecordingItsZeroPoseWritesItsOwnFileAndUnlocksIt(Self):
        Left, Bus = MakeLeft(Recorded=False)
        Primary = (Bridge.BACKEND_ROOT / "CadAlignment.json").read_text(encoding="utf-8")
        Self.assertFalse(Left.handle_command({"type": "capture_cad_reference", "confirmed": True})[0], "not while holding")
        Self.assertTrue(Left.handle_command({"type": "toggle_torque", "enable": False})[0])
        Self.assertFalse(Left.handle_command({"type": "capture_cad_reference"})[0], "only once confirmed")
        Bus.writes.clear()  # (the Coast's own writes)
        Ok, Text = Left.handle_command({"type": "capture_cad_reference", "confirmed": True})
        Self.assertTrue(Ok, Text)
        Saved = json.loads((Left.DataFolder / "CadAlignment.json").read_text(encoding="utf-8"))
        Self.assertNotIn("Placeholder", Saved)
        Self.assertEqual(Saved["ReferenceRaw"], {Joint: Servo.present_raw for Joint, Servo in Left.servos.items()})
        Self.assertTrue(Left.ZeroPoseRecorded())
        Self.assertEqual((Bridge.BACKEND_ROOT / "CadAlignment.json").read_text(encoding="utf-8"), Primary)
        Self.assertIsNone(Left.MotionGate("move_servo"))
        Self.assertEqual(Bus.writes, [], "recording reads only")


class ConnectTests(unittest.TestCase):
    def setUp(Self):
        Self.Left, _ = MakeLeft(Connected=False)
        Self.Opened = []

        def MakeBus(Port):
            Bus = ConnectingBus()
            Pose = MirroredHome(Bridge.BridgeController())
            for Joint in Names:
                Bus.position[Joint] = Pose[Joint]
            Bus.registers.update({("Position_Offset", Joint): 0 for Joint in Names})
            Bus.registers.update({("Max_Position_Limit", Joint): 4095 for Joint in Names})
            Self.Opened.append(Port)
            return Bus
        for Patcher in (patch.object(Bridge, "_make_bus", MakeBus), patch.object(ArmPorts, "ComPorts", lambda: list(Hub))):
            Patcher.start()
            Self.addCleanup(Patcher.stop)

    def TestItNeverConnectsByItself(Self):
        Ok, Text = Self.Left.handle_command({"type": "connect", "port": "COM3"})
        Self.assertFalse(Ok)
        Self.assertIn("connects only when its Connect button is pressed", Text)
        Self.assertEqual(Self.Opened, [])

    def TestAClickConnectsItsOwnAdapterFoundByUsbSerial(Self):
        Ok, Text = Self.Left.handle_command({"type": "connect", "explicit": True, "arm": "left"})
        Self.assertTrue(Ok, Text)
        Self.assertEqual(Self.Opened, ["COM3"])
        Self.assertEqual(Self.Left.ServoOffsets, dict.fromkeys(Names, 0))

    def TestNeverTheRightArmsPortNorAStranger(Self):
        Ok, Text = Self.Left.handle_command({"type": "connect", "explicit": True, "port": "COM4"})
        Self.assertFalse(Ok)
        Self.assertIn("COM4 is the right arm (USB serial 5AE6083452), not the left arm", Text)
        Ok, Text = Self.Left.handle_command({"type": "connect", "explicit": True, "port": "COM9"})
        Self.assertIn("COM9 is not the left arm's adapter", Text)
        Self.assertEqual(Self.Opened, [])

    def TestUnpluggedSaysSo(Self):
        with patch.object(ArmPorts, "ComPorts", lambda: [Hub[0]]):
            Ok, Text = Self.Left.handle_command({"type": "connect", "explicit": True})
        Self.assertFalse(Ok)
        Self.assertIn("adapter (USB serial 5AE6085304) is not plugged in", Text)

    # Two arms by default (2026-11-17): the page's Connect takes the left arm along ("with_primary") once it is set up.

    def Join(Self, Explicit=False):
        return Self.Left.handle_command({"type": "connect", "arm": "left", "with_primary": True, **({"explicit": True} if Explicit else {})})

    def TestItJoinsTheRightArmsConnectOnlyOnceSetUpAndNeverAfterADisconnect(Self):
        Left = Self.Left
        Right, _ = MakeController()
        Left.PeerSource = lambda: [Right]
        Ok, Text = Self.Join()
        Self.assertFalse(Ok)
        Self.assertIn("not set up yet (servo survey)", Text)
        Self.assertEqual(Self.Opened, [], "never surveyed: nothing connects it but its own Connect")
        # Its own Connect surveys it; the survey is kept in its folder.
        Self.assertTrue(Left.handle_command({"type": "connect", "explicit": True})[0])
        Survey = json.loads((Left.DataFolder / "Survey.json").read_text(encoding="utf-8"))
        Self.assertEqual((Survey["Missing"], Survey["Offsets"]), ([], dict.fromkeys(Names, 0)))
        Self.assertEqual(Left.SetupNeeds(), [])
        Self.assertEqual(Left.ArmState()["setup"]["ready"], True)
        # Disconnected (on purpose): still set up, but no automatic connect takes it; a Connect click does.
        Self.assertTrue(Left.handle_command({"type": "disconnect"})[0])
        State = Left.ArmState()
        Self.assertEqual((State["setup"]["ready"], State["disconnected_on_purpose"]), (True, True))
        Ok, Text = Self.Join()
        Self.assertFalse(Ok)
        Self.assertIn("disconnected on purpose", Text)
        # Only alongside the right arm.
        Right.bus.is_connected = False
        Ok, Text = Self.Join(Explicit=True)
        Self.assertFalse(Ok)
        Self.assertIn("connect that arm first", Text)
        Right.bus.is_connected = True
        Ok, Text = Self.Join(Explicit=True)
        Self.assertTrue(Ok, Text)
        Self.assertFalse(Left.ArmState()["disconnected_on_purpose"], "a Connect click clears it")
        # Set up and not disconnected on purpose: the page's automatic connect takes it along.
        Left.disconnect()
        Ok, Text = Self.Join()
        Self.assertTrue(Ok, Text)
        Self.assertEqual(Self.Opened, ["COM3"] * 3)
        # From another device: only a click.
        Left.disconnect()
        Ok, Text = Left.handle_command({"type": "connect", "arm": "left", "with_primary": True}, Access="password")
        Self.assertFalse(Ok)

    def TestItsSetupNeedsItsServosZeroPoseAndMountAndSurvivesARestart(Self):
        Left = Self.Left
        Right, _ = MakeController()
        Left.PeerSource = lambda: [Right]
        Left.MountVerified = False
        Self.assertEqual(Left.SetupNeeds(), ["servo survey", "mount"])
        Self.assertTrue(Left.handle_command({"type": "connect", "explicit": True})[0])
        Self.assertEqual(Left.SetupNeeds(), ["mount"])
        Self.assertFalse(Self.Join(Explicit=True)[0], "not while its mount is unconfirmed")
        Left.disconnect()
        # A bridge restart: the survey comes back from its folder, the mount from Mount.json.
        Self.assertTrue(Left.ConfirmMount(True)[0])
        Again = Bridge.SecondArmController("left", {"Data": str(Left.DataFolder), "Mount": "Left", "Label": "left arm"})
        Self.assertIsNotNone(Again.LastSurvey)
        Self.assertEqual(Again.SetupNeeds(), [])
        Unrecorded, _ = MakeLeft(Name="unrecordedsetup", Recorded=False, Connected=False)
        Self.assertIn("zero pose", Unrecorded.SetupNeeds())

    def TestNonzeroOffsetsOrMissingServosKeepItFromJoining(Self):
        Left = Self.Left
        Right, _ = MakeController()
        Left.PeerSource = lambda: [Right]
        Original = Bridge._make_bus

        def Offset(Port):
            Bus = Original(Port)
            Bus.registers[("Position_Offset", "shoulder_pan")] = 85
            return Bus
        with patch.object(Bridge, "_make_bus", Offset):
            Self.assertTrue(Left.handle_command({"type": "connect", "explicit": True})[0], "its own Connect: it holds, moves wait")
        Self.assertEqual(Left.SetupNeeds(), ["servo offsets not 0"])
        Self.assertIn("shoulder pan 85", Left.ArmState()["setup"]["servos"])
        Left.disconnect()
        Ok, Text = Self.Join(Explicit=True)
        Self.assertFalse(Ok)
        Self.assertIn("servo offsets not 0", Text)

        class PartialBus(ConnectingBus):
            def connect(Bus):
                raise RuntimeError("Missing: shoulder_pan (id 1), shoulder_lift (id 2), elbow_flex (id 3)")
        with patch.object(Bridge, "_make_bus", lambda Port: PartialBus()):
            Self.assertFalse(Left.handle_command({"type": "connect", "explicit": True})[0])
        Self.assertEqual(Left.SetupNeeds(), ["missing servos 1-3"])
        Self.assertIn("servos 1-3 did not answer", Left.ArmState()["setup"]["servos"])
        Self.assertEqual(Bridge._IdRuns([1, 3]), "1, 3")
        Self.assertEqual(Bridge._IdRuns([5, 1, 2, 3, 6]), "1-3, 5, 6")


class PeerTests(unittest.TestCase):
    def setUp(Self):
        Self.Right, Self.RightBus, Self.Left, Self.LeftBus = Pair()

    def TestEachArmsWorldHoldsTheOtherWhereItStands(Self):
        Right, Left = Self.Right, Self.Left
        Self.assertIsNone(Left.CollisionWorld(Scene=False).PoseReason(Left._current_ik_angles()), "the left arm's Home is clear")
        Pose(Right, Self.RightBus, IntoTheLeftArm)
        Angles = Right._current_ik_angles()
        Reason = Right.CollisionWorld().PoseReason(Angles)
        Self.assertIsNotNone(Reason)
        Self.assertIn("left arm", Reason)
        # The left arm disconnected: the same pose is clear (as with one arm, unchanged).
        Left.bus.is_connected = False
        Self.assertIsNone(Right.CollisionWorld().PoseReason(Angles))
        Self.assertNotIn("OtherArmBoxes", Right.CollisionFrame())
        Self.assertNotIn("PeerArms", Right.CollisionFrame())

    def TestTheOtherArmsBoxesSitOnItsMount(Self):
        Angles = self_angles = Self.Left._current_ik_angles()
        Same = Collision.OtherArmBoxes(Self.Left.arm_geometry, self_angles, "Left", "Left")
        Shifted = Collision.OtherArmBoxes(Self.Left.arm_geometry, Angles, "Right", "Left")
        Shift = (Collision.Np.array(Collision.Model["Mounts"]["Left"]["PanCm"]) - Collision.Model["Mounts"]["Right"]["PanCm"])
        for A, B in zip(Same, Shifted):
            Collision.Np.testing.assert_allclose(Collision.Np.array(B["bounds"]) - A["bounds"], [Shift, Shift], atol=1e-9)
        # An arm checked against itself standing where it is must be refused: the boxes are where the arm is.
        Frame = Self.Left.ArmFrame()
        Frame["OtherArmBoxes"] = Same
        Self.assertIn("other arm", Collision.CollisionWorld(Self.Left.arm_geometry, Frame).PoseReason(Angles))

    def TestOneArmMovesAtATime(Self):
        """The fallback (Arms.json "Motion": "one-at-a-time"); both at once is TestTwoArmConcurrent's."""
        Right, Left = Self.Right, Self.Left
        for Arm in (Right, Left):
            Arm.ArmsConfig = {**Arm.ArmsConfig, "Motion": "one-at-a-time"}
        Left.servos["elbow_flex"].command_raw = Left.servos["elbow_flex"].present_raw + 50  # streaming
        Ok, Text = Right.move_servo("shoulder_pan", Right.servos["shoulder_pan"].present_raw + 40)
        Self.assertFalse(Ok)
        Self.assertIn("the left arm is moving or about to. One arm moves at a time", Text)
        Left.servos["elbow_flex"].command_raw = None
        Token = object()
        Right.MotionsStarting.add(Token)  # the right arm planning a move
        Ok, Text = Left.handle_command({"type": "move_servo", "name": "elbow_flex", "raw": Left.servos["elbow_flex"].present_raw + 40})
        Self.assertFalse(Ok)
        Self.assertIn("the right arm is moving or about to", Text)
        Right.MotionsStarting.discard(Token)
        Ok, Text = Right.move_servo("shoulder_pan", Right.servos["shoulder_pan"].present_raw + 40)
        Self.assertTrue(Ok, Text)
        Self.assertIsNotNone(Right.MotionRoute)
        Self.assertEqual(set(Right.MotionRoute["Peers"]), {"left"})

    def TestTheSecondArmMovesOnItsOwnBus(Self):
        Left, Bus = Self.Left, Self.LeftBus
        Before = list(Self.RightBus.writes)
        Ok, Text = Left.handle_command({"type": "move_servo", "name": "elbow_flex", "raw": Left.servos["elbow_flex"].present_raw + 40})
        Self.assertTrue(Ok, Text)
        Self.assertIsNotNone(Left.MotionRoute)
        Self.assertTrue(Bus.writes)
        Self.assertEqual(Self.RightBus.writes, Before, "nothing reached the right arm's bus")

    def TestARouteStopsHoldingWhenTheOtherArmMoves(Self):
        Right, Left = Self.Right, Self.Left
        Ok, Text = Right.move_servo("shoulder_pan", Right.servos["shoulder_pan"].present_raw + 200)
        Self.assertTrue(Ok, Text)
        Right.CheckMotionRoute()
        Self.assertIsNotNone(Right.MotionRoute, "the left arm standing still: the route goes on")
        Servo = Left.servos["elbow_flex"]
        Servo.present_raw = (Servo.present_raw + Bridge.PeerToleranceRaw + 6) % 4096  # pushed by hand, or sagging
        Right.CheckMotionRoute()
        Self.assertIsNone(Right.MotionRoute)
        Self.assertTrue(Right.torque_enabled, "holding, not coasting")
        Self.assertIsNone(Right.MotionFault)
        Self.assertIn("the left arm moved (elbow flex 30 steps) during the route", Right.status)

    def TestARouteStopsWhenTheOtherArmIsConnectedOrDropsItsFeedback(Self):
        Right, Left = Self.Right, Self.Left
        Left.bus.is_connected = False
        Self.assertTrue(Right.move_servo("shoulder_pan", Right.servos["shoulder_pan"].present_raw + 200)[0])
        Left.bus.is_connected = True
        Right.CheckMotionRoute()
        Self.assertIsNone(Right.MotionRoute)
        Self.assertIn("the left arm was connected during the route", Right.status)
        Self.assertTrue(Right.move_servo("shoulder_pan", Right.servos["shoulder_pan"].present_raw + 200)[0])
        # Aaran 2026-11-18 ("TS DOES NOT MATTER"): the other arm's feedback dropping out neither stops a route nor
        # refuses a move; the route is checked against its last known pose.
        Left.servos["wrist_flex"].FeedbackOk = False
        Right.CheckMotionRoute()
        Self.assertIsNotNone(Right.MotionRoute, "the route keeps running through the left arm's dropout")
        Right.StopMotion("test: end the route")
        Ok, Text = Right.move_servo("shoulder_pan", Right.servos["shoulder_pan"].present_raw + 40)
        Self.assertTrue(Ok, Text)

    def TestARoutePlannedWhileTheOtherArmMovedDoesNotStart(Self):
        Right, Left = Self.Right, Self.Left
        with Right.lock:
            Snapshot = Right.PlanningSnapshot()
        Self.assertIsNone(Right.PeerPlanRefusal(Snapshot))
        Left.servos["shoulder_pan"].present_raw += Bridge.PeerToleranceRaw + 1
        Self.assertIn("the left arm moved (shoulder pan 25 steps) while this route planned", Right.PeerPlanRefusal(Snapshot))

    @staticmethod
    def OffHome(Arm, Bus, Steps=80):
        """Stand Arm a little off its Home (the wrist roll turned Steps), so Home has a route to fly."""
        Servo = Arm.servos["wrist_roll"]
        Bus.position["wrist_roll"] = Servo.present_raw = Servo.target_raw = Arm._clamp_raw(Servo, Servo.present_raw + Steps)
        Bus.write("Goal_Position", "wrist_roll", Servo.present_raw)
        Arm.refresh()
        Bus.writes.clear()

    def TestHomePlannedAheadIsUsedOnlyWhileTheOtherArmStandsWhereItWasPlanned(Self):
        """Home's route planned ahead (PrePlanHome) was planned against where the other arm stood. Still there: the press
        starts it at once, watched against that pose. Moved since: the press plans afresh beside where it stands now,
        as it always did, instead of being refused for the plan made ahead."""
        Right, Left = Self.Right, Self.Left
        Self.OffHome(Right, Self.RightBus)
        Self.assertTrue(Right.PrePlanHome()["ok"])
        Self.assertTrue(Right.PrePlanHome()["cached"])
        Ok, Text = Right.go_home()
        Self.assertTrue(Ok, Text)
        Self.assertIsNotNone(Right.MotionRoute["PrePlanSeconds"])
        Self.assertEqual(set(Right.MotionRoute["Peers"]), {"left"})
        # The left arm pushed (or sagging) past its tolerance after the pre-plan.
        Right, RightBus, Left, _ = Pair()
        Self.OffHome(Right, RightBus)
        Self.assertTrue(Right.PrePlanHome()["ok"])
        Servo = Left.servos["elbow_flex"]
        Servo.present_raw = (Servo.present_raw + Bridge.PeerToleranceRaw + 6) % 4096
        Again = Right.PrePlanHome()
        Self.assertTrue(Again["ok"], Again)
        Self.assertFalse(Again["cached"], "asked again, it is planned again beside where the left arm stands now")
        Servo.present_raw = (Servo.present_raw + Bridge.PeerToleranceRaw + 6) % 4096
        with patch.object(Bridge.BridgeController, "PlanHomeRoute", autospec=True,
                          side_effect=Bridge.BridgeController.PlanHomeRoute) as Planned:
            Ok, Text = Right.go_home()
        Self.assertTrue(Ok, Text)
        Self.assertEqual(Planned.call_count, 1)
        Self.assertIsNone(Right.MotionRoute.get("PrePlanSeconds"))
        Self.assertEqual(Right.MotionRoute["Peers"]["left"]["Raw"]["elbow_flex"], Servo.present_raw)
        # No Home is planned ahead beside an arm that is moving or about to.
        Right, RightBus, Left, _ = Pair()
        Self.OffHome(Right, RightBus)
        Left.servos["elbow_flex"].command_raw = Left.servos["elbow_flex"].present_raw + 50  # streaming
        Self.assertIn("another arm is moving", Right.PrePlanHome()["skipped"])
        Self.assertEqual(Right.PrePlans, [])

    def TestTheSecondArmsHomeIsPlannedAheadOnceItHasASavedHome(Self):
        Left, Bus = Self.Left, Self.LeftBus
        Skipped = Left.PrePlanHome()
        Self.assertFalse(Skipped["ok"])
        Self.assertIn("no saved Home yet", Skipped["skipped"])
        Self.assertEqual(Left.PrePlans, [])
        Self.assertTrue(Left.handle_command({"type": "set_home"})[0])
        Self.OffHome(Left, Bus)
        Before = list(Self.RightBus.writes)
        Self.assertTrue(Left.PrePlanHome()["ok"])
        Self.assertEqual(Bus.writes, [], "planning ahead writes nothing")
        Self.assertEqual(Self.Right.PrePlans, [], "its pre-plan is its own")
        Ok, Text = Left.handle_command({"type": "go_home"})
        Self.assertTrue(Ok, Text)
        Self.assertIsNotNone(Left.MotionRoute["PrePlanSeconds"])
        Self.assertEqual(Left.MotionRoute["Path"][-1]["wrist_roll"], Left.home_preset["wrist_roll"])
        Self.assertEqual(Self.RightBus.writes, Before, "nothing reached the right arm's bus")
        # The page names the arm (POST /home/preplan): each arm plans its own.
        with patch.object(Bridge, "controller", Self.Right), patch.object(Bridge, "SecondArms", {"left": Left}), \
                patch.object(Self.Right, "PrePlanHome", return_value={"ok": True, "arm": "right"}), \
                patch.object(Left, "PrePlanHome", return_value={"ok": True, "arm": "left"}):
            Client = LocalClient()
            Self.assertEqual(Client.post("/home/preplan", json={"arm": "left"}).json()["arm"], "left")
            Self.assertEqual(Client.post("/home/preplan", json={}).json()["arm"], "right")
            Self.assertFalse(Client.post("/home/preplan", json={"arm": "third"}).json()["ok"])

    def TestAnUncalibratedOtherArmIsNotCheckedAndTheRouteSaysSo(Self):
        # Aaran 2026-11-18: refuse only when sure it collides. Where an arm with no recorded zero pose stands is unknown:
        # the route runs unchecked against it, with a warning (it refused every move before).
        Right = Self.Right
        Left, _ = MakeLeft(Name="uncalibrated", Recorded=False)
        Right.PeerSource = lambda: [Left]
        Ok, Text = Right.move_servo("shoulder_pan", Right.servos["shoulder_pan"].present_raw + 40)
        Self.assertTrue(Ok, Text)
        Self.assertIn("Warning: the left arm has no recorded zero pose", Text)
        Self.assertNotIn("PeerArms", Right.CollisionFrame(), "not in the world: where it stands is unknown")
        Right.StopMotion("test: end the route")
        Left.bus.is_connected = False
        Ok, Text = Right.move_servo("shoulder_pan", Right.servos["shoulder_pan"].present_raw + 40)
        Self.assertTrue(Ok, Text)
        Self.assertNotIn("Warning", Text)

    def TestAHoldCorrectionVerdictIsNotReusedOnceTheOtherArmMoved(Self):
        Right, Left = Self.Right, Self.Left
        Self.assertTrue(Right.HoldReturnClear())
        Key = Right.HoldReturnCache[0]
        Left.servos["elbow_flex"].present_raw += 40
        Right.HoldReturnClear()
        Self.assertNotEqual(Right.HoldReturnCache[0], Key, "judged again beside where the left arm stands now")
        Right.PeerSource = None
        Right.HoldReturnClear()
        Self.assertEqual(len(Right.HoldReturnCache[0]), len(Names), "one arm: the key it always had")

    def TestFaultsAndTripsStayWithTheirArm(Self):
        Right, Left = Self.Right, Self.Left
        Left.LatchMotionFault("left arm test fault", Joint="elbow_flex")
        Left.TripsToAcknowledge["wrist_roll"] = {"joint": "wrist_roll", "cause": "stall", "reason": "test", "where": "x",
                                                  "present_raw": 1, "target_raw": 2, "at_s": 0}
        Self.assertTrue(Left.MotionFault)
        Self.assertIsNone(Right.MotionFault)
        Self.assertEqual(Right.TripsToAcknowledge, {})
        Ok, Text = Right.move_servo("shoulder_pan", Right.servos["shoulder_pan"].present_raw + 40)
        Self.assertTrue(Ok, Text)
        Self.assertIn("test fault", Left.ArmState()["motion_fault"])
        Self.assertEqual(Left.ArmState()["protection"]["acknowledge"][0]["joint"], "wrist_roll")


class BridgeTests(unittest.TestCase):
    def setUp(Self):
        Self.Right, Self.RightBus, Self.Left, Self.LeftBus = Pair()
        for Patcher in (patch.object(Bridge, "controller", Self.Right), patch.dict(Bridge.SecondArms, {"left": Self.Left}, clear=True)):
            Patcher.start()
            Self.addCleanup(Patcher.stop)

    def TestTheRunningServerWiresEveryArmToTheOthers(Self):
        # The module's own arms (Arms.json): the left arm is a SecondArmController with the primary as its peer.
        Self.assertIsInstance(Bridge.SecondArms.get("left"), Bridge.SecondArmController)

    def TestALimpArmStaysOutOfSkillsInsteadOfBlockingThem(Self):
        """Aaran 2026-11-18: Qwen + Skills said "not ready" because the left arm was connected but limp."""
        Ok, Text = Bridge.RunArmCommand({"type": "toggle_torque", "enable": False, "arm": "left"})
        Self.assertTrue(Ok, Text)
        Self.assertTrue(Self.Right.torque_enabled)
        Self.assertNotIn("hold the left arm (torque on)", Bridge.SkillNeeds())
        Arms = Bridge.SkillArms()
        Self.assertIsInstance(Arms, dict)
        Self.assertEqual(sorted(Arms), ["right"], "Qwen is offered only the holding arm")
        Self.Right.torque_enabled = False
        Self.assertIn("hold the right arm (torque on)", Bridge.SkillNeeds())
        Self.assertIn("hold the left arm (torque on)", Bridge.SkillNeeds())
        Self.assertIsInstance(Bridge.SkillArms(), str)

    def TestCommandsGoToTheArmTheyName(Self):
        Ok, Text = Bridge.RunArmCommand({"type": "toggle_torque", "enable": False, "arm": "left"})
        Self.assertTrue(Ok, Text)
        Self.assertFalse(Self.Left.torque_enabled)
        Self.assertTrue(Self.Right.torque_enabled, "the right arm still holds")
        Self.assertFalse(Bridge.RunArmCommand({"type": "toggle_torque", "arm": "middle"})[0])
        Self.assertIn("No arm 'middle'", Bridge.RunArmCommand({"type": "toggle_torque", "arm": "middle"})[1])
        Ok, Text = Self.Right.handle_command({"type": "toggle_torque", "enable": False, "arm": "left"})
        Self.assertFalse(Ok)
        Self.assertTrue(Self.Right.torque_enabled, "the primary never runs another arm's command")

    def TestTheStateCarriesTheOtherArms(Self):
        State = Bridge.StateMessage()
        Self.assertEqual(State["two_arm_version"], Bridge.TwoArmVersion)
        Arm = State["arms"]["left"]
        Self.assertTrue(Arm["connected"])
        Self.assertEqual(set(Arm["servos"]), set(Names))
        Self.assertEqual(Arm["mount"], "Left")
        Self.assertTrue(Arm["mount_verified"], "the fixture's mount is confirmed (TestTwoArmSafety: unconfirmed refuses)")
        Self.assertEqual(Arm["servo_angle_limits"]["elbow_flex"], [0, 4095])
        Self.assertIsNone(Arm["motion_gate"])
        Self.assertIsInstance(Arm["servos"]["elbow_flex"]["angle_deg"], float)
        Self.assertNotIn("arms", Self.Right.state_snapshot(), "the primary arm's own state is as it was")

    def TestThe3dViewGetsItsPoseOnlyWhileItIsKnown(Self):
        """The page's 3D view poses the left arm from "urdf_deg" (the CAD model's joint angles through its own zero
        pose: the same pose its collision boxes use), only while it is connected, recorded and fresh."""
        Left = Self.Left
        Urdf = Bridge.StateMessage()["arms"]["left"]["urdf_deg"]
        Expected = Bridge.Cad.ToUrdf(Left._current_ik_angles(), Left.arm_geometry["CadAlignment"])
        for Joint in Names:
            Self.assertAlmostEqual(Urdf[Joint], Bridge.math.degrees(Expected[Joint]), places=1)
        Left.servos["wrist_flex"].FeedbackOk = False
        Self.assertIsNone(Left.ArmState()["urdf_deg"], "stale feedback: where it stands is unknown")
        Left.servos["wrist_flex"].FeedbackOk = True
        Unrecorded, _ = MakeLeft(Name="unrecorded", Recorded=False)
        Self.assertIsNone(Unrecorded.ArmState()["urdf_deg"], "no zero pose: its angles mean nothing")
        Left.bus.is_connected = False
        Self.assertIsNone(Left.ArmState()["urdf_deg"])

    def TestAConnectThatFindsServosMissingNamesThem(Self):
        Left = Self.Left
        Left.bus.is_connected = False

        class PartialBus(ConnectingBus):
            def connect(Bus):
                raise RuntimeError("Missing: shoulder_pan (id 1), shoulder_lift (id 2), elbow_flex (id 3)")
        with patch.object(Bridge, "_make_bus", lambda Port: PartialBus()), patch.object(ArmPorts, "ComPorts", lambda: list(Hub)):
            Ok, Text = Left.handle_command({"type": "connect", "explicit": True})
        Self.assertFalse(Ok)
        Self.assertEqual(Left.ArmState()["missing_servos"], [1, 2, 3])
        Self.assertIsNone(Left.ArmState()["urdf_deg"])

    def TestTheSocketRoutesAndTagsAndTheEmergencyStopCoastsBoth(Self):
        with LocalClient().websocket_connect("/ws", headers={"origin": "http://127.0.0.1:5181"}) as Socket:
            First = Socket.receive_json()
            Self.assertIn("left", First["arms"])
            Socket.send_json({"type": "toggle_torque", "enable": False, "arm": "left"})
            for _ in range(400):
                Reply = Socket.receive_json()
                if Reply.get("type") == "status":
                    break
            Self.assertTrue(Reply["ok"], Reply)
            Self.assertEqual(Reply["arm"], "left")
            Self.assertTrue(Self.Right.torque_enabled)
            Self.Left.handle_command({"type": "toggle_torque", "enable": True})
            Socket.send_json({"type": "emergency_stop"})
            for _ in range(400):
                Reply = Socket.receive_json()
                if Reply.get("type") == "status":
                    break
        Self.assertFalse(Self.Right.torque_enabled)
        Self.assertFalse(Self.Left.torque_enabled)
        Self.assertFalse(Self.Left.arm_connected)
        Self.assertFalse(Self.Right.arm_connected)

    def TestTheHttpEmergencyStopCoastsBoth(Self):
        Reply = LocalClient().post("/emergency-stop").json()
        Self.assertTrue(Reply["ok"], Reply)
        Self.assertFalse(Self.Right.torque_enabled or Self.Left.torque_enabled)
        Self.assertIn("Left arm:", Reply["message"])


Cases = (LimitTests, GateTests, ConnectTests, PeerTests, BridgeTests)


def load_tests(Loader, Tests, Pattern):
    """`python -m unittest TestTwoArms` runs the Test* methods too (unittest names this hook)."""
    Prefixed = unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return unittest.TestSuite(Prefixed.loadTestsFromTestCase(Case) for Case in Cases)


def tearDownModule():
    shutil.rmtree(Scratch, ignore_errors=True)


if __name__ == "__main__":
    Loader = unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    try:
        Result = unittest.TextTestRunner(verbosity=2).run(unittest.TestSuite(Loader.loadTestsFromTestCase(Case) for Case in Cases))
    finally:
        tearDownModule()
    raise SystemExit(not Result.wasSuccessful())
