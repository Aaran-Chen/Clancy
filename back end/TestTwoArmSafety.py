"""Two-arm safety (2026-11-17 safety pass): every path that moves the left arm passes its gates, a stop or a fault on one
arm never leaves the other moving blind, a USB hub dropout leaves both arms safe, and a hub that comes back with the COM
numbers swapped never puts one arm's controller on the other's adapter. Offline: fake buses, the real driver over
FakeServoSerial, fake port listings; no serial port, camera or live bridge is touched.

Gates     every motion path (not only the command filter) refuses the left arm before its zero pose, its mount check and
          its servo survey (Position Correction, angle-limit registers) pass; a partial bus never connects.
Peers     the other arm's torque going off, or a fault, stops a route at once; a Stop naming no arm stops both; hand
          guiding never runs beside another connected arm.
Hub       both adapters vanish at once: no route or stream left running on either arm, the moving one's coast latched;
          back with swapped COM numbers: each arm reopens on its own adapter; another adapter never.
Restart   a restarted bridge never connects the left arm.

Run:  python TestTwoArmSafety.py
"""
import asyncio
import json
import os
import shutil
import unittest
from types import SimpleNamespace
from unittest.mock import patch

os.environ.setdefault("SO101_DEPTH_CAMERA", "0")
os.environ.setdefault("SO101_RECORDER", "0")

import ArmPorts  # noqa: E402
import bridge_server as Bridge  # noqa: E402
import feetech_simple as Driver  # noqa: E402
from FakeServoSerial import FakePort, FakeServoDevice, Installed  # noqa: E402
from TestTwoArms import Hub, MakeLeft, Names, Pair, Scratch  # noqa: E402
from test_bridge_home import FakeBus  # noqa: E402

LeftSerial, RightSerial = "5AE6085304", "5AE6083452"


def Listing(*Pairs):
    """comports() as Windows gives it: (device, USB serial) pairs."""
    return [SimpleNamespace(device=Device, serial_number=Serial, vid=0x1A86, pid=0x55D3, description="CH343", location=None)
            for Device, Serial in Pairs]


class DroppingBus(FakeBus):
    """The fake bus with a USB adapter that can vanish (every call raises PortLostError, as the driver does) and come
    back (Reopen), keeping the port name it was opened on."""

    def __init__(Self, Port):
        super().__init__()
        Self.port, Self.PortLost, Self.PortLostAt, Self.ReopenError, Self.Reopens = Port, None, None, None, []

    def Vanish(Self):
        Self.PortLost, Self.PortLostAt = "ClearCommError failed (PermissionError(13, 'Access is denied.', None, 5))", Bridge.time.monotonic()

    def Check(Self):
        if Self.PortLost:
            raise Driver.PortLostError(f"USB serial link to the arm on {Self.port} dropped ({Self.PortLost})")

    def read(Self, *Args, **Options):
        Self.Check()
        return super().read(*Args, **Options)

    def write(Self, *Args, **Options):
        Self.Check()
        return super().write(*Args, **Options)

    def disable_torque(Self, num_retry: int = 0):
        Self.Check()
        return super().disable_torque(num_retry)

    def Reopen(Self):
        """Opens only a port Windows lists (the patched listing), as the real driver."""
        if Self.port not in [Port.device for Port in ArmPorts.ComPorts()]:
            Self.ReopenError = f"could not open port {Self.port}"
            return False
        Self.Reopens.append(Self.port)
        Self.PortLost = Self.PortLostAt = None
        return True


def Swap(Arm, Port):
    """Put Arm on a DroppingBus on Port, at the pose it stands."""
    Old, Bus = Arm.bus, DroppingBus(Port)
    Bus.position, Bus.registers, Bus.torque_enabled = dict(Old.position), dict(Old.registers), Old.torque_enabled
    Arm.bus, Arm.port = Bus, Port
    return Bus


class GateTests(unittest.TestCase):
    def TestEveryMotionPathRefusesTheLeftArmBeforeItsChecks(Self):
        # Not only the command filter: SendJointMotion and go_home called directly (a resumed route, a future caller).
        for Case, Setup, Expected in (
                ("zero pose", dict(Recorded=False), "no recorded zero pose"),
                ("mount", dict(MountOk=False), "mount is not confirmed"),
                ("offsets", dict(Offsets=85), "nonzero Position Correction")):
            with Self.subTest(Case):
                Left, Bus = MakeLeft(Name=f"gate-{Case}", **Setup)
                Joint = Left.servos["elbow_flex"]
                Ok, Text = Left.SendJointMotion({"elbow_flex": Left._clamp_raw(Joint, Joint.present_raw + 40)}, "elbow flex")
                Self.assertFalse(Ok)
                Self.assertIn(Expected, Text)
                Self.assertIsNone(Left.MotionRoute)
                Self.assertFalse([Write for Write in Bus.writes if Write[0] in ("Goal_Position", "Goal_Speed", "Operating_Mode")])

    def TestTheMountIsConfirmedOnceAndKept(Self):
        Left, _ = MakeLeft(Name="mount", MountOk=False)
        Self.assertIn("mount is not confirmed", Left.ArmState()["motion_gate"])
        Self.assertFalse(Left.handle_command({"type": "confirm_mount"})[0], "only once confirmed")
        Ok, Text = Left.handle_command({"type": "confirm_mount", "confirmed": True})
        Self.assertTrue(Ok, Text)
        Self.assertTrue(json.loads((Left.DataFolder / "Mount.json").read_text(encoding="utf-8"))["Verified"])
        Self.assertIsNone(Left.MotionGate("move_servo"))
        Again = Bridge.SecondArmController("mount", {"Data": str(Left.DataFolder), "Mount": "Left"})
        Self.assertTrue(Again.MountVerified, "kept across a bridge restart")
        Other = Bridge.SecondArmController("mount", {"Data": str(Left.DataFolder), "Mount": "Right"})
        Self.assertFalse(Other.MountVerified, "a check of another mount does not count")

    def TestTheServosOwnAngleLimitsMustHoldTheSliderLimits(Self):
        # The windows the left arm's servos reported on 2026-11-17 (SurveyArm.py): wrist flex 917..3294, wrist roll
        # cleared, gripper 2043..3538 (ids 1-3 did not answer). Against limits carried from the right arm through a zero
        # pose they do not fit, and the arm is refused, not guessed for.
        Left, _ = MakeLeft(Name="windows")
        Left.ServoAngleLimits.update({"wrist_flex": (917, 3294), "wrist_roll": (0, 4095), "gripper": (2043, 3538)})
        Gate = Left.MotionGate("move_servo")
        Self.assertIn("joint limits and its servos' own angle limits (registers 9/11) disagree", Gate)
        Servo = Left.servos["wrist_flex"]
        Self.assertIn(f"wrist flex slider {Servo.range_min}..{Servo.range_max} leaves its servo's window 917..3294", Gate)
        Self.assertNotIn("wrist roll", Gate)
        Self.assertFalse(Left.handle_command({"type": "move_servo", "name": "wrist_roll", "raw": Left.servos["wrist_roll"].present_raw})[0])
        # Its own limits inside the windows: allowed.
        for Joint, (Low, High) in (("wrist_flex", (1000, 3200)), ("gripper", (2100, 3500))):
            Left.servos[Joint].range_min, Left.servos[Joint].range_max, Left.servos[Joint].arc_inverted = Low, High, False
        Self.assertIsNone(Left.AngleLimitConflict())
        # Inverted arcs and unread or empty windows.
        Left.servos["gripper"].arc_inverted = True  # 2100 down through 0 to 3500: leaves the window
        Self.assertIn("gripper slider", Left.AngleLimitConflict())
        Left.servos["gripper"].arc_inverted = False
        Left.ServoAngleLimits["elbow_flex"] = None
        Self.assertIn("elbow flex not read", Left.AngleLimitConflict())
        Left.ServoAngleLimits["elbow_flex"] = (0, 0)
        Self.assertIn("elbow flex window 0..0 is not a range", Left.AngleLimitConflict())

    def TestAPartialBusNeverConnectsAndNamesTheMissingIds(Self):
        # 2026-11-17: the powered left arm answered on ids 4, 5 and 6 only. The real driver over a fake serial device.
        Left, _ = MakeLeft(Name="partial", Connected=False)
        Device = FakeServoDevice({4: 2123, 5: 2004, 6: 2889})
        with Installed(Device):
            Ok, Text = Left.connect(FakePort)
        Self.assertFalse(Ok)
        Self.assertIn("Missing: shoulder_pan (id 1), shoulder_lift (id 2), elbow_flex (id 3)", Text)
        Self.assertFalse(Left.arm_connected)
        Self.assertEqual(Device.Writes(), [], "nothing was written to the servos that did answer")
        Self.assertEqual(Device.Torque(), {4: 0, 5: 0, 6: 0})

    def TestTheSurveyIsReadAtConnectFromTheServosThemselves(Self):
        # The full arm, with the registers the left arm's servos carried on 2026-11-17 (LeRobot-style offsets).
        Left, _ = MakeLeft(Name="survey", Connected=False)
        Device = FakeServoDevice({1: 2048, 2: 2048, 3: 2048, 4: 2123, 5: 2004, 6: 2889})
        for Id, Offset, Low, High in ((4, -2023, 917, 3294), (5, 795, 0, 4095), (6, 2030, 2043, 3538)):
            Table = Device.Tables[Id]
            Table[31:33] = ((-Offset | 0x800) if Offset < 0 else Offset).to_bytes(2, "little")
            Table[9:11], Table[11:13] = Low.to_bytes(2, "little"), High.to_bytes(2, "little")
        with Installed(Device):
            Ok, Text = Left.connect(FakePort)
            Self.assertTrue(Ok, Text)
            Self.assertEqual(Left.ServoOffsets, {**dict.fromkeys(Names, 0), "wrist_flex": -2023, "wrist_roll": 795, "gripper": 2030})
            Self.assertEqual(Left.ServoAngleLimits["wrist_flex"], (917, 3294))
            Self.assertIn("Moves wait", Left.status)
            Self.assertIn("wrist flex -2023, wrist roll 795, gripper 2030", Left.ArmState()["motion_gate"])
            Before = len(Device.Received)
            Ok, Text = Left.handle_command({"type": "move_servo", "name": "elbow_flex", "raw": 2100})
            Self.assertFalse(Ok)
            Self.assertEqual(Device.Writes(Since=Before), [], "refused before anything was written")
            Left.emergency_stop()


class PeerTests(unittest.TestCase):
    def setUp(Self):
        Self.Right, Self.RightBus, Self.Left, Self.LeftBus = Pair()

    def StartRightRoute(Self):
        Ok, Text = Self.Right.move_servo("shoulder_pan", Self.Right.servos["shoulder_pan"].present_raw + 200)
        Self.assertTrue(Ok, Text)
        Self.Right.CheckMotionRoute()
        Self.assertIsNotNone(Self.Right.MotionRoute)

    def TestTheOtherArmsTorqueGoingOffStopsTheRouteAtOnce(Self):
        Self.StartRightRoute()
        Self.Left.TripProtection("left arm test trip", "elbow_flex")  # coasts it: it may fall
        Self.assertFalse(Self.Left.torque_enabled)
        Self.Right.CheckMotionRoute()
        Self.assertIsNone(Self.Right.MotionRoute)
        Self.assertTrue(Self.Right.torque_enabled, "the right arm holds")
        Self.assertIn("the left arm's torque went off during the route", Self.Right.status)

    def TestAFaultLatchedOnTheOtherArmStopsTheRoute(Self):
        Self.StartRightRoute()
        Self.Left.MotionFault = "left arm test fault"
        Self.Right.CheckMotionRoute()
        Self.assertIsNone(Self.Right.MotionRoute)
        Self.assertIn("the left arm latched a fault during the route", Self.Right.status)

    def TestAStopThatNamesNoArmStopsBoth(Self):
        with patch.object(Bridge, "controller", Self.Right), patch.dict(Bridge.SecondArms, {"left": Self.Left}, clear=True):
            Ok, Text = Self.Left.handle_command({"type": "move_servo", "name": "elbow_flex",
                                                 "raw": Self.Left.servos["elbow_flex"].present_raw + 200})
            Self.assertTrue(Ok, Text)
            Self.assertIsNotNone(Self.Left.MotionRoute)
            Ok, Text = Bridge.RunArmCommand({"type": "stop_motion"})
            Self.assertIsNone(Self.Left.MotionRoute, "the left arm's route stopped too")
            Self.assertIn("Left arm:", Text)
            Self.assertTrue(Self.Left.torque_enabled, "holding")
            # A Stop for one arm stops that one only.
            Self.assertTrue(Self.Right.move_servo("shoulder_pan", Self.Right.servos["shoulder_pan"].present_raw + 200)[0])
            Bridge.RunArmCommand({"type": "stop_motion", "arm": "left"})
            Self.assertIsNotNone(Self.Right.MotionRoute)

    def TestHandGuidingNeverRunsBesideAnotherConnectedArm(Self):
        Ok, Text = Self.Right.HandGuideBegin(None, {}, "")
        Self.assertFalse(Ok)
        Self.assertIn("the left arm is connected. Hand guiding and its calibration run with one arm connected only", Text)
        Self.assertIsNone(Self.Right.HandGuide)
        # And the left arm does not connect while the right one is being guided.
        Self.Left.bus.is_connected = False
        Self.Right.HandGuide = object()
        try:
            with patch.object(ArmPorts, "ComPorts", lambda: list(Hub)):
                Ok, Text = Self.Left.handle_command({"type": "connect", "explicit": True})
        finally:
            Self.Right.HandGuide = None
        Self.assertFalse(Ok)
        Self.assertIn("The right arm is being hand-guided", Text)


class HubDropoutTests(unittest.TestCase):
    def setUp(Self):
        Self.Right, _, Self.Left, _ = Pair()
        Self.RightBus, Self.LeftBus = Swap(Self.Right, "COM4"), Swap(Self.Left, "COM3")
        Self.Ports = Listing(("COM4", RightSerial), ("COM3", LeftSerial))
        Patcher = patch.object(ArmPorts, "ComPorts", lambda: list(Self.Ports))
        Patcher.start()
        Self.addCleanup(Patcher.stop)
        for Arm, Serial in ((Self.Right, RightSerial), (Self.Left, LeftSerial)):
            Arm.ArmsConfig, Arm.ConnectedSerial = ArmPorts.LoadArms(), Serial  # as connect records it

    def Drop(Self):
        """The hub goes: both adapters vanish at once, from the listing too."""
        Self.RightBus.Vanish()
        Self.LeftBus.Vanish()
        Self.Ports = []

    def Frames(Self, Count=5):
        for _ in range(Count):
            for Arm in (Self.Right, Self.Left):
                Arm.SerialLink.LastAttempt = 0.0  # every frame may try a reopen (the bridge spaces them out in time)
                Arm.refresh()

    def TestBothArmsAreSafeWhenTheHubDrops(Self):
        Ok, Text = Self.Right.move_servo("shoulder_pan", Self.Right.servos["shoulder_pan"].present_raw + 300)
        Self.assertTrue(Ok, Text)
        Self.Frames(2)
        Self.assertTrue(any(Servo.command_raw is not None for Servo in Self.Right.servos.values()), "the right arm streams")
        Self.Drop()
        Self.Frames()
        for Arm in (Self.Right, Self.Left):
            Self.assertTrue(Arm.SerialLinkLost(), Arm.ArmId)
            Self.assertIsNone(Arm.MotionRoute, Arm.ArmId)
            Self.assertEqual([Name for Name, Servo in Arm.servos.items() if Servo.command_raw is not None or Servo.homing], [],
                             f"{Arm.ArmId}: nothing left streaming goals")
        # The moving arm's coast is latched, waiting for the link (it was moving when the link went).
        Self.assertIsNotNone(Self.Right.ProtectionTrip)
        Self.assertFalse(Self.Right.ProtectionTrip["coast_confirmed"])
        # Neither arm starts a motion meanwhile, for itself or because of the other.
        Self.assertFalse(Self.Left.handle_command({"type": "move_servo", "name": "elbow_flex", "raw": 2000})[0])
        Self.assertFalse(Self.Right.move_servo("shoulder_pan", 2000)[0])
        # The hub comes back: each arm's adapter where it was; the latched coast goes to the right arm's own servos.
        Self.Ports = Listing(("COM4", RightSerial), ("COM3", LeftSerial))
        Self.Frames(40)
        Self.assertFalse(Self.Right.SerialLinkLost())
        Self.assertTrue(Self.Right.ProtectionTrip["coast_confirmed"])
        Self.assertFalse(Self.RightBus.torque_enabled)
        Self.assertEqual((Self.RightBus.Reopens[-1], Self.LeftBus.Reopens[-1]), ("COM4", "COM3"))

    def TestAHubBackWithSwappedComNumbersPutsEachArmOnItsOwnAdapter(Self):
        Self.Drop()
        Self.Frames()
        Self.Ports = Listing(("COM3", RightSerial), ("COM4", LeftSerial))  # Windows swapped them
        Self.Frames(40)
        Self.assertEqual((Self.Right.port, Self.RightBus.port), ("COM3", "COM3"))
        Self.assertEqual((Self.Left.port, Self.LeftBus.port), ("COM4", "COM4"))
        Self.assertNotIn("COM4", Self.RightBus.Reopens, "the right arm never reopened the left arm's adapter")
        Self.assertNotIn("COM3", Self.LeftBus.Reopens)

    def TestAnotherAdapterOnTheOldNameIsNeverReopened(Self):
        Self.Drop()
        Self.Frames()
        # Only the left arm's adapter came back, under the right arm's old name.
        Self.Ports = Listing(("COM4", LeftSerial))
        Self.Frames(40)
        Self.assertTrue(Self.Right.SerialLinkLost(), "the right arm stays down: its own adapter is not there")
        Self.assertEqual(Self.RightBus.Reopens, [])
        Self.assertIn("came back as another adapter", Self.RightBus.ReopenError)
        Self.assertEqual(Self.Left.port, "COM4", "the left arm follows its own adapter")

    def TestTheEmergencyStopNeverCoastsTheOtherArmThroughASwappedPort(Self):
        Self.Drop()
        Self.Frames()
        Self.Ports = Listing(("COM4", LeftSerial))
        with patch.object(Bridge, "controller", Self.Right), patch.dict(Bridge.SecondArms, {"left": Self.Left}, clear=True):
            Ok, Text = Bridge.EmergencyStopAll()
        Self.assertEqual(Self.RightBus.Reopens, [], "never through the left arm's adapter")
        Self.assertFalse(Ok, "the right arm's torque-off could not be confirmed, and it says so")


class RestartTests(unittest.TestCase):
    def TestARestartedBridgeNeverConnectsTheLeftArm(Self):
        Right, _, Left, _ = Pair()
        Left.bus.is_connected = False
        Made = []

        class Loop:
            def start(Self): pass
            def stop(Self): pass

        class Camera:
            def Start(Self): pass
            def Stop(Self): pass

        async def Run():
            with patch.object(Bridge, "controller", Right), patch.dict(Bridge.SecondArms, {"left": Left}, clear=True), \
                    patch.dict(Bridge.SecondLoops, {"left": Loop()}, clear=True), patch.object(Bridge, "control_loop", Loop()), \
                    patch.object(Bridge, "depth_camera", Camera()), patch.object(Bridge, "AppendBridgeEvent", lambda Record: None), \
                    patch.object(Bridge, "RaiseProcessPriority", lambda: "normal"), patch.object(Bridge, "_make_bus", Made.append), \
                    patch.object(Bridge.RouteChecks, "Start", lambda: None), patch.object(ArmPorts, "ComPorts", lambda: list(Hub)):
                async with Bridge._lifespan(Bridge.app):
                    Self.assertFalse(Left.arm_connected)
                    # The page's automatic connect after the restart: refused for the left arm.
                    Ok, Text = Bridge.RunArmCommand({"type": "connect", "arm": "left", "port": "COM3"})
                    Self.assertFalse(Ok)
                    Self.assertIn("connects only when its Connect button is pressed", Text)
        asyncio.run(Run())
        Self.assertEqual(Made, [], "no serial port was opened for it")
        Self.assertIsNone(Left.EventSink, "the restart's sinks are let go with it")


Cases = (GateTests, PeerTests, HubDropoutTests, RestartTests)


def load_tests(Loader, Tests, Pattern):
    Prefixed = unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return unittest.TestSuite(Prefixed.loadTestsFromTestCase(Case) for Case in Cases)


if __name__ == "__main__":
    Loader = unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    try:
        Result = unittest.TextTestRunner(verbosity=2).run(unittest.TestSuite(Loader.loadTestsFromTestCase(Case) for Case in Cases))
    finally:
        shutil.rmtree(Scratch, ignore_errors=True)
    raise SystemExit(not Result.wasSuccessful())
