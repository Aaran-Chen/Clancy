"""A servo reply that arrives after the SDK gave up on it is never taken as the answer to the next request. Offline only.

2026-11-08/09 (captures/2026-11-0*/recording/bridge_events.jsonl, "protection_glitch") the wrist read load -62209,
voltage 24, temperature 89 and Lock 26: each register read returned the reply meant for the one before it. A reply landed
after the scservo SDK's 34 ms packet timeout (the bridge process was frozen for ~2 s) and stayed in the serial input
buffer; the SDK's clearPort() only flushes output, and it takes the first packet with the right servo id as the answer.
A supply voltage read as a temperature can trip a false overheat and coast the arm. feetech_simple._Transact now drains
the input before every transaction, as GuideBus already did.

These run the REAL scservo_sdk and FeetechMotorsBus (and, for the replay, the REAL BridgeController) over FakeServoSerial
(only FAKE-COM4 can open). Never opens a serial port or the depth camera, and never raises this process's priority.

Run:  python -m unittest TestStaleSerialReply
"""
import time
import unittest
from unittest.mock import patch

import bridge_server as Bridge
from FakeServoSerial import FakePort, FakeServoDevice, Installed, StatusPacket

Positions = {Id: 2048 for Id in range(1, 7)}
Ids = {Name: Index + 1 for Index, Name in enumerate(Bridge.MOTOR_NAMES)}
Wrist = "wrist_flex"
# The order the 11-08/09 records shifted through: each read answered with the previous register's value.
Registers = ["Present_Load", "Present_Voltage", "Present_Temperature", "Lock"]
HardwareCalls = []
RealMonotonic = time.monotonic


def GuardedOpener():
    HardwareCalls.append("depth camera opened")
    raise RuntimeError("an offline test reached the real depth camera")


def setUpModule():
    for Patch in (patch.object(Bridge.depth_camera, "Opener", GuardedOpener),
                  patch.object(Bridge, "RaiseProcessPriority", lambda: HardwareCalls.append("priority raised") or "normal")):
        Patch.start()
        unittest.addModuleCleanup(Patch.stop)


def HoldBackReply(Device: FakeServoDevice, Id: int, Address: int) -> list[bytes]:
    """The next READ of Address from servo Id gets no reply in time (the SDK times out); the reply is kept in the list
    returned, for the test to deliver late, as a reply that reached the OS buffer after the deadline."""
    Late: list[bytes] = []
    Answer = Device.Answer

    def Delayed(Packet: bytes) -> bytes:
        Reply = Answer(Packet)
        if not Late and len(Packet) > 6 and Packet[2] == Id and Packet[4] == 2 and Packet[5] == Address:
            Late.append(Reply)
            Device.Answer = Answer
            return b""
        return Reply

    Device.Answer = Delayed
    return Late


class StaleReplyBusTests(unittest.TestCase):
    def setUp(Self):
        Self.Device = Self.enterContext(Installed(FakeServoDevice(Positions, TorqueOn=True)))
        Self.Bus = Bridge._make_bus(FakePort)
        Self.Bus.connect()
        Self.Device.SetLoad(Ids[Wrist], 24)
        Self.Device.SetVoltage(Ids[Wrist], 8.9)
        Self.Device.SetTemperature(Ids[Wrist], 26)
        Self.Expected = {"Present_Load": 24, "Present_Voltage": 89, "Present_Temperature": 26, "Lock": 0}

    def tearDown(Self):
        Self.assertEqual(HardwareCalls, [])

    def Handle(Self):
        return Self.Bus._port_handler.ser

    def TestLateReplyAfterTimeoutIsNotTheNextAnswer(Self):
        # The 11-08/09 sequence: a Torque_Enable read times out, its reply lands afterwards.
        Late = HoldBackReply(Self.Device, Ids[Wrist], 40)
        with Self.assertRaises(ConnectionError):
            Self.Bus.read("Torque_Enable", Wrist)
        Self.assertEqual(len(Late), 1, "the read did not go out")
        Self.Handle().Rx += Late[0]
        Self.assertEqual({Register: Self.Bus.read(Register, Wrist) for Register in Registers}, Self.Expected)
        Self.assertEqual(len(Self.Handle().Rx), 0, "a reply was left in the input buffer")

    def TestStaleStatusPacketIsDrainedBeforeEveryRead(Self):
        # The reviewer's repro: one stale packet for the joint shifted every later read of it by one register.
        Self.Handle().Rx += StatusPacket(Ids[Wrist], bytes([1]))
        Self.assertEqual({Register: Self.Bus.read(Register, Wrist) for Register in Registers}, Self.Expected)

    def TestStaleWriteAcknowledgementIsNotReadAsData(Self):
        # A write's status packet carries no data: taken as a 1-byte read's reply, its checksum would be the value.
        Self.Handle().Rx += StatusPacket(Ids[Wrist])
        Self.assertEqual(Self.Bus.read("Present_Temperature", Wrist), 26)
        Self.Handle().Rx += StatusPacket(Ids[Wrist])
        Self.assertEqual(Self.Bus.read("Present_Position", Wrist), 2048)

    def TestStaleReplyBeforeAWriteDoesNotShiftLaterReads(Self):
        Self.Handle().Rx += StatusPacket(Ids[Wrist], bytes([1]))
        Self.Bus.write("Goal_Position", Wrist, 2050)
        Self.assertEqual(Self.Bus.read("Present_Temperature", Wrist), 26)
        Self.assertEqual(Self.Device.Register(Ids[Wrist], 42, 2), 2050)

    def TestStaleReplyForAnotherJointIsNeverItsAnswer(Self):
        # The SDK skips a packet with another id; drained or skipped, it never answers either joint.
        Self.Handle().Rx += StatusPacket(Ids["wrist_roll"], bytes([200]))
        Self.assertEqual(Self.Bus.read("Present_Temperature", Wrist), 26)
        Self.assertEqual(Self.Bus.read("Present_Temperature", "wrist_roll"), 30)

    def TestHealthyReadsStillCountAndStayFast(Self):
        Before = Self.Bus.BusStats["failures"]
        for _ in range(20):
            Self.assertEqual(Self.Bus.read("Present_Position", Wrist), 2048)
        Self.assertEqual(Self.Bus.BusStats["failures"], Before)


class StaleReplyBridgeTests(unittest.TestCase):
    """The bridge's protection poll over the real driver: a late reply leaves no glitch, no trip and no coast."""

    def setUp(Self):
        Self.Device = Self.enterContext(Installed(FakeServoDevice({1: 3198, 2: 514, 3: 1784, 4: 156, 5: 1521, 6: 703})))
        Self.Clock = [1000.0]
        Self.enterContext(patch.object(Bridge.time, "monotonic", lambda: Self.Clock[0]))
        Self.Controller = Bridge.BridgeController()
        Self.Events = []
        Self.Controller.EventSink = Self.Events.append

    def tearDown(Self):
        Self.assertEqual(HardwareCalls, [])

    def Frames(Self, Seconds):
        for _ in range(round(Seconds * 30)):
            Self.Clock[0] += 1 / 30
            Self.Device.Step(1 / 30)
            Self.Controller.refresh()

    def TestLateWristReplyWhileHoldingLeavesNoGlitch(Self):
        Controller = Self.Controller
        Ok, Text = Controller.connect(FakePort)
        Self.assertTrue(Ok, Text)
        if Controller.torque_enabled:
            Self.assertTrue(Controller.toggle_torque()[0], Controller.status)
        Self.assertTrue(Controller.toggle_torque()[0], Controller.status)
        Self.Frames(1.0)
        Self.assertIsNone(Controller.MotionFault, Controller.status)
        Self.Events.clear()
        Handler = Controller.bus._port_handler
        TimedOut = Handler.isPacketTimeout
        Held: list[bytes] = []

        def LateOnTimeout():
            # The held reply lands the moment the SDK gives up on it: just after its deadline.
            Expired = TimedOut()
            if Expired and Held:
                Handler.ser.Rx += Held.pop()
            return Expired

        Handler.isPacketTimeout = LateOnTimeout
        # The wrist's status read misses its deadline, four polls apart; its retry and every later read go out after.
        for _ in range(4):
            Held = HoldBackReply(Self.Device, Ids[Wrist], 65)
            for _ in range(300):
                Self.Frames(1 / 30)
                if not Held and Self.Device.Answer.__name__ != "Delayed":
                    break
            Self.assertEqual(Held, [], "the bridge never read the wrist's status, or the late reply was never delivered")
            Self.Frames(0.5)
        Self.assertIsNone(Controller.MotionFault, Controller.status)
        Self.assertIsNone(Controller.ProtectionTrip)
        Self.assertTrue(Controller.torque_enabled)
        Self.assertEqual([(Event["kind"], Event["reason"]) for Event in Self.Events
                          if Event["kind"] in ("protection_glitch", "motion_fault")], [])
        Self.assertEqual(set(Self.Device.Torque().values()), {1})


Cases = (StaleReplyBusTests, StaleReplyBridgeTests)


def load_tests(Loader, Tests, Pattern):
    """`python -m unittest TestStaleSerialReply` runs the Test* methods too (unittest names this hook)."""
    Prefixed = unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return unittest.TestSuite(Prefixed.loadTestsFromTestCase(Case) for Case in Cases)


if __name__ == "__main__":
    Loader = unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    Result = unittest.TextTestRunner(verbosity=2).run(unittest.TestSuite(Loader.loadTestsFromTestCase(Case) for Case in Cases))
    raise SystemExit(not Result.wasSuccessful())
