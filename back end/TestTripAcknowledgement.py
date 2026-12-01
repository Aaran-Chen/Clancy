"""A confirmed stall or overload names the joint and must be acknowledged before the next move. Offline only.

2026-11-08 23:26-23:44 UTC (captures/2026-11-08/recording/bridge_events.jsonl) the wrist roll was physically blocked at raw
~2590 on its way to ~2128: four "wrist_roll stalled" trips and one "motion write failed ... Overload error!". Each time Hold
cleared the trip and the same move was sent again. The servo's overload bit (status 32, load 200, 8.9 V, 30 C: readings a
servo does report) was logged only as a "corrupted status reply" glitch: its Lock read failed for the overload bit in the
reply, so the reading counted as one that did not read in full.

Now:
- Lock reads as fault telemetry (the error bit is the servo's status, the byte is good): a confirmed overload latches
  "Servo protection/torque fault (wrist roll overload)" instead of a glitch.
- A confirmed stall, overload or overcurrent (status bits, or a write the servo refused with them) waits for an
  acknowledgement (clear_fault, or reconnecting the arm): until then every move is refused, naming the joint, the cause
  and where it stopped. Hold still works and keeps it pending. The state lists it (protection.acknowledge).
- One-off corrupted or unconfirmed readings are tolerated as before: no acknowledgement for them.

The replays run the REAL scservo_sdk, FeetechMotorsBus and BridgeController over FakeServoSerial (only FAKE-COM4 can open)
on a simulated clock. Never opens a serial port or the depth camera, and never raises this process's priority.

Run:  python TestTripAcknowledgement.py
"""
import time
import unittest
from unittest.mock import patch

import bridge_server as Bridge
import feetech_simple as Driver
from FakeServoSerial import FakePort, FakeServoDevice, Installed

Ids = {Name: Index + 1 for Index, Name in enumerate(Bridge.MOTOR_NAMES)}
Roll = Ids["wrist_roll"]
# 2026-11-08 23:26: every joint about where it was; the wrist roll a little above where it jammed, moving down to 2128.
Positions2326 = {1: 3470, 2: 3193, 3: 2693, 4: 780, 5: 2700, 6: 1438}
BlockedAtRaw, TargetRaw = 2590, 2128
HardwareCalls = []


def GuardedOpener():
    HardwareCalls.append("depth camera opened")
    raise RuntimeError("an offline test reached the real depth camera")


def setUpModule():
    for Patch in (patch.object(Bridge.depth_camera, "Opener", GuardedOpener),
                  patch.object(Bridge, "RaiseProcessPriority", lambda: HardwareCalls.append("priority raised") or "normal")):
        Patch.start()
        unittest.addModuleCleanup(Patch.stop)


class Blocked:
    """The wrist roll cannot go below BlockedAtRaw. With Overload, the servo's overload protection acts as the STS3215's
    does about a second into a hard stall: status bit 5 and the same bit in every status packet, its output cut to 20 %
    (load 200). Torque off unloads it and the bit clears."""

    def __init__(Self, Overload=True):
        Self.Overload, Self.PinnedFor = Overload, 0.0

    def __call__(Self, Device, Seconds):
        Table = Device.Tables[Roll]
        if Device.Position(Roll) < BlockedAtRaw:
            Device.SetPosition(Roll, BlockedAtRaw)
        Pushing = Table[40] and Device.Position(Roll) == BlockedAtRaw and (
            Table[33] == 1 and Driver.scs.SCS_TOHOST(Device.Register(Roll, 46, 2), 15) < 0
            or Table[33] == 0 and Driver.scs.SCS_TOHOST(Device.Register(Roll, 42, 2), 15) < BlockedAtRaw - 20)
        Self.PinnedFor = Self.PinnedFor + Seconds if Pushing else 0.0
        if Self.Overload and Self.PinnedFor >= 1.0:
            Table[65] = 1 << 5
            Device.PacketErrors[Roll] = 1 << 5
            Device.SetLoad(Roll, 200)
        elif not Table[40]:
            Table[65] = 0
            Device.PacketErrors.pop(Roll, None)
            Device.SetLoad(Roll, 0)


class TripAcknowledgementTests(unittest.TestCase):
    def setUp(Self):
        Self.Device = Self.enterContext(Installed(FakeServoDevice(Positions2326)))
        Self.Device.SetVoltage(Roll, 8.9)
        Self.Clock = [1000.0]
        Self.enterContext(patch.object(Bridge.time, "monotonic", lambda: Self.Clock[0]))
        Self.Controller = Bridge.BridgeController()
        Self.Events = []
        Self.Controller.EventSink = Self.Events.append

    def tearDown(Self):
        Self.assertEqual(HardwareCalls, [], "an offline test reached the depth camera or process priority")

    # -- helpers ---------------------------------------------------------------

    def Connect(Self):
        Controller = Self.Controller
        Ok, Text = Controller.connect(FakePort)
        Self.assertTrue(Ok, Text)
        if Controller.torque_enabled:
            Self.assertTrue(Controller.toggle_torque()[0], Controller.status)
        Self.Hold()
        Self.Frames(0.5)
        Self.assertIsNone(Controller.MotionFault, Controller.status)
        # Plan straight to the target: these tests are about the trip, not the planner (TestSerialLinkRecovery).
        Controller.ValidateMotionPath = lambda Targets, Calibration=False, **Options: None
        Controller.PlanMotionRoute = lambda Targets, Calibration=False: [
            {Name: Targets.get(Name, Servo.present_raw) for Name, Servo in Controller.servos.items()}]
        Self.Events.clear()

    def Hold(Self):
        Ok, Text = Self.Controller.toggle_torque(True)
        Self.assertTrue(Ok, Text)
        return Text

    def Frames(Self, Seconds, Until=None):
        for _ in range(round(Seconds * 30)):
            Self.Clock[0] += 1 / 30
            Self.Device.Step(1 / 30)
            Self.Controller.refresh()
            if Until and Until():
                return True
        return False

    def Kinds(Self, *Kinds):
        return [Event for Event in Self.Events if Event["kind"] in Kinds]

    def MoveRoll(Self):
        return Self.Controller.move_servo("wrist_roll", TargetRaw)

    def Acknowledge(Self):
        return Self.Controller.handle_command({"type": "clear_fault"})

    def AssertRefusedUntilAcknowledged(Self, Cause):
        """After the trip: Hold works, every move is refused naming the joint and cause, nothing reaches the servos."""
        Controller = Self.Controller
        Self.Frames(0.5)  # unloaded, the servo's protection lets go
        Text = Self.Hold()
        Self.assertIn("acknowledge", Text)
        Self.assertIn(f"wrist roll {Cause}", Text)
        Self.assertIsNone(Controller.MotionFault)
        Self.assertIsNone(Controller.ProtectionTrip)
        Pending = Controller.state_snapshot()["protection"]["acknowledge"]
        Self.assertEqual([(Each["joint"], Each["cause"]) for Each in Pending], [("wrist_roll", Cause)])
        Self.assertLessEqual(abs(Pending[0]["present_raw"] - BlockedAtRaw), 2)
        Self.assertEqual(Pending[0]["target_raw"], TargetRaw)
        Self.Frames(0.3)
        Since = len(Self.Device.Received)
        for Attempt in (Self.MoveRoll, lambda: Controller.move_servo("elbow_flex", Controller.servos["elbow_flex"].present_raw - 50),
                        Controller.go_home):
            Ok, Text = Attempt()
            Self.assertFalse(Ok, "a move started before the trip was acknowledged")
            Self.assertTrue(Text.startswith(f"Cannot move: wrist roll {Cause} (wrist roll stopped at raw"), Text)
            Self.assertIn("press Clear fault (or reconnect the arm)", Text)
        Self.assertIsNone(Controller.MotionRoute)
        Goals = [Write for Write in Self.Device.Writes(Since=Since) if Write[1] in (42, 46)]
        Self.assertTrue(all(Value in (0, 1) or Address == 42 for _, Address, Value in Goals))
        Self.assertFalse([Write for Write in Self.Device.Writes(42, Since=Since) if abs(Write[2] - TargetRaw) < 50],
                         "the move's goal reached the servo")

    # -- the replays ---------------------------------------------------------------

    def TestReplay20261108OverloadLatchesAsOverloadAndWaitsForClearFault(Self):
        Controller = Self.Controller
        Self.Connect()
        Self.Device.OnStep = Blocked(Overload=True)
        Ok, Text = Self.MoveRoll()
        Self.assertTrue(Ok, Text)
        Self.assertTrue(Self.Frames(4.0, Until=lambda: Controller.MotionFault is not None))
        # The overload, by name, at once: no "corrupted status" glitch and no stall trip 1-2 s later.
        Self.assertEqual(Controller.MotionFault, "Servo protection/torque fault (wrist roll overload)")
        Self.assertFalse([Event for Event in Self.Kinds("protection_glitch") if "corrupted" in Event["reason"]], Self.Events)
        Self.assertFalse(Self.Kinds("protection_trip"))
        Fault = Self.Kinds("motion_fault")[0]
        Self.assertEqual((Fault["joint"], Fault["details"]["cause"], Fault["details"]["acknowledge"]),
                         ("wrist_roll", "overload", "required"))
        Self.assertEqual(Fault["details"]["faults"][0]["load"], 200)
        Self.assertEqual(Fault["details"]["faults"][0]["lock"], 1)
        Self.assertIn("wrist roll overload (wrist roll stopped at raw", Controller.status)
        Self.assertIn("press Clear fault", Controller.status)
        Self.assertEqual(set(Self.Device.Torque().values()), {0}, "the arm did not coast")
        Self.AssertRefusedUntilAcknowledged("overload")
        Ok, Text = Self.Acknowledge()
        Self.assertTrue(Ok, Text)
        Self.assertEqual(Text, "Acknowledged wrist roll overload")
        Self.assertEqual(Controller.state_snapshot()["protection"]["acknowledge"], [])
        Self.assertEqual(Self.Kinds("trip_acknowledged")[0]["details"]["by"], "clear_fault")
        # Acknowledged (the block was cleared): the next move starts.
        Self.Device.OnStep = None
        Ok, Text = Self.MoveRoll()
        Self.assertTrue(Ok, Text)
        Self.assertIsNotNone(Controller.MotionRoute)

    def TestStallWithoutTheOverloadBitWaitsToo(Self):
        Controller = Self.Controller
        Self.Connect()
        Self.Device.OnStep = Blocked(Overload=False)
        Self.assertTrue(Self.MoveRoll()[0])
        Self.assertTrue(Self.Frames(6.0, Until=lambda: Controller.MotionFault is not None))
        Trip = Self.Kinds("protection_trip")[0]
        Self.assertEqual(Trip["joint"], "wrist_roll")
        Self.assertTrue(Trip["reason"].startswith("wrist_roll stalled: no progress toward its target for 3 seconds (stopped at raw "),
                        Trip["reason"])
        Self.assertIn(f"target {TargetRaw}: it may be physically blocked)", Trip["reason"])
        Self.assertEqual((Trip["details"]["cause"], Trip["details"]["acknowledge"]), ("stall", "required"))
        Self.assertIn("Protection tripped: wrist_roll stalled", Controller.status)
        Self.assertIn("Acknowledge: wrist roll stall", Controller.status)
        Self.AssertRefusedUntilAcknowledged("stall")
        Self.assertTrue(Self.Acknowledge()[0])
        Self.Device.OnStep = None
        Self.assertTrue(Self.MoveRoll()[0])

    def TestReconnectingAcknowledges(Self):
        Controller = Self.Controller
        Self.Connect()
        Self.Device.OnStep = Blocked(Overload=True)
        Self.assertTrue(Self.MoveRoll()[0])
        Self.assertTrue(Self.Frames(4.0, Until=lambda: Controller.MotionFault is not None))
        Self.Frames(0.3)
        Self.assertTrue(Controller.disconnect(disable_torque=True)[0])
        Self.assertTrue(Controller.state_snapshot()["protection"]["acknowledge"], "a disconnect alone acknowledged it")
        Self.Device.OnStep = None
        Self.Connect()
        Self.assertEqual(Controller.state_snapshot()["protection"]["acknowledge"], [])
        Self.assertTrue(Self.MoveRoll()[0])

    def TestAWriteTheServoRefusedWithOverloadNamesItAndWaits(Self):
        # 2026-11-08 23:27:16: "wrist_roll motion write failed: Write Goal_Speed=32925 to wrist_roll failed: [TxRxResult]
        # Communication success! [RxPacketError] Overload error!"
        Controller = Self.Controller
        Self.Connect()
        Servo = Controller.servos["wrist_roll"]
        Controller.bus.PacketFaults["wrist_roll"] = 1 << 5
        Controller.LatchWriteFault(Servo, "motion", ConnectionError(
            "Write Goal_Speed=32925 to wrist_roll failed: [TxRxResult] Communication success! [RxPacketError] Overload error!"))
        Self.assertTrue(Controller.MotionFault.startswith("wrist_roll overload: its servo refused a motion write (wrist roll "
                                                          "stopped at raw"), Controller.MotionFault)
        Self.assertEqual(Self.Kinds("motion_fault")[0]["details"]["cause"], "overload")
        Self.assertEqual([Each["cause"] for Each in Controller.state_snapshot()["protection"]["acknowledge"]], ["overload"])
        # A write that got no reply at all is no overload, whatever an earlier packet carried.
        Self.assertTrue(Self.Acknowledge()[0])
        Controller.MotionFault = None
        Controller.LatchWriteFault(Servo, "motion", ConnectionError(
            "Write Goal_Speed=1 to wrist_roll failed: [TxRxResult] There is no status packet!"))
        Self.assertTrue(Controller.MotionFault.startswith("wrist_roll motion write failed:"), Controller.MotionFault)
        Self.assertEqual(Controller.state_snapshot()["protection"]["acknowledge"], [])

    def TestOneOffReadingsStillNeedNoAcknowledgement(Self):
        Controller = Self.Controller
        Self.Connect()
        # One plausible overload reading whose re-read is clean: a glitch, as before.
        Reads = {"left": 1}
        Original = Controller.bus.read

        def OnceOverloaded(Register, Name, **Options):
            Value = Original(Register, Name, **Options)
            if Register == "Hardware_Error_Status" and Name == "wrist_roll" and Reads["left"]:
                Reads["left"] -= 1
                return Value | 1 << 5
            return Value

        Controller.bus.read = OnceOverloaded
        Self.Frames(0.5)
        Controller.bus.read = Original
        Self.assertIsNone(Controller.MotionFault, Controller.status)
        Self.assertEqual(Reads["left"], 0)
        Self.assertTrue(Self.Kinds("protection_glitch"))
        # One corrupted reply (the 2026-10-12 signature: torque off, load 0xF901, 5.6 V, 90 C): a glitch, as before.
        Table = Self.Device.Tables[Roll]
        Saved = bytes(Table)
        Table[40], Table[60:62], Table[62], Table[63] = 0, (0xF901).to_bytes(2, "little"), 56, 90
        Original = Self.Device.Answer
        Count = {"left": 6}

        def CorruptOnce(Packet):
            Reply = Original(Packet)
            Count["left"] -= Packet[2] == Roll  # one status reading of the wrist: status, torque, load, supply, temperature, Lock
            if Count["left"] <= 0:
                Table[:] = Saved
                Self.Device.Answer = Original
            return Reply

        Self.Device.Answer = CorruptOnce
        Glitches = len(Self.Kinds("protection_glitch"))
        Self.Frames(1.0)
        Self.assertLessEqual(Count["left"], 0, "the corrupted replies were never read")
        Self.assertGreater(len(Self.Kinds("protection_glitch")), Glitches, "the corrupted reply left no glitch")
        Self.assertIsNone(Controller.MotionFault, Controller.status)
        Self.assertEqual(Controller.state_snapshot()["protection"]["acknowledge"], [])
        Self.assertTrue(Self.MoveRoll()[0])

    def TestClearFaultWithNothingPendingIsHarmless(Self):
        Self.Connect()
        Since = len(Self.Device.Received)
        Self.assertEqual(Self.Acknowledge(), (True, "No stall or overload waiting to be acknowledged"))
        Self.assertEqual(Self.Device.Writes(Since=Since), [])


Cases = (TripAcknowledgementTests,)


def load_tests(Loader, Tests, Pattern):
    """`python -m unittest TestTripAcknowledgement` runs the Test* methods too (unittest names this hook)."""
    Prefixed = unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return unittest.TestSuite(Prefixed.loadTestsFromTestCase(Case) for Case in Cases)


if __name__ == "__main__":
    Loader = unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    Result = unittest.TextTestRunner(verbosity=2).run(unittest.TestSuite(Loader.loadTestsFromTestCase(Case) for Case in Cases))
    raise SystemExit(not Result.wasSuccessful())
