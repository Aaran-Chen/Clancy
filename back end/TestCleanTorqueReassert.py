"""A clean "torque unexpectedly off" reading is re-asserted instead of coasting the arm (TorqueReassertVersion
clean-reassert-v1, MotorProtection.md). Offline.

Four times (2026-11-11 16:10:01 pan, 16:10:27 elbow; 2026-11-13 22:42:26 lift, 22:42:43 pan; bridge_events.jsonl) a joint's
Torque_Enable read 0 twice in a row with telemetry a healthy servo reports (status bits 0, load 0, about 9.0 V, 27 C,
Lock 1, no bus failure), each in the control frame after _stop_slider_velocity_locked switched that joint from velocity
to position mode. The bridge never wrote Torque_Enable 0 and no protection bit was set, yet the confirmed reading latched
and AutoCoast dropped all six joints. Now (ReassertCleanTorqueOff):
- the joint's registers 0-70 are read in one block before any write and kept in the record;
- Goal_Speed (the hold's profile), Goal_Position at its confirmed present position, Torque_Enable 1, read back: read on,
  a torque_reasserted record (diagnostic), the joint holds where it is, and a route running at that moment is stopped
  holding (never a coast) for the page or the AI to plan again;
- it latches and coasts as before when the torque stays off, Lock reads 0 (a restart), an unload or any other status bit
  is set, the joint is streaming, or it is the joint's third drop in 60 s;
- never during Coast, the emergency stop, hand guiding, a latched fault or a disconnect;
- the corrupted-reply streak's own re-assert (StatusTorqueOff) is unchanged.

The replays run the REAL FeetechMotorsBus and scservo SDK over FakeServoSerial (only FAKE-COM4 can open) on a simulated
clock; FakeServoSerial's DropTorqueOnModeWrite clears Torque_Enable on a servo's k-th Operating_Mode write, every other
register kept. Never opens a serial port or the depth camera, never talks to the live bridge.

Run:  python TestCleanTorqueReassert.py
"""
import json
import time
import unittest
from pathlib import Path
from unittest.mock import patch

import bridge_server as Bridge
from FakeServoSerial import FakePort, FakeServoDevice, Installed
from TestProtectionConfirmation import CorruptReads, Ids, Kinds, MissReplies, Positions1632, Recording, StatusOnly1022
from TestSafety import MakeController

HardwareCalls = []
RealMonotonic = time.monotonic
Mode, Torque, Goal, Speed, Lock, Present, Status = 33, 40, 42, 46, 55, 56, 65


def GuardedOpener():
    HardwareCalls.append("depth camera opened")
    raise RuntimeError("an offline test reached the real depth camera")


def setUpModule():
    for Patch in (patch.object(Bridge.depth_camera, "Opener", GuardedOpener),
                  patch.object(Bridge, "RaiseProcessPriority", lambda: HardwareCalls.append("priority raised") or "normal")):
        Patch.start()
        unittest.addModuleCleanup(Patch.stop)
    # Routes here fly velocity flight, as contact advances, calibration routes, stages across the encoder wrap and
    # set_motion_tuning {"flight": "velocity"} still do; stream flight (opt-in since the 2026-12-04 arm trip) is
    # TestStreamFlight's.
    VelocityFlight = patch.dict(Bridge.MotionTuningDefaults, {"flight": "velocity"})
    VelocityFlight.start()
    unittest.addModuleCleanup(VelocityFlight.stop)


class Harness(unittest.TestCase):
    """The real driver over FakeServoSerial, the arm holding (plain Hold), as TestProtectionConfirmation's replays."""

    # Where the arm starts (servo ids 1-6): 2026-10-12 16:32:43's pose, as TestProtectionConfirmation's replays.
    Start = Positions1632

    def setUp(Self):
        Self.Device = Self.enterContext(Installed(FakeServoDevice(Self.Start)))
        Self.Clock = [1000.0]
        Self.enterContext(patch.object(Bridge.time, "monotonic",
                                       lambda: RealMonotonic() if Self.Clock[0] is None else Self.Clock[0]))
        Self.Controller = Bridge.BridgeController()
        Self.Controller.RouteResumeThreaded = False
        Self.Events = Recording(Self.Controller)
        Ok, Text = Self.Controller.connect(FakePort)
        Self.assertTrue(Ok, Text)
        if Self.Controller.torque_enabled:  # connect's Goal_Position seed energises the servos
            Self.assertTrue(Self.Controller.toggle_torque()[0], Self.Controller.status)
        Self.assertTrue(Self.Controller.toggle_torque()[0], Self.Controller.status)
        Self.Frames(0.5)
        Self.assertIsNone(Self.Controller.MotionFault, Self.Controller.status)
        Self.Events.clear()

    def tearDown(Self):
        Self.assertEqual(HardwareCalls, [], "an offline test reached the depth camera or process priority")

    def Frames(Self, Seconds, Until=None):
        """Control frames at 30 Hz for Seconds, the servos stepped before each; stops early once Until() holds."""
        for _ in range(round(Seconds * 30)):
            Self.Clock[0] += 1 / 30
            Self.Device.Step(1 / 30)
            Self.Controller.refresh()
            if Until is not None and Until():
                return True
        return Until is None

    def AssertHolding(Self):
        Self.assertIsNone(Self.Controller.MotionFault, Self.Controller.status)
        Self.assertIsNone(Self.Controller.ProtectionTrip)
        Self.assertEqual(Self.Device.Torque(), dict.fromkeys(Self.Start, 1))
        Self.assertFalse(Kinds(Self.Events, "motion_fault") + Kinds(Self.Events, "protection_trip"), Self.Events)

    def AssertCoasted(Self, Words):
        Self.assertIn(Words, Self.Controller.MotionFault or "", Self.Controller.status)
        Self.assertEqual(Self.Device.Torque(), dict.fromkeys(Self.Start, 0))
        Self.assertIsNotNone(Self.Controller.ProtectionTrip)

    def Drop(Self, Joint):
        """Joint's torque drops as on the arm, the arm holding still: Torque_Enable 0, nothing else changed, and no goal
        write energises it again."""
        Self.Device.Tables[Ids[Joint]][Torque] = 0
        Self.Device.TorqueDropped.add(Ids[Joint])

    def WritesTo(Self, Joint, Since):
        return [(Address, Value) for Id, Address, Value in Self.Device.Writes(Since=Since) if Id == Ids[Joint]]

    def AssertReassertRecord(Self, Event, Joint, GoalRaw, GoalSpeed=Bridge.NORMAL_GOAL_SPEED):
        """The torque_reasserted record: the joint, its registers 0-70 from before any write, what was written (GoalSpeed:
        the hold's profile speed, 200 at rest; None: the route's share of it, which its last stop left in the register)."""
        Details = Event["details"]
        Self.assertEqual(Event["joint"], Joint)
        Registers = Details["registers"]
        Self.assertEqual((Registers["start"], len(Registers["bytes"]), Registers["packet_error"]), (0, 71, 0))
        Decoded = Registers["decoded"]
        # As it read before the re-assert wrote anything: torque off, Lock 1, position mode, its telemetry clean.
        Self.assertEqual((Decoded["Torque_Enable"], Decoded["Lock"], Decoded["Operating_Mode"], Decoded["Hardware_Error_Status"]),
                         (0, 1, 0, 0))
        Self.assertEqual((Decoded["Present_Voltage"], Decoded["Present_Temperature"], Decoded["Torque_Limit"]), (90, 30, 1000))
        for Name in ("Goal_Speed", "Acceleration", "Goal_Position", "Goal_Time", "Present_Position", "Present_Load",
                     "Present_Current", "Moving", "Model_Number"):
            Self.assertIn(Name, Decoded)
        Self.assertEqual((Details["goal_raw"], Details["torque_after"], Details["goal_speed"]),
                         (GoalRaw, 1, Decoded["Goal_Speed"] if GoalSpeed is None else GoalSpeed))
        Self.assertGreaterEqual(Details["goal_speed"], 1)
        Self.assertEqual(Details["first"]["bits"], 128)
        Self.assertEqual((Details["confirmed"]["bits"], Details["confirmed"]["lock"], Details["confirmed"]["load"]), (128, 1, 0))
        Self.assertEqual(Details["torque_reassert_version"], "clean-reassert-v3")
        json.dumps(Event)  # it goes to bridge_events.jsonl as it is


class CleanTorqueReassertTests(Harness):
    """A clean torque-off on a holding arm, and what still latches."""

    # (a) a clean torque-off: re-asserted, never a coast

    def TestAHoldingJointWhoseTorqueDropsIsReassertedInThatFrame(Self):
        Pan = Ids["shoulder_pan"]
        Self.Drop("shoulder_pan")
        Since = len(Self.Device.Received)
        Self.Frames(1 / 30)
        Self.AssertHolding()
        Events = Kinds(Self.Events, "torque_reasserted")
        Self.assertEqual(len(Events), 1, Self.Events)
        Self.AssertReassertRecord(Events[0], "shoulder_pan", Positions1632[Pan])
        # One block read of registers 0-70, before the first write; then Goal_Speed, Goal_Position, Torque_Enable 1.
        Packets = [Each for Each in Self.Device.Received[Since:] if Each[1] == Pan]
        Blocks = [Index for Index, Each in enumerate(Packets) if Each[0] == 2 and Each[2] == 0 and Each[3] == bytes([71])]
        FirstWrite = next(Index for Index, Each in enumerate(Packets) if Each[0] == 3)
        Self.assertEqual(len(Blocks), 1, Packets)
        Self.assertLess(Blocks[0], FirstWrite)
        Self.assertEqual(Self.WritesTo("shoulder_pan", Since),
                         [(Speed, Bridge.NORMAL_GOAL_SPEED), (Goal, Positions1632[Pan]), (Torque, 1)])
        # The whole frame stays far inside the control period's bus budget: under 40 packets to the joint.
        Self.assertLess(len(Packets), 40, len(Packets))
        # Not the latched fault's record, and visible in the state.
        Self.assertIsNone(Self.Controller.LastBridgeEvent)
        Glitch = Self.Controller.state_snapshot()["protection"]["glitches"][-1]
        Self.assertEqual((Glitch["servo"], Glitch["register"], Glitch["torque_after"]), ("shoulder_pan", "Torque_Enable", 1))
        Self.Frames(1.0)
        Self.AssertHolding()
        Self.assertEqual(Self.Device.Position(Pan), Positions1632[Pan], "it holds where it is")
        Self.assertEqual(len(Kinds(Self.Events, "torque_reasserted")), 1)
        # The next move starts as ever.
        Ok, Text = Self.Controller.go_home()
        Self.assertTrue(Ok, Text)

    def TestAHoldCorrectionsStopThatDropsTorqueIsReassertedAndNothingElseStops(Self):
        # No route: the lift streams a hold correction back to its hold point, and the stop that ends it drops its torque.
        Lift = Ids["shoulder_lift"]
        Servo = Self.Controller.servos["shoulder_lift"]
        with Self.Controller.lock:
            Servo.Holding = True
            Self.Controller._send_slider_target_locked(Servo, Servo.present_raw + 150, num_retry=1)
        # The drop lands after the park's own read-back (clean-reassert-v3's late case): the frame's status check catches it.
        Self.Device.DropTorqueLateOnModeWrite[Lift] = 1
        Self.assertTrue(Self.Frames(10.0, Until=lambda: Self.Device.TorqueDropsArmed), "the correction stopped")
        Self.Frames(1 / 30)
        Self.AssertHolding()
        Self.assertEqual(len(Kinds(Self.Events, "torque_reasserted")), 1, Self.Events)
        Self.assertFalse(Kinds(Self.Events, "motion_abort"))
        Self.assertFalse(Kinds(Self.Events, "torque_reasserted")[0]["details"]["timed_motion"])
        Self.assertTrue(Kinds(Self.Events, "torque_reasserted")[0]["details"]["park_signature"])
        Self.Frames(1.0)
        Self.AssertHolding()

    # (b) torque that stays off latches and coasts, as before

    def TestTorqueThatStaysOffAfterTheReassertLatchesAndCoasts(Self):
        Pan = Ids["shoulder_pan"]
        Self.Device.TorqueStaysOff.add(Pan)
        Self.Device.Tables[Pan][Torque] = 0
        Since = len(Self.Device.Received)
        Self.Frames(1 / 30)
        Self.AssertCoasted("shoulder pan torque unexpectedly off: not re-asserted, its torque still reads off after")
        Self.assertEqual(Self.WritesTo("shoulder_pan", Since)[:3],
                         [(Speed, Bridge.NORMAL_GOAL_SPEED), (Goal, Positions1632[Pan]), (Torque, 1)], "it was tried once")
        Self.assertFalse(Kinds(Self.Events, "torque_reasserted"))
        Refused = Kinds(Self.Events, "torque_not_reasserted")
        Self.assertEqual(len(Refused), 1, Self.Events)
        Self.assertEqual((Refused[0]["details"]["torque_after"], len(Refused[0]["details"]["registers"]["bytes"])), (0, 71))
        Fault = Kinds(Self.Events, "motion_fault")[0]["details"]["faults"][0]
        Self.assertEqual((Fault["servo"], Fault["bits"], Fault["lock"]), ("shoulder_pan", 128, 1))
        Self.assertIn("still reads off", Fault["not_reasserted"])
        Self.assertEqual(Self.Controller.LastBridgeEvent["kind"], "motion_fault", "the page reads the fault, not the diagnostic")

    # (c) Lock 0: a restart, never re-asserted

    def TestARestartedServoIsNeverReassertedAndLatches(Self):
        for Case in ("a brown-out while holding", "the mode write of a stop"):
            with Self.subTest(Case=Case):
                Self.setUp()
                Lift = Ids["shoulder_lift"]
                if Case == "a brown-out while holding":
                    Self.Device.Restart(Lift)
                else:
                    Servo = Self.Controller.servos["shoulder_lift"]
                    with Self.Controller.lock:
                        Servo.Holding = True
                        Self.Controller._send_slider_target_locked(Servo, Servo.present_raw + 150, num_retry=1)
                    Self.Device.DropTorqueOnModeWrite[Lift] = 1
                    Self.Device.Tables[Lift][Lock] = 0
                    Self.assertTrue(Self.Frames(10.0, Until=lambda: Self.Device.TorqueDrops))
                Since = len(Self.Device.Received)
                Self.Frames(1 / 30)
                Self.AssertCoasted("shoulder lift torque unexpectedly off: not re-asserted, its Lock reads 0: the servo restarted")
                Writes = Self.WritesTo("shoulder_lift", Since)
                Self.assertFalse([Each for Each in Writes if Each[0] == Goal or Each == (Torque, 1)], Writes)
                Self.assertFalse(Kinds(Self.Events, "torque_reasserted"))
                Refused = Kinds(Self.Events, "torque_not_reasserted")[0]["details"]
                Self.assertEqual((Refused["registers"]["decoded"]["Lock"], Refused["goal_raw"], Refused["torque_after"]),
                                 (0, None, None))
                Fault = Kinds(Self.Events, "motion_fault")[0]["details"]["faults"][0]
                Self.assertEqual((Fault["servo"], Fault["lock"]), ("shoulder_lift", 0))

    # (d) an unload or protection bit: the servo's own protection, never written over

    def TestAnUnloadOrOtherStatusBitWithTorqueOffLatches(Self):
        for Case, Bits, Words in (("overload", 32, "overload/torque unexpectedly off"),
                                  ("overcurrent", 8, "overcurrent/torque unexpectedly off"),
                                  ("overheat", 4, "overheat/torque unexpectedly off"),
                                  ("voltage warning", 1, "torque unexpectedly off/voltage"),
                                  ("the status packet's overload bit", None, "overload/torque unexpectedly off")):
            with Self.subTest(Case=Case):
                Self.setUp()
                Elbow = Ids["elbow_flex"]
                Self.Drop("elbow_flex")
                if Bits is None:
                    Self.Device.PacketErrors[Elbow] = 32
                else:
                    Self.Device.Tables[Elbow][Status] = Bits
                Since = len(Self.Device.Received)
                Self.Frames(1 / 30)
                Self.AssertCoasted("elbow flex " + Words)
                Self.assertIn("not re-asserted", Self.Controller.MotionFault)
                Writes = Self.WritesTo("elbow_flex", Since)
                Self.assertFalse([Each for Each in Writes if Each[0] == Goal or Each == (Torque, 1)], Writes)
                Self.assertFalse(Kinds(Self.Events, "torque_reasserted"))
                Self.assertTrue(Kinds(Self.Events, "torque_not_reasserted"))

    # (e) the third drop of one joint within 60 s latches

    def TestTheThirdDropOfAJointWithinAMinuteLatches(Self):
        Pan = Ids["shoulder_pan"]
        for Count in (1, 2):
            Self.Drop("shoulder_pan")
            Self.Frames(1 / 30)
            Self.AssertHolding()
            Self.assertEqual(len(Kinds(Self.Events, "torque_reasserted")), Count)
            Self.Frames(5.0)
        # Another joint's own count is its own.
        Self.Drop("elbow_flex")
        Self.Frames(1 / 30)
        Self.AssertHolding()
        Self.assertEqual([Each["joint"] for Each in Kinds(Self.Events, "torque_reasserted")],
                         ["shoulder_pan", "shoulder_pan", "elbow_flex"])
        Self.Drop("shoulder_pan")
        Since = len(Self.Device.Received)
        Self.Frames(1 / 30)
        Self.AssertCoasted("shoulder pan torque unexpectedly off: not re-asserted, its torque dropped 3 times in 60 s")
        Self.assertFalse(Self.WritesTo("shoulder_pan", Since)[:1] == [(Speed, Bridge.NORMAL_GOAL_SPEED)], "not tried again")
        Self.assertEqual(Kinds(Self.Events, "torque_not_reasserted")[0]["details"]["drops_in_window"], 2)

    def TestDropsMoreThanAMinuteApartAreEachReasserted(Self):
        for Count in (1, 2, 3, 4):
            Self.Drop("shoulder_pan")
            Self.Frames(1 / 30)
            Self.AssertHolding()
            Self.assertEqual(len(Kinds(Self.Events, "torque_reasserted")), Count)
            Self.Frames(31.0)

    # (f) never while torque is meant to be off

    def TestNothingIsReassertedAfterCoastTheEmergencyStopOrADisconnect(Self):
        for Case in ("Coast", "emergency stop", "disconnect holding"):
            with Self.subTest(Case=Case):
                Self.setUp()
                if Case == "Coast":
                    Self.assertTrue(Self.Controller.toggle_torque()[0], Self.Controller.status)
                elif Case == "emergency stop":
                    Self.Controller.emergency_stop()
                else:
                    Self.Controller.disconnect(disable_torque=False)
                    Self.Drop("shoulder_pan")
                Since = len(Self.Device.Received)
                Self.Frames(1.0)
                Self.assertFalse([Each for Each in Self.Device.Writes(Since=Since) if Each[1] in (Goal, Speed) or Each[1:] == (Torque, 1)])
                Self.assertFalse(Kinds(Self.Events, "torque_reasserted") + Kinds(Self.Events, "torque_not_reasserted"))
                if Case != "disconnect holding":
                    Self.assertEqual(Self.Device.Torque(), dict.fromkeys(Self.Start, 0), "still coasting")

    def TestNoReassertWhileTheBridgeIsNotHoldingTheArm(Self):
        # The gate itself, with a clean torque-off pair in hand: hand guiding (its floating joints are off on purpose,
        # Lock 1), a latched fault, a pending trip, torque off by the bridge, the link down. Nothing is read or written.
        Controller = Self.Controller
        Reading = (128, {"load": 0, "voltage_dv": 90, "temperature_c": 30, "lock": 1})
        Cases = {"hand guiding": lambda: setattr(Controller, "HandGuide", object()),
                 "a latched fault": lambda: setattr(Controller, "MotionFault", "Lost joint feedback: wrist_flex"),
                 "a pending trip": lambda: setattr(Controller, "ProtectionTrip", {"reason": "x", "coast_confirmed": False}),
                 "torque off by the bridge": lambda: setattr(Controller, "torque_enabled", False),
                 "the serial link down": lambda: setattr(Controller.bus, "PortLost", "gone")}
        for Case, Enter in Cases.items():
            with Self.subTest(Case=Case):
                Self.setUp()
                Controller = Self.Controller
                Self.Drop("shoulder_pan")
                Enter()
                Since = len(Self.Device.Received)
                with Controller.lock:
                    Why = Controller.ReassertCleanTorqueOff("shoulder_pan", Reading, Reading)
                Self.assertEqual(Why, "the bridge is not holding the arm")
                Self.assertEqual(len(Self.Device.Received), Since, "nothing was sent")
                Self.assertEqual(Self.Device.Register(Ids["shoulder_pan"], Torque), 0)
                Self.assertFalse(Kinds(Self.Events, "torque_reasserted"))
                Controller.HandGuide = None
                Controller.bus.PortLost = None

    def TestTorqueTurnedOffTheWayTheBridgeDoesIsNeverReasserted(Self):
        # Every joint off with Lock 0, as disable_torque leaves them (a Coast the bridge's own flag missed): latched.
        Since = len(Self.Device.Received)
        for Id in Self.Start:
            Self.Device.Tables[Id][Torque], Self.Device.Tables[Id][Lock] = 0, 0
        Self.Frames(1 / 30)
        Self.AssertCoasted("shoulder pan torque unexpectedly off: not re-asserted, its Lock reads 0")
        Self.assertFalse([Each for Each in Self.Device.Writes(Since=Since) if Each[1] == Goal or Each[1:] == (Torque, 1)])
        Self.assertEqual([Each["details"]["why"] for Each in Kinds(Self.Events, "torque_not_reasserted")],
                         ["its Lock reads 0: the servo restarted"] * 6)

    def TestOnceAFaultLatchesInAFrameNoOtherJointIsReasserted(Self):
        # The pan's torque stays off after its re-assert, so the frame latches and coasts: the lift's and the elbow's
        # clean drops in that same frame are left alone (nothing is energised just before the coast).
        Pan = Ids["shoulder_pan"]
        Self.Device.TorqueStaysOff.add(Pan)
        Self.Device.Tables[Pan][Torque] = 0
        Self.Drop("shoulder_lift")
        Self.Drop("elbow_flex")
        Since = len(Self.Device.Received)
        Self.Frames(1 / 30)
        Self.AssertCoasted("shoulder pan torque unexpectedly off: not re-asserted, its torque still reads off after")
        for Joint in ("shoulder_lift", "elbow_flex"):
            Writes = Self.WritesTo(Joint, Since)
            Self.assertFalse([Each for Each in Writes if Each[0] == Goal or Each == (Torque, 1)], Writes)
        Self.assertEqual([(Each["joint"], Each["details"]["why"]) for Each in Kinds(Self.Events, "torque_not_reasserted")][1:],
                         [("shoulder_lift", "another joint's fault latches in this frame"),
                          ("elbow_flex", "another joint's fault latches in this frame")])
        Self.assertFalse(Kinds(Self.Events, "torque_reasserted"))

    def TestAStreamingJointIsNeverReasserted(Self):
        # A joint in velocity mode would resume its last speed: latched as before.
        Lift = Ids["shoulder_lift"]
        Servo = Self.Controller.servos["shoulder_lift"]
        with Self.Controller.lock:
            Servo.Holding = True
            Self.Controller._send_slider_target_locked(Servo, Servo.present_raw + 300, num_retry=1)
        Self.Frames(2 / 30)
        Self.assertEqual(Self.Device.Register(Lift, Mode), 1)
        Self.Drop("shoulder_lift")
        Self.Frames(1 / 30)
        Self.AssertCoasted("shoulder lift torque unexpectedly off: not re-asserted, it is streaming a command")
        Self.assertFalse(Kinds(Self.Events, "torque_reasserted"))

    def TestNothingIsWrittenWithoutTheRegisterSnapshotOrTowardAFarGoal(Self):
        # The first write (Goal_Speed) energises these servos toward the goal still in the register. So no write when the
        # block read went unanswered (both tries), or when that goal is far from where the joint is: latched as before.
        for Case, Words in (("the block read goes unanswered", "its registers did not read"),
                            ("a goal far away is left in the register", "its goal register (2000) is 1198 steps from where it is")):
            with Self.subTest(Case=Case):
                Self.setUp()
                Pan = Ids["shoulder_pan"]
                Self.Drop("shoulder_pan")
                if Case == "the block read goes unanswered":
                    Left = MissReplies(Self.Device, Pan, 0, 2)
                else:
                    Self.Device.Tables[Pan][Goal:Goal + 2] = (2000).to_bytes(2, "little")
                Since = len(Self.Device.Received)
                Self.Frames(1 / 30)
                Self.AssertCoasted("shoulder pan torque unexpectedly off: not re-asserted, " + Words)
                Writes = Self.WritesTo("shoulder_pan", Since)
                Self.assertFalse([Each for Each in Writes if Each[0] == Goal or Each == (Torque, 1) or (Each[0] == Speed and Each[1] > 1)],
                                 Writes)
                Self.assertFalse(Kinds(Self.Events, "torque_reasserted"))
                if Case == "the block read goes unanswered":
                    Self.assertEqual(Left[0], 0)
                    Self.assertIn("error", Kinds(Self.Events, "torque_not_reasserted")[0]["details"]["registers"])

    # (g) the corrupted-reply streak's own re-assert is unchanged

    def TestACorruptedTorqueOffStreakStillTakesItsOwnPath(Self):
        Pan = Ids["shoulder_pan"]
        Since = len(Self.Device.Received)
        CorruptReads(Self.Device, Pan, StatusOnly1022, 10 ** 6)
        Self.Frames(0.25)
        Self.AssertHolding()
        # Its re-assert is the goal write alone, no block read, no Torque_Enable write, and its record has no registers.
        Self.assertFalse([Each for Each in Self.Device.Received[Since:] if Each[0] == 2 and Each[3] == bytes([71])])
        Self.assertEqual([Each for Each in Self.WritesTo("shoulder_pan", Since)], [(Goal, Positions1632[Pan])])
        Events = Kinds(Self.Events, "torque_reasserted")
        Self.assertEqual(len(Events), 1, Self.Events)
        Self.assertNotIn("registers", Events[0]["details"])
        Self.assertEqual(Self.Controller.TorqueReasserts, {})
        Self.Frames(0.2)
        Self.assertIn("shoulder pan torque unexpectedly off: read off on its own re-reads for 0.3 s, also after a goal write",
                      Self.Controller.MotionFault or "")

    def TestACorruptedReadingNeverStartsTheCleanReassert(Self):
        # One clean torque-off reading and one corrupted one confirm nothing either way: a streak, not a re-assert.
        Pan = Ids["shoulder_pan"]
        Since = len(Self.Device.Received)
        CorruptReads(Self.Device, Pan, {Torque: b"\x00", 60: (64001).to_bytes(2, "little")}, 2)
        Self.Frames(1 / 30)
        Self.AssertHolding()
        Self.assertFalse([Each for Each in Self.Device.Received[Since:] if Each[0] == 2 and Each[3] == bytes([71])])
        Self.assertFalse([Each for Each in Self.WritesTo("shoulder_pan", Since) if Each == (Torque, 1)])

    # the gripper keeps its squeeze; the versions

    def TestAGrippersGraspKeepsItsSqueeze(Self):
        Gripper = Ids["gripper"]
        Servo = Self.Controller.servos["gripper"]
        Jaws = Self.Device.Position(Gripper)
        Self.Device.OnStep = lambda Device, Seconds: Device.SetPosition(Gripper, Jaws)  # the object keeps the jaws there
        with Self.Controller.lock:
            Self.Controller.SqueezeGrasp(Servo, Servo.present_raw)
            Servo.Holding = True
        Squeeze = Self.Device.Register(Gripper, Goal, 2)
        Self.assertEqual(abs(Squeeze - Jaws), Bridge.GRIPPER_GRASP_SQUEEZE_RAW)
        Self.Frames(3 / 30)
        Self.Drop("gripper")
        Since = len(Self.Device.Received)
        Self.Frames(1 / 30)
        Self.AssertHolding()
        Self.assertEqual(Self.WritesTo("gripper", Since), [(Speed, Bridge.NORMAL_GOAL_SPEED), (Goal, Squeeze), (Torque, 1)])
        Self.assertTrue(Servo.GraspHold)
        Self.assertTrue(Kinds(Self.Events, "torque_reasserted")[0]["details"]["grasp_hold"])

    # clean-reassert-v2: a gripper whose jaws spring open off its object when its torque drops (2026-11-18 20:20:51)

    def Grasped(Self):
        """The gripper in a grasp hold on an object (the object keeps the jaws where they stopped); its squeeze goal and
        which way the raw value runs when the jaws open."""
        Gripper = Ids["gripper"]
        Servo = Self.Controller.servos["gripper"]
        Jaws = Self.Device.Position(Gripper)
        Self.Device.OnStep = lambda Device, Seconds: Device.SetPosition(Gripper, Jaws)
        with Self.Controller.lock:
            Self.Controller.SqueezeGrasp(Servo, Servo.present_raw)
            Servo.Holding = True
        Self.Frames(3 / 30)
        Opening = -1 if Servo.arc_inverted else 1
        return Servo, Jaws, Self.Device.Register(Gripper, Goal, 2), Opening

    def SpringsOpen(Self, Jaws, Opening, FrameSteps, ReadSteps):
        """The gripper's torque drops and the squeezed object pushes the jaws open: the frame reads them FrameSteps open,
        its own re-reads ReadSteps (a list, one per re-read, the last repeated), as the 20:20:51 frame read 662 and the
        re-reads 679 and 679 from the hold at 653."""
        Gripper = Ids["gripper"]
        Self.Device.OnStep = None
        Self.Device.SetPosition(Gripper, Jaws + Opening * FrameSteps)
        Self.Drop("gripper")
        Bus, Read, Count, Asked = Self.Controller.bus, Self.Controller.bus.read, [0], [False]

        def Reads(Register, Name, **Options):
            # The re-assert's own position re-reads come after its Lock re-reads (TorqueReassertRefusal): the frame's own
            # reading before them keeps FrameSteps.
            if Register == "Lock" and Name == "gripper":
                Asked[0] = True
            if Register == "Present_Position" and Name == "gripper" and Asked[0]:
                Self.Device.SetPosition(Gripper, Jaws + Opening * ReadSteps[min(Count[0], len(ReadSteps) - 1)])
                Count[0] += 1
            return Read(Register, Name, **Options)
        Bus.read = Reads
        Self.addCleanup(setattr, Bus, "read", Read)
        return Count

    def TestAGripperThatSprangOpenOffItsObjectIsReassertedOntoItsSqueeze(Self):
        # The 20:20:51 replay: hold at 653, squeeze goal 645, the frame read 662 (9 open), the re-reads 679 (26 open).
        Servo, Jaws, Squeeze, Opening = Self.Grasped()
        Self.SpringsOpen(Jaws, Opening, 9, [26])
        Since = len(Self.Device.Received)
        Self.Frames(1 / 30)
        Self.AssertHolding()
        # Back onto the object at the hold's squeeze (its retained goal), not where the jaws sprang to.
        Self.assertEqual(Self.WritesTo("gripper", Since), [(Speed, Bridge.NORMAL_GOAL_SPEED), (Goal, Squeeze), (Torque, 1)])
        Self.assertTrue(Servo.GraspHold)
        Event = Kinds(Self.Events, "torque_reasserted")[0]
        Self.assertEqual(Event["details"]["goal_raw"], Squeeze)
        Self.assertEqual(Event["details"]["rebound"]["reads"], [Jaws + Opening * 26] * 2)
        Self.assertEqual(Event["details"]["rebound"]["frame_raw"], Jaws + Opening * 9)
        Self.assertIn("sprung open", Event["reason"])
        Self.assertEqual(Event["details"]["torque_reassert_version"], "clean-reassert-v3")

    def TestAGripperStillSettlingIsReadOnceMore(Self):
        # The first pair of re-reads disagrees (the jaws still opening), the second agrees: re-asserted.
        Servo, Jaws, Squeeze, Opening = Self.Grasped()
        Count = Self.SpringsOpen(Jaws, Opening, 9, [18, 40, 41, 41])
        Self.Frames(1 / 30)
        Self.AssertHolding()
        Self.assertEqual(Kinds(Self.Events, "torque_reasserted")[0]["details"]["rebound"]["reads"],
                         [Jaws + Opening * Each for Each in (18, 40, 41, 41)])
        Self.assertGreaterEqual(Count[0], 4)

    def TestAGripperRereadMoreClosedThanItHeldLatches(Self):
        # Toward closed is no rebound off the object: it latches and coasts as v1.
        Servo, Jaws, Squeeze, Opening = Self.Grasped()
        Self.SpringsOpen(Jaws, Opening, 0, [-20])
        Self.Frames(1 / 30)
        Self.AssertCoasted("gripper torque unexpectedly off: not re-asserted, its position did not confirm")
        Self.assertIn("more closed than", Self.Controller.MotionFault)
        Self.assertFalse(Kinds(Self.Events, "torque_reasserted"))

    def TestAGripperFarOpenLatches(Self):
        Servo, Jaws, Squeeze, Opening = Self.Grasped()
        Self.SpringsOpen(Jaws, Opening, 10, [Bridge.GripperReboundMaxRaw + 20])
        Self.Frames(1 / 30)
        Self.AssertCoasted("past the 150 a grasp's rebound may take")
        Self.assertFalse(Kinds(Self.Events, "torque_reasserted"))

    def TestAGripperThatNeverReadsStillLatches(Self):
        Servo, Jaws, Squeeze, Opening = Self.Grasped()
        Self.SpringsOpen(Jaws, Opening, 5, [10, 30, 50, 70])
        Self.Frames(1 / 30)
        Self.AssertCoasted("the jaws did not settle")

    def TestAGripperReportingAProtectionUnloadStillLatches(Self):
        # Its own overload protection (status bit 5) is never re-asserted, rebound or not.
        Servo, Jaws, Squeeze, Opening = Self.Grasped()
        Self.SpringsOpen(Jaws, Opening, 9, [26])
        Self.Device.Tables[Ids["gripper"]][Status] = 1 << 5
        Self.Frames(1 / 30)
        Self.AssertCoasted("gripper overload")
        Self.assertFalse(Kinds(Self.Events, "torque_reasserted"))

    def TestAGripperNotHoldingAGraspKeepsV1sCheck(Self):
        # The same rebound on a gripper that holds no grasp (GraspHold off): v1's position check, which latches.
        Servo, Jaws, Squeeze, Opening = Self.Grasped()
        Servo.GraspHold = False
        Self.SpringsOpen(Jaws, Opening, 9, [26])
        Self.Frames(1 / 30)
        Self.AssertCoasted("its position did not confirm (read")

    def TestHealthAndTheStateReportTheVersion(Self):
        Self.assertEqual(Bridge.health()["torque_reassert_version"], "clean-reassert-v3")
        Self.assertEqual(Self.Controller.state_snapshot()["torque_reassert_version"], "clean-reassert-v3")
        # The bridge's code version, bumped with this change (torque-reassert-2026-11-13) and by each bridge change since
        # (the latest pins its own: TestContactStop): a bridge restarted on it reports it (RestartBridge.ps1).
        Version = json.loads((Path(Bridge.__file__).resolve().parent / "BridgeVersion.json").read_text(encoding="utf-8"))["Version"]
        Self.assertEqual(Bridge.health()["bridge_version"], Version)


class RouteTests(Harness):
    """A route whose stop drops a joint's torque: Home from a pose a little off it (every arm joint moves, two stages)."""

    Start = {1: 3300, 2: 3000, 3: 2500, 4: 700, 5: 1529, 6: 701}

    def StartHome(Self):
        Ok, Text = Self.Controller.go_home()
        Self.assertTrue(Ok, Text)
        Self.Frames(6 / 30)
        Self.assertIsNotNone(Self.Controller.MotionRoute)
        Self.assertEqual(Self.Device.Register(Ids["shoulder_pan"], Mode), 1, "the pan is on the route, in velocity mode")

    def TestARoutesFinalStopThatDropsPanTorqueIsReassertedAndTheArmHolds(Self):
        # Home, every joint moving. The pan's stop at the route end (its next Operating_Mode write, velocity to position)
        # clears its torque, as recorded: Lock 1, its goal, speed and mode as the stop wrote them.
        Pan = Ids["shoulder_pan"]
        Self.StartHome()
        # The drop lands after the stop's own read-back (the late case), so the frame's status check catches it.
        Self.Device.DropTorqueLateOnModeWrite[Pan] = 1
        Self.assertTrue(Self.Frames(20.0, Until=lambda: Self.Device.TorqueDropsArmed), "the pan stopped")
        Self.assertEqual(Self.Device.Register(Pan, Torque), 1, "it lands at the next step")
        Self.assertEqual((Self.Device.Register(Pan, Mode), Self.Device.Register(Pan, Lock)), (0, 1))
        # The other joints are still arriving: the route is running in the frame the pan's torque reads off.
        Self.assertIsNotNone(Self.Controller.MotionRoute)
        Where = Self.Device.Position(Pan)
        Self.Frames(1 / 30)
        Self.AssertHolding()
        Events = Kinds(Self.Events, "torque_reasserted")
        Self.assertEqual(len(Events), 1, Self.Events)
        Self.AssertReassertRecord(Events[0], "shoulder_pan", Where, GoalSpeed=None)
        Self.assertLess(Events[0]["details"]["goal_speed"], Bridge.NORMAL_GOAL_SPEED, "Home's own speed share")
        Self.assertTrue(Events[0]["details"]["timed_motion"])
        Self.assertEqual(Self.Device.Position(Pan), Where)
        Self.assertEqual(Self.Device.Register(Pan, Goal, 2), Where, "its goal is where it is: no jump")
        Self.assertFalse(Kinds(Self.Events, "torque_not_reasserted"))
        # The route does not carry on blind: it stops holding (torque on) and says why; nothing resumes it.
        Self.assertIsNone(Self.Controller.MotionRoute)
        Self.assertIsNone(Self.Controller.RouteResume)
        Self.assertIn("shoulder_pan torque dropped and was re-asserted", Self.Controller.status)
        Abort = Kinds(Self.Events, "motion_abort")
        Self.assertTrue(Abort and Abort[0]["details"]["torque_reasserted"], Self.Events)
        Held = {Id: Self.Device.Position(Id) for Id in Self.Start}
        Self.Frames(1.0)
        Self.AssertHolding()
        Self.assertEqual({Id: Self.Device.Position(Id) for Id in Self.Start}, Held, "every joint holds where it stopped")
        Self.assertEqual(len(Kinds(Self.Events, "torque_reasserted")), 1)
        # Planned again from where the arm holds: Home runs to its end.
        Ok, Text = Self.Controller.go_home()
        Self.assertTrue(Ok, Text)
        Self.assertTrue(Self.Frames(30.0, Until=lambda: Self.Controller.MotionRoute is None), Self.Controller.status)
        Self.AssertHolding()
        Self.assertEqual(len(Kinds(Self.Events, "torque_reasserted")), 1)

    @patch.object(Bridge, "ParkWhereStopped", False)  # its last check: the pan stays put; parked where it stopped, the
    # hold integral would walk it the rest of the way onto its target (gravity-ff-v3, TestGravityHold)
    def TestAOneJointMovesLastStopThatDropsTorqueIsReassertedAfterTheRouteEnded(Self):
        # Only the pan moves, so its stop ends the route in that same frame: the torque reads off a frame later, the
        # arm at rest. Re-asserted, and there is nothing to stop.
        Pan = Ids["shoulder_pan"]
        Ok, Text = Self.Controller.move_servo("shoulder_pan", Self.Start[Pan] + 120)
        Self.assertTrue(Ok, Text)
        Self.Frames(4 / 30)
        Self.assertEqual(Self.Device.Register(Pan, Mode), 1)
        Self.Device.DropTorqueLateOnModeWrite[Pan] = 1
        Self.assertTrue(Self.Frames(20.0, Until=lambda: Self.Device.TorqueDropsArmed), "the pan stopped")
        Self.assertIsNone(Self.Controller.MotionRoute, "its stop ended the route")
        Where = Self.Device.Position(Pan)
        Self.Frames(1 / 30)
        Self.AssertHolding()
        Events = Kinds(Self.Events, "torque_reasserted")
        Self.assertEqual(len(Events), 1, Self.Events)
        Self.AssertReassertRecord(Events[0], "shoulder_pan", Where)
        Self.assertFalse(Events[0]["details"]["timed_motion"])
        Self.assertFalse(Kinds(Self.Events, "motion_abort"))
        Self.Frames(1.0)
        Self.AssertHolding()
        Self.assertEqual(Self.Device.Position(Pan), Where)

    def TestTheRouteStopsHoldingWhenAJointDropsWhileOthersStillMove(Self):
        # The pan is put into its position hold early in the route (the stop a joint gets on reaching the route's end,
        # run here by hand), so every other joint is still moving in the frame its torque reads off.
        Pan = Ids["shoulder_pan"]
        Self.StartHome()
        Servo = Self.Controller.servos["shoulder_pan"]
        Self.Device.DropTorqueLateOnModeWrite[Pan] = 1
        with Self.Controller.lock:
            Self.Controller._stop_slider_velocity_locked(Servo, hold_target=False, num_retry=1)
        Self.assertEqual(Self.Device.Register(Pan, Torque), 1, "the late drop lands at the next step")
        Self.assertIsNotNone(Self.Controller.MotionRoute)
        Self.Frames(1 / 30)
        Self.AssertHolding()
        Self.assertEqual(len(Kinds(Self.Events, "torque_reasserted")), 1, Self.Events)
        Self.assertTrue(Kinds(Self.Events, "torque_reasserted")[0]["details"]["timed_motion"])
        Self.assertIsNone(Self.Controller.MotionRoute)
        Self.assertIn("torque dropped and was re-asserted", Self.Controller.status)
        Self.assertTrue(Kinds(Self.Events, "motion_abort")[0]["details"]["torque_reasserted"])
        Self.assertEqual({Self.Device.Register(Id, Mode) for Id in Self.Start}, {0}, "every joint held in position mode")
        Held = {Id: Self.Device.Position(Id) for Id in Self.Start}
        Self.Frames(1.0)
        Self.AssertHolding()
        Self.assertEqual({Id: Self.Device.Position(Id) for Id in Self.Start}, Held)

class StreamRouteTests(Harness):
    """The same Home in stream flight (opt-in, set_motion_tuning): the arm joints stay in position mode, each streaming
    a goal inside its checked room. A joint whose torque drops mid-route is never re-asserted onto that goal ahead of it
    (it is streaming a command): latched and coasted, as in velocity flight. Stop holds every joint where it is."""

    Start = RouteTests.Start

    def StartHome(Self):
        Ok, Text = Self.Controller.SetMotionTuning({"flight": "stream"})
        Self.assertTrue(Ok, Text)
        Ok, Text = Self.Controller.go_home()
        Self.assertTrue(Ok, Text)
        Self.Frames(6 / 30)
        Route = Self.Controller.MotionRoute
        Self.assertIsNotNone(Route)
        Self.assertEqual(Route["Flight"], "stream")
        Pan = Self.Controller.servos["shoulder_pan"]
        Self.assertEqual(Self.Device.Register(Ids["shoulder_pan"], Mode), 0, "the pan streams in position mode")
        Self.assertIsNotNone(Pan.command_raw)
        Self.assertIsNotNone(Pan.StreamGoalHw)
        Self.assertGreater(abs(Self.Device.Register(Ids["shoulder_pan"], Goal, 2) - Self.Device.Position(Ids["shoulder_pan"])), 2,
                           "its goal is ahead of it")

    def TestAStreamedJointWhoseTorqueDropsMidRouteIsNeverReassertedOntoItsGoal(Self):
        Self.StartHome()
        Self.Drop("shoulder_pan")
        Since = len(Self.Device.Received)
        Self.assertTrue(Self.Frames(4 / 30, Until=lambda: Self.Controller.MotionFault is not None))
        Self.AssertCoasted("shoulder pan torque unexpectedly off: not re-asserted, it is streaming a command")
        Self.assertIsNone(Self.Controller.MotionRoute)
        Self.assertFalse(Kinds(Self.Events, "torque_reasserted"))
        Self.assertNotIn((Torque, 1), Self.WritesTo("shoulder_pan", Since))

    def TestStopMidRouteHoldsEveryJointWhereItIs(Self):
        Self.StartHome()
        Self.Frames(4 / 30)
        Self.assertIsNotNone(Self.Controller.MotionRoute)
        Ok, Text = Self.Controller.StopMotion()
        Self.assertTrue(Ok, Text)
        Self.assertIsNone(Self.Controller.MotionRoute)
        Arm = [Ids[Name] for Name in Bridge.MOTOR_NAMES if Name != Bridge.GRIPPER_NAME]
        for Id in Arm:
            Self.assertEqual(Self.Device.Register(Id, Mode), 0, Id)
            # The goal streamed ahead is replaced by the hold where the joint is, and the hold's profile is back.
            Self.assertLessEqual(abs(Self.Device.Register(Id, Goal, 2) - Self.Device.Position(Id)), 2, Id)
            Self.assertEqual(Self.Device.Register(Id, 41), Bridge.NORMAL_ACCELERATION, Id)
        Self.assertTrue(all(Servo.StreamGoalHw is None and Servo.command_raw is None
                            for Servo in Self.Controller.servos.values()))
        Held = {Id: Self.Device.Position(Id) for Id in Arm}
        Self.Frames(1.0)
        Self.AssertHolding()
        for Id in Arm:
            Self.assertLessEqual(abs(Self.Device.Position(Id) - Held[Id]), 2, Id)


class HomeCloseTests(Harness):
    """Home with the jaws open: its last stage closes them once the arm has arrived, and every arm joint parks as that
    stage begins (velocity to position mode), the write that clears a servo's torque on the arm. 2026-11-19 18:57:21 and
    19:01:40 (bridge_events.jsonl, UTC 02:57:21 and 03:01:40): the wrist flex's torque read off 25 and 29 ms after that
    park, on stage 17/17 and 20/20 with the gripper at 1711 just starting toward 700, and the stop that followed left
    the jaws open at Home until Home was pressed again."""

    Start = {1: 3300, 2: 3000, 3: 2500, 4: 700, 5: 1529, 6: 1200}

    def HomeUntilTheWristParks(Self):
        """Home, run until the wrist flex's park drops its torque: (the route's last stage index, Home's gripper goal)."""
        Flex = Ids["wrist_flex"]
        Ok, Text = Self.Controller.go_home()
        Self.assertTrue(Ok, Text)
        Path = Self.Controller.MotionRoute["Path"]
        Arm = [Name for Name in Bridge.MOTOR_NAMES if Name != Bridge.GRIPPER_NAME]
        Self.assertTrue(len(Path) >= 2 and all(Path[-1][Name] == Path[-2][Name] for Name in Arm), "the close is its own stage")
        Self.assertNotEqual(Path[-1]["gripper"], Path[-2]["gripper"])
        Self.Frames(6 / 30)
        Self.assertEqual(Self.Device.Register(Flex, Mode), 1, "the wrist flex is on the route, in velocity mode")
        Self.Device.DropTorqueLateOnModeWrite[Flex] = 1
        Self.assertTrue(Self.Frames(30.0, Until=lambda: Self.Device.TorqueDropsArmed), "the wrist flex parked")
        return len(Path) - 1, Path[-1]["gripper"]

    def TestHomesCloseGoesOnWhenTheWristsParkDropsItsTorque(Self):
        Flex = Ids["wrist_flex"]
        Last, Closed = Self.HomeUntilTheWristParks()
        # The park came as the close began: the arm has arrived, and only the jaws still move.
        Route = Self.Controller.MotionRoute
        Self.assertIsNotNone(Route)
        Self.assertEqual(Route["Index"], Last)
        Self.assertEqual(Self.Device.Register(Flex, Torque), 1, "the late drop lands at the next step")
        Where = Self.Device.Position(Flex)
        Self.Frames(1 / 30)
        Self.AssertHolding()
        Events = Kinds(Self.Events, "torque_reasserted")
        Self.assertEqual(len(Events), 1, Self.Events)
        Self.AssertReassertRecord(Events[0], "wrist_flex", Where, GoalSpeed=None)
        Self.assertTrue(Events[0]["details"]["timed_motion"])
        Self.assertEqual((Events[0]["details"]["route_stage"], Events[0]["details"]["route_stages"]), (Last + 1, Last + 1))
        # The route goes on: nothing is left on it for the arm, which holds as it does at rest. No stop, no abort.
        Self.assertIs(Self.Controller.MotionRoute, Route)
        Self.assertFalse(Kinds(Self.Events, "motion_abort"), Self.Events)
        Kept = Kinds(Self.Events, "gripper_stage_kept")
        Self.assertEqual([Each["details"]["joints"] for Each in Kept], [["wrist_flex"]])
        Self.assertIsNone(Self.Controller.LastBridgeEvent, "a diagnostic record: not the page's last fault or abort")
        json.dumps(Kept[0])
        # The one Home press ends with the jaws closed at Home. (This servo model stops a velocity command under 15
        # steps/s, so its close rests a step or two outside the goal tolerance, with the drop or without.)
        Self.assertTrue(Self.Frames(30.0, Until=lambda: Self.Controller.MotionRoute is None), Self.Controller.status)
        Self.Frames(1.0)
        Self.AssertHolding()
        Self.assertLessEqual(abs(Self.Device.Position(Ids["gripper"]) - Closed), Bridge.GRIPPER_GOAL_TOLERANCE_RAW + 2)
        Self.assertLessEqual(abs(Self.Device.Position(Flex) - Where), Bridge.SLIDER_GOAL_TOLERANCE_RAW)
        Self.assertEqual(len(Kinds(Self.Events, "torque_reasserted")), 1)
        Self.assertFalse(Kinds(Self.Events, "motion_abort"))

    def TestAnArmStagesDropStillStopsHomeBeforeItsClose(Self):
        # The pan put into its position hold while the arm still flies (as RouteTests): the route stops holding as
        # before, the jaws still open. Only the stage that moves the gripper alone goes on.
        Pan = Ids["shoulder_pan"]
        Ok, Text = Self.Controller.go_home()
        Self.assertTrue(Ok, Text)
        Self.Frames(6 / 30)
        Self.assertLess(Self.Controller.MotionRoute["Index"], len(Self.Controller.MotionRoute["Path"]) - 1)
        Self.Device.DropTorqueLateOnModeWrite[Pan] = 1
        with Self.Controller.lock:
            Self.Controller._stop_slider_velocity_locked(Self.Controller.servos["shoulder_pan"], hold_target=False, num_retry=1)
        Self.Frames(1 / 30)
        Self.AssertHolding()
        Self.assertIsNone(Self.Controller.MotionRoute)
        Self.assertIn("torque dropped and was re-asserted", Self.Controller.status)
        Self.assertTrue(Kinds(Self.Events, "motion_abort")[0]["details"]["torque_reasserted"])
        Self.assertFalse(Kinds(Self.Events, "gripper_stage_kept"))
        Self.assertEqual(Self.Device.Position(Ids["gripper"]), Self.Start[Ids["gripper"]], "the jaws have not moved")


class ParkDropTests(Harness):
    """clean-reassert-v3 (2026-11-22): all 75 recorded drops came right after _stop_slider_velocity_locked's park, with
    status 0, Lock 1, mode 0 and the park's goal and speed still in the registers. The park now reads Torque_Enable back
    and re-asserts such a drop at once (torque_park_reasserted); one the frame's status check catches instead counts toward
    TorqueParkReassertLimit, not TorqueReassertLimit. Everything else latches as before."""

    def Park(Self, Joint, Late=False):
        """Park Joint where it is (as a stop does), its torque dropping on that park's mode write (Late: just after the
        park's own read-back, so the frame's status check catches it). Returns the index into Received before the park."""
        Id = Ids[Joint]
        (Self.Device.DropTorqueLateOnModeWrite if Late else Self.Device.DropTorqueOnModeWrite)[Id] = 1
        Since = len(Self.Device.Received)
        with Self.Controller.lock:
            Self.Controller._stop_slider_velocity_locked(Self.Controller.servos[Joint], hold_target=False, num_retry=1)
        return Since

    def ParkWrites(Self, Joint, Since):
        """The writes to Joint from Since on that come after its park's own last write (the profile Goal_Speed)."""
        Writes = Self.WritesTo(Joint, Since)
        Last = max(Index for Index, Each in enumerate(Writes) if Each[0] == Speed)
        return Writes[Last + 1:]

    # (1) a park drop: re-asserted inline, not counted toward the limit, the third in 60 s does not latch

    def TestAParkDropIsReassertedInlineAndTheThirdInAMinuteDoesNotLatch(Self):
        Lift = Ids["shoulder_lift"]
        Servo = Self.Controller.servos["shoulder_lift"]
        for Count in range(1, 6):
            Since = Self.Park("shoulder_lift")
            Self.assertEqual(Self.Device.TorqueDrops[-1][0], Lift, "its torque dropped on the park's mode write")
            Self.assertEqual(Self.Device.Register(Lift, Torque), 1, "re-asserted within the park itself")
            Self.assertEqual(Self.ParkWrites("shoulder_lift", Since), [(Goal, Servo.ParkGoalRaw), (Torque, 1)])
            Events = Kinds(Self.Events, "torque_park_reasserted")
            Self.assertEqual(len(Events), Count, Self.Events)
            Self.Frames(1 / 30)
            Self.AssertHolding()
            Self.Frames(5.0)
            Self.AssertHolding()
        # None of them counts toward TorqueReassertLimit; the frame's own re-assert never ran.
        Self.assertFalse(Self.Controller.TorqueReasserts.get("shoulder_lift"))
        Self.assertEqual(len(Self.Controller.TorqueParkReasserts["shoulder_lift"]), 5)
        Self.assertFalse(Kinds(Self.Events, "torque_reasserted") + Kinds(Self.Events, "torque_not_reasserted"))
        Self.assertIsNone(Self.Controller.LastBridgeEvent, "a diagnostic record, not the page's last fault")
        # The record: the joint, its registers as the drop left them (before the re-assert wrote anything), the timing.
        Event = Kinds(Self.Events, "torque_park_reasserted")[-1]
        Details, Decoded = Event["details"], Event["details"]["registers"]["decoded"]
        Self.assertEqual(Event["joint"], "shoulder_lift")
        Self.assertEqual((Decoded["Torque_Enable"], Decoded["Lock"], Decoded["Operating_Mode"], Decoded["Hardware_Error_Status"]),
                         (0, 1, 0, 0))
        Self.assertEqual((Decoded["Goal_Position"], Decoded["Goal_Speed"]), (Details["hold_raw"], Details["goal_speed"]))
        Self.assertEqual((Details["status"]["bits"], Details["status"]["lock"], Details["torque_after"]), (128, 1, 1))
        Self.assertEqual((Details["park_drops_in_window"], Details["park_limit"]), (5, Bridge.TorqueParkReassertLimit))
        Self.assertGreaterEqual(Details["reasserted_ms_after_park_start"], Details["read_off_ms_after_park_start"])
        Self.assertEqual(Details["torque_reassert_version"], "clean-reassert-v3")
        json.dumps(Event)
        Glitch = Self.Controller.state_snapshot()["protection"]["glitches"][-1]
        Self.assertEqual((Glitch["servo"], Glitch["torque_after"]), ("shoulder_lift", 1))

    def TestAHoldCorrectionsStopThatDropsTorqueIsReassertedInline(Self):
        # The recorded case end to end: the lift's hold correction streams back to its hold point, and its stop (the park)
        # drops the torque on its mode write. Re-asserted inside that stop: no frame ever reads it off.
        Lift = Ids["shoulder_lift"]
        Servo = Self.Controller.servos["shoulder_lift"]
        with Self.Controller.lock:
            Servo.Holding = True
            Self.Controller._send_slider_target_locked(Servo, Servo.present_raw + 150, num_retry=1)
        Self.Device.DropTorqueOnModeWrite[Lift] = 1
        Self.assertTrue(Self.Frames(10.0, Until=lambda: Self.Device.TorqueDrops), "the correction stopped")
        Self.assertEqual(Self.Device.Register(Lift, Torque), 1)
        Self.Frames(1.0)
        Self.AssertHolding()
        Self.assertEqual(len(Kinds(Self.Events, "torque_park_reasserted")), 1, Self.Events)
        Self.assertFalse(Kinds(Self.Events, "torque_reasserted") + Kinds(Self.Events, "motion_abort"))

    def TestARoutesFinalStopThatDropsTorqueGoesOnWithoutAStop(Self):
        # Home from a pose a little off it, the pan's route-end park dropping its torque: re-asserted in the park, so the
        # route is never stopped, and Home runs to its end.
        Self.Controller.disconnect(disable_torque=False)
        Self.Start = RouteTests.Start
        Self.setUp()
        Pan = Ids["shoulder_pan"]
        Ok, Text = Self.Controller.go_home()
        Self.assertTrue(Ok, Text)
        Self.Frames(6 / 30)
        Self.assertEqual(Self.Device.Register(Pan, Mode), 1)
        Self.Device.DropTorqueOnModeWrite[Pan] = 1
        Self.assertTrue(Self.Frames(30.0, Until=lambda: Self.Device.TorqueDrops), "the pan parked")
        Self.assertTrue(Self.Frames(30.0, Until=lambda: Self.Controller.MotionRoute is None), Self.Controller.status)
        Self.Frames(1.0)
        Self.AssertHolding()
        Self.assertEqual([Each["joint"] for Each in Kinds(Self.Events, "torque_park_reasserted")], ["shoulder_pan"])
        Self.assertTrue(Kinds(Self.Events, "torque_park_reasserted")[0]["details"]["timed_motion"])
        Self.assertFalse(Kinds(Self.Events, "motion_abort") + Kinds(Self.Events, "torque_reasserted"), Self.Events)

    def TestParkDropsTheFrameCatchesDoNotCountTowardTheLimitButOtherDropsStillDo(Self):
        # Four late park drops in a minute: each the frame's to re-assert, none counted toward TorqueReassertLimit.
        for Count in range(1, 5):
            Since = Self.Park("shoulder_lift", Late=True)
            Self.assertEqual(Self.ParkWrites("shoulder_lift", Since), [], "the park read its torque on")
            Self.Frames(1 / 30)
            Self.AssertHolding()
            Events = Kinds(Self.Events, "torque_reasserted")
            Self.assertEqual(len(Events), Count, Self.Events)
            Self.assertTrue(Events[-1]["details"]["park_signature"])
            Self.assertEqual(Events[-1]["details"]["park_drops_in_window"], Count)
            Self.Frames(2.0)
        Self.assertFalse(Self.Controller.TorqueReasserts.get("shoulder_lift"))
        # A drop with no park before it (the arm holding still) is the old kind: two are re-asserted, the third latches.
        for Count in (1, 2):
            Self.Drop("shoulder_lift")
            Self.Frames(1 / 30)
            Self.AssertHolding()
            Self.assertFalse(Kinds(Self.Events, "torque_reasserted")[-1]["details"]["park_signature"])
            Self.assertEqual(len(Self.Controller.TorqueReasserts["shoulder_lift"]), Count)
            Self.Frames(2.0)
        Self.Drop("shoulder_lift")
        Self.Frames(1 / 30)
        Self.AssertCoasted("shoulder lift torque unexpectedly off: not re-asserted, its torque dropped 3 times in 60 s")

    def TestAParkDropOnceItsRegistersChangedCountsAsAnyOther(Self):
        # The goal in its register is no longer the park's (another goal written since): not the park's signature.
        Lift = Ids["shoulder_lift"]
        for _ in range(2):
            Self.Drop("shoulder_lift")
            Self.Frames(1 / 30)
            Self.Frames(2.0)
        Self.AssertHolding()
        Self.Park("shoulder_lift", Late=True)
        Self.Device.Tables[Lift][Goal:Goal + 2] = (Self.Controller.servos["shoulder_lift"].ParkGoalRaw + 12).to_bytes(2, "little")
        Self.Frames(1 / 30)
        Self.AssertCoasted("shoulder lift torque unexpectedly off: not re-asserted, its torque dropped 3 times in 60 s")
        Self.assertFalse(Kinds(Self.Events, "torque_not_reasserted")[-1]["details"]["park_signature"])

    def TestParkDropsPastTheirOwnCapLatch(Self):
        # A servo that truly keeps failing: past TorqueParkReassertLimit in the window, the park refuses and the frame latches.
        with patch.object(Bridge, "TorqueParkReassertLimit", 3):
            for Count in range(1, 4):
                Self.Park("shoulder_lift")
                Self.Frames(1 / 30)
                Self.AssertHolding()
                Self.assertEqual(len(Kinds(Self.Events, "torque_park_reasserted")), Count)
                Self.Frames(2.0)
            Since = Self.Park("shoulder_lift")
            Self.assertEqual(Self.ParkWrites("shoulder_lift", Since), [], "not re-asserted past the cap")
            Self.assertIn("4 times in 60 s (limit 3)", Kinds(Self.Events, "torque_park_not_reasserted")[-1]["details"]["why"])
            Self.Frames(1 / 30)
            Self.AssertCoasted("shoulder lift torque unexpectedly off: not re-asserted, its torque dropped right after its "
                               "park 4 times in 60 s (limit 3)")
        # The refused ones are not counted.
        Self.assertEqual(len(Self.Controller.TorqueParkReasserts["shoulder_lift"]), 3)

    # (3) torque turned off on purpose is never turned on again

    def TestCoastsOwnStopNeverReassertsADrop(Self):
        # Coast stops every joint (each one parked) just before its torque-off: a drop on those parks is left off.
        for Id in Self.Start:
            Self.Device.DropTorqueOnModeWrite[Id] = 1
        Since = len(Self.Device.Received)
        Self.assertTrue(Self.Controller.toggle_torque()[0], Self.Controller.status)
        Self.assertFalse(Self.Controller.torque_enabled)
        Self.assertFalse(Self.Controller.CoastRequested)
        Self.Frames(1.0)
        Self.assertEqual(Self.Device.Torque(), dict.fromkeys(Self.Start, 0))
        Self.assertFalse([Each for Each in Self.Device.Writes(Since=Since) if Each[1:] == (Torque, 1)])
        Self.assertFalse(Kinds(Self.Events, "torque_park_reasserted") + Kinds(Self.Events, "torque_park_not_reasserted"))

    def TestNoParkReassertWhileTorqueIsMeantOff(Self):
        # A park with torque meant off (the bridge coasting, the emergency stop, hand guiding, a latched fault, a pending
        # trip, the link down): its torque is not even read back, nothing is written after the park's own writes.
        Controller = Self.Controller
        Cases = {"coasting": lambda: Self.assertTrue(Self.Controller.toggle_torque()[0]),
                 "emergency stop": lambda: Self.Controller.emergency_stop(),
                 "hand guiding": lambda: setattr(Self.Controller, "HandGuide", object()),
                 "a latched fault": lambda: setattr(Self.Controller, "MotionFault", "Lost joint feedback: wrist_flex"),
                 "a pending trip": lambda: setattr(Self.Controller, "ProtectionTrip", {"reason": "x", "coast_confirmed": False}),
                 "Coast's own stop": lambda: setattr(Self.Controller, "CoastRequested", True)}
        for Case, Enter in Cases.items():
            with Self.subTest(Case=Case):
                Self.setUp()
                Enter()
                if Self.Controller.bus is None:  # the emergency stop disconnects: nothing to park
                    continue
                Since = Self.Park("shoulder_lift")
                Self.assertFalse([Each for Each in Self.WritesTo("shoulder_lift", Since) if Each == (Torque, 1)])
                Self.assertFalse([Each for Each in Self.Device.Received[Since:]
                                  if Each[0] == 2 and Each[1] == Ids["shoulder_lift"] and Each[2] == Torque])
                Self.assertFalse(Kinds(Self.Events, "torque_park_reasserted"))
                Self.assertEqual(Self.Device.Register(Ids["shoulder_lift"], Torque), 0)
                Self.Controller.HandGuide = None
                Self.Controller.CoastRequested = False

    # (4) an error bit or Lock 0: never re-enabled

    def TestAParkDropWithAnErrorBitOrLock0IsNeverReenabled(Self):
        for Case, Setup, Words in (
                ("Lock 0 (a restart)", lambda Table, Id: Table.__setitem__(Lock, 0),
                 "torque unexpectedly off: not re-asserted, its Lock reads 0: the servo restarted"),
                ("overload bit", lambda Table, Id: Table.__setitem__(Status, 32), "overload/torque unexpectedly off"),
                ("overheat bit", lambda Table, Id: Table.__setitem__(Status, 4), "overheat/torque unexpectedly off"),
                ("voltage bit", lambda Table, Id: Table.__setitem__(Status, 1), "torque unexpectedly off/voltage")):
            # (A status packet's own error byte fails the park's read-back before any of this: the park raises, as before.)
            with Self.subTest(Case=Case):
                Self.setUp()
                Id = Ids["shoulder_lift"]
                Setup(Self.Device.Tables[Id], Id)
                Since = Self.Park("shoulder_lift")
                Self.assertEqual(Self.ParkWrites("shoulder_lift", Since), [], "nothing written after the park's own writes")
                Self.assertEqual(Self.Device.Register(Id, Torque), 0)
                Self.assertFalse(Kinds(Self.Events, "torque_park_reasserted"))
                Self.assertTrue(Kinds(Self.Events, "torque_park_not_reasserted"), Self.Events)
                Self.Frames(1 / 30)
                Self.AssertCoasted("shoulder lift " + Words)
                Self.assertFalse([Each for Each in Self.WritesTo("shoulder_lift", Since) if Each == (Torque, 1)])
                Self.assertFalse(Kinds(Self.Events, "torque_reasserted"))

    def TestAParkDropOutsideTheSignaturesTemperatureOrSupplyIsNotReassertedInline(Self):
        # Hot (at the 60 C software limit) or a supply outside 6-14 V: the park leaves it to the frame's status check,
        # where it counts toward the 2-per-60-s limit as any drop without the park's signature.
        for Case, Setup, Words in (("hot", lambda Id: Self.Device.SetTemperature(Id, Bridge.ProtectionTemperatureC),
                                    "its temperature reads 60 C"),
                                   ("low supply", lambda Id: Self.Device.SetVoltage(Id, 5.0), "its supply reads 50 dV")):
            with Self.subTest(Case=Case):
                Self.setUp()
                Id = Ids["shoulder_lift"]
                Setup(Id)
                Since = Self.Park("shoulder_lift")
                Self.assertEqual(Self.ParkWrites("shoulder_lift", Since), [])
                Self.assertIn(Words, Kinds(Self.Events, "torque_park_not_reasserted")[0]["details"]["why"])
                with Self.Controller.lock:
                    Self.Controller._check_servo_faults_locked(["shoulder_lift"])
                Self.assertFalse(Kinds(Self.Events, "torque_reasserted")[-1]["details"]["park_signature"])
                Self.assertEqual(len(Self.Controller.TorqueReasserts["shoulder_lift"]), 1)


class FakeBusTests(unittest.TestCase):
    """The rules on test_bridge_home's FakeBus (no block read: the record says so, and the re-assert goes on)."""

    def OffUntilWritten(Self, Bus, Joint, StaysOff=False):
        """Joint's Torque_Enable reads 0 until a Torque_Enable 1 write reaches it (never, with StaysOff)."""
        Read, Write, State = Bus.read, Bus.write, {"On": 0}

        def Reads(Reg, Name, **Options):
            if Reg == "Torque_Enable" and Name == Joint:
                return State["On"]
            return Read(Reg, Name, **Options)

        def Writes(Reg, Name, Value, **Options):
            if Reg == "Torque_Enable" and Name == Joint and Value and not StaysOff:
                State["On"] = 1
            return Write(Reg, Name, Value, **Options)
        Bus.read, Bus.write = Reads, Writes
        return State

    def TestACleanTorqueOffIsReassertedWithoutABlockRead(Self):
        Controller, Bus = MakeController()
        Events = Recording(Controller)
        for Register, Value in (("Present_Voltage", 90), ("Present_Temperature", 27)):
            Bus.registers[(Register, "elbow_flex")] = Value
        Self.OffUntilWritten(Bus, "elbow_flex")
        Controller.refresh()
        Self.assertIsNone(Controller.MotionFault, Controller.status)
        Self.assertTrue(Bus.torque_enabled)
        Raw = Controller.servos["elbow_flex"].present_raw
        Self.assertEqual([Each for Each in Bus.writes if Each[1] == "elbow_flex"],
                         [("Goal_Speed", "elbow_flex", Bridge.NORMAL_GOAL_SPEED), ("Goal_Position", "elbow_flex", Raw),
                          ("Torque_Enable", "elbow_flex", 1)])
        Event = Kinds(Events, "torque_reasserted")[0]
        Self.assertEqual(Event["details"]["registers"], {"unavailable": "this bus has no block read"})
        Self.assertEqual(Event["details"]["confirmed"], {"bits": 128, "load": 0, "voltage_dv": 90, "temperature_c": 27, "lock": 1})

    def TestAPositionThatDoesNotConfirmIsNotAGoal(Self):
        # The joint's two position re-reads disagree with the frame's reading: no goal is written, and it latches.
        Controller, Bus = MakeController()
        Events = Recording(Controller)
        Self.OffUntilWritten(Bus, "shoulder_pan")
        Read, Count = Bus.read, [0]

        def Jumps(Reg, Name, **Options):
            if Reg == "Present_Position" and Name == "shoulder_pan":
                Count[0] += 1
                if Count[0] > 1:
                    return 28
            return Read(Reg, Name, **Options)
        Bus.read = Jumps
        Controller.refresh()
        Self.assertIn("shoulder pan torque unexpectedly off: not re-asserted, its position did not confirm", Controller.MotionFault)
        Self.assertFalse([Each for Each in Bus.writes if Each[:2] == ("Goal_Position", "shoulder_pan")])
        Self.assertFalse(Kinds(Events, "torque_reasserted"))


def load_tests(Loader, Tests, Pattern):
    """`python -m unittest TestCleanTorqueReassert` runs the Test* methods too (unittest names this hook)."""
    Prefixed = unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return unittest.TestSuite([*(Prefixed.loadTestsFromTestCase(Each)
                                 for Each in (CleanTorqueReassertTests, RouteTests, StreamRouteTests, HomeCloseTests, ParkDropTests,
                                              FakeBusTests))])


if __name__ == "__main__":
    Loader = unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    Suite = unittest.TestSuite([*(Loader.loadTestsFromTestCase(Each)
                                  for Each in (CleanTorqueReassertTests, RouteTests, StreamRouteTests, HomeCloseTests, ParkDropTests,
                                               FakeBusTests))])
    Result = unittest.TextTestRunner(verbosity=2).run(Suite)
    raise SystemExit(not Result.wasSuccessful())
