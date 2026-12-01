"""Grip strength (GripStrength.py): a gripper close asked with a level runs with the gripper's Torque_Limit lowered. Offline only.

2026-11-13, Aaran: "when grasping something, it can determine how hard the gripper should press. Like for the bag of
chips, maybe it doesn't need to press at its max servo strength in order to grip it."

- The levels: firm is the full limit every close ran with before (1000), and no level writes more.
- A close with a level writes the gripper's Torque_Limit, read back, before the jaws move; the grasp hold after it is the
  same bounded squeeze as ever, and keeps the level until the gripper next moves any other way.
- An opening, a close without a level, Home and a tip move that opens the jaws write the full limit back first.
- A close without a level writes nothing: today's bus traffic, today's force.
- Hold (enable_torque) and connect (configure_motors) write the full limit to every joint, so a Coast, a protection trip
  or a reconnect never leaves it lowered (the REAL scservo_sdk and FeetechMotorsBus over FakeServoSerial).
- The stall check runs the same at every level: a stopped close is held as a grasp as soon, a blocked opening still trips.

Never opens a serial port or the depth camera, and never raises this process's priority.

Run:  python TestGripStrength.py
"""
import json
import unittest
from pathlib import Path
from unittest.mock import patch

import bridge_server as Bridge
import feetech_simple as Driver
import GripStrength
from FakeServoSerial import FakePort, FakeServoDevice, Installed
from TestMotorProtection import GripperController, GripperOpenRaw, Simulate

Gripper = "gripper"
GripperId = Bridge.MOTOR_NAMES.index(Gripper) + 1
TorqueLimitAddress = Driver.CONTROL_TABLE["Torque_Limit"][0]
ObjectRaw = 1100  # an object between the jaws: they cannot close below this
HardwareCalls = []


def GuardedOpener():
    HardwareCalls.append("depth camera opened")
    raise RuntimeError("an offline test reached the real depth camera")


def setUpModule():
    for Each in (patch.object(Bridge.depth_camera, "Opener", GuardedOpener),
                 patch.object(Bridge, "RaiseProcessPriority", lambda: HardwareCalls.append("priority raised") or "normal")):
        Each.start()
        unittest.addModuleCleanup(Each.stop)


def Arm(Raw=GripperOpenRaw):
    """GripperController with the bus's write record emptied: every write counted from here is the test's."""
    Controller, Bus, Events = GripperController(Raw)
    Bus.writes.clear()
    return Controller, Bus, Events


def GripperWrites(Bus, Since=0):
    """(register, value) of every write the gripper received from index Since on."""
    return [(Register, Value) for Register, Name, Value in Bus.writes[Since:] if Name == Gripper]


def Closed(Controller):
    return Controller._fraction_to_raw(Controller.servos[Gripper], 0.0)


def CloseOnObject(Test, Controller, Bus, Grip=None, Clock=None):
    """A gripper close (with Grip) that an object stops at ObjectRaw. Returns the frames (t, raw, mode)."""
    Ok, Text = Controller.move_servo(Gripper, Closed(Controller), Grip=Grip)
    Test.assertTrue(Ok, Text)
    return Simulate(Controller, Bus, 6, {} if Clock is None else Clock, Low=ObjectRaw, Until=lambda: Controller.MotionRoute is None)


class GripStrengthLevelTests(unittest.TestCase):
    def TestFirmIsTodaysFullStrengthAndNoLevelIsAboveIt(Self):
        Self.assertEqual(GripStrength.Full, Driver.NORMAL_TORQUE_LIMIT)
        Self.assertEqual(GripStrength.Full, 1000)
        Self.assertEqual(GripStrength.Levels, {"gentle": 300, "normal": 600, "firm": 1000})
        Self.assertEqual(GripStrength.TorqueLimit("firm"), GripStrength.Full)
        Self.assertLess(GripStrength.TorqueLimit("gentle"), GripStrength.TorqueLimit("normal"))
        Self.assertLess(GripStrength.TorqueLimit("normal"), GripStrength.TorqueLimit("firm"))
        for Level in GripStrength.Levels:
            Self.assertLessEqual(GripStrength.TorqueLimit(Level), Driver.NORMAL_TORQUE_LIMIT, Level)
            Self.assertGreater(GripStrength.TorqueLimit(Level), 0, Level)
        # The gripper's own calibration sweep opens and closes at 250: gentle is not below what moves the jaws.
        Self.assertGreaterEqual(GripStrength.TorqueLimit("gentle"), Bridge.HandGuideCalibration.GripperSweepUnits)
        # Under the servo's own overload threshold (80 % output, not moving): a lowered grip cannot trip it.
        Self.assertLess(GripStrength.TorqueLimit("gentle"), 800)
        Self.assertLess(GripStrength.TorqueLimit("normal"), 800)

    def TestNoLevelOrAnUnknownOneIsTheDefaultAndTheDefaultIsFirm(Self):
        Self.assertEqual(GripStrength.Default, "firm")
        for Value in (None, "", "bogus", 300, True, ["gentle"]):
            Self.assertIsNone(GripStrength.Normalize(Value), repr(Value))
            Self.assertEqual(GripStrength.TorqueLimit(Value if isinstance(Value, str) else None), GripStrength.Full, repr(Value))
        Self.assertEqual([GripStrength.Normalize(Value) for Value in ("gentle", " Gentle ", "NORMAL", "firm")],
                         ["gentle", "gentle", "normal", "firm"])

    def TestALevelSetAboveFullIsStillWrittenAsFull(Self):
        # Whatever the table says, nothing above today's limit reaches the servo: the mapping caps it, and so does the driver.
        with patch.dict(GripStrength.Levels, {"gentle": 5000, "firm": 4000}):
            Self.assertEqual(GripStrength.TorqueLimit("gentle"), GripStrength.Full)
            Self.assertEqual(GripStrength.TorqueLimit("firm"), GripStrength.Full)
        with patch.dict(GripStrength.Levels, {"gentle": 0}):
            Self.assertEqual(GripStrength.TorqueLimit("gentle"), 1)
        Self.assertEqual(Driver.FeetechMotorsBus._clamp_write(None, "Torque_Limit", 5000, Gripper), 1000)


class GripStrengthBridgeTests(unittest.TestCase):
    def TestACloseWithALevelLowersTheLimitBeforeTheJawsMoveAndHoldsTheObjectAsEver(Self):
        for Level, Limit in (("gentle", 300), ("normal", 600)):
            with Self.subTest(Level=Level):
                Controller, Bus, Events = Arm()
                Frames = CloseOnObject(Self, Controller, Bus, Level)
                # The limit is the gripper's first write of the move, before any speed or mode write.
                Writes = GripperWrites(Bus)
                Self.assertEqual(Writes[0], ("Torque_Limit", Limit), Writes[:4])
                Self.assertEqual([Value for Register, Value in Writes if Register == "Torque_Limit"], [Limit])
                Self.assertFalse([Write for Write in Bus.writes if Write[0] == "Torque_Limit" and Write[1] != Gripper],
                                 "only the gripper's limit is written")
                # The object stopped the jaws: held as today, the bounded squeeze in position mode, nothing tripped.
                Self.assertIsNone(Controller.MotionFault, Controller.status)
                Self.assertIsNone(Controller.ProtectionTrip)
                Self.assertTrue(Bus.torque_enabled)
                Self.assertTrue(Controller.servos[Gripper].GraspHold, Controller.status)
                Self.assertEqual(Bus.registers[("Operating_Mode", Gripper)], Bridge.OperatingMode.POSITION.value)
                Self.assertEqual(Bus.registers[("Goal_Position", Gripper)], ObjectRaw - Bridge.GRIPPER_GRASP_SQUEEZE_RAW)
                # The hold keeps the level, and it is under the level's limit: 8 units a step past the 1-step dead zone
                # plus the punch of 16 is what the position loop presses with, at every level.
                Self.assertEqual(Bus.registers[("Torque_Limit", Gripper)], Limit)
                Self.assertLess(8 * (Bridge.GRIPPER_GRASP_SQUEEZE_RAW - 1) + 16, Limit)
                State = Controller.state_snapshot()
                Self.assertEqual(State["grip_strength"], {"level": Level, "torque_limit": Limit})
                Self.assertTrue(State["servos"][Gripper]["grasp_hold"])
                Self.assertEqual([Event["kind"] for Event in Events], ["grip_strength", "grasp_hold"])
                Self.assertEqual(Events[0]["details"]["torque_limit"], Limit)
                Self.assertEqual(Events[1]["details"]["grip"], {"level": Level, "torque_limit": Limit})
                # It pushed on the object no longer than a full-strength close does.
                Contact = next(T for T, Raw, _ in Frames if Raw == ObjectRaw)
                Held = next(T for T, Raw, Mode in Frames if T > Contact and Mode == Bridge.OperatingMode.POSITION.value)
                Self.assertLessEqual(Held - Contact, Bridge.GRIPPER_GRASP_STALL_SECONDS + 0.1)

    def TestACloseWithoutALevelOrFirmIsTodaysCloseAndWritesNoLimit(Self):
        for Grip in (None, "firm"):
            with Self.subTest(Grip=Grip):
                Controller, Bus, Events = Arm()
                CloseOnObject(Self, Controller, Bus, Grip)
                Self.assertTrue(Controller.servos[Gripper].GraspHold, Controller.status)
                Self.assertFalse([Write for Write in Bus.writes if Write[0] == "Torque_Limit"], "no limit write: today's traffic")
                Self.assertNotIn(("Torque_Limit", Gripper), Bus.registers)
                Self.assertIsNone(Controller.state_snapshot()["grip_strength"])
                Self.assertEqual([Event["kind"] for Event in Events], ["grasp_hold"])
                Self.assertNotIn("grip", Events[0]["details"])

    def TestTheStallCheckRunsTheSameAtEveryLevel(Self):
        # Position by position and frame by frame, a gentle close is a full-strength close: protection reads positions.
        Runs = {}
        for Grip in (None, "gentle", "normal", "firm"):
            Controller, Bus, _ = Arm()
            Runs[Grip] = [(round(T - Frames[0][0], 3), Raw, Mode) for Frames in [CloseOnObject(Self, Controller, Bus, Grip)]
                          for T, Raw, Mode in Frames]
            Self.assertIsNone(Controller.MotionFault, Controller.status)
        for Grip in ("gentle", "normal", "firm"):
            Self.assertEqual(Runs[Grip], Runs[None], Grip)

    def TestASlowGentleCloseIsNotTakenForAGrasp(Self):
        # With less torque the jaws may close slower. Moving at all (2 steps in half a second), they are not held as a
        # grasp short of the object: here 3 steps a frame, a quarter of the usual simulated speed.
        Controller, Bus, Events = Arm()
        Self.assertTrue(Controller.move_servo(Gripper, Closed(Controller), Grip="gentle")[0], Controller.status)
        Clock = {"now": Bridge.time.monotonic()}
        with patch.object(Bridge.time, "monotonic", lambda: Clock["now"]):
            Controller.last_refresh_s = Clock["now"]
            for _ in range(30 * 20):
                Clock["now"] += 1 / 30
                Bus.step(Gripper, steps_per_tick=3)
                Bus.position[Gripper] = max(ObjectRaw, Bus.position[Gripper])
                Controller.refresh()
                if Controller.MotionRoute is None:
                    break
        Self.assertIsNone(Controller.MotionFault, Controller.status)
        Self.assertTrue(Controller.servos[Gripper].GraspHold, Controller.status)
        Self.assertEqual(Events[-1]["kind"], "grasp_hold")
        Self.assertEqual(Events[-1]["details"]["present_raw"], ObjectRaw, "held where the object stopped the jaws, not before")

    def TestOpeningWritesTheFullLimitBackBeforeTheJawsMove(Self):
        Controller, Bus, Events = Arm()
        Clock = {}
        CloseOnObject(Self, Controller, Bus, "gentle", Clock)
        Since = len(Bus.writes)
        # A level sent with an opening is not a grip: full strength.
        Self.assertTrue(Controller.move_servo(Gripper, GripperOpenRaw, Grip="gentle")[0], Controller.status)
        Writes = GripperWrites(Bus, Since)
        Self.assertEqual(Writes[0], ("Torque_Limit", GripStrength.Full), Writes[:4])
        Self.assertIsNone(Controller.state_snapshot()["grip_strength"])
        Self.assertFalse(Controller.servos[Gripper].GraspHold)
        Simulate(Controller, Bus, 6, Clock, Until=lambda: Controller.MotionRoute is None)
        Self.assertIsNone(Controller.MotionFault, Controller.status)
        Self.assertLessEqual(abs(Controller.servos[Gripper].present_raw - GripperOpenRaw), Bridge.GRIPPER_GOAL_TOLERANCE_RAW)
        Self.assertEqual(Bus.registers[("Torque_Limit", Gripper)], GripStrength.Full)
        Self.assertEqual([Event["kind"] for Event in Events], ["grip_strength", "grasp_hold", "grip_strength"])
        Self.assertEqual(Events[-1]["details"]["torque_limit"], GripStrength.Full)
        Self.assertEqual(Events[-1]["details"]["before"], {"level": "gentle", "torque_limit": 300})
        # Open again at full strength: nothing more to write.
        Since = len(Bus.writes)
        Self.assertTrue(Controller.move_servo(Gripper, GripperOpenRaw - 200)[0], Controller.status)
        Self.assertNotIn("Torque_Limit", [Register for Register, _ in GripperWrites(Bus, Since)])

    def TestTheNextCloseWithoutALevelIsAtFullStrengthAgain(Self):
        # A gentle close that reached its target (nothing between the jaws) leaves the limit lowered while the jaws rest
        # there; the next close, sent without a level, runs at full strength as every close did before.
        Controller, Bus, _ = Arm()
        Clock = {}
        Self.assertTrue(Controller.move_servo(Gripper, 1500, Grip="gentle")[0], Controller.status)
        Simulate(Controller, Bus, 6, Clock, Until=lambda: Controller.MotionRoute is None)
        Self.assertFalse(Controller.servos[Gripper].GraspHold)
        Self.assertEqual(Controller.state_snapshot()["grip_strength"], {"level": "gentle", "torque_limit": 300})
        Since = len(Bus.writes)
        Self.assertTrue(Controller.move_servo(Gripper, Closed(Controller))[0], Controller.status)
        Self.assertEqual(GripperWrites(Bus, Since)[0], ("Torque_Limit", GripStrength.Full))
        Self.assertIsNone(Controller.state_snapshot()["grip_strength"])
        # And a level changes with the next close that names one.
        Simulate(Controller, Bus, 6, Clock, Low=ObjectRaw, Until=lambda: Controller.MotionRoute is None)
        Self.assertTrue(Controller.move_servo(Gripper, GripperOpenRaw)[0], Controller.status)
        Simulate(Controller, Bus, 6, Clock, Until=lambda: Controller.MotionRoute is None)
        Since = len(Bus.writes)
        Self.assertTrue(Controller.move_servo(Gripper, Closed(Controller), Grip="normal")[0], Controller.status)
        Self.assertEqual(GripperWrites(Bus, Since)[0], ("Torque_Limit", 600))

    def TestMovingTheArmKeepsAHeldObjectsGrip(Self):
        Controller, Bus, Events = Arm()
        Clock = {}
        CloseOnObject(Self, Controller, Bus, "gentle", Clock)
        Wrist = Controller.servos["wrist_flex"]
        Since = len(Bus.writes)
        Self.assertTrue(Controller.move_servo("wrist_flex", Wrist.present_raw + 60)[0], Controller.status)
        Simulate(Controller, Bus, 6, Clock, Low=ObjectRaw, Until=lambda: Controller.MotionRoute is None)
        Self.assertIsNone(Controller.MotionFault, Controller.status)
        Self.assertTrue(Controller.servos[Gripper].GraspHold)
        Self.assertFalse([Write for Write in Bus.writes[Since:] if Write[0] == "Torque_Limit"], "the carry leaves the grip as it was")
        Self.assertEqual(Controller.state_snapshot()["grip_strength"], {"level": "gentle", "torque_limit": 300})
        # Stop and hold keeps the squeeze and the level too.
        Self.assertTrue(Controller.StopMotion()[0], Controller.status)
        Self.assertTrue(Controller.servos[Gripper].GraspHold)
        Self.assertEqual(Bus.registers[("Torque_Limit", Gripper)], 300)

    def TestHomeAndATipMoveThatOpenTheJawsGetFullStrengthFirst(Self):
        Controller, Bus, _ = Arm()
        Clock = {}
        Self.assertTrue(Controller.move_servo(Gripper, 1500, Grip="gentle")[0], Controller.status)
        Simulate(Controller, Bus, 6, Clock, Until=lambda: Controller.MotionRoute is None)
        Self.assertEqual(Bus.registers[("Torque_Limit", Gripper)], 300)
        # Home moves the jaws to their saved value (not holding an object): full strength for that.
        Self.assertGreater(abs(Controller.home_preset[Gripper] - 1500), Bridge.GRIPPER_GOAL_TOLERANCE_RAW)
        Since = len(Bus.writes)
        Ok, Text = Controller.go_home()
        Self.assertTrue(Ok, Text)
        Self.assertIn(("Torque_Limit", GripStrength.Full), GripperWrites(Bus, Since))
        Self.assertIsNone(Controller.state_snapshot()["grip_strength"])
        # A route that opens the jaws while the arm moves (send_ik's gripper_raw) restores it the same way; one that
        # leaves the jaws where they are writes nothing.
        Controller, Bus, _ = Arm()
        CloseOnObject(Self, Controller, Bus, "gentle")
        Start = {Name: Servo.present_raw for Name, Servo in Controller.servos.items()}
        Since = len(Bus.writes)
        Controller.SetGripStrength([{**Start, "wrist_flex": Start["wrist_flex"] + 40}], Start)
        Self.assertEqual(Bus.writes[Since:], [])
        Controller.SetGripStrength([{**Start, "wrist_flex": Start["wrist_flex"] + 40, Gripper: GripperOpenRaw}], Start)
        Self.assertEqual(Bus.writes[Since:], [("Torque_Limit", Gripper, GripStrength.Full)])
        Self.assertIsNone(Controller.GripStrength)

    def TestALevelThatCannotBeSetRefusesTheMoveWithNothingSent(Self):
        Controller, Bus, Events = Arm()
        Refused = {"wrist_flex with a level": lambda: Controller.move_servo("wrist_flex", Controller.servos["wrist_flex"].present_raw + 40, Grip="gentle"),
                   "an unknown level": lambda: Controller.move_servo(Gripper, Closed(Controller), Grip="crush"),
                   "a number": lambda: Controller.move_servo(Gripper, Closed(Controller), Grip=2000)}
        for Name, Move in Refused.items():
            with Self.subTest(Name):
                Ok, Text = Move()
                Self.assertFalse(Ok, Text)
                Self.assertIn("No motion sent", Text)
                Self.assertEqual(Bus.writes, [])
                Self.assertIsNone(Controller.GripStrength)
                Self.assertIsNone(Controller.MotionRoute)
        # The limit does not read back: no close at an unknown force. Refused, nothing latched, the arm still holding.
        Read = Bus.read
        with patch.object(Bus, "read", lambda Register, Name, **Options: 1000 if Register == "Torque_Limit" else Read(Register, Name, **Options)):
            Ok, Text = Controller.move_servo(Gripper, Closed(Controller), Grip="gentle")
        Self.assertFalse(Ok, Text)
        Self.assertIn("grip strength could not be set (Torque_Limit read back 1000, not 300). No motion sent.", Text)
        Self.assertIsNone(Controller.MotionRoute)
        Self.assertIsNone(Controller.MotionFault)
        Self.assertTrue(Bus.torque_enabled)
        Self.assertFalse([Write for Write in Bus.writes if Write[0] in ("Goal_Speed", "Operating_Mode")], "nothing moved")
        # The write may have reached the servo: remembered as lowered, so the gripper's next move writes it back to full.
        Self.assertEqual(Controller.state_snapshot()["grip_strength"], {"level": "gentle", "torque_limit": 300})
        Since = len(Bus.writes)
        Self.assertTrue(Controller.move_servo(Gripper, GripperOpenRaw - 100)[0], Controller.status)
        Self.assertEqual(GripperWrites(Bus, Since)[0], ("Torque_Limit", GripStrength.Full))
        Self.assertIsNone(Controller.state_snapshot()["grip_strength"])
        Simulate(Controller, Bus, 6, {}, Until=lambda: Controller.MotionRoute is None)
        Events.clear()
        Write = Bus.write

        def Failing(Register, Name, Value, **Options):
            if Register == "Torque_Limit":
                raise ConnectionError("no status packet")
            Write(Register, Name, Value, **Options)

        with patch.object(Bus, "write", Failing):
            Ok, Text = Controller.move_servo(Gripper, Closed(Controller), Grip="gentle")
        Self.assertFalse(Ok, Text)
        Self.assertIn("grip strength could not be set (no status packet). No motion sent.", Text)
        Self.assertIsNone(Controller.MotionFault)
        Self.assertEqual(Events, [])

    def TestABlockedOpeningAfterAGentleGraspStillTripsAtFullStrength(Self):
        # Only a commanded close becomes a grasp. Opening into something trips the stall protection as before, and
        # by then the limit is the full one again.
        Controller, Bus, Events = Arm()
        Clock = {}
        CloseOnObject(Self, Controller, Bus, "gentle", Clock)
        Self.assertTrue(Controller.move_servo(Gripper, GripperOpenRaw)[0], Controller.status)
        Simulate(Controller, Bus, 6, Clock, Low=ObjectRaw, High=1300)
        Self.assertIn("gripper stalled", Controller.MotionFault or "")
        Self.assertFalse(Bus.torque_enabled)
        Self.assertEqual(Bus.registers[("Torque_Limit", Gripper)], GripStrength.Full)
        Self.assertIsNone(Controller.state_snapshot()["grip_strength"])
        Self.assertEqual([Event["kind"] for Event in Events if Event["kind"] == "grasp_hold"], ["grasp_hold"])

    def TestTheCommandCarriesTheLevelAndHealthReportsTheVersion(Self):
        Controller, Bus, _ = Arm()
        Ok, Text = Controller.handle_command({"type": "move_servo", "name": Gripper, "raw": Closed(Controller), "grip": "gentle"})
        Self.assertTrue(Ok, Text)
        Self.assertEqual(GripperWrites(Bus)[0], ("Torque_Limit", 300))
        State = Controller.state_snapshot()
        Self.assertEqual(State["grip_strength_version"], GripStrength.Version)
        Health = Bridge.health()
        Self.assertEqual(Health["grip_strength_version"], "torque-limit-v1")
        Self.assertEqual(Health["grip_strength_levels"], {"gentle": 300, "normal": 600, "firm": 1000})
        # The bridge's code version, bumped with this change (grip-strength-2026-11-13) and by each bridge change since
        # (the latest pins its own: TestCleanTorqueReassert): a bridge restarted on it reports it (RestartBridge.ps1).
        Version = json.loads((Path(Bridge.__file__).resolve().parent / "BridgeVersion.json").read_text(encoding="utf-8"))["Version"]
        Self.assertEqual(Health["bridge_version"], Version)


class GripStrengthOnTheRealDriverTests(unittest.TestCase):
    """The REAL scservo_sdk, FeetechMotorsBus and BridgeController over FakeServoSerial (only FAKE-COM4 can open)."""

    def setUp(Self):
        Self.Device = Self.enterContext(Installed(FakeServoDevice({1: 3470, 2: 3193, 3: 2693, 4: 780, 5: 450, 6: 1800})))
        Self.Clock = [1000.0]
        Self.enterContext(patch.object(Bridge.time, "monotonic", lambda: Self.Clock[0]))
        Self.Controller = Bridge.BridgeController()
        Self.Events = []
        Self.Controller.EventSink = Self.Events.append
        Controller = Self.Controller
        Ok, Text = Controller.connect(FakePort)
        Self.assertTrue(Ok, Text)
        if Controller.torque_enabled:
            Self.assertTrue(Controller.toggle_torque()[0], Controller.status)
        Self.Hold()
        Self.Frames(0.5)
        Self.assertIsNone(Controller.MotionFault, Controller.status)
        # Plan straight to the target: these tests are about the gripper's limit, not the planner.
        Controller.ValidateMotionPath = lambda Targets, Calibration=False, **Options: None
        Controller.PlanMotionRoute = lambda Targets, Calibration=False, **Options: [
            {Name: Targets.get(Name, Servo.present_raw) for Name, Servo in Controller.servos.items()}]
        Self.Device.OnStep = lambda Device, Seconds: Device.SetPosition(GripperId, max(ObjectRaw, Device.Position(GripperId)))
        Self.Events.clear()

    def tearDown(Self):
        Self.assertEqual(HardwareCalls, [], "an offline test reached the depth camera or process priority")

    def Hold(Self):
        Ok, Text = Self.Controller.toggle_torque(True)
        Self.assertTrue(Ok, Text)

    def Frames(Self, Seconds, Until=None):
        for _ in range(round(Seconds * 30)):
            Self.Clock[0] += 1 / 30
            Self.Device.Step(1 / 30)
            Self.Controller.refresh()
            if Until and Until():
                return True
        return False

    def Limit(Self):
        return Self.Device.Register(GripperId, TorqueLimitAddress, 2)

    def GentleGrasp(Self):
        Controller = Self.Controller
        Self.assertEqual(Self.Limit(), 1000)
        Since = len(Self.Device.Received)
        Ok, Text = Controller.move_servo(Gripper, Closed(Controller), Grip="gentle")
        Self.assertTrue(Ok, Text)
        # Register 48 on the servo, before its first goal or mode write of the move.
        Writes = [(Address, Value) for Id, Address, Value in Self.Device.Writes(Since=Since) if Id == GripperId]
        Self.assertEqual(Writes[0], (TorqueLimitAddress, 300), Writes[:4])
        Self.assertTrue(Self.Frames(8.0, Until=lambda: Controller.servos[Gripper].GraspHold), Controller.status)
        Self.assertIsNone(Controller.MotionFault, Controller.status)
        Self.assertEqual(Self.Limit(), 300)
        Self.assertEqual({Id: Self.Device.Register(Id, TorqueLimitAddress, 2) for Id in range(1, 6)}, dict.fromkeys(range(1, 6), 1000),
                         "the arm's joints keep their full limit")
        Self.assertEqual(Controller.state_snapshot()["grip_strength"], {"level": "gentle", "torque_limit": 300})

    def TestCoastThenHoldWritesTheFullLimitBack(Self):
        Controller = Self.Controller
        Self.GentleGrasp()
        Self.assertTrue(Controller.toggle_torque(False)[0], Controller.status)
        Self.assertEqual(Self.Device.Torque()[GripperId], 0, "coasting: no force at any limit")
        Self.Frames(0.3)
        Self.Hold()
        Self.assertEqual(Self.Limit(), 1000)
        Self.assertIsNone(Controller.state_snapshot()["grip_strength"])

    def TestAProtectionTripThenHoldWritesTheFullLimitBack(Self):
        Controller = Self.Controller
        Self.GentleGrasp()
        Controller.TripProtection("test trip while holding gently")
        Self.assertIsNotNone(Controller.MotionFault)
        Self.assertEqual(Self.Device.Torque()[GripperId], 0, "the trip coasted the gripper")
        Self.Frames(0.3)
        Self.Hold()
        Self.assertIsNone(Controller.MotionFault, Controller.status)
        Self.assertEqual(Self.Limit(), 1000)
        Self.assertIsNone(Controller.state_snapshot()["grip_strength"])

    def TestDisconnectAndReconnectWritesTheFullLimitBack(Self):
        Controller = Self.Controller
        Self.GentleGrasp()
        Self.assertTrue(Controller.disconnect(disable_torque=True)[0], Controller.status)
        Self.assertEqual(Self.Device.Torque()[GripperId], 0)
        Ok, Text = Controller.connect(FakePort)
        Self.assertTrue(Ok, Text)
        Self.assertEqual(Self.Limit(), 1000)
        Self.assertIsNone(Controller.state_snapshot()["grip_strength"])

    def TestOpeningWritesTheFullLimitBackOnTheServo(Self):
        Controller = Self.Controller
        Self.GentleGrasp()
        Since = len(Self.Device.Received)
        Ok, Text = Controller.move_servo(Gripper, 1800)
        Self.assertTrue(Ok, Text)
        Writes = [(Address, Value) for Id, Address, Value in Self.Device.Writes(Since=Since) if Id == GripperId]
        Self.assertEqual(Writes[0], (TorqueLimitAddress, 1000), Writes[:4])
        # (The fake servo rounds a slow speed's step to nothing, so the route's last steps never finish: opened is enough.)
        Self.assertTrue(Self.Frames(8.0, Until=lambda: Self.Device.Position(GripperId) > 1700), Controller.status)
        Self.assertIsNone(Controller.MotionFault, Controller.status)
        Self.assertEqual(Self.Limit(), 1000)
        Self.assertIsNone(Controller.state_snapshot()["grip_strength"])

    def TestAServoThatRestartedIsAtFullAndTheNextCloseSetsItsLevelAgain(Self):
        # A brown-out puts the servo's Torque_Limit back at 1000 on its own: never above today's. The bridge's next
        # close with a level writes it again whatever it believed.
        Controller = Self.Controller
        Self.GentleGrasp()
        Self.Device.Tables[GripperId][TorqueLimitAddress:TorqueLimitAddress + 2] = (1000).to_bytes(2, "little")
        Self.assertTrue(Controller.move_servo(Gripper, 1800)[0], Controller.status)
        Self.assertTrue(Self.Frames(8.0, Until=lambda: Self.Device.Position(GripperId) > 1700), Controller.status)
        Self.assertTrue(Controller.StopMotion()[0], Controller.status)
        Self.assertEqual(Self.Limit(), 1000)
        Self.assertTrue(Controller.move_servo(Gripper, Closed(Controller), Grip="gentle")[0], Controller.status)
        Self.assertEqual(Self.Limit(), 300)


Cases = (GripStrengthLevelTests, GripStrengthBridgeTests, GripStrengthOnTheRealDriverTests)


def load_tests(Loader, Tests, Pattern):
    """`python -m unittest TestGripStrength` runs the Test* methods too (unittest names this hook)."""
    Prefixed = unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return unittest.TestSuite(Prefixed.loadTestsFromTestCase(Case) for Case in Cases)


if __name__ == "__main__":
    Loader = unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    Result = unittest.TextTestRunner(verbosity=2).run(unittest.TestSuite(Loader.loadTestsFromTestCase(Case) for Case in Cases))
    raise SystemExit(not Result.wasSuccessful())
