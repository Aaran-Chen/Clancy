"""Stream flight (RouteFlights "stream") and RAM-only servo tuning, on simulated servos only. Never opens a serial port.

    python TestStreamFlight.py
"""
import json
import os
import tempfile
import unittest as Unittest
from unittest.mock import patch as Patch

import bridge_server as Bridge
import feetech_simple as Feetech
import MeasureRouteSpeed as Measure
from feetech_simple import OperatingMode

Position, Velocity = OperatingMode.POSITION.value, OperatingMode.VELOCITY.value
Arm = Bridge.MOTOR_NAMES[:5]


def setUpModule():
    for Guard in (Patch.object(Bridge.depth_camera, "Opener", side_effect=RuntimeError("offline: no camera")),
                  Patch.object(Bridge, "RaiseProcessPriority", return_value="normal"),
                  Patch.object(Bridge, "ROUTE_REACH_ASSIGN_SECONDS", 60.0)):
        Guard.start()
        Unittest.addModuleCleanup(Guard.stop)


def CaseNamed(Part):
    return next(Case for Case in Measure.Cases if Part in Case[0])


class Watch:
    """Every register write, with the joint's mode register and position at that moment, and every streamed goal
    against the joint's checked envelope on the stage it was written in."""

    def __init__(Self, Controller, Bus):
        Self.Controller, Self.Bus, Self.Log, Self.OutsideRoom = Controller, Bus, [], []
        Original = Bus.write

        def Write(Register, Name, Value, **Options):
            Self.Log.append((Register, Name, int(Value), Bus.reg(Name, "Operating_Mode"), Bus.position[Name]))
            Route = Controller.MotionRoute
            # A goal ahead of the joint (not the hold where it stands that every switch into position mode writes first).
            if (Register == "Goal_Position" and Route is not None and Route.get("Flight") == "stream"
                    and Bus.reg(Name, "Operating_Mode") == Position and Controller.servos[Name].homing
                    and abs((int(Value) - Bus.position[Name] + 2048) % 4096 - 2048) > 2):
                Self.CheckGoal(Name, int(Value))
            return Original(Register, Name, Value, **Options)

        Bus.write = Write

    def CheckGoal(Self, Name, GoalHw):
        Controller, Route = Self.Controller, Self.Controller.MotionRoute
        Servo = Controller.servos[Name]
        Reach, GoalReaches = Controller.RouteReachRaw(Route["Tight"], len(Route["Path"]), Route["Index"], Route["Displaced"],
                                                      Route.get("Arrive", ()), Route.get("Reach"))
        Origin = Controller._slider_track_pos(Servo, Route["Start"][Name])
        Target = Controller._slider_track_pos(Servo, Route["Path"][Route["Index"]][Name])
        Low, High = ((Origin - Reach[Name], Target + GoalReaches.get(Name, 0)) if Target > Origin
                     else (Target - GoalReaches.get(Name, 0), Origin + Reach[Name]) if Target < Origin
                     else (Origin - Reach[Name], Origin + Reach[Name]))
        Track = Controller._slider_track_near(Servo, GoalHw % 4096, Origin)
        # Inside the stage box with its reach, the tracking allowance never used by a goal (it is left for overshoot).
        if not Low - 1 <= Track <= High + 1:
            Self.OutsideRoom.append((Name, Route["Index"], GoalHw, Track, Low, High))

    def SpeedZeroInPosition(Self):
        """Goal_Speed 0 (fastest profile) written while the joint was in position mode with a goal away from it."""
        Bad, Goal = [], {}
        for Register, Name, Value, Mode, Present in Self.Log:
            if Register == "Goal_Position":
                Goal[Name] = Value
            if Register == "Goal_Speed" and Value == 0 and Mode == Position:
                Away = abs((Goal.get(Name, Present) - Present + 2048) % 4096 - 2048)
                if Away > 2:
                    Bad.append((Name, Goal.get(Name), Present))
        return Bad


def Fly(Case, Tuning, Model=None):
    _, Start, Request = Case
    Controller, Bus = Measure.MakeController(Start)
    Controller.SetMotionSpeed(100)
    if Tuning:
        Ok, Text = Controller.SetMotionTuning(Tuning)
        assert Ok, Text
    Seen = Watch(Controller, Bus)
    Ok, Text = Measure.Send(Controller, Request)
    assert Ok, Text
    Flight = Controller.MotionRoute["Flight"]
    Modes = []
    Model = (Model or Measure.NominalModel)(Bus)
    for _ in range(30 * 60):
        Controller.last_refresh_s = Measure.time.monotonic()
        Model.Step()
        Controller.refresh()
        Route = Controller.MotionRoute
        if Route is not None:
            Modes.append({Name: Bus.reg(Name, "Operating_Mode") for Name in Arm if Controller.servos[Name].homing
                          and Controller.servos[Name].command_raw is not None})
        if Controller.MotionFault or Route is None:
            break
    return Controller, Bus, Seen, Flight, Modes


class StreamFlightTests(Unittest.TestCase):
    def TestDefaultsFlyVelocity(Self):
        # Stream flight is opt-in again since the arm trips of 2026-12-04 (MotionTuningDefaults).
        Controller, _, _, Flight, Modes = Fly(CaseNamed("calib 2"), None)
        Self.assertEqual(Controller.MotionTuning["flight"], "velocity")
        Self.assertEqual(Flight, "velocity")
        Self.assertIsNone(Controller.MotionFault)
        Self.assertTrue(any(Velocity in Each.values() for Each in Modes))

    def TestTuningIsValidatedAndRefusedWhileMoving(Self):
        Controller, _ = Measure.MakeController(CaseNamed("calib 2")[1])
        for Bad in ({"flight": "fast"}, {"acceleration": 60}, {"acceleration": True}, {"braking": 10}, {"nope": 1}, "stream"):
            Self.assertFalse(Controller.SetMotionTuning(Bad)[0], Bad)
        Self.assertEqual(Controller.MotionTuning, Bridge.MotionTuningDefaults)
        Self.assertTrue(Controller.SetMotionTuning({"flight": "stream", "acceleration": 30})[0])
        Self.assertEqual((Controller.MotionTuning["flight"], Controller.MotionTuning["acceleration"]), ("stream", 30))
        Self.assertTrue(Measure.Send(Controller, CaseNamed("calib 2")[2])[0])
        Self.assertFalse(Controller.SetMotionTuning({"flight": "velocity"})[0])
        Self.assertEqual(Controller.MotionRoute["StreamTuning"]["acceleration"], 30)
        Controller.StopMotion()
        Self.assertTrue(Controller.SetMotionTuning({"defaults": True})[0])
        Self.assertEqual(Controller.MotionTuning, Bridge.MotionTuningDefaults)

    def TestStreamFliesInPositionModeInsideItsRoomAndFaster(Self):
        for Part in ("calib 2", "calib 7", "descent to can", "hover from home (can", "home from hover", "into the tray"):
            with Self.subTest(Case=Part):
                Case = CaseNamed(Part)
                Controller, Bus, Seen, Flight, Modes = Fly(Case, {"flight": "stream"})
                Self.assertEqual(Flight, "stream")
                Self.assertIsNone(Controller.MotionFault)
                Self.assertIsNone(Controller.MotionRoute)
                Self.assertEqual(Seen.OutsideRoom, [])
                Self.assertEqual(Seen.SpeedZeroInPosition(), [])
                Self.assertTrue(any(Position in Each.values() for Each in Modes))
                # Every joint parked as before: position mode, the hold profile and acceleration back.
                for Name in Arm:
                    Self.assertEqual(Bus.reg(Name, "Operating_Mode"), Position)
                    Self.assertEqual(Bus.reg(Name, "Acceleration"), Bridge.NORMAL_ACCELERATION)
                    Self.assertIsNone(Controller.servos[Name].StreamGoalHw)
                    Self.assertLessEqual(abs(Controller._slider_track_error(Controller.servos[Name])),
                                         Bridge.MotionTuningDefaults["settle_band_raw"])

    def TestStreamIsFasterOnTheServoModel(Self):
        Frames = {}
        for Flight in ("velocity", "stream"):
            Total = 0
            for Part in ("calib 2", "calib 7", "descent to can", "hover from home (can", "home from hover"):
                _, Start, Request = CaseNamed(Part)
                Controller, Bus = Measure.MakeController(Start)
                Controller.SetMotionSpeed(100)
                Controller.SetMotionTuning({"flight": Flight})
                Self.assertTrue(Measure.Send(Controller, Request)[0])
                Count, Stopped, _ = Measure.Execute(Controller, Bus, Measure.NominalModel(Bus))
                Self.assertIsNone(Stopped, (Flight, Part))
                Total += Count
            Frames[Flight] = Total
        Self.assertLess(Frames["stream"], 0.8 * Frames["velocity"], Frames)

    def TestHarshServosStillFinishInsideTheRoute(Self):
        for Label, Make in Measure.HarshModels.items():
            for Part in ("hover from home (can", "descent to can", "calib 7"):
                with Self.subTest(Model=Label, Case=Part):
                    Controller, _, Seen, Flight, _ = Fly(CaseNamed(Part), {"flight": "stream"}, Make)
                    Self.assertEqual(Flight, "stream")
                    Self.assertIsNone(Controller.MotionFault)
                    Self.assertIsNone(Controller.MotionRoute)
                    Self.assertEqual(Seen.OutsideRoom, [])
                    Self.assertEqual(Seen.SpeedZeroInPosition(), [])

    def TestStagesAcrossTheWrapFlyVelocity(Self):
        # Home -> hover: the shoulder lift runs from about 3170 through 4095/0 to 188.
        Case = CaseNamed("hover from home (can")
        Controller, Bus = Measure.MakeController(Case[1])
        Controller.SetMotionTuning({"flight": "stream"})
        Self.assertTrue(Measure.Send(Controller, Case[2])[0])
        Route = Controller.MotionRoute
        Lift = Route["StreamStages"]["shoulder_lift"]
        Points = [Route["Start"]] + Route["Path"]
        for Index in range(len(Route["Path"])):
            Begin, End = Points[Index]["shoulder_lift"], Points[Index + 1]["shoulder_lift"]
            Crosses = abs(End - Begin) > 2048
            if Crosses:
                Self.assertNotIn(Index, Lift)
        Self.assertTrue(any(abs(Points[I + 1]["shoulder_lift"] - Points[I]["shoulder_lift"]) > 2048 for I in range(len(Route["Path"]))))
        Self.assertTrue(Lift, "the lift streams on the stages that stay inside one turn")

    def TestContactAndCalibrationRoutesFlyVelocity(Self):
        Controller, _ = Measure.MakeController(CaseNamed("calib 2")[1])
        Controller.SetMotionTuning({"flight": "stream"})
        Self.assertEqual(Controller.RouteFlightFor({"Contact": object(), "Calibration": False}), "velocity")
        Self.assertEqual(Controller.RouteFlightFor({"Contact": None, "Calibration": True}), "velocity")

    def TestJointHeldOffItsTargetByItsLoadStillArrives(Self):
        # A loaded lift that rests 14 steps short (P only, no I) is past the 12-step tolerance: it arrives once at rest
        # within the settle band instead of the route waiting on it.
        Case = CaseNamed("calib 7")

        class Sag(Measure.ServoModel):
            def Step(Model):
                super().Step()
                Name, Bus = "shoulder_lift", Model.Bus
                Goal = Bus.reg(Name, "Goal_Position")
                if Bus.reg(Name, "Operating_Mode") == Position:
                    Error = (Goal - Bus.position[Name] + 2048) % 4096 - 2048
                    if abs(Error) < 14:
                        Bus.position[Name] = (Goal - (14 if Error >= 0 else -14)) % 4096
                        Model.Exact[Name] = float(Bus.position[Name])
                        Model.Velocity[Name] = 0.0

        Events = []
        Original = Bridge.BridgeController.RecordBridgeEvent

        def Record(Controller, Kind, *Args, **Options):
            Events.append(Kind)
            return Original(Controller, Kind, *Args, **Options)

        with Patch.object(Bridge.BridgeController, "RecordBridgeEvent", Record):
            Controller, _, _, Flight, _ = Fly(Case, {"flight": "stream"}, lambda Bus: Sag(Bus, Measure.SpecSpeed))
        Self.assertEqual(Flight, "stream")
        Self.assertIsNone(Controller.MotionFault)
        Self.assertIsNone(Controller.MotionRoute)
        # Settled where its load holds it, with no velocity re-arm chase after it parked (the arm test of 2026-12-04: the
        # elbow rested 15 steps short and the chase took 1 s of a 1.6 s move).
        Self.assertIn("hold_settled", Events)
        Self.assertNotIn("hold_rearm", Events)


    def TestAJointItsLoadHoldsOutsideTheBandIsHandedToTheHoldChase(Self):
        # The arm trip of 2026-12-04 (05:54 UTC, "Motion settling timed out: ... elbow flex error 27 raw steps"): a loaded
        # joint resting on its position hold 27 steps off its target, past the 16-step settle band, was never pushed in,
        # so the route waited out its settle time. At rest there it now finishes in velocity flight, whose hold chase
        # (the floor speed and its breakaway) brings it in, as on every velocity route.
        Case = CaseNamed("calib 7")
        Sag = 27

        class Loaded(Measure.ServoModel):
            def Step(Model):
                super().Step()
                Name, Bus = "shoulder_lift", Model.Bus
                Goal = Bus.reg(Name, "Goal_Position")
                if Bus.reg(Name, "Operating_Mode") == Position:
                    Error = (Goal - Bus.position[Name] + 2048) % 4096 - 2048
                    if abs(Error) < Sag:
                        Bus.position[Name] = (Goal - (Sag if Error >= 0 else -Sag)) % 4096
                        Model.Exact[Name] = float(Bus.position[Name])
                        Model.Velocity[Name] = 0.0

        Events = []
        Original = Bridge.BridgeController.RecordBridgeEvent

        def Record(Controller, Kind, *Args, **Options):
            Events.append((Kind, Args[1] if len(Args) > 1 else Options.get("Joint")))
            return Original(Controller, Kind, *Args, **Options)

        _, Start, Request = Case
        Controller, Bus = Measure.MakeController(Start)
        Controller.SetMotionSpeed(100)
        Self.assertTrue(Controller.SetMotionTuning({"flight": "stream"})[0])
        # A simulated clock, one control frame (1/30 s) a step, for the rest timing (StreamAtRest) and the settle deadline.
        Clock = [Measure.time.monotonic()]
        with (Patch.object(Bridge.BridgeController, "RecordBridgeEvent", Record),
              Patch.object(Bridge.time, "monotonic", lambda: Clock[0])):
            Self.assertTrue(Measure.Send(Controller, Request)[0])
            Self.assertEqual(Controller.MotionRoute["Flight"], "stream")
            Model = Loaded(Bus, Measure.SpecSpeed)
            Frames = 0
            # Before, the route never ended (the lift sat 27 steps off at its goal) and its settle deadline coasted the
            # arm; 20 simulated seconds is longer than any route here takes.
            while Controller.MotionRoute is not None and Controller.MotionFault is None and Frames < 30 * 20:
                Clock[0] += 1 / 30
                Controller.last_refresh_s = Clock[0]
                Model.Step()
                Controller.refresh()
                Frames += 1
        Self.assertIsNone(Controller.MotionFault)
        Self.assertIsNone(Controller.MotionRoute, f"still running after {Frames} frames")
        Self.assertIn(("stream_fallback", "shoulder_lift"), Events)
        Lift = Controller.servos["shoulder_lift"]
        Self.assertLessEqual(abs(Controller._slider_track_error(Lift)), Bridge.HOLD_SETTLED_BAND_RAW)

class FakeTuningBus:
    """The tuning surface of FeetechMotorsBus on a test bus: registers by name, Lock per joint."""

    def __init__(Self, Bus):
        Self.Bus, Self.Values, Self.Writes = Bus, {}, []
        Bus.read_tuning = Self.Read
        Bus.write_tuning_ram = Self.Write

    def Read(Self, Register, Name, num_retry=1):
        return Self.Values.get((Name, Register), {"P_Coefficient": 32, "D_Coefficient": 32, "I_Coefficient": 0}.get(Register, 10))

    def Write(Self, Register, Name, Value, num_retry=1):
        if Self.Bus.read("Lock", Name) != 1:
            raise ConnectionError("Lock")
        Self.Values[(Name, Register)] = Value
        Self.Writes.append((Name, Register, Value))
        return Value


class ServoTuningTests(Unittest.TestCase):
    def setUp(Self):
        Self.Folder = tempfile.TemporaryDirectory()
        Self.Env = Patch.dict(os.environ, {"SO101_CAPTURES_ROOT": Self.Folder.name})
        Self.Env.start()

    def tearDown(Self):
        Self.Env.stop()
        Self.Folder.cleanup()

    def Make(Self):
        Controller, Bus = Measure.MakeController(CaseNamed("calib 2")[1])
        return Controller, Bus, FakeTuningBus(Bus)

    def TestSetKeepsOriginalsAndRestorePutsThemBack(Self):
        Controller, Bus, Tuning = Self.Make()
        with Patch.object(type(Controller), "arm_connected", True, create=True):
            Ok, Text = Controller.handle_command({"type": "set_servo_tuning",
                                                  "joints": {"shoulder_lift": {"P_Coefficient": 24, "D_Coefficient": 40}}})
            Self.assertTrue(Ok, Text)
            Self.assertEqual(Tuning.Values[("shoulder_lift", "P_Coefficient")], 24)
            Backup = Controller.ServoTuningBackupPath()
            Self.assertEqual(json.loads(Backup.read_text()), {"shoulder_lift": {"P_Coefficient": 32, "D_Coefficient": 32}})
            # A second change keeps the first original, not the tuned value.
            Self.assertTrue(Controller.SetServoTuning({"shoulder_lift": {"P_Coefficient": 20}})[0])
            Self.assertEqual(Controller.ServoTuningOriginals["shoulder_lift"]["P_Coefficient"], 32)
            # A restarted bridge restores from the backup file.
            Fresh, FreshBus, FreshTuning = Self.Make()
            FreshTuning.Values.update(Tuning.Values)
            Self.assertTrue(Fresh.SetServoTuning(None, Restore=True)[0])
            Self.assertEqual(FreshTuning.Values[("shoulder_lift", "P_Coefficient")], 32)
            Self.assertEqual(FreshTuning.Values[("shoulder_lift", "D_Coefficient")], 32)
            Self.assertFalse(Backup.exists())
            Self.assertEqual(Fresh.ServoTuningOriginals, {})

    def TestRefusals(Self):
        Controller, Bus, Tuning = Self.Make()
        with Patch.object(type(Controller), "arm_connected", True, create=True):
            Self.assertFalse(Controller.handle_command({"type": "set_servo_tuning", "joints": {"shoulder_lift": {"P_Coefficient": 24}}},
                                                       Access="password")[0])
            for Bad in ({"shoulder_lift": {"P_Coefficient": 200}}, {"shoulder_lift": {"Goal_Speed": 1}}, {"elbow": {"P_Coefficient": 20}},
                        {"shoulder_lift": {"P_Coefficient": 20.5}}, {}):
                Self.assertFalse(Controller.SetServoTuning(Bad)[0], Bad)
            Self.assertEqual(Tuning.Writes, [])
            Self.assertTrue(Measure.Send(Controller, CaseNamed("calib 2")[2])[0])
            Self.assertFalse(Controller.SetServoTuning({"shoulder_lift": {"P_Coefficient": 24}})[0])
            Self.assertEqual(Tuning.Writes, [])

    def TestDriverWritesOnlyUnderLockAndInRange(Self):
        class Stub(Feetech.FeetechMotorsBus):
            def __init__(Bus):
                Bus.motors = {"elbow_flex": Feetech.Motor(3, "sts3215", Feetech.MotorNormMode.RANGE_M100_100)}
                Bus.Lock, Bus.Memory, Bus.RawWrites = 1, {23: 0}, []

            def read(Bus, reg, name, **_):
                return Bus.Lock

            def _raw_write(Bus, motor_id, addr, length, value):
                Bus.RawWrites.append((addr, value))
                Bus.Memory[addr] = value
                return Feetech.scs.COMM_SUCCESS, 0

            def _raw_read(Bus, motor_id, addr, length):
                return Bus.Memory.get(addr, 0), Feetech.scs.COMM_SUCCESS, 0

        Bus = Stub()
        Self.assertEqual(Bus.write_tuning_ram("I_Coefficient", "elbow_flex", 2), 2)
        Self.assertEqual(Bus.RawWrites, [(23, 2)])
        with Self.assertRaises(ValueError):
            Bus.write_tuning_ram("I_Coefficient", "elbow_flex", 99)
        Bus.Lock = 0
        with Self.assertRaises(ConnectionError):
            Bus.write_tuning_ram("I_Coefficient", "elbow_flex", 1)
        Self.assertEqual(Bus.RawWrites, [(23, 2)])


def load_tests(Loader, Tests, Pattern):
    Prefixed = Unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    Suite = Unittest.TestSuite()
    for Case in (StreamFlightTests, ServoTuningTests):
        Suite.addTests(Prefixed.loadTestsFromTestCase(Case))
    return Suite


if __name__ == "__main__":
    Loader = Unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    Suite = Unittest.TestSuite()
    for Case in (StreamFlightTests, ServoTuningTests):
        Suite.addTests(Loader.loadTestsFromTestCase(Case))
    Result = Unittest.TextTestRunner(verbosity=2).run(Suite)
    raise SystemExit(not Result.wasSuccessful())
