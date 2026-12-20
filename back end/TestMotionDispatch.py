"""One synchronized calculation per dispatch, with the same servo commands. FakeBus only."""
import time as Time
import unittest as Unittest
from unittest.mock import patch as Patch

import bridge_server as Bridge
import MeasureRouteSpeed as Measure
from test_bridge_home import make_controller as MakeController, displace as Displace


def setUpModule():
    for Guard in (Patch.object(Bridge.depth_camera, "Opener", side_effect=RuntimeError("offline: no camera")),
                  Patch.object(Bridge, "RaiseProcessPriority", return_value="normal"),
                  Patch.object(Bridge, "ROUTE_REACH_ASSIGN_SECONDS", 60.0)):
        Guard.start()
        Unittest.addModuleCleanup(Guard.stop)
    # Routes here fly velocity flight, as contact advances, calibration routes, stages across the encoder wrap and
    # set_motion_tuning {"flight": "velocity"} still do; stream flight (opt-in since the 2026-12-04 arm trip) is
    # TestStreamFlight's.
    VelocityFlight = Patch.dict(Bridge.MotionTuningDefaults, {"flight": "velocity"})
    VelocityFlight.start()
    Unittest.addModuleCleanup(VelocityFlight.stop)


class MotionDispatchTests(Unittest.TestCase):
    def TestEachDispatchComputesOnceAndUsesFreshThrottleAndFeedback(Self):
        Controller, Bus = MakeController()
        Displace(Controller, Bus)
        Controller.SetMotionSpeed(100)
        Self.assertTrue(Controller.go_home()[0])
        with Patch.object(Controller, "RouteSpeeds", wraps=Controller.RouteSpeeds) as Calculate:
            with Controller.lock:
                Controller._write_active_slider_commands_locked()
            Self.assertEqual(Calculate.call_count, 1)
            First = {Name: Joint.command_speed for Name, Joint in Controller.servos.items()}
            Controller.SetMotionSpeed(10)
            with Controller.lock:
                Controller._write_active_slider_commands_locked()
            Self.assertEqual(Calculate.call_count, 2)
            Slower = {Name: Joint.command_speed for Name, Joint in Controller.servos.items()}
            Self.assertLess(max(map(abs, Slower.values())), max(map(abs, First.values())))
            for Name, Joint in Controller.servos.items():
                Bus.position[Name] = Joint.target_raw
            Controller.refresh()
            Self.assertEqual(Calculate.call_count, 3)
            Self.assertTrue(all(Joint.command_speed == 0 for Joint in Controller.servos.values()))
            Self.assertIsNone(Controller.MotionRoute)

    def TestHeldArmDoesNotCalculateRouteCommands(Self):
        Controller, _ = MakeController()
        with Patch.object(Controller, "RouteSpeeds", side_effect=AssertionError("idle route computation")):
            Controller.refresh()
        Self.assertIsNone(Controller.MotionFault)

    def TestPerFrameWritesMatchRepeatedCalculationThroughStagesAndSpeedChanges(Self):
        # The old dispatch calculated all six joint speeds again for every servo write.
        # Reproduce that independently, then compare every bus write and feedback frame,
        # including waypoint switches, late/sticky servos and a live throttle change.
        for Case, ModelName in ((0, "nominal"), (2, "late+fast"), (4, "sticky"), (6, "late")):
            with Self.subTest(Case=Case, Model=ModelName):
                _, Start, Request = Measure.Cases[Case]
                Fast, FastBus = Measure.MakeController(Start)
                Reference, ReferenceBus = Measure.MakeController(Start)
                OriginalSend = Reference._send_slider_velocity_locked

                def RepeatCalculation(Servo, **Options):
                    Options.pop("route_speeds", None)
                    return OriginalSend(Servo, **Options)

                Reference._send_slider_velocity_locked = RepeatCalculation
                for Controller in (Fast, Reference):
                    Controller.SetMotionSpeed(100)
                    Ok, Message = Measure.Send(Controller, Request)
                    Self.assertTrue(Ok, Message)
                Self.assertEqual(Fast.MotionRoute["Path"], Reference.MotionRoute["Path"])
                Self.assertEqual(Fast.MotionRoute["Reach"], Reference.MotionRoute["Reach"])
                Self.assertEqual(FastBus.writes, ReferenceBus.writes)
                Make = Measure.NominalModel if ModelName == "nominal" else Measure.HarshModels[ModelName]
                Models = (Make(FastBus), Make(ReferenceBus))
                Finished = False
                for Frame in range(1800):
                    if Frame in (17, 45):
                        for Controller in (Fast, Reference):
                            Controller.SetMotionSpeed(18 if Frame == 17 else 100)
                    for Controller, Bus, Model in zip((Fast, Reference), (FastBus, ReferenceBus), Models):
                        Model.Step()
                        Bus.writes.clear()
                        Controller.last_refresh_s = Time.monotonic()
                        Controller.refresh()
                    Self.assertEqual(FastBus.writes, ReferenceBus.writes, f"frame {Frame}")
                    Self.assertEqual(FastBus.position, ReferenceBus.position, f"frame {Frame}")
                    Self.assertIsNone(Fast.MotionFault)
                    Self.assertIsNone(Reference.MotionFault)
                    Self.assertEqual(Fast.MotionRoute is None, Reference.MotionRoute is None)
                    if Fast.MotionRoute is None:
                        Finished = True
                        break
                Self.assertTrue(Finished, "both models must finish")

    def TestANewMoveDuringAHoldCorrectionKeepsTheParkedJointsGoals(Self):
        """2026-11-11 16:10: a send_ik arrived while the lift streamed a hold correction and the pan, elbow and wrist were
        parked a few steps off their goals, which their position holds held against the load. HoldIfNearlyThere stopped
        the motion with StopMotion, which re-held every joint where it stood: the parked joints lost those offsets, sagged
        8 and 4 steps while the move planned, and it was refused ("Arm moved during planning"). Now only the streaming
        joint stops, held at its target; the parked joints keep their goals and the move starts.

        The servos here rest, in position mode, as far off their goal as they are now (the load against their P term):
        a goal moved to where a joint stands lets it sag that far again."""
        from feetech_simple import OperatingMode
        from TestFlyByRoutes import FlyByRouteTests, JitterStartRaw, JitterGoalRaw
        Controller, Bus = FlyByRouteTests.PlaceRaw(Bridge.DefaultMotionSpeedPercent, JitterGoalRaw)
        Off = {"shoulder_pan": 9, "shoulder_lift": 16, "elbow_flex": -9, "wrist_flex": 9, "wrist_roll": 0, "gripper": 0}
        with Controller.lock:
            for Name, Joint in Controller.servos.items():
                Joint.Holding = True
                Joint.target_raw = JitterGoalRaw[Name]
                Controller._stop_slider_velocity_locked(Joint, hold_target=True)
                Bus.position[Name] = (JitterGoalRaw[Name] + Off[Name]) % 4096
        Controller.refresh()  # the lift, 16 off (past the tolerance), re-arms; the others are parked within it
        Lift = Controller.servos["shoulder_lift"]
        Self.assertIsNotNone(Lift.command_raw)
        Self.assertEqual(Bus.reg("shoulder_lift", "Operating_Mode"), OperatingMode.VELOCITY.value)
        Parked = [Name for Name in Bridge.MOTOR_NAMES if Name != "shoulder_lift"]
        Self.assertTrue(all(Controller.servos[Name].command_raw is None for Name in Parked))
        Goals = {Name: Bus.reg(Name, "Goal_Position") for Name in Parked}
        Self.assertEqual(Goals, {Name: JitterGoalRaw[Name] for Name in Parked})
        Plan = Controller.PlanIkRoute
        Before, Planning = len(Bus.writes), {}

        def PlanWhileSagging(*Arguments, **Options):
            # As the move plans (HoldIfNearlyThere has run): the goals written since the send, and where they stand.
            Planning["Writes"] = [Write for Write in Bus.writes[Before:] if Write[0] == "Goal_Position"]
            Planning["Goals"] = {Name: Bus.reg(Name, "Goal_Position") for Name in Bridge.MOTOR_NAMES}
            Planning["Holding"] = {Name: Joint.Holding for Name, Joint in Controller.servos.items()}
            Path = Plan(*Arguments, **Options)
            for Name in Bridge.MOTOR_NAMES:
                if Bus.reg(Name, "Operating_Mode") == OperatingMode.POSITION.value:
                    Bus.position[Name] = (Bus.reg(Name, "Goal_Position") + Off[Name]) % 4096
            return Path
        Angles = {Name: Controller._ik_angle_from_raw(Controller.servos[Name], JitterStartRaw[Name]) for Name in Bridge.MOTOR_NAMES}
        Target = {**Bridge.forward_tip_position(Controller.arm_geometry, Angles),
                  "wrist_pitch": Bridge.wrist_tip_pitch_degrees(Controller.arm_geometry, Angles)}
        with Patch.object(Controller, "PlanIkRoute", PlanWhileSagging):
            Ok, Message = Controller.send_ik(Target=Target)
        Self.assertTrue(Ok, Message)
        Self.assertNotIn("moved during planning", Message)
        Self.assertIsNotNone(Controller.MotionRoute)
        # The stop wrote the lift's goal alone, at its target; the parked joints kept theirs, and their Holding.
        Self.assertEqual({Name for _, Name, _ in Planning["Writes"]}, {"shoulder_lift"})
        Self.assertEqual(Planning["Goals"], dict(JitterGoalRaw))
        Self.assertTrue(all(Planning["Holding"].values()), Planning["Holding"])
        for Name in Parked:
            Self.assertEqual(Controller.MotionRoute["Start"][Name], (JitterGoalRaw[Name] + Off[Name]) % 4096, Name)


def load_tests(Loader, Tests, Pattern):
    Prefixed = Unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return Prefixed.loadTestsFromTestCase(MotionDispatchTests)


if __name__ == "__main__":
    Loader = Unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    Result = Unittest.TextTestRunner(verbosity=2).run(Loader.loadTestsFromTestCase(MotionDispatchTests))
    raise SystemExit(not Result.wasSuccessful())
