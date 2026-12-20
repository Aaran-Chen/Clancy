"""A joint a little outside its checked route stops the route holding, and the route is carried on from there
(bridge_server.HoldRouteExit, ResumeRoute), instead of latching a fault that coasts every joint. Simulated motors only.

2026-11-10 19:25:20 (bridge_events.jsonl, route_timing.jsonl): on the last stages of a ten-stage move the shoulder pan
stuck at 3096..3091 for 0.45 s while commanded -148 steps/s, broke free at up to -742 steps/s (five times its command),
ran through the last waypoint and the route end (2999) and stood at 2981: 18 steps past the end, 2 past the 16-step
tracking allowance. Both re-reads agreed (2981, 2981), "shoulder_pan left the checked basket route" latched, every joint
coasted, and the arm dropped with the lift and elbow 130 and 116 steps short of their goals. The AI's task ended on the
fault. Three more routes ended the same way that evening, 1 to 15 steps outside."""
import time as Time
import unittest as Unittest
from unittest.mock import patch as Patch

import BasketCollision as Collision
import SceneSafety
import bridge_server as Bridge
from feetech_simple import OperatingMode
from TestAuditSafety import Age, SyntheticScene
from TestFlyByRoutes import Execute, FrameSeconds, JointCaps, ServoModel, SpecCaps
from TestSafety import MakeController

Names = Bridge.MOTOR_NAMES
# The route of 19:25:20 as the bridge recorded it (route_timing.jsonl): where it started, its ten waypoints, and the
# reach each waypoint's stage was certified with (32 for every joint, more for the lift and elbow carrying on; the
# route end 15 for the wrist only). No tight or arrive waypoint.
LoggedStart = dict(zip(Names, (3470, 3334, 2481, 949, 1532, 1690)))
LoggedWaypoints = [dict(zip(Names, Point)) for Point in (
    (3451, 3402, 2418, 940, 1532, 1690), (3413, 3537, 2293, 923, 1532, 1690), (3357, 3740, 2105, 897, 1532, 1690),
    (3300, 3943, 1918, 871, 1532, 1690), (3244, 50, 1730, 845, 1532, 1690), (3187, 253, 1542, 819, 1532, 1690),
    (3131, 456, 1354, 793, 1532, 1690), (3074, 658, 1166, 768, 1532, 1690), (3037, 794, 1041, 750, 1532, 1690),
    (2999, 929, 916, 733, 1532, 1690))]
LoggedReach = {Index: {**dict.fromkeys(Names, 32), "shoulder_lift": Lift, "elbow_flex": Elbow} for Index, (Lift, Elbow) in
               enumerate(((34, 32), (67, 62), (101, 94), (101, 93), (101, 94), (101, 94), (101, 94), (101, 94), (68, 62)))}
LoggedReach[9] = {"wrist_flex": 15}
# The pan as it was read: stuck at 3091 until the stage into the last waypoint had run 13 frames, then each frame's
# travel as it broke free (3088, 3084, 3078, 3068, 3050, 3028, 3005, 2986, 2981).
StuckAtRaw, StuckFrames, LurchSteps = 3091, 13, (-3, -4, -6, -10, -18, -22, -23, -19, -5)
# The fault's record (bridge_events.jsonl): the last stage, the pan 2 steps outside what the monitor allowed.
LoggedFault = {"route_stage": 10, "route_stages": 10, "stage_start_raw": 3037, "stage_goal_raw": 2999, "reads": [2981, 2981]}


def setUpModule():
    """As in TestFlyByRoutes: the routes planned here must not depend on how busy the PC is (the reach pass stops at
    ROUTE_REACH_ASSIGN_SECONDS of wall clock)."""
    Clock = Patch.object(Bridge, "ROUTE_REACH_ASSIGN_SECONDS", 60.0)
    Clock.start()
    Unittest.addModuleCleanup(Clock.stop)
    # Routes here fly velocity flight, as contact advances, calibration routes, stages across the encoder wrap and
    # set_motion_tuning {"flight": "velocity"} still do; stream flight (opt-in since the 2026-12-04 arm trip) is
    # TestStreamFlight's.
    VelocityFlight = Patch.dict(Bridge.MotionTuningDefaults, {"flight": "velocity"})
    VelocityFlight.start()
    Unittest.addModuleCleanup(VelocityFlight.stop)


class StickSlipServoModel(ServoModel):
    """ServoModel with a shoulder pan that sticks and then breaks free, as on 2026-11-10: once it reaches StuckAtRaw it
    stays there whatever it is told until the route's stage 8 has run StuckFrames frames, then travels LurchSteps, one
    a frame, whatever it is told (a velocity loop wound up against stiction), and obeys again after that."""

    def __init__(Self, Bus, Controller):
        super().__init__(Bus)
        Self.Controller, Self.Stuck, Self.Waited, Self.Lurch = Controller, False, 0, None

    def Step(Self):
        super().Step()
        Route, Name = Self.Controller.MotionRoute, "shoulder_pan"
        if Self.Lurch is None and not Self.Stuck and Route is not None and Self.Bus.position[Name] <= StuckAtRaw:
            Self.Stuck = True
        if Self.Stuck and Self.Lurch is None:
            Self.Place(StuckAtRaw)
            Self.Waited += Route is not None and Route["Index"] == 8
            if Self.Waited > StuckFrames:
                Self.Lurch, Self.At = 0, StuckAtRaw
        elif Self.Lurch is not None and Self.Lurch < len(LurchSteps):
            Self.At += LurchSteps[Self.Lurch]
            Self.Lurch += 1
            Self.Place(Self.At)

    def Place(Self, Raw):
        Self.Exact["shoulder_pan"], Self.Velocity["shoulder_pan"], Self.Bus.position["shoulder_pan"] = float(Raw), 0.0, Raw


def PlaceRaw(Raw, Percent=100):
    Controller, Bus = MakeController()
    for Name, Value in Raw.items():
        Servo = Controller.servos[Name]
        Servo.present_raw = Servo.target_raw = Servo.HardwareRaw = Bus.position[Name] = Value
    Bus.configure_motors()
    Controller.refresh()
    Controller.SetMotionSpeed(Percent)
    return Controller, Bus


def Frames(Controller, Model, Count, Each=None):
    """Count control frames on the simulated servos, stopping when the route ends (arrived, held or faulted)."""
    for _ in range(Count):
        Controller.last_refresh_s = Bridge.time.monotonic()  # simulated frames run faster than real time
        Model.Step()
        Controller.refresh()
        if Each:
            Each()
        if Controller.MotionRoute is None:
            return


def Hold(Controller, Model, Count=15):
    """Count frames with no route: the arm holding (0.5 s by default, ROUTE_EXIT_HOLD_S)."""
    for _ in range(Count):
        Controller.last_refresh_s = Bridge.time.monotonic()
        Model.Step()
        Controller.refresh()


def Kinds(Events, Kind):
    return [Event for Event in Events if Event["kind"] == Kind]


class RouteExitHoldTests(Unittest.TestCase):
    def ReplayLoggedRoute(Self, Advisory=False):
        """The logged route on the simulated servos, the pan sticking and breaking free as logged, until it ends.
        Advisory: run as a CLANCY QUICK /run_route leg with contact refusals off (RouteRunner.ContactRefusals False)."""
        Controller, Bus = PlaceRaw(LoggedStart)
        Controller.RouteContactAdvisory = Advisory
        Controller.RouteContactRisk = 0.3 if Advisory else 0.0
        Events, Timings = [], []
        Controller.EventSink, Controller.TimingSink = Events.append, Timings.append
        with Controller.lock:
            Controller.StartMotionRoute(Collision.RoutePath(LoggedWaypoints, Reach=LoggedReach), PlannedStart=dict(LoggedStart))
        Epoch = Controller.state_snapshot()["motion_epoch"]
        Model = StickSlipServoModel(Bus, Controller)
        with Patch.dict(JointCaps, SpecCaps):
            Frames(Controller, Model, 400)
        Self.assertIsNone(Controller.MotionRoute)
        Self.assertEqual(Model.Lurch, len(LurchSteps), "the pan stuck and broke free")
        return Controller, Bus, Model, Events, Timings, Epoch

    def AssertLoggedExit(Self, Details):
        """The monitor saw what it saw on the arm: the last stage, the pan 18 past the end and 2 past what it allows."""
        Self.assertEqual({Key: Details[Key] for Key in LoggedFault}, LoggedFault)
        Low, High = Details["allowed_track_raw"]
        Allowance = Collision.Model["JointTrackingAllowanceRaw"]
        Self.assertEqual((Low - Details["track_raw"], High - Low), (2, 38 + Collision.WaypointReachRaw + 2 * Allowance))

    def TestTheLoggedLurchCoastedTheArmUnderTheOldRule(Self):
        # The failure itself, with holding switched off (no exit is inside a negative margin): the latch, every joint
        # coasted mid-leg, the fault's record as logged.
        with Patch.object(Bridge, "ROUTE_EXIT_HOLD_MARGIN_RAW", -1):
            Controller, Bus, Model, Events, Timings, _ = Self.ReplayLoggedRoute()
        Self.assertEqual(Controller.MotionFault, "shoulder_pan left the checked basket route")
        Self.assertFalse(Bus.torque_enabled, "every joint coasted")
        Self.assertIsNone(Controller.RouteResume)
        Self.AssertLoggedExit(Kinds(Events, "motion_fault")[0]["details"])
        Self.assertEqual((Timings[-1]["fault"], Timings[-1]["stage_at_fault"]), ("shoulder_pan left the checked basket route", 9))
        # Dropped mid-leg: the lift and elbow were still far short of the route end (130 and 116 steps on the arm).
        for Name in ("shoulder_lift", "elbow_flex"):
            Self.assertGreater(Controller._circular_raw_distance(Bus.position[Name], LoggedWaypoints[-1][Name]), 80, Name)

    def TestTheLoggedLurchIsHeldAndTheRouteCarriedOn(Self):
        Controller, Bus, Model, Events, Timings, Epoch = Self.ReplayLoggedRoute()
        # Stopped holding, torque on: no fault, no trip, nothing commanded.
        Self.assertIsNone(Controller.MotionFault, Controller.status)
        Self.assertIsNone(Controller.ProtectionTrip)
        Self.assertTrue(Bus.torque_enabled and Controller.torque_enabled)
        Self.assertFalse(Kinds(Events, "motion_fault") + Kinds(Events, "protection_trip"))
        Exit = Kinds(Events, "route_exit")
        Self.assertEqual(len(Exit), 1)
        Self.AssertLoggedExit(Exit[0]["details"])
        Self.assertEqual((Exit[0]["joint"], Exit[0]["details"]["outside_raw"], Exit[0]["details"]["resume"]),
                         ("shoulder_pan", {"shoulder_pan": 2}, "pending"))
        # The held route keeps its frames, as a faulted one does.
        Self.assertEqual((Timings[-1]["held"], Timings[-1]["stage_at_hold"]), ("shoulder_pan left the checked basket route", 9))
        Self.assertNotIn("fault", Timings[-1])
        Pending = Controller.RouteResume
        Self.assertIsNotNone(Pending)
        Self.assertEqual(Pending["Targets"], {Name: LoggedWaypoints[-1][Name] for Name in ("shoulder_pan", "shoulder_lift", "elbow_flex")})
        Held = dict(Bus.position)
        Self.assertEqual(Held["shoulder_pan"], 2981)
        # To the page it is still that one motion: a route, moving, the same motion epoch; no depth-camera open starts.
        State = Controller.state_snapshot()
        Self.assertEqual(State["motion_route"], {"stage": 10, "stages": 10, "held": True})
        Self.assertTrue(all(Servo["moving"] for Servo in State["servos"].values()))
        Self.assertEqual((State["motion_epoch"], State["motion_fault"]), (Epoch, None))
        Self.assertIn("Route paused: shoulder_pan left the checked basket route by 2 steps", State["status"])
        Self.assertTrue(Controller.CameraMustWait())
        # The hold: every joint keeps its place in its servo's own position hold, the pan where it stopped, outside
        # the checked route. Nothing drives it back onto the route unchecked, and a late control frame would find the
        # arm holding still (ArmHoldsStill), not moving.
        Writes = len(Bus.writes)
        Hold(Controller, Model)
        Self.assertIsNone(Controller.MotionFault, Controller.status)
        Self.assertTrue(Controller.ArmHoldsStill())
        Self.assertEqual(len(Bus.writes), Writes, "no command while it holds")
        for Name in Names:
            Self.assertEqual(Bus.reg(Name, "Operating_Mode"), OperatingMode.POSITION.value, Name)
            Self.assertEqual(Bus.reg(Name, "Goal_Position"), Held[Name], Name)
            Self.assertLessEqual(Controller._circular_raw_distance(Bus.position[Name], Held[Name]), 1, Name)
        Self.assertIn("Route paused", Controller.status)
        # Carried on: a new route from exactly where the arm holds, planned by the planner every move uses, and its
        # first stage certifies from that pose on its own.
        with Patch.object(Bridge.BridgeController, "PlanMotionRoute", autospec=True,
                          side_effect=Bridge.BridgeController.PlanMotionRoute) as Planned:
            Ok, Message = Controller.ResumeRoute(Pending, Settle=False)
        Self.assertTrue(Ok, Message)
        Self.assertEqual(Planned.call_args.args[1], Pending["Targets"])
        Route = Controller.MotionRoute
        Self.assertEqual((Route["Origin"], Route["Resumes"]), ({Name: Bus.position[Name] for Name in Names}, 1))
        Self.assertEqual({Name: Route["Path"][-1][Name] for Name in Pending["Targets"]}, Pending["Targets"])
        Check = Controller.SolverSnapshot()
        Check.ValidateMotionPath(Route["Path"][0])
        State = Controller.state_snapshot()
        Self.assertEqual((State["motion_epoch"], bool(State["motion_route"])), (Epoch, True))
        Self.assertIsNone(Controller.RouteResume)
        Self.assertFalse(Controller.MotionsStarting)
        with Patch.dict(JointCaps, SpecCaps):
            Execute(Self, Controller, Bus, Model=Model)
        # Arrived where the move was sent, every joint within its goal tolerance; still one motion to the page.
        for Name in Names:
            Self.assertLessEqual(Controller._circular_raw_distance(Bus.position[Name], LoggedWaypoints[-1][Name]),
                                 Controller._slider_goal_tolerance_raw(Name), Name)
        Self.assertIn("motion complete", Controller.status)
        Self.assertTrue(Bus.torque_enabled)
        State = Controller.state_snapshot()
        Self.assertEqual((State["motion_epoch"], State["motion_route"], State["motion_fault"]), (Epoch, None, None))
        Self.assertEqual([Event["details"]["resumes"] for Event in Kinds(Events, "route_resume")], [1])
        Self.assertEqual((Timings[-1]["resumes"], Timings[-1]["start_raw"]["shoulder_pan"]), (1, 2981))
        Self.assertFalse(Kinds(Events, "motion_fault") + Kinds(Events, "protection_trip"))

    def Staged(Self):
        """A pan move of 200 steps under way on the simulated servos, a few frames in."""
        Controller, Bus = MakeController()
        Events = []
        Controller.EventSink = Events.append
        Target = Controller.servos["shoulder_pan"].present_raw + 200
        Ok, Message = Controller.move_servo("shoulder_pan", Target)
        Self.assertTrue(Ok, Message)
        Model = ServoModel(Bus)
        Frames(Controller, Model, 5)
        Self.assertIsNotNone(Controller.MotionRoute)
        return Controller, Bus, Model, Events, Target

    def Knock(Self, Controller, Bus, Model, Steps, Name="wrist_roll"):
        """Name, which the route holds still, is moved Steps off its place (16 are allowed) and the next frame runs."""
        Bus.position[Name] += Steps
        Model.Exact.pop(Name, None)
        Controller.last_refresh_s = Bridge.time.monotonic()
        Controller.refresh()

    def TestWithContactRefusalsOffTheExitIsAWarningAndTheRouteCarriesOn(Self):
        # 2026-12-15 01:04: every CLANCY QUICK route stopped within 1-2 s on 15-20 steps of servo lag ("left the checked
        # basket route"). With RouteRunner.ContactRefusals False (RouteContactAdvisory on the arm) the exit is logged once,
        # with the leg's contact risk, and the route runs to its end: no hold, no resume, no fault.
        Controller, Bus, Model, Events, Timings, Epoch = Self.ReplayLoggedRoute(Advisory=True)
        Self.assertIsNone(Controller.MotionFault, Controller.status)
        Self.assertIsNone(Controller.ProtectionTrip)
        Self.assertIsNone(Controller.RouteResume)
        Self.assertTrue(Bus.torque_enabled)
        Self.assertFalse(Kinds(Events, "route_exit") + Kinds(Events, "motion_fault") + Kinds(Events, "protection_trip"))
        Warned = Kinds(Events, "route_exit_warning")
        Self.assertEqual([Event["joint"] for Event in Warned], ["shoulder_pan"], "warned once")
        Self.assertEqual((Warned[0]["details"]["contact_risk"], Warned[0]["details"]["advisory"]), (0.3, True))
        Self.assertIn("not stopped: contact risk 0.30", Warned[0]["reason"])
        Self.assertTrue(Controller.LastRoute.get("Done"), "the route ended as planned")
        for Name in ("shoulder_lift", "elbow_flex"):
            Self.assertLessEqual(Controller._circular_raw_distance(Bus.position[Name], LoggedWaypoints[-1][Name]),
                                 Bridge.SLIDER_GOAL_TOLERANCE_RAW + 2, Name)

    def TestOnlyAnExitWithinTheMarginAtAConfirmedPositionIsHeld(Self):
        Allowance, Margin = Collision.Model["JointTrackingAllowanceRaw"], Bridge.ROUTE_EXIT_HOLD_MARGIN_RAW
        for Steps, Held in ((Allowance + 1, True), (Allowance + Margin, True), (Allowance + Margin + 1, False),
                            (-(Allowance + Margin), True), (-(Allowance + Margin + 1), False)):
            with Self.subTest(Steps=Steps):
                Controller, Bus, Model, Events, _ = Self.Staged()
                Self.Knock(Controller, Bus, Model, Steps)
                Self.assertIsNone(Controller.MotionRoute)
                Self.assertEqual(Bus.torque_enabled, Held)
                Self.assertEqual(Controller.MotionFault, None if Held else "wrist_roll left the checked basket route")
                Self.assertEqual(Controller.RouteResume is not None, Held)
                Self.assertEqual(len(Kinds(Events, "route_exit")), Held)
                Self.assertEqual(len(Kinds(Events, "motion_fault")), not Held)
        # Re-reads that agree with neither each other nor the route confirm no position to hold at: coasted, as before.
        Controller, Bus, Model, Events, _ = Self.Staged()
        Roll, Read = Bus.position["wrist_roll"], Bus.read
        Script = [Roll + 30, Roll + 30, Roll + 45]
        Bus.read = lambda Reg, Name, **Options: (Script.pop(0) if Script and (Reg, Name) == ("Present_Position", "wrist_roll")
                                                 else Read(Reg, Name, **Options))
        Controller.last_refresh_s = Bridge.time.monotonic()
        Controller.refresh()
        Self.assertEqual(Controller.MotionFault, "wrist_roll left the checked basket route")
        Self.assertFalse(Bus.torque_enabled)
        Self.assertEqual(Kinds(Events, "motion_fault")[0]["details"]["reads"], [Roll + 30, Roll + 45])
        # A calibration's route latches as before: the page ends a calibration on the fault.
        Controller, Bus = MakeController()
        First = {Name: Servo.present_raw for Name, Servo in Controller.servos.items()}
        First["shoulder_pan"] += 100
        Controller.ValidateMotionPath(First)
        with Controller.lock:
            Controller.StartMotionRoute([First], Calibration=True)
        Bus.position["wrist_roll"] += 30
        Controller.refresh()
        Self.assertEqual(Controller.MotionFault, "wrist_roll left the checked basket route")
        Self.assertFalse(Bus.torque_enabled)

    def TestAMotionIsResumedOnlySoOftenThenItStaysHeld(Self):
        Controller, Bus, Model, Events, Target = Self.Staged()
        Epoch = Controller.state_snapshot()["motion_epoch"]
        for Resumed in range(1, Bridge.ROUTE_EXIT_RESUMES + 1):
            Self.Knock(Controller, Bus, Model, 25)
            Pending = Controller.RouteResume
            Self.assertIsNotNone(Pending, Controller.status)
            Hold(Controller, Model)
            Ok, Message = Controller.ResumeRoute(Pending, Settle=False)
            Self.assertTrue(Ok, Message)
            Self.assertEqual(Controller.MotionRoute["Resumes"], Resumed)
            Self.assertEqual(Controller.state_snapshot()["motion_epoch"], Epoch)
            Frames(Controller, Model, 3)
            Self.assertIsNotNone(Controller.MotionRoute)
        # Once more: it holds and stays held, torque on, and the page sees the motion stop.
        Self.Knock(Controller, Bus, Model, 25)
        Self.assertIsNone(Controller.MotionRoute)
        Self.assertIsNone(Controller.RouteResume)
        Self.assertIsNone(Controller.MotionFault)
        Self.assertTrue(Bus.torque_enabled)
        Self.assertFalse(Controller.MotionsStarting)
        State = Controller.state_snapshot()
        Self.assertEqual((State["motion_epoch"], State["motion_route"]), (Epoch + 1, None))
        Self.assertFalse(any(Servo["moving"] for Servo in State["servos"].values()))
        Text = f"Not resumed: it has left its checked route {Bridge.ROUTE_EXIT_RESUMES + 1} times on this motion"
        Self.assertIn(Text, Controller.status)
        Self.assertEqual(Kinds(Events, "route_exit")[-1]["details"]["resume"], Text.split(": ", 1)[1])
        # The reason stays the status while the arm holds (the next frames read "Bridge live" otherwise).
        Hold(Controller, Model, 5)
        Self.assertIn(Text, Controller.status)
        Self.assertTrue(Bus.torque_enabled)

    def TestARouteThatCannotBeCertifiedAgainStaysHeld(Self):
        Controller, Bus, Model, Events, _ = Self.Staged()
        Epoch = Controller.state_snapshot()["motion_epoch"]
        Self.Knock(Controller, Bus, Model, 25)
        Pending = Controller.RouteResume
        Hold(Controller, Model)
        Goals, Writes = {Name: Bus.reg(Name, "Goal_Position") for Name in Names}, len(Bus.writes)
        with Patch.object(Bridge.BridgeController, "PlanMotionRoute", side_effect=ValueError("Blocked by the robot body")):
            Ok, Message = Controller.ResumeRoute(Pending, Settle=False)
        Self.assertFalse(Ok)
        Self.assertIn("Not resumed: Blocked by the robot body", Message)
        # Nothing was written: the arm holds where it stopped, torque on, no fault, and the page sees the motion stop.
        Self.assertEqual(len(Bus.writes), Writes)
        Self.assertEqual({Name: Bus.reg(Name, "Goal_Position") for Name in Names}, Goals)
        Self.assertIsNone(Controller.MotionRoute)
        Self.assertIsNone(Controller.RouteResume)
        Self.assertIsNone(Controller.MotionFault)
        Self.assertTrue(Bus.torque_enabled)
        Self.assertFalse(Controller.MotionsStarting)
        Self.assertEqual(Controller.state_snapshot()["motion_epoch"], Epoch + 1)
        Self.assertIn("Blocked by the robot body", Kinds(Events, "motion_abort")[-1]["reason"])
        Hold(Controller, Model, 5)
        Self.assertIn("Not resumed: Blocked by the robot body", Controller.status)

    def TestAnArmStillSettlingIsPlannedOnceMoreFromWhereItRests(Self):
        # The lift creeps 5 steps while the route is planned again (still settling into its hold): that route is not
        # started, the arm is planned from where it now rests, once. Creeping again, it stays held.
        Plan = Bridge.BridgeController.PlanMotionRoute
        for Creeps, Resumed in ((1, True), (2, False)):
            with Self.subTest(Creeps=Creeps):
                Controller, Bus, Model, Events, _ = Self.Staged()
                Self.Knock(Controller, Bus, Model, 25)
                Pending = Controller.RouteResume
                Hold(Controller, Model)
                Starts = []

                def Creeping(Snapshot, Targets, *Args, **Options):
                    Starts.append(Snapshot.servos["shoulder_lift"].present_raw)
                    if len(Starts) <= Creeps:
                        Bus.position["shoulder_lift"] += 5
                        Bus.write("Goal_Position", "shoulder_lift", Bus.position["shoulder_lift"])
                    return Plan(Snapshot, Targets, *Args, **Options)
                with Patch.object(Bridge.BridgeController, "PlanMotionRoute", autospec=True, side_effect=Creeping):
                    Ok, Message = Controller.ResumeRoute(Pending, Settle=False)
                Self.assertEqual(Ok, Resumed, Message)
                Self.assertEqual(Starts, [Starts[0], Starts[0] + 5], "planned twice, the second time from where it rests")
                Self.assertIsNone(Controller.MotionFault)
                Self.assertTrue(Bus.torque_enabled)
                Self.assertIsNone(Controller.RouteResume)
                if Resumed:
                    Self.assertEqual(Controller.MotionRoute["Origin"]["shoulder_lift"], Starts[0] + 5)
                else:
                    Self.assertIsNone(Controller.MotionRoute)
                    Self.assertIn("Not resumed: the arm moved while the route was planned again", Controller.status)

    def TestASceneBoundRouteIsCarriedOnAroundItsSceneOrWithoutIt(Self):
        # An AI move is planned around its measured scene. Carried on, it is planned around that same scene while it is
        # still the current one and good for the route's time. The camera's obstacles are estimates, here as for any
        # move: a scene that changed or expired while the arm held is no collision, and the route carries on without
        # it, against the certain geometry alone (scene_fallback), as a running route does.
        for Case, Fallback in (("current", None), ("revoked", "scene"), ("expiring", "expires in")):
            with Self.subTest(Case):
                Controller, Bus = MakeController()
                Events = []
                Controller.EventSink = Events.append
                Scene = SyntheticScene()
                Target = Controller.servos["shoulder_pan"].present_raw + 200
                Ok, Message = Controller.move_servo("shoulder_pan", Target, Scene["id"], True, False)
                Self.assertTrue(Ok, Message)
                Model = ServoModel(Bus)
                Frames(Controller, Model, 5)
                Self.assertEqual(Controller.ActiveScene["id"], Scene["id"])
                Self.Knock(Controller, Bus, Model, 25)
                Pending = Controller.RouteResume
                Self.assertEqual(Pending["SceneId"], Scene["id"])
                Self.assertIsNone(Controller.ActiveScene, "no scene while no route runs (audit M1)")
                Self.assertTrue(Controller.SceneBoundRouteActive(), "a /locate now would revoke the scene it resumes against")
                Hold(Controller, Model)
                if Case == "revoked":
                    SceneSafety.Invalidate()  # what every /locate does first
                if Case == "expiring":
                    Age(Scene, SceneSafety.MaximumAgeSeconds - 5)
                Bound = []
                Bind = Bridge.BridgeController.BindScene
                with Patch.object(Bridge.BridgeController, "BindScene", autospec=True,
                                  side_effect=lambda Snapshot, *Args: (Bound.append(Args), Bind(Snapshot, *Args))[1]):
                    Ok, Message = Controller.ResumeRoute(Pending, Settle=False)
                Self.assertTrue(Ok, Message)
                Self.assertEqual(Bound[0], (Scene["id"], True, None), "bound to its scene, required, the carry as it was")
                Self.assertIsNone(Controller.MotionFault)
                Self.assertTrue(Bus.torque_enabled)
                Fell = Kinds(Events, "scene_fallback")
                if Fallback is None:
                    Self.assertEqual(Controller.ActiveScene["id"], Scene["id"])
                    Self.assertFalse(Fell)
                else:
                    Self.assertIsNone(Controller.ActiveScene)
                    Self.assertEqual(len(Fell), 1)
                    Self.assertIn(Fallback, Fell[0]["reason"])
                    Self.assertIn("Routed without the camera's measured obstacles", Message)
                Execute(Self, Controller, Bus, Model=Model)
                Self.assertLessEqual(Controller._circular_raw_distance(Bus.position["shoulder_pan"], Target),
                                     Bridge.SLIDER_GOAL_TOLERANCE_RAW)
        SceneSafety.Invalidate()

    def TestAStopHoldOrCoastWhileItHoldsDropsTheResume(Self):
        for Case in ("stop", "hold", "coast", "preempted"):
            with Self.subTest(Case):
                Controller, Bus, Model, Events, Target = Self.Staged()
                Self.Knock(Controller, Bus, Model, 25)
                Pending = Controller.RouteResume
                Hold(Controller, Model)
                if Case == "stop":
                    Controller.StopMotion()
                if Case == "hold":  # Hold pressed while it holds: the held route is not carried on
                    Self.assertEqual(Controller.toggle_torque(True), (True, "Hold pressed: motion stopped, holding where it is"))
                if Case == "coast":
                    Self.assertTrue(Controller.toggle_torque(False)[0])
                if Case == "preempted":  # Stop was pressed and has not run yet
                    Bridge.BumpPreemptGeneration()
                Aborts, Status = len(Kinds(Events, "motion_abort")), Controller.status
                Ok, Message = Controller.ResumeRoute(Pending, Settle=False)
                Self.assertFalse(Ok, Message)
                Self.assertIsNone(Controller.MotionRoute, "no route was started")
                Self.assertIsNone(Controller.RouteResume)
                Self.assertIsNone(Controller.MotionFault)
                Self.assertFalse(Controller.MotionsStarting)
                Self.assertEqual(Bus.torque_enabled, Case != "coast")
                State = Controller.state_snapshot()
                Self.assertEqual((State["motion_route"], any(Servo["moving"] for Servo in State["servos"].values())), (None, False))
                if Case == "preempted":
                    Self.assertIn("Not resumed: Stop, Hold or Coast was pressed", Controller.status)
                else:  # dropped without a word: the stop keeps its own status and record
                    Self.assertEqual(Controller.status, Status)
                    Self.assertEqual(len(Kinds(Events, "motion_abort")), Aborts)

    def TestWhileARouteIsHeldToCarryOnOtherCommandsWaitAsTheyDoWhileItRuns(Self):
        Controller, Bus, Model, Events, Target = Self.Staged()
        Self.Knock(Controller, Bus, Model, 25)
        Pending = Controller.RouteResume
        Hold(Controller, Model)
        Writes, Epoch = len(Bus.writes), Controller.MotionEpoch
        Wait = "Wait for this motion to finish"
        Self.assertIn(Wait, Controller.move_servo("shoulder_pan", Target - 150)[1])
        Self.assertIn(Wait, Controller.send_ik()[1])
        Refused = Controller.go_home()
        Self.assertFalse(Refused[0])
        Self.assertIn("Wait for the arm to stop moving", Refused[1])
        # (Set Home, a joint-limit change, a joint-reading override and staging a target ask the same question.)
        Self.assertIn("Wait for the arm to stop moving", Controller.MovingRefusal("changing joint limits"))
        Self.assertEqual((len(Bus.writes), Controller.MotionEpoch), (Writes, Epoch), "nothing written, nothing cancelled")
        Self.assertIs(Controller.RouteResumePending(), Pending)
        Ok, Message = Controller.ResumeRoute(Pending, Settle=False)
        Self.assertTrue(Ok, Message)
        Execute(Self, Controller, Bus, Model=Model)
        Self.assertLessEqual(Controller._circular_raw_distance(Bus.position["shoulder_pan"], Target), Bridge.SLIDER_GOAL_TOLERANCE_RAW)

    def TestAnExitAsARouteStartsOrWithTheGripperStillMovingIsHeldButNotResumed(Self):
        # At the route's own start the caller is told the route did not start, so nothing may start it later.
        Controller, Bus = MakeController()
        Start = {Name: Servo.present_raw for Name, Servo in Controller.servos.items()}
        Planned = {**Start, "wrist_roll": Start["wrist_roll"] - 25}  # the roll stands 25 steps from where the route has it
        First = {**Planned, "shoulder_pan": Start["shoulder_pan"] + 100}
        Controller.ValidateMotionPath(First)
        with Controller.lock, Self.assertRaises(Bridge.RouteHeld) as Raised:
            Controller.StartMotionRoute([First], PlannedStart=Planned)
        Self.assertIn("Not resumed: it left the route as the route started", str(Raised.exception))
        Self.assertIsNone(Controller.RouteResume)
        Self.assertIsNone(Controller.MotionFault)
        Self.assertTrue(Bus.torque_enabled)
        # The gripper's travel is timed on the route (opening on the way, closing at Home): not planned again here.
        Controller, Bus = MakeController()
        Gripper = Controller.servos["gripper"]
        Self.assertTrue(Controller.move_servo("gripper", Gripper.present_raw + 120)[0])
        Model = ServoModel(Bus)
        Frames(Controller, Model, 2)
        Self.Knock(Controller, Bus, Model, 25)
        Self.assertIsNone(Controller.MotionRoute)
        Self.assertIsNone(Controller.RouteResume)
        Self.assertIsNone(Controller.MotionFault)
        Self.assertTrue(Bus.torque_enabled)
        Self.assertIn("Not resumed: the gripper was still moving on the route", Controller.status)

    def TestTheResumeRunsOnItsOwnThreadBesideTheControlLoop(Self):
        # As on the bridge: the control loop keeps running its frames while the hold is waited out and the route planned.
        Controller, Bus, Model, Events, Target = Self.Staged()
        Controller.RouteResumeThreaded = True
        Epoch = Controller.state_snapshot()["motion_epoch"]
        with Patch.object(Bridge, "ROUTE_EXIT_HOLD_S", 0.2):
            Self.Knock(Controller, Bus, Model, 25)
            Self.assertIsNotNone(Controller.RouteResume)
            Seen, Deadline = [], Time.monotonic() + 20
            while Time.monotonic() < Deadline and not (Seen and Controller.MotionRoute is None):
                Model.Step()
                Controller.refresh()
                Self.assertIsNone(Controller.MotionFault, Controller.status)
                if Controller.MotionRoute is not None:
                    Seen.append(Controller.MotionRoute.get("Resumes"))
                Self.assertEqual(Controller.state_snapshot()["motion_epoch"], Epoch)
                Time.sleep(FrameSeconds)
        Self.assertEqual(set(Seen), {1}, "the route was carried on once, and finished")
        Self.assertIsNone(Controller.RouteResume)
        Self.assertFalse(Controller.MotionsStarting)
        Self.assertLessEqual(Controller._circular_raw_distance(Bus.position["shoulder_pan"], Target), Bridge.SLIDER_GOAL_TOLERANCE_RAW)
        Self.assertEqual(len(Kinds(Events, "route_resume")), 1)
        Self.assertTrue(Bus.torque_enabled)


def load_tests(Loader, Tests, Pattern):
    """`python -m unittest TestRouteExitHold` runs the Test* methods too (unittest names this hook)."""
    Prefixed = Unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return Prefixed.loadTestsFromTestCase(RouteExitHoldTests)


if __name__ == "__main__":
    Loader = Unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    Result = Unittest.TextTestRunner(verbosity=2).run(Loader.loadTestsFromTestCase(RouteExitHoldTests))
    raise SystemExit(not Result.wasSuccessful())
