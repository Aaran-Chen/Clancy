"""Routes planned ahead of a send (PrePlanIk, POST /ik/preplan): cache hits, a miss on every key, stale pre-plans
cancelled, and a pre-planned route still passing every check a freshly planned one does. The same for Home's route,
planned ahead while the arm holds still (PrePlanHome, POST /home/preplan). FakeBus only, real planner."""
import threading as Threading
import time as Time
import unittest as Unittest
from unittest.mock import MagicMock, patch as Patch

import BasketCollision as Collision
import CadKinematics as Cad
import SceneSafety as Scene
import bridge_server as Bridge
from TestSafety import MakeController, LocalClient
from TestBasketCollision import StartValues, Place
from TestFlyByRoutes import Execute
from TestGripperWithTip import PlaceRaw
from TestSceneSafety import MODEL, snapshot as SceneSnapshot


def setUpModule():
    for Guard in (Patch.object(Bridge.depth_camera, "Opener", side_effect=RuntimeError("offline: no camera")),
                  Patch.object(Bridge, "RaiseProcessPriority", return_value="normal")):
        Guard.start()
        Unittest.addModuleCleanup(Guard.stop)


def Nudge(Controller, Pan=1.0, Lift=0.0):
    """A short tip move from where the arm is (the shoulder pan turned Pan degrees): it plans in a few milliseconds."""
    Angles = Controller._current_ik_angles()
    Angles["shoulder_pan"] += Pan
    Angles["shoulder_lift"] += Lift
    Tip = Cad.Positions(Controller.arm_geometry, Angles)[-1]
    return {"x": Tip["x"], "y": Tip["y"], "z": Tip["z"],
            "wrist_pitch": Bridge.wrist_tip_pitch_degrees(Controller.arm_geometry, Angles)}


def Ready():
    Controller, Bus = MakeController()
    Place(Controller, Bus, dict(zip(Collision.Names, StartValues)))
    return Controller, Bus


def Move(Controller, Bus, Name, Steps):
    Servo = Controller.servos[Name]
    Servo.present_raw = Servo.target_raw = Servo.HardwareRaw = Bus.position[Name] = Servo.present_raw + Steps


class PrePlanTests(Unittest.TestCase):
    def setUp(Self):
        Scene.Invalidate()
        Self.addCleanup(Scene.Invalidate)

    def SendCountingPlans(Self, Controller, **Options):
        """send_ik, and how many times it planned a route itself."""
        with Patch.object(Controller, "PlanIkRoute", wraps=Controller.PlanIkRoute) as Planned:
            Ok, Message = Controller.send_ik(**Options)
        return Ok, Message, Planned.call_count

    # ---- hits -------------------------------------------------------------------------------------------------

    def TestPrePlannedSendStartsThatRouteWithoutPlanning(Self):
        Controller, Bus = Ready()
        Goal = Nudge(Controller)
        Before = (dict(Controller.target_cm), Controller.MotionEpoch, Controller.status)
        Planned = Controller.PrePlanIk(Goal)
        Self.assertTrue(Planned["ok"], Planned)
        Self.assertTrue(Planned["ready"])
        Self.assertFalse(Planned["cached"])
        # Planning ahead moves nothing and writes nothing.
        Self.assertEqual(Bus.writes, [])
        Self.assertIsNone(Controller.MotionRoute)
        Self.assertEqual((dict(Controller.target_cm), Controller.MotionEpoch, Controller.status), Before)
        Path = Controller.PrePlans[-1]["Path"]
        # Asked again for the same target, it is already there.
        Self.assertTrue(Controller.PrePlanIk(Goal)["cached"])
        Ok, Message, Count = Self.SendCountingPlans(Controller, Target=Goal)
        Self.assertTrue(Ok, Message)
        Self.assertEqual(Count, 0, "a matching pre-plan must not be planned again")
        Self.assertEqual(Controller.MotionRoute["Path"], list(Path))
        Self.assertIsNotNone(Controller.MotionRoute["PrePlanSeconds"])
        Self.assertEqual(Controller.PrePlans, [], "a started route makes every pre-plan stale")

    def TestPrePlannedRouteIsTheRouteASendWouldPlan(Self):
        Planned = {}
        for Ahead in (False, True):
            Controller, _ = Ready()
            Goal = Nudge(Controller, Pan=6.0, Lift=-4.0)
            if Ahead:
                Self.assertTrue(Controller.PrePlanIk(Goal)["ok"])
            Ok, Message = Controller.send_ik(Target=Goal)
            Self.assertTrue(Ok, Message)
            Planned[Ahead] = (Controller.MotionRoute["Path"], Controller.MotionRoute["Reach"],
                              Controller.MotionRoute["Tight"], Controller.MotionRoute["Arrive"])
        Self.assertEqual(Planned[True], Planned[False])

    def TestArmWithinTwoStepsStillUsesThePrePlan(Self):
        Controller, Bus = Ready()
        Goal = Nudge(Controller)
        Self.assertTrue(Controller.PrePlanIk(Goal)["ok"])
        Move(Controller, Bus, "elbow_flex", 2)
        Ok, Message, Count = Self.SendCountingPlans(Controller, Target=Goal)
        Self.assertTrue(Ok, Message)
        Self.assertEqual(Count, 0)

    def TestSendWhilePrePlanStillPlansWaitsForIt(Self):
        Controller, _ = Ready()
        Goal = Nudge(Controller)
        Real = Controller.PlanIkRoute
        Started = Threading.Event()

        def Slow(*Arguments, **Options):
            Started.set()
            Time.sleep(0.3)
            return Real(*Arguments, **Options)
        with Patch.object(Controller, "PlanIkRoute", side_effect=Slow) as Planned:
            Results = []
            Worker = Threading.Thread(target=lambda: Results.append(Controller.PrePlanIk(Goal)))
            Worker.start()
            Self.assertTrue(Started.wait(5))
            Ok, Message = Controller.send_ik(Target=Goal)
            Worker.join(10)
        Self.assertTrue(Ok, Message)
        Self.assertTrue(Results[0]["ok"], Results)
        Self.assertEqual(Planned.call_count, 1, "the send waits for the pre-plan under way instead of planning again")
        Self.assertIsNotNone(Controller.MotionRoute["PrePlanSeconds"])

    # ---- misses -----------------------------------------------------------------------------------------------

    def TestEveryKeyChangePlansAgain(Self):
        def Target(Controller, Bus, Goal):
            Goal["x"] += 0.01

        def Pitch(Controller, Bus, Goal):
            Goal["wrist_pitch"] += 0.5

        def Speed(Controller, Bus, Goal):
            Controller.SetMotionSpeed(Controller.MotionSpeedPercent + 20)

        def Epoch(Controller, Bus, Goal):
            Controller.MotionEpoch += 1  # a Stop, Hold, Coast or any motion

        def Configuration(Controller, Bus, Goal):
            Controller.home_preset = {**Controller.home_preset, "wrist_roll": Controller.home_preset["wrist_roll"] + 1}

        def Elbow(Controller, Bus, Goal):
            Controller.toggle_elbow()

        def Preview(Controller, Bus, Goal):
            Controller._last_preview = {"configuration": Controller.ConfigurationKey(), "elbow": Controller.elbow_mode,
                                        "target_cm": {Axis: Goal[Axis] for Axis in ("x", "y", "z")},
                                        "wrist_pitch": Goal["wrist_pitch"], "angles": Controller._current_ik_angles(),
                                        "reachable": True, "effective_pitch": Goal["wrist_pitch"], "solved_elbow": "up"}

        def Moved(Controller, Bus, Goal):
            Move(Controller, Bus, "shoulder_lift", 3)

        def Bus_(Controller, Bus, Goal):
            Controller.PrePlans[-1]["Bus"] = object()  # planned on a bus since closed and reopened

        def SceneNamed(Controller, Bus, Goal):
            Goal["_scene"] = SceneSnapshot()["id"]

        def Gripper(Controller, Bus, Goal):
            Goal["_gripper"] = Controller.servos["gripper"].present_raw + 300

        Changes = {"target": Target, "wrist pitch": Pitch, "throttle": Speed, "motion epoch": Epoch,
                   "configuration": Configuration, "elbow": Elbow, "warm start": Preview, "start pose": Moved,
                   "bus": Bus_, "scene": SceneNamed, "gripper": Gripper}
        for Name, Change in Changes.items():
            with Self.subTest(Change=Name), Patch.object(Bridge.calibration, "camera_model", return_value=MODEL):
                Controller, Bus = Ready()
                Goal = Nudge(Controller)
                Self.assertTrue(Controller.PrePlanIk(dict(Goal))["ok"])
                Change(Controller, Bus, Goal)
                Scene_, GripperRaw = Goal.pop("_scene", None), Goal.pop("_gripper", None)
                _, Message, Count = Self.SendCountingPlans(Controller, Target=Goal, SceneId=Scene_, GripperRaw=GripperRaw)
                Self.assertEqual(Count, 1, f"{Name}: {Message}")
                if Controller.MotionRoute is not None:
                    Self.assertIsNone(Controller.MotionRoute.get("PrePlanSeconds"))

    def TestPlannerVersionChangePlansAgain(Self):
        Controller, _ = Ready()
        Goal = Nudge(Controller)
        Self.assertTrue(Controller.PrePlanIk(Goal)["ok"])
        with Patch.object(Bridge.Collision, "PlannerVersion", Collision.PlannerVersion + "-next"):
            Ok, Message, Count = Self.SendCountingPlans(Controller, Target=Goal)
        Self.assertTrue(Ok, Message)
        Self.assertEqual(Count, 1)

    def TestOnlyTheLatestPrePlansAreKept(Self):
        Controller, _ = Ready()
        Goals = [Nudge(Controller, Pan=Pan) for Pan in (1.0, 1.5, 2.0)]
        for Goal in Goals:
            Self.assertTrue(Controller.PrePlanIk(Goal)["ok"])
        Self.assertEqual(len(Controller.PrePlans), Bridge.PREPLAN_KEEP)
        _, _, Count = Self.SendCountingPlans(Controller, Target=Goals[0])
        Self.assertEqual(Count, 1, "the oldest pre-plan was dropped")

    # ---- stale pre-plans are cancelled ------------------------------------------------------------------------

    def StartBlockedPrePlan(Self, Controller, Goal):
        """A pre-plan for Goal that plans until its planning is cancelled (as the planner stops: PlanningCancelled)."""
        Real, Started = Controller.PlanIkRoute, Threading.Event()

        def UntilCancelled(Snapshot, Requested, *Arguments, **Options):
            if abs(Requested["x"] - Goal["x"]) > 1e-9:
                return Real(Snapshot, Requested, *Arguments, **Options)
            Started.set()
            Deadline = Time.monotonic() + 10
            while Time.monotonic() < Deadline:
                if Snapshot.PlanningCancel():
                    raise Collision.PlanningCancelled("Route planning stopped")
                Time.sleep(0.01)
            raise AssertionError("never cancelled")
        Guard = Patch.object(Controller, "PlanIkRoute", side_effect=UntilCancelled)
        Guard.start()
        Self.addCleanup(Guard.stop)
        Results = []
        Worker = Threading.Thread(target=lambda: Results.append(Controller.PrePlanIk(Goal)))
        Worker.start()
        Self.assertTrue(Started.wait(5))
        return Worker, Results

    def TestNewerTargetCancelsAPrePlanStillPlanning(Self):
        Controller, _ = Ready()
        Old, New = Nudge(Controller, Pan=1.0), Nudge(Controller, Pan=2.0)
        Worker, Results = Self.StartBlockedPrePlan(Controller, Old)
        Self.assertTrue(Controller.PrePlanIk(New)["ok"])
        Worker.join(5)
        Self.assertFalse(Results[0]["ok"])
        Self.assertIn("stopped", Results[0]["error"])
        Ok, Message = Controller.send_ik(Target=New)
        Self.assertTrue(Ok, Message)
        Self.assertIsNotNone(Controller.MotionRoute["PrePlanSeconds"])

    def TestSendElsewhereCancelsAPrePlanStillPlanning(Self):
        Controller, _ = Ready()
        Old, New = Nudge(Controller, Pan=1.0), Nudge(Controller, Pan=2.0)
        Worker, Results = Self.StartBlockedPrePlan(Controller, Old)
        Ok, Message = Controller.send_ik(Target=New)
        Worker.join(5)
        Self.assertTrue(Ok, Message)
        Self.assertFalse(Results[0]["ok"])
        Self.assertIsNone(Controller.MotionRoute.get("PrePlanSeconds"))

    def TestStopCancelsAPrePlanStillPlanning(Self):
        Controller, _ = Ready()
        Goal = Nudge(Controller)
        Worker, Results = Self.StartBlockedPrePlan(Controller, Goal)
        Entry = Controller.PrePlans[-1]
        Controller.StopMotion()
        Worker.join(5)
        Self.assertFalse(Results[0]["ok"])
        # The cancelled pre-plan is never used.
        Self.assertIsNotNone(Entry["Error"])
        Self.assertIsNone(Controller.FindPrePlan(Entry["Key"]))

    def TestNoPrePlanWhileAnythingMovesOrOwnsTheArm(Self):
        Controller, Bus = Ready()
        Goal = Nudge(Controller)
        Self.assertTrue(Controller.send_ik(Target=Goal)[0])
        Self.assertIn("moving", Controller.PrePlanIk(Nudge(Controller, Pan=2.0))["skipped"])
        for Name, Set in {"hand guiding": lambda C: setattr(C, "HandGuide", object()),
                          "calibration": lambda C: setattr(C, "CalibrationActive", True),
                          "torque off": lambda C: setattr(C, "torque_enabled", False),
                          "fault": lambda C: setattr(C, "MotionFault", "test fault")}.items():
            with Self.subTest(Owner=Name):
                Controller, Bus = Ready()
                Set(Controller)
                Result = Controller.PrePlanIk(Nudge(Controller))
                Self.assertFalse(Result["ok"])
                Self.assertIn("skipped", Result)
                Self.assertEqual(Controller.PrePlans, [])
                Self.assertEqual(Bus.writes, [])
                if Name == "hand guiding":
                    Controller.HandGuide = None

    # ---- a pre-planned route passes every check a fresh one does ----------------------------------------------

    def TestPrePlannedRouteRunsEveryDispatchCheck(Self):
        Controller, _ = Ready()
        Goal = Nudge(Controller)
        Self.assertTrue(Controller.PrePlanIk(Goal)["ok"])
        Entry = Controller.PrePlans[-1]
        Spies = {Name: Patch.object(Controller, Name, wraps=getattr(Controller, Name))
                 for Name in ("MotionPreflight", "MovedDuringPlanning", "SceneDispatchRefusal", "MotionStartGate",
                              "ConfigurationKey")}
        Mocks = {Name: Spy.start() for Name, Spy in Spies.items()}
        for Spy in Spies.values():
            Self.addCleanup(Spy.stop)
        with Patch.object(Bridge, "QueuedCommandStale", wraps=Bridge.QueuedCommandStale) as Stale:
            Ok, Message = Controller.send_ik(Target=Goal)
        Self.assertTrue(Ok, Message)
        Self.assertEqual(Mocks["MotionPreflight"].call_count, 2, "before the lookup and again at dispatch")
        Mocks["MovedDuringPlanning"].assert_called_once_with(Entry["StartRaw"], Entry["FullAllowance"])
        Mocks["SceneDispatchRefusal"].assert_called_once_with(Entry["Snapshot"], Entry["StartRaw"], Entry["Path"])
        Self.assertEqual(Mocks["MotionStartGate"].call_count, 1)
        Self.assertGreaterEqual(Mocks["ConfigurationKey"].call_count, 2)
        Self.assertEqual(Stale.call_count, 1)

    def TestPrePlannedSendRefusedWhereAFreshOneIs(Self):
        def Fault(Controller, Bus):
            Controller.MotionFault = "Test fault"

        def Coast(Controller, Bus):
            Controller.torque_enabled = False

        def HandGuide(Controller, Bus):
            Controller.HandGuide = object()
        for Name, Change, Expect in (("fault", Fault, "Test fault"), ("coast", Coast, "enable Hold"),
                                     ("hand guiding", HandGuide, "Hand guiding")):
            with Self.subTest(Change=Name):
                Controller, Bus = Ready()
                Goal = Nudge(Controller)
                Self.assertTrue(Controller.PrePlanIk(Goal)["ok"])
                Change(Controller, Bus)
                Ok, Message = Controller.send_ik(Target=Goal)
                Self.assertFalse(Ok)
                Self.assertIn(Expect, Message)
                Self.assertIsNone(Controller.MotionRoute)
                Controller.HandGuide = None

    def TestArmMovingAfterTheLookupIsRefused(Self):
        Controller, Bus = Ready()
        Goal = Nudge(Controller)
        Self.assertTrue(Controller.PrePlanIk(Goal)["ok"])
        Calls = []

        def Drift():
            Calls.append(1)
            if len(Calls) == 2:  # off the lock, between the lookup and the dispatch
                Move(Controller, Bus, "elbow_flex", 3)
        with Patch.object(Controller, "WaitForCameraOpen", side_effect=Drift):
            Ok, Message, Count = Self.SendCountingPlans(Controller, Target=Goal)
        Self.assertEqual(Count, 0)
        Self.assertFalse(Ok)
        Self.assertIn("Arm moved during planning", Message)
        Self.assertIsNone(Controller.MotionRoute)

    def TestConfigurationChangeAfterTheLookupIsRefused(Self):
        Controller, Bus = Ready()
        Goal = Nudge(Controller)
        Self.assertTrue(Controller.PrePlanIk(Goal)["ok"])
        Calls = []

        def Change():
            Calls.append(1)
            if len(Calls) == 2:
                Controller.home_preset = {**Controller.home_preset, "wrist_roll": Controller.home_preset["wrist_roll"] + 1}
        with Patch.object(Controller, "WaitForCameraOpen", side_effect=Change):
            Ok, Message = Controller.send_ik(Target=Goal)
        Self.assertFalse(Ok)
        Self.assertIn("configuration changed", Message)

    def TestStopPressedAfterTheSendIsRefused(Self):
        Controller, _ = Ready()
        Goal = Nudge(Controller)
        Self.assertTrue(Controller.PrePlanIk(Goal)["ok"])
        Bridge._CommandContext.Generation = Bridge.PreemptGeneration() - 1
        try:
            Ok, Message = Controller.send_ik(Target=Goal)
        finally:
            Bridge._CommandContext.Generation = None
        Self.assertFalse(Ok)
        Self.assertIn("Stop, Hold or Coast was pressed", Message)

    def TestPrePlannedSceneRouteChecksTheSceneAtDispatch(Self):
        with Patch.object(Bridge.calibration, "camera_model", return_value=MODEL):
            # A scene that would expire mid-route: the route runs without it, as a freshly planned one does.
            Controller, _ = Ready()
            Measured = SceneSnapshot()
            Goal = Nudge(Controller)
            Self.assertTrue(Controller.PrePlanIk(Goal, SceneId=Measured["id"], SceneRequired=True)["ok"])
            with Patch.object(Bridge.SceneSafety, "RemainingSeconds", return_value=1.0):
                Ok, Message, Count = Self.SendCountingPlans(Controller, Target=Goal, SceneId=Measured["id"], SceneRequired=True)
            Self.assertTrue(Ok, Message)
            Self.assertEqual(Count, 0)
            Self.assertIn("Routed without the camera's measured obstacles", Message)
            Self.assertIsNone(Controller.ActiveScene)
            # A scene replaced since the pre-plan: planned again, and the bind refuses it as it always did.
            Controller, _ = Ready()
            Measured = SceneSnapshot()
            Goal = Nudge(Controller)
            Self.assertTrue(Controller.PrePlanIk(Goal, SceneId=Measured["id"], SceneRequired=True)["ok"])
            Scene.Invalidate()
            Ok, Message, Count = Self.SendCountingPlans(Controller, Target=Goal, SceneId=Measured["id"], SceneRequired=True)
            Self.assertEqual(Count, 1)
            Self.assertFalse(Ok)
            Self.assertIsNone(Controller.MotionRoute)
            # Still current: the pre-planned route is certified against it and adopts it.
            Controller, _ = Ready()
            Measured = SceneSnapshot()
            Goal = Nudge(Controller)
            Self.assertTrue(Controller.PrePlanIk(Goal, SceneId=Measured["id"], SceneRequired=True)["ok"])
            Ok, Message, Count = Self.SendCountingPlans(Controller, Target=Goal, SceneId=Measured["id"], SceneRequired=True)
            Self.assertTrue(Ok, Message)
            Self.assertEqual(Count, 0)
            Self.assertEqual(Controller.ActiveScene["id"], Measured["id"])

    def TestCalibrationMotionNeverUsesAPrePlan(Self):
        Controller, _ = Ready()
        with Patch.object(Controller, "FindPrePlan", side_effect=AssertionError("looked up")):
            Controller.CalibrationPlans["test"] = {"angles": Controller._current_ik_angles(),
                                                   "configuration": Controller.ConfigurationKey()}
            Controller.send_ik(slow=True, PlanId="test")

    # ---- the page's side --------------------------------------------------------------------------------------

    def TestEndpointAndStateVersion(Self):
        Fake = MagicMock()
        Fake.PrePlanIk.return_value = {"ok": True, "ready": True, "cached": False, "plan_s": 0.1, "stages": 1}
        with Patch.object(Bridge, "controller", Fake):
            Client = LocalClient()
            Reply = Client.post("/ik/preplan", json={"type": "send_ik", "target": {"x": 1, "y": 2, "z": 3, "wrist_pitch": 4},
                                                     "gripper_raw": 1900, "scene_id": "s", "scene_required": True,
                                                     "scene_carry": False}).json()
            Self.assertTrue(Reply["ok"])
            Fake.PrePlanIk.assert_called_once_with({"x": 1, "y": 2, "z": 3, "wrist_pitch": 4}, 1900, "s", True, False)
            Self.assertFalse(Client.post("/ik/preplan", json={"x": 1}).json()["ok"])
        Controller, _ = Ready()
        Self.assertEqual(Controller.state_snapshot()["route_preplan_version"], Bridge.RoutePrePlanVersion)
        Self.assertFalse(Controller.PrePlanIk({"x": "a"})["ok"])
        Self.assertFalse(Controller.PrePlanIk({"x": 1, "y": 2, "z": float("nan")})["ok"])


def HomeRaw(Controller):
    return {Name: Controller._clamp_raw(Controller.servos[Name], Controller.home_preset[Name]) for Name in Bridge.MOTOR_NAMES}


def NearHome(JawsOpen=0):
    """An arm holding a little off Home (every arm joint has a short way to go), its jaws JawsOpen steps wider than
    Home's: Home's route from there plans in milliseconds."""
    Controller, Bus = MakeController()
    Home = HomeRaw(Controller)
    Raw = {**{Name: Home[Name] - Off for Name, Off in (("shoulder_pan", 176), ("shoulder_lift", 192), ("elbow_flex", 187),
                                                         ("wrist_flex", 155))},
           "wrist_roll": Home["wrist_roll"], "gripper": Home["gripper"] + JawsOpen}
    PlaceRaw(Controller, Bus, Raw)
    return Controller, Bus


class HomePrePlanTests(Unittest.TestCase):
    """Home's route planned ahead while the arm holds still (PrePlanHome, POST /home/preplan): the press starts it at
    once when nothing changed, plans as it always did when anything did, and skips no check either way."""

    def HomeCountingPlans(Self, Controller):
        """go_home, and how many times a Home route was planned meanwhile (on any snapshot)."""
        with Patch.object(Bridge.BridgeController, "PlanHomeRoute", autospec=True,
                          side_effect=Bridge.BridgeController.PlanHomeRoute) as Planned:
            Ok, Message = Controller.go_home()
        return Ok, Message, Planned.call_count

    # ---- hits -------------------------------------------------------------------------------------------------

    def TestPrePlannedHomeStartsThatRouteWithoutPlanning(Self):
        Controller, Bus = NearHome()
        Before = (dict(Controller.home_preset), Controller.MotionEpoch, Controller.status,
                  {Name: Servo.target_raw for Name, Servo in Controller.servos.items()})
        Planned = Controller.PrePlanHome()
        Self.assertTrue(Planned["ok"], Planned)
        Self.assertTrue(Planned["ready"])
        Self.assertFalse(Planned["cached"])
        Self.assertGreaterEqual(Planned["stages"], 1)
        # Planning ahead moves nothing, writes nothing and changes nothing but the pre-plans.
        Self.assertEqual(Bus.writes, [])
        Self.assertIsNone(Controller.MotionRoute)
        Self.assertEqual((dict(Controller.home_preset), Controller.MotionEpoch, Controller.status,
                          {Name: Servo.target_raw for Name, Servo in Controller.servos.items()}), Before)
        Entry = Controller.PrePlans[-1]
        Self.assertTrue(Entry["Home"])
        # Asked again (the page asks every couple of seconds), it is already there: nothing is planned again.
        with Patch.object(Bridge.BridgeController, "PlanHomeRoute", autospec=True) as Again:
            Self.assertTrue(Controller.PrePlanHome()["cached"])
        Self.assertEqual(Again.call_count, 0)
        Ok, Message, Count = Self.HomeCountingPlans(Controller)
        Self.assertTrue(Ok, Message)
        Self.assertEqual(Count, 0, "a matching pre-plan must not be planned again")
        Self.assertEqual(Controller.MotionRoute["Path"], list(Entry["Path"]))
        Self.assertEqual(Controller.MotionRoute["Path"][-1], HomeRaw(Controller))
        Self.assertEqual(Controller.MotionRoute["PrePlanSeconds"], Entry["PlanSeconds"])
        Self.assertEqual(Controller.PrePlans, [], "a started route makes every pre-plan stale")

    def TestPrePlannedHomeIsTheRouteAPressWouldPlan(Self):
        for Jaws in (0, 500):  # the jaws at Home's value, and open (Home closes them on its own last stage)
            Planned = {}
            for Ahead in (False, True):
                Controller, _ = NearHome(Jaws)
                if Ahead:
                    Self.assertTrue(Controller.PrePlanHome()["ok"])
                Ok, Message, Count = Self.HomeCountingPlans(Controller)
                Self.assertTrue(Ok, Message)
                Self.assertEqual(Count, 0 if Ahead else 1)
                Route = Controller.MotionRoute
                Planned[Ahead] = (Route["Path"], Route["Reach"], Route["Tight"], Route["Arrive"], Route["Start"], Route["Note"])
            Self.assertEqual(Planned[True], Planned[False], Jaws)
            if Jaws:
                Path = Planned[True][0]
                Self.assertEqual({Name: Path[-2][Name] for Name in Path[-2] if Name != "gripper"},
                                 {Name: Path[-1][Name] for Name in Path[-1] if Name != "gripper"}, "the close is its own stage")

    def TestAPrePlannedHomeRunsToHomeAndClosesTheJaws(Self):
        Controller, Bus = NearHome(500)
        Self.assertTrue(Controller.PrePlanHome()["ok"])
        Ok, Message, Count = Self.HomeCountingPlans(Controller)
        Self.assertTrue(Ok, Message)
        Self.assertEqual(Count, 0)
        Timings = []
        Controller.TimingSink = Timings.append
        Execute(Self, Controller, Bus)
        Home = HomeRaw(Controller)
        for Name, Servo in Controller.servos.items():
            Self.assertLessEqual(abs(Servo.present_raw - Home[Name]), Controller._slider_goal_tolerance_raw(Name), Name)
        Self.assertEqual(Controller.status, "Basket-safe motion complete")
        # route_timing.jsonl says the route was planned ahead, as a pre-planned send_ik's does.
        Record = [Each for Each in Timings if Each.get("kind") == "route_timing"][-1]
        Self.assertIsNotNone(Record["preplan_s"])
        Self.assertLess(Record["plan_s"], 1.0)

    def TestArmWithinTwoStepsStillUsesThePrePlan(Self):
        Controller, Bus = NearHome()
        Self.assertTrue(Controller.PrePlanHome()["ok"])
        Move(Controller, Bus, "elbow_flex", 2)
        Ok, Message, Count = Self.HomeCountingPlans(Controller)
        Self.assertTrue(Ok, Message)
        Self.assertEqual(Count, 0)

    def TestAPressWhileThePrePlanStillPlansWaitsForIt(Self):
        Controller, _ = NearHome()
        Real, Started = Bridge.BridgeController.PlanHomeRoute, Threading.Event()

        def Slow(Snapshot, Targets, Gripper):
            Started.set()
            Time.sleep(0.3)
            return Real(Snapshot, Targets, Gripper)
        with Patch.object(Bridge.BridgeController, "PlanHomeRoute", autospec=True, side_effect=Slow) as Planned:
            Results = []
            Worker = Threading.Thread(target=lambda: Results.append(Controller.PrePlanHome()))
            Worker.start()
            Self.assertTrue(Started.wait(5))
            Ok, Message = Controller.go_home()
            Worker.join(10)
        Self.assertTrue(Ok, Message)
        Self.assertTrue(Results[0]["ok"], Results)
        Self.assertEqual(Planned.call_count, 1, "the press waits for the pre-plan under way instead of planning again")
        Self.assertIsNotNone(Controller.MotionRoute["PrePlanSeconds"])

    # ---- misses: anything changed, and Home plans as it always did ---------------------------------------------

    def TestEveryChangePlansAgain(Self):
        def Speed(Controller, Bus):
            Controller.SetMotionSpeed(Controller.MotionSpeedPercent + 20)

        def Epoch(Controller, Bus):
            Controller.MotionEpoch += 1  # a Stop, Hold, Coast or any motion

        def Stop(Controller, Bus):
            Controller.StopMotion()

        def Limits(Controller, Bus):
            Servo = Controller.servos["wrist_roll"]
            Servo.range_max = (Servo.range_max + 5) % 4096

        def Moved(Controller, Bus):
            Move(Controller, Bus, "shoulder_lift", 3)

        def Bus_(Controller, Bus):
            Controller.PrePlans[-1]["Bus"] = object()  # planned on a bus since closed and reopened

        def Jaws(Controller, Bus):
            Move(Controller, Bus, "gripper", 300)  # Home now has the jaws to close: another route

        def Grasp(Controller, Bus):
            Controller.servos["gripper"].GraspHold = True  # holding an object now: Home leaves the jaws

        def Carried(Controller, Bus):
            Controller.SceneCarried = {"id": "object"}

        Changes = {"throttle": Speed, "motion epoch": Epoch, "stop": Stop, "joint limits": Limits, "start pose": Moved,
                   "bus": Bus_, "gripper": Jaws, "grasp": Grasp, "carried object": Carried}
        for Name, Change in Changes.items():
            with Self.subTest(Change=Name):
                Controller, Bus = NearHome()
                Self.assertTrue(Controller.PrePlanHome()["ok"])
                Change(Controller, Bus)
                Ok, Message, Count = Self.HomeCountingPlans(Controller)
                Self.assertEqual(Count, 1, f"{Name}: {Message}")
                Self.assertTrue(Ok, Message)
                Self.assertIsNone(Controller.MotionRoute.get("PrePlanSeconds"))

    def TestHomeSavedAgainPlansAgainToTheNewHome(Self):
        # Home on disk changed after the pre-plan (Set Home on another page, a restored file): the press reads it, as it
        # always did, and plans to it.
        Controller, _ = NearHome()
        Self.assertTrue(Controller.PrePlanHome()["ok"])
        Saved = {**Controller.home_preset, "wrist_roll": Controller.home_preset["wrist_roll"] + 40}
        with Patch.object(Controller, "_load_home", return_value=Saved):
            Ok, Message, Count = Self.HomeCountingPlans(Controller)
            Self.assertTrue(Ok, Message)
            Self.assertEqual(Count, 1)
            Self.assertEqual(Controller.MotionRoute["Path"][-1]["wrist_roll"], Saved["wrist_roll"])
            Self.assertIsNone(Controller.MotionRoute.get("PrePlanSeconds"))
        # And a pre-plan reads the disk the same way, without adopting it.
        Controller, _ = NearHome()
        Kept = dict(Controller.home_preset)
        with Patch.object(Controller, "_load_home", return_value=Saved):
            Self.assertTrue(Controller.PrePlanHome()["ok"])
            Self.assertEqual(Controller.home_preset, Kept)
            Self.assertEqual(Controller.PrePlans[-1]["Path"][-1]["wrist_roll"], Saved["wrist_roll"])
            # The press adopts it (a new configuration), so it plans for itself: to the same Home.
            Ok, Message, Count = Self.HomeCountingPlans(Controller)
        Self.assertTrue(Ok, Message)
        Self.assertEqual(Count, 1)
        Self.assertEqual(Controller.MotionRoute["Path"][-1]["wrist_roll"], Saved["wrist_roll"])

    def TestPlannerVersionChangePlansAgain(Self):
        Controller, _ = NearHome()
        Self.assertTrue(Controller.PrePlanHome()["ok"])
        with Patch.object(Bridge.Collision, "PlannerVersion", Collision.PlannerVersion + "-next"):
            Ok, Message, Count = Self.HomeCountingPlans(Controller)
        Self.assertTrue(Ok, Message)
        Self.assertEqual(Count, 1)

    def TestOtherMovesNeverUseHomesPrePlan(Self):
        Controller, _ = NearHome()
        Self.assertTrue(Controller.PrePlanHome()["ok"])
        Entry = Controller.PrePlans[-1]
        Ok, Message = Controller.move_servo("wrist_roll", Controller.servos["wrist_roll"].present_raw + 60)
        Self.assertTrue(Ok, Message)
        Self.assertIsNot(Controller.MotionRoute["Path"], Entry["Path"])
        Self.assertIsNone(Controller.MotionRoute.get("PrePlanSeconds"))
        Self.assertNotEqual(Controller.MotionRoute["Path"][-1], HomeRaw(Controller))

    # ---- beside the manual target's pre-plans ------------------------------------------------------------------

    def TestHomesPrePlanStaysBesideTheTargetsPrePlans(Self):
        Controller, _ = Ready()
        Self.assertTrue(Controller.PrePlanHome()["ok"])
        Goals = [Nudge(Controller, Pan=Pan) for Pan in (1.0, 1.5, 2.0)]
        for Goal in Goals:
            Self.assertTrue(Controller.PrePlanIk(Goal)["ok"])
        Self.assertEqual(len([Each for Each in Controller.PrePlans if not Each.get("Home")]), Bridge.PREPLAN_KEEP)
        Self.assertEqual(len([Each for Each in Controller.PrePlans if Each.get("Home")]), 1)
        # A second Home pre-plan (the arm unchanged) is the one kept; the targets' stay too.
        Self.assertTrue(Controller.PrePlanHome()["cached"])
        Self.assertTrue(Controller.PrePlanIk(Goals[-1])["cached"])
        Ok, Message, Count = Self.HomeCountingPlans(Controller)
        Self.assertTrue(Ok, Message)
        Self.assertEqual(Count, 0)

    def StartBlockedHomePrePlan(Self, Controller):
        """A Home pre-plan that plans until its planning is cancelled (as the planner stops: PlanningCancelled)."""
        Started = Threading.Event()

        def UntilCancelled(Snapshot, Targets, Gripper):
            Started.set()
            Deadline = Time.monotonic() + 10
            while Time.monotonic() < Deadline:
                if Snapshot.PlanningCancel():
                    raise Collision.PlanningCancelled("Route planning stopped")
                Time.sleep(0.01)
            raise AssertionError("never cancelled")
        Guard = Patch.object(Bridge.BridgeController, "PlanHomeRoute", autospec=True, side_effect=UntilCancelled)
        Guard.start()
        Self.addCleanup(Guard.stop)
        Results = []
        Worker = Threading.Thread(target=lambda: Results.append(Controller.PrePlanHome()))
        Worker.start()
        Self.assertTrue(Started.wait(5))
        return Worker, Results, Guard

    def TestATargetsPrePlanDoesNotCancelHomesStillPlanningNorHomesTheTargets(Self):
        Controller, _ = Ready()
        Worker, Results, Guard = Self.StartBlockedHomePrePlan(Controller)
        Self.assertTrue(Controller.PrePlanIk(Nudge(Controller))["ok"])
        Self.assertTrue(Controller.PrePlanIk(Nudge(Controller, Pan=2.0))["ok"])
        Time.sleep(0.1)
        Self.assertTrue(Worker.is_alive(), "Home's pre-plan goes on planning")
        Controller.StopMotion()
        Worker.join(5)
        Guard.stop()
        Self.assertFalse(Results[0]["ok"])
        # The other way round: a Home pre-plan leaves a target's pre-plan still planning alone.
        Controller, _ = Ready()
        Goal = Nudge(Controller)
        Real, Started, Release = Controller.PlanIkRoute, Threading.Event(), Threading.Event()

        def Held(Snapshot, *Arguments, **Options):
            Started.set()
            Release.wait(10)
            if Snapshot.PlanningCancel():
                raise Collision.PlanningCancelled("Route planning stopped")
            return Real(Snapshot, *Arguments, **Options)
        with Patch.object(Controller, "PlanIkRoute", side_effect=Held):
            Answers = []
            Target = Threading.Thread(target=lambda: Answers.append(Controller.PrePlanIk(Goal)))
            Target.start()
            Self.assertTrue(Started.wait(5))
            Self.assertTrue(Controller.PrePlanHome()["ok"])
            Release.set()
            Target.join(10)
        Self.assertTrue(Answers[0]["ok"], Answers)

    # ---- stale pre-plans are cancelled -------------------------------------------------------------------------

    def TestStopCancelsAHomePrePlanStillPlanning(Self):
        Controller, _ = NearHome()
        Worker, Results, _ = Self.StartBlockedHomePrePlan(Controller)
        Entry = Controller.PrePlans[-1]
        Controller.StopMotion()
        Worker.join(5)
        Self.assertFalse(Results[0]["ok"])
        Self.assertIn("stopped", Results[0]["error"])
        # Stopped, not refused: it is not kept, and is never used.
        Self.assertIsNotNone(Entry["Error"])
        Self.assertNotIn(Entry, Controller.PrePlans)
        Self.assertIsNone(Controller.FindPrePlan(Entry["Key"], Failed=True))

    def TestAMoveThatPlansForItselfCancelsAHomePrePlanStillPlanning(Self):
        for Name in ("a joint move", "a tip move"):
            with Self.subTest(Move=Name):
                Controller, _ = Ready()
                Worker, Results, Guard = Self.StartBlockedHomePrePlan(Controller)
                Ok, Message = (Controller.move_servo("wrist_roll", Controller.servos["wrist_roll"].present_raw + 60)
                               if Name == "a joint move" else Controller.send_ik(Target=Nudge(Controller)))
                Worker.join(5)
                Guard.stop()
                Self.assertTrue(Ok, Message)
                Self.assertFalse(Results[0]["ok"])
                Self.assertEqual(Controller.PrePlans, [])

    def TestAHomePressElsewhereCancelsAPrePlanStillPlanning(Self):
        # The arm moved on (3 steps) while Home's route was being planned ahead: the press plans for itself from where
        # the arm is, and the stale planning stops.
        Controller, Bus = NearHome()
        Real = Bridge.BridgeController.PlanHomeRoute
        Started, Calls = Threading.Event(), []

        def FirstBlocks(Snapshot, Targets, Gripper):
            Calls.append(1)
            if len(Calls) > 1:
                return Real(Snapshot, Targets, Gripper)
            Started.set()
            Deadline = Time.monotonic() + 10
            while Time.monotonic() < Deadline:
                if Snapshot.PlanningCancel():
                    raise Collision.PlanningCancelled("Route planning stopped")
                Time.sleep(0.01)
            raise AssertionError("never cancelled")
        with Patch.object(Bridge.BridgeController, "PlanHomeRoute", autospec=True, side_effect=FirstBlocks):
            Results = []
            Worker = Threading.Thread(target=lambda: Results.append(Controller.PrePlanHome()))
            Worker.start()
            Self.assertTrue(Started.wait(5))
            Move(Controller, Bus, "shoulder_lift", 3)
            Ok, Message = Controller.go_home()
            Worker.join(5)
        Self.assertTrue(Ok, Message)
        Self.assertFalse(Results[0]["ok"])
        Self.assertEqual(len(Calls), 2)
        Self.assertIsNone(Controller.MotionRoute.get("PrePlanSeconds"))

    def TestNoHomePrePlanWhileAnythingMovesOrHomeWouldBeRefused(Self):
        Controller, Bus = NearHome()
        Self.assertTrue(Controller.go_home()[0])
        Self.assertIn("moving", Controller.PrePlanHome()["skipped"])
        Owners = {"hand guiding": lambda C: setattr(C, "HandGuide", object()),
                  "calibration": lambda C: setattr(C, "CalibrationActive", True),
                  "torque off": lambda C: setattr(C, "torque_enabled", False),
                  "not connected": lambda C: setattr(C, "bus", None),
                  "fault": lambda C: setattr(C, "MotionFault", "test fault"),
                  "a motion starting": lambda C: C.MotionsStarting.add(object()),
                  "a held route": lambda C: setattr(C, "RouteResume", {"Epoch": C.MotionEpoch}),
                  "a trip to acknowledge": lambda C: C.RequireTripAcknowledgement("wrist_roll", "stall", "test"),
                  "a restart check": lambda C: C.StatusRestartChecks.update(wrist_roll={}),
                  "warm-up": lambda C: setattr(C, "WarmUp", lambda: "the route check workers"),
                  "no feedback": lambda C: setattr(C.servos["wrist_roll"], "FeedbackOk", False)}
        for Name, Set in Owners.items():
            with Self.subTest(Owner=Name):
                Controller, Bus = NearHome()
                Set(Controller)
                with Patch.object(Bridge.BridgeController, "PlanHomeRoute", autospec=True) as Planned:
                    Result = Controller.PrePlanHome()
                Self.assertFalse(Result["ok"])
                Self.assertIn("skipped", Result, Result)
                Self.assertEqual(Planned.call_count, 0)
                Self.assertEqual(Controller.PrePlans, [])
                Self.assertEqual(Bus.writes, [])
                Controller.HandGuide = None

    def TestAHomeRouteThatCannotBePlannedIsNotPlannedAgainAndAgain(Self):
        Controller, _ = NearHome()
        with Patch.object(Bridge.BridgeController, "PlanHomeRoute", autospec=True,
                          side_effect=ValueError("Blocked: no route Home. No motion sent.")) as Planned:
            First = Controller.PrePlanHome()
            Second = Controller.PrePlanHome()
            Self.assertEqual((First["ok"], Second["ok"]), (False, False))
            Self.assertIn("no route Home", First["error"])
            Self.assertEqual((Second.get("cached"), Second["error"]), (True, First["error"]))
            Self.assertEqual(Planned.call_count, 1, "the page asks every couple of seconds: one failure, one plan")
            # Half a minute on it is tried once more (what refused it may have passed), then kept again.
            Controller.PrePlans[-1]["FailedAt"] -= Bridge.HOME_PREPLAN_RETRY_S
            Third = Controller.PrePlanHome()
            Self.assertEqual((Third["ok"], Third.get("cached"), Planned.call_count), (False, None, 2))
            Self.assertTrue(Controller.PrePlanHome()["cached"])
            Self.assertEqual(Planned.call_count, 2)
            # The press never takes a failed pre-plan for a route: it plans for itself and says why not.
            Ok, Message = Controller.go_home()
            Self.assertFalse(Ok)
            Self.assertIn("no route Home", Message)
            Self.assertEqual(Planned.call_count, 3)
        Self.assertIsNone(Controller.MotionRoute)

    # ---- a pre-planned Home passes every check a fresh one does ------------------------------------------------

    def TestPrePlannedHomeRunsEveryDispatchCheck(Self):
        Controller, _ = NearHome(500)
        Self.assertTrue(Controller.PrePlanHome()["ok"])
        Entry = Controller.PrePlans[-1]
        Names = ("MotionPreflight", "MovingRefusal", "HoldIfNearlyThere", "HomeGripperPlan", "MovedDuringPlanning",
                 "PeerPlanRefusal", "SceneDispatchRefusal", "MotionStartGate", "ConfigurationKey", "SetGripStrength",
                 "AdoptScene", "_load_home")
        Spies = {Name: Patch.object(Controller, Name, wraps=getattr(Controller, Name)) for Name in Names}
        Mocks = {Name: Spy.start() for Name, Spy in Spies.items()}
        for Spy in Spies.values():
            Self.addCleanup(Spy.stop)
        with Patch.object(Bridge, "QueuedCommandStale", wraps=Bridge.QueuedCommandStale) as Stale, \
                Patch.object(type(Entry["Snapshot"]), "PeerRouteClash", autospec=True,
                             side_effect=type(Entry["Snapshot"]).PeerRouteClash) as Clash:
            Ok, Message = Controller.go_home()
        Self.assertTrue(Ok, Message)
        Self.assertIsNotNone(Controller.MotionRoute["PrePlanSeconds"])
        Self.assertEqual(Mocks["_load_home"].call_count, 1, "the saved Home is read again at the press")
        Self.assertEqual(Mocks["MovingRefusal"].call_count, 1)
        Self.assertEqual(Mocks["MotionPreflight"].call_count, 2, "before the lookup and again at dispatch")
        Self.assertEqual(Mocks["HoldIfNearlyThere"].call_count, 1)
        Self.assertEqual(Mocks["HomeGripperPlan"].call_count, 1, "the gripper's part is decided at the press")
        Mocks["MovedDuringPlanning"].assert_called_once_with(Entry["StartRaw"], Entry["FullAllowance"])
        Mocks["PeerPlanRefusal"].assert_called_once_with(Entry["Snapshot"], Entry["Path"])
        Mocks["SceneDispatchRefusal"].assert_called_once_with(Entry["Snapshot"], Entry["StartRaw"], Entry["Path"])
        Mocks["SetGripStrength"].assert_called_once_with(Entry["Path"], Entry["StartRaw"], None)
        Mocks["AdoptScene"].assert_called_once_with(Entry["Snapshot"])
        Self.assertEqual(Mocks["MotionStartGate"].call_count, 1)
        Self.assertGreaterEqual(Mocks["ConfigurationKey"].call_count, 2)
        Self.assertEqual(Stale.call_count, 1)
        Clash.assert_called_once_with(Entry["Snapshot"], Entry["Path"], Entry["StartRaw"])

    def TestPrePlannedHomeRefusedWhereAFreshOneIs(Self):
        def Fault(Controller, Bus):
            Controller.MotionFault = "Test fault"

        def HandGuide(Controller, Bus):
            Controller.HandGuide = object()

        def Calibration(Controller, Bus):
            Controller.CalibrationActive = True

        def Trip(Controller, Bus):
            Controller.RequireTripAcknowledgement("wrist_roll", "stall", "test")
        for Name, Change, Expect in (("fault", Fault, "Test fault"), ("hand guiding", HandGuide, "Hand guiding"),
                                     ("calibration", Calibration, "Stop calibration before Home"),
                                     ("trip", Trip, "Cannot move")):
            with Self.subTest(Change=Name):
                Controller, Bus = NearHome()
                Self.assertTrue(Controller.PrePlanHome()["ok"])
                Change(Controller, Bus)
                Ok, Message = Controller.go_home()
                Self.assertFalse(Ok)
                Self.assertIn(Expect, Message)
                Self.assertIsNone(Controller.MotionRoute)
                Controller.HandGuide = None

    def AfterTheLookup(Self, Controller, Change):
        """go_home with Change run off the lock, between the pre-plan's lookup and the dispatch."""
        Calls = []

        def Late():
            Calls.append(1)
            if len(Calls) == 2:
                Change()
        with Patch.object(Controller, "WaitForCameraOpen", side_effect=Late):
            return Self.HomeCountingPlans(Controller)

    def TestArmMovingAfterTheLookupIsRefused(Self):
        Controller, Bus = NearHome()
        Self.assertTrue(Controller.PrePlanHome()["ok"])
        Ok, Message, Count = Self.AfterTheLookup(Controller, lambda: Move(Controller, Bus, "elbow_flex", 3))
        Self.assertEqual(Count, 0)
        Self.assertFalse(Ok)
        Self.assertIn("Arm moved during planning", Message)
        Self.assertIsNone(Controller.MotionRoute)

    def TestConfigurationChangeAfterTheLookupIsRefused(Self):
        Controller, _ = NearHome()
        Self.assertTrue(Controller.PrePlanHome()["ok"])

        def Change():
            Controller.home_preset = {**Controller.home_preset, "wrist_roll": Controller.home_preset["wrist_roll"] + 1}
        Ok, Message, _ = Self.AfterTheLookup(Controller, Change)
        Self.assertFalse(Ok)
        Self.assertIn("arm state changed during route planning", Message)

    def TestAGripThatChangedAfterTheLookupIsRefused(Self):
        Controller, _ = NearHome()
        Self.assertTrue(Controller.PrePlanHome()["ok"])
        Ok, Message, _ = Self.AfterTheLookup(Controller, lambda: setattr(Controller.servos["gripper"], "GraspHold", True))
        Self.assertFalse(Ok)
        Self.assertIn("the gripper's grip changed during route planning", Message)
        Self.assertIsNone(Controller.MotionRoute)

    def TestStopPressedAfterTheHomeIsRefused(Self):
        Controller, _ = NearHome()
        Self.assertTrue(Controller.PrePlanHome()["ok"])
        Bridge._CommandContext.Generation = Bridge.PreemptGeneration() - 1
        try:
            Ok, Message = Controller.go_home()
        finally:
            Bridge._CommandContext.Generation = None
        Self.assertFalse(Ok)
        Self.assertIn("Stop, Hold or Coast was pressed", Message)

    def TestAHeldObjectIsStillKeptByAPrePlannedHome(Self):
        # The jaws hold an object (a grasp hold): planned ahead or not, Home leaves them and says so.
        Controller, _ = NearHome(400)
        Controller.servos["gripper"].GraspHold = True
        Self.assertTrue(Controller.PrePlanHome()["ok"])
        Jaws = Controller.servos["gripper"].present_raw
        Ok, Message, Count = Self.HomeCountingPlans(Controller)
        Self.assertTrue(Ok, Message)
        Self.assertEqual(Count, 0)
        Self.assertTrue(all(Point["gripper"] == Jaws for Point in Controller.MotionRoute["Path"]))
        Self.assertEqual(Controller.MotionRoute["Note"], Bridge.HOME_GRIPPER_HELD_NOTE)
        Self.assertIn(Bridge.HOME_GRIPPER_HELD_NOTE, Message)

    # ---- the page's side --------------------------------------------------------------------------------------

    def TestEndpointAndStateVersion(Self):
        Fake = MagicMock()
        Fake.ArmId = "right"
        Fake.PrePlanHome.return_value = {"ok": True, "ready": True, "cached": False, "plan_s": 0.1, "stages": 2}
        with Patch.object(Bridge, "controller", Fake), Patch.object(Bridge, "SecondArms", {}):
            Client = LocalClient()
            Self.assertTrue(Client.post("/home/preplan", json={}).json()["ok"])
            Self.assertTrue(Client.post("/home/preplan", json={"arm": "right"}).json()["ok"])
            Self.assertEqual(Fake.PrePlanHome.call_count, 2)
            Reply = Client.post("/home/preplan", json={"arm": "left"}).json()
            Self.assertFalse(Reply["ok"])
            Self.assertIn("no left arm", Reply["error"])
            Self.assertEqual(Fake.PrePlanHome.call_count, 2)
        Controller, _ = NearHome()
        Self.assertEqual(Controller.state_snapshot()["home_preplan_version"], Bridge.HomePrePlanVersion)
        # The whole way on a real controller: the page's POST plans it, and the Home that follows starts that route.
        with Patch.object(Bridge, "controller", Controller), Patch.object(Bridge, "SecondArms", {}):
            Reply = LocalClient().post("/home/preplan", json={}).json()
        Self.assertEqual((Reply["ok"], Reply["ready"], Reply["cached"]), (True, True, False), Reply)
        Ok, Message, Count = Self.HomeCountingPlans(Controller)
        Self.assertTrue(Ok, Message)
        Self.assertEqual(Count, 0)
        Self.assertEqual(Controller.MotionRoute["PrePlanSeconds"], Reply["plan_s"])


def load_tests(Loader, Tests, Pattern):
    Prefixed = Unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return Unittest.TestSuite([Prefixed.loadTestsFromTestCase(Each) for Each in (PrePlanTests, HomePrePlanTests)])


if __name__ == "__main__":
    Loader = Unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    Result = Unittest.TextTestRunner(verbosity=2).run(
        Unittest.TestSuite([Loader.loadTestsFromTestCase(Each) for Each in (PrePlanTests, HomePrePlanTests)]))
    raise SystemExit(not Result.wasSuccessful())
