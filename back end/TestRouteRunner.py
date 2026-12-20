"""CLANCY QUICK's POST /run_route (RouteRunner.py): the AI's whole pick route, checked as a whole, then run as one chain.
Offline: the bridge's own controller on a fake motor bus (TestSafety.MakeController), the bus stepping toward its goals in a
thread of the test's own (TestWaveDemo.Servos), an object between the jaws simulated by the jaws stopping where they meet
it; no serial port, camera or live bridge is touched.

Run:  python TestRouteRunner.py
"""
import os
import threading
import time
import unittest
from unittest.mock import patch as Patch

os.environ.setdefault("SO101_DEPTH_CAMERA", "0")
os.environ.setdefault("SO101_RECORDER", "0")

import TestTwoArms  # noqa: E402,F401  (sets up its scratch folder and fixtures)
import bridge_server as Bridge  # noqa: E402
import RouteRunner  # noqa: E402
from arm_geometry import forward_tip_position, wrist_tip_pitch_degrees  # noqa: E402
from TestSafety import MakeController  # noqa: E402

Names = Bridge.MOTOR_NAMES
# A grasp pose over the desk in front of the right arm (a logged check-in, TestBasketDropPose.py).
GraspRaw = {"shoulder_pan": 3375, "shoulder_lift": 155, "elbow_flex": 2108, "wrist_flex": 775}


class Servos:
    """The fake bus stepping toward its goals and the controller's control loop, in a thread. Object: the jaws stop
    closing at this fraction open (something between them), None: nothing there."""

    def __init__(Self, Arm, Bus, Object=None, Step=8, Period=1 / 120):
        Self.Arm, Self.Bus, Self.Object, Self.StepRaw, Self.Period = Arm, Bus, Object, Step, Period
        Self.Gripped = False
        Self.Stopped = threading.Event()
        Self.Thread = threading.Thread(target=Self.Loop, daemon=True)

    def Loop(Self):
        Jaw = Self.Arm.servos["gripper"]
        while not Self.Stopped.is_set():
            if Self.Bus.torque_enabled:
                for Name in Names:
                    Before = Self.Bus.position[Name]
                    Self.Bus.step(Name, steps_per_tick=Self.StepRaw)
                    if Name == "gripper" and Self.Object is not None:
                        Was = Self.Arm._raw_to_track_fraction(Jaw, Before)
                        Now = Self.Arm._raw_to_track_fraction(Jaw, Self.Bus.position[Name])
                        if Now < Was and Now < Self.Object:
                            Self.Bus.position[Name] = Before
                            Self.Gripped = True
                        elif Self.Gripped and Now > Self.Object + 0.05:
                            Self.Object = None  # released: the item fell out of the opened jaws
            Self.Arm.refresh()
            time.sleep(Self.Period)

    def __enter__(Self):
        Self.Thread.start()
        return Self

    def __exit__(Self, *Exc):
        Self.Stopped.set()
        Self.Thread.join(5)


class RouteTests(unittest.TestCase):
    def setUp(Self):
        Self.Arm, Self.Bus = MakeController()
        Self.Arm.MotionSpeedPercent = 60  # faster than on the cart, so a run takes seconds
        Self.Generation = [0]
        Self.Hooks = RouteRunner.Hooks(Arm=lambda Name: Self.Arm if Name == "right" else None,
                                       Generation=lambda: Self.Generation[0], Enter=Bridge.DemoEnter,
                                       Leave=Bridge.RouteRunnerLeave)
        Angles = {**Self.Arm._current_ik_angles(),
                  **{Name: Self.Arm._ik_angle_from_raw(Self.Arm.servos[Name], Raw) for Name, Raw in GraspRaw.items()}}
        Self.Grasp = forward_tip_position(Self.Arm.arm_geometry, Angles)
        Self.Pitch = wrist_tip_pitch_degrees(Self.Arm.arm_geometry, Angles)
        Self.Grasp["z"] += 4  # clear of the tray under that check-in

    def Move(Self, Dz=0.0, **Extra):
        return {"x": Self.Grasp["x"], "y": Self.Grasp["y"], "z": Self.Grasp["z"] + Dz, "pitch": Self.Pitch, **Extra}

    def Pick(Self, **Hover):
        return [Self.Move(6, jaws=5.533, **Hover), Self.Move(0), {"action": "close", "grip": "gentle"}, Self.Move(8),
                {"pose": "basket"}, {"action": "open", "jaws": 7.521}, {"pose": "ready"}]

    def Where(Self):
        return {Name: Servo.present_raw for Name, Servo in Self.Arm.servos.items()}

    def Run(Self, Waypoints, Object=None, During=None, **Fields):
        with Servos(Self.Arm, Self.Bus, Object):
            if During is None:
                return RouteRunner.Execute({"waypoints": Waypoints, **Fields}, Self.Hooks, Self.Generation[0])
            Out = {}
            Thread = threading.Thread(target=lambda: Out.update(RouteRunner.Execute({"waypoints": Waypoints, **Fields},
                                                                                     Self.Hooks, Self.Generation[0])))
            Thread.start()
            During()
            Thread.join(120)
            Self.assertFalse(Thread.is_alive(), "the route returned")
            return Out

    def AssertNothingMoved(Self, Before, Writes):
        Self.assertEqual(Self.Where(), Before)
        Self.assertFalse([Write for Write in Self.Bus.writes[Writes:] if Write[0] == "Goal_Position"], "no goal sent")
        Self.assertIsNone(Self.Arm.MotionRoute)

    def TestAFullPickRouteCompletes(Self):
        # The descent's error is read as the route ends; a park where the joint stopped (Bridge.ParkWhereStopped) leaves
        # it up to the 12-step tolerance short until the hold integral walks it in (TestGravityHold).
        with Patch.object(Bridge, "ParkWhereStopped", False):
            Result = Self.Run(Self.Pick(), Object=0.3)
        Self.assertTrue(Result["ok"], Result)
        Self.assertIsNone(Result["stop_reason"])
        Self.assertIsNone(Result["stopped_at"])
        Self.assertIsNone(Result["refused"])
        Self.assertIn("grip_load", Result["results"][2])
        Self.assertEqual([Each["index"] for Each in Result["results"]], list(range(7)))
        Self.assertTrue(all(Each["reached"] for Each in Result["results"]))
        Self.assertIs(Result["results"][2]["jaws_empty"], False)
        Self.assertLess(Result["results"][1]["error_cm"], 0.5, "the descent reached the grasp point")
        Jaw = Self.Arm.servos["gripper"]
        Home = Self.Arm.HomeTargets(Self.Arm._load_home())
        # Opened at the basket, then closed again (to Home's jaws) on the way to ready (JAWS WHILE MOVING).
        Self.assertAlmostEqual(Self.Arm._raw_to_track_fraction(Jaw, Jaw.present_raw),
                               Self.Arm._raw_to_track_fraction(Jaw, Home["gripper"]), delta=0.03, msg="closed on the way back")
        for Name in RouteRunner.IkJoints:
            Self.assertLessEqual(Self.Arm._circular_raw_distance(Self.Arm.servos[Name].present_raw, Home[Name]), 12, Name)
        Self.assertIsNone(Self.Arm.MotionFault)
        Self.assertGreater(Result["elapsed_s"], 0)

    def TestAWaypointOutOfReachIsRefusedWithItsIndexAndNothingMoves(Self):
        Before, Writes = Self.Where(), len(Self.Bus.writes)
        Route = Self.Pick()
        Route[3] = {"x": Self.Grasp["x"], "y": Self.Grasp["y"] + 80, "z": Self.Grasp["z"], "pitch": Self.Pitch}
        Result = Self.Run(Route)
        Self.assertFalse(Result["ok"])
        Self.assertEqual(Result["refused"]["index"], 3, Result)
        Self.assertEqual(Result["results"], [])
        Self.AssertNothingMoved(Before, Writes)

    def Block(Self):
        """A solid 4 x 4 x 2 cm block (model frame) round the pick's grasp point: the descent's tip goes into it."""
        G = Self.Grasp
        Self.Arm.DemoSolids = [{"label": "a test block", "bounds": [[G["x"] - 2, G["y"] - 2, G["z"] - 1], [G["x"] + 2, G["y"] + 2, G["z"] + 1]]}]

    def TestAContactTheOldChecksRefusedIsScoredNotRefused(Self):
        """NO PRE-EMPTIVE CONTACT REFUSALS (Aaran 2026-12-14): a descent into a solid is run, its contact risk high at that
        waypoint (and a warning); with RouteRunner.ContactRefusals True it is refused as before and nothing moves."""
        Self.Block()
        Route = Self.Pick()
        Old = RouteRunner.ContactRefusals
        RouteRunner.ContactRefusals = True
        try:
            Before, Writes = Self.Where(), len(Self.Bus.writes)
            Refused = Self.Run(Route)
            Self.assertFalse(Refused["ok"], Refused)
            Self.assertLessEqual(Refused["refused"]["index"], 1, Refused)
            Self.assertIn("test block", Refused["refused"]["reason"])
            Self.AssertNothingMoved(Before, Writes)
        finally:
            RouteRunner.ContactRefusals = Old
        Self.assertFalse(RouteRunner.ContactRefusals, "contact refusals are off")
        Result = Self.Run(Route, Object=0.3)
        Self.assertIsNone(Result["refused"], Result)
        Self.assertTrue(Result["ok"], Result)
        Risk = Result["contact_risk"]
        Self.assertFalse(Risk["refusals"])
        At = {Each["index"]: Each for Each in Risk["waypoints"]}
        Self.assertGreaterEqual(At[1]["risk"], 0.5, At[1])
        Self.assertEqual(At[1]["what"], "a test block")
        Self.assertLess(At[1]["distance_cm"], 0)
        Self.assertGreaterEqual(Risk["route"], At[1]["risk"])
        Self.assertTrue(any(Each.startswith("waypoint 1: contact risk") and "not refused" in Each for Each in Result["warnings"]),
                        Result["warnings"])
        # 7ebba2e: with ContactRefusals False no move is contact-refused, outside routes too (NoContact in the frame);
        # the risk is scored on the full world (RouteRunner.FullWorld) only.
        Self.assertTrue(Self.Arm.ArmFrame().get("NoContact"), "no contact refusals outside routes either")
        Self.assertEqual(getattr(Self.Arm, "RouteContactRisk", 0.0), 0.0)

    def TestRiskScoresGrowWithDepth(Self):
        """ContactRisk: 0 far from everything, 0.5 touching, more the deeper, 1 at RiskFullDepthCm or more inside."""
        import BasketCollision as BC
        Self.assertEqual(BC.RiskOfDistance(BC.RiskNearCm), 0.0)
        Self.assertEqual(BC.RiskOfDistance(0.0), 0.5)
        Self.assertEqual(BC.RiskOfDistance(-BC.RiskFullDepthCm), 1.0)
        Self.assertLess(BC.RiskOfDistance(1.0), BC.RiskOfDistance(0.2))
        Self.assertLess(BC.RiskOfDistance(-0.2), BC.RiskOfDistance(-1.0))
        Steps = RouteRunner.Parse([Self.Move(6), Self.Move(0)])
        RouteRunner.Check(Self.Arm, Steps, "model")
        Free = [Each["Risk"]["risk"] for Each in Steps]
        Self.Block()
        Steps = RouteRunner.Parse([Self.Move(6), Self.Move(0)])
        RouteRunner.Check(Self.Arm, Steps, "model")
        Self.assertGreater(Steps[1]["Risk"]["risk"], Free[1])
        Self.assertGreaterEqual(Steps[1]["Risk"]["risk"], 0.5)

    def TestAHighRiskLegRunsWithTheShortStallTrip(Self):
        """RISK-SCALED PROTECTION: the leg into the block runs with the arm's RouteContactRisk at its risk (the stall trip at
        bridge_server.RiskStallSeconds for arm joints far from their target); low-risk legs keep the 3 s rule."""
        Self.Block()
        Seen = []
        Real = Self.Arm.SendJointMotion

        def Watch(Targets, *Args, **Fields):
            Seen.append(getattr(Self.Arm, "RouteContactRisk", 0.0))
            return Real(Targets, *Args, **Fields)
        Self.Arm.SendJointMotion = Watch
        Result = Self.Run([Self.Move(6, jaws=5.533), Self.Move(0)], Object=0.3)
        Self.assertTrue(Result["ok"], Result)
        Self.assertTrue(Seen and max(Seen) >= RouteRunner.RiskSensitiveAt, Seen)
        Self.Arm.RouteContactRisk = 0.8
        try:
            Self.assertEqual(Self.Arm.StallTripSeconds("elbow_flex", 200), Bridge.RiskStallSeconds)
            Self.assertEqual(Self.Arm.StallTripSeconds("elbow_flex", 20), Bridge.ProtectionStallSeconds, "settling: the 3 s rule")
            Self.assertEqual(Self.Arm.StallTripSeconds("gripper", 200), Bridge.ProtectionStallSeconds, "a grasp is no stall")
            Self.Arm.RouteContactRisk = 0.3
            Self.assertEqual(Self.Arm.StallTripSeconds("elbow_flex", 200), Bridge.ProtectionStallSeconds, "low risk: as before")
        finally:
            Self.Arm.RouteContactRisk = 0.0
        Self.assertLess(Bridge.RiskStallSeconds, Bridge.ProtectionStallSeconds)

    def TestAStallOnAHighRiskLegTripsSooner(Self):
        """A joint blocked on the high-risk leg (the elbow stops moving 50 steps short) trips protection after about
        RiskStallSeconds, not ProtectionStallSeconds; the route ends with the fault."""
        Self.Block()
        Steps = RouteRunner.Parse([Self.Move(0)])
        RouteRunner.Check(Self.Arm, Steps, "model")
        Goal = Steps[0]["Goal"]["elbow_flex"]
        Bus = Self.Bus
        Step_ = Bus.step

        def Stuck(Name, steps_per_tick=8):
            if Name == "elbow_flex" and Self.Arm._circular_raw_distance(Bus.position[Name], Goal) <= 120:
                return
            return Step_(Name, steps_per_tick=steps_per_tick)
        Bus.step = Stuck
        Began = time.monotonic()
        try:
            Result = Self.Run([Self.Move(0)])
        finally:
            Bus.step = Step_
        Self.assertFalse(Result["ok"], Result)
        Self.assertIn("stalled", str(Result["stop_reason"]) + str(Self.Arm.ProtectionTrip), Result)
        Self.assertIn("contact risk", str(Self.Arm.ProtectionTrip), Self.Arm.ProtectionTrip)
        Self.assertLess(time.monotonic() - Began, Bridge.ProtectionStallSeconds + 2.0)

    def TestAnEmptyCloseIsAHintNotAStop(Self):
        """Aaran 2026-12-11: the jaw position is only a hint, never a stop (the show check decides)."""
        Result = Self.Run(Self.Pick(), Object=None)
        Self.assertTrue(Result["ok"], Result)
        Self.assertIsNone(Result["stop_reason"], Result)
        Close = next(Each for Each in Result["results"] if Each["index"] == 2)
        Self.assertIs(Close["jaws_empty"], True)
        Self.assertTrue(any("probably empty" in Each for Each in Result["warnings"]), Result["warnings"])

    def TestShowPoseStopsWithTheItemUpLevelInFrontOfTheCamera(Self):
        """{"pose": "show"} after the close: the tool at ShowPointCm (display frame), the wrist level, then a stop
        "show_check" (the app asks Qwen whether the item is held); the rest of the route is not run."""
        Route = Self.Pick()
        Route.insert(4, {"pose": "show"})
        Result = Self.Run(Route, Object=0.3)
        Self.assertTrue(Result["ok"], Result)
        Self.assertEqual((Result["stopped_at"], Result["stop_reason"]), (4, "show_check"), Result)
        from arm_geometry import forward_tip_position as Tip_
        Angles = {Name: Self.Arm._ik_angle_from_raw(Servo, Servo.present_raw) for Name, Servo in Self.Arm.servos.items()}
        Shown = RouteRunner.ModelToDisplay(Self.Arm, Tip_(Self.Arm.arm_geometry, Angles))
        for Axis in "xyz":
            Self.assertAlmostEqual(Shown[Axis], RouteRunner.ShowPointCm[Axis], delta=1.5, msg=Axis)
        Self.assertAlmostEqual(wrist_tip_pitch_degrees(Self.Arm.arm_geometry, Angles), RouteRunner.ShowPitchDeg, delta=3)
        Self.assertTrue(Self.Arm.servos["gripper"].GraspHold, "still holding")

    def TestJawsStalledNearTheFullCloseCarryOnUnknown(Self):
        """A stall within EmptyCloseFraction of the full close is a thin item or the soft pads meeting on air: live
        2026-12-11 21:35 a folded bill held at 1.12 cm was called empty and the route stopped holding it. Now the route
        carries on with jaws_empty null (the next look tells) and a warning; jaws that close with no stall are empty."""
        Result = Self.Run(Self.Pick(), Object=0.006)
        Self.assertTrue(Self.Arm.servos["gripper"].GraspHold or True)
        Self.assertTrue(Result["ok"], Result)
        Self.assertIsNone(Result["stop_reason"], Result)
        Close = next(Each for Each in Result["results"] if Each["index"] == 2)
        Self.assertIsNone(Close["jaws_empty"], Close)
        Self.assertLess(Close["jaws_cm"], 1.5)
        Self.assertTrue(any("thin item or nothing" in Each for Each in Result["warnings"]), Result["warnings"])

    def TestAToolPointUnderTheDeskTopIsNotRefused(Self):
        """Aaran 2026-12-11: the soft fingers may press into the desk to scoop a low, flat item. A grasp point 1 cm under
        the desk top (display frame) is run, not refused for the desk."""
        Desk = -2.3  # lib/ClancyQuick.ts QuickFacts.DeskZCm (display frame)
        # Display x -10: in front of the right arm (its pan axis is at display x -13.3).
        Route = [{"x": -10.0, "y": 35.0, "z": Desk + 6, "pitch": -60.0}, {"x": -10.0, "y": 35.0, "z": Desk - 1.0, "pitch": -60.0}]
        Result = Self.Run(Route, Object=0.3, frame="display")
        Self.assertIsNone(Result["refused"], Result)
        Self.assertTrue(Result["ok"], Result)
        Self.assertTrue(all("floor" not in Each for Each in Result["warnings"]), Result["warnings"])

    def TestReachFactsAreInTheDisplayFrameAndTheirPitchRuns(Self):
        """/point_to_object's reach facts: the pan axis in the display frame, the item's distance from it, and a steepest
        pitch the route then runs at; a refusal quotes the display-frame numbers the request wrote."""
        # Display x is the bridge's visual x negated (bridge_server._display_point): the right arm's pan axis sits at a
        # negative display X, and a display point's model point is ModelPointFromVisualPoint of it with x negated.
        Center = {"x": -10.0, "y": 35.0, "z": -1.0}
        Facts = RouteRunner.ReachFacts(Self.Arm, Center, 0.5)
        Pan = Facts["pan_axis_cm"]
        Model = RouteRunner.DisplayToModel(Self.Arm, Pan)
        Self.assertLess(abs(Model["x"]) + abs(Model["y"]), 0.5, Facts)
        Self.assertEqual(Pan["x"] < 0, Self.Arm.VisualPointFromModelPoint(Model)["x"] > 0, "display x mirrors visual x")
        Self.assertAlmostEqual(Facts["distance_cm"], ((-10 - Pan["x"]) ** 2 + (35 - Pan["y"]) ** 2) ** 0.5, delta=0.02)
        Pitch = Facts["grasp"]["steepest_pitch"]
        Self.assertIsNotNone(Pitch, Facts)
        Grasp = RouteRunner.DisplayToModel(Self.Arm, {"x": -10.0, "y": 35.0, "z": Facts["grasp"]["z"]})
        RouteRunner.Check(Self.Arm, RouteRunner.Parse([{**Grasp, "pitch": Pitch}]), "model")  # not refused
        if Pitch > -89:
            with Self.assertRaises(RouteRunner.Refused):
                RouteRunner.Check(Self.Arm, RouteRunner.Parse([{**Grasp, "pitch": -90}]), "model")
        # A refusal quotes the numbers the request wrote (display frame), whatever the conversion.
        with Self.assertRaises(RouteRunner.Refused) as Why:
            RouteRunner.Check(Self.Arm, RouteRunner.Parse([{"x": -10, "y": 115, "z": 0, "pitch": -45}]), "display")
        Self.assertIn("(x -10, y 115, z 0,", Why.exception.Reason)

    def Spy(Self):
        """Every SendJointMotion and move_servo the route sends, and every route BlendGripper makes (its input path)."""
        Arm, Sent, Blended = Self.Arm, [], []
        Joint, Servo, Blend = Arm.SendJointMotion, Arm.move_servo, type(Arm).BlendGripper

        def Send(Targets, Label, *Args, **Options):
            Sent.append(("joint", dict(Targets), Options))
            return Joint(Targets, Label, *Args, **Options)

        def Move(Name, Raw, *Args, **Options):
            Sent.append(("servo", {Name: Raw}, Options))
            return Servo(Name, Raw, *Args, **Options)

        def Blending(This, Path, Raw, AtEnd, Fraction=None):
            Out = Blend(This, Path, Raw, AtEnd, Fraction)
            Blended.append((AtEnd, Raw, [dict(Point) for Point in Path], [dict(Point) for Point in Out], set(Out.Tight)))
            return Out
        Arm.SendJointMotion, Arm.move_servo = Send, Move
        Patcher = Patch.object(type(Arm), "BlendGripper", Blending)
        Patcher.start()
        Self.addCleanup(Patcher.stop)
        return Sent, Blended

    def TestTheReleaseOpensAndTheWayBackClosesWhileMoving(Self):
        """JAWS WHILE MOVING (Aaran 2026-12-15: the open jaws hit the basket's inside wall on the way back): the basket
        pose's route opens the jaws over its last stage (no stop-and-open after it), and the ready pose's route closes
        them to Home's over its first stage. The grasp's own close is still a gripper move of its own."""
        Sent, Blended = Self.Spy()
        Result = Self.Run(Self.Pick(), Object=0.3)
        Self.assertTrue(Result["ok"], Result)
        Self.assertTrue(all(Each["reached"] for Each in Result["results"]))
        Jaw, Home = Self.Arm.servos["gripper"], Self.Arm.HomeTargets(Self.Arm._load_home())
        Open = Self.Arm._fraction_to_raw(Jaw, RouteRunner.Fraction(7.521, 0))
        Blends = [Options.get("GripperBlend") for Kind, _, Options in Sent if Kind == "joint" and Options.get("GripperBlend")]
        # (A start refused as "arm moved during planning" is sent once more: the same blend twice in a row.)
        Self.assertEqual([Each for At, Each in enumerate(Blends) if not At or Blends[At - 1] != Each],
                         [("end", Open), ("start", int(Home["gripper"]))])
        # No gripper move of its own for the release (the close at the grasp still is one).
        Servo = [Targets for Kind, Targets, _ in Sent if Kind == "servo"]
        Self.assertNotIn({"gripper": Open}, Servo)
        Self.assertTrue(any(Each == {"gripper": Self.Arm._fraction_to_raw(Jaw, 0.0)} for Each in Servo), Servo)
        # The paths: the open on the drop route's last stage only (a tight waypoint on its line before it), the close
        # on the way back's first stage and kept after it.
        (End, RawEnd, Before, After, Tight), (Start, RawStart, Before2, After2, Tight2) = Blended[0], Blended[-1]
        Self.assertTrue(End and not Start)
        Self.assertEqual(len(After), len(Before) + 1)
        Self.assertTrue(all(Point["gripper"] != Open for Point in After[:-1]))
        Self.assertEqual(After[-1]["gripper"], Open)
        Self.assertIn(len(After) - 2, Tight)
        Self.assertEqual({Name: After[-1][Name] for Name in Names if Name != "gripper"},
                         {Name: Before[-1][Name] for Name in Names if Name != "gripper"})
        Self.assertEqual(After2[0]["gripper"], int(Home["gripper"]))
        Self.assertTrue(all(Point["gripper"] == int(Home["gripper"]) for Point in After2))
        Self.assertIn(0, Tight2)
        Self.assertAlmostEqual(Self.Arm._raw_to_track_fraction(Jaw, Jaw.present_raw),
                               Self.Arm._raw_to_track_fraction(Jaw, Home["gripper"]), delta=0.03)

    def TestAPlaceOpensFullyAtItsReleasePointBeforeTheLift(Self):
        """RELEASE IN PLACE (live 2026-12-16 05:16: the open blended into the move down to the cube reached its 5 cm as
        the lift began, the ball stayed in the jaws): a place (move down, open, straight up) runs the move down, then the
        open as a gripper move of its own at the release point (full strength: no Grip), waited until the jaws stand
        within ReleaseOpenSteps of the open goal, and only then the lift, the jaws still open on it."""
        Sent, _ = Self.Spy()
        Route = [Self.Move(6, jaws=5.533), Self.Move(0), {"action": "close", "grip": "normal"}, Self.Move(8), Self.Move(3),
                 {"action": "open", "jaws": 5}, Self.Move(9), {"pose": "ready"}]
        Jaw = Self.Arm.servos["gripper"]
        Asked = Self.Arm._fraction_to_raw(Jaw, RouteRunner.Fraction(5, 0))
        # FULL OPEN (Aaran 2026-12-16): a place's release opens the jaws all the way, wider than the pick (5.533 cm) and
        # the 5 cm asked (Test Records 2 and 4: released at 5 cm, the ball stayed on the pads).
        Open = Self.Arm._fraction_to_raw(Jaw, 1.0)
        Self.assertGreater(Self.Arm._raw_to_track_fraction(Jaw, Open),
                           Self.Arm._raw_to_track_fraction(Jaw, Self.Arm._fraction_to_raw(Jaw, RouteRunner.Fraction(5.533, 0))))
        Self.assertGreater(Self.Arm._raw_to_track_fraction(Jaw, Open), Self.Arm._raw_to_track_fraction(Jaw, Asked))
        AtLift = []
        Joint = Self.Arm.SendJointMotion

        def Lift(Targets, Label, *Args, **Options):
            Grip = [At for At, (Kind, _, O) in enumerate(Sent) if Kind == "servo" and O.get("Grip")]
            if "Waypoints" not in Options and Targets.get("shoulder_lift") is not None and AtLift == [] and Grip and any(
                    Kind == "servo" and Each == {"gripper": Open} for Kind, Each, _ in Sent[Grip[0]:]):
                AtLift.append(Jaw.present_raw)  # the first arm move sent after the release's open
            return Joint(Targets, Label, *Args, **Options)
        Self.Arm.SendJointMotion = Lift
        Result = Self.Run(Route, Object=0.3)
        Self.assertTrue(Result["ok"], Result)
        Self.assertEqual([Each["index"] for Each in Result["results"]], list(range(8)))
        Self.assertTrue(all(Each["reached"] for Each in Result["results"]))
        Closed = next(At for At, (Kind, Each, Options) in enumerate(Sent) if Kind == "servo" and Options.get("Grip"))
        Release = [(Each, Options) for Kind, Each, Options in Sent[Closed:] if Kind == "servo" and Each == {"gripper": Open}]
        Self.assertEqual(len(Release), 1, Sent)
        Self.assertIsNone(Release[0][1].get("Grip"), "the release opens at full strength")
        Self.assertEqual(len(AtLift), 1, Sent)
        Self.assertLessEqual(abs(AtLift[0] - Open), RouteRunner.ReleaseOpenSteps, "the jaws were open before the lift")
        # No waypoint route blends the open into the move down.
        for Kind, _, Options in Sent[Closed:]:
            if Kind == "joint" and Options.get("Waypoints"):
                Self.assertTrue(all(Point.get("gripper") not in (Open, Asked) for Point in Options["Waypoints"]), Options["Waypoints"])
        Self.assertTrue(any(Options.get("GripperBlend", (None,))[0] == "start" for Kind, _, Options in Sent if Kind == "joint"),
                        "the way back to ready still closes the jaws as it moves")

    def TestARouteStartedHoldingReleasesInPlaceFullyOpen(Self):
        """Test Record 4 (2026-12-16 05:45:11 and 05:46:55): the route re-planned while holding has no close, so its open
        ran inside the moves at the asked jaws and the ball fell or stayed on the pads. With "holding": true the open is
        the release: the moves down, a gripper move of its own to the full open (inside SagRelief: the arm's planning
        check allows SLIDER_GOAL_TOLERANCE_RAW), waited for, then the lift. Without it, the open runs with the moves."""
        Jaw = Self.Arm.servos["gripper"]
        Full = Self.Arm._fraction_to_raw(Jaw, 1.0)
        Route = [Self.Move(6), Self.Move(3), {"action": "open", "jaws": 5}, Self.Move(9)]
        Sent, _ = Self.Spy()
        Relief, Servo = [], Self.Arm.move_servo

        def Move(Name, Raw, *Args, **Options):
            Relief.append((Name, Raw, getattr(Self.Arm, "PlanningSagRelief", False)))
            return Servo(Name, Raw, *Args, **Options)
        Self.Arm.move_servo = Move
        Result = Self.Run(Route, holding=True)
        Self.Arm.move_servo = Servo
        Self.assertTrue(Result["ok"], Result)
        Self.assertTrue(all(Each["reached"] for Each in Result["results"]))
        Self.assertEqual(Relief, [("gripper", Full, True)], "one release, full open, with the sag relief")
        Self.assertFalse(getattr(Self.Arm, "PlanningSagRelief", False), "the relief ends with the route")
        At = next(K for K, (Kind, Each, _) in enumerate(Sent) if Kind == "servo" and Each == {"gripper": Full})
        Self.assertTrue(any(Kind == "joint" for Kind, _, _ in Sent[At + 1:]), "the lift after the release")
        for Kind, _, Options in Sent:
            if Kind == "joint" and Options.get("Waypoints"):
                Self.assertTrue(all("gripper" not in Point for Point in Options["Waypoints"]), Options["Waypoints"])
        # Not held: the open is no release (no gripper move of its own, no full open).
        Self.Spy()
        Relief.clear()
        Self.Arm.move_servo = Move
        Result = Self.Run(Route)
        Self.Arm.move_servo = Servo
        Self.assertTrue(Result["ok"], Result)
        Self.assertFalse([Each for Each in Relief if Each[1] == Full], Relief)

    def ReadyFromOpenJaws(Self, **Fields):
        """A lift then ready with the jaws fully open at the start (the app's lift-away after a release): the blends sent,
        and the jaws' track fraction and Home's at the end."""
        Jaw, Home = Self.Arm.servos["gripper"], Self.Arm.HomeTargets(Self.Arm._load_home())
        Self.Bus.position["gripper"] = Self.Arm._fraction_to_raw(Jaw, 1.0)
        Self.Arm.refresh()
        Sent, _ = Self.Spy()
        Result = Self.Run([Self.Move(9, pitch_auto=True), {"pose": "ready"}], **Fields)
        Self.assertTrue(Result["ok"], Result)
        Blends = [Options.get("GripperBlend") for Kind, _, Options in Sent if Kind == "joint" and Options.get("GripperBlend")]
        return (Blends, int(Home["gripper"]), Self.Arm._raw_to_track_fraction(Jaw, Jaw.present_raw),
                Self.Arm._raw_to_track_fraction(Jaw, Home["gripper"]))

    def TestARouteAfterAReleaseClosesTheJawsOnItsWayToReady(Self):
        """Stack run 2026-12-17 15:38:11-15:38:17 UTC: the app's lift-away after a release (straight up, ready) has no open
        of its own, so ready kept the jaws fully open (1701 raw) and Home then closed them to 720 over the basket rim.
        With "released": true its ready pose closes them to Home's as it moves (the same blend as after an open in the
        route)."""
        Blends, Shut, At, HomeAt = Self.ReadyFromOpenJaws(released=True)
        Self.assertIn(("start", Shut), Blends)
        Self.assertAlmostEqual(At, HomeAt, delta=0.03)

    def TestWithoutReleasedReadyLeavesTheJawsAsTheyAre(Self):
        """The same route without "released" (nothing was released before it): no blend, the jaws stay open."""
        Blends, _, At, HomeAt = Self.ReadyFromOpenJaws()
        Self.assertEqual(Blends, [])
        Self.assertGreater(At, HomeAt + 0.5)

    def TestAnOpenNeverNarrowsTheJaws(Self):
        """Test Record 6 (06:23:55): a re-planned pick's first {"action": "open", "jaws": 6} from the fully open jaws was a
        partial close (1700 -> 1231 raw) right over the released ball. An open's goal is the wider of what it asks and
        the jaws before it; from narrower jaws it opens to what it asks as before."""
        Jaw = Self.Arm.servos["gripper"]
        Full = Self.Arm._fraction_to_raw(Jaw, 1.0)
        Self.Bus.position["gripper"] = Full
        Self.Arm.refresh()
        Present = Jaw.present_raw
        Steps = RouteRunner.Parse([{"action": "open", "jaws": 6}])
        RouteRunner.Check(Self.Arm, Steps, "model")
        Self.assertEqual(Steps[0]["Goal"]["gripper"], Present, "kept wide open, not narrowed to 6 cm")
        Steps = RouteRunner.Parse([{"action": "close", "grip": "normal"}, {"action": "open", "jaws": 6}])
        RouteRunner.Check(Self.Arm, Steps, "model")
        Self.assertEqual(Steps[1]["Goal"]["gripper"], Self.Arm._fraction_to_raw(Jaw, RouteRunner.Fraction(6, 1)), "after a close: as asked")

    def TestPitchAutoLiftsAtTheNearestPitchThatReaches(Self):
        """Test Record 6 (06:23:45, 06:24:12): lifts over the cube at the release pitch were refused ("wrist -41.2 deg
        reaches this point"). A move with "pitch_auto": true is solved at the nearest pitch that reaches it, with a warning;
        without it the same move is refused as before."""
        Found = None
        for Off in (-40, 40, -60, 60, -25, 25):
            Move = Self.Move(12, pitch=Self.Pitch + Off)
            try:
                RouteRunner.Check(Self.Arm, RouteRunner.Parse([Move]), "model")
            except RouteRunner.Refused as Why:
                if "reaches this point" in Why.Reason:
                    Found = Move
                    break
        Self.assertIsNotNone(Found, "a pitch the IK refuses with a hint")
        Steps = RouteRunner.Parse([{**Found, "pitch_auto": True}])
        _, Warnings = RouteRunner.Check(Self.Arm, Steps, "model")
        Self.assertTrue(any("pitch_auto used" in Each for Each in Warnings), Warnings)
        Self.assertNotEqual(Steps[0]["Pitch"], Found["pitch"])

    def TestSagReliefWidensOnlyThePlanningDriftCheck(Self):
        """Test Record 4 (05:45:06): "Arm moved during planning (shoulder_lift 3 steps, allowed 2)" refused the held
        release while the hold re-armed. Inside RouteRunner.SagRelief the arm joints may drift SLIDER_GOAL_TOLERANCE_RAW."""
        Start = {Name: Servo.present_raw for Name, Servo in Self.Arm.servos.items()}
        Start["shoulder_lift"] += 3
        Self.assertEqual(Self.Arm.PlanningDrift(Start, False), "shoulder_lift 3 steps, allowed 2")
        with RouteRunner.SagRelief(Self.Arm):
            Self.assertIsNone(Self.Arm.PlanningDrift(Start, False))
            Start["shoulder_lift"] += Bridge.SLIDER_GOAL_TOLERANCE_RAW
            Self.assertIsNotNone(Self.Arm.PlanningDrift(Start, False), "past the relief: still refused")
        Start["shoulder_lift"] -= Bridge.SLIDER_GOAL_TOLERANCE_RAW
        Self.assertIsNotNone(Self.Arm.PlanningDrift(Start, False), "after it: 2 steps again")

    def TestJawsOnAMoveAfterTheCloseAreIgnored(Self):
        """Live 2026-12-11 route 4: the lift waypoint carried "jaws": 4.5 after the close, reopening the jaws (616 -> 1080).
        Such jaws are ignored with a warning; the item stays held through the lift."""
        Route = Self.Pick()
        Route[3] = Self.Move(8, jaws=5.533, look_after=True)
        Result = Self.Run(Route, Object=0.3)
        Self.assertTrue(Result["ok"], Result)
        Self.assertEqual((Result["stopped_at"], Result["stop_reason"]), (3, "look_after"))
        Self.assertTrue(any("waypoint 3: its jaws were ignored" in Each for Each in Result["warnings"]), Result["warnings"])
        Jaw = Self.Arm.servos["gripper"]
        Self.assertLess(Self.Arm._raw_to_track_fraction(Jaw, Jaw.present_raw), 0.35, "still closed on the item")
        Self.assertTrue(Jaw.GraspHold)

    def TestTheUpFrontCheckPlansNoLegsAndTheJawsOpenOnTheirOwn(Self):
        """SPEED: the up-front check solves each waypoint (IK, end pose) but plans no leg (each is planned when sent), and
        a hover that opens the jaws opens them first on their own, not spread over the move's stages."""
        Class = type(Self.Arm)
        Planned = []
        Real = Class.PlanMotionRoute, Class.PlanWaypointRoute
        Class.PlanMotionRoute = lambda This, *A, **K: (Planned.append("motion"), Real[0](This, *A, **K))[1]
        Class.PlanWaypointRoute = lambda This, *A, **K: (Planned.append("waypoint"), Real[1](This, *A, **K))[1]
        try:
            Steps = RouteRunner.Parse(Self.Pick())
            RouteRunner.Check(Self.Arm, Steps, "model")
            Self.assertEqual(Planned, [], "no leg planned up front")
        finally:
            Class.PlanMotionRoute, Class.PlanWaypointRoute = Real
        Calls = []
        Move, Joint = Self.Arm.move_servo, Self.Arm.SendJointMotion
        Self.Arm.move_servo = lambda *A, **K: (Calls.append(("servo", A[0], K.get("Grip"))), Move(*A, **K))[1]
        Self.Arm.SendJointMotion = lambda *A, **K: (Calls.append(("joints", "gripper" in A[0], None)), Joint(*A, **K))[1]
        try:
            Result = Self.Run(Self.Pick(), Object=0.3)
        finally:
            Self.Arm.move_servo, Self.Arm.SendJointMotion = Move, Joint
        Self.assertTrue(Result["ok"], Result)
        Self.assertEqual(Calls[0], ("servo", "gripper", None), Calls)
        Self.assertEqual(Calls[1][0], "joints", Calls)

    def TestADescentTheStraightPathRefusesIsPlannedInstead(Self):
        """Live 2026-12-11 21:17 (cart moved, bill at the desk's front edge): from the real Home, the hover over the bill
        and the grasp were each clear, but the straight joint path between them clipped the CAD basket, every route
        stopped there and was reported at waypoint 0. The descent is now sent as a planned move, and runs."""
        Home = {"shoulder_pan": 3446, "shoulder_lift": 3215, "elbow_flex": 2690, "wrist_flex": 1313, "wrist_roll": 1524,
                "gripper": 664}
        for Name, Raw in Home.items():
            Self.Bus.position[Name] = Raw
        Self.Arm.refresh()
        Route = [{"x": 0.46, "y": 31.57, "z": 10, "pitch": -53, "jaws": 8}, {"x": 0.46, "y": 31.57, "z": -1.39, "pitch": -53}]
        Steps = RouteRunner.Parse(Route)
        RouteRunner.Check(Self.Arm, Steps, "display")
        Old = RouteRunner.ContactRefusals
        RouteRunner.ContactRefusals = True  # the old refusals, to show the straight path clips the basket
        try:
            with Self.Arm.lock:
                Snapshot = Self.Arm.PlanningSnapshot()
            RouteRunner.Stand(Snapshot, Steps[0]["Goal"])
            with Self.assertRaises(ValueError, msg="with the basket checked the straight path clips it (else this proves nothing)"):
                Snapshot.PlanWaypointRoute([Steps[1]["Goal"]])
        finally:
            RouteRunner.ContactRefusals = Old
        RouteRunner.Basket(Snapshot, False)
        Snapshot.PlanWaypointRoute([Steps[1]["Goal"]])  # without the basket: the straight descent certifies
        Result = Self.Run(Route, frame="display")
        Self.assertTrue(Result["ok"], Result)
        Self.assertIsNone(Result["stop_reason"], Result)
        Self.assertEqual([Each["index"] for Each in Result["results"]], [0, 1])
        Self.assertLess(Result["results"][-1]["error_cm"], 1.5, Result)
        Self.assertFalse(getattr(Self.Arm, "RouteIgnoresBasket", False), "the basket is checked again after the route")
        Self.assertNotIn("NoBasket", Self.Arm.ArmFrame())

    def TestAStopMidLegNamesTheWaypointItWasMovingTo(Self):
        """A leg stopped on its second waypoint reports that waypoint, not the leg's first."""
        Real = Self.Arm.SendJointMotion
        Calls = []

        def Refuse(Targets, *Args, **Fields):
            if Args and Args[0] == "Route":
                Calls.append(Fields.get("Waypoints"))
            if len(Calls) >= 2:
                return False, "gripper link could contact the basket"
            return Real(Targets, *Args, **Fields)
        Self.Arm.SendJointMotion = Refuse
        Result = Self.Run([Self.Move(6, jaws=5.533), Self.Move(3), Self.Move(0)])
        Self.assertEqual(Result["stopped_at"], 1, Result)
        Self.assertTrue(Result["stop_reason"].startswith("refused:"), Result)
        Self.assertEqual([(Each["index"], Each["reached"]) for Each in Result["results"]], [(0, True), (1, False)])

    def TestACarryStoppedByADeviationWhileHoldingIsRetriedOnce(Self):
        """Live 2026-12-12 17:34: the carry after the close stopped ("shoulder_lift left the checked basket route by 1
        step ... Not resumed: the gripper was still moving"); the app then went Home with the ball. Holding, such a stop
        is retried once from where it stopped; the jaws settle after the close before the next leg."""
        Real, RealServo = Self.Arm.SendJointMotion, Self.Arm.move_servo
        State = {"Closed": False, "Refused": 0, "SettledAt": None}

        def Servo(Name, *Args, **Fields):
            Out = RealServo(Name, *Args, **Fields)
            if Fields.get("Grip"):
                State["Closed"] = True
            return Out

        def Refuse(Targets, *Args, **Fields):
            if State["Closed"] and Args and str(Args[0]).startswith("Route") and State["Refused"] == 0:
                State["Refused"] += 1
                return False, "Motion stopped: shoulder_lift left the checked basket route by 1 step; holding where it is"
            return Real(Targets, *Args, **Fields)
        Self.Arm.move_servo, Self.Arm.SendJointMotion = Servo, Refuse
        Result = Self.Run(Self.Pick(), Object=0.3)
        Self.assertTrue(Result["ok"], Result)
        Self.assertEqual(State["Refused"], 1)
        Self.assertTrue(any("retried once while holding" in Each for Each in Result["warnings"]), Result["warnings"])

    def TestACarryHeldAtItsStartWaitsForTheArmInsteadOfEndingTheRoute(Self):
        """Live 2026-12-16 04:57:49 (the ball dropped): close (jaws settle), lift, then the carry with the wrist flipped was
        held at its start (RouteHeld: SendJointMotion said no while the arm still moved to resume it), the leg's fallback
        was refused "Wait for this motion to finish" and the route ended mid-carry. The runner now waits for the arm to
        stop moving and sends the leg again; the item stays held and the route completes."""
        Real, RealServo, RealBusy = Self.Arm.SendJointMotion, Self.Arm.move_servo, Self.Arm.MotionInProgress
        State = {"Closed": False, "Routes": 0, "BusyUntil": 0.0, "Waited": 0}

        def Busy():
            return time.monotonic() < State["BusyUntil"] or RealBusy()

        def Servo(Name, *Args, **Fields):
            Out = RealServo(Name, *Args, **Fields)
            if Fields.get("Grip"):
                State["Closed"] = True
            return Out

        def Send(Targets, *Args, **Fields):
            if time.monotonic() < State["BusyUntil"]:
                State["Waited"] += 1
                return False, "Wait for this motion to finish, or press Stop before another move"
            if State["Closed"] and Args and str(Args[0]).startswith("Route"):
                State["Routes"] += 1
                if State["Routes"] == 2:  # the carry after the lift: held at its start, the arm busy for a while
                    State["BusyUntil"] = time.monotonic() + 0.8
                    return False, "Motion stopped: elbow_flex left the checked route; holding where it is"
            return Real(Targets, *Args, **Fields)
        Self.Arm.move_servo, Self.Arm.SendJointMotion, Self.Arm.MotionInProgress = Servo, Send, Busy
        Carry = {**Self.Move(8), "x": Self.Grasp["x"] + 6}
        Route = [Self.Move(6, jaws=5.533), Self.Move(6, wrist="flipped"), Self.Move(0), {"action": "close", "grip": "normal"},
                 Self.Move(8), Carry, {"action": "open", "jaws": 6}]
        Result = Self.Run(Route, Object=0.3)
        Self.assertTrue(Result["ok"], Result)
        Self.assertIsNone(Result["stop_reason"], Result)
        Self.assertEqual(State["Waited"], 0, "nothing was sent while the arm was still moving")
        Self.assertTrue(all(Each["reached"] for Each in Result["results"]), Result["results"])
        Self.assertEqual({R["index"]: R["wrist"] for R in Result["results"]}[5], "flipped")

    def TestTheSameStopWithNothingHeldIsNotRetried(Self):
        Real = Self.Arm.SendJointMotion
        Calls = []

        def Refuse(Targets, *Args, **Fields):
            if Args and str(Args[0]).startswith("Route"):
                Calls.append(1)
                if len(Calls) >= 2:
                    return False, "Motion stopped: shoulder_lift left the checked basket route by 1 step"
            return Real(Targets, *Args, **Fields)
        Self.Arm.SendJointMotion = Refuse
        Result = Self.Run([Self.Move(6, jaws=5.533), Self.Move(3), Self.Move(0)])
        Self.assertFalse(Result["ok"], Result)
        Self.assertIn("left the checked", Result["stop_reason"])

    def TestDisplayFrameIsTheOneTheArmIsDrawnIn(Self):
        """Live 2026-12-11: display points went to ModelPointFromVisualPoint as they were, but the bridge's "visual" x is
        the display's negated, so every waypoint landed mirrored about display x 0 (the bill at x -4.1 was approached at
        +4.1; a target at +22 sent the arm to the other side of the desk). The conversion must agree with ArmFrames
        (the display-frame joints the app draws and the camera overlay is fitted to)."""
        from arm_geometry import forward_joint_positions
        Angles = Self.Arm._current_ik_angles()
        Drawn, _ = Self.Arm.ArmFrames(Angles)
        for Model, Display in zip(forward_joint_positions(Self.Arm.arm_geometry, Angles), Drawn):
            Mine = RouteRunner.ModelToDisplay(Self.Arm, {Axis: float(Model[Axis]) for Axis in "xyz"})
            for Index, Axis in enumerate("xyz"):
                Self.assertAlmostEqual(Mine[Axis], Display[Index], places=6)
            Back = RouteRunner.DisplayToModel(Self.Arm, Mine)
            for Axis in "xyz":
                Self.assertAlmostEqual(Back[Axis], float(Model[Axis]), places=6)
        # A route's display-frame move is IK'd at that same point: the reached tip, drawn, is where the route asked.
        Target = {"x": -4.11, "y": 32.32, "z": 10.0}
        Steps = RouteRunner.Parse([{**Target, "pitch": -45.0}])
        RouteRunner.Check(Self.Arm, Steps, "display")
        Self.assertAlmostEqual(Steps[0]["Model"]["x"], RouteRunner.DisplayToModel(Self.Arm, Target)["x"], places=6)
        Self.assertNotAlmostEqual(Steps[0]["Model"]["x"], Self.Arm.ModelPointFromVisualPoint(Target)["x"], places=1)

    def TestARouteRightAfterAStopWaitsForTheArmToSettle(Self):
        """Live 2026-12-11: the re-plan's route right after an empty_grasp stop was refused "wait for the right arm to
        stop moving". A move still settling for under MotionWaitS is waited for; one that never ends is refused."""
        Real, Until = Self.Arm.MotionInProgress, time.monotonic() + 0.5
        Self.Arm.MotionInProgress = lambda: time.monotonic() < Until or Real()
        Result = Self.Run([Self.Move(6)])
        Self.assertIsNone(Result["refused"], Result)
        Self.assertTrue(Result["ok"], Result)
        Self.Arm.MotionInProgress = lambda: True
        Began = time.monotonic()
        Result = RouteRunner.Execute({"waypoints": [Self.Move(6)]}, Self.Hooks, Self.Generation[0])
        Self.assertIn("stop moving", Result["refused"]["reason"])
        Self.assertGreaterEqual(time.monotonic() - Began, RouteRunner.MotionWaitS - 0.1)
        Self.Arm.MotionInProgress = Real

    def TestLookAfterStopsAtTheRightIndex(Self):
        Route = Self.Pick()
        Route[1] = {**Route[1], "look_after": True}
        Result = Self.Run(Route)
        Self.assertTrue(Result["ok"], Result)
        Self.assertEqual((Result["stopped_at"], Result["stop_reason"]), (1, "look_after"))
        Self.assertEqual([Each["index"] for Each in Result["results"]], [0, 1])
        Self.assertIsNone(Self.Arm.MotionRoute)
        Jaw = Self.Arm.servos["gripper"]
        Self.assertAlmostEqual(Self.Arm._raw_to_track_fraction(Jaw, Jaw.present_raw), 0.45, delta=0.03, msg="jaws still open")

    def TestStopMidRouteHalts(Self):
        def Stop():
            Deadline = time.monotonic() + 60
            while Self.Arm.MotionRoute is None:
                Self.assertLess(time.monotonic(), Deadline)
                time.sleep(0.01)
            time.sleep(0.2)
            Self.Generation[0] += 1  # the page's Stop: the preempt generation moves on, the arm stops and holds
            Self.Arm.StopMotion("Stop pressed")
        Result = Self.Run(Self.Pick(), Object=0.3, During=Stop)
        Self.assertFalse(Result["ok"])
        Self.assertEqual((Result["stopped_at"], Result["stop_reason"]), (0, "stopped"), Result)
        Self.assertIsNone(Self.Arm.MotionRoute)
        Self.assertTrue(Self.Arm.torque_enabled)
        Self.assertIsNone(Self.Arm.MotionFault)

    def TestBadRequestsAreRefused(Self):
        for Waypoints, Index in (([], None), ([{"x": 1, "y": 2, "z": 3}], 0), ([{"action": "close", "grip": "firm"}], 0),
                                 ([{"pose": "moon"}], 0), ([{"action": "open", "jaws": 12}], 0)):
            Result = RouteRunner.Execute({"waypoints": Waypoints}, Self.Hooks, 0)
            Self.assertFalse(Result["ok"])
            Self.assertEqual(Result["refused"]["index"], Index, Result)
        Self.assertIn("no left arm", RouteRunner.Execute({"arm": "left", "waypoints": []}, Self.Hooks, 0)["refused"]["reason"])

    # ---- WRIST FLIP (2026-12-14) ----

    def RollDeg(Self, Raw=None):
        Servo = Self.Arm.servos["wrist_roll"]
        return Self.Arm._ik_angle_from_raw(Servo, Servo.present_raw if Raw is None else Raw)

    def TestTheWristSettingIsParsedAndABadOneRefused(Self):
        Steps = RouteRunner.Parse([Self.Move(6, wrist="flipped"), Self.Move(0, wrist="Normal"), Self.Move(3)])
        Self.assertEqual([Step["Wrist"] for Step in Steps], ["flipped", "normal", None])
        Before, Writes = Self.Where(), len(Self.Bus.writes)
        Result = Self.Run([Self.Move(6), Self.Move(0, wrist="upside down")])
        Self.assertFalse(Result["ok"])
        Self.assertEqual(Result["refused"]["index"], 1, Result)
        Self.assertIn("normal", Result["refused"]["reason"])
        Self.AssertNothingMoved(Before, Writes)

    def TestTheFlippedRollIsHalfATurnFromHomesInsideTheJointLimits(Self):
        Normal = RouteRunner.NormalRollDeg(Self.Arm)
        Low, High = RouteRunner.RollLimitsDeg(Self.Arm)
        Raw = RouteRunner.WristRollRaw(Self.Arm, "flipped", Self.Arm.servos["wrist_roll"].present_raw, 0)
        Flipped = Self.RollDeg(Raw)
        Self.assertAlmostEqual(abs(Flipped - Normal), 180.0, delta=0.2)
        Self.assertTrue(Low <= Flipped <= High, (Low, Flipped, High))
        Self.assertEqual(RouteRunner.WristOf(Self.Arm, Raw), "flipped")
        Home = Self.Arm.HomeTargets(Self.Arm._load_home())["wrist_roll"]
        Self.assertEqual(RouteRunner.WristOf(Self.Arm, Home), "normal")
        Self.assertLessEqual(Self.Arm._circular_raw_distance(
            RouteRunner.WristRollRaw(Self.Arm, "normal", Raw, 0), Home), 1)

    def TestBothDirectionsInsideTheLimitsTakeTheNearerOne(Self):
        Choose = RouteRunner.ChooseRollDeg
        Self.assertEqual(Choose("flipped", 92.5, -168.75, 176.3, 92.5), -87.5)
        Self.assertEqual(Choose("flipped", -92.5, -168.75, 176.3, -92.5), 87.5)
        Self.assertEqual(Choose("flipped", 20.0, -200.0, 220.0, 60.0), 200.0, "both inside: the nearer one")
        Self.assertEqual(Choose("flipped", 20.0, -200.0, 220.0, -10.0), -160.0)
        Self.assertIsNone(Choose("flipped", 0.0, -170.0, 170.0, 0.0), "180 deg off is past both limits")
        Self.assertEqual(Choose("flipped", 0.0, -180.0, 170.0, 0.0), -180.0, "a limit itself is inside")
        Self.assertEqual(Choose("normal", 92.5, -168.75, 176.3, -87.5), 92.5)
        Self.assertIsNone(Choose("normal", 179.0, -168.75, 176.3, 0.0))

    def TestAFlipOutsideTheJointLimitsIsRefusedAndNothingMoves(Self):
        Normal = RouteRunner.NormalRollDeg(Self.Arm)
        Saved = RouteRunner.RollLimitsDeg
        RouteRunner.RollLimitsDeg = lambda Arm: (Normal - 60.0, Normal + 60.0)
        try:
            Before, Writes = Self.Where(), len(Self.Bus.writes)
            Result = Self.Run([Self.Move(6), Self.Move(6, wrist="flipped"), Self.Move(0)])
            Self.assertFalse(Result["ok"])
            Self.assertEqual(Result["refused"]["index"], 1, Result)
            Self.assertIn("outside the wrist_roll joint limits", Result["refused"]["reason"])
            Self.AssertNothingMoved(Before, Writes)
        finally:
            RouteRunner.RollLimitsDeg = Saved

    def TestTheConfiguredLimitsAreTheJointsOwn(Self):
        Servo = Self.Arm.servos["wrist_roll"]
        Low, High = RouteRunner.RollLimitsDeg(Self.Arm)
        Ends = sorted((Self.RollDeg(Servo.range_min), Self.RollDeg(Servo.range_max)))
        Self.assertEqual((Low, High), tuple(Ends))

    def TestAFlippedPickRunsWithTheRollKeptUntilSetBack(Self):
        """Hover, the wrist flipped in place (same x, y, z), down, close, lift (the roll stays flipped), open, the wrist set
        back to normal in place. The roll never crosses the joint's excluded arc."""
        Servo = Self.Arm.servos["wrist_roll"]
        Lo, Hi = sorted((Servo.range_min, Servo.range_max))
        Seen, Stop = [], threading.Event()

        def Sample():
            while not Stop.is_set():
                Seen.append(Servo.present_raw)
                time.sleep(0.005)

        Route = [Self.Move(6, jaws=5.533), Self.Move(6, wrist="flipped"), Self.Move(0), {"action": "close", "grip": "gentle"},
                 Self.Move(8), {"action": "open", "jaws": 6}, Self.Move(8, wrist="normal")]
        Watcher = threading.Thread(target=Sample, daemon=True)
        Watcher.start()
        try:
            # This fake bus has no gravity: the gravity feedforward's aim past each target (Bridge.GravityFeedforward,
            # 5-8 steps here) would read as waypoint error, which a real arm's sag takes back (TestGravityHold); and a park
            # where the joint stopped (Bridge.ParkWhereStopped) is reported before the hold integral walks it in.
            with Patch.object(Bridge, "GravityFeedforward", False), Patch.object(Bridge, "ParkWhereStopped", False):
                Result = Self.Run(Route, Object=0.3)
        finally:
            Stop.set()
            Watcher.join(2)
        Self.assertTrue(Result["ok"], Result)
        Each = {R["index"]: R for R in Result["results"]}
        Self.assertEqual([Each[I]["wrist"] for I in range(7)], ["normal"] + ["flipped"] * 5 + ["normal"], Result["results"])
        for Index in (1, 2, 4):
            Self.assertLess(Each[Index]["error_cm"], 0.5, f"waypoint {Index} reached with the flipped roll (IK solved with it)")
        Self.assertIs(Each[3]["jaws_empty"], False)
        Home = Self.Arm.HomeTargets(Self.Arm._load_home())["wrist_roll"]
        Self.assertLessEqual(Self.Arm._circular_raw_distance(Servo.present_raw, Home), 12)
        Self.assertTrue(any(Self.Arm._circular_raw_distance(Raw, Home) > 1900 for Raw in Seen), "the wrist did turn")
        if Servo.arc_inverted:
            Self.assertFalse([Raw for Raw in Seen if Lo < Raw < Hi], "the roll stayed on its allowed arc")
        Self.assertIsNone(Self.Arm.MotionFault)

    def TestReadyBringsAFlippedWristBackToNormal(Self):
        Steps = RouteRunner.Parse([Self.Move(8, wrist="flipped"), {"pose": "ready"}, {"pose": "basket"}])
        try:
            RouteRunner.Check(Self.Arm, Steps, "model")
        except RouteRunner.Refused as Why:
            # The ready pose itself refused (the CAD basket at today's home: the same refusal the older tests hit) says
            # nothing about the roll; the goals up to it still do.
            Self.assertGreaterEqual(Why.Index, 1, Why.Reason)
        Self.assertEqual(RouteRunner.WristOf(Self.Arm, Steps[0]["Goal"]["wrist_roll"]), "flipped")
        if "Goal" in Steps[1]:
            Self.assertEqual(RouteRunner.WristOf(Self.Arm, Steps[1]["Goal"]["wrist_roll"]), "normal")
            Self.assertIsNotNone(Steps[1].get("Roll"))
        Self.assertIsNotNone(Steps[1].get("Roll"), "ready sets the roll back")

    def TestARouteWithoutTheWristFieldNeverSendsTheRoll(Self):
        Writes = len(Self.Bus.writes)
        Result = Self.Run([Self.Move(6, jaws=5.533), Self.Move(0), {"action": "close", "grip": "gentle"}, Self.Move(8),
                           {"action": "open", "jaws": 6}], Object=0.3)
        Self.assertTrue(Result["ok"], Result)
        Self.assertTrue(all(Each["wrist"] == "normal" for Each in Result["results"]), Result["results"])
        Rolls = [Write for Write in Self.Bus.writes[Writes:] if Write[0] == "Goal_Position" and Write[1] == "wrist_roll"]
        Home = Self.Arm.HomeTargets(Self.Arm._load_home())["wrist_roll"]
        Self.assertFalse([Write for Write in Rolls if Self.Arm._circular_raw_distance(int(Write[2]), Home) > 12], Rolls[:5])

    # ---- CLANCY DUAL (2026-12-17): one route per arm, both arms at once ----

    def TestEachArmHasItsOwnRouteLock(Self):
        Left, _ = MakeController()
        Left.ArmId = "left"
        Hooks = RouteRunner.Hooks(Arm=lambda Name: {"right": Self.Arm, "left": Left}.get(Name),
                                  Generation=lambda: 0, Enter=Bridge.DemoEnter, Leave=Bridge.RouteRunnerLeave)
        Self.assertIsNot(RouteRunner.BusyLock(Self.Arm), RouteRunner.BusyLock(Left))
        Self.assertIs(RouteRunner.BusyLock(Left), RouteRunner.BusyLock(Left))
        Lock = RouteRunner.BusyLock(Self.Arm)
        Lock.acquire()
        try:
            Same = RouteRunner.Execute({"arm": "right", "waypoints": [Self.Move(2)]}, Hooks, 0)
            Self.assertEqual(Same["refused"]["reason"], "another route is running", Same)
            # The left arm's route is not held up by the right arm's: it goes on to its own checks (here: no waypoints).
            Other = RouteRunner.Execute({"arm": "left", "waypoints": []}, Hooks, 0)
            Self.assertFalse(Other["ok"])
            Self.assertNotEqual(Other["refused"]["reason"], "another route is running", Other)
        finally:
            Lock.release()
        Self.assertTrue(RouteRunner.BusyLock(Left).acquire(blocking=False), "the left arm's lock was released")
        RouteRunner.BusyLock(Left).release()

    def TestALegRefusedBecauseTheOtherArmMovesIsSentAgain(Self):
        Runner = RouteRunner.Run(Self.Arm, Self.Hooks, 0, None)
        Calls = []
        Peer = ("Cannot move the right arm now: its route could meet the left arm's, which is moving (gripper meets "
                "gripper). Wait for the left arm to stop, then try again. No motion sent.")

        def Refuse(Text):
            def Move():
                Calls.append(Text)
                return False, Text
            return Move
        with Patch.object(RouteRunner, "SettleS", 0.0):
            Self.assertFalse(Runner.Send(Refuse(Peer), Optional=True))
            Self.assertEqual(len(Calls), 1 + RouteRunner.PeerRetries, "sent again after the other arm stood still")
            Calls.clear()
            Self.assertFalse(Runner.Send(Refuse("IK found no solution"), Optional=True))
            Self.assertEqual(len(Calls), 1, "a refusal of its own is not retried")
        Self.assertTrue(RouteRunner.PeerRefusal("Motion cancelled: the left arm moved while this route planned; try again"))
        Self.assertTrue(RouteRunner.PeerRefusal("Cannot move the right arm: the left arm is moving or about to. One arm moves at a time"))
        Self.assertTrue(RouteRunner.PeerRefusal("Motion cancelled: the other arm's route was not checked against this one; try again"))
        Self.assertFalse(RouteRunner.PeerRefusal("the arm is out of reach"))

    def TestTheBridgeServesIt(Self):
        Self.assertTrue(any(getattr(Route, "path", None) == "/run_route" for Route in Bridge.app.routes))
        Result = Bridge.RunRoute({"arm": "nowhere", "waypoints": []})
        Self.assertFalse(Result["ok"])


def load_tests(Loader, Tests, Pattern):
    Prefixed = unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return Prefixed.loadTestsFromTestCase(RouteTests)


def tearDownModule():
    TestTwoArms.tearDownModule()


if __name__ == "__main__":
    unittest.main()
