"""The Qwen + Skills framework (SkillPolicy.py, SkillPlanner.py, SkillRunner.py, the bridge's lines): offline, on fake
motor buses (TestSafety's controller: the real planner and checks) and a stub policy server. No serial port, camera,
model or live bridge is touched.

Gate       a chunk past a joint limit, a jump, too much travel, outside the workspace box, from an unsure policy, on
           unseen input or a stale frame is refused; a policy goal past a limit is reported (within 3 deg it is trimmed to the limit).
Collision  a chunk the bridge's own route certification refuses (a solid where it goes) is dropped and hands back,
           signed off or dry.
Stop       Stop mid-chunk ends the run with the arm held and nothing more sent; the emergency stop and Hold end it too;
           other moves wait while it runs.
Fallback   low confidence, unseen input, Qwen's "planner", an unreadable or unsure plan: back to Base, nothing sent.
Sign-off   without Aaran's sign-off for this checkpoint the runner only runs dry (nothing sent); the sign-off is typed,
           local only, and tied to the checkpoint.
Speed      a skill's route runs at the skill speed cap whatever the throttle.
Units      raw -> policy units -> raw comes back to the same steps.
Target     the frame the policy is sent has the target's 3D box and a crosshair drawn where the calibration puts them,
           its words give the point, and without a calibration (or with AnnotateTarget off) the raw frame goes.
Reach      split reach (SkillReach.py): each skill's pre-pose stands the standoff from where contact begins; it is
           planned by the bridge and sent as the arm's own tip move, with every gate; out of reach or refused it hands
           back, nothing forced; a dry run plans it and sends nothing; off, a skill runs as before; the phases are timed.

Run:  python TestSkills.py
"""
import json
import os
import shutil
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

os.environ.setdefault("SO101_DEPTH_CAMERA", "0")
os.environ.setdefault("SO101_RECORDER", "0")
# What a policy call is sent is kept in the day's recording (SkillTargetView.Keep): the tests' goes here (git-ignored,
# emptied each run), never to captures/.
if "SO101_CAPTURES_ROOT" not in os.environ:
    os.environ["SO101_CAPTURES_ROOT"] = str(Path(__file__).resolve().parent / "TestArtifacts" / "SkillCaptures")
    shutil.rmtree(os.environ["SO101_CAPTURES_ROOT"], ignore_errors=True)

import numpy as np  # noqa: E402

import SkillPlanner  # noqa: E402
import SkillPolicy  # noqa: E402
import SkillReach  # noqa: E402
import SkillRunner  # noqa: E402
import SkillTargetView  # noqa: E402
import SpatialGrounding  # noqa: E402
import bridge_server as Bridge  # noqa: E402
from TestSafety import MakeController  # noqa: E402

Units = SkillPolicy.LoadUnits()
Workspace = SkillPolicy.LoadWorkspace()
Wide = {"default": {"x": [-100, 100], "y": [-100, 100], "z": [-100, 100], "reach": 200}}


def Present(Arm):
    return {Joint: int(Servo.present_raw) for Joint, Servo in Arm.servos.items()}


def Stance(Arm):
    """Stand the fake-bus arm at a pose well inside every limit and above the desk (the default pose sits near the
    elbow's end): a pose a pick could start from."""
    Angles = {"shoulder_pan": 0.0, "shoulder_lift": 20.0, "elbow_flex": -60.0, "wrist_flex": 40.0, "wrist_roll": -90.0}
    for Joint, Angle in Angles.items():
        Servo = Arm.servos[Joint]
        Raw = Arm._ik_raw_from_angle(Servo, Angle)
        Arm.bus.position[Joint] = Servo.present_raw = Servo.target_raw = Raw
    Servo = Arm.servos["gripper"]
    Arm.bus.position["gripper"] = Servo.present_raw = Servo.target_raw = Arm._fraction_to_raw(Servo, 0.6)
    Arm.refresh()


class StubServer:
    """The policy server's two answers, made up: /health with a checkpoint, /act with Actions(state) (policy units)."""

    def __init__(Self, Actions=None, Confidence=0.9, Ood=None, Sha="ckpt-test-1", Up=True):
        Self.Actions = Actions or (lambda State: [list(np.array(State) + np.array([0, 0, 0, 0.15 * Step, 0, 0])) for Step in range(1, 51)])
        Self.Confidence, Self.Ood, Self.Sha, Self.Up = Confidence, Ood or {}, Sha, Up
        Self.Asked = []

    def __call__(Self, Path_, Payload=None, TimeoutS=5.0, Url=None):
        Self.Asked.append(Path_)
        if not Self.Up:
            raise OSError("connection refused")
        if Path_ == "/health":
            return {"ok": True, "checkpoint_sha": Self.Sha, "model": "stub"}
        return {"ok": True, "actions": Self.Actions(Payload["state"]), "fps": 30, "confidence": Self.Confidence,
                "spread": 0.1, "ood": Self.Ood, "infer_ms": 7, "checkpoint_sha": Self.Sha}


def Skill(Server, Name="pick"):
    Policy = SkillPolicy.PolicyServer(Ask=Server)
    return SkillPolicy.VlaSkill(Name, "test", "Pick up the {object}.", Policy)


def Seen(Arm, Name="right"):
    return SkillPolicy.Observation(None, None, {Name: Present(Arm)}, "pick up the cup", time.time(), Jpeg=b"\xff\xd8jpeg",
                                   Target={"phrase": "cup"}, FrameTime=time.time())


def Proposal(Arm, Server, Name="right"):
    Each = Skill(Server)
    Each.Arm, Each.ArmName = Arm, Name
    return Each.Propose(Seen(Arm, Name))


def Plans(*Decisions):
    """A System 2 that answers these decisions in turn (then "done")."""
    Queue = list(Decisions)

    def Planner(Task, Frame, History, Arms, Holding, Model):
        Next = Queue.pop(0) if Queue else {"skill": "done"}
        return {"skill": "planner", "arm": "right", "object": "cup", "subtask": "", "target": {"phrase": "cup"}, "place": None,
                "hand_back": None, "model": "stub", **Next}
    return Planner


def MakeRunner(Arm, Server, Planner, SignedOff=True, Space=None):
    Skills = {"pick": Skill(Server), "place": Skill(Server, "place"), "push": Skill(Server, "push"),
              "close_gripper": SkillPolicy.Skills["close_gripper"], "open_gripper": SkillPolicy.Skills["open_gripper"],
              "hand_over": SkillPolicy.HandOver()}
    return SkillRunner.Runner(SkillRunner.Hooks(
        Arms=lambda: {"right": Arm}, Needs=lambda: [], Frame=lambda: {"seq": 1, "jpeg": b"\xff\xd8jpeg", "time": time.time()},
        Planner=Planner, Generation=Bridge.PreemptGeneration, Enter=Bridge.DemoEnter,
        SignOff=lambda: (SignedOff, "" if SignedOff else "no sign-off"), Skills=Skills, Workspace=lambda: Space or Wide))


def Finish(Runner, TimeoutS=20.0):
    End = time.monotonic() + TimeoutS
    while Runner.Busy() and time.monotonic() < End:
        time.sleep(0.02)
    return Runner.State()


def InstantMoves(Arm, Log):
    """The arm's checked moves, certified as always, then finished at once (the fake bus has no motors to wait for)."""
    Real = Arm.SendJointMotion

    def Send(Targets, Label, *Args, **Options):
        Ok, Text = Real(Targets, Label, *Args, **Options)
        Log.append((Label, Ok, Options.get("SpeedCap"), (Arm.MotionRoute or {}).get("SpeedCap")))
        if Ok:
            Token = Arm.LastRoute["Token"]
            Goal = (Options.get("Waypoints") or [Targets])[-1]
            Arm.StopMotion("test: the route is done")
            for Joint, Raw in Goal.items():
                Arm.bus.position[Joint] = Arm.servos[Joint].present_raw = Raw
            Arm.LastRoute = {"Token": Token, "Done": True}
        return Ok, Text
    return patch.object(Arm, "SendJointMotion", Send)


class UnitsTests(unittest.TestCase):
    def TestRawToPolicyAndBackIsTheSameSteps(Self):
        Arm, _ = MakeController()
        Stance(Arm)
        Raw = Present(Arm)
        Values = SkillPolicy.ToPolicy(Arm, Raw, Units)
        Back, Problems = SkillPolicy.FromPolicy(Arm, Values, Units)
        Self.assertEqual(Problems, [])
        for Joint in SkillPolicy.Joints:
            Self.assertLessEqual(abs(Arm._slider_track_pos(Arm.servos[Joint], Back[Joint]) - Arm._slider_track_pos(Arm.servos[Joint], Raw[Joint])), 2, Joint)

    def TestAPolicyGoalPastALimitIsReportedNotClamped(Self):
        Arm, _ = MakeController()
        Stance(Arm)
        Values = SkillPolicy.ToPolicy(Arm, Present(Arm), Units)
        Values[1] += 900 * Units["joints"]["shoulder_lift"]["sign"]   # far past either end
        Goal, Problems = SkillPolicy.FromPolicy(Arm, Values, Units)
        Self.assertTrue(any("shoulder_lift" in Why and "outside its limits" in Why for Why in Problems), Problems)
        # 2026-11-18: an elbow resting at its folded limit, the policy 1 deg past it: trimmed to the limit, not refused.
        Servo, Map = Arm.servos["elbow_flex"], Units["joints"]["elbow_flex"]
        Ends = sorted((Arm._ik_angle_from_raw(Servo, Servo.range_min), Arm._ik_angle_from_raw(Servo, Servo.range_max)))
        Values = SkillPolicy.ToPolicy(Arm, Present(Arm), Units)
        Values[2] = Map["sign"] * (Ends[0] - 1.0 - Map["zero_deg"]) * Map["units_per_deg"] + Map.get("zero_units", 0.0)
        Goal, Problems = SkillPolicy.FromPolicy(Arm, Values, Units)
        Self.assertEqual(Problems, [])
        Self.assertTrue(Arm._contains_raw(Servo, Goal["elbow_flex"]), "trimmed inside its limits")
        Values = SkillPolicy.ToPolicy(Arm, Present(Arm), Units)
        Values[0] = float("nan")
        Self.assertIn("shoulder_pan", SkillPolicy.FromPolicy(Arm, Values, Units)[1][0])


class GateTests(unittest.TestCase):
    def setUp(Self):
        Self.Arm, Self.Bus = MakeController()
        Stance(Self.Arm)

    def Check(Self, Goals, Space=None, **Options):
        return SkillPolicy.CheckChunk(SkillPolicy.SkillProposal("pick", "right", Goals, **Options), Self.Arm, Space)

    def TestASmallChunkInsideEverythingPasses(Self):
        Start = Present(Self.Arm)
        Goals = [{**Start, "wrist_flex": Start["wrist_flex"] + 20 * Step} for Step in range(1, 4)]
        Self.assertEqual(Self.Check(Goals, Workspace), [])
        Proposed = Proposal(Self.Arm, StubServer())
        Self.assertEqual(Proposed.Problems, [])
        Self.assertEqual(SkillPolicy.CheckChunk(Proposed, Self.Arm, Workspace), [])

    def TestAnOutOfLimitChunkIsRefused(Self):
        Start = Present(Self.Arm)
        Pan = Self.Arm.servos["shoulder_pan"]
        Outside = next(Raw for Raw in range(0, 4096, 8) if not Self.Arm._contains_raw(Pan, Raw))
        Problems = Self.Check([{**Start, "shoulder_pan": Outside}])
        Self.assertTrue(any("outside its limits" in Why for Why in Problems), Problems)
        # From the policy: a goal past the elbow's end comes back as a problem, and the gate refuses the chunk.
        Server = StubServer(Actions=lambda State: [list(np.array(State) + np.array([0, 0, 400.0 * Units["joints"]["elbow_flex"]["sign"], 0, 0, 0]))] * 50)
        Proposed = Proposal(Self.Arm, Server)
        Self.assertTrue(any("elbow_flex" in Why for Why in Proposed.Problems), Proposed.Problems)
        Self.assertTrue(SkillPolicy.CheckChunk(Proposed, Self.Arm, Workspace))

    def TestJumpsTravelAndShapeAreRefused(Self):
        Start = Present(Self.Arm)
        Self.assertIn("jumps", Self.Check([{**Start, "wrist_flex": Start["wrist_flex"] + 300}])[0])
        # The first goal may lead the arm a little more (the leader arm's lead in the open data); later steps may not.
        Lead = [{**Start, "wrist_flex": Start["wrist_flex"] + 200}, {**Start, "wrist_flex": Start["wrist_flex"] + 240}]
        Self.assertEqual(Self.Check(Lead), [])
        Self.assertIn("goal 2", " ".join(Self.Check(Lead + [{**Start, "wrist_flex": Start["wrist_flex"] + 330}])))
        Far = [{**Start, "wrist_flex": Start["wrist_flex"] + 55 * Step} for Step in range(1, 9)]
        Self.assertTrue(any("travels" in Why or "outside" in Why for Why in Self.Check(Far)), Self.Check(Far))
        Self.assertIn("no goals", Self.Check([]))
        Self.assertIn("goals in one chunk", " ".join(Self.Check([Start] * 51)))
        Self.assertIn("unknown joints", Self.Check([{"elbow": 2000}])[0])
        Self.assertIn("whole servo step", Self.Check([{**Start, "gripper": 900.5}])[0])

    def TestTheWorkspaceBoxRefusesAToolPointOutsideIt(Self):
        Start = Present(Self.Arm)
        Tip = SkillPolicy.TipOf(Self.Arm, Start)
        Self.assertIsNone(SkillPolicy.OutsideWorkspace(Tip, Workspace["Right"]), f"the stance's tip {Tip} is in the box")
        Tight = {"default": {"x": [-100, 100], "y": [-100, 100], "z": [Tip[2] + 1.0 + SkillPolicy.FloorSlackCm, 100], "reach": 200}}
        Problems = Self.Check([{**Start, "wrist_flex": Start["wrist_flex"] + 10}], Tight)
        Self.assertIn("outside the skill workspace", Problems[0])

    def TestAnUnsurePolicyUnseenInputAndAStaleFrameAreRefused(Self):
        Self.assertIn("unsure", " ".join(SkillPolicy.CheckChunk(Proposal(Self.Arm, StubServer(Confidence=0.2)), Self.Arm, Workspace)))
        Self.assertIn("standard deviations", " ".join(Proposal(Self.Arm, StubServer(Ood={"state_z": 9.0})).Problems))
        Self.assertIn("unlike the training data", " ".join(Proposal(Self.Arm, StubServer(Ood={"image": "too dark"})).Problems))
        Old = SkillPolicy.SkillProposal("pick", "right", [Present(Self.Arm)], Extra={"frame_time": time.time() - SkillPolicy.FrameMaxAgeS - 1})
        Self.assertIn("old", " ".join(SkillPolicy.CheckChunk(Old, Self.Arm)))

    def TestAVlaChunkPastTheTravelLimitIsCutNotSent(Self):
        Server = StubServer(Actions=lambda State: [list(np.array(State) + np.array([0, 0, 0, 3.0 * Units["joints"]["wrist_flex"]["sign"] * Step, 0, 0]))
                                                   for Step in range(1, 51)])
        Proposed = Proposal(Self.Arm, Server)
        Self.assertLess(len(Proposed.Goals), SkillPolicy.ExecuteActions, "cut short")
        Self.assertIn("cut at the travel or step limit", Proposed.Note)
        Self.assertEqual(SkillPolicy.CheckChunk(Proposed, Self.Arm, Workspace), [])

    def TestAVlaChunkIsCutBeforeAJumpAndTheJumpIsNeverSent(Self):
        Sign = Units["joints"]["wrist_flex"]["sign"]
        PerDeg = Units["joints"]["wrist_flex"]["units_per_deg"]
        Start = Present(Self.Arm)
        # 2 degrees a step, then a 30 degree jump at the 6th action: smoothing spreads it (8 degree steps), still a jump.
        Server = StubServer(Actions=lambda State: [list(np.array(State) + np.array([0, 0, 0, Sign * PerDeg * (2.0 * Step + (30.0 if Step >= 6 else 0)), 0, 0]))
                                                   for Step in range(1, 51)])
        Proposed = Proposal(Self.Arm, Server)
        Self.assertLessEqual(len(Proposed.Goals), 5, Proposed.Note)
        Self.assertGreaterEqual(len(Proposed.Goals), 1, Proposed.Note)
        Self.assertEqual(SkillPolicy.CheckChunk(Proposed, Self.Arm, Workspace), [])
        Before = Start
        for Goal in Proposed.Goals:
            Self.assertLessEqual(abs(Goal["wrist_flex"] - Before["wrist_flex"]), SkillPolicy.FirstStepRaw if Before is Start else SkillPolicy.MaxStepRaw)
            Before = Goal
        # The gate itself still refuses the jump when a chunk carries one.
        Whole = SkillPolicy.SkillProposal("pick", "right", SkillPolicy.Truncate(Proposed.Goals, Self.Arm) + [
            {**Proposed.Goals[-1], "wrist_flex": Proposed.Goals[-1]["wrist_flex"] + 3 * SkillPolicy.MaxStepRaw}])
        Self.assertIn("jumps", " ".join(SkillPolicy.CheckChunk(Whole, Self.Arm, Workspace)))

    def TestThinningKeepsEveryStepSmall(Self):
        Start = Present(Self.Arm)
        Goals = [{**Start, "wrist_flex": Start["wrist_flex"] + 4 * Step} for Step in range(1, 25)]
        Kept = SkillRunner.Thin(Goals, Self.Arm)
        Self.assertLess(len(Kept), len(Goals))
        Self.assertEqual(Kept[-1], Goals[-1])
        Before = Start
        for Goal in Kept:
            Self.assertLessEqual(abs(Goal["wrist_flex"] - Before["wrist_flex"]), SkillPolicy.MaxStepRaw)
            Before = Goal


class RunnerTests(unittest.TestCase):
    def setUp(Self):
        Self.Arm, Self.Bus = MakeController()
        Stance(Self.Arm)

    def TestASignedOffPickRunsThroughTheBridgeAtTheSkillSpeedCap(Self):
        Log = []
        # The policy closes the jaws on its second chunk, then stands still: Qwen is asked again and says done.
        Calls = {"n": 0}

        def Actions(State):
            Calls["n"] += 1
            Move = np.array([0, 0, 0, 0.15, 0, 0]) if Calls["n"] == 1 else np.zeros(6)
            Out = [list(np.array(State) + Move * Step) for Step in range(1, 51)]
            if Calls["n"] == 2:
                Out = [[*Each[:5], 0.0] for Each in Out]
            return Out
        Runner = MakeRunner(Self.Arm, StubServer(Actions=Actions), Plans({"skill": "pick"}, {"skill": "done"}))
        with InstantMoves(Self.Arm, Log), patch.object(Self.Arm, "move_servo", lambda *A, **K: (Log.append(("jaws", K.get("Grip"), K.get("SpeedCap"))) or Self.Arm.LastRoute.update(Token="j", Done=True) or (True, "ok"))):
            Self.Arm.LastRoute = {"Token": "j", "Done": True}
            Ok, Text = Runner.Command({"type": "skill", "action": "start", "task": "pick up the cup"})
            Self.assertTrue(Ok, Text)
            State = Finish(Runner)
        Self.assertEqual(State["state"], "done", State)
        Routes = [Each for Each in Log if Each[0] != "jaws"]
        Self.assertTrue(Routes and all(Each[1] for Each in Routes), Log)
        Self.assertTrue(all(Each[2] == SkillPolicy.SpeedCapPercent == Each[3] for Each in Routes), Log)
        Self.assertIn(("jaws", "normal", SkillPolicy.SpeedCapPercent), Log)
        Self.assertTrue(any(Entry["stage"] == "system1" for Entry in State["timings"]))
        # The app's chunk log: the first chunk was sent, the second closed the jaws.
        Self.assertEqual(State["chunk_log"][0]["outcome"], "sent", State["chunk_log"])
        Self.assertIn("closed", [Each["jaws"] for Each in State["chunk_log"]], State["chunk_log"])

    def TestACollidingChunkIsDroppedAndHandsBack(Self):
        # A solid where the gripper is: the bridge's route certification refuses the chunk's route.
        import arm_geometry
        Tip = arm_geometry.forward_tip_position(Self.Arm.arm_geometry, Self.Arm._current_ik_angles())
        Here = np.array([Tip["x"], Tip["y"], Tip["z"]])
        Self.Arm.DemoSolids = [{"label": "the test solid", "bounds": [(Here - 25).tolist(), (Here + 25).tolist()]}]
        for SignedOff in (True, False):
            Runner = MakeRunner(Self.Arm, StubServer(), Plans({"skill": "pick"}), SignedOff=SignedOff)
            Ok, Text = Runner.Command({"type": "skill", "action": "start", "task": "pick up the cup"})
            Self.assertTrue(Ok, Text)
            State = Finish(Runner)
            Self.assertEqual(State["state"], "handed_back", State)
            Self.assertIn("the test solid", State["hand_back"])
            Self.assertIsNone(Self.Arm.MotionRoute, "nothing moves")
            Self.assertFalse(State["moved"])

    def TestStopMidChunkEndsTheRunAndHoldsTheArm(Self):
        Runner = MakeRunner(Self.Arm, StubServer(), Plans({"skill": "pick"}))
        Ok, Text = Runner.Command({"type": "skill", "action": "start", "task": "pick up the cup"})
        Self.assertTrue(Ok, Text)
        End = time.monotonic() + 20
        # Wait for the route to run AND be recorded: the runner notes a chunk as sent once SendJointMotion returns, and
        # the route is already in progress inside that call (under load the test saw the gap: 2026-11-18).
        while not (Self.Arm.MotionInProgress() and Runner.Sent) and Runner.Busy() and time.monotonic() < End:
            time.sleep(0.01)
        Self.assertTrue(Self.Arm.MotionInProgress(), f"the first chunk's route runs: {Runner.State()}")
        Sent = len(Runner.Sent)
        Self.assertGreaterEqual(Sent, 1)
        # The page's Stop, as the bridge's queue runs it: the preempt generation moves on, then the arms stop.
        Bridge.BumpPreemptGeneration()
        with patch.object(Bridge, "controller", Self.Arm), patch.dict(Bridge.SecondArms, {}, clear=True):
            Ok, Text = Bridge.RunArmCommand({"type": "stop_motion"})
        Self.assertTrue(Ok, Text)
        State = Finish(Runner)
        Self.assertEqual(State["state"], "stopped", State)
        Self.assertFalse(Self.Arm.MotionInProgress())
        Self.assertEqual(len(Runner.Sent), Sent, "nothing sent after the Stop")

    def TestAChunkWaitsOutAHoldReArmInsteadOfHandingBack(Self):
        # 2026-11-20 02:47: chunk 1's route ended, the elbow's hold re-armed (a short stream back to its hold point), and
        # chunk 2 sent then was refused ("Wait for this motion to finish"). Each route here ends with such a re-arm that
        # clears 1.5 s later: every chunk must still go through.
        Log = []
        Real = Self.Arm.SendJointMotion

        def Send(Targets, Label, *Args, **Options):
            Ok, Text = Real(Targets, Label, *Args, **Options)
            Log.append((Label, Ok))
            if Ok:
                Token = Self.Arm.LastRoute["Token"]
                Goal = (Options.get("Waypoints") or [Targets])[-1]
                Self.Arm.StopMotion("test: the route is done")
                for Joint, Raw in Goal.items():
                    Self.Arm.bus.position[Joint] = Self.Arm.servos[Joint].present_raw = Raw
                Self.Arm.LastRoute = {"Token": Token, "Done": True}
                Elbow = Self.Arm.servos["elbow_flex"]
                Self.Arm.MotionInProgress = lambda: False  # the route is over as far as Wait is concerned
                Elbow.command_raw = Elbow.target_raw
                # 14 steps off its hold point, as at 02:47: too far for HoldIfNearlyThere to stop it and go on
                Self.Arm.bus.position["elbow_flex"] = Elbow.present_raw = (Elbow.target_raw + Bridge.MOTION_HANDOFF_NEAR_RAW + 4) % Bridge.RESOLUTION

                def Clear():
                    time.sleep(1.5)
                    Self.Arm.bus.position["elbow_flex"] = Elbow.present_raw = Elbow.target_raw
                    Elbow.command_raw = None
                threading.Thread(target=Clear, daemon=True).start()
            return Ok, Text
        Runner = MakeRunner(Self.Arm, StubServer(), Plans({"skill": "pick"}))
        with patch.object(Self.Arm, "SendJointMotion", Send):
            Runner.Command({"type": "skill", "action": "start", "task": "pick up the cup"})
            End = time.monotonic() + 20
            while len(Log) < 3 and Runner.Busy() and time.monotonic() < End:
                time.sleep(0.02)
            Runner.Command({"type": "skill", "action": "stop"})
            State = Finish(Runner)
        Self.assertGreaterEqual(len(Log), 3, State)
        Self.assertTrue(all(Ok for _, Ok in Log), Log)
        Self.assertNotIn("Wait for this motion", str(State.get("hand_back")), State)

    def TestLowConfidenceAndUnseenInputFallBackWithNothingSent(Self):
        for Server, Words in ((StubServer(Confidence=0.1), "unsure"), (StubServer(Ood={"state_z": 12.0}), "standard deviations")):
            Runner = MakeRunner(Self.Arm, Server, Plans({"skill": "pick"}))
            Runner.Command({"type": "skill", "action": "start", "task": "pick up the cup"})
            State = Finish(Runner)
            Self.assertEqual(State["state"], "handed_back")
            Self.assertIn(Words, State["hand_back"])
            Self.assertEqual(Runner.Sent, [])

    def TestQwensPlannerOrADownServerHandsBack(Self):
        Runner = MakeRunner(Self.Arm, StubServer(), Plans({"skill": "planner", "hand_back": "Qwen chose the planner for this step"}))
        Runner.Command({"type": "skill", "action": "start", "task": "fold the towel"})
        Self.assertIn("planner", Finish(Runner)["hand_back"])
        Runner = MakeRunner(Self.Arm, StubServer(Up=False), Plans({"skill": "pick"}))
        Runner.Command({"type": "skill", "action": "start", "task": "pick up the cup"})
        Self.assertIn("not ready", Finish(Runner)["hand_back"])
        Runner = MakeRunner(Self.Arm, StubServer(), Plans({"skill": "hand_over"}))
        Runner.Command({"type": "skill", "action": "start", "task": "hand it over"})
        Self.assertIn("not ready", Finish(Runner)["hand_back"])

    def TestWithoutTheSignOffItOnlyRunsDry(Self):
        Runner = MakeRunner(Self.Arm, StubServer(), Plans({"skill": "pick"}), SignedOff=False)
        Ok, Text = Runner.Command({"type": "skill", "action": "start", "task": "pick up the cup"})
        Self.assertIn("dry", Text)
        State = Finish(Runner)
        Self.assertEqual(State["state"], "dry_run", State)
        Self.assertTrue(State["dry_run"])
        Self.assertEqual(Runner.Sent, [])
        Self.assertIsNone(Self.Arm.MotionRoute)
        Self.assertTrue(any(Entry["stage"] == "certify" for Entry in State["timings"]), "the route was still certified")

    def TestTheStateCarriesThePlanEachChunkAndTheLiveArmForTheApp(Self):
        # The app's skills card (the module's note): System 2's decision, each chunk with its confidence, spread, unseen-
        # input signs, inference time and what became of it, the phase's start, the bridge's clock and the live arm.
        Target = {"phrase": "cup", "grid": [480, 470], "pixel": [614.4, 338.4], "confidence": 0.91, "depth_cm": 41.2,
                  "display_cm": None, "camera_cm": [1.0, 2.0, 41.2], "lift_error": None}
        Before = time.time()
        Runner = MakeRunner(Self.Arm, StubServer(Ood={"state_z": 1.4, "image": ""}), Plans({"skill": "pick", "target": Target,
                                                                                            "duration_ms": 2750, "model": "qwen-pointer"}), SignedOff=False)
        Ok, Text = Runner.Command({"type": "skill", "action": "start", "task": "pick up the cup"})
        Self.assertTrue(Ok, Text)
        State = Finish(Runner)
        Self.assertEqual(State["state"], "dry_run", State)
        Plan = State["plan"]
        Self.assertEqual([Plan["skill"], Plan["arm"], Plan["object"], Plan["model"], Plan["pointer_ms"]], ["pick", "right", "cup", "qwen-pointer", 2750])
        Self.assertEqual([Plan["target"]["pixel"], Plan["target"]["grid"], Plan["target"]["confidence"], Plan["target"]["depth_cm"]],
                         [[614.4, 338.4], [480, 470], 0.91, 41.2])
        Self.assertIsNone(Plan["place"])
        Self.assertIsInstance(Plan["ms"], int)
        [Chunk] = State["chunk_log"]
        Self.assertEqual([Chunk["skill"], Chunk["n"], Chunk["outcome"], Chunk["confidence"], Chunk["spread"], Chunk["infer_ms"], Chunk["checkpoint_sha"]],
                         ["pick", 1, "certified", 0.9, 0.1, 7, "ckpt-test-1"])
        Self.assertEqual(Chunk["ood"], {"state_z": 1.4, "image": ""})
        Self.assertGreater(Chunk["goals"], 0)
        Self.assertTrue(0 < Chunk["waypoints"] <= Chunk["goals"], Chunk)
        Self.assertGreaterEqual(State["now"], State["phase_at"])
        Self.assertGreaterEqual(State["phase_at"], Before)
        Self.assertGreaterEqual(State["step_at"], Before)
        Self.assertIsNone(State["live"], "nothing live once the run ended")
        # A chunk the gate drops says so and why; a new run starts with an empty log.
        Runner = MakeRunner(Self.Arm, StubServer(Confidence=0.1), Plans({"skill": "pick"}))
        Runner.Command({"type": "skill", "action": "start", "task": "pick up the cup"})
        State = Finish(Runner)
        Self.assertEqual([Each["outcome"] for Each in State["chunk_log"]], ["dropped"])
        Self.assertIn("unsure", State["chunk_log"][0]["why"])
        # Live: the running arm's tool point to the target and the pre-pose (its model frame), and the jaws' opening.
        Tip = SkillPolicy.TipOf(Self.Arm, {})
        Runner.LiveArm, Runner.LiveTarget, Runner.LivePrePose = Self.Arm, Tip + np.array([3.0, 4.0, 0.0]), Tip
        Live = Runner.Live()
        Self.assertEqual([Live["to_target_cm"], Live["to_pre_pose_cm"]], [5.0, 0.0])
        Self.assertAlmostEqual(Live["gripper"], 0.6, delta=0.02)
        Self.assertFalse(Live["grasp_hold"])
        with patch.object(Runner, "Busy", lambda: True):
            Self.assertEqual(Runner.State()["live"]["to_target_cm"], 5.0, "the state carries it while a run is under way")
        Runner.LiveTarget = None
        Self.assertIsNone(Runner.Live()["to_target_cm"], "no 3D target: no distance")
        Runner.LiveArm = SimpleNamespace(servos={})
        Self.assertIsNone(Runner.Live(), "an arm that cannot be read never fails the state")

    def TestQueuedMessagesReachTheNextPlanningStepAndMoveNothing(Self):
        # The app's queued messages (lib/QueuedMessages.ts): sent while the run waits for its frame, told to System 2 at the
        # step it plans next, in order, then said again as earlier ones; a removed one is not told; nothing is sent by a note.
        Asked, Gate = [], threading.Event()

        def Planner(Task, Frame, History, Arms, Holding, Model):
            Asked.append(Task)
            return {"skill": "planner", "arm": "right", "object": "", "subtask": "", "target": None, "place": None,
                    "hand_back": None, "model": "stub", **({"skill": "open_gripper"} if len(Asked) == 1 else {"skill": "done"})}
        Runner = MakeRunner(Self.Arm, StubServer(), Planner, SignedOff=False)
        Frames = {"n": 0}

        def Frame():
            Frames["n"] += 1
            if Frames["n"] == 1:
                Gate.wait(10)
            return {"seq": 1, "jpeg": b"\xff\xd8jpeg", "time": time.time()}
        Runner.Hooks.Frame = Frame
        Self.assertEqual(Runner.Command({"type": "skill", "action": "notes", "notes": [{"id": 1, "text": "x"}]})[0], False,
                         "no run: nothing takes a note")
        Ok, Text = Runner.Command({"type": "skill", "action": "start", "task": "open the gripper"})
        Self.assertTrue(Ok, Text)
        Ok, Text = Runner.Command({"type": "skill", "action": "notes", "notes": [{"id": 4, "text": "use the left one"},
                                                                                 {"id": 5, "text": "then stop"}, {"id": 6, "text": "oops"}]})
        Self.assertTrue(Ok, Text)
        Ok, Text = Runner.Command({"type": "skill", "action": "notes", "notes": [{"id": 4, "text": "use the left one"}, {"id": 5, "text": "then stop"}]})
        Self.assertEqual((Ok, Text), (True, "2 messages wait for the skill planner"))
        Self.assertEqual(Runner.State()["notes_waiting"], 2)
        for Bad in ([{"id": "4", "text": "a"}], [{"id": 7, "text": ""}], [{"id": 7, "text": "a" * 301}], [{"id": N, "text": "a"} for N in range(9)], "words"):
            Self.assertFalse(Runner.Command({"type": "skill", "action": "notes", "notes": Bad})[0], Bad)
        Gate.set()
        State = Finish(Runner)
        Self.assertEqual(State["state"], "dry_run", State)
        Self.assertEqual(Asked[0].splitlines()[0], "open the gripper")
        Self.assertIn('The user said during the task (new since the last step, in order): "use the left one", then "then stop".', Asked[0])
        Self.assertIn("latest instructions", Asked[0])
        Self.assertNotIn("oops", Asked[0])
        Self.assertEqual(State["notes_told"], [4, 5])
        Self.assertEqual(State["notes_waiting"], 0)
        Self.assertEqual(Runner.Sent, [], "a dry run, and a note sends nothing")
        # The next step tells them again, as earlier ones; one told already is not told twice.
        Self.assertEqual(SkillRunner.WithNotes("t", [], ["a"]).splitlines()[1], 'Earlier in this task the user said: "a".')
        Self.assertEqual(SkillRunner.WithNotes("t", [], []), "t")
        Runner.NotesTold = [{"id": 4, "text": "use the left one"}]
        with patch.object(Runner, "Busy", lambda: True):
            Self.assertEqual(Runner.TakeNotes([{"id": 4, "text": "use the left one"}, {"id": 9, "text": "faster"}])[1], "1 message waits for the skill planner")
            Told = Runner.PlannerTask("t")
        Self.assertIn('(new since the last step, in order): "faster".', Told)
        Self.assertIn('Earlier in this task the user said: "use the left one".', Told)
        # A new run starts with none.
        Gate.set()
        Runner.Command({"type": "skill", "action": "start", "task": "open the gripper"})
        Self.assertEqual(Finish(Runner)["notes_told"], [])


class PlannerTests(unittest.TestCase):
    Pin = {"seq": 3, "depth_mm": np.full((48, 64), 600, np.uint16)}
    Intrinsics = {"fx": 60.0, "fy": 60.0, "cx": 32.0, "cy": 24.0, "width": 64, "height": 48}

    def Decide(Self, Reply):
        return SkillPlanner.Decide("pick up the cup", "data:image/jpeg;base64,AA", Self.Pin, Self.Intrinsics, False, None, [],
                                   ["right", "left"], {"right": False, "left": False}, "stub",
                                   Chat=lambda Model, Text, Image: (Reply, {}))

    def TestAPlanIsReadAndLiftedOrHandedBack(Self):
        Good = Self.Decide('{"skill": "pick", "arm": "right", "object": "cup", "subtask": "pick up the cup", '
                           '"target": {"point": [500, 500], "confidence": 0.9}, "place": null}')
        Self.assertIsNone(Good["hand_back"], Good)
        Self.assertEqual(Good["skill"], "pick")
        Self.assertAlmostEqual(Good["target"]["depth_cm"], 60.0, delta=1.0)
        Self.assertIn("not the JSON", Self.Decide("I would pick the cup")["hand_back"])
        Self.assertIn("unsure", Self.Decide('{"skill": "pick", "arm": "right", "target": {"point": [5, 5], "confidence": 0.2}}')["hand_back"])
        Self.assertIn("planner", Self.Decide('{"skill": "planner", "arm": "right"}')["hand_back"])
        Self.assertIn("no target", Self.Decide('{"skill": "push", "arm": "right", "target": null}')["hand_back"])
        Self.assertIn("unknown arm", Self.Decide('{"skill": "pick", "arm": "middle"}')["hand_back"])
        Self.assertIsNone(Self.Decide('{"skill": "done"}')["hand_back"])

    def TestThePointerIsAskedWhenOllamaHasIt(Self):
        Self.assertEqual(SkillPlanner.ChooseModel("qwen3.8:27b", lambda: ["qwen3.8:27b", "clancy-pointer:27b"]), "clancy-pointer:27b")
        Self.assertEqual(SkillPlanner.ChooseModel("qwen3.8:27b", lambda: ["qwen3.8:27b"]), "qwen3.8:27b")


class SignOffTests(unittest.TestCase):
    def TestTheSignOffIsTypedAndTiedToTheCheckpoint(Self):
        with tempfile.TemporaryDirectory() as Folder:
            Flag = Path(Folder) / "SkillSignOff.json"
            Self.assertFalse(SkillPolicy.SignedOff("abc", Flag)[0])
            Self.assertFalse(SkillPolicy.SignOff("abc", "yes", Flag)[0])
            Self.assertFalse(SkillPolicy.SignOff("", SkillPolicy.SignOffPhrase, Flag)[0])
            Self.assertTrue(SkillPolicy.SignOff("abc", SkillPolicy.SignOffPhrase, Flag)[0])
            Self.assertTrue(SkillPolicy.SignedOff("abc", Flag)[0])
            Self.assertFalse(SkillPolicy.SignedOff("def", Flag)[0], "another checkpoint needs its own sign-off")
            SkillPolicy.WithdrawSignOff(Flag)
            Self.assertFalse(SkillPolicy.SignedOff("abc", Flag)[0])

    def TestTheBridgeTakesItFromThisPcOnlyAndNoneIsCommitted(Self):
        Ok, Text = Bridge.RunArmCommand({"type": "skill", "action": "sign_off", "phrase": SkillPolicy.SignOffPhrase}, "password")
        Self.assertFalse(Ok)
        Self.assertIn("this PC only", Text)
        Ignore = (Path(__file__).resolve().parents[1] / ".gitignore").read_text(encoding="utf-8")
        Self.assertIn("back end/SkillSignOff.json", Ignore)
        Self.assertFalse(SkillPolicy.SignOffPath.exists() and os.environ.get("CI"), "no sign-off ships")


class BridgeTests(unittest.TestCase):
    def setUp(Self):
        Self.Arm, Self.Bus = MakeController()
        for Patcher in (patch.object(Bridge, "controller", Self.Arm), patch.dict(Bridge.SecondArms, {}, clear=True)):
            Patcher.start()
            Self.addCleanup(Patcher.stop)

    def TestTheStateSaysWhatItNeedsAndItRefusesUntilThen(Self):
        with patch.object(SkillPolicy.Server, "Health", lambda *A, **K: (None, "start the skill policy server")):
            State = Bridge.StateMessage()["skills"]
            Self.assertEqual(State["version"], SkillRunner.Version)
            Self.assertFalse(State["signed_off"])
            Self.assertTrue(any("policy server" in Need for Need in State["needs"]), State["needs"])
            Ok, Text = Bridge.RunArmCommand({"type": "skill", "action": "start", "task": "pick up the cup"})
            Self.assertFalse(Ok)
            Self.assertIn("cannot run yet", Text)
            Self.assertFalse(Bridge.SkillRun.Busy())

    def TestWhileItRunsOtherMovesWaitAndStopHoldAndTheEmergencyStopEndIt(Self):
        Self.assertTrue(Bridge.Preempts({"type": "skill", "action": "stop"}))
        with patch.object(Bridge.SkillRun, "Busy", lambda: True), patch.object(Bridge.SkillRun, "Cancel") as Cancel:
            Ok, Text = Bridge.RunArmCommand({"type": "move_servo", "name": "elbow_flex", "raw": 2000})
            Self.assertFalse(Ok)
            Self.assertIn("A skill run is under way", Text)
            Self.assertFalse(Bridge.RunArmCommand({"type": "go_home"})[0])
            Ok, Text = Bridge.RunArmCommand({"type": "stop_motion"})
            Self.assertTrue(Ok, Text)
            Cancel.assert_called()
            Cancel.reset_mock()
            Bridge.RunArmCommand({"type": "toggle_torque", "enable": True})
            Cancel.assert_called()
            Cancel.reset_mock()
            Bridge.EmergencyStopAll()
            Cancel.assert_called_with("the emergency stop")

    def TestTheSkillSpeedCapHoldsWhateverTheThrottle(Self):
        Stance(Self.Arm)
        Self.Arm.SetMotionSpeed(100)
        Start = Present(Self.Arm)
        Ok, Text = Self.Arm.SendJointMotion({"wrist_flex": Start["wrist_flex"] + 40}, "test", SpeedCap=SkillPolicy.SpeedCapPercent)
        Self.assertTrue(Ok, Text)
        Self.assertEqual(Self.Arm.ActiveMotionSpeedPercent(), SkillPolicy.SpeedCapPercent)
        Self.Arm.StopMotion("test")
        Ok, Text = Self.Arm.SendJointMotion({"wrist_flex": Start["wrist_flex"] + 40}, "test")
        Self.assertTrue(Ok, Text)
        Self.assertEqual(Self.Arm.ActiveMotionSpeedPercent(), 100, "other moves keep the throttle")
        Self.Arm.StopMotion("test")
        # The jaws' own move (move_servo) carries the cap too.
        Jaws = Self.Arm.servos["gripper"]
        Ok, Text = Self.Arm.move_servo("gripper", Self.Arm._fraction_to_raw(Jaws, 0.3), Grip="normal", SpeedCap=SkillPolicy.SpeedCapPercent)
        Self.assertTrue(Ok, Text)
        Self.assertEqual(Self.Arm.ActiveMotionSpeedPercent(), SkillPolicy.SpeedCapPercent)
        Self.Arm.StopMotion("test")


class SmoothTests(unittest.TestCase):
    def TestSmoothingCalmsAWobbleKeepsALineAndKeepsTheShape(Self):
        Line = np.cumsum(np.ones((50, 6)) * 2.0, axis=0)
        Smoothed = SkillPolicy.SmoothChunk(Line, 5)
        Self.assertEqual(Smoothed.shape, Line.shape)
        Self.assertTrue(np.allclose(Smoothed[2:-2], Line[2:-2]), "a straight line stays where it is")
        Wobbly = Line + np.where(np.arange(50) % 2, 6.0, -6.0)[:, None]
        Self.assertLess(np.abs(np.diff(SkillPolicy.SmoothChunk(Wobbly, 5), axis=0)).max(), np.abs(np.diff(Wobbly, axis=0)).max() / 3)
        Self.assertTrue(np.array_equal(SkillPolicy.SmoothChunk(Line, 1), Line))

    def TestAWobblyChunkRunsLongerAndWhatRunsIsWhatTheGateChecked(Self):
        Arm, Bus = MakeController()
        Stance(Arm)
        Sign = Units["joints"]["wrist_flex"]["sign"]
        PerDeg = Units["joints"]["wrist_flex"]["units_per_deg"]
        # 1 degree a step with a 7 degree wobble: raw, the second action already jumps 14 degrees.
        Server = StubServer(Actions=lambda State: [list(np.array(State) + np.array([0, 0, 0, Sign * PerDeg * (1.0 * Step + (3.5 if Step % 2 else -3.5)), 0, 0]))
                                                   for Step in range(1, 51)])
        Proposed = Proposal(Arm, Server)
        Self.assertGreaterEqual(len(Proposed.Goals), 10, Proposed.Note)
        Self.assertEqual(SkillPolicy.CheckChunk(Proposed, Arm, Workspace), [])


# A camera as the bridge hands it to a skill (bridge_server.SkillFrame's "camera"): the 2026-11-19 fit of Clancy's depth
# camera and its factory intrinsics, fixed here so the tests do not follow the live camera_calibration.json.
ViewModel = {"type": "pinhole_depth_v1", "rvec": [2.292021920346226, -0.18007515166035465, 0.07718797468877481],
             "tvec": [1.31605840390587, 23.769663370800167, 25.940432591983576], "mirror_x": True, "image_size": [1280, 720],
             "table_z": -2.3}
ViewIntrinsics = {"width": 1280, "height": 720, "fx": 609.7478637695312, "fy": 609.727783203125, "cx": 640.3650512695312,
                  "cy": 362.17926025390625, "dist": [-0.029167326167225838, 0.03386739641427994, -0.00011877639190061018,
                                                     -6.058319559087977e-05, -0.012104499153792858]}
ViewCamera = {"model": ViewModel, "intrinsics": ViewIntrinsics}


def ViewFrame():
    """A 1280 x 720 camera frame with nothing green in it, as a JPEG."""
    import cv2
    Image = np.full((720, 1280, 3), (150, 170, 190), np.uint8)
    cv2.rectangle(Image, (430, 395), (510, 440), (40, 40, 200), -1)   # a red wrapper
    return cv2.imencode(".jpg", Image)[1].tobytes()


def ViewTarget(Grid=(366.0, 580.0), DepthMm=506):
    """A target as System 2 hands it on: Qwen's grid point lifted with a flat depth image (SkillPlanner.Decide)."""
    Point = SpatialGrounding.Lift({"grid": list(Grid), "confidence": 1.0}, np.full((720, 1280), DepthMm, np.uint16), ViewIntrinsics,
                                  False, ViewModel)
    return {**Point, "phrase": "red candy wrapper"}


def Green(Jpeg):
    """Where a frame is the outline's green: (how many pixels, their centre (u, v), their bounds (u0, v0, u1, v1))."""
    import cv2
    Image = cv2.imdecode(np.frombuffer(Jpeg, np.uint8), cv2.IMREAD_COLOR).astype(int)
    Vs, Us = np.nonzero((Image[:, :, 1] > 200) & (Image[:, :, 0] < 90) & (Image[:, :, 2] < 90))
    if not len(Us):
        return 0, None, None
    return len(Us), (float(Us.mean()), float(Vs.mean())), (int(Us.min()), int(Vs.min()), int(Us.max()), int(Vs.max()))


class TargetViewTests(unittest.TestCase):
    def TestTheTargetIsDrawnWhereTheCalibrationPutsIt(Self):
        Raw, Target = ViewFrame(), ViewTarget()
        Self.assertIsNotNone(Target["display_cm"], Target)
        U, V = Target["pixel"]
        Sent, Info = SkillTargetView.Annotate(Raw, Target, ViewCamera)
        Self.assertTrue(Info["annotated"], Info)
        Self.assertNotEqual(Sent, Raw)
        Self.assertEqual(Green(Raw)[0], 0, "the raw frame has no green")
        Count, Centre, Bounds = Green(Sent)
        Self.assertGreater(Count, 400, "a box and a crosshair are drawn")
        # The crosshair's point is the pixel Qwen pointed at (the lift, undone), and the box is around it.
        Self.assertLess(np.hypot(Info["point_px"][0] - U, Info["point_px"][1] - V), 1.5, Info["point_px"])
        Box = np.array(Info["box_px"])
        Self.assertEqual(Box.shape, (8, 2))
        Self.assertTrue(Box[:, 0].min() < U < Box[:, 0].max() and Box[:, 1].min() < V < Box[:, 1].max(), Box.tolist())
        Self.assertLess(np.hypot(Box[:, 0].mean() - U, Box[:, 1].mean() - V), 30, "the box lands near the target pixel")
        Self.assertLess(np.hypot(Centre[0] - U, Centre[1] - V), 30, "and so does what is drawn")
        Self.assertTrue(Bounds[0] < U < Bounds[2] and Bounds[1] < V < Bounds[3], Bounds)
        # With only a point: a 4 cm cube that stands on the table (the calibration's table_z).
        Cube = Info["box"]
        Self.assertEqual((Cube["source"], Cube["size"]), ("cube", [4.0, 4.0, 4.0]))
        Self.assertAlmostEqual(Cube["centre"][2] - 2.0, ViewModel["table_z"], places=6)
        Self.assertEqual(Cube["centre"][:2], [Target["display_cm"]["x"], Target["display_cm"]["y"]])
        # A 4 cm cube half a metre away is about 50 px across.
        Self.assertTrue(30 < Box[:, 0].max() - Box[:, 0].min() < 90, Box.tolist())
        # Another target is drawn somewhere else.
        Other = ViewTarget((545.0, 400.0), 620)
        Info2 = SkillTargetView.Annotate(Raw, Other, ViewCamera)[1]
        Self.assertLess(np.hypot(Info2["point_px"][0] - Other["pixel"][0], Info2["point_px"][1] - Other["pixel"][1]), 1.5)

    def TestAMeasuredBoxIsDrawnAsMeasuredAndAHighPointGetsItsCubeUnderIt(Self):
        Target = {**ViewTarget(), "box": {"x": 10.0, "y": 33.0, "z": -2.3, "sizeCm": [3.0, 9.0], "heightCm": 6.0, "topZ": 3.7,
                                          "yawDeg": 30.0, "orientedSizeCm": [9.5, 2.5]}}
        Box = SkillTargetView.BoxOf(Target, -2.3)
        Self.assertEqual((Box["source"], Box["size"], Box["yaw_deg"]), ("measured", [9.5, 2.5, 6.0], 30.0))
        Self.assertTrue(np.allclose(Box["centre"], [10.0, 33.0, 0.7]))
        Corners = SkillTargetView.Corners(Box)
        Self.assertEqual(Corners.shape, (8, 3))
        Self.assertTrue(np.allclose(Corners.mean(axis=0), Box["centre"]))
        Self.assertTrue(np.allclose(sorted(set(np.round(Corners[:, 2], 6))), [-2.3, 3.7]))
        Self.assertAlmostEqual(float(np.linalg.norm(Corners[1] - Corners[0])), 9.5)
        Self.assertTrue(np.allclose((Corners[1] - Corners[0]) / 9.5, [np.cos(np.radians(30)), np.sin(np.radians(30)), 0]))
        Sent, Info = SkillTargetView.Annotate(ViewFrame(), Target, ViewCamera)
        Self.assertTrue(Info["annotated"] and Info["box"]["source"] == "measured", Info)
        # Unturned: its sizeCm box. Not a whole box (no height): the cube.
        Plain = SkillTargetView.BoxOf({"box": {"x": 1.0, "y": 30.0, "z": -2.3, "sizeCm": [3.0, 9.0], "heightCm": 6.0}}, -2.3)
        Self.assertEqual((Plain["size"], Plain["yaw_deg"]), ([3.0, 9.0, 6.0], 0.0))
        Self.assertTrue(np.allclose(Plain["centre"], [1.0, 30.0, 0.7]))
        Self.assertEqual(SkillTargetView.BoxOf({**ViewTarget(), "box": {"x": 1.0, "y": 30.0, "sizeCm": [3.0, 9.0]}}, -2.3)["source"], "cube")
        # A point on top of something tall: the cube hangs from the point; with no table known it is centred on it.
        High = {"display_cm": {"x": 0.0, "y": 30.0, "z": 12.0}}
        Self.assertEqual(SkillTargetView.BoxOf(High, -2.3)["centre"], [0.0, 30.0, 10.0])
        Self.assertEqual(SkillTargetView.BoxOf(High, None)["centre"], [0.0, 30.0, 12.0])
        Self.assertIsNone(SkillTargetView.BoxOf({"phrase": "cup"}, -2.3))

    def TestTheWordsHoldTheCoordinates(Self):
        Target = {"phrase": "red candy wrapper", "display_cm": {"x": 10.64, "y": 33.24, "z": -2.0}}
        Self.assertEqual(SkillTargetView.TaskText("Pick up the {object}.", Target, "tidy up", True),
                         "Pick up the red candy wrapper (outlined in green) at X 10.6, Y 33.2, Z -2.0 cm.")
        # Not drawn: no outline is claimed. No 3D point: the plain sentence, as before.
        Self.assertEqual(SkillTargetView.TaskText("Pick up the {object}.", Target, "tidy up", False),
                         "Pick up the red candy wrapper at X 10.6, Y 33.2, Z -2.0 cm.")
        Self.assertEqual(SkillTargetView.TaskText("Pick up the {object}.", {"phrase": "cup"}, "tidy up", False), "Pick up the cup.")
        Self.assertEqual(SkillTargetView.TaskText("Push the {object}.", None, "cup", False), "Push the cup.")
        Self.assertEqual(SkillTargetView.TaskText("Push the {object}.", {"display_cm": {"x": -0.04, "y": 30, "z": 0.04}}, "cup", True),
                         "Push the cup (outlined in green) at X 0.0, Y 30.0, Z 0.0 cm.")

    def TestWithoutACalibrationTheRawFrameGoes(Self):
        Raw, Target = ViewFrame(), ViewTarget()
        Elsewhere = {"model": ViewModel, "intrinsics": {**ViewIntrinsics, "width": 640, "height": 480}}
        Behind = {**Target, "display_cm": {"x": 0.0, "y": -200.0, "z": 300.0}}
        Aside = {**Target, "display_cm": {"x": 300.0, "y": 40.0, "z": 0.0}}
        for Jpeg, Aim, Camera, Why in (
                (Raw, Target, None, "no camera calibration"),
                (Raw, Target, {"model": None, "intrinsics": ViewIntrinsics}, "no camera calibration"),
                (Raw, Target, {"model": ViewModel, "intrinsics": None}, "no camera calibration"),
                (Raw, Target, Elsewhere, "not this camera's"),
                (Raw, Target, {"model": {**ViewModel, "type": "pinhole_selfcal_v1"}, "intrinsics": ViewIntrinsics}, "not this camera's"),
                (Raw, {"phrase": "cup"}, ViewCamera, "no 3D point"),
                (Raw, None, ViewCamera, "no 3D point"),
                (Raw, {**Target, "display_cm": {"x": 1.0, "y": None, "z": 0.0}}, ViewCamera, "no 3D point"),
                (b"\xff\xd8jpeg", Target, ViewCamera, "not a JPEG"),
                (None, Target, ViewCamera, "not a JPEG"),
                (Raw, Behind, ViewCamera, "behind the camera"),
                (Raw, Aside, ViewCamera, "outside the view"),
                (Raw, Target, {"model": {**ViewModel, "rvec": "junk"}, "intrinsics": ViewIntrinsics}, "could not draw")):
            Sent, Info = SkillTargetView.Annotate(Jpeg, Aim, Camera)
            Self.assertIs(Sent, Jpeg, Why)
            Self.assertFalse(Info["annotated"], Why)
            Self.assertIn(Why, Info["why"])

    def TestThePolicyIsSentTheAnnotatedFrameAndTheStructuredWords(Self):
        import base64
        Arm, Bus = MakeController()
        Stance(Arm)
        Raw, Target, Server, Got = ViewFrame(), ViewTarget(), StubServer(), []

        def Ask(Path_, Payload=None, *Args, **Options):
            Got.append(Payload)
            return Server(Path_, Payload, *Args, **Options)
        Each = Skill(Ask)
        Each.Arm, Each.ArmName = Arm, "right"
        See = lambda Camera: SkillPolicy.Observation(None, None, {"right": Present(Arm)}, "tidy up", time.time(), Jpeg=Raw, Target=Target,
                                                     FrameTime=time.time(), Camera=Camera, Chunk=3)
        Self.assertTrue(SkillPolicy.AnnotateTarget, "on unless switched off")
        Proposed = Each.Propose(See(ViewCamera))
        Self.assertEqual(SkillPolicy.CheckChunk(Proposed, Arm, Wide), [])
        Image = base64.b64decode(Got[-1]["image_jpeg"])
        Self.assertNotEqual(Image, Raw)
        Self.assertGreater(Green(Image)[0], 400)
        Point = Target["display_cm"]
        Self.assertEqual(Got[-1]["task"], f"Pick up the red candy wrapper (outlined in green) at X {Point['x']:.1f}, Y {Point['y']:.1f}, Z {Point['z']:.1f} cm.")
        # No calibration: the raw frame and no outline claimed, and the chunk still comes.
        Proposed = Each.Propose(See(None))
        Self.assertEqual(SkillPolicy.CheckChunk(Proposed, Arm, Wide), [])
        Self.assertEqual(base64.b64decode(Got[-1]["image_jpeg"]), Raw)
        Self.assertNotIn("outlined", Got[-1]["task"])
        # Switched off: what went before this was built.
        with patch.object(SkillPolicy, "AnnotateTarget", False):
            Each.Propose(See(ViewCamera))
        Self.assertEqual(base64.b64decode(Got[-1]["image_jpeg"]), Raw)
        Self.assertEqual(Got[-1]["task"], "Pick up the red candy wrapper.")

    def TestWhatThePolicyWasSentIsKeptAsAnImageAndALinePerChunk(Self):
        import base64
        Arm, Bus = MakeController()
        Stance(Arm)
        Raw, Target, Server, Got = ViewFrame(), ViewTarget(), StubServer(), []

        def Ask(Path_, Payload=None, *Args, **Options):
            Got.append(Payload)
            return Server(Path_, Payload, *Args, **Options)
        Each = Skill(Ask)
        Each.Arm, Each.ArmName = Arm, "right"
        See = lambda Camera, Chunk: SkillPolicy.Observation(None, None, {"right": Present(Arm)}, "tidy up", time.time(), Jpeg=Raw,
                                                            Target=Target, FrameTime=time.time(), Camera=Camera, Chunk=Chunk)
        with tempfile.TemporaryDirectory() as Root, patch.dict(os.environ, {"SO101_CAPTURES_ROOT": Root}):
            Folder = Path(Root) / time.strftime("%Y-%m-%d") / "recording" / "skills"
            Each.Propose(See(ViewCamera, 3))
            Each.Propose(See(None, 4))
            with patch.object(SkillPolicy, "AnnotateTarget", False):
                Each.Propose(See(ViewCamera, 5))
            Kept = [json.loads(Line) for Line in (Folder / "sent.jsonl").read_text(encoding="utf-8").splitlines()]
            Self.assertEqual([Line["chunk"] for Line in Kept], [3, 4], "one line per call; none with it switched off")
            Self.assertEqual(len(list(Folder.glob("*.jpg"))), 2, "and one image")
            for Line, Payload in zip(Kept, Got):
                Self.assertEqual(Line["task"], Payload["task"], "the exact words")
                Self.assertEqual((Path(Root) / time.strftime("%Y-%m-%d") / "recording" / Line["image_file"]).read_bytes(),
                                 base64.b64decode(Payload["image_jpeg"]), "the exact image")
                Self.assertEqual((Line["kind"], Line["skill"], Line["arm"], Line["target"]["pixel"]), ("skill_sent", "pick", "right", Target["pixel"]))
                Self.assertIn("_pick_", Line["image_file"])
            Self.assertTrue(Kept[0]["annotated"] and Kept[0]["colour"] == "green" and len(Kept[0]["box_px"]) == 8, Kept[0])
            Self.assertEqual((Kept[1]["annotated"], Kept[1]["why"], Kept[1]["box_px"]), (False, "no camera calibration", None))
            # The newest is what the app is shown (the bridge's GET /skills/view.jpg).
            Newest = SkillTargetView.Latest()
            Self.assertEqual((Newest["jpeg"], Newest["task"], Newest["chunk"], Newest["annotated"]), (Raw, Got[1]["task"], 4, False))
            Self.assertNotIn("jpeg", SkillTargetView.LatestInfo())
            Self.assertEqual(SkillTargetView.LatestInfo()["seq"], Newest["seq"])
        # A recording folder that cannot be written never stops a chunk.
        with tempfile.TemporaryDirectory() as Root:
            Blocker = Path(Root) / "file"
            Blocker.write_text("not a folder")
            with patch.dict(os.environ, {"SO101_CAPTURES_ROOT": str(Blocker)}):
                Proposed = Each.Propose(See(ViewCamera, 6))
        Self.assertEqual(SkillPolicy.CheckChunk(Proposed, Arm, Wide), [])
        Self.assertEqual(SkillTargetView.Latest()["chunk"], 6)

    def TestTheBridgeHandsOnTheCalibrationAndServesWhatWasSent(Self):
        Raw, Target = ViewFrame(), ViewTarget()
        Camera = SimpleNamespace(WaitJpeg=lambda After, TimeoutS: (9, Raw), FrameTime=lambda Seq: 123.0, Intrinsics=lambda: dict(ViewIntrinsics))
        with patch.object(Bridge, "depth_camera", Camera), patch.object(Bridge.calibration, "camera_model", lambda: ViewModel):
            Frame = Bridge.SkillFrame()
        Self.assertEqual((Frame["seq"], Frame["jpeg"], Frame["time"]), (9, Raw, 123.0))
        Self.assertEqual(Frame["camera"], ViewCamera)
        Sent, Info = SkillTargetView.Annotate(Frame["jpeg"], Target, Frame["camera"])
        Self.assertTrue(Info["annotated"], Info)
        # No calibration saved, or no camera intrinsics: the frame still comes, and the raw one goes to the policy.
        with patch.object(Bridge, "depth_camera", SimpleNamespace(WaitJpeg=Camera.WaitJpeg, Intrinsics=lambda: None)), \
                patch.object(Bridge.calibration, "camera_model", lambda: None):
            Bare = Bridge.SkillFrame()
        Self.assertIs(SkillTargetView.Annotate(Bare["jpeg"], Target, Bare["camera"])[0], Raw)
        # The app's side: the words in the state, the frame by GET /skills/view.jpg; a new run starts with neither.
        with tempfile.TemporaryDirectory() as Root, patch.dict(os.environ, {"SO101_CAPTURES_ROOT": Root}):
            SkillTargetView.Keep(SkillTargetView.Sent(Sent, "Pick up the cup (outlined in green) at X 1.0, Y 30.0, Z 0.0 cm.", True), "pick", "right", 2, Target)
        View = Bridge.StateMessage()["skills"]["view"]
        Self.assertEqual((View["task"], View["annotated"], View["skill"], View["arm"], View["chunk"]),
                         ("Pick up the cup (outlined in green) at X 1.0, Y 30.0, Z 0.0 cm.", True, "pick", "right", 2))
        Self.assertNotIn("jpeg", View)
        json.dumps(View)
        Reply = Bridge.skills_view()
        Self.assertEqual((Reply.status_code, Reply.media_type, Reply.body, Reply.headers["x-view-seq"]), (200, "image/jpeg", Sent, str(View["seq"])))
        with patch.object(Bridge.SkillRun, "Command", lambda Message: (True, "Skill run started")):
            Self.assertTrue(Bridge.SkillCommand({"type": "skill", "action": "start", "task": "pick up the cup"}, "local")[0])
        Self.assertIsNone(Bridge.StateMessage()["skills"]["view"])
        Self.assertEqual(Bridge.skills_view().status_code, 204)

    def TestTheRunnerHandsTheSkillTheCameraAndAPlaceIsShownWhereItGoes(Self):
        Arm, Bus = MakeController()
        Stance(Arm)
        Raw, Target = ViewFrame(), ViewTarget()
        Runner = MakeRunner(Arm, StubServer(), Plans())
        Runner.Hooks.Frame = lambda: {"seq": 4, "jpeg": Raw, "time": time.time(), "camera": ViewCamera}
        Decision = {"skill": "pick", "arm": "right", "object": "red candy wrapper", "subtask": "pick it up", "target": Target, "place": None}
        Seen_ = Runner.Observe("tidy up", Decision, {"right": Arm})
        Self.assertIs(Seen_.Camera, ViewCamera)
        Self.assertEqual((Seen_.Target["display_cm"], Seen_.Target["phrase"], Seen_.Chunk), (Target["display_cm"], "red candy wrapper", 1))
        Spot = ViewTarget((545.0, 400.0), 620)
        Seen_ = Runner.Observe("tidy up", {**Decision, "skill": "place", "subtask": "in the basket", "place": Spot}, {"right": Arm})
        Self.assertEqual((Seen_.Target["display_cm"], Seen_.Target["phrase"]), (Spot["display_cm"], "in the basket"))
        # A frame with no camera (an older hook): nothing to draw with, and nothing breaks.
        Runner.Hooks.Frame = lambda: {"seq": 5, "jpeg": Raw, "time": time.time()}
        Self.assertIsNone(Runner.Observe("tidy up", Decision, {"right": Arm}).Camera)


class ScoreTests(unittest.TestCase):
    def TestTheOfflineScorerJudgesStepsAsTheGateDoes(Self):
        import sys
        sys.path.insert(0, str(Path(__file__).resolve().parent / "training"))
        import ScoreVla
        Self.assertAlmostEqual(ScoreVla.MaxStepDeg, SkillPolicy.MaxStepRaw * 360 / 4096)
        Self.assertAlmostEqual(ScoreVla.FirstStepDeg, SkillPolicy.FirstStepRaw * 360 / 4096)
        Self.assertAlmostEqual(ScoreVla.TravelDeg, SkillPolicy.MaxChunkTravelRaw * 360 / 4096)
        Self.assertEqual(ScoreVla.Executed, SkillPolicy.ExecuteActions)
        Self.assertEqual(ScoreVla.SmoothWidth, SkillPolicy.SmoothActions)
        Wobbly = np.cumsum(np.ones((30, 6)), axis=0) + np.where(np.arange(30) % 2, 4.0, -4.0)[:, None]
        Self.assertTrue(np.allclose(ScoreVla.Smooth(Wobbly), SkillPolicy.SmoothChunk(Wobbly, SkillPolicy.SmoothActions)))
        PerDeg = np.ones(5)
        State = np.zeros(6)
        Smooth = np.array([[0, 0, 0, 3.0 * Step, 0, 0] for Step in range(1, 25)])
        Self.assertTrue(ScoreVla.GatePasses(State, Smooth, PerDeg))
        Self.assertTrue(ScoreVla.GatePasses(State, Smooth + [0, 0, 0, 16, 0, 0], PerDeg), "a first lead of 19 degrees passes")
        Self.assertFalse(ScoreVla.GatePasses(State, Smooth + [0, 0, 0, 18, 0, 0], PerDeg), "one of 21 degrees does not")
        Jump = Smooth.copy()
        Jump[5:, 3] += 9
        Self.assertTrue(ScoreVla.GatePasses(State, Jump, PerDeg), "a later 9 degree jump is cut before it")
        Self.assertEqual(ScoreVla.GateKept(State, Jump, PerDeg), 5)
        Far = Jump.copy()
        Far[:, 3] = np.arange(1, 25) * 5.0
        Self.assertTrue(ScoreVla.GatePasses(State, Far, PerDeg), "a long chunk is cut, not refused")
        Self.assertEqual(ScoreVla.GateKept(State, Far, PerDeg), 7)
        Self.assertEqual(ScoreVla.GateKept(State, Smooth + [0, 0, 0, 18, 0, 0], PerDeg), 0)


class NamedServer(StubServer):
    """A stub policy server that says which policy it is in /health, as SkillPolicyServer.py does ("model"), and whether
    its checkpoint is a fine-tuned one ("trained": the pi0.5 base checkpoint is not)."""

    def __init__(Self, Model, Trained=None, Note="", **Options):
        super().__init__(**Options)
        Self.Model, Self.Trained, Self.Note = Model, Trained, Note

    def __call__(Self, Path_, Payload=None, TimeoutS=5.0, Url=None):
        Reply = super().__call__(Path_, Payload, TimeoutS, Url)
        if Path_ == "/health":
            Reply = {**Reply, "model": Self.Model, **({} if Self.Trained is None else {"trained": Self.Trained, "note": Self.Note})}
        return Reply


def PolicySkills(Server, Which):
    """One policy's skills on a stub server (SkillPolicy.SkillSet's, with the stub in place of the localhost server)."""
    Policy = SkillPolicy.PolicyServer(Ask=Server, Model=Which)
    Vla = lambda Name: SkillPolicy.VlaSkill(Name, "test", "Pick up the {object}.", Policy, Which=Which)
    return {"pick": Vla("pick"), "place": Vla("place"), "push": Vla("push"), "close_gripper": SkillPolicy.Skills["close_gripper"],
            "open_gripper": SkillPolicy.Skills["open_gripper"]}, Policy


def TwoPolicyRunner(Arm, Smol, Pi, Planner, SignedOff=(), Flags=None, Space=None):
    """A runner with both policies as the bridge wires them (Hooks.Policy, Hooks.SkillSets): SmolVLA on the stub Smol,
    pi0.5 on the stub Pi, each with its own sign-off file in Flags (a folder), signed off for the names in SignedOff."""
    SmolSkills, SmolPolicy = PolicySkills(Smol, "smolvla")
    PiSkills, PiPolicy = PolicySkills(Pi, "pi05")
    Servers = {"smolvla": SmolPolicy, "pi05": PiPolicy}
    Paths = {Name: Path(Flags) / f"SignOff-{Name}.json" for Name in Servers}
    for Name in SignedOff:
        Health, _ = Servers[Name].Health(Wait=True)
        Ok, Text = SkillPolicy.TakeSignOff(Name, Health, SkillPolicy.SignOffPhrase, Paths[Name])
        assert Ok, Text

    def Own(Name):
        Health, Why = Servers[Name].Health(Wait=True)
        Signed, SignWhy = SkillPolicy.SignOffState(Name, Health, Why, Paths[Name])
        return {"needs": [] if Health is not None else [Why], "signed_off": Signed, "sign_off_why": SignWhy}
    Runner = SkillRunner.Runner(SkillRunner.Hooks(
        Arms=lambda: {"right": Arm}, Needs=lambda: [], Frame=lambda: {"seq": 1, "jpeg": b"\xff\xd8jpeg", "time": time.time()},
        Planner=Planner, Generation=Bridge.PreemptGeneration, Enter=Bridge.DemoEnter, Skills=SmolSkills, SkillSets={"pi05": PiSkills},
        Policy=Own, Workspace=lambda: Space or Wide))
    return Runner, Paths


class PolicyTests(unittest.TestCase):
    """Two skill policies, SmolVLA ("skills" in the app) and pi0.5 ("pi05"): the start's policy picks whose server proposes
    and whose sign-off counts, and nothing else. Every gate is the same for both."""

    def setUp(Self):
        Self.Arm, Self.Bus = MakeController()
        Stance(Self.Arm)
        Folder = tempfile.TemporaryDirectory()
        Self.addCleanup(Folder.cleanup)
        Self.Flags = Folder.name

    def Start(Self, Runner, Policy=None, Task="pick up the cup"):
        Message = {"type": "skill", "action": "start", "task": Task, **({} if Policy is None else {"policy": Policy})}
        Ok, Text = Runner.Command(Message)
        return Ok, Text, (Finish(Runner) if Ok else Runner.State())

    def TestThePolicyNamesAreNormalizedAndAnUnknownOneIsRefused(Self):
        Self.assertEqual(SkillPolicy.Policies, ("smolvla", "pi05"))
        Self.assertEqual(SkillPolicy.DefaultPolicy, "smolvla", "a start that names none is SmolVLA, as before pi0.5")
        for Said, Kept in ((None, "smolvla"), ("", "smolvla"), ("smolvla", "smolvla"), ("pi05", "pi05")):
            Self.assertEqual(SkillPolicy.NormalizePolicy(Said), Kept, repr(Said))
        for Said in ("PI05", "pi0.5", "skills", "vla", 3, ["pi05"], {"pi05": 1}, True):
            Self.assertIsNone(SkillPolicy.NormalizePolicy(Said), repr(Said))
        Self.assertEqual(SkillPolicy.PolicyLabels, {"smolvla": "SmolVLA", "pi05": "π0.5"})
        # The bridge's own wiring: each policy its own server on its own port, the same skills on each, the jaws scripted.
        Self.assertIs(SkillPolicy.Server, SkillPolicy.Servers["smolvla"])
        Self.assertIs(SkillPolicy.Skills, SkillPolicy.SkillSets["smolvla"])
        Self.assertNotEqual(SkillPolicy.PolicyUrls["smolvla"], SkillPolicy.PolicyUrls["pi05"])
        Self.assertEqual(sorted(SkillPolicy.SkillSets["smolvla"]), sorted(SkillPolicy.SkillSets["pi05"]))
        for Name in SkillPolicy.Policies:
            Set = SkillPolicy.SkillSets[Name]
            for Each in ("pick", "place", "push"):
                Self.assertIs(Set[Each].Policy, SkillPolicy.Servers[Name], f"{Name} {Each}")
                Self.assertEqual((Set[Each].Which, Set[Each].Policy.Model, Set[Each].Policy.Url), (Name, Name, SkillPolicy.PolicyUrls[Name]))
                Self.assertEqual(Set[Each].Words, SkillPolicy.SkillSets["smolvla"][Each].Words, "the same words to both policies")
            Self.assertEqual(Set["close_gripper"].Kind, "scripted")
        Self.assertIs(Bridge.SkillRun.Hooks.SkillSets, SkillPolicy.SkillSets)
        Self.assertIs(Bridge.SkillRun.Hooks.Skills, SkillPolicy.SkillSets["smolvla"])
        # An unknown policy never starts anything, and never falls back to another policy.
        Smol, Pi = NamedServer("smolvla"), NamedServer("pi05")
        Runner, _ = TwoPolicyRunner(Self.Arm, Smol, Pi, Plans({"skill": "pick"}), Flags=Self.Flags)
        Ok, Text, State = Self.Start(Runner, "pi0")
        Self.assertFalse(Ok)
        Self.assertIn("Unknown skill policy 'pi0'", Text)
        Self.assertFalse(Runner.Busy())
        Self.assertEqual((State["state"], Smol.Asked.count("/act"), Pi.Asked.count("/act")), ("idle", 0, 0))

    def TestTheStartsPolicyPicksWhoseServerProposes(Self):
        for Said, Ran in ((None, "smolvla"), ("smolvla", "smolvla"), ("pi05", "pi05")):
            Smol, Pi = NamedServer("smolvla"), NamedServer("pi05")
            Runner, _ = TwoPolicyRunner(Self.Arm, Smol, Pi, Plans({"skill": "pick"}), Flags=Self.Flags)
            Ok, Text, State = Self.Start(Runner, Said)
            Self.assertTrue(Ok, Text)
            Self.assertIn(SkillPolicy.PolicyLabels[Ran], Text)
            Self.assertEqual((State["state"], State["policy"]), ("dry_run", Ran), State)
            Asked = {"smolvla": Smol.Asked.count("/act"), "pi05": Pi.Asked.count("/act")}
            Self.assertEqual(Asked[Ran], 1, f"{Said}: the {Ran} server proposed the chunk")
            Self.assertEqual(sum(Asked.values()), 1, f"{Said}: and the other was never asked")
            Self.assertEqual(Runner.Sent, [], "not signed off: nothing sent")
        # The state names both policies, each with its own needs and sign-off; the top level stays SmolVLA's.
        Self.assertEqual(sorted(State["policies"]), ["pi05", "smolvla"])
        Self.assertEqual((State["needs"], State["common_needs"], State["signed_off"]), ([], [], False))

    def TestAPolicyWhoseServerIsDownIsNotReadyAndTheOtherStillRuns(Self):
        Smol, Pi = NamedServer("smolvla"), NamedServer("pi05", Up=False)
        Runner, _ = TwoPolicyRunner(Self.Arm, Smol, Pi, Plans({"skill": "pick"}), Flags=Self.Flags)
        Ok, Text, State = Self.Start(Runner, "pi05")
        Self.assertFalse(Ok)
        Self.assertIn("cannot run yet", Text)
        Self.assertIn("π0.5 skill policy server (SkillPolicyServer.py --policy pi05", Text)
        Self.assertEqual(Smol.Asked.count("/act"), 0, "pi0.5 down never runs SmolVLA in its place")
        Self.assertTrue(State["policies"]["pi05"]["needs"] and not State["policies"]["smolvla"]["needs"], State["policies"])
        Self.assertEqual(State["needs"], [], "SmolVLA's needs are not pi0.5's")
        Ok, Text, State = Self.Start(Runner, "smolvla")
        Self.assertTrue(Ok, Text)
        Self.assertEqual((State["state"], State["policy"]), ("dry_run", "smolvla"))
        # Another policy answering on a policy's port is not that policy: a SmolVLA server on pi0.5's port is not ready.
        Wrong = SkillPolicy.PolicyServer("http://127.0.0.1:8767", Ask=NamedServer("smolvla"), Model="pi05")
        Health, Why = Wrong.Health(Wait=True)
        Self.assertIsNone(Health)
        Self.assertIn("runs smolvla, not pi05", Why)
        Right = SkillPolicy.PolicyServer("http://127.0.0.1:8767", Ask=NamedServer("pi05"), Model="pi05")
        Self.assertEqual(Right.Health(Wait=True)[0]["model"], "pi05")
        # A down SmolVLA server says what it always said.
        Down = SkillPolicy.PolicyServer("http://127.0.0.1:8766", Ask=NamedServer("smolvla", Up=False), Model="smolvla")
        Self.assertIn("start the skill policy server (SkillPolicyServer.py; http://127.0.0.1:8766", Down.Health(Wait=True)[1])

    def TestTheFingerprintDiffersPerPolicySoSmolVlasSignOffIsNotPi05s(Self):
        Health = {"ok": True, "checkpoint_sha": "abc123"}
        Smol, Pi = SkillPolicy.PolicyFingerprint(Health, "smolvla"), SkillPolicy.PolicyFingerprint(Health, "pi05")
        Self.assertEqual(Smol, "abc123", "SmolVLA's is the bare hash: a sign-off written before pi0.5 still holds")
        Self.assertEqual(SkillPolicy.PolicyFingerprint(Health), Smol)
        Self.assertEqual(Pi, "pi05:abc123")
        Self.assertNotEqual(Smol, Pi, "the same checkpoint hash under two policies is two fingerprints")
        for Policy in SkillPolicy.Policies:
            Self.assertEqual(SkillPolicy.PolicyFingerprint(None, Policy), "")
            Self.assertEqual(SkillPolicy.PolicyFingerprint({"ok": True}, Policy), "", "no checkpoint: nothing to sign off for")
        Self.assertNotEqual(SkillPolicy.SignOffPathFor("smolvla"), SkillPolicy.SignOffPathFor("pi05"))
        Self.assertEqual(SkillPolicy.SignOffPathFor("smolvla"), SkillPolicy.SignOffPath)
        Ignore = (Path(__file__).resolve().parents[1] / ".gitignore").read_text(encoding="utf-8")
        for Policy in SkillPolicy.Policies:
            Self.assertIn(f"back end/{SkillPolicy.SignOffPathFor(Policy).name}", Ignore, "no sign-off is ever committed")
        # Even written to ONE file, and with the SAME checkpoint hash, SmolVLA's sign-off does not sign off pi0.5.
        One = Path(Self.Flags) / "One.json"
        Self.assertTrue(SkillPolicy.TakeSignOff("smolvla", Health, SkillPolicy.SignOffPhrase, One)[0])
        Self.assertTrue(SkillPolicy.SignOffState("smolvla", Health, "", One)[0])
        Signed, Why = SkillPolicy.SignOffState("pi05", Health, "", One)
        Self.assertFalse(Signed)
        Self.assertIn("another checkpoint", Why)
        # And the other way round.
        Self.assertTrue(SkillPolicy.TakeSignOff("pi05", Health, SkillPolicy.SignOffPhrase, One)[0])
        Self.assertTrue(SkillPolicy.SignOffState("pi05", Health, "", One)[0])
        Self.assertFalse(SkillPolicy.SignOffState("smolvla", Health, "", One)[0])
        Self.assertEqual(json.loads(One.read_text(encoding="utf-8"))["policy"], "pi05")
        # The typed phrase is asked of both alike, and a server that is down signs off nothing.
        Other = Path(Self.Flags) / "Other.json"
        Self.assertFalse(SkillPolicy.TakeSignOff("pi05", Health, "yes", Other)[0])
        Self.assertFalse(SkillPolicy.TakeSignOff("pi05", None, SkillPolicy.SignOffPhrase, Other)[0])
        Self.assertFalse(Other.exists())
        Self.assertEqual(SkillPolicy.SignOffState("pi05", None, "start the π0.5 skill policy server"), (False, "start the π0.5 skill policy server"))

    def TestSigningOffSmolVlaLeavesPi05DryAndTheOtherWayRound(Self):
        for Signed, Other in (("smolvla", "pi05"), ("pi05", "smolvla")):
            with tempfile.TemporaryDirectory() as Flags:
                Smol, Pi = NamedServer("smolvla", Sha="same-hash"), NamedServer("pi05", Sha="same-hash")
                Runner, Paths = TwoPolicyRunner(Self.Arm, Smol, Pi, Plans({"skill": "pick"}), SignedOff=(Signed,), Flags=Flags)
                State = Runner.State()
                Self.assertTrue(State["policies"][Signed]["signed_off"], State["policies"])
                Self.assertFalse(State["policies"][Other]["signed_off"], f"signing off {Signed} does not sign off {Other}")
                Self.assertEqual(State["signed_off"], Signed == "smolvla", "the top level is SmolVLA's")
                Self.assertTrue(Paths[Signed].exists() and not Paths[Other].exists())
                Ok, Text, State = Self.Start(Runner, Other)
                Self.assertTrue(Ok, Text)
                Self.assertIn("dry", Text)
                Self.assertEqual((State["state"], State["dry_run"], State["policy"]), ("dry_run", True, Other), State)
                Self.assertEqual(Runner.Sent, [], f"{Other} is not signed off: nothing sent")
                Self.assertIsNone(Self.Arm.MotionRoute)
                Self.assertTrue(any(Entry["stage"] == "certify" for Entry in State["timings"]), "the route was still certified")

    def TestACheckpointThatIsNotTrainedCannotBeSignedOffAndOnlyRunsDry(Self):
        Base = {"ok": True, "model": "pi05", "checkpoint_sha": "base-hash", "trained": False,
                "note": "the π0.5 base checkpoint (lerobot/pi05_base) is not fine-tuned on SO-101 data yet"}
        Self.assertEqual(SkillPolicy.PolicyTrained(Base, "pi05"),
                         (False, "the π0.5 base checkpoint (lerobot/pi05_base) is not fine-tuned on SO-101 data yet: dry runs only"))
        Self.assertEqual(SkillPolicy.PolicyTrained({"ok": True, "trained": False}, "pi05")[1], "the π0.5 checkpoint is not trained yet: dry runs only")
        Self.assertEqual(SkillPolicy.PolicyTrained({"ok": True, "trained": True}, "pi05"), (True, ""))
        Self.assertEqual(SkillPolicy.PolicyTrained({"ok": True, "checkpoint_sha": "x"}, "smolvla"), (True, ""), "a server from before the flag")
        Flag = Path(Self.Flags) / "Pi.json"
        Ok, Text = SkillPolicy.TakeSignOff("pi05", Base, SkillPolicy.SignOffPhrase, Flag)
        Self.assertFalse(Ok)
        Self.assertIn("not fine-tuned", Text)
        Self.assertFalse(Flag.exists(), "nothing written")
        # Even a sign-off file that names this very checkpoint does not count while it is not trained.
        Flag.write_text(json.dumps({"by": "Aaran", "phrase": SkillPolicy.SignOffPhrase, "checkpoint_sha": "pi05:base-hash", "policy": "pi05"}), encoding="utf-8")
        Self.assertTrue(SkillPolicy.SignedOff("pi05:base-hash", Flag)[0], "the file alone would pass")
        Signed, Why = SkillPolicy.SignOffState("pi05", Base, "", Flag)
        Self.assertFalse(Signed)
        Self.assertIn("dry runs only", Why)
        Self.assertTrue(SkillPolicy.SignOffState("pi05", {**Base, "trained": True}, "", Flag)[0], "the same file under a trained checkpoint")
        # The runner on such a server: a start runs dry, the chunk is still proposed, gated and certified, nothing is sent.
        Smol, Pi = NamedServer("smolvla"), NamedServer("pi05", Trained=False, Note=Base["note"], Sha="base-hash")
        Runner, Paths = TwoPolicyRunner(Self.Arm, Smol, Pi, Plans({"skill": "pick"}), Flags=Self.Flags)
        Paths["pi05"].write_text(Flag.read_text(encoding="utf-8"), encoding="utf-8")
        Self.assertFalse(Runner.State()["policies"]["pi05"]["signed_off"])
        Ok, Text, State = Self.Start(Runner, "pi05")
        Self.assertTrue(Ok, Text)
        Self.assertIn("dry runs only", Text)
        Self.assertEqual((State["state"], State["dry_run"]), ("dry_run", True), State)
        Self.assertEqual((Runner.Sent, Pi.Asked.count("/act")), ([], 1))
        Self.assertIsNone(Self.Arm.MotionRoute)

    def TestEveryGateAppliesToPi05AsToSmolVla(Self):
        Sign = lambda Joint: Units["joints"][Joint]["sign"]
        Tip = SkillPolicy.TipOf(Self.Arm, Present(Self.Arm))
        Tight = {"default": {"x": [-100, 100], "y": [-100, 100], "z": [Tip[2] + 30.0, 100], "reach": 200}}
        Cases_ = (
            ("past a joint limit", dict(Actions=lambda State: [list(np.array(State) + np.array([0, 0, 400.0 * Sign("elbow_flex"), 0, 0, 0]))] * 50), None, "elbow_flex"),
            ("an unsure policy", dict(Confidence=0.1), None, "unsure"),
            ("unseen input", dict(Ood={"state_z": 12.0}), None, "standard deviations"),
            ("an odd frame", dict(Ood={"image": "too dark"}), None, "unlike the training data"),
            ("outside the workspace", dict(), Tight, "outside the skill workspace"),
            ("not six joints", dict(Actions=lambda State: [[0.0] * 5] * 50), None, "shape"),
        )
        for Policy in SkillPolicy.Policies:
            for What, Options, Space, Words in Cases_:
                with tempfile.TemporaryDirectory() as Flags:
                    Servers = {"smolvla": NamedServer("smolvla"), "pi05": NamedServer("pi05")}
                    Servers[Policy] = NamedServer(Policy, **Options)
                    Runner, _ = TwoPolicyRunner(Self.Arm, Servers["smolvla"], Servers["pi05"], Plans({"skill": "pick"}), SignedOff=(Policy,),
                                                Flags=Flags, Space=Space)
                    Ok, Text, State = Self.Start(Runner, Policy)
                    Self.assertTrue(Ok, Text)
                    Self.assertEqual(State["state"], "handed_back", f"{Policy}, {What}: {State}")
                    Self.assertIn(Words, State["hand_back"], f"{Policy}, {What}")
                    Self.assertEqual(Runner.Sent, [], f"{Policy}, {What}: nothing sent")
                    Self.assertFalse(State["moved"])
                    Self.assertIsNone(Self.Arm.MotionRoute)
        # The proposal itself is made, cut and checked by the same code whichever policy it is for: a chunk past the
        # travel limit is cut (Truncate) to the same goals, and the gate (CheckChunk, CheckProposal) reads it the same.
        Far = lambda State: [list(np.array(State) + np.array([0, 0, 0, 3.0 * Sign("wrist_flex") * Step, 0, 0])) for Step in range(1, 51)]
        Made = {}
        for Policy in SkillPolicy.Policies:
            Skills, _ = PolicySkills(NamedServer(Policy, Actions=Far), Policy)
            Skills["pick"].Arm, Skills["pick"].ArmName = Self.Arm, "right"
            Made[Policy] = Skills["pick"].Propose(Seen(Self.Arm))
            Self.assertEqual(Made[Policy].Extra["policy"], Policy)
            Self.assertLess(len(Made[Policy].Goals), SkillPolicy.ExecuteActions, f"{Policy}: cut short")
            Self.assertEqual(SkillPolicy.CheckChunk(Made[Policy], Self.Arm, Workspace), [])
        Self.assertEqual(Made["pi05"].Goals, Made["smolvla"].Goals)
        Limits = {"right": {Joint: (0, 4095) for Joint in SkillPolicy.Joints}}
        Jump = [Present(Self.Arm), {**Present(Self.Arm), "wrist_flex": Present(Self.Arm)["wrist_flex"] + 3 * SkillPolicy.MaxStepRaw}]
        for Policy in SkillPolicy.Policies:
            Proposed = SkillPolicy.SkillProposal("pick", "right", Jump, Extra={"policy": Policy})
            Self.assertIn("jumps", " ".join(SkillPolicy.CheckProposal(Proposed, Limits, {"right": Present(Self.Arm)})), Policy)
            Self.assertIn("jumps", " ".join(SkillPolicy.CheckChunk(Proposed, Self.Arm, Workspace)), Policy)

    def TestASignedOffPi05RunGoesThroughTheBridgeAtTheSkillSpeedCap(Self):
        # As RunnerTests' signed-off pick, on pi0.5: it moves, closes the jaws on its second chunk, then stands still.
        Log, Jaws, Calls = [], [], {"n": 0}

        def Actions(State):
            Calls["n"] += 1
            Move = np.array([0, 0, 0, 0.15, 0, 0]) if Calls["n"] == 1 else np.zeros(6)
            Out = [list(np.array(State) + Move * Step) for Step in range(1, 51)]
            return [[*Each[:5], 0.0] for Each in Out] if Calls["n"] == 2 else Out
        Smol, Pi = NamedServer("smolvla"), NamedServer("pi05", Trained=True, Actions=Actions)
        Runner, _ = TwoPolicyRunner(Self.Arm, Smol, Pi, Plans({"skill": "pick"}, {"skill": "done"}), SignedOff=("pi05",), Flags=Self.Flags)
        with InstantMoves(Self.Arm, Log), patch.object(Self.Arm, "move_servo", lambda *A, **K: (
                Jaws.append((K.get("Grip"), K.get("SpeedCap"))) or Self.Arm.LastRoute.update(Token="j", Done=True) or (True, "ok"))):
            Self.Arm.LastRoute = {"Token": "j", "Done": True}
            Ok, Text, State = Self.Start(Runner, "pi05")
        Self.assertTrue(Ok, Text)
        Self.assertNotIn("dry", Text)
        Self.assertEqual((State["state"], State["policy"], State["dry_run"], State["moved"]), ("done", "pi05", False, True), State)
        Self.assertTrue(Log and all(Each[1] for Each in Log), Log)
        Self.assertTrue(all(Each[2] == SkillPolicy.SpeedCapPercent == Each[3] for Each in Log), Log)
        Self.assertIn(("normal", SkillPolicy.SpeedCapPercent), Jaws)
        Self.assertEqual(Smol.Asked.count("/act"), 0, "SmolVLA was never asked")
        Self.assertGreaterEqual(Pi.Asked.count("/act"), 2)

    def TestTheBridgeNamesBothPoliciesAndTakesEachSignOffByName(Self):
        Smol, Pi = NamedServer("smolvla", Sha="smol-hash"), NamedServer("pi05", Trained=False, Note="the π0.5 base checkpoint is not fine-tuned yet", Sha="base-hash")
        Flags = {Name: Path(Self.Flags) / f"Bridge-{Name}.json" for Name in SkillPolicy.Policies}
        Health = {"smolvla": lambda *A, **K: (Smol("/health"), ""), "pi05": lambda *A, **K: (Pi("/health"), "")}
        with patch.object(Bridge, "controller", Self.Arm), patch.dict(Bridge.SecondArms, {}, clear=True), \
                patch.object(SkillPolicy.Servers["smolvla"], "Health", Health["smolvla"]), \
                patch.object(SkillPolicy.Servers["pi05"], "Health", Health["pi05"]), patch.dict(SkillPolicy.SignOffPaths, Flags):
            State = Bridge.StateMessage()["skills"]
            Self.assertEqual(State["version"], SkillRunner.Version, "the same version: a page from before pi0.5 still reads it")
            Self.assertEqual(sorted(State["policies"]), ["pi05", "smolvla"])
            Self.assertEqual((State["policies"]["smolvla"]["label"], State["policies"]["pi05"]["label"]), ("SmolVLA", "π0.5"))
            Self.assertEqual((State["policies"]["smolvla"]["model"], State["policies"]["pi05"]["model"]), ("smolvla", "pi05"))
            Self.assertEqual((State["policies"]["pi05"]["trained"], State["policies"]["pi05"]["signed_off"]), (False, False))
            Self.assertEqual(State["policies"]["pi05"]["note"], "the π0.5 base checkpoint is not fine-tuned yet", "the server's own words")
            Self.assertEqual(State["policies"]["pi05"]["sign_off_why"], "the π0.5 base checkpoint is not fine-tuned yet: dry runs only")
            Self.assertEqual((State["policies"]["smolvla"]["trained"], State["policies"]["smolvla"]["note"]), (True, ""))
            Self.assertNotIn("policy server", " ".join(State["common_needs"]), "the policy's server is the policy's own need")
            json.dumps(State)
            # The sign-off names its policy; from another PC, or for a policy the bridge does not know, nothing changes.
            Phrase = SkillPolicy.SignOffPhrase
            Self.assertIn("this PC only", Bridge.SkillCommand({"type": "skill", "action": "sign_off", "policy": "pi05", "phrase": Phrase}, "password")[1])
            Ok, Text = Bridge.SkillCommand({"type": "skill", "action": "sign_off", "policy": "pi0", "phrase": Phrase}, "local")
            Self.assertFalse(Ok)
            Self.assertIn("Unknown skill policy", Text)
            # pi0.5 on its base checkpoint: refused, nothing written.
            Ok, Text = Bridge.SkillCommand({"type": "skill", "action": "sign_off", "policy": "pi05", "phrase": Phrase}, "local")
            Self.assertFalse(Ok)
            Self.assertIn("not fine-tuned", Text)
            Self.assertFalse(Flags["pi05"].exists() or Flags["smolvla"].exists())
            # SmolVLA's sign-off (no policy named: SmolVLA, as before) signs off SmolVLA only.
            Ok, Text = Bridge.SkillCommand({"type": "skill", "action": "sign_off", "phrase": Phrase}, "local")
            Self.assertTrue(Ok, Text)
            Self.assertTrue(Flags["smolvla"].exists() and not Flags["pi05"].exists())
            State = Bridge.StateMessage()["skills"]
            Self.assertEqual((State["signed_off"], State["policies"]["smolvla"]["signed_off"], State["policies"]["pi05"]["signed_off"]), (True, True, False))
            Self.assertEqual(Bridge.SkillSignOffState(), (True, ""))
            Self.assertFalse(Bridge.SkillSignOffState("pi05")[0])
            # A fine-tuned pi0.5 checkpoint can be signed off, by name, and withdrawing it leaves SmolVLA's alone.
            Pi.Trained, Pi.Sha = True, "tuned-hash"
            Ok, Text = Bridge.SkillCommand({"type": "skill", "action": "sign_off", "policy": "pi05", "phrase": Phrase}, "local")
            Self.assertTrue(Ok, Text)
            Self.assertIn("π0.5", Text)
            Self.assertEqual(json.loads(Flags["pi05"].read_text(encoding="utf-8"))["checkpoint_sha"], "pi05:tuned-hash")
            Self.assertEqual(json.loads(Flags["smolvla"].read_text(encoding="utf-8"))["checkpoint_sha"], "smol-hash")
            Self.assertTrue(Bridge.SkillSignOffState("pi05")[0])
            Pi.Sha = "another-hash"
            Self.assertFalse(Bridge.SkillSignOffState("pi05")[0], "a new pi0.5 checkpoint needs its own sign-off")
            Pi.Sha = "tuned-hash"
            Self.assertTrue(Bridge.SkillCommand({"type": "skill", "action": "withdraw_sign_off", "policy": "pi05"}, "local")[0])
            Self.assertFalse(Flags["pi05"].exists())
            Self.assertTrue(Flags["smolvla"].exists(), "SmolVLA's sign-off is untouched")
            Self.assertEqual((Bridge.SkillSignOffState()[0], Bridge.SkillSignOffState("pi05")[0]), (True, False))
            # A start names its policy too: an unknown one is refused by the bridge, nothing started.
            Ok, Text = Bridge.RunArmCommand({"type": "skill", "action": "start", "task": "pick up the cup", "policy": "openvla"})
            Self.assertFalse(Ok)
            Self.assertIn("Unknown skill policy", Text)
            Self.assertFalse(Bridge.SkillRun.Busy())


class PolicyServerTests(unittest.TestCase):
    """The policy server's side of the two policies, without loading either (no torch, no GPU): which policy a
    checkpoint is, that a server never serves a checkpoint as the other policy, and what makes a pi0.5 checkpoint
    "trained" and gives it its hash (training/TrainPi05.py)."""

    def setUp(Self):
        import sys
        sys.path.insert(0, str(Path(__file__).resolve().parent / "training"))
        Folder = tempfile.TemporaryDirectory()
        Self.addCleanup(Folder.cleanup)
        Self.Root = Path(Folder.name)

    def Checkpoint(Self, Name, Kind, Weights=b"base weights"):
        Folder = Self.Root / Name
        Folder.mkdir(parents=True)
        (Folder / "config.json").write_text(json.dumps({"type": Kind}), encoding="utf-8")
        (Folder / "model.safetensors").write_bytes(Weights)
        return Folder

    def TestTheServerAndTheBridgeAgreeOnThePoliciesAndTheirPorts(Self):
        import SkillPolicyServer
        Self.assertEqual(sorted(SkillPolicyServer.Policies), sorted(SkillPolicy.Policies))
        Moved = {"smolvla": "SO101_SKILL_POLICY_URL", "pi05": "SO101_PI05_POLICY_URL"}   # an environment that points elsewhere
        for Name, Each in SkillPolicyServer.Policies.items():
            if Moved[Name] not in os.environ:
                Self.assertEqual(SkillPolicy.PolicyUrls[Name], f"http://127.0.0.1:{Each['port']}", f"{Name}: where the bridge asks is where the server listens")
        Self.assertEqual((SkillPolicyServer.Policies["smolvla"]["module"], SkillPolicyServer.Policies["pi05"]["module"]), ("TrainSmolVla", "TrainPi05"))
        Self.assertEqual(SkillPolicyServer.Executed, SkillPolicy.ExecuteActions)
        Start = (Path(__file__).resolve().parent / "StartSkillPolicyServer.ps1").read_text(encoding="utf-8")
        Self.assertIn("8767", Start)
        Self.assertIn('"--policy", $Policy', Start)

    def TestACheckpointIsNeverServedAsTheOtherPolicy(Self):
        import SkillPolicyServer
        Smol, Pi = Self.Checkpoint("smol", "smolvla"), Self.Checkpoint("pi", "pi05")
        Self.assertEqual((SkillPolicyServer.KindOf(Smol), SkillPolicyServer.KindOf(Pi)), ("smolvla", "pi05"))
        # Refused before anything is loaded (no torch is imported for it).
        with Self.assertRaisesRegex(ValueError, "holds a smolvla policy, not pi05: pass --policy smolvla"):
            SkillPolicyServer.Policy(Smol, "cpu", None, "pi05")
        with Self.assertRaisesRegex(ValueError, "holds a pi05 policy, not smolvla: pass --policy pi05"):
            SkillPolicyServer.Policy(Pi, "cpu", None, "smolvla")
        with Self.assertRaisesRegex(ValueError, "unknown policy"):
            SkillPolicyServer.Policy(Pi, "cpu", None, "openvla")
        # A run folder resolves to its last checkpoint's pretrained_model, as before.
        Run = Self.Root / "pi05-run"
        Model = Run / "checkpoints" / "000200" / "pretrained_model"
        Model.mkdir(parents=True)
        (Model / "config.json").write_text(json.dumps({"type": "pi05"}), encoding="utf-8")
        (Run / "LAST.txt").write_text(str(Run / "checkpoints" / "000200"), encoding="utf-8")
        Self.assertEqual(SkillPolicyServer.Resolve(str(Run)), Model)
        with Self.assertRaises(FileNotFoundError):
            SkillPolicyServer.Resolve(str(Self.Root / "nothing"))

    def TestOnlyAFineTunedPi05CheckpointCountsAsTrainedAndItsHashCoversBaseAndAdapter(Self):
        import TrainPi05
        Base = Self.Checkpoint("base", "pi05")
        Self.assertEqual(TrainPi05.Trained(Base), (False, TrainPi05.BaseNote))
        Self.assertIn("not fine-tuned", TrainPi05.BaseNote)
        Self.assertEqual(TrainPi05.BaseOf(Base), Base)
        BaseSha = TrainPi05.CheckpointSha(Base)
        Self.assertEqual(len(BaseSha), 16)

        def Tuned(Name, Adapter=b"adapter", **Note):
            Folder = Self.Root / Name
            Folder.mkdir()
            (Folder / "config.json").write_text(json.dumps({"type": "pi05"}), encoding="utf-8")
            (Folder / "adapter_model.safetensors").write_bytes(Adapter)
            (Folder / TrainPi05.TrainingNote).write_text(json.dumps({"policy": "pi05", "base": str(Base), "step": 200, **Note}), encoding="utf-8")
            return Folder
        Smoke, Real, Other = Tuned("smoke", smoke=True), Tuned("real", smoke=False), Tuned("other", b"another adapter", smoke=False)
        Trained, Note = TrainPi05.Trained(Smoke)
        Self.assertFalse(Trained)
        Self.assertIn("smoke test's (200 steps), not a trained policy", Note)
        Self.assertEqual(TrainPi05.Trained(Real), (True, ""))
        Self.assertEqual(TrainPi05.BaseOf(Real), Base)
        # The bridge's side of those answers: neither the base nor a smoke test can be signed off.
        for Folder in (Base, Smoke):
            Yes, Why = TrainPi05.Trained(Folder)
            Health = {"ok": True, "model": "pi05", "checkpoint_sha": TrainPi05.CheckpointSha(Folder), "trained": Yes, "note": Why}
            Self.assertFalse(SkillPolicy.TakeSignOff("pi05", Health, SkillPolicy.SignOffPhrase, Self.Root / "flag.json")[0])
            Self.assertFalse((Self.Root / "flag.json").exists())
        # The hash a sign-off is tied to: the base's and the adapter's together, so another adapter or another base is
        # another checkpoint.
        Shas = {TrainPi05.CheckpointSha(Folder) for Folder in (Base, Real, Other)}
        Self.assertEqual(len(Shas), 3)
        Self.assertEqual(TrainPi05.CheckpointSha(Real), TrainPi05.CheckpointSha(Smoke), "the same base and adapter bytes")
        Before = TrainPi05.CheckpointSha(Real)
        (Base / "model.safetensors").write_bytes(b"other base weights")
        Self.assertNotEqual(TrainPi05.CheckpointSha(Real), Before)
        # The data side is SmolVLA's own (the same units and chunks); pi0.5 takes the scene camera and a wrist camera.
        import TrainSmolVla
        Self.assertEqual((TrainPi05.ChunkSize, TrainPi05.Fps, TrainPi05.Height, TrainPi05.Width),
                         (TrainSmolVla.ChunkSize, TrainSmolVla.Fps, TrainSmolVla.Height, TrainSmolVla.Width))
        Self.assertEqual(TrainPi05.Slots, TrainSmolVla.Slots[:2])
        Self.assertIs(TrainPi05.Shared, TrainSmolVla)


def Target3D(X=-8.0, Y=28.0, Z=1.0, Phrase="cup"):
    """A target as System 2 hands it on once the depth lifted it: a point on the object's top, display frame (cm)."""
    return {"phrase": Phrase, "grid": [500.0, 500.0], "confidence": 0.9, "display_cm": {"x": X, "y": Y, "z": Z}}


def DeskFrame():
    """A camera frame whose calibration says where the desk is (table_z, the display frame), as bridge_server.SkillFrame's."""
    return {"seq": 1, "jpeg": b"\xff\xd8jpeg", "time": time.time(), "camera": {"model": {"table_z": -2.3}, "intrinsics": None}}


def ModelOf(Arm, Target):
    """A display-frame target in the fake arm's model frame, the way the runner places it."""
    Point = SkillRunner.DefaultModelPoint(Arm, Target["display_cm"])
    return np.array([Point[Axis] for Axis in "xyz"])


def InstantRoutes(Arm, Runner, Log, Land=None):
    """Every checked move of the arm (its tip moves: send_ik; its joint moves and the jaws: SendJointMotion), planned and
    certified as always, then finished at once where its route ends (Land(what, goal): where it ends instead). Log gets
    one entry a move: what it was, whether the bridge took it, the runner's phase then, the speed its route ran at and
    its cap, the tool point it left from, and a tip move's target and gripper goal."""
    Sends = {"send_ik": Arm.send_ik, "joints": Arm.SendJointMotion}

    def Finish_(What, Entry, Fallback=None):
        Route = Arm.MotionRoute or {}
        Entry.update(speed=Arm.ActiveMotionSpeedPercent(), speed_cap=Route.get("SpeedCap"), stages=len(Route.get("Path") or []))
        Token = Arm.LastRoute["Token"]
        Goal = dict((Route.get("Path") or [Fallback])[-1])
        Arm.StopMotion("test: the route is done")
        for Joint, Raw in (Land(What, Goal) if Land else Goal).items():
            Arm.bus.position[Joint] = Arm.servos[Joint].present_raw = Raw
        Arm.LastRoute = {"Token": Token, "Done": True}

    def Entry_(What):
        return {"what": What, "phase": Runner.Status.Phase, "from": SkillPolicy.TipOf(Arm, {}).tolist()}

    def SendIk(*Args, **Options):
        Entry = {**Entry_("send_ik"), "target": Options.get("Target"), "gripper_raw": Options.get("GripperRaw")}
        Ok, Text = Sends["send_ik"](*Args, **Options)
        Entry.update(ok=Ok, text=Text)
        if Ok:
            Finish_("send_ik", Entry)
        Log.append(Entry)
        return Ok, Text

    def SendJoints(Targets, Label, *Args, **Options):
        Entry = Entry_(Label)
        Ok, Text = Sends["joints"](Targets, Label, *Args, **Options)
        Entry.update(ok=Ok, text=Text, asked_cap=Options.get("SpeedCap"), grip=Options.get("Grip"))
        if Ok:
            Finish_(Label, Entry, (Options.get("Waypoints") or [Targets])[-1])
        Log.append(Entry)
        return Ok, Text
    Stack = [patch.object(Arm, "send_ik", SendIk), patch.object(Arm, "SendJointMotion", SendJoints)]

    class Both:
        def __enter__(Self_):
            for Each in Stack:
                Each.start()

        def __exit__(Self_, *Exc):
            for Each in reversed(Stack):
                Each.stop()
    return Both()


class ReachTests(unittest.TestCase):
    """Split reach (SkillReach.py, SkillRunner.Reach): before a skill's chunks the bridge's own IK takes the hand to a
    pre-pose a short standoff from System 2's 3D target, as the arm's ordinary checked tip move.

    Geometry   each skill's pre-pose: a pick beside and above the grasp spot, a place above the place spot, a push behind
               the object along the push, the hand's own size counted; the standoff is kept within 1 to 6 cm.
    Gates      the reach is the arm's own send_ik command (the real planner and checks), at the throttle; a solid, a point
               out of reach, a point outside the skill workspace, a fault, another arm's own gate or a Stop refuse or
               end it, nothing forced, and the task goes back to Base with the reason.
    Dry run    plans the pre-pose, shows it and sends nothing.
    Off        with the toggle off (or no 3D target) a skill runs as it did before.
    Timings    each skill's phases are timed and kept (the state, the session record, the training-data episode).
    """

    def setUp(Self):
        Self.Arm, Self.Bus = MakeController()
        Stance(Self.Arm)

    def Runner(Self, *Decisions, SignedOff=True, Space=None, Kept=None):
        Runner = MakeRunner(Self.Arm, StubServer(), Plans(*Decisions), SignedOff=SignedOff, Space=Space)
        Runner.Hooks.Frame = DeskFrame
        if Kept is not None:
            Runner.Hooks.Record = Kept.append
        return Runner

    def Start(Self, Runner, TimeoutS=60.0, **Options):
        Ok, Text = Runner.Command({"type": "skill", "action": "start", "task": "pick up the cup", **Options})
        Self.assertTrue(Ok, Text)
        return Finish(Runner, TimeoutS)

    # --- the geometry

    def TestThePrePoseOfAPickStandsBesideAndAboveTheGraspSpot(Self):
        Target = ModelOf(Self.Arm, Target3D())
        Lowest = {}
        for Standoff in (1.0, 2.0, 6.0):
            for Pitch in (-45.0, 0.0):
                Pose = SkillReach.PrePose(Self.Arm, "pick", Target, Standoff, Pitch, SkillReach.OpenFraction)
                Self.assertTrue(Pose["solved"], Pose)
                Point = np.array([Pose["point"][Axis] for Axis in "xyz"])
                Self.assertEqual((Pose["approach"], Pose["wrist_pitch"], Pose["standoff_cm"]), ([0.0, 0.0, -1.0], Pitch, Standoff))
                # Above: the hand's LOWEST point (not the tool point: the fingers hang below it) is the standoff above
                # the object's top, so the tool point is that plus the hang higher.
                Clear = SkillReach.Clearance(Self.Arm, Pose, Target, SkillReach.OpenFraction)
                Self.assertAlmostEqual(Clear, Standoff, delta=0.2, msg=f"standoff {Standoff} at wrist {Pitch}")
                Self.assertGreater(Pose["hang_cm"], 1.0)
                Self.assertAlmostEqual(Point[2], Target[2] + Standoff + Pose["hang_cm"], delta=0.02)
                # Beside: the tool point is on the fixed finger's pad, so it stands the object's half width and the pad's
                # clearance to the side, away from the moving jaw (the object lies between the open jaws).
                Flat = (Target - Point)[:2]
                Self.assertAlmostEqual(float(np.linalg.norm(Flat)), SkillReach.NominalHalfCm + SkillReach.PadClearCm, delta=0.02)
                _, Closing, _ = SkillReach.Hand(Self.Arm, SkillReach.Solve(Self.Arm, Point, Pitch))
                Self.assertGreater(float(Flat @ Closing[:2]) / float(np.linalg.norm(Flat)), 0.95, "the object is on the moving jaw's side of the pad")
                Lowest[(Standoff, Pitch)] = Point[2] - Pose["hang_cm"]
        Self.assertAlmostEqual(Lowest[(6.0, -45.0)] - Lowest[(1.0, -45.0)], 5.0, delta=0.05)
        Self.assertEqual(Pose["words"], "6 cm above the grasp spot")

    def TestThePrePoseOfAPlaceStandsAboveThePlaceSpotWithWhatItHolds(Self):
        Spot = ModelOf(Self.Arm, Target3D(-13.0, 30.0, -2.3))
        Empty = SkillReach.PrePose(Self.Arm, "place", Spot, 2.0, -45.0)
        Self.assertTrue(Empty["solved"], Empty)
        Self.assertEqual(Empty["approach"], [0.0, 0.0, -1.0])
        Self.assertAlmostEqual(SkillReach.Clearance(Self.Arm, Empty, Spot), 2.0, delta=0.2)
        # What the hand holds hangs below it: the pre-pose stands that much higher, so the held object is the standoff
        # above the spot, not pressed into it.
        Holding = SkillReach.PrePose(Self.Arm, "place", Spot, 2.0, -45.0, None, 6.0)
        Self.assertAlmostEqual(Holding["point"]["z"], Spot[2] + 2.0 + 6.0, delta=0.02)
        Self.assertGreater(Holding["point"]["z"], Empty["point"]["z"] + 3.0)
        Self.assertEqual(Holding["words"], "2 cm above the place spot")
        # A small held object does not bring the hand itself nearer than the standoff.
        Small = SkillReach.PrePose(Self.Arm, "place", Spot, 2.0, -45.0, None, 0.5)
        Self.assertAlmostEqual(Small["point"]["z"], Empty["point"]["z"], delta=0.02)

    def TestThePrePoseOfAPushStandsBehindTheObjectAlongThePush(Self):
        Target = ModelOf(Self.Arm, Target3D())
        Away = np.array([Target[0], Target[1], 0.0]) / float(np.hypot(Target[0], Target[1]))
        for Standoff in (1.0, 2.0, 4.0):
            Pose = SkillReach.PrePose(Self.Arm, "push", Target, Standoff, -45.0, 0.0)
            Self.assertTrue(Pose["solved"], Pose)
            Point = np.array([Pose["point"][Axis] for Axis in "xyz"])
            Self.assertTrue(np.allclose(Pose["approach"], Away, atol=2e-3), "the push goes straight away from the pan axis")
            Back = Target - Point
            # Behind it along the push, not to its side: the hand's leading point is the standoff short of the object's
            # near side (its half width in front of the point System 2 gave).
            Self.assertAlmostEqual(float(Back @ Away), SkillReach.NominalHalfCm + Standoff + Pose["lead_cm"], delta=0.02)
            Self.assertLess(abs(float(Back[0] * Away[1] - Back[1] * Away[0])), 0.02)
            Self.assertAlmostEqual(SkillReach.Clearance(Self.Arm, Pose, Target, 0.0), Standoff, delta=0.2)
            # And its underside a little above the object's top, so the reach never sweeps into it.
            Self.assertAlmostEqual(Point[2] - Pose["hang_cm"], Target[2] + SkillReach.PushRiseCm, delta=0.02)
        Self.assertEqual(Pose["words"], "4 cm behind it along the push")
        # Toward a place System 2 gave: behind the object on the far side from that place.
        Goal = Target + np.array([10.0, 0.0, 0.0])
        Side = SkillReach.PrePose(Self.Arm, "push", Target, 2.0, -45.0, 0.0, 0.0, Goal)
        Self.assertTrue(np.allclose(Side["approach"], [1.0, 0.0, 0.0], atol=1e-6))
        Self.assertLess(Side["point"]["x"], Target[0] - SkillReach.NominalHalfCm - 2.0)
        Self.assertAlmostEqual(Side["point"]["y"], Target[1], delta=0.02)

    def TestTheStandoffIsKeptWithinOneToSixAndTheWristFollowsThePreset(Self):
        Self.assertEqual((SkillReach.StandoffDefaultCm, SkillReach.StandoffMinCm, SkillReach.StandoffMaxCm), (2.0, 1.0, 6.0))
        for Said, Kept in ((None, 2.0), (2, 2.0), (3.5, 3.5), (0.2, 1.0), (-4, 1.0), (9, 6.0), (6.0, 6.0), (1, 1.0),
                           ("3", 2.0), (True, 2.0), (float("nan"), 2.0), (float("inf"), 2.0), ([3], 2.0)):
            Self.assertEqual(SkillReach.ClampStandoff(Said), Kept, repr(Said))
        # A pick tries the app's wrist preset; Auto goes by the object's height as the GRASP PLAN's Auto does.
        Self.assertEqual(SkillReach.WristPresets, {"horizontal": 0.0, "angled": -45.0, "above": -90.0})
        Self.assertEqual(SkillReach.Pitches("pick", "auto", 0.3, 0.0), [-90.0, -45.0], "low: from above, then 45 down")
        Self.assertEqual(SkillReach.Pitches("pick", "auto", 6.3, 0.0), [0.0, -45.0], "upright: level, then 45 down")
        Self.assertEqual(SkillReach.Pitches("pick", "auto", 3.5, 0.0), [-45.0])
        Self.assertEqual(SkillReach.Pitches("pick", "auto", None, 0.0), [-45.0], "no desk known: 45 down")
        for Preset, Pitch in SkillReach.WristPresets.items():
            Self.assertEqual(SkillReach.Pitches("pick", Preset, 0.3, 0.0), [Pitch])
        # A place keeps the tilt the hand has (what it holds is not turned); a push goes 45 down.
        Self.assertEqual(SkillReach.Pitches("place", "above", 0.3, -20.04), [-20.0, -45.0])
        Self.assertEqual(SkillReach.Pitches("place", "auto", 0.3, -45.3), [-45.3])
        Self.assertEqual(SkillReach.Pitches("push", "horizontal", 6.3, 0.0), [-45.0])
        for Said, Kept in (("above", "above"), ("auto", "auto"), (None, "auto"), ("sideways", "auto"), (45, "auto")):
            Self.assertEqual(SkillReach.NormalizePreset(Said), Kept)
        Self.assertEqual(SkillRunner.HeightOf(Target3D(Z=1.0), DeskFrame()), 3.3)
        Self.assertIsNone(SkillRunner.HeightOf(Target3D(), {"seq": 1}))
        Self.assertIsNone(SkillRunner.HeightOf({"phrase": "cup"}, DeskFrame()))

    # --- a signed-off run

    def TestASignedOffPickReachesByTheArmsOwnTipMoveThenThePolicyTakesOver(Self):
        Log, Kept, Commands = [], [], []
        Self.Arm.SetMotionSpeed(30)
        Runner = Self.Runner({"skill": "pick", "target": Target3D()}, SignedOff=True, Kept=Kept)
        Real = Self.Arm.handle_command
        with InstantRoutes(Self.Arm, Runner, Log), patch.object(Self.Arm, "handle_command", lambda Message, *A, **K: (Commands.append(dict(Message)) or Real(Message, *A, **K))):
            Runner.Command({"type": "skill", "action": "start", "task": "pick up the cup"})
            End = time.monotonic() + 60
            while len(Log) < 3 and Runner.Busy() and time.monotonic() < End:
                time.sleep(0.01)
            Runner.Command({"type": "skill", "action": "stop"})
            State = Finish(Runner)
        Self.assertGreaterEqual(len(Log), 3, State)
        Reach, First = Log[0], Log[1]
        # The reach comes first, as the arm's own send_ik command (what a page sends for a tip move), and it is planned and
        # certified by the bridge (the route it started has stages).
        Self.assertEqual(Runner.Sent[0], (Self.Arm.Label(), "pick reach"))
        Self.assertEqual(Runner.Sent[1], (Self.Arm.Label(), "pick chunk 1"))
        Self.assertEqual([Each["type"] for Each in Commands], ["send_ik"], "one command, the tip move")
        Self.assertEqual((Reach["what"], Reach["ok"], Reach["phase"]), ("send_ik", True, "reach"), Reach)
        Self.assertGreaterEqual(Reach["stages"], 1)
        Pose = State["reach"]
        Self.assertEqual((Pose["ok"], Pose["planned"], Pose["sent"], Pose["skill"], Pose["arm"], Pose["standoff_cm"]), (True, True, True, "pick", "right", 2.0), Pose)
        Self.assertEqual(Commands[0]["target"], {**Pose["model_cm"], "wrist_pitch": Pose["wrist_pitch"]})
        Self.assertEqual(Reach["target"], Commands[0]["target"])
        # It is where the geometry says: the standoff above the grasp spot, beside it, in the arm's own frame.
        Target = ModelOf(Self.Arm, Target3D())
        Expected = SkillReach.PrePose(Self.Arm, "pick", Target, 2.0, Pose["wrist_pitch"], SkillReach.OpenFraction)
        Self.assertEqual(Pose["words"], "2 cm above the grasp spot")
        Self.assertAlmostEqual(Pose["model_cm"]["z"], Target[2] + 2.0 + Pose["hang_cm"], delta=0.05)
        Self.assertAlmostEqual(float(np.hypot(Pose["model_cm"]["x"] - Target[0], Pose["model_cm"]["y"] - Target[1])),
                               SkillReach.NominalHalfCm + SkillReach.PadClearCm, delta=0.05)
        Self.assertAlmostEqual(Expected["hang_cm"], Pose["hang_cm"], delta=0.3)
        # Shown in the display frame, beside the target System 2 gave (the model frame's x mirrored).
        Self.assertEqual(Pose["target_cm"], Target3D()["display_cm"])
        Self.assertAlmostEqual(Pose["point_cm"]["z"] - 1.0, Pose["model_cm"]["z"] - Target[2], delta=0.02)
        Self.assertAlmostEqual(Pose["point_cm"]["x"] - -8.0, -(Pose["model_cm"]["x"] - Target[0]), delta=0.02)
        # A normal move: at the throttle (30% here), not under the skill speed cap, and it opens the jaws on the way.
        Self.assertEqual((Reach["speed"], Reach["speed_cap"]), (30, None), Reach)
        Jaws = Self.Arm.servos["gripper"]
        Self.assertEqual((Pose["jaws"], Reach["gripper_raw"]), ("open", int(Self.Arm._fraction_to_raw(Jaws, SkillReach.OpenFraction))))
        # Then the policy's chunks start from the pre-pose, at the skill speed cap, as before.
        Self.assertEqual((First["what"], First["ok"], First["phase"]), ("pick chunk 1", True, "policy"), First)
        Self.assertLess(float(np.linalg.norm(np.array(First["from"]) - np.array([Pose["model_cm"][Axis] for Axis in "xyz"]))), 0.2,
                        "the first chunk leaves from the pre-pose")
        for Chunk in Log[1:]:
            Self.assertEqual((Chunk["phase"], Chunk["asked_cap"], Chunk["speed_cap"], Chunk["speed"]),
                             ("policy", SkillPolicy.SpeedCapPercent, SkillPolicy.SpeedCapPercent, SkillPolicy.SpeedCapPercent), Chunk)
        Self.assertTrue(State["moved"])
        Self.assertEqual((State["split_reach"], State["standoff_cm"], State["phase"]), (True, 2.0, ""))
        # Blended: the reach ended as planned at the pre-pose, so the first look followed it with no settle.
        Self.assertEqual((Pose["blended"], Pose["settle_why"], Pose["settle_ms"]), (True, "", 0), Pose)

    def TestAPushShutsTheJawsFirstAndAHeldObjectIsNotLetGo(Self):
        Log = []
        Runner = Self.Runner({"skill": "push", "target": Target3D()}, SignedOff=True)
        with InstantRoutes(Self.Arm, Runner, Log):
            Runner.Command({"type": "skill", "action": "start", "task": "push the cup"})
            End = time.monotonic() + 60
            while len(Log) < 3 and Runner.Busy() and time.monotonic() < End:
                time.sleep(0.01)
            Runner.Command({"type": "skill", "action": "stop"})
            State = Finish(Runner)
        # Shut first (the jaws' own checked move, as the close_gripper skill's), then the reach with no gripper goal.
        Self.assertEqual([Each[1] for Each in Runner.Sent[:3]], ["push reach jaws", "push reach", "push chunk 1"], Runner.Sent)
        Self.assertEqual((Log[0]["what"], Log[0]["grip"], Log[0]["asked_cap"], Log[0]["phase"]), ("gripper", "normal", SkillPolicy.SpeedCapPercent, "reach"), Log[0])
        Self.assertEqual((Log[1]["what"], Log[1]["gripper_raw"], Log[1]["ok"]), ("send_ik", None, True), Log[1])
        Self.assertEqual((State["reach"]["jaws"], State["reach"]["words"]), ("shut", "2 cm behind it along the push"))
        # Jaws that hold something are left as they are: a pick's reach does not open them.
        Stance(Self.Arm)
        Servo = Self.Arm.servos["gripper"]
        Self.Arm.bus.position["gripper"] = Servo.present_raw = Servo.target_raw = Self.Arm._fraction_to_raw(Servo, 0.2)
        Self.assertTrue(SkillRunner.Holds(Self.Arm))
        Log.clear()
        Runner = Self.Runner({"skill": "pick", "target": Target3D()}, SignedOff=True)
        with InstantRoutes(Self.Arm, Runner, Log):
            Runner.Command({"type": "skill", "action": "start", "task": "pick up the cup"})
            End = time.monotonic() + 60
            while len(Log) < 1 and Runner.Busy() and time.monotonic() < End:
                time.sleep(0.01)
            Runner.Command({"type": "skill", "action": "stop"})
            State = Finish(Runner)
        Self.assertEqual((Log[0]["what"], Log[0]["gripper_raw"]), ("send_ik", None), Log[0])
        Self.assertIsNone(State["reach"]["jaws"])

    def TestAPlaceReachesAboveWhereItGoesNotWhereItWasPickedUp(Self):
        # Holding something (the jaws stopped partway), dry: the pre-pose is over the place System 2 gave, the held object
        # counted as hanging below the hand, and the jaws are left alone.
        Servo = Self.Arm.servos["gripper"]
        Self.Arm.bus.position["gripper"] = Servo.present_raw = Servo.target_raw = Self.Arm._fraction_to_raw(Servo, 0.2)
        Spot = Target3D(-13.0, 30.0, -2.3, "the tray")
        Runner = Self.Runner({"skill": "place", "target": Target3D(), "place": Spot}, SignedOff=False)
        State = Self.Start(Runner)
        Self.assertEqual(State["state"], "dry_run", State)
        Pose = State["reach"]
        Self.assertEqual((Pose["skill"], Pose["words"], Pose["jaws"], Pose["target_cm"]), ("place", "2 cm above the place spot", None, Spot["display_cm"]))
        Where = ModelOf(Self.Arm, Spot)
        Self.assertAlmostEqual(Pose["model_cm"]["z"], Where[2] + 2.0 + max(SkillReach.HeldDropCm, Pose["hang_cm"]), delta=0.05)
        Self.assertLess(float(np.hypot(Pose["model_cm"]["x"] - Where[0], Pose["model_cm"]["y"] - Where[1])), SkillReach.NominalHalfCm + SkillReach.PadClearCm + 0.05)
        Self.assertEqual(Runner.Sent, [])
        # What a pick of this run took hangs its own height below the hand: the pre-pose stands that much higher.
        Stance(Self.Arm)
        Runner = Self.Runner({"skill": "place", "target": Target3D(), "place": Spot}, SignedOff=False)
        Runner.Carrying.add("right")
        Runner.CarriedDrop["right"] = 7.0
        State = Self.Start(Runner)
        Self.assertEqual(State["state"], "dry_run", State)
        Self.assertAlmostEqual(State["reach"]["model_cm"]["z"], Where[2] + 2.0 + 7.0, delta=0.05)
        # Holding nothing, a place stands the hand itself the standoff above the spot.
        Stance(Self.Arm)
        Runner = Self.Runner({"skill": "place", "target": Target3D(), "place": Spot}, SignedOff=False)
        State = Self.Start(Runner)
        Self.assertAlmostEqual(State["reach"]["model_cm"]["z"], Where[2] + 2.0 + State["reach"]["hang_cm"], delta=0.05)

    def TestThePitchTheBridgeNamesIsTriedWhereThePresetDoesNotReach(Self):
        # A low thing out to the side of the desk: Auto asks for straight down, which the arm does not reach there; the
        # bridge's own refusal names the wrist pitch that does, and that one is tried next.
        import re
        Low = Target3D(-30.0, 30.0, 0.0, "red candy wrapper")
        Runner = Self.Runner({"skill": "pick", "target": Low}, SignedOff=False)
        State = Self.Start(Runner)
        Self.assertEqual(State["state"], "dry_run", State)
        Tried = State["reach"]["tried"]
        Self.assertEqual((Tried[0]["wrist_pitch"], Tried[0]["ok"]), (-90.0, False), Tried)
        Named = float(re.search(SkillRunner.PitchHint, Tried[0]["why"]).group(1))
        Self.assertEqual(Tried[1]["wrist_pitch"], Named, Tried)
        Self.assertTrue(Tried[-1]["ok"] and -80.0 < State["reach"]["wrist_pitch"] < -20.0, State["reach"])
        Self.assertEqual(State["reach"]["wrist_pitch"], Tried[-1]["wrist_pitch"])
        Self.assertLessEqual(len(Tried), SkillReach.MaxAttempts)
        Self.assertEqual(Runner.Sent, [])

    # --- the gates

    def Refused(Self, Decision, Words, Space=None, Before=None, **Options):
        """The pre-pose of Decision is refused, signed off and dry alike: handed back with Words, nothing sent."""
        for SignedOff in (True, False):
            Stance(Self.Arm)
            if Before:
                Before()
            Runner = Self.Runner(Decision, SignedOff=SignedOff, Space=Space)
            Writes = list(Self.Bus.writes)
            with patch.object(Self.Arm, "send_ik", lambda *A, **K: Self.fail("a refused pre-pose was sent")), \
                    patch.object(Self.Arm, "SendJointMotion", lambda *A, **K: Self.fail("a chunk ran after a refused pre-pose")):
                State = Self.Start(Runner, **Options)
            Self.assertEqual(State["state"], "handed_back", f"signed off {SignedOff}: {State}")
            Self.assertIn(Words, State["hand_back"], f"signed off {SignedOff}")
            Self.assertIn("pre-pose", State["hand_back"])
            Self.assertEqual(Runner.Sent, [], "nothing sent")
            Self.assertEqual(Self.Bus.writes, Writes, "nothing written to the servos")
            Self.assertFalse(State["moved"])
            Self.assertIsNone(Self.Arm.MotionRoute)
            Self.assertEqual((State["reach"]["ok"], State["reach"]["sent"]), (False, False), State["reach"])
            Self.assertIn(Words, State["reach"]["why"])
            Self.assertEqual((State["phases"][-1]["ended"], State["phases"][-1]["chunks"], State["phases"][-1]["looks"]), ("handed_back", 0, 0),
                             "the policy was never asked")
        return State

    def TestAPrePoseOutOfReachHandsBackWithTheBridgesReason(Self):
        State = Self.Refused({"skill": "pick", "target": Target3D(-8.0, 70.0, 1.0)}, "unreachable")
        Self.assertTrue(all(not Each["ok"] for Each in State["reach"]["tried"]), State["reach"])
        Self.assertIn("pick's pre-pose (2 cm above the grasp spot) was refused: IK target is unreachable", State["hand_back"])

    def TestAPrePoseInsideASolidIsRefusedByTheBridgesRouteCheck(Self):
        Target = ModelOf(Self.Arm, Target3D())
        Pose = SkillReach.PrePose(Self.Arm, "pick", Target, 2.0, -45.0, SkillReach.OpenFraction)
        Point = np.array([Pose["point"][Axis] for Axis in "xyz"])

        def Solid():
            Self.Arm.DemoSolids = [{"label": "the test solid", "bounds": [(Point - 3).tolist(), (Point + 3).tolist()]}]
        Self.Refused({"skill": "pick", "target": Target3D()}, "the test solid", Before=Solid)

    def TestAPrePoseOutsideTheSkillWorkspaceIsRefusedBeforeAnyPlan(Self):
        # A flat thing on the desk under a low box floor, and a point past the box's reach: the pre-pose is where the
        # policy would start, so its tool point must lie in the skill workspace as every chunk's must.
        with patch.object(Self.Arm, "PrePlanIk", lambda *A, **K: Self.fail("planned a pre-pose outside the skill workspace")):
            Self.Refused({"skill": "push", "target": Target3D(-8.0, 28.0, -2.0)}, "outside the skill workspace",
                         Space={"default": {"x": [-100, 100], "y": [-100, 100], "z": [5, 100], "reach": 200}})
            State = Self.Refused({"skill": "pick", "target": Target3D(-8.0, 70.0, 1.0)}, "outside the skill workspace 6..42 cm", Space=Workspace)
        Self.assertIn("the pre-pose's tool point's y", State["hand_back"])

    def TestAFaultOrAnotherArmsOwnGateRefusesTheReach(Self):
        def Fault():
            Self.Arm.MotionFault = "Test fault"
        Self.Refused({"skill": "pick", "target": Target3D()}, "a motion fault is latched", Before=Fault)
        Self.Arm.MotionFault = None
        # An arm with its own gate for a tip move (the left arm's: its zero pose, its mount, its servos' offsets) is asked
        # first, as its send_ik command asks, and its refusal is the answer.
        Gate = "The left arm's mount is not confirmed. No motion sent."
        with patch.object(Self.Arm, "MotionGate", lambda Command: Gate if Command == "send_ik" else None, create=True), \
                patch.object(Self.Arm, "PrePlanIk", lambda *A, **K: Self.fail("planned past the arm's own gate")):
            Self.Refused({"skill": "pick", "target": Target3D()}, "mount is not confirmed")

    def TestTheBridgeRefusingTheSendHandsBack(Self):
        # Planned, then refused at the send (the arm's state changed meanwhile): nothing forced, no chunk follows.
        Runner = Self.Runner({"skill": "pick", "target": Target3D()}, SignedOff=True)
        with patch.object(Self.Arm, "send_ik", lambda *A, **K: (False, "Cannot move: the serial link is down")), \
                patch.object(Self.Arm, "SendJointMotion", lambda *A, **K: Self.fail("a chunk ran after a refused reach")):
            State = Self.Start(Runner)
        Self.assertEqual(State["state"], "handed_back", State)
        Self.assertIn("the bridge refused the reach to the pick's pre-pose: Cannot move: the serial link is down", State["hand_back"])
        Self.assertEqual((State["reach"]["planned"], State["reach"]["ok"], State["reach"]["sent"]), (True, False, False))
        Self.assertFalse(State["moved"])

    def TestStopDuringTheReachEndsTheRunAndHoldsTheArm(Self):
        Runner = Self.Runner({"skill": "pick", "target": Target3D()}, SignedOff=True)
        Ok, Text = Runner.Command({"type": "skill", "action": "start", "task": "pick up the cup"})
        Self.assertTrue(Ok, Text)
        End = time.monotonic() + 60
        while not (Self.Arm.MotionInProgress() and Runner.Sent) and Runner.Busy() and time.monotonic() < End:
            time.sleep(0.01)
        Self.assertTrue(Self.Arm.MotionInProgress(), f"the reach's route runs: {Runner.State()}")
        Self.assertEqual((Runner.Sent, Runner.State()["phase"]), ([(Self.Arm.Label(), "pick reach")], "reach"))
        # The page's Stop, as the bridge's queue runs it: the preempt generation moves on, then the arms stop.
        Bridge.BumpPreemptGeneration()
        with patch.object(Bridge, "controller", Self.Arm), patch.dict(Bridge.SecondArms, {}, clear=True):
            Ok, Text = Bridge.RunArmCommand({"type": "stop_motion"})
        Self.assertTrue(Ok, Text)
        State = Finish(Runner)
        Self.assertEqual(State["state"], "stopped", State)
        Self.assertFalse(Self.Arm.MotionInProgress())
        Self.assertEqual(Runner.Sent, [(Self.Arm.Label(), "pick reach")], "no chunk after the Stop")
        Self.assertEqual((State["phases"][-1]["ended"], State["phases"][-1]["chunks"]), ("stopped", 0))
        # A Stop that lands just as the reach is sent: the bridge refuses the move under the motor lock, like any command
        # queued before a Stop, and the run ends as a Stop (not as a hand-back, which would start Base).
        Stance(Self.Arm)
        Runner = Self.Runner({"skill": "pick", "target": Target3D()}, SignedOff=True)
        Real, Replies = Self.Arm.handle_command, []

        def StopThenSend(Message, *Args, **Options):
            Bridge.BumpPreemptGeneration()
            Replies.append(Real(Message, *Args, **Options))
            return Replies[-1]
        with patch.object(Self.Arm, "handle_command", StopThenSend):
            State = Self.Start(Runner)
        Self.assertEqual(len(Replies), 1)
        Self.assertFalse(Replies[0][0])
        Self.assertIn("Stop, Hold or Coast was pressed after it was sent", Replies[0][1])
        Self.assertEqual(State["state"], "stopped", State)
        Self.assertIsNone(Self.Arm.MotionRoute, "the reach never started")
        Self.assertFalse(State["moved"])

    # --- dry, off, and what is kept

    def TestADryRunPlansThePrePoseShowsItAndSendsNothing(Self):
        Kept = []
        Runner = Self.Runner({"skill": "pick", "target": Target3D()}, SignedOff=False, Kept=Kept)
        Writes, Asked = list(Self.Bus.writes), []
        Real = Self.Arm.PrePlanIk
        with patch.object(Self.Arm, "send_ik", lambda *A, **K: Self.fail("a dry run sent the reach")), \
                patch.object(Self.Arm, "SendJointMotion", lambda *A, **K: Self.fail("a dry run sent a move")), \
                patch.object(Self.Arm, "PrePlanIk", lambda *A, **K: (Asked.append(A) or Real(*A, **K))):
            Ok, Text = Runner.Command({"type": "skill", "action": "start", "task": "pick up the cup"})
            Self.assertIn("dry", Text)
            State = Finish(Runner, 60)
        Self.assertEqual((State["state"], State["dry_run"], State["moved"]), ("dry_run", True, False), State)
        Self.assertEqual(Runner.Sent, [])
        Self.assertEqual(Self.Bus.writes, Writes, "nothing written to the servos")
        Self.assertIsNone(Self.Arm.MotionRoute)
        # The pre-pose was planned by the bridge (its IK and route planner) and is in the state for the app to show.
        Self.assertEqual(len(Asked), 1)
        Pose = State["reach"]
        Self.assertEqual((Pose["ok"], Pose["planned"], Pose["sent"], Pose["dry_run"]), (True, True, False, True), Pose)
        Self.assertEqual(Asked[0][0], {**Pose["model_cm"], "wrist_pitch": Pose["wrist_pitch"]})
        Self.assertGreaterEqual(Pose["stages"], 1)
        Self.assertEqual(sorted(Pose["point_cm"]), ["x", "y", "z"])
        Self.assertIn("dry run: pre-pose planned (2 cm above the grasp spot, wrist -45 deg", State["text"])
        Self.assertIn("not sent", State["text"])
        # And the rest runs dry exactly as before: the policy proposes from where the arm stands, the gate and the route
        # certification run.
        Self.assertIn("chunk 1 certified", State["text"])
        Self.assertTrue(any(Entry["stage"] == "certify" for Entry in State["timings"]))
        Self.assertTrue(any(Entry["stage"] == "reach_plan" and Entry["ok"] for Entry in State["timings"]))
        Self.assertEqual((Kept[0]["dry_run"], Kept[0]["reach_ms"], Kept[0]["chunks"], Kept[0]["looks"], Kept[0]["reach"]["sent"]), (True, None, 0, 1, False))
        json.dumps(State)

    def TestWithSplitReachOffOrNo3dTargetASkillRunsAsBefore(Self):
        for Options, Target, Why in (({"split_reach": False}, Target3D(), None), ({}, {"phrase": "cup"}, "no 3D target")):
            Stance(Self.Arm)
            Start = SkillPolicy.TipOf(Self.Arm, {}).tolist()
            Log, Kept = [], []
            Runner = Self.Runner({"skill": "pick", "target": Target}, SignedOff=True, Kept=Kept)
            with InstantRoutes(Self.Arm, Runner, Log), patch.object(Self.Arm, "PrePlanIk", lambda *A, **K: Self.fail("a pre-pose was planned")), \
                    patch.object(Self.Arm, "handle_command", lambda *A, **K: Self.fail("a reach was sent")):
                Runner.Command({"type": "skill", "action": "start", "task": "pick up the cup", **Options})
                End = time.monotonic() + 30
                while len(Log) < 2 and Runner.Busy() and time.monotonic() < End:
                    time.sleep(0.01)
                Runner.Command({"type": "skill", "action": "stop"})
                State = Finish(Runner)
            Self.assertGreaterEqual(len(Log), 2, State)
            # The first thing sent is the policy's first chunk, from where the arm stood, at the skill speed cap.
            Self.assertEqual(Runner.Sent[0], (Self.Arm.Label(), "pick chunk 1"))
            Self.assertEqual((Log[0]["what"], Log[0]["from"], Log[0]["asked_cap"], Log[0]["phase"]), ("pick chunk 1", Start, SkillPolicy.SpeedCapPercent, "policy"))
            Self.assertTrue(all("reach" not in What for _, What in Runner.Sent), Runner.Sent)
            Self.assertIsNone(State["reach"])
            Self.assertEqual(State["split_reach"], Options.get("split_reach", True))
            Self.assertEqual((Kept[0]["split_reach"], Kept[0]["plan_ms"], Kept[0]["reach_ms"], Kept[0]["handoff_ms"]), (False, 0, None, None))
            Self.assertEqual(Kept[0]["reach"], None if Why is None else {"skipped": Why})
            Self.assertFalse(any(Entry["stage"].startswith("reach") for Entry in State["timings"]))
        # Dry and off: what a dry run always said, with no pre-pose in it.
        Stance(Self.Arm)
        Runner = Self.Runner({"skill": "pick", "target": Target3D()}, SignedOff=False)
        with patch.object(Self.Arm, "PrePlanIk", lambda *A, **K: Self.fail("a pre-pose was planned")):
            State = Self.Start(Runner, split_reach=False)
        Self.assertEqual(State["state"], "dry_run")
        Self.assertRegex(State["text"], r"dry run: chunk 1 certified \(\d+ waypoints, confidence 0\.9\)")
        Self.assertNotIn("pre-pose", State["text"])

    def TestTheStartsSettingsAreReadAndTheStandoffClamped(Self):
        Runner = Self.Runner({"skill": "pick", "target": Target3D()}, SignedOff=False)
        State = Runner.State()
        Self.assertEqual((State["split_reach"], State["standoff_cm"], State["phase"], State["reach"], State["phases"]), (True, 2.0, "", None, []),
                         "on by default, 2 cm")
        Self.assertTrue(SkillRunner.SplitReachDefault)
        for Said in ("off", 0, "false", [False]):
            Ok, Text = Runner.Command({"type": "skill", "action": "start", "task": "pick up the cup", "split_reach": Said})
            Self.assertFalse(Ok, repr(Said))
            Self.assertIn("split_reach is true or false", Text)
            Self.assertFalse(Runner.Busy())
        Heights = {}
        for Said, Kept in ((None, 2.0), (4, 4.0), (9, 6.0), (0.2, 1.0), ("wide", 2.0)):
            Stance(Self.Arm)
            Runner = Self.Runner({"skill": "pick", "target": Target3D()}, SignedOff=False)
            State = Self.Start(Runner, **({} if Said is None else {"standoff_cm": Said}), wrist_preset="angled")
            Self.assertEqual((State["state"], State["standoff_cm"], State["reach"]["standoff_cm"], State["wrist_preset"]), ("dry_run", Kept, Kept, "angled"), repr(Said))
            Self.assertEqual(State["reach"]["words"], f"{Kept:g} cm above the grasp spot")
            Heights[Kept] = State["reach"]["model_cm"]["z"]
        Self.assertAlmostEqual(Heights[6.0] - Heights[1.0], 5.0, delta=0.05)
        Self.assertAlmostEqual(Heights[4.0] - Heights[2.0], 2.0, delta=0.05)
        # The wrist preset the page names is the first pitch a pick's pre-pose is tried at.
        Stance(Self.Arm)
        Runner = Self.Runner({"skill": "pick", "target": Target3D(-13.0, 30.0, 4.0)}, SignedOff=False)
        State = Self.Start(Runner, wrist_preset="horizontal")
        Self.assertEqual((State["reach"]["tried"][0]["wrist_pitch"], State["reach"]["wrist_pitch"]), (0.0, 0.0), State["reach"])

    def TestEachSkillsPhasesAreTimedAndKept(Self):
        Log, Kept, Calls = [], [], {"n": 0}

        def Actions(State):   # as RunnerTests' pick: it moves, closes the jaws on its second chunk, then stands still
            Calls["n"] += 1
            Move = np.array([0, 0, 0, 0.15, 0, 0]) if Calls["n"] == 1 else np.zeros(6)
            Out = [list(np.array(State) + Move * Step) for Step in range(1, 51)]
            return [[*Each[:5], 0.0] for Each in Out] if Calls["n"] == 2 else Out
        Runner = MakeRunner(Self.Arm, StubServer(Actions=Actions), Plans({"skill": "pick", "target": Target3D()}, {"skill": "done"}))
        Runner.Hooks.Frame, Runner.Hooks.Record = DeskFrame, Kept.append
        with InstantRoutes(Self.Arm, Runner, Log):
            State = Self.Start(Runner)
        Self.assertEqual(State["state"], "done", State)
        Self.assertEqual(len(Kept), 1, "one record a skill")
        Entry = Kept[0]
        Self.assertEqual(State["phases"], [Entry], "the state carries the same record")
        Self.assertEqual((Entry["task"], Entry["policy"], Entry["skill"], Entry["arm"], Entry["object"], Entry["dry_run"], Entry["split_reach"], Entry["standoff_cm"]),
                         ("pick up the cup", "smolvla", "pick", "right", "cup", False, True, 2.0))
        # Planning, the reach, the settle, the hand-off, the policy's looks and its chunks, each in milliseconds.
        for Key in ("plan_ms", "reach_ms", "settle_ms", "handoff_ms", "look_ms", "gate_ms", "chunk_ms", "jaws_ms", "policy_ms", "total_ms"):
            Self.assertIsInstance(Entry[Key], int, Key)
            Self.assertGreaterEqual(Entry[Key], 0, Key)
        Self.assertGreaterEqual(Entry["total_ms"], Entry["plan_ms"] + Entry["reach_ms"] + Entry["settle_ms"])
        Self.assertGreaterEqual(Entry["total_ms"], Entry["policy_ms"])
        Self.assertEqual(Entry["looks"], Calls["n"])
        Self.assertEqual(Entry["chunks"], len([Each for Each in Log if "chunk" in Each["what"]]))
        Self.assertEqual((Entry["blended"], Entry["settle_ms"], Entry["ended"]), (True, 0, "ended"))
        Self.assertEqual(Entry["outcome"], State["history"][-1].split(": ", 1)[1])
        Self.assertEqual((Entry["reach"]["sent"], Entry["reach"]["reach_ms"], Entry["reach"]["plan_ms"]), (True, Entry["reach_ms"], Entry["plan_ms"]))
        Self.assertFalse(any(Key.startswith("_") for Key in Entry), "nothing private is kept")
        json.dumps(Entry)
        Stages = [Each["stage"] for Each in Runner.Status.Timings]
        Self.assertLess(Stages.index("reach_plan"), Stages.index("reach"))
        Self.assertLess(Stages.index("reach"), Stages.index("system1"))
        # With blending off, or a reach that did not end at the pre-pose, the first look waits for a short settle.
        for Land, Words in ((None, "blending is off"), (lambda What, Goal: {} if What == "send_ik" else Goal, "cm from the pre-pose")):
            Stance(Self.Arm)
            Kept.clear()
            Log.clear()
            Runner = Self.Runner({"skill": "pick", "target": Target3D()}, SignedOff=True, Kept=Kept)
            with InstantRoutes(Self.Arm, Runner, Log, Land), patch.object(SkillRunner, "BlendReach", Land is not None):
                Runner.Command({"type": "skill", "action": "start", "task": "pick up the cup"})
                End = time.monotonic() + 60
                while len(Log) < 2 and Runner.Busy() and time.monotonic() < End:
                    time.sleep(0.01)
                Phase = Log[1]["phase"] if len(Log) > 1 else None
                Runner.Command({"type": "skill", "action": "stop"})
                State = Finish(Runner)
            Self.assertEqual((Kept[0]["blended"], State["reach"]["blended"], Phase), (False, False, "policy"), Words)
            Self.assertIn(Words, State["reach"]["settle_why"])
            Self.assertGreaterEqual(Kept[0]["settle_ms"], int(SkillRunner.SettleS * 1000) - 60, Words)
            Self.assertGreaterEqual(Kept[0]["handoff_ms"], Kept[0]["settle_ms"], Words)
            Self.assertTrue(any(Each["stage"] == "settle" for Each in Runner.Status.Timings))
        # A scripted skill is timed too (no reach, no policy).
        Stance(Self.Arm)
        Kept.clear()
        Runner = Self.Runner({"skill": "open_gripper", "target": None}, {"skill": "done"}, SignedOff=True, Kept=Kept)
        with InstantRoutes(Self.Arm, Runner, []):
            State = Self.Start(Runner)
        Self.assertEqual((Kept[0]["skill"], Kept[0]["split_reach"], Kept[0]["reach"], Kept[0]["looks"], Kept[0]["ended"]), ("open_gripper", False, None, 0, "ended"))

    def TestTheBridgePlacesTheTargetInTheArmsFrameAndKeepsThePhases(Self):
        Self.assertIs(Bridge.SkillRun.Hooks.ModelPoint, Bridge.SkillModelPoint)
        Self.assertIs(Bridge.SkillRun.Hooks.Record, Bridge.SkillRecord)
        Display = {"x": -8.0, "y": 28.0, "z": 1.0}
        with patch.object(Bridge, "controller", Self.Arm), patch.dict(Bridge.SecondArms, {}, clear=True):
            # The primary arm: the display frame is its model frame with x mirrored and the origin moved.
            Offset = Self.Arm.WorkspaceOffset()
            Own = Bridge.SkillModelPoint(Self.Arm, Display)
            Self.assertEqual(Own, SkillRunner.DefaultModelPoint(Self.Arm, Display))
            Self.assertTrue(np.allclose([Own[Axis] for Axis in "xyz"], [Offset["x"] + 8.0, 28.0 - Offset["y"], 1.0 - Offset["z"]]))
            Back = Self.Arm.VisualPointFromModelPoint(Own)
            Self.assertTrue(np.allclose([-Back["x"], Back["y"], Back["z"]], [-8.0, 28.0, 1.0]), "and back again")
            # Another arm: through its mount, the CAD's until its touch calibration holds, then that.
            Shift = Bridge.BottleDemo.MountShift("Right", "Left")
            Fit = {"ok": True, "yaw_deg": 0.0, "offset_cm": [1.0, -0.5, 0.25]}
            Left = SimpleNamespace(MountSide=lambda: "Left", Label=lambda: "left arm", MountFit=Fit, MountFitProblem=lambda: "no touch calibration")
            Nominal = Bridge.SkillModelPoint(Left, Display)
            Self.assertTrue(np.allclose([Nominal[Axis] - Own[Axis] for Axis in "xyz"], Shift))
            Left.MountFitProblem = lambda: None
            Fitted = Bridge.SkillModelPoint(Left, Display)
            Self.assertTrue(np.allclose([Fitted[Axis] - Nominal[Axis] for Axis in "xyz"], Fit["offset_cm"]))
            Same = SimpleNamespace(MountSide=lambda: "Right", Label=lambda: "spare arm")
            Self.assertIn("mount", Bridge.SkillModelPoint(Same, Display))
            # The state says the setting, the phase and the pre-pose; a tip move opens the jaws on the primary arm only.
            with patch.object(SkillPolicy.Server, "Health", lambda *A, **K: (None, "start the skill policy server")):
                State = Bridge.StateMessage()["skills"]
            Self.assertEqual((State["version"], State["split_reach"], State["standoff_cm"], State["phase"]), (SkillRunner.Version, True, 2.0, ""))
            Self.assertIn("reach", State)
            Self.assertIn("phases", State)
            # The app's skills card's detail (the runner's note): there, and plain JSON, on the bridge's own state too.
            for Key in ("now", "phase_at", "step_at", "plan", "chunk_log", "live"):
                Self.assertIn(Key, State)
            json.dumps(State)
        Self.assertTrue(Bridge.BridgeController.TipMoveOpensGripper)
        Self.assertFalse(Bridge.SecondArmController.TipMoveOpensGripper)
        # A skill's phases go to the session record and to the training-data episode being recorded.
        Entry = {"task": "pick up the cup", "policy": "smolvla", "skill": "pick", "arm": "right", "split_reach": True, "plan_ms": 390,
                 "reach_ms": 1800, "settle_ms": 0, "handoff_ms": 760, "chunks": 3, "chunk_ms": 2400, "total_ms": 5600, "ended": "ended"}
        with tempfile.TemporaryDirectory() as Root, patch.dict(os.environ, {"SO101_CAPTURES_ROOT": Root}), \
                patch.object(Bridge.DatasetLog, "Event") as Event:
            Bridge.SkillRecord(Entry)
            Lines = [json.loads(Line) for Line in (Path(Root) / time.strftime("%Y-%m-%d") / "recording" / "skills.jsonl").read_text(encoding="utf-8").splitlines()]
        Self.assertEqual(len(Lines), 1)
        Self.assertEqual({Key: Lines[0][Key] for Key in Entry}, Entry)
        Self.assertEqual(Lines[0]["kind"], "skill_phases")
        Self.assertIn("t", Lines[0])
        Event.assert_called_once_with({"type": "skill_phases", **Entry})
        # The episode's own recorder takes it as an event (held for a task about to start when none is open).
        Self.assertTrue(Bridge.DatasetLog.Event({"type": "skill_phases", **Entry})["ok"])
        with patch.object(Bridge.DatasetLog, "Event", side_effect=RuntimeError("the recorder is down")):
            with tempfile.TemporaryDirectory() as Root, patch.dict(os.environ, {"SO101_CAPTURES_ROOT": Root}):
                Bridge.SkillRecord(Entry)   # the record never stops a run


Cases = (UnitsTests, GateTests, RunnerTests, PlannerTests, SignOffTests, BridgeTests, SmoothTests, TargetViewTests, ScoreTests, PolicyTests,
         PolicyServerTests, ReachTests)


def load_tests(Loader, Tests, Pattern):
    """`python -m unittest TestSkills` runs the Test* methods too (unittest names this hook)."""
    Prefixed = unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return unittest.TestSuite(Prefixed.loadTestsFromTestCase(Case) for Case in Cases)


if __name__ == "__main__":
    Loader = unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    Result = unittest.TextTestRunner(verbosity=2).run(unittest.TestSuite(Loader.loadTestsFromTestCase(Case) for Case in Cases))
    raise SystemExit(not Result.wasSuccessful())
