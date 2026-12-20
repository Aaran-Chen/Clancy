"""The contact advance (ContactStop.py): a send_ik with until_contact runs slowly and ends, holding, where the arm meets
something that resists. Offline only: simulated motors, never a serial port or the depth camera.

2026-11-13, Aaran: "start by getting to the object's Y level and then pushing into the object to the point where you
actually move the object a little. So you can actually guarantee that the object is resting closest to the gripper,
instead of going above and then down." The page's push-in (AI Controlled WebApp/src/lib/GraspPlan.ts GraspRules.PushIn,
TestPushIn.mjs) brings the open jaws down short of the object and sends this move for the way in. The poses here are
that plan's for the 2026-11-13 tube: the approach point X -7.1, Y 37.5, Z 1.2 and the push stop X -6.3, Y 42.5, Z 1.2,
wrist -5.4 deg (the AI's display frame).

- The watch itself (ContactStop.Monitor): the stall rule and the load rule, on simulated readings.
- A free advance arrives at its target, slower than the throttle, and says so (contact_advance: no contact).
- An arm that meets something it cannot push stops within the stall time and holds there: torque on, no fault, no trip,
  no coast, the gripper as it was; recorded as contact_stop, with how far short it stopped.
- A load that rises on a moving joint stops it the same way; one that only wanders does not.
- The bound: the arm never passes the advance's target, contact or not.
- Refused, nothing sent: with a gripper target, or farther than ContactStop.MaxTravelCm.
- Any other motion clears the record; a Stop mid-advance leaves none; a plain move is as before.

Run:  python TestContactStop.py
"""
import json
import math
import unittest
from pathlib import Path
from unittest.mock import patch

import bridge_server as Bridge
import ContactStop
from feetech_simple import OperatingMode
from TestBasketCollision import DisplayToModel
from TestFlyByRoutes import ExecuteTimed, FrameSeconds, ServoModel, SimulatedClock
from TestGripperWithTip import PlaceRaw
from TestSafety import MakeController

# The arm at Home with the jaws open (2026-11-13 14:46, route_timing start_raw; the gripper at 80%).
HomeRaw = {"shoulder_pan": 3474, "shoulder_lift": 3200, "elbow_flex": 2687, "wrist_flex": 854, "wrist_roll": 1529, "gripper": 1694}
Pitch = -5.4
Above = {**DisplayToModel(-7.1, 37.5, 6.8), "wrist_pitch": Pitch}
Approach = {**DisplayToModel(-7.1, 37.5, 1.2), "wrist_pitch": Pitch}
PushStop = {**DisplayToModel(-6.3, 42.5, 1.2), "wrist_pitch": Pitch}
Arm = ContactStop.Joints
HardwareCalls = []
AtApproach = {}


def GuardedOpener():
    HardwareCalls.append("depth camera opened")
    raise RuntimeError("an offline test reached the real depth camera")


def setUpModule():
    for Each in (patch.object(Bridge.depth_camera, "Opener", GuardedOpener),
                 patch.object(Bridge, "RaiseProcessPriority", lambda: HardwareCalls.append("priority raised") or "normal"),
                 # The routes must not depend on how busy the PC is (TestFlyByRoutes.setUpModule).
                 patch.object(Bridge, "ROUTE_REACH_ASSIGN_SECONDS", 60.0)):
        Each.start()
        unittest.addModuleCleanup(Each.stop)


class Walled(ServoModel):
    """ServoModel with joints that cannot pass a raw position (Walls: name -> (low, high)): what an arm pushing on
    something it cannot move does."""

    def __init__(Self, Bus, Walls=None):
        super().__init__(Bus)
        Self.Walls = Walls or {}

    def Step(Self):
        super().Step()
        for Name, (Low, High) in Self.Walls.items():
            Exact = min(High, max(Low, Self.Exact[Name]))
            if Exact != Self.Exact[Name]:
                Self.Exact[Name], Self.Velocity[Name] = Exact, 0.0
                Self.Bus.position[Name] = int(round(Exact)) % 4096


def Tip(Controller):
    return Bridge.forward_tip_position(Controller.arm_geometry, Controller._current_ik_angles())


def Distance(A, B):
    return math.sqrt(sum((float(A[Axis]) - float(B[Axis])) ** 2 for Axis in ("x", "y", "z")))


def Run(Test, Controller, Bus, Clock, Model=None, Each=None, Frames=30 * 40):
    """The route under way to its end on simulated time: (frames it took, the model). Fails on a fault or a trip."""
    Model = Model or ServoModel(Bus)
    Ended, Fault = ExecuteTimed(Controller, Bus, Model, Clock, Frames=Frames, Each=Each)
    Test.assertIsNone(Fault, Controller.status)
    return Ended, Model


def AtTheApproachPoint(Test, Percent=Bridge.DefaultMotionSpeedPercent):
    """A controller with the arm holding at the push-in's approach point, the jaws open: (Controller, Bus, Events, Clock,
    Timings). The pose is reached once (by the bridge's own routes: above the approach point, then down) and placed after."""
    Controller, Bus = MakeController()
    Clock = SimulatedClock()
    Starting = patch.object(Bridge.time, "monotonic", Clock)
    Starting.start()
    Test.addCleanup(Starting.stop)
    if not AtApproach:
        PlaceRaw(Controller, Bus, HomeRaw)
        for Target in (Above, Approach):
            Ok, Message = Controller.send_ik(Target=Target)
            Test.assertTrue(Ok, Message)
            Run(Test, Controller, Bus, Clock)
        AtApproach.update({Name: Servo.present_raw for Name, Servo in Controller.servos.items()})
        Test.assertLess(Distance(Tip(Controller), Approach), 1.0, "the arm stands at the approach point")
    PlaceRaw(Controller, Bus, AtApproach)
    Controller.MotionSpeedPercent = Percent
    Events, Timings = [], []
    Controller.EventSink, Controller.TimingSink = Events.append, Timings.append
    return Controller, Bus, Events, Clock, Timings


def Advance(Test, Controller, Target=PushStop, **Options):
    Ok, Message = Controller.send_ik(Target=Target, UntilContact=True, **Options)
    Test.assertTrue(Ok, Message)
    Test.assertIsNotNone(Controller.MotionRoute)
    return Controller.MotionRoute


class MonitorTests(unittest.TestCase):
    def TestTheStallRuleNeedsNoProgressForItsWholeTimeAndRoomLeftToGo(Self):
        Watch = ContactStop.Monitor(100.0)
        Far = lambda Elbow: {"shoulder_pan": 0, "shoulder_lift": 60, "elbow_flex": Elbow, "wrist_flex": 80}
        # Moving: every reading nearer the end. Nothing.
        for Index in range(20):
            Self.assertIsNone(Watch.Progress(100.0 + Index / 30, Far(300 - 4 * Index)))
        # Stopped 224 steps short: nothing until StallSeconds have passed since the last progress, then a stall.
        Stopped = 100.0 + 19 / 30
        Self.assertIsNone(Watch.Progress(Stopped + ContactStop.StallSeconds - 0.05, Far(224)))
        # (Two steps of jitter are not progress: under StallProgressRaw.)
        Self.assertIsNone(Watch.Progress(Stopped + ContactStop.StallSeconds - 0.02, Far(222)))
        Verdict = Watch.Progress(Stopped + ContactStop.StallSeconds + 0.01, Far(223))
        Self.assertEqual(Verdict["cause"], "stall")
        Self.assertEqual(Verdict["joint"], "elbow_flex")
        Self.assertGreaterEqual(Verdict["stalled_s"], ContactStop.StallSeconds)
        Self.assertEqual(Verdict["remaining_raw"], 223)
        # Well under the bridge's own stall trip, which would coast the arm.
        Self.assertLess(ContactStop.StallSeconds, Bridge.ProtectionStallSeconds / 2)

    def TestTheRoutesOwnSettlingAtItsEndIsNoStall(Self):
        Watch = ContactStop.Monitor(0.0)
        # Every joint within StallMinRemainingRaw of the end, hovering there for seconds: the route's end, not a wall.
        for Index in range(120):
            Near = {"shoulder_pan": 0, "shoulder_lift": 10, "elbow_flex": ContactStop.StallMinRemainingRaw, "wrist_flex": 9}
            Self.assertIsNone(Watch.Progress(Index / 30, Near), Index)
        # One step more on one joint, and it is one.
        Self.assertIsNotNone(Watch.Progress(5.0, {"shoulder_pan": 0, "shoulder_lift": 10, "elbow_flex": ContactStop.StallMinRemainingRaw + 1, "wrist_flex": 9}))

    def TestProgressStartsTheStallTimeAgain(Self):
        Watch, Stall = ContactStop.Monitor(0.0), ContactStop.StallSeconds
        Self.assertIsNone(Watch.Progress(0.0, {"elbow_flex": 400}))
        Self.assertIsNone(Watch.Progress(0.9 * Stall, {"elbow_flex": 400}))
        Self.assertIsNone(Watch.Progress(0.95 * Stall, {"elbow_flex": 390}))  # it broke away: progress
        Self.assertIsNone(Watch.Progress(1.9 * Stall, {"elbow_flex": 390}))   # not yet the stall time since
        Self.assertIsNotNone(Watch.Progress(2.0 * Stall, {"elbow_flex": 390}))

    def TestOnlyAStraightRunIsAnAdvance(Self):
        Start = {"shoulder_pan": 1000.0, "shoulder_lift": 800.0, "elbow_flex": 1700.0, "wrist_flex": 4000.0, "wrist_roll": 1500.0, "gripper": 1694.0}
        End = {**Start, "shoulder_lift": 1000.0, "elbow_flex": 1260.0, "wrist_flex": 4160.0}
        At = lambda Fraction, **Off: {Name: Start[Name] + Fraction * (End[Name] - Start[Name]) + Off.get(Name, 0) for Name in Start}
        Stages = [At(Index / 8) for Index in range(1, 9)]
        Self.assertTrue(ContactStop.StraightRun(Start, Stages), "the planner's stages along the line")
        Self.assertTrue(ContactStop.StraightRun(Start, [At(1.0)]))
        Self.assertTrue(ContactStop.StraightRun(Start, [At(0.5, elbow_flex=ContactStop.StraightRaw - 1), At(1.0)]), "rounded to servo steps")
        # A waypoint off the line (a detour), one that goes back, a wrist roll or gripper that moves, or no route: not one.
        Self.assertFalse(ContactStop.StraightRun(Start, [At(0.5, shoulder_lift=40), At(1.0)]))
        Self.assertFalse(ContactStop.StraightRun(Start, [At(0.5, shoulder_pan=-30), At(1.0)]))
        Self.assertFalse(ContactStop.StraightRun(Start, [At(0.6), At(0.4), At(1.0)]))
        Self.assertFalse(ContactStop.StraightRun(Start, [At(0.5, gripper=-200), At(1.0, gripper=-400)]))
        Self.assertFalse(ContactStop.StraightRun(Start, [At(1.0, wrist_roll=60)]))
        Self.assertFalse(ContactStop.StraightRun(Start, []))
        Self.assertFalse(ContactStop.StraightRun(Start, [dict(Start)]))

    def LoadRun(Self, Loads, Watch=None, Start=0.0, Acts=True):
        """Feed one joint's loads, one reading every LoadEveryFrames frames, with the load rule ending advances (Acts:
        LoadStop True, as once it is tuned on the arm) or only recording: the first verdict and the reading it came at."""
        Watch = Watch or ContactStop.Monitor(Start)
        with patch.object(ContactStop, "LoadStop", Acts):
            for Index, Load in enumerate(Loads):
                Verdict = Watch.Load(Start + Index * ContactStop.LoadEveryFrames / 30, {} if Load is None else {"elbow_flex": Load})
                if Verdict:
                    return Verdict, Index, Watch
        return None, len(Loads), Watch

    def TestTheLoadRuleTakesAStepOverItsBaselineForItsReadingsInARow(Self):
        Warm = round(ContactStop.WarmupS * 30 / ContactStop.LoadEveryFrames) + 1
        Free = [180 + (7 if Index % 2 else -6) for Index in range(Warm + 12)]
        Step = ContactStop.RiseUnits + 40
        Verdict, At, Watch = Self.LoadRun(Free + [180 + Step] * 6)
        Self.assertEqual(Verdict["cause"], "load")
        Self.assertEqual(Verdict["joint"], "elbow_flex")
        Self.assertEqual(At, len(Free) + ContactStop.RiseSamples - 1, "on the RiseSamples-th reading over the threshold")
        Self.assertAlmostEqual(Verdict["baseline"], 180, delta=10)
        Self.assertAlmostEqual(Verdict["rise"], Step, delta=12)
        # The other way too: the servo's load reads signed, and a push can take load off a joint.
        Verdict, _, _ = Self.LoadRun(Free + [180 - Step] * 6)
        Self.assertEqual(Verdict["cause"], "load")
        # One or two readings over it (a spike) are not a contact, and under the threshold never is.
        Self.assertIsNone(Self.LoadRun(Free + [180 + Step] * (ContactStop.RiseSamples - 1) + Free[:8])[0])
        Self.assertIsNone(Self.LoadRun(Free + [180 + ContactStop.RiseUnits - 15] * 30)[0])
        # What it saw is kept for the record: the baseline and the largest deviation.
        Summary = Watch.Summary()
        Self.assertAlmostEqual(Summary["load_baseline"]["elbow_flex"], 180, delta=10)
        Self.assertGreaterEqual(Summary["load_peak"]["elbow_flex"], ContactStop.RiseUnits)
        Self.assertEqual(Summary["speed_percent"], ContactStop.SpeedPercent)

    def TestALoadThatDriftsWithTheArmsPoseIsNoContact(Self):
        # Gravity along a 5 cm advance: 300 units over 6 s, 3.3 a reading. The baseline follows it.
        Drift = [150 + 3.3 * Index for Index in range(90)]
        Verdict, _, Watch = Self.LoadRun(Drift)
        Self.assertIsNone(Verdict)
        Self.assertLess(Watch.Summary()["load_peak"]["elbow_flex"], ContactStop.RiseUnits / 2)

    def TestAReadingThatDidNotComeIsNoContactAndTheStartIsOnlyTheBaseline(Self):
        # The move's first readings (the arm speeding up) are the baseline's, whatever they are.
        Warm = round(ContactStop.WarmupS * 30 / ContactStop.LoadEveryFrames)
        Self.assertIsNone(Self.LoadRun([600] * Warm)[0])
        # Missed readings in the run over the threshold do not count toward it, nor against it.
        Free = [100] * (Warm + 6)
        Verdict, At, _ = Self.LoadRun(Free + [400, None, 400, None, 400])
        Self.assertIsNotNone(Verdict)
        Self.assertEqual(At, len(Free) + 4)

    def TestUntilItIsTunedOnTheArmTheLoadRuleOnlyRecords(Self):
        # As shipped: the loads are read every second frame and judged, but a load contact ends no advance.
        Self.assertIs(ContactStop.LoadStop, False)
        Watch = ContactStop.Monitor(0.0)
        Self.assertEqual([Watch.LoadDue() for _ in range(6)], [Index % ContactStop.LoadEveryFrames == 0 for Index in range(6)])
        Warm = round(ContactStop.WarmupS * 30 / ContactStop.LoadEveryFrames) + 1
        Free, Step = [180] * (Warm + 12), ContactStop.RiseUnits + 40
        Verdict, _, Watch = Self.LoadRun(Free + [180 + Step] * 8, Acts=False)
        Self.assertIsNone(Verdict, "no verdict: the advance goes on")
        # What the rule found is kept: where it would have ended the advance, and how high the load stood.
        Summary = Watch.Summary()
        Self.assertIs(Summary["load_stop"], False)
        Would = Summary["load_would_stop"]
        Self.assertEqual((Would["cause"], Would["joint"]), ("load", "elbow_flex"))
        Self.assertAlmostEqual(Would["rise"], Step, delta=12)
        Self.assertAlmostEqual(Would["after_s"], (len(Free) + ContactStop.RiseSamples - 1) * ContactStop.LoadEveryFrames / 30, delta=0.01)
        Self.assertGreaterEqual(Summary["load_peak"]["elbow_flex"], ContactStop.RiseUnits)
        # A free advance leaves none.
        Self.assertIsNone(Self.LoadRun(Free * 2, Acts=False)[2].Summary()["load_would_stop"])


class ContactAdvanceBridgeTests(unittest.TestCase):
    def TestAFreeAdvanceArrivesSlowerThanTheThrottleAndSaysItMetNothing(Self):
        Controller, Bus, Events, Clock, Timings = AtTheApproachPoint(Self, Percent=40)
        State = Controller.state_snapshot()
        Self.assertEqual(State["contact_stop_version"], ContactStop.Version)
        Self.assertEqual(Bridge.health()["contact_stop_version"], ContactStop.Version)
        Self.assertEqual(ContactStop.Version, "contact-advance-v1")
        Self.assertIsNone(State["contact_advance"])
        # The bridge's code version, bumped with this change: a bridge restarted on it reports it (RestartBridge.ps1), and
        # the page built with it names a bridge still running older code (one without the contact advance).
        Version = json.loads((Path(Bridge.__file__).resolve().parent / "BridgeVersion.json").read_text(encoding="utf-8"))["Version"]
        Self.assertEqual(Bridge.health()["bridge_version"], Version)
        Self.assertEqual(State["bridge_version"], Version)
        # Bumped for the contact advance (contact-advance-2026-11-13) and only ever forward since (two-arms-2026-11-17): a
        # page needs a bridge at least that new, never one from before it.
        Self.assertNotIn(Version, ("torque-reassert-2026-11-13", "grip-strength-2026-11-13", "trip-acknowledge-2026-11-10"))
        Gripper = Bus.position["gripper"]
        Route = Advance(Self, Controller)
        # The planner's own route for it: its stages along the one line from the approach point to the stop.
        Along = lambda Raw: {Name: Controller._slider_track_pos(Servo, Raw[Name]) for Name, Servo in Controller.servos.items()}
        Self.assertTrue(ContactStop.StraightRun(Along(Route["Origin"]), [Along(Point) for Point in Route["Path"]]))
        Self.assertIsInstance(Route["Contact"], ContactStop.Monitor)
        # Its speed: the contact advance's ceiling, not the 40 % throttle.
        Self.assertEqual(Controller.ActiveMotionSpeedPercent(), ContactStop.SpeedPercent)
        Ceilings, Fastest = Controller.MotionSpeedCeilings(ContactStop.SpeedPercent), {}

        def Speeds(Frame):
            for Name in Arm:
                Fastest[Name] = max(Fastest.get(Name, 0), abs(Controller.servos[Name].command_speed))
        Frames, _ = Run(Self, Controller, Bus, Clock, Each=Speeds)
        for Name in Arm:
            Self.assertLessEqual(Fastest[Name], math.ceil(Ceilings[Name]) + 1, Name)
        Self.assertGreater(max(Fastest.values()), 20, "it did move")
        # It arrived: the tip at the push stop, and the state says how the advance ended.
        Self.assertLess(Distance(Tip(Controller), PushStop), 1.0)
        Ended = Controller.state_snapshot()["contact_advance"]
        Self.assertIs(Ended["contact"], False)
        Self.assertEqual(Ended["target_cm"], {Axis: PushStop[Axis] for Axis in ("x", "y", "z")})
        Self.assertEqual(Ended["wrist_pitch"], Pitch)
        Self.assertLess(Ended["short_cm"], 1.0)
        Self.assertNotIn("cause", Ended)
        Self.assertEqual([Event["kind"] for Event in Events if Event["kind"] in ("contact_stop", "motion_abort", "motion_fault")], [])
        Self.assertEqual(Bus.position["gripper"], Gripper, "the gripper stays as it was")
        # The route's timing record keeps what the loads did, for tuning the load rule on the arm.
        Self.assertEqual(Timings[-1]["contact_advance"]["speed_percent"], ContactStop.SpeedPercent)
        Self.assertIn("load_peak", Timings[-1]["contact_advance"])
        # No faster than the same move at the throttle (a plain send_ik from the same pose), and 5 cm takes seconds:
        # the planner's stages here are short and each is arrived at (tight waypoints, this near the desk).
        Plain, PlainBus, _, PlainClock, _ = AtTheApproachPoint(Self, Percent=40)
        Ok, Message = Plain.send_ik(Target=PushStop)
        Self.assertTrue(Ok, Message)
        Self.assertIsNone(Plain.MotionRoute["Contact"])
        Self.assertEqual(Plain.ActiveMotionSpeedPercent(), 40)
        PlainFastest = [0]

        def PlainSpeeds(Frame):
            PlainFastest[0] = max(PlainFastest[0], *(abs(Plain.servos[Name].command_speed) for Name in Arm))
        PlainFrames, _ = Run(Self, Plain, PlainBus, PlainClock, Each=PlainSpeeds)
        Self.assertGreaterEqual(Frames, PlainFrames, (Frames, PlainFrames))
        Self.assertGreaterEqual(PlainFastest[0], max(Fastest.values()), "the plain move is commanded at least as fast")
        Self.assertGreater(Frames * FrameSeconds, 2.0)
        Self.assertIsNone(Plain.state_snapshot()["contact_advance"], "a plain move leaves no record of an advance")

    def TestAnArmThatMeetsSomethingItCannotPushStopsHoldingWithNoFault(Self):
        Controller, Bus, Events, Clock, Timings = AtTheApproachPoint(Self)
        Start = {Name: Bus.position[Name] for Name in Bridge.MOTOR_NAMES}
        StartTip = Tip(Controller)
        Route = Advance(Self, Controller)
        End = Route["Path"][-1]
        # Something stands 40 % of the way in: the lift and the elbow go no farther than there.
        Walls = {}
        for Name in ("shoulder_lift", "elbow_flex"):
            At = Start[Name] + 0.4 * (End[Name] - Start[Name])
            Walls[Name] = (At, 4095) if End[Name] < Start[Name] else (0, At)
        Model, Met = Walled(Bus, Walls), {}

        def Watch(Frame):
            if "At" not in Met and all(abs(Model.Exact[Name] - (Low if Low else High)) < 0.5 for Name, (Low, High) in Walls.items()):
                Met["At"] = Frame
            if Controller.MotionRoute is None and "Stopped" not in Met:
                Met["Stopped"] = Frame
        Frames, _ = Run(Self, Controller, Bus, Clock, Model=Model, Each=Watch)
        # Stopped the stall time after the arm last made progress (the wrist goes on to its stage's waypoint for a moment
        # after the lift and the elbow met the wall), long before the 3 s stall trip that would coast it.
        Self.assertIn("At", Met)
        Pushed = (Met["Stopped"] - Met["At"]) * FrameSeconds
        Self.assertGreaterEqual(Pushed, ContactStop.StallSeconds - 0.1)
        Self.assertLessEqual(Pushed, ContactStop.StallSeconds + 0.6)
        Self.assertLess(Pushed, Bridge.ProtectionStallSeconds - 1.0)
        # Holding there: torque on, nothing latched, nothing tripped, every joint in position mode at where it stands.
        Self.assertIsNone(Controller.MotionFault)
        Self.assertIsNone(Controller.ProtectionTrip)
        Self.assertTrue(Controller.torque_enabled)
        Self.assertTrue(Bus.torque_enabled)
        Self.assertFalse(Controller.TripsToAcknowledge, "no stall to acknowledge: it was the move's planned end")
        for Name in Bridge.MOTOR_NAMES:
            Self.assertEqual(Bus.reg(Name, "Operating_Mode"), OperatingMode.POSITION.value, Name)
            Self.assertLessEqual(abs(Bus.reg(Name, "Goal_Position") - Bus.position[Name]), 2, Name)
        Self.assertEqual(Bus.position["gripper"], Start["gripper"])
        Self.assertFalse(Controller.servos["gripper"].GraspHold)
        Self.assertIn("stopped on contact", Controller.status)
        # It stays there (a second of frames more: no creep toward the target, no correction into the object).
        Held = {Name: Bus.position[Name] for Name in Bridge.MOTOR_NAMES}
        for _ in range(30):
            Clock.Tick()
            Controller.last_refresh_s = Clock.Now
            Model.Step()
            Controller.refresh()
        Self.assertIsNone(Controller.MotionFault)
        for Name in Bridge.MOTOR_NAMES:
            Self.assertLessEqual(abs(Bus.position[Name] - Held[Name]), 2, Name)
        # The record: short of the target, part of the way in, and why.
        Ended = Controller.state_snapshot()["contact_advance"]
        Self.assertIs(Ended["contact"], True)
        Self.assertEqual(Ended["cause"], "stall")
        Self.assertIn(Ended["joint"], ("shoulder_lift", "elbow_flex"))
        Travel = Distance(StartTip, PushStop)
        Self.assertGreater(Ended["short_cm"], 0.3 * Travel)
        Self.assertLess(Ended["short_cm"], 0.9 * Travel)
        Self.assertLess(Distance(Tip(Controller), Ended["tip_cm"]), 0.3)
        Kinds = [Event["kind"] for Event in Events]
        Self.assertIn("contact_stop", Kinds)
        Self.assertNotIn("motion_abort", Kinds)
        Self.assertNotIn("motion_fault", Kinds)
        Self.assertNotIn("protection_trip", Kinds)
        Stop = next(Event for Event in Events if Event["kind"] == "contact_stop")
        Self.assertEqual(Stop["details"]["cause"], "stall")
        Self.assertEqual(Stop["details"]["target_cm"], Ended["target_cm"])
        Self.assertNotEqual((Controller.LastBridgeEvent or {}).get("kind"), "contact_stop", "never the fault record the page reads")
        Self.assertIn("contact", Timings[-1]["held"])
        # The next motion goes from there, and clears the record.
        Ok, Message = Controller.move_servo("gripper", Controller._fraction_to_raw(Controller.servos["gripper"], 0.0))
        Self.assertTrue(Ok, Message)
        Self.assertIsNone(Controller.state_snapshot()["contact_advance"])

    def TestALoadThatRisesOnAMovingJointStopsItOnceTheRuleIsOnAndOnlyRecordsUntilThen(Self):
        # (Acts: ContactStop.LoadStop. Off as shipped: the rise is recorded and the advance goes on to its target.)
        for Rise, Acts, Stops in ((ContactStop.RiseUnits + 60, True, True), (ContactStop.RiseUnits - 60, True, False),
                                  (ContactStop.RiseUnits + 60, False, False)):
            with Self.subTest(Rise=Rise, Acts=Acts), patch.object(ContactStop, "LoadStop", Acts):
                Controller, Bus, Events, Clock, _ = AtTheApproachPoint(Self)
                StartTip = Tip(Controller)
                Advance(Self, Controller)
                Base = {"shoulder_lift": -210, "elbow_flex": 160, "wrist_flex": 60, "shoulder_pan": 5}
                From = 45  # frames: 1.5 s in, the arm well under way

                def Loads(Frame):
                    for Name, Value in Base.items():
                        Wander = (17 * ((Frame * 7 + len(Name)) % 5 - 2))  # +-34 units of noise
                        Bus.registers[("Present_Load", Name)] = Value + Wander + (Rise if Name == "elbow_flex" and Frame >= From else 0)
                Loads(-1)
                Frames, _ = Run(Self, Controller, Bus, Clock, Each=Loads)
                Ended = Controller.state_snapshot()["contact_advance"]
                Self.assertIsNone(Controller.MotionFault)
                Self.assertIsNone(Controller.ProtectionTrip)
                Self.assertIs(Ended["contact"], Stops, Ended)
                if not Stops:
                    Self.assertLess(Ended["short_cm"], 1.0)
                    if Acts:
                        Self.assertLess(Ended["load_peak"]["elbow_flex"], ContactStop.RiseUnits)
                        Self.assertIsNone(Ended["load_would_stop"])
                    else:
                        # Recorded for tuning: the rise, and where the rule would have ended the advance.
                        Self.assertGreaterEqual(Ended["load_peak"]["elbow_flex"], ContactStop.RiseUnits)
                        Self.assertEqual(Ended["load_would_stop"]["joint"], "elbow_flex")
                        Self.assertIs(Ended["load_stop"], False)
                        Self.assertEqual([Event["kind"] for Event in Events if Event["kind"] == "contact_stop"], [])
                    continue
                Self.assertEqual((Ended["cause"], Ended["joint"]), ("load", "elbow_flex"))
                # Within the readings it takes (RiseSamples, one every LoadEveryFrames frames) and a frame.
                Self.assertLessEqual(Frames - From, ContactStop.RiseSamples * ContactStop.LoadEveryFrames + 2)
                Self.assertGreater(Ended["short_cm"], 0.5)
                Self.assertLess(Ended["short_cm"], Distance(StartTip, PushStop))
                Self.assertEqual([Event["kind"] for Event in Events if Event["kind"] in ("contact_stop", "motion_abort")], ["contact_stop"])
                Self.assertTrue(Controller.torque_enabled)

    def TestTheArmNeverPassesTheAdvancesTarget(Self):
        # Free, stalled or stopped on a load: at every frame the tip is no farther along the way in than the target.
        Controller, Bus, _, Clock, _ = AtTheApproachPoint(Self)
        StartTip = Tip(Controller)
        Way = {Axis: PushStop[Axis] - StartTip[Axis] for Axis in ("x", "y", "z")}
        Length = math.sqrt(sum(Value * Value for Value in Way.values()))
        Advance(Self, Controller)
        Farthest = [0.0]

        def Along(Frame):
            Now = Tip(Controller)
            Farthest[0] = max(Farthest[0], sum((Now[Axis] - StartTip[Axis]) * Way[Axis] for Axis in Way) / Length)
        Run(Self, Controller, Bus, Clock, Each=Along)
        Self.assertLessEqual(Farthest[0], Length + 0.3)
        Self.assertGreater(Farthest[0], Length - 1.0)

    def TestTheThrottleRaisedUnderAnAdvanceChangesNeitherItsSpeedNorItsTimeBudget(Self):
        Controller, Bus, _, Clock, _ = AtTheApproachPoint(Self, Percent=20)
        Advance(Self, Controller)
        Model, Fastest = ServoModel(Bus), [0]
        for _ in range(15):
            Clock.Tick()
            Controller.last_refresh_s = Clock.Now
            Model.Step()
            Controller.refresh()
        Deadline, Budget = Controller.MotionDeadline - Clock.Now, Controller.MotionTimeoutMs
        Ok, _ = Controller.SetMotionSpeed(100)
        Self.assertTrue(Ok)
        Self.assertEqual(Controller.ActiveMotionSpeedPercent(), ContactStop.SpeedPercent)
        # A plain route's budget shrinks with the throttle (it runs faster); the advance's does not (it does not).
        Self.assertAlmostEqual(Controller.MotionDeadline - Clock.Now, Deadline, delta=0.01)
        Self.assertEqual(Controller.MotionTimeoutMs, Budget)
        Ceilings = Controller.MotionSpeedCeilings(ContactStop.SpeedPercent)

        def Speeds(Frame):
            Fastest[0] = max(Fastest[0], *(abs(Controller.servos[Name].command_speed) - Ceilings[Name] for Name in Arm))
        Run(Self, Controller, Bus, Clock, Model=Model, Each=Speeds)
        Self.assertLessEqual(Fastest[0], 1.0, "still at the advance's ceiling")
        Self.assertIs(Controller.state_snapshot()["contact_advance"]["contact"], False)

    def TestAnAdvanceBesideTheCartRunsItsStraightLineThroughFinerGates(Self):
        """2026-12-02 18:56, the paper ball: the open jaws level at the desk 6 cm in front of the tray (the approach point
        X 2.7, Y 35.1, Z 1.4, the tip settled 1.1 cm under it), the push stop X 4.8, Y 39.7, Z 1.4, wrist -9.1 deg. The
        planner's 6 degree gates "could contact the basket" all along the line, its route went 20 steps round it, and the
        bridge refused the advance (as it had every real push-in: 2026-11-18, 2026-11-22). Every pose on the line is
        clear: certified through finer gates by the same check, the advance runs it."""
        import BasketCollision as Collision
        Controller, Bus = MakeController()
        Clock = SimulatedClock()
        Starting = patch.object(Bridge.time, "monotonic", Clock)
        Starting.start()
        Self.addCleanup(Starting.stop)
        Start = {"shoulder_pan": 3145, "shoulder_lift": 803, "elbow_flex": 1762, "wrist_flex": 28, "wrist_roll": 1530, "gripper": 1711}
        PlaceRaw(Controller, Bus, Start)
        Events = []
        Controller.EventSink = Events.append
        Stop = {**DisplayToModel(4.8, 39.7, 1.4), "wrist_pitch": -9.1}
        Along = lambda Raw: {Name: Controller._slider_track_pos(Servo, Raw[Name]) for Name, Servo in Controller.servos.items()}
        # The planner's own route there is not straight (what was refused): the case this test is about.
        Snapshot = Controller.PlanningSnapshot()
        Requested = {Axis: float(Stop[Axis]) for Axis in ("x", "y", "z")}
        Planned, _, _ = Controller.PlanIkRoute(Snapshot, Requested, -9.1, None,
                                               Controller.IkPlanSeed(Snapshot, Requested, -9.1, Controller.ConfigurationKey()))
        Self.assertFalse(ContactStop.StraightRun(Along(Start), [Along(Point) for Point in Planned]))
        # The straight line: finer gates than the planner's, every edge and every stage certified by the planner's checks.
        World = Snapshot.CollisionWorld()
        Angles = lambda Raw: Collision.Np.array([Snapshot._ik_angle_from_raw(Snapshot.servos[Name], Raw[Name]) for Name in Collision.Names])
        First, Gates = World.LegPoints(Angles(Start), Angles(Planned[-1]), Snapshot.SnapAngles)
        Self.assertTrue(World.EdgeBlocked(First, Gates[0], Budget=64), "the planner's first 6 degree gate is blocked")
        Self.assertTrue(all(World.IntervalReason(Pose, Pose, Tracking=False) is None for Pose in
                            (Angles(Start) + (Angles(Planned[-1]) - Angles(Start)) * (Index / 200) for Index in range(201))),
                        "every pose on the line is clear")
        # A line no spacing certifies stays refused, nothing sent: only the gate spacing changed, not the check.
        Named = lambda Raw: dict(zip(Collision.Names, Angles(Raw)))
        with patch.object(type(World), "EdgeBlocked", lambda *Arguments, **Options: True):
            Self.assertIsNone(World.StraightLeg(Named(Start), Named(Planned[-1]), ContactStop.StraightGateDegrees, Snap=Snapshot.SnapAngles))
        Bus.writes.clear()
        with patch.object(type(World), "StraightLeg", lambda *Arguments, **Options: None):
            Ok, Message = Controller.send_ik(Target=Stop, UntilContact=True)
        Self.assertFalse(Ok, Message)
        Self.assertIn("goes round something, and the straight line could not be certified", Message)
        Self.assertIn("No motion sent", Message)
        Self.assertIsNone(Controller.MotionRoute)
        Self.assertEqual([Write for Write in Bus.writes if Write[0] in ("Goal_Speed", "Goal_Position", "Operating_Mode")], [])
        Route = Advance(Self, Controller, Target=Stop)
        Path = Route["Path"]
        Self.assertTrue(ContactStop.StraightRun(Along(Route["Origin"]), [Along(Point) for Point in Path]))
        Self.assertGreater(len(Path), len(Planned), "more, finer stages along the one line")
        Self.assertEqual(Path[-1], Planned[-1], "the same end pose")
        Check, Previous = Controller.PlanningSnapshot().CollisionWorld(), Angles(Start)  # (the first world's planning was for an earlier motion epoch)
        for Point in Path:
            Self.assertIsNone(Check.EdgeReason(Previous, Angles(Point), Budget=64))
            Previous = Angles(Point)
        Self.assertIsInstance(Route["Contact"], ContactStop.Monitor)
        Self.assertEqual(Controller.ActiveMotionSpeedPercent(), ContactStop.SpeedPercent)
        # Free, it arrives and says it met nothing: no fault, no hold on the way.
        Run(Self, Controller, Bus, Clock, Frames=30 * 60)
        Advanced = Controller.state_snapshot()["contact_advance"]
        Self.assertIs(Advanced["contact"], False)
        Self.assertLess(Distance(Tip(Controller), Stop), 1.0)
        Self.assertFalse(Controller.MotionFault)

    def TestWhatIsNotAnAdvanceIsRefusedWithNothingSent(Self):
        Controller, Bus, Events, Clock, _ = AtTheApproachPoint(Self)
        Bus.writes.clear()
        for Options, Target, Why in (({"GripperRaw": 1900}, PushStop, "no gripper"),
                                     ({}, {**DisplayToModel(-6.0, 37.5 + ContactStop.MaxTravelCm + 2, 1.2), "wrist_pitch": Pitch}, "at most"),
                                     ({}, None, "tip move to a target")):
            Ok, Message = Controller.send_ik(Target=Target, UntilContact=True, **Options)
            Self.assertFalse(Ok, Message)
            Self.assertIn(Why, Message)
            Self.assertIn("No motion sent", Message)
            Self.assertIsNone(Controller.MotionRoute)
        Self.assertEqual([Write for Write in Bus.writes if Write[0] in ("Goal_Speed", "Goal_Position", "Operating_Mode")], [])
        Self.assertIsNone(Controller.state_snapshot()["contact_advance"])

    def TestAStopMidAdvanceLeavesNoRecordAndTheCommandCarriesTheFlag(Self):
        Controller, Bus, Events, Clock, _ = AtTheApproachPoint(Self)
        Ok, Message = Controller.handle_command({"type": "send_ik", "target": PushStop, "until_contact": True})
        Self.assertTrue(Ok, Message)
        Self.assertIsInstance(Controller.MotionRoute["Contact"], ContactStop.Monitor)
        Model = ServoModel(Bus)
        for _ in range(20):
            Clock.Tick()
            Controller.last_refresh_s = Clock.Now
            Model.Step()
            Controller.refresh()
        Self.assertIsNotNone(Controller.MotionRoute)
        Ok, _ = Controller.StopMotion()
        Self.assertTrue(Ok)
        Self.assertIsNone(Controller.state_snapshot()["contact_advance"], "stopped by hand: not an advance that ended")
        # Without the flag (and with anything but true) it is a plain move.
        Other, _, _, _, _ = AtTheApproachPoint(Self)
        for Flag in (None, False, "true", 1):
            Ok, Message = Other.handle_command({"type": "send_ik", "target": PushStop, **({} if Flag is None else {"until_contact": Flag})})
            Self.assertTrue(Ok, Message)
            Self.assertIsNone(Other.MotionRoute["Contact"], repr(Flag))
            Other.StopMotion()
        Self.assertEqual(HardwareCalls, [])


def load_tests(Loader, Tests, Pattern):
    Prefixed = unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    Suite = unittest.TestSuite()
    for Case in (MonitorTests, ContactAdvanceBridgeTests):
        Suite.addTests(Prefixed.loadTestsFromTestCase(Case))
    return Suite


if __name__ == "__main__":
    Result = unittest.TextTestRunner(verbosity=2).run(load_tests(None, None, None))
    raise SystemExit(not Result.wasSuccessful())
