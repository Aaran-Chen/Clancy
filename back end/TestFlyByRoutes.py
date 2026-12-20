"""Leaving poses beside the mast, hold drift, fly-by waypoints and synchronized joints. Simulated motors only."""
import math as Math
import unittest as Unittest
from unittest.mock import patch as Patch

import numpy as Np
import BasketCollision as Collision
import CadKinematics as Cad
import bridge_server as Bridge
import RecordedAlignment  # noqa: E402
import StockGripperGeometry
from feetech_simple import OperatingMode
from TestSafety import MakeController
from TestBasketCollision import Place
from TestBasketRouteOptimization import ObstacleWorld


def ProbedPositions(Controller):
    """A test that probes the route monitor by setting present_raw means the joint really is there. CheckMotionRoute reads
    a joint off its route again on its own before latching (RouteExitConfirmed, MotorProtection.md round 6), so the bus
    answers each probed Present_Position too, as a joint really there would."""
    Read = Controller.bus.read
    return Patch.object(Controller.bus, "read", lambda Reg, Name, *Args, **Options: (
        Controller.servos[Name].present_raw if Reg == "Present_Position" else Read(Reg, Name, *Args, **Options)))

# Reported pose: upright beside the mast, shoulder lift at its limit. Clear of the
# model, but inside the tracking allowance of the mast, so every route was refused.
BesideMast = {"shoulder_pan": -26.54, "shoulder_lift": 103.54, "elbow_flex": 5.19, "wrist_flex": -37.62,
              "wrist_roll": 100.9, "gripper": 0.09}
TableTarget = {"x": 3.7339702738078357, "y": 43.8955547489971, "z": 4.261681908293165}
# Measured on the hardware with the arm lying on the basket rim after a coast; the
# second shows 1.8 cm of model overlap.
RestingOnBasketRaw = [
    {"shoulder_pan": 3488, "shoulder_lift": 1229, "elbow_flex": 1114, "wrist_flex": 643, "wrist_roll": 1439, "gripper": 701},
    {"shoulder_pan": 3489, "shoulder_lift": 1276, "elbow_flex": 1086, "wrist_flex": 659, "wrist_roll": 1439, "gripper": 701},
]
TablePitch = -2.096338539012045
FrameSeconds = 1 / 30
# Achievable speeds in raw steps/s; the loaded shoulder lags.
JointCaps = {"shoulder_pan": 300, "shoulder_lift": 170, "elbow_flex": 240, "wrist_flex": 330, "wrist_roll": 350, "gripper": 350}
# The STS3215 spec speeds at the 8.9 V the servos report (Cad/MotionSpeed.md): fast enough that the bridge's own
# braking bounds, not the servos, set the pace at 100%.
SpecCaps = {"shoulder_pan": 2280, "shoulder_lift": 950, "elbow_flex": 1500, "wrist_flex": 1970, "wrist_roll": 2280, "gripper": 2280}
# Measured on the arm at Home with the jaws open (2026-10-03 records), and the hover over the can it was sent to
# at 14:49 (the app's display frame: X mirrored).
HomeOpenRaw = {"shoulder_pan": 3474, "shoulder_lift": 3171, "elbow_flex": 2688, "wrist_flex": 855, "wrist_roll": 1570, "gripper": 1919}
HoverDisplay, HoverPitch = {"x": 1.9, "y": 28.6, "z": 11.3}, -21.3
# Closed on the can beside the basket rim, and the lift the app sent at 14:52 (display frame).
AtCanRaw = {"shoulder_pan": 3146, "shoulder_lift": 433, "elbow_flex": 2089, "wrist_flex": 251, "wrist_roll": 1570, "gripper": 648}
LiftDisplay, LiftPitch = {"x": 1.986, "y": 28.429, "z": 10.137}, -22.412
# Over the can, and the descent to it the app sent at 14:50:27 (display frame).
AboveCanRaw = {"shoulder_pan": 3146, "shoulder_lift": 201, "elbow_flex": 2011, "wrist_flex": 563, "wrist_roll": 1570, "gripper": 1919}
DescentDisplay, DescentPitch = {"x": 1.899, "y": 28.646, "z": 4.549}, -21.3
# 2026-10-04: Home at the end of the 23:48:48 route, the hover beside the pill bottle approved at 23:49:53 (opening
# the jaws to 1922 on the way), and the servo record of the 23:50:01 motion fault at the switch to its last stage.
Home2348Raw = {"shoulder_pan": 3479, "shoulder_lift": 3161, "elbow_flex": 2686, "wrist_flex": 856, "wrist_roll": 1422, "gripper": 699}
Hover2349Display, Hover2349Pitch, Open2349 = {"x": 13.099999999999998, "y": 32.5, "z": 8.9}, -1.2, 1922
Fault2350Raw = {"shoulder_pan": 3001, "shoulder_lift": 770, "elbow_flex": 1433, "wrist_flex": 336, "wrist_roll": 1421, "gripper": 1918}
# 2026-11-08 03:27:22Z (route_timing.jsonl): the two-stage move whose lift sprang back past the tolerance at its end while
# the elbow and the wrist finished, and sat still for 1.5 s at the 24 steps/s floor (planned the same today).
SprungStartRaw = {"shoulder_pan": 3293, "shoulder_lift": 529, "elbow_flex": 1769, "wrist_flex": 652, "wrist_roll": 1526, "gripper": 650}
SprungGoalRaw = {**SprungStartRaw, "shoulder_pan": 3298, "shoulder_lift": 433, "elbow_flex": 1594, "wrist_flex": 913}
# 2026-11-11 16:08-16:10 UTC (bridge_events.jsonl): the 17-step hover correction at a far, level-wrist pose whose lift and
# pan sprang back after every stop, and the hold chased them for 11 s (lift every 1.73 s, 14-18 steps peak to peak; pan
# every 1.37 s, 3-6 steps). Each joint springing back: (Spring raw, Windup raw[, Lurch]): the pan frees at its command,
# so it stops on the edge of the tolerance as logged. The lift starts late (it is loaded), so the two are rarely parked
# inside the tolerance on the same frame.
JitterStartRaw = {"shoulder_pan": 3121, "shoulder_lift": 520, "elbow_flex": 1691, "wrist_flex": 365, "wrist_roll": 1530, "gripper": 1711}
JitterGoalRaw = {**JitterStartRaw, "shoulder_pan": 3104, "shoulder_lift": 503, "elbow_flex": 1679, "wrist_flex": 356}
JitterSprings = {"shoulder_lift": (14, 38.0), "shoulder_pan": (5, 26.0, 1.0)}
JitterLate = {"shoulder_lift": 0.4}


class ServoModel:
    """Wraps a FakeBus: 30 Hz frames, 5100 steps/s^2 acceleration, per-joint speed caps."""

    def __init__(Self, Bus):
        Self.Bus, Self.Exact, Self.Velocity = Bus, {}, {}

    def Step(Self):
        for Name in Bridge.MOTOR_NAMES:
            Exact = Self.Exact.get(Name, float(Self.Bus.position[Name]))
            if round(Exact) % 4096 != Self.Bus.position[Name]:
                Exact = float(Self.Bus.position[Name])
            Velocity = Self.Velocity.get(Name, 0.0)
            if Self.Bus.reg(Name, "Operating_Mode") == OperatingMode.VELOCITY.value:
                Wanted = float(Self.Bus.reg(Name, "Goal_Speed"))
            else:
                Error = (Self.Bus.reg(Name, "Goal_Position") - Exact + 2048) % 4096 - 2048
                Cap = abs(Self.Bus.reg(Name, "Goal_Speed")) or 3000
                Wanted = max(-Cap, min(Cap, Error * 6.0))
            Wanted = max(-JointCaps[Name], min(JointCaps[Name], Wanted))
            Velocity += max(-5100 * FrameSeconds, min(5100 * FrameSeconds, Wanted - Velocity))
            Exact += Velocity * FrameSeconds
            Self.Exact[Name], Self.Velocity[Name] = Exact, Velocity
            Self.Bus.position[Name] = int(round(Exact)) % 4096


def setUpModule():
    """The routes here must not depend on how busy the PC is. The reach pass (bridge_server.AssignRouteReach) stops at
    ROUTE_REACH_ASSIGN_SECONDS (1.2 s of wall clock), so on a slower or busier PC the wider reaches went untried and a
    route came out different (TestRouteEndAcceptsWhatTheStageBeforeLetAJointOvershoot raised KeyError 11, audit 2's
    test table; it passed 1 run in 5, audit 1 L5). Long enough that the clock never decides, as in TestRouteCheckPool
    and TestMotionDispatch."""
    Clock = Patch.object(Bridge, "ROUTE_REACH_ASSIGN_SECONDS", 60.0)
    Clock.start()
    Unittest.addModuleCleanup(Clock.stop)
    # Routes here fly velocity flight, as contact advances, calibration routes, stages across the encoder wrap and
    # set_motion_tuning {"flight": "velocity"} still do; stream flight (opt-in since the 2026-12-04 arm trip) is
    # TestStreamFlight's.
    VelocityFlight = Patch.dict(Bridge.MotionTuningDefaults, {"flight": "velocity"})
    VelocityFlight.start()
    Unittest.addModuleCleanup(VelocityFlight.stop)


def V7ContactAllowance():
    """The v7 contact model: basket and body contact with the full tracking allowance. Under v8
    (CAD-exact contact) BesideMast has the allowance; with this it lacks it again, so the tests of
    leaving (or opening the jaws at) a pose without it keep exercising that path. A pose whose
    box meets the model, or that lacks the rearward allowance, takes it under v8 too."""
    return Patch.dict(Collision.Model, {"ContactTrackingAllowanceRaw": Collision.Model["JointTrackingAllowanceRaw"]})


def MonitorInsideCertificates(Test, Controller, Send):
    """Plan and start a route with Send, then check that every joint position the route
    monitor accepts on each stage lies in a box certified for that stage (by the planner
    or by the bridge). Since v8 (CAD-exact contact) a stage has two certificates: the
    rearward limit's covers every position the monitor accepts, as before; contact's covers
    them less the tracking allowance the contact checks no longer add (ContactTrackingAllowanceRaw),
    the region the route commands.

    Returns (stationary joints whose accepted range was widened by waypoint reach, relieved stages).
    """
    Certified, Edge, RegionReason = {}, Collision.CollisionWorld.EdgeReason, Collision.CollisionWorld.RegionReason

    def Recording(World, Start, Goal, Budget=256, Relief=None, Reach=(0.0, 0.0)):
        Regions = {}

        def Region(Self, Low, High, RearwardSlack=0.0, Inset=None, Check=None):
            Regions.setdefault(Check, (Low.copy(), High.copy()))
            return RegionReason(Self, Low, High, RearwardSlack, Inset, Check)
        with Patch.object(Collision.CollisionWorld, "RegionReason", Region):
            Reason = Edge(World, Start, Goal, Budget, Relief, Reach)
        if Reason is None:
            Certified.setdefault((tuple(Start), tuple(Goal)), []).append((Regions, Relief is not None))
        return Reason
    Waived = (Collision.Model["JointTrackingAllowanceRaw"] - Collision.Model["ContactTrackingAllowanceRaw"]) * 360 / 4096

    with Patch.object(Collision.CollisionWorld, "EdgeReason", Recording):
        Ok, Message = Send()
    Test.assertTrue(Ok, Message)
    Route, Trips = Controller.MotionRoute, []
    Path = Route["Path"]
    Test.assertLess(len(Route["Tight"]), len(Path) - 1)
    Controller.StopMotion = lambda Reason="", Latch=False: Trips.append(Reason)
    Controller.ConfigurationKey = lambda: Route["Configuration"]
    Probed = ProbedPositions(Controller)  # the bus answers each probed position
    Probed.start()
    Widened, Relieved = 0, 0
    for Index, Point in enumerate(Path):
        with Controller.lock:
            if Index:
                for Name, Servo in Controller.servos.items():
                    Servo.present_raw = Path[Index - 1][Name]
                Route["Index"] = Index
                Controller.BeginRouteStage()
            Test.assertFalse(Trips)
            Start = dict(Route["Start"])
            Angles = lambda Raw: tuple(Controller._ik_angle_from_raw(Controller.servos[Name], Raw[Name]) for Name in Bridge.MOTOR_NAMES)
            Boxes = Certified[Angles(Start), Angles(Point)]
            Accepted, Faces = {}, {}
            for Name, Servo in Controller.servos.items():
                Values = []
                for Raw in range(min(Start[Name], Point[Name]) - 70, max(Start[Name], Point[Name]) + 71):
                    Servo.present_raw = Raw
                    Controller.CheckMotionRoute()
                    if Trips:
                        Trips.clear()
                    else:
                        Values.append(Controller._ik_angle_from_raw(Servo, Raw))
                Servo.present_raw = Start[Name]
                Accepted[Name] = (min(Values), max(Values))
                Faces[Name] = Np.sign(Controller._ik_angle_from_raw(Servo, Point[Name]) - Controller._ik_angle_from_raw(Servo, Start[Name]))
                if Start[Name] == Point[Name] and len(Values) > 2 * Collision.Model["JointTrackingAllowanceRaw"] + 1:
                    Widened += 1

            def InsideRegion(Low, High, Relief, Shrink):
                for Joint, Name in enumerate(Bridge.MOTOR_NAMES):
                    # A relieved escape certifies the faces at the measured start with that
                    # pose's own clearance, but the monitor keeps the full tracking allowance
                    # there: a trip coasts the arm, which is worse beside the mast. Only the
                    # faces toward the escape waypoint must match.
                    if (not Relief or Faces[Name] < 0) and Accepted[Name][0] + Shrink < Low[Joint] - 1e-6:
                        return False
                    if (not Relief or Faces[Name] > 0) and Accepted[Name][1] - Shrink > High[Joint] + 1e-6:
                        return False
                return True

            def Inside(Box):
                Regions, Relief = Box
                return all(InsideRegion(*Regions[Check], Relief, Waived if Check == "contact" else 0.0) for Check in Regions)
            Relieved += any(Box[1] for Box in Boxes)
            Test.assertTrue(any(Inside(Box) for Box in Boxes), f"stage {Index}: monitor accepts {Accepted} outside {Boxes}")
    Probed.stop()
    return Widened, Relieved


class LaggingServoModel(ServoModel):
    """A goal speed takes Latency frames to act (ROUTE_BRAKE_LATENCY_S), and braking is what that bound assumes. A joint in
    Stuck does not move, whatever it is told (a loaded shoulder that sticks)."""

    def __init__(Self, Bus, Latency=5, Acceleration=1000.0):
        super().__init__(Bus)
        Self.Latency, Self.Acceleration, Self.Stuck = Latency, Acceleration, set()
        Self.Delayed = {Name: [0.0] * Latency for Name in Bridge.MOTOR_NAMES}
        Self.Wanted = {}  # each joint's velocity command taking effect this frame (velocity mode), raw steps/s

    def Step(Self):
        for Name in Bridge.MOTOR_NAMES:
            Exact = Self.Exact.get(Name, float(Self.Bus.position[Name]))
            if round(Exact) % 4096 != Self.Bus.position[Name]:
                Exact = float(Self.Bus.position[Name])
            Velocity = Self.Velocity.get(Name, 0.0)
            if Self.Bus.reg(Name, "Operating_Mode") == OperatingMode.VELOCITY.value:
                Self.Delayed[Name].append(float(Self.Bus.reg(Name, "Goal_Speed")))
                Wanted = Self.Wanted[Name] = Self.Delayed[Name].pop(0)
            else:
                Wanted = max(-300.0, min(300.0, ((Self.Bus.reg(Name, "Goal_Position") - Exact + 2048) % 4096 - 2048) * 6.0))
            Step = Self.Acceleration * FrameSeconds
            Velocity = 0.0 if Name in Self.Stuck else Velocity + max(-Step, min(Step, Wanted - Velocity))
            Exact += Velocity * FrameSeconds
            Self.Exact[Name], Self.Velocity[Name] = Exact, Velocity
            Self.Bus.position[Name] = int(round(Exact)) % 4096


class SpringBackServoModel(LaggingServoModel):
    """The lift of 2026-11-08 (route_timing 03:27:22Z and 03:34:25Z), on LaggingServoModel. Once the bridge stops it in
    position mode within the tolerance of its goal, it springs back Spring raw over SpringFrames, the way it came, and
    sticks: its position hold does not move it (it held 452 against a 433 goal), and under a velocity command it stays put
    until the commands since it stuck add up to Windup raw steps (a velocity loop's integral winding up: about 1.6 s at the
    24 steps/s floor, as logged), then lurches free at Lurch times its command (twice, as ROUTE_TIGHT_BRAKE_OVERSHOOT
    assumes) for LurchFrames before it follows its commands again. It springs back once. Late: joints that stick at the
    start for that many seconds (as the elbow did at 03:34:25, 0.9 s), so the lift settles before the route can end.

    Repeat: it springs back every time it is stopped so, not once: 2026-11-11 16:08-16:10 at a far, level-wrist hover the
    lift sagged back 10-14 steps after every stop and the pan 1-6 (the lift re-armed every 1.73 s, the pan every 1.37 s).
    Springs: several joints at once, {joint: (Spring, Windup)} or (Spring, Windup, Lurch), in place of Joint, Spring and
    Windup (and Lurch). Phase and StuckFrames are the first joint's."""

    def __init__(Self, Bus, Joint="shoulder_lift", Spring=14, SpringFrames=6, Windup=38.0, Lurch=2.0, LurchFrames=3,
                 Late=None, Repeat=False, Springs=None, **Options):
        super().__init__(Bus, **Options)
        Springs = {Joint: (Spring, Windup)} if Springs is None else dict(Springs)
        Self.Joint, Self.SpringFrames, Self.Repeat = next(iter(Springs), None), SpringFrames, Repeat
        Self.LurchFrames = LurchFrames
        Self.Late, Self.Frame = dict({"elbow_flex": 0.9} if Late is None else Late), 0
        # Per joint: Phase, Way (the way it travels, raw), Count (frames into the phase), Wound (velocity commands since it
        # stuck), StuckFrames (frames stuck under a velocity command), Sprung (how often it sprang back).
        Self.Joints = {Name: {"Spring": Shape[0], "Windup": Shape[1], "Lurch": Shape[2] if len(Shape) > 2 else Lurch,
                              "Phase": None, "Way": 0.0, "Count": 0, "Wound": 0.0, "StuckFrames": 0, "Sprung": 0,
                              "LurchSpeed": 0.0}
                       for Name, Shape in Springs.items()}

    @property
    def Phase(Self):
        return Self.Joints[Self.Joint]["Phase"]

    @property
    def StuckFrames(Self):
        return Self.Joints[Self.Joint]["StuckFrames"]

    def Step(Self):
        Bus = Self.Bus
        Self.Frame += 1
        Self.Stuck = {Late for Late, Seconds in Self.Late.items() if Self.Frame * FrameSeconds < Seconds}
        Before, Modes = {}, {}
        for Name, Joint in Self.Joints.items():
            Velocity = Self.Velocity.get(Name, 0.0)
            Mode = Modes[Name] = Bus.reg(Name, "Operating_Mode")
            Free = Joint["Phase"] is None or (Self.Repeat and Joint["Phase"] == "free")
            if Free and Mode == OperatingMode.VELOCITY.value and abs(Velocity) >= 1:
                Joint["Way"] = 1.0 if Velocity > 0 else -1.0
            Goal = Bus.reg(Name, "Goal_Position")
            Off = abs((Goal - Bus.position[Name] + 2048) % 4096 - 2048)
            if Free and Joint["Way"] and Mode == OperatingMode.POSITION.value and Off <= Bridge.SLIDER_GOAL_TOLERANCE_RAW:
                Joint["Phase"], Joint["Count"], Joint["Wound"] = "spring", 0, 0.0
                Joint["Sprung"] += 1
            Before[Name] = Self.Exact.get(Name, float(Bus.position[Name]))
            if round(Before[Name]) % 4096 != Bus.position[Name]:
                Before[Name] = float(Bus.position[Name])
        super().Step()
        for Name, Joint in Self.Joints.items():
            if Joint["Phase"] is None or Joint["Phase"] == "free":
                continue
            Exact = Self.Exact[Name]
            if Joint["Phase"] == "spring":
                # Pushed back, whatever it is told.
                Exact, Self.Velocity[Name] = Before[Name] - Joint["Way"] * Joint["Spring"] / Self.SpringFrames, 0.0
                Joint["Count"] += 1
                if Joint["Count"] >= Self.SpringFrames:
                    Joint["Phase"] = "stuck"
            elif Joint["Phase"] == "stuck":
                Exact = Before[Name]  # it did not move
                if Modes[Name] == OperatingMode.VELOCITY.value:
                    Joint["Wound"] += abs(Self.Wanted[Name]) * FrameSeconds
                    Joint["StuckFrames"] += 1
                    if Joint["Wound"] >= Joint["Windup"]:
                        # Free at Lurch times the command it broke away on: a stop or a smaller command meanwhile does not
                        # catch it before LurchFrames are up.
                        Joint["Phase"], Joint["Count"], Joint["LurchSpeed"] = "lurch", 0, Self.Wanted[Name] * Joint["Lurch"]
                Self.Velocity[Name] = 0.0
            elif Joint["Phase"] == "lurch":
                Exact, Self.Velocity[Name] = Before[Name] + Joint["LurchSpeed"] * FrameSeconds, Joint["LurchSpeed"]
                Joint["Count"] += 1
                if Joint["Count"] >= Self.LurchFrames:
                    Joint["Phase"] = "free"
            Self.Exact[Name] = Exact
            Bus.position[Name] = int(round(Exact)) % 4096


class SimulatedClock:
    """time.monotonic for a simulated route (Patch.object(Bridge.time, "monotonic", Clock)): it stands still within a
    control frame and Tick moves it one frame on, so the rules that count time (the breakaway, the stall protection)
    see the simulated servos' time rather than how fast the PC runs the frames."""

    def __init__(Self):
        Self.Now = Bridge.time.monotonic()

    def __call__(Self):
        return Self.Now

    def Tick(Self):
        Self.Now += FrameSeconds


def ExecuteTimed(Controller, Bus, Model, Clock, Frames=30 * 30, Each=None, After=0):
    """Execute on simulated time: (frames until the route ended, the fault or protection trip that ended it or None).
    After: frames to go on for once it ended (Each sees them too), the arm holding where the route left it."""
    Ended = None
    for Frame in range(Frames):
        Clock.Tick()
        Controller.last_refresh_s = Clock.Now
        Model.Step()
        Controller.refresh()
        if Each:
            Each(Frame)
        Fault = Controller.MotionFault or (Controller.ProtectionTrip or {}).get("reason")
        if Fault:
            return Frame, Fault
        if Controller.MotionRoute is None and Ended is None:
            Ended = Frame
        if Ended is not None and Frame - Ended >= After:
            return Ended, None
    return None, "did not finish"


def Execute(Test, Controller, Bus, Frames=30 * 90, Each=None, Model=None):
    Model = Model or ServoModel(Bus)
    for Frame in range(Frames):
        Controller.last_refresh_s = Bridge.time.monotonic()  # Simulated frames run faster than real time.
        Model.Step()
        Controller.refresh()
        Test.assertIsNone(Controller.MotionFault)
        if Each:
            Each(Frame)
        if Controller.MotionRoute is None:
            return Frame
    Test.fail("Route did not finish")


class FlyByRouteTests(Unittest.TestCase):
    def TestArmBesideMastReachesTableTarget(Self):
        Controller, Bus = MakeController()
        Place(Controller, Bus, BesideMast)
        # v8 (CAD-exact contact): the pose is clear of the mast, so it has the allowance.
        Self.assertIsNone(Controller.CollisionWorld().PoseReason(Controller._current_ik_angles()))
        with V7ContactAllowance():
            Self.LeaveBesideMastForTableTarget(Controller, Bus)

    def LeaveBesideMastForTableTarget(Self, Controller, Bus):
        World = Controller.CollisionWorld()
        Start = Controller._current_ik_angles()
        Self.assertIn("robot body", World.PoseReason(Start))
        Self.assertIsNone(World.PoseReason(Start, Tracking=False))
        Ok, Message = Controller.send_ik(Target={**TableTarget, "wrist_pitch": TablePitch})
        Self.assertTrue(Ok, Message)
        # Only leading stages may use the start pose's own clearance; the rest pass the full check.
        Check, Strict, Relieved = Controller.SolverSnapshot(), [], 0
        Relief = World.StartRelief(Np.array([Start[Name] for Name in Cad.JointNames]))
        Self.assertIsNotNone(Relief)
        for Raw in Controller.MotionRoute["Path"]:
            try:
                Check.ValidateMotionPath(Raw)
                Strict.append(True)
            except ValueError:
                Self.assertTrue(all(not Value for Value in Strict), "Relief after a fully checked stage")
                Check.ValidateMotionPath(Raw, Relief=Relief)
                Relieved += 1
                Strict.append(False)
            for Name, Value in Raw.items():
                Check.servos[Name].present_raw = Value
        Self.assertEqual(Relieved, 1)
        Execute(Self, Controller, Bus)
        Tip = Cad.Positions(Controller.arm_geometry, Controller._current_ik_angles())[-1]
        Self.assertLess(Math.dist(tuple(Tip.values()), tuple(TableTarget.values())), .8)
        Self.assertTrue(Bus.torque_enabled)

    def TestHoldBesideMastCorrectsDriftWithoutCoasting(Self):
        Controller, Bus = MakeController()
        Place(Controller, Bus, BesideMast)
        for Servo in Controller.servos.values():
            Servo.Holding = True
        Controller.refresh()
        Hold = Controller.servos["elbow_flex"].target_raw
        Bus.position["elbow_flex"] += 20
        Model = ServoModel(Bus)
        for _ in range(90):
            Controller.last_refresh_s = Bridge.time.monotonic()
            Model.Step()
            Controller.refresh()
            Self.assertIsNone(Controller.MotionFault)
        Self.assertTrue(Bus.torque_enabled)
        Self.assertLessEqual(Controller._circular_raw_distance(Controller.servos["elbow_flex"].present_raw, Hold),
                             Bridge.SLIDER_GOAL_TOLERANCE_RAW)

    def TestUncheckableHoldReturnKeepsServoHoldInsteadOfCoasting(Self):
        Controller, Bus = MakeController()
        Place(Controller, Bus, BesideMast)
        for Servo in Controller.servos.values():
            Servo.Holding = True
        Controller.refresh()
        Goal = Bus.reg("elbow_flex", "Goal_Position")
        Bus.position["elbow_flex"] += 20
        Blocked = Controller.CollisionWorld()
        Blocked.EdgeReason = lambda *Args, **Options: "robot body or camera head"
        Controller.CollisionWorld = lambda Calibration=False, Scene=True: Blocked
        for _ in range(3):
            Controller.refresh()
        Self.assertIsNone(Controller.MotionFault)
        Self.assertTrue(Bus.torque_enabled)
        # The servo keeps its own position hold on the original goal.
        Self.assertEqual(Bus.reg("elbow_flex", "Operating_Mode"), OperatingMode.POSITION.value)
        Self.assertEqual(Bus.reg("elbow_flex", "Goal_Position"), Goal)
        Self.assertIn("still holding", Controller.status)

    def TestDeepModelContactAtStartIsRefusedWithoutWrites(Self):
        Controller, Bus = MakeController()
        World = Controller.CollisionWorld()
        Pose = dict(BesideMast)
        while World.PoseReason(Pose, Tracking=False, RearwardSlack=Math.inf) is None:
            Pose["shoulder_pan"] -= 0.25
        # Resting against the mast is still a pose the arm can leave...
        Self.assertTrue(World.StartRelief(Np.array([Pose[Name] for Name in Collision.Names]))["InsetCm"])
        while True:
            try:
                World.StartRelief(Np.array([Pose[Name] for Name in Collision.Names]))
            except ValueError:
                break
            Pose["shoulder_pan"] -= 0.25
        # ...but not a link pressed deeper than the model's looseness allows.
        Place(Controller, Bus, Pose)
        Ok, Message = Controller.send_ik(Target={**TableTarget, "wrist_pitch": TablePitch})
        Self.assertFalse(Ok)
        Self.assertIn("move the arm clear by hand", Message)
        Self.assertFalse(Bus.writes)

    def TestArmRestingOnTheBasketLiftsOffWithoutPressingFurtherIn(Self):
        for Pose in RestingOnBasketRaw:
            with Self.subTest(Pose=Pose):
                Self.CheckLiftOff(Pose)

    def CheckLiftOff(Self, Pose):
        Controller, Bus = MakeController()
        Controller.SetMotionSpeed(100)
        for Name, Raw in Pose.items():
            Servo = Controller.servos[Name]
            Servo.present_raw = Servo.target_raw = Servo.HardwareRaw = Bus.position[Name] = Raw
        Bus.configure_motors()
        Controller.refresh()
        World = Controller.CollisionWorld()
        Start = Np.array([Controller._current_ik_angles()[Name] for Name in Collision.Names])
        Self.assertIn("basket", World.PoseReason(dict(zip(Collision.Names, Start)), Tracking=False, RearwardSlack=Math.inf))
        Inset = World.StartRelief(Start)["InsetCm"]
        Self.assertTrue(Inset)
        Ok, Message = Controller.go_home()
        Self.assertTrue(Ok, Message)
        Self.assertIn(0, Controller.MotionRoute["Tight"])
        Deepest = {}

        def Watch(_):
            Angles = Np.array([Controller._current_ik_angles()[Name] for Name in Collision.Names])
            if World.IntervalReason(Angles, Angles, False, Math.inf):
                for Index, Depth in World.ContactInset(Angles).items():
                    Deepest[Index] = max(Deepest.get(Index, 0.0), Depth - Collision.ContactReliefMarginCm)
        Execute(Self, Controller, Bus, Each=Watch)
        # Only the boxes that already overlapped ever overlap, and never by more than the margin beyond their start.
        Self.assertLessEqual(set(Deepest), set(Inset))
        for Index, Depth in Deepest.items():
            Self.assertLessEqual(Depth, Inset[Index], (World.Boxes[Index][0], Depth, Inset[Index]))
        Home = {Name: Controller._clamp_raw(Controller.servos[Name], Controller.home_preset[Name]) for Name in Bridge.HOME_MOTOR_NAMES}
        for Name, Raw in Home.items():
            Self.assertLessEqual(Controller._circular_raw_distance(Controller.servos[Name].present_raw, Raw), Bridge.SLIDER_GOAL_TOLERANCE_RAW)

    def TestIntermediateWaypointsAreFlownThroughWithoutParking(Self):
        Controller, Bus = MakeController()
        Controller.SetMotionSpeed(100)
        Place(Controller, Bus, BesideMast)
        Ok, Message = Controller.send_ik(Target={**TableTarget, "wrist_pitch": TablePitch})
        Self.assertTrue(Ok, Message)
        Stages = len(Controller.MotionRoute["Path"])
        Self.assertGreater(Stages, 5)
        Bus.writes.clear()
        Parked = []

        def Watch(_):
            Route = Controller.MotionRoute
            if Route is not None and Route["Index"] < len(Route["Path"]) - 1:
                Parked.extend(Name for Register, Name, Value in Bus.writes
                              if Register == "Operating_Mode" and Value == OperatingMode.POSITION.value)
            Bus.writes.clear()

        Execute(Self, Controller, Bus, Each=Watch)
        # Joints may start or stop streaming when their own motion begins or ends,
        # but never park at every waypoint.
        Self.assertLess(len(Parked), Stages // 2, Parked)

    def TestMovingJointsProgressTogether(Self):
        Controller, Bus = MakeController()
        Controller.SetMotionSpeed(100)
        Start = Controller._current_ik_angles()
        Goal = dict(Start, shoulder_pan=Start["shoulder_pan"] - 5, shoulder_lift=Start["shoulder_lift"] - 40,
                    elbow_flex=Start["elbow_flex"] + 30)
        Self.assertIsNone(Controller.CollisionWorld().PoseReason(Goal))
        Targets = {Name: Controller._ik_raw_from_angle(Controller.servos[Name], Goal[Name]) for Name in Cad.SolveNames}
        Origin = {Name: Controller._slider_track_pos(Controller.servos[Name], Controller.servos[Name].present_raw) for Name in Targets}
        Ok, Message = Controller.SendJointMotion(Targets, "Test")
        Self.assertTrue(Ok, Message)
        Spread = []

        def Watch(_):
            Fractions = []
            for Name in ("shoulder_lift", "elbow_flex"):
                Servo = Controller.servos[Name]
                Travel = Controller._slider_track_pos(Servo, Targets[Name]) - Origin[Name]
                Fractions.append((Controller._slider_track_pos(Servo, Servo.present_raw) - Origin[Name]) / Travel)
            if 0.2 < min(Fractions) < 0.8:
                Spread.append(max(Fractions) - min(Fractions))

        Execute(Self, Controller, Bus, Each=Watch)
        Self.assertTrue(Spread)
        # Independent full-speed joints would differ by far more: the shoulder is capped at 170 steps/s.
        Self.assertLess(max(Spread), 0.2)

    def TestSynchronizedSpeedsKeepTheLeadJointAtCruise(Self):
        Controller, Bus = MakeController()
        Controller.SetMotionSpeed(100)
        Start = Controller._current_ik_angles()
        Goal = dict(Start, shoulder_lift=Start["shoulder_lift"] - 40, elbow_flex=Start["elbow_flex"] + 30)
        Targets = {Name: Controller._ik_raw_from_angle(Controller.servos[Name], Goal[Name]) for Name in Cad.SolveNames}
        Ok, Message = Controller.SendJointMotion(Targets, "Test")
        Self.assertTrue(Ok, Message)
        # The lift leads, and cruises at its own 100% ceiling (lower than the top one).
        Cruise = Controller.MotionSpeedCeilings(100)["shoulder_lift"]
        with Controller.lock, Patch.object(Bridge.BridgeController, "RouteBrakingSpeed", staticmethod(lambda Room, Overshoot=None: Math.inf)):
            Speeds = Controller.RouteSpeeds()
        Lift, Elbow = abs(Speeds["shoulder_lift"]), abs(Speeds["elbow_flex"])
        Self.assertEqual(Lift, Cruise)
        Self.assertAlmostEqual(Elbow / Lift, 30 / 40, delta=0.05)
        # Until the next leg can start, no joint approaches faster than it could stop within its checked reach: the
        # one this waypoint's stage was certified with for that joint (RouteStopRoom).
        with Controller.lock:
            Capped = Controller.RouteSpeeds()
            Point = Controller.MotionRoute["Path"][0]
            for Name, Speed in Capped.items():
                Servo = Controller.servos[Name]
                Error = abs(Controller._slider_track_pos(Servo, Point[Name]) - Controller._slider_track_pos(Servo, Servo.present_raw))
                Room, Overshoot = Controller.RouteStopRoom(0, Name)
                Self.assertLessEqual(abs(Speed), Controller.RouteBrakingSpeed(Error + Room, Overshoot) + 1)

    def TestRouteMonitorStaysInsideEveryCertifiedStage(Self):
        # Leaving BesideMast: with the v7 contact allowance its first stage is relieved; under v8 (CAD-exact
        # contact) it has the allowance and none is.
        for Model, Expected in ((V7ContactAllowance, 1), (lambda: Patch.dict(Collision.Model, {}), 0)):
            with Model():
                Controller, Bus = MakeController()
                Controller.SetMotionSpeed(100)
                Place(Controller, Bus, BesideMast)
                Widened, Relieved = MonitorInsideCertificates(Self, Controller,
                    lambda: Controller.send_ik(Target={**TableTarget, "wrist_pitch": TablePitch}))
                Self.assertEqual(Relieved, Expected)
        # Under v8 some waypoints took the run reach (more than the next leg: through the next waypoint's reach), and
        # the monitor accepted no more than was certified there either.
        Route, Track = Controller.MotionRoute, lambda Name, Raw: Controller._slider_track_pos(Controller.servos[Name], Raw)
        Self.assertTrue(any(Reach.get(Name, 0) > max(Collision.WaypointReachRaw, abs(
            Track(Name, Route["Path"][Index + 1][Name]) - Track(Name, Route["Path"][Index][Name])))
            for Index, Reach in Route["Reach"].items() if Index + 1 < len(Route["Path"]) for Name in Bridge.MOTOR_NAMES),
            Route["Reach"])

    def TestRouteMonitorCoversJointsSettlingAtBends(Self):
        Controller, Bus = MakeController()
        Start = {Name: Servo.present_raw for Name, Servo in Controller.servos.items()}
        Points, Point = [], dict(Start)
        for Name in ("shoulder_pan", "elbow_flex", "elbow_flex", "wrist_flex", "shoulder_pan"):
            Point = {**Point, Name: Point[Name] + 40}
            Points.append(Point)

        class ClearWorld(Collision.CollisionWorld):
            def __init__(Self):
                Self.Slack = Collision.Model["JointTrackingAllowanceRaw"] * 360 / 4096

            def IntervalReason(Self, Low, High, Tracking=True, RearwardSlack=0.0):
                return None

        def Send():
            # Every bend is flown past, so each joint that stops moving at one keeps settling room.
            Path = Controller.AssignRouteReach(Collision.RoutePath(Points))
            Check = Controller.SolverSnapshot()
            for Raw in Path:
                Check.ValidateMotionPath(Raw)
                for Name in Bridge.MOTOR_NAMES:
                    Check.servos[Name].present_raw = Raw[Name]
            with Controller.lock:
                Controller.StartMotionRoute(Path)
            return True, "started"
        with Patch.object(Controller, "CollisionWorld", return_value=ClearWorld()):
            Widened, Relieved = MonitorInsideCertificates(Self, Controller, Send)
        Self.assertEqual(Relieved, 0)
        Self.assertGreater(Widened, 0)

    def TestOnlyJointsSettlingFromAFlownWaypointKeepItsReach(Self):
        Controller, Bus = MakeController()
        Start = {Name: Servo.present_raw for Name, Servo in Controller.servos.items()}
        Moves = ("shoulder_pan", "elbow_flex", "elbow_flex", "wrist_flex", "elbow_flex")
        Points, Point = [], dict(Start)
        for Name in Moves:
            Point = {**Point, Name: Point[Name] + 40}
            Points.append(Point)
        Path = Collision.RoutePath(Points, {3})
        Allowance, Reach = Collision.Model["JointTrackingAllowanceRaw"], Collision.WaypointReachRaw
        Expected = [set(), {"shoulder_pan"}, {"shoulder_pan", "elbow_flex"}, {"shoulder_pan", "elbow_flex"}, set()]
        Trips = []
        with Controller.lock, ProbedPositions(Controller):
            Controller.StartMotionRoute(Path)
            Controller.StopMotion = lambda Reason="", Latch=False: Trips.append(Reason)
            Route = Controller.MotionRoute
            for Index, Displaced in enumerate(Expected):
                if Index:
                    for Name, Servo in Controller.servos.items():
                        Servo.present_raw = Points[Index - 1][Name]
                    Route["Index"] = Index
                    Controller.BeginRouteStage()
                Self.assertEqual(set(Route["Displaced"]), Displaced)
                for Name in ("shoulder_pan", "wrist_roll"):
                    Servo, Origin = Controller.servos[Name], Route["Start"][Name]
                    if Points[Index][Name] != Origin:
                        continue  # Moving on this stage.
                    Limit = Allowance + (Reach if Name in Displaced else 0)
                    for Offset, Trip in ((Limit, False), (-Limit, False), (Limit + 1, True), (-Limit - 1, True)):
                        Servo.present_raw = Origin + Offset
                        Controller.CheckMotionRoute()
                        Self.assertEqual(bool(Trips), Trip, (Index, Name, Offset))
                        Trips.clear()
                    Servo.present_raw = Origin
        # Reach assignment certifies with the same joints. A reach that fails at
        # waypoint 3 makes it tight, which clears the reach for the stage after it.
        Used = {}

        def Validate(Check, Targets, Calibration=False, Relief=None, Reach=({}, 0), Budget=256):
            Index = next(Index for Index, Point in enumerate(Points) if Point == Targets)
            if Index == 3 and Reach[1]:
                raise ValueError("reach blocked")
            Used[Index] = {Name for Name, Steps in Reach[0].items() if Steps}
        for Name, Servo in Controller.servos.items():
            Servo.present_raw = Start[Name]
        with Patch.object(Bridge.BridgeController, "ValidateMotionPath", Validate):
            Assigned = Controller.AssignRouteReach(Collision.RoutePath(Points))
        Self.assertEqual(Assigned.Tight, {3})
        Self.assertEqual([Used[Index] for Index in range(4)], Expected[:4])
        Self.assertNotIn(4, Used)  # Between a tight waypoint and the route end there is no reach to check.

    def TestTightWaypointsArePassedInsideTheAllowanceWithoutParking(Self):
        Controller, Bus = MakeController()
        Controller.SetMotionSpeed(100)
        Start = {Name: Servo.present_raw for Name, Servo in Controller.servos.items()}
        Angles = Controller._current_ik_angles()
        Raw = lambda Name, Angle: Controller._ik_raw_from_angle(Controller.servos[Name], Angle)
        Points = [{**Start, "shoulder_lift": Raw("shoulder_lift", Angles["shoulder_lift"] - 6 * Step),
                   "elbow_flex": Raw("elbow_flex", Angles["elbow_flex"] + 4.5 * Step)} for Step in range(1, 6)]
        Tight = {1, 2}
        Passed, Parked, Last = [], [], [0]
        with Controller.lock:
            Controller.StartMotionRoute(Collision.RoutePath(Points, Tight))
        Bus.writes.clear()

        def Watch(_):
            Route = Controller.MotionRoute
            Index = len(Points) if Route is None else Route["Index"]
            if Index != Last[0] and Last[0] < len(Points) - 1:
                Point = Points[Last[0]]
                Passed.append((Last[0], max(Controller._circular_raw_distance(Servo.present_raw, Point[Name])
                                            for Name, Servo in Controller.servos.items())))
            Last[0] = Index
            if Route is not None and Route["Index"] < len(Points) - 1:
                Parked.extend(Name for Register, Name, Value in Bus.writes
                              if Register == "Operating_Mode" and Value == OperatingMode.POSITION.value)
            Bus.writes.clear()

        Execute(Self, Controller, Bus, Each=Watch)
        Self.assertEqual([Index for Index, _ in Passed], list(range(len(Points) - 1)))
        for Index, Error in Passed:
            if Index in Tight:
                Self.assertLessEqual(Error, Controller.RouteTightToleranceRaw(), Passed)
        Self.assertFalse(Parked)

    def TestTightWaypointLetsAJointCarryOnPastIt(Self):
        Controller, Bus = MakeController()
        Start = {Name: Servo.present_raw for Name, Servo in Controller.servos.items()}
        Points = [{**Start, "elbow_flex": Start["elbow_flex"] + 60},
                  {**Start, "elbow_flex": Start["elbow_flex"] + 120},
                  {**Start, "elbow_flex": Start["elbow_flex"] + 120, "shoulder_pan": Start["shoulder_pan"] + 60}]
        with Controller.lock:
            Controller.StartMotionRoute(Collision.RoutePath(Points, {0, 1}))
            Route = Controller.MotionRoute
            Elbow = Controller.servos["elbow_flex"]
            # Overshot the first tight waypoint but keeps going the same way: no need to come back.
            Elbow.present_raw = Points[0]["elbow_flex"] + 12
            Self.assertTrue(Controller.RouteWaypointPassed())
            Self.assertNotIn("elbow_flex", Controller.RouteSpeeds())
            for Name, Servo in Controller.servos.items():
                Servo.present_raw = Points[0][Name]
            Route["Index"] = 1
            Controller.BeginRouteStage()
            # Overshot the second, where it stops: it must return within the tight tolerance.
            Elbow.present_raw = Points[1]["elbow_flex"] + 12
            Self.assertFalse(Controller.RouteWaypointPassed())
            Self.assertIn("elbow_flex", Controller.RouteSpeeds())
            Elbow.present_raw = Points[1]["elbow_flex"] + Controller.RouteTightToleranceRaw()
            Self.assertTrue(Controller.RouteWaypointPassed())

    def TestTightWaypointWaitsForJointsThatHoldStill(Self):
        Controller, Bus = MakeController()
        Start = {Name: Servo.present_raw for Name, Servo in Controller.servos.items()}
        Points = [{**Start, "shoulder_pan": Start["shoulder_pan"] + 60},
                  {**Start, "shoulder_pan": Start["shoulder_pan"] + 60, "elbow_flex": Start["elbow_flex"] + 60},
                  {**Start, "shoulder_pan": Start["shoulder_pan"] + 60, "elbow_flex": Start["elbow_flex"] + 120}]
        for Tight, Waits in ((set(), False), ({1}, True)):
            with Controller.lock:
                Controller.StartMotionRoute(Collision.RoutePath(Points, Tight))
                Route = Controller.MotionRoute
                for Name, Servo in Controller.servos.items():
                    Servo.present_raw = Points[0][Name]
                Route["Index"] = 1
                Controller.BeginRouteStage()
                # The elbow arrived; the pan, which moved into the waypoint before, is still 20 steps past it.
                Controller.servos["elbow_flex"].present_raw = Points[1]["elbow_flex"]
                Controller.servos["shoulder_pan"].present_raw = Points[1]["shoulder_pan"] + 20
                Controller.CheckMotionRoute()
                Self.assertIsNotNone(Controller.MotionRoute)
                Self.assertEqual(Controller.RouteWaypointPassed(), not Waits)
                Controller.servos["shoulder_pan"].present_raw = Points[1]["shoulder_pan"] + Controller.RouteTightToleranceRaw()
                Self.assertTrue(Controller.RouteWaypointPassed())
                Controller.MotionRoute = None

    @staticmethod
    def PlaceRaw(Percent, Raw):
        Controller, Bus = MakeController()
        for Name, Value in Raw.items():
            Servo = Controller.servos[Name]
            Servo.present_raw = Servo.target_raw = Servo.HardwareRaw = Bus.position[Name] = Value
        Bus.configure_motors()
        Controller.refresh()
        Controller.SetMotionSpeed(Percent)
        return Controller, Bus

    @staticmethod
    def DisplayTarget(Controller, Display, Pitch):
        """A send_ik target for a point in the app's display frame (X mirrored)."""
        Visual = {"x": -Display["x"], "y": Display["y"], "z": Display["z"]}
        return {**Controller.ModelPointFromVisualPoint(Visual), "wrist_pitch": Pitch}

    def SendHoverFromHome(Self, Percent):
        Controller, Bus = Self.PlaceRaw(Percent, HomeOpenRaw)
        Ok, Message = Controller.send_ik(Target=Self.DisplayTarget(Controller, HoverDisplay, HoverPitch))
        Self.assertTrue(Ok, Message)
        return Controller, Bus

    def TestArriveWaypointKeepsItsApproachReachWhenTheNextStageCannotTakeIt(Self):
        """2026-10-03, the lift off the can beside the basket rim: each stage certified its own goal reach but not the
        reach at its start (joints settling from the waypoint before it, toward the rim). Both waypoints became tight,
        four of the five. Now the waypoint before becomes an arrive waypoint and keeps its own reach."""
        Controller, Bus = MakeController()
        Start = {Name: Servo.present_raw for Name, Servo in Controller.servos.items()}
        Points = [{**Start, "elbow_flex": Start["elbow_flex"] + 40 * Step} for Step in (1, 2, 3, 4)]
        Used = []

        def Validate(Check, Targets, Calibration=False, Relief=None, Reach=({}, 0), Budget=256):
            Index = next(Index for Index, Point in enumerate(Points) if Point == Targets)
            Goal = max(Reach[1].values(), default=0) if isinstance(Reach[1], dict) else Reach[1]
            Used.append((Index, frozenset(Name for Name, Steps in Reach[0].items() if Steps), Goal))
            if Index == 2 and any(Reach[0].values()):
                raise ValueError("start reach blocked")
        with Patch.object(Bridge.BridgeController, "ValidateMotionPath", Validate):
            Assigned = Controller.AssignRouteReach(Collision.RoutePath(Points))
        Self.assertEqual(Assigned.Tight, set())
        Self.assertEqual(Assigned.Arrive, {1})
        Self.assertNotIn(1, Assigned.Reach)  # Tried smaller first, but arrived at it keeps the plain reach.
        # Stage 2 certified its own goal reach with none at its start; stage 1 kept the reach it certified with.
        Self.assertIn((2, frozenset(), Collision.WaypointReachRaw), Used)
        Self.assertIn((1, frozenset({"elbow_flex"}), Collision.WaypointReachRaw), Used)
        # A stage that cannot take its own goal reach either way still makes its waypoint tight.
        Used.clear()

        def Blocked(Check, Targets, Calibration=False, Relief=None, Reach=({}, 0), Budget=256):
            Index = next(Index for Index, Point in enumerate(Points) if Point == Targets)
            if Index == 2 and (Reach[1] or any(Reach[0].values())):
                raise ValueError("reach blocked")
        with Patch.object(Bridge.BridgeController, "ValidateMotionPath", Blocked):
            Assigned = Controller.AssignRouteReach(Collision.RoutePath(Points))
        Self.assertEqual((Assigned.Tight, Assigned.Arrive), ({2}, {1}))

    def TestArriveWaypointIsApproachedWithItsReachAndLeftWithNone(Self):
        Controller, Bus = MakeController()
        Start = {Name: Servo.present_raw for Name, Servo in Controller.servos.items()}
        Points = [{**Start, "shoulder_pan": Start["shoulder_pan"] + 60},
                  {**Start, "shoulder_pan": Start["shoulder_pan"] + 120, "elbow_flex": Start["elbow_flex"] + 60},
                  {**Start, "shoulder_pan": Start["shoulder_pan"] + 120, "elbow_flex": Start["elbow_flex"] + 120}]
        Allowance, Reach = Collision.Model["JointTrackingAllowanceRaw"], Collision.WaypointReachRaw
        Trips = []
        with Controller.lock, ProbedPositions(Controller):
            Controller.StartMotionRoute(Collision.RoutePath(Points, Arrive={1}))
            Controller.StopMotion = lambda Reason="", Latch=False: Trips.append(Reason)
            Route = Controller.MotionRoute
            for Name, Servo in Controller.servos.items():
                Servo.present_raw = Points[0][Name]
            Route["Index"] = 1
            Controller.BeginRouteStage()
            # Approached like a flown waypoint: braking room is its reach plus the allowance ...
            Self.assertEqual(Controller.RouteStopRoom(1, "elbow_flex"), (Reach + Allowance - Bridge.ROUTE_BRAKE_GUARD_RAW, Bridge.ROUTE_BRAKE_OVERSHOOT))
            # ... and the monitor allows an overshoot into it.
            Elbow = Controller.servos["elbow_flex"]
            for Offset, Trip in ((Reach + Allowance, False), (Reach + Allowance + 1, True)):
                Elbow.present_raw = Points[1]["elbow_flex"] + Offset
                Controller.CheckMotionRoute()
                Self.assertEqual(bool(Trips), Trip, Offset)
                Trips.clear()
            # But the next stage starts only once every joint has arrived: the pan, which holds still next, is 20 past.
            Elbow.present_raw = Points[1]["elbow_flex"]
            Controller.servos["shoulder_pan"].present_raw = Points[1]["shoulder_pan"] + 20
            Self.assertFalse(Controller.RouteWaypointPassed())
            Self.assertIn("shoulder_pan", Controller.RouteSpeeds())
            Controller.servos["shoulder_pan"].present_raw = Points[1]["shoulder_pan"] + Controller.RouteTightToleranceRaw()
            Self.assertTrue(Controller.RouteWaypointPassed())
            # The stage after it has no waypoint reach at its start: the holding pan keeps the plain allowance.
            Controller.servos["shoulder_pan"].present_raw = Points[1]["shoulder_pan"]
            Route["Index"] = 2
            Controller.BeginRouteStage()
            Self.assertEqual(Route["Displaced"], {})
            Pan = Controller.servos["shoulder_pan"]
            for Offset, Trip in ((Allowance, False), (-Allowance, False), (Allowance + 1, True), (-Allowance - 1, True)):
                Pan.present_raw = Points[1]["shoulder_pan"] + Offset
                Controller.CheckMotionRoute()
                Self.assertEqual(bool(Trips), Trip, Offset)
                Trips.clear()

    def TestWideReachOnlyForJointsCarryingOnWithinTheNextStage(Self):
        """The lift carries on through waypoint 0 and gets half its 132-step travel; the pan's half (19) is less than
        the plain reach, so it keeps that. Capped by the next stage's travel, and nothing for a joint turning back."""
        Controller, Bus = MakeController()
        Points = Self.StagedPanAndLift(Controller)
        Start = {Name: Servo.present_raw for Name, Servo in Controller.servos.items()}
        Plain = Collision.WaypointReachRaw
        Wide = Controller.WideWaypointReach(Start, Points[0], Points[1])
        Self.assertEqual(Wide, {**dict.fromkeys(Bridge.MOTOR_NAMES, Plain), "shoulder_lift": 66})
        Short = {**Points[1], "shoulder_lift": Controller.RawAlongTrack("shoulder_lift", Points[0]["shoulder_lift"],
                                                                         Points[1]["shoulder_lift"], 40 / 132)}
        Self.assertEqual(Controller.WideWaypointReach(Start, Points[0], Short)["shoulder_lift"], 40)
        Back = {**Points[1], "shoulder_lift": Start["shoulder_lift"]}
        Self.assertIsNone(Controller.WideWaypointReach(Start, Points[0], Back))
        Gripper = Controller.servos["gripper"]
        Opening = {Name: {**Point, "gripper": Controller.RawAlongTrack("gripper", Gripper.present_raw, Gripper.range_max, Step / 4)}
                   for Step, (Name, Point) in enumerate((("Point", Points[0]), ("After", Points[1])), start=1)}
        Self.assertEqual(Controller.WideWaypointReach(Start, Opening["Point"], Opening["After"])["gripper"], Plain)
        # The full reach, tried first: the whole of each carrying joint's travel, still no more than the next stage's.
        Full = Controller.FullWaypointReach(Start, Points[0], Points[1], Wide)
        Self.assertEqual(Full, {**dict.fromkeys(Bridge.MOTOR_NAMES, Plain), "shoulder_lift": 132, "shoulder_pan": 38})
        Self.assertEqual(Controller.FullWaypointReach(Start, Points[0], Short)["shoulder_lift"], 40)
        # The lift turning back keeps the plain reach; the pan carrying on gets its whole 38.
        Self.assertEqual(Controller.FullWaypointReach(Start, Points[0], Back),
                         {**dict.fromkeys(Bridge.MOTOR_NAMES, Plain), "shoulder_pan": 38})
        Self.assertEqual(Controller.FullWaypointReach(Start, Opening["Point"], Opening["After"])["gripper"], Plain)
        # None where it is no wider than the half.
        Self.assertIsNone(Controller.FullWaypointReach(Start, Points[0], Points[1], Full))

    def TestWideReachIsAssignedWhereItCertifiesAndOnlyAtHighSpeed(Self):
        """Each waypoint tries the half reach, then the plain one; once every waypoint has its reach, those that took
        the half try the full one (the whole next leg) with the time left: the widest that certifies is the one it
        gets, the region the monitor accepts and the room it brakes for."""
        Controller, Bus = MakeController()
        Points = Self.StagedPanAndLift(Controller)
        Tried = []
        Lift = lambda Reach: Reach[1].get("shoulder_lift", 0)
        Kind = lambda Reach: ("full" if Lift(Reach) > 66 else "half" if Lift(Reach) > Collision.WaypointReachRaw
                              else "plain") if isinstance(Reach[1], dict) and Reach[1] else "none"

        def Validate(Check, Targets, Calibration=False, Relief=None, Reach=({}, 0), Budget=256):
            Index = next(Index for Index, Point in enumerate(Points) if Point == Targets)
            Tried.append((Index, Kind(Reach)))
            if (Index, Kind(Reach)) in Blocks:
                raise ValueError("reach blocked")
        Controller.SetMotionSpeed(100)
        # Waypoint 0 certifies the full reach; waypoint 1 neither wide one and keeps the plain one, flown; 2 is the end.
        Blocks = {(1, "full"), (1, "half")}
        with Patch.object(Bridge.BridgeController, "ValidateMotionPath", Validate):
            Assigned = Controller.AssignRouteReach(Collision.RoutePath(Points))
        Self.assertEqual(set(Assigned.Reach), {0})
        # Then the run reach: through the next leg and waypoint 1's plain reach beyond it (AssignRunReach).
        Self.assertEqual((Assigned.Reach[0]["shoulder_lift"], Assigned.Reach[0]["shoulder_pan"]), (132 + 32, 38 + 32))
        Self.assertEqual((Assigned.Tight, Assigned.Arrive), (set(), set()))
        Self.assertEqual(Tried, [(0, "half"), (1, "half"), (1, "plain"), (2, "none"), (0, "full"), (0, "full")])
        # Where the full reach does not certify, the half stays.
        Blocks, Tried[:] = {(0, "full")}, []
        with Patch.object(Bridge.BridgeController, "ValidateMotionPath", Validate):
            Assigned = Controller.AssignRouteReach(Collision.RoutePath(Points))
        Self.assertEqual(Assigned.Reach[0]["shoulder_lift"], 66)
        Self.assertEqual(Tried, [(0, "half"), (1, "half"), (2, "none"), (0, "full"), (1, "full")])
        Self.assertEqual(Assigned.Reach[1]["shoulder_lift"], 132)
        # The full reach only with the time the first pass leaves.
        Blocks, Tried[:] = set(), []
        with Patch.object(Bridge, "ROUTE_REACH_ASSIGN_SECONDS", 0.0), \
                Patch.object(Bridge.BridgeController, "ValidateMotionPath", Validate):
            Controller.AssignRouteReach(Collision.RoutePath(Points))
        Self.assertNotIn("full", {Reach for _, Reach in Tried})
        # Since 2026-11-10 at every throttle (Aaran: motion speed first, planning time does not matter).
        Controller.SetMotionSpeed(10)
        Blocks, Tried[:] = set(), []
        with Patch.object(Bridge.BridgeController, "ValidateMotionPath", Validate):
            Self.assertEqual(Controller.AssignRouteReach(Collision.RoutePath(Points)).Reach[0]["shoulder_lift"], 264)
        # Below a minimum throttle, where one is set, neither is tried (the full only where the half certified).
        Self.enterContext(Patch.object(Bridge, "ROUTE_WIDE_REACH_MINIMUM_PERCENT", 50))
        Controller.SetMotionSpeed(49)
        Blocks, Tried[:] = set(), []
        with Patch.object(Bridge.BridgeController, "ValidateMotionPath", Validate):
            Self.assertEqual(Controller.AssignRouteReach(Collision.RoutePath(Points)).Reach, {})
        Self.assertEqual({Reach for _, Reach in Tried}, {"plain", "none"})
        # With a cap on misses, a route stops trying each after its own (no cap since 2026-11-10).
        Self.enterContext(Patch.object(Bridge, "ROUTE_WIDE_REACH_MISSES", 2))
        Self.enterContext(Patch.object(Bridge, "ROUTE_FULL_REACH_MISSES", 2))
        Controller.SetMotionSpeed(100)
        Start = {Name: Servo.present_raw for Name, Servo in Controller.servos.items()}
        Longer = [{**Start, "shoulder_pan": Self.Along(Controller, "shoulder_pan", 100 * Step)} for Step in range(1, 9)]
        Tried.clear()

        def Blocked(Check, Targets, Calibration=False, Relief=None, Reach=({}, 0), Budget=256):
            Wide = isinstance(Reach[1], dict) and max(Reach[1].values(), default=0)
            Tried.append(Wide if Wide and Wide > Collision.WaypointReachRaw else None)
            if Tried[-1] in Blocking:
                raise ValueError("wide reach blocked")
        # Every wider reach blocked: the half is not tried after its misses, and the full only where the half certified.
        Blocking = {50, 100}
        with Patch.object(Bridge.BridgeController, "ValidateMotionPath", Blocked):
            Assigned = Controller.AssignRouteReach(Collision.RoutePath(Longer))
        Self.assertEqual(sorted(Reach for Reach in Tried if Reach), [50] * Bridge.ROUTE_WIDE_REACH_MISSES)
        Self.assertEqual((Assigned.Reach, Assigned.Tight), ({}, set()))
        # Only the full reach blocked: every waypoint keeps the half, and the full is not tried after its own misses.
        Blocking, Tried[:] = {100}, []
        with Patch.object(Bridge.BridgeController, "ValidateMotionPath", Blocked):
            Assigned = Controller.AssignRouteReach(Collision.RoutePath(Longer))
        Self.assertEqual(sorted(Reach for Reach in Tried if Reach), [50] * 7 + [100] * Bridge.ROUTE_FULL_REACH_MISSES)
        Self.assertEqual({Index: Reach["shoulder_pan"] for Index, Reach in Assigned.Reach.items()}, dict.fromkeys(range(7), 50))

    def TestWideReachIsMonitoredBrakedForAndFitsTheNextStage(Self):
        """The half reach (66 of the lift's 132-step leg) and the full one (all 132): either is the room the lift
        brakes for, exactly what the monitor accepts past waypoint 0, and inside stage 1 when that starts."""
        for Wide in (66, 132):
            Controller, Bus = MakeController()
            Controller.SetMotionSpeed(100)
            Points = Self.StagedPanAndLift(Controller)
            Allowance, Plain, Guard = Collision.Model["JointTrackingAllowanceRaw"], Collision.WaypointReachRaw, Bridge.ROUTE_BRAKE_GUARD_RAW
            Path = Collision.RoutePath(Points, Reach={0: {**dict.fromkeys(Bridge.MOTOR_NAMES, Plain), "shoulder_lift": Wide}})
            Past = lambda Steps: Controller.RawAlongTrack("shoulder_lift", Points[0]["shoulder_lift"], Points[2]["shoulder_lift"], Steps / 264)
            Trips = []
            with Controller.lock, ProbedPositions(Controller):
                Controller.StartMotionRoute(Path)
                Controller.StopMotion = lambda Reason="", Latch=False: Trips.append(Reason)
                # The lift brakes for its wide reach, the pan for the plain one.
                Self.assertEqual(Controller.RouteStopRoom(0, "shoulder_lift"), (Wide + Allowance - Guard, Bridge.ROUTE_BRAKE_OVERSHOOT))
                Self.assertEqual(Controller.RouteStopRoom(0, "shoulder_pan"), (Plain + Allowance - Guard, Bridge.ROUTE_BRAKE_OVERSHOOT))
                # The monitor accepts the lift that far past waypoint 0, and not a step further.
                Lift = Controller.servos["shoulder_lift"]
                for Steps, Trip in ((Wide + Allowance, False), (Wide + Allowance + 1, True)):
                    Lift.present_raw = Past(Steps)
                    Controller.CheckMotionRoute()
                    Self.assertEqual(bool(Trips), Trip, (Wide, Steps))
                    Trips.clear()
                # Where the lift may overshoot to on stage 0 lies inside stage 1 when it starts there.
                for Name, Servo in Controller.servos.items():
                    Servo.present_raw = Points[0][Name]
                Lift.present_raw = Past(Wide + Allowance)
                Self.assertTrue(Controller.RouteWaypointPassed())
                Controller.MotionRoute["Index"] = 1
                Controller.BeginRouteStage()
                Self.assertFalse(Trips, Wide)
                Self.assertIsNotNone(Controller.MotionRoute)

    def TestRunReachReachesThroughTheNextWaypointsReachAndNoFurther(Self):
        """Last first, a waypoint with the full reach tries the run reach: for each joint carrying on, the next leg's
        travel plus the next waypoint's own reach. So stage k accepts a joint no further than stage k+1 does when it
        begins, and the monitor accepts exactly that, stage by stage, every stage switch inside the next region."""
        Controller, Bus = MakeController()
        Controller.SetMotionSpeed(100)
        Start = {Name: Servo.present_raw for Name, Servo in Controller.servos.items()}
        Points = [{**Start, "shoulder_pan": Self.Along(Controller, "shoulder_pan", 38 * Step),
                   "shoulder_lift": Self.Along(Controller, "shoulder_lift", 132 * Step)} for Step in (1, 2, 3, 4)]
        Plain = Collision.WaypointReachRaw
        Self.assertEqual(Controller.RunWaypointReach(Start, Points[0], Points[1], {"shoulder_lift": 132, "shoulder_pan": 38}),
                         {**dict.fromkeys(Bridge.MOTOR_NAMES, Plain), "shoulder_lift": 264, "shoulder_pan": 76})
        Turned = {**Points[1], "shoulder_lift": Start["shoulder_lift"]}
        Self.assertEqual(Controller.RunWaypointReach(Start, Points[0], Turned, {"shoulder_lift": 500})["shoulder_lift"], Plain)
        with Patch.object(Bridge.BridgeController, "ValidateMotionPath", lambda *Arguments, **Options: None):
            Path = Controller.AssignRouteReach(Collision.RoutePath(Points))
        Self.assertEqual([Path.Reach[Index]["shoulder_lift"] for Index in range(3)], [396, 264, 132])
        Self.assertEqual([Path.Reach[Index]["shoulder_pan"] for Index in range(3)], [114, 76, 38])
        Self.assertEqual(Path.Reach[0]["wrist_flex"], Plain)
        # Where a run reach does not certify, the waypoint keeps the full one and those before reach through that.
        def Validate(Check, Targets, Calibration=False, Relief=None, Reach=({}, 0), Budget=256):
            if Targets == Points[1] and isinstance(Reach[1], dict) and Reach[1].get("shoulder_lift", 0) > 132:
                raise ValueError("run reach blocked")
        with Patch.object(Bridge.BridgeController, "ValidateMotionPath", Validate):
            Path = Controller.AssignRouteReach(Collision.RoutePath(Points))
        Self.assertEqual([Path.Reach[Index]["shoulder_lift"] for Index in range(3)], [264, 132, 132])
        # The monitor: stage 0 accepts the lift its run reach and the allowance past waypoint 0, and not a step more;
        # from there, stage 1 accepts it when it begins, and stage 2 from as far as stage 1 accepted it.
        with Patch.object(Bridge.BridgeController, "ValidateMotionPath", lambda *Arguments, **Options: None):
            Path = Controller.AssignRouteReach(Collision.RoutePath(Points))
        Allowance = Collision.Model["JointTrackingAllowanceRaw"]
        Lift = Controller.servos["shoulder_lift"]
        Track = lambda Raw: Controller._slider_track_pos(Lift, Raw)
        Way = 1 if Track(Points[1]["shoulder_lift"]) > Track(Points[0]["shoulder_lift"]) else -1

        def Past(Index, Steps):
            Position = round(Track(Points[Index]["shoulder_lift"]) + Way * Steps)
            return (Lift.range_min - Position if Lift.arc_inverted else Lift.range_min + Position) % Bridge.RESOLUTION
        Trips = []
        with Controller.lock, ProbedPositions(Controller):
            Controller.StartMotionRoute(Path)
            Controller.StopMotion = lambda Reason="", Latch=False: Trips.append(Reason)
            Self.assertEqual(Controller.RouteStopRoom(0, "shoulder_lift")[0], 396 + Allowance - Bridge.ROUTE_BRAKE_GUARD_RAW)
            for Steps, Trip in ((396 + Allowance, False), (396 + Allowance + 1, True)):
                Lift.present_raw = Past(0, Steps)
                Controller.CheckMotionRoute()
                Self.assertEqual(bool(Trips), Trip, Steps)
                Trips.clear()
            for Index in (1, 2):
                for Name, Servo in Controller.servos.items():
                    Servo.present_raw = Points[Index - 1][Name]
                Lift.present_raw = Past(Index - 1, Path.Reach[Index - 1]["shoulder_lift"] + Allowance)
                Self.assertTrue(Controller.RouteWaypointPassed())
                Controller.MotionRoute["Index"] = Index
                Controller.BeginRouteStage()
                Self.assertFalse(Trips, Index)
                Self.assertIsNotNone(Controller.MotionRoute)

    def TestReducedReachBeforeTightAndCarriedIntoTheNextStage(Self):
        """A waypoint whose plain reach does not certify tries ROUTE_REDUCED_REACH_RAW before becoming tight; the
        joints settling from it bring that much to the next stage's start, are monitored with it, and the waypoint
        is approached allowing a lurch, as a tight one is, but flown past. (Without the wider reaches, which would
        give waypoint 1 more: TestWideReachIsAssignedWhereItCertifiesAndOnlyAtHighSpeed.)"""
        Self.enterContext(Patch.object(Bridge, "ROUTE_WIDE_REACH_MINIMUM_PERCENT", 101))
        Controller, Bus = MakeController()
        Points = Self.StagedPanAndLift(Controller)
        Reduced, Allowance = Bridge.ROUTE_REDUCED_REACH_RAW, Collision.Model["JointTrackingAllowanceRaw"]
        Seen = []

        def Validate(Check, Targets, Calibration=False, Relief=None, Reach=({}, 0), Budget=256):
            Index = next(Index for Index, Point in enumerate(Points) if Point == Targets)
            Goal = max(Reach[1].values(), default=0) if isinstance(Reach[1], dict) else Reach[1]
            Seen.append((Index, max(Reach[0].values(), default=0), Goal))
            if Index == 0 and Goal > Reduced:
                raise ValueError("only a small reach fits")
        with Patch.object(Bridge.BridgeController, "ValidateMotionPath", Validate):
            Assigned = Controller.AssignRouteReach(Collision.RoutePath(Points))
        Self.assertEqual((Assigned.Tight, Assigned.Arrive), (set(), set()))
        Self.assertEqual(Assigned.Reach, {0: dict.fromkeys(Bridge.MOTOR_NAMES, Reduced)})
        Self.assertIn((1, Reduced, Collision.WaypointReachRaw), Seen)  # Stage 1 started with the reduced reach.
        Trips = []
        with Controller.lock:
            Controller.StartMotionRoute(Assigned)
            Controller.StopMotion = lambda Reason="", Latch=False: Trips.append(Reason)
            Self.assertEqual(Controller.RouteStopRoom(0, "shoulder_lift"),
                             (Reduced + Allowance - Bridge.ROUTE_BRAKE_GUARD_RAW, Bridge.ROUTE_TIGHT_BRAKE_OVERSHOOT))
            for Name, Servo in Controller.servos.items():
                Servo.present_raw = Points[0][Name]
            Controller.MotionRoute["Index"] = 1
            Controller.BeginRouteStage()
            Self.assertEqual(Controller.MotionRoute["Displaced"], {"shoulder_pan": Reduced, "shoulder_lift": Reduced})
            Lift = Controller.servos["shoulder_lift"]
            Track = lambda Raw: Controller._slider_track_pos(Lift, Raw)
            Ahead = 1 if Track(Points[1]["shoulder_lift"]) > Track(Points[0]["shoulder_lift"]) else -1

            def Behind(Steps):
                Position = round(Track(Points[0]["shoulder_lift"]) - Ahead * Steps)
                return (Lift.range_min - Position if Lift.arc_inverted else Lift.range_min + Position) % Bridge.RESOLUTION
            for Steps, Trip in ((Reduced + Allowance, False), (Reduced + Allowance + 1, True)):
                Lift.present_raw = Behind(Steps)
                Controller.CheckMotionRoute()
                Self.assertEqual(bool(Trips), Trip, Steps)
                Trips.clear()

    def TestDescentToTheCanFliesReducedReachInsideItsCertificates(Self):
        """The 2026-10-03 14:50:27 descent to the can beside the basket rim: three of its waypoints were tight, one is
        now; every position the monitor accepts lies inside a certified box, and it is flown without a trip."""
        Controller, Bus = Self.PlaceRaw(100, AboveCanRaw)
        Target = Self.DisplayTarget(Controller, DescentDisplay, DescentPitch)
        MonitorInsideCertificates(Self, Controller, lambda: Controller.send_ik(Target=Target))
        Self.assertLessEqual(len(Controller.MotionRoute["Tight"]), 1)
        Self.assertTrue(any(min(Reach.values()) == Bridge.ROUTE_REDUCED_REACH_RAW for Reach in Controller.MotionRoute["Reach"].values()))
        Controller, Bus = Self.PlaceRaw(100, AboveCanRaw)
        Ok, Message = Controller.send_ik(Target=Target)
        Self.assertTrue(Ok, Message)
        with Patch.dict(JointCaps, SpecCaps):
            Execute(Self, Controller, Bus)
        Tip = Cad.Positions(Controller.arm_geometry, Controller._current_ik_angles())[-1]
        Self.assertLess(Math.dist(tuple(Tip.values()), tuple(Target[Axis] for Axis in ("x", "y", "z"))), .8)

    def TestHoverFromHomeAtFullSpeedUsesWideReachInsideItsCertificates(Self):
        """At 100% the home-to-hover route gets the wider reach at some waypoints, and every position the route monitor
        accepts on every stage lies inside a box certified for that stage."""
        Controller, Bus = Self.PlaceRaw(100, HomeOpenRaw)
        MonitorInsideCertificates(Self, Controller,
            lambda: Controller.send_ik(Target=Self.DisplayTarget(Controller, HoverDisplay, HoverPitch)))
        Self.assertTrue(Controller.MotionRoute["Reach"])
        # Some waypoints took the full reach (the whole 130-step lift leg after them), certified by the second pass.
        Self.assertTrue(any(Reach.get("shoulder_lift", 0) >= 128 for Reach in Controller.MotionRoute["Reach"].values()),
                        Controller.MotionRoute["Reach"])

    def TestLiftOffTheCanFliesItsArriveWaypointsInsideTheirCertificates(Self):
        """The 2026-10-03 14:52 lift off the can, beside the basket rim: at most one tight waypoint (it had four), every
        position the monitor accepts on every stage inside a box certified for that stage, and flown without a trip.
        Its arrive waypoints are the v7 contact model's (V7ContactAllowance); under v8 (CAD-exact contact) the
        stages certify with their reach and the route needs none."""
        Self.enterContext(StockGripperGeometry.Active())  # recorded with the stock gripper: replayed on its geometry
        Self.enterContext(RecordedAlignment.Active(4))  # and with CAD alignment v4 (RecordedAlignment.py)
        with V7ContactAllowance():
            Self.LiftOffTheCan(True)
        Self.LiftOffTheCan(False)

    def LiftOffTheCan(Self, Arrives):
        Controller, Bus = Self.PlaceRaw(100, AtCanRaw)
        Target = Self.DisplayTarget(Controller, LiftDisplay, LiftPitch)
        MonitorInsideCertificates(Self, Controller, lambda: Controller.send_ik(Target=Target))
        Controller, Bus = Self.PlaceRaw(100, AtCanRaw)
        Ok, Message = Controller.send_ik(Target=Target)
        Self.assertTrue(Ok, Message)
        Route = Controller.MotionRoute
        Self.assertLessEqual(len(Route["Tight"]), 1)
        Self.assertEqual(bool(Route["Arrive"]), Arrives)
        with Patch.dict(JointCaps, SpecCaps):
            Execute(Self, Controller, Bus)
        Tip = Cad.Positions(Controller.arm_geometry, Controller._current_ik_angles())[-1]
        Self.assertLess(Math.dist(tuple(Tip.values()), tuple(Target[Axis] for Axis in ("x", "y", "z"))), .8)

    def TestJointsMoveTogetherThroughEveryWaypoint(Self):
        """The 2026-10-03 home-to-hover route: no moving joint stands at a waypoint waiting for the others, and the tip
        flies the planned line.

        Each joint used to brake toward its own waypoint on its own, so the pan and the wrist (small travel per
        stage) got there early and stood still until the lift arrived, and at every stage start the leash then held
        the lift back for the pan finishing the last waypoint. On the servo model the tip flew 1.6 times the
        straight distance on a route planned at 1.08.
        """
        Tip = lambda Angles: Np.array(list(Cad.Positions(Controller.arm_geometry, Angles)[-1].values()))
        for Percent in (18, 100):
            with Self.subTest(Percent=Percent), Patch.dict(JointCaps, SpecCaps):
                Controller, Bus = Self.SendHoverFromHome(Percent)
                Route = Controller.MotionRoute
                Self.assertGreater(len(Route["Path"]), 5)
                Points = [Route["Start"], *Route["Path"]]
                Angles = [{Name: Controller._ik_angle_from_raw(Controller.servos[Name], Point[Name]) for Name in Bridge.MOTOR_NAMES}
                          for Point in Points]
                Planned = sum(float(Np.linalg.norm(Tip({Name: A[Name] + (B[Name] - A[Name]) * (Step + 1) / 16 for Name in A})
                                                   - Tip({Name: A[Name] + (B[Name] - A[Name]) * Step / 16 for Name in A})))
                              for A, B in zip(Angles, Angles[1:]) for Step in range(16))
                Ceilings = Controller.MotionSpeedCeilings(Percent)
                Track = lambda Name, Raw: Controller._slider_track_pos(Controller.servos[Name], Raw)
                Flown, Waiting, Frames = [Tip(Controller._current_ik_angles())], [], [0]

                def Watch(_):
                    Flown.append(Tip(Controller._current_ik_angles()))
                    for Name, Servo in Controller.servos.items():
                        Self.assertLessEqual(abs(Servo.command_speed), Ceilings[Name])
                    Route = Controller.MotionRoute
                    if Route is None or Controller.RouteStageSettles():
                        return
                    Frames[0] += 1
                    Point, Origin = Route["Path"][Route["Index"]], Route["Start"]
                    Spans = {Name: Track(Name, Point[Name]) - Track(Name, Origin[Name]) for Name in Bridge.MOTOR_NAMES}
                    Left = {Name: Track(Name, Point[Name]) - Track(Name, Controller.servos[Name].present_raw) for Name in Spans}
                    Moving = [Name for Name, Span in Spans.items() if abs(Span) >= Bridge.ROUTE_LEASH_MINIMUM_SPAN_RAW]
                    if any(abs(Left[Name]) > Bridge.ROUTE_FLY_BY_TOLERANCE_RAW for Name in Moving):
                        Waiting.extend(Name for Name in Moving
                                       if Left[Name] * Spans[Name] > 0 and Controller.servos[Name].command_speed == 0)

                Execute(Self, Controller, Bus, Each=Watch)
                Self.assertLess(len(Waiting), 0.05 * Frames[0],
                                f"{len(Waiting)} joint-frames of {Frames[0]} stood waiting at a waypoint: {sorted(set(Waiting))}")
                Length = sum(float(Np.linalg.norm(B - A)) for A, B in zip(Flown, Flown[1:]))
                Self.assertLess(Length, 1.05 * Planned, (Length, Planned))

    @staticmethod
    def Along(Controller, Name, Steps):
        """The raw position Steps along a joint's track from where it is, toward the middle of its range."""
        Servo = Controller.servos[Name]
        Position = Controller._slider_track_pos(Servo, Servo.present_raw)
        Track = round(Position + (1 if Position < Controller._arc_span(Servo) / 2 else -1) * Steps)
        return (Servo.range_min - Track if Servo.arc_inverted else Servo.range_min + Track) % Bridge.RESOLUTION

    def StagedPanAndLift(Self, Controller):
        """Three stages of the pan and the lift each moving one way along its track (toward the middle of its
        range), the lift 132 steps a stage and the pan 38."""
        Start = {Name: Servo.present_raw for Name, Servo in Controller.servos.items()}
        return [{**Start, "shoulder_pan": Self.Along(Controller, "shoulder_pan", 38 * Step),
                 "shoulder_lift": Self.Along(Controller, "shoulder_lift", 132 * Step)} for Step in (1, 2, 3)]

    def TestMovingJointsAreTimedToArriveTogether(Self):
        """At 100% the braking bound, not the ceiling, sets the lead joint's speed; the others follow it, not their own."""
        Controller, Bus = MakeController()
        Controller.SetMotionSpeed(100)
        Points = Self.StagedPanAndLift(Controller)
        with Controller.lock:
            Controller.StartMotionRoute(Collision.RoutePath(Points))
            Speeds = Controller.RouteSpeeds()
            Room = Collision.WaypointReachRaw + Collision.Model["JointTrackingAllowanceRaw"] - Bridge.ROUTE_BRAKE_GUARD_RAW
            Lift, Pan = abs(Speeds["shoulder_lift"]), abs(Speeds["shoulder_pan"])
            # The lift leads at the speed it can still stop from inside its checked reach, from ROUTE_RUN_AHEAD_RAW short of
            # the waypoint.
            Ahead = abs(Controller._slider_track_pos(Controller.servos["shoulder_lift"], Points[0]["shoulder_lift"])
                        - Controller._slider_track_present(Controller.servos["shoulder_lift"])[0])
            Steady = Controller.RouteBrakingSpeed(min(Ahead, Bridge.ROUTE_RUN_AHEAD_RAW) + Room)
            Self.assertLessEqual(Lift, Steady)
            Self.assertGreater(Lift, Steady - 2)
            # The pan is timed to the lift (it used to run at its own braking bound, 0.57 of the lift's speed).
            Self.assertAlmostEqual(Pan / Lift, 38 / 132, delta=0.03)
        Self.assertEqual(Controller.state_snapshot()["route_executor_version"], "synchronized-v6")
        Self.assertEqual(Bridge.health()["route_executor_version"], "synchronized-v6")

    def TestStageStartDoesNotHoldBackTheLeadForAJointFinishingTheLastWaypoint(Self):
        """A stage starts once every joint is within the fly-by tolerance of the waypoint. The pan, 17 steps short of
        it with only 38 steps to go per stage, measured -0.45 of the new stage, and the leash stopped the lift there."""
        Controller, Bus = MakeController()
        Controller.SetMotionSpeed(100)
        Points = Self.StagedPanAndLift(Controller)
        with Controller.lock:
            Controller.StartMotionRoute(Collision.RoutePath(Points))
            Route = Controller.MotionRoute
            Start = dict(Route["Start"])
            for Name, Servo in Controller.servos.items():
                Servo.present_raw = Points[0][Name]
            Controller.servos["shoulder_pan"].present_raw = Controller.RawAlongTrack("shoulder_pan", Start["shoulder_pan"],
                                                                                     Points[0]["shoulder_pan"], 1 - 17 / 38)
            Route["Index"] = 1
            Controller.BeginRouteStage()
            Self.assertIsNotNone(Controller.MotionRoute)
            Speeds = Controller.RouteSpeeds()
            Self.assertGreater(abs(Speeds.get("shoulder_lift", 0)), 100)
            Self.assertGreater(abs(Speeds.get("shoulder_pan", 0)), 0)

    def TestJointCarryingOnKeepsPaceThroughTheFlyByTolerance(Self):
        """A joint that keeps going the same way after the waypoint does not stop inside the fly-by tolerance while
        the lead joint is still on its way. On a straight run it does not stop at the waypoint either: only at the edge of
        its checked room beyond it. One that turns back at the waypoint stops there and waits."""
        Controller, Bus = MakeController()
        Controller.SetMotionSpeed(100)
        Points = Self.StagedPanAndLift(Controller)
        Start = {Name: Servo.present_raw for Name, Servo in Controller.servos.items()}
        Short = lambda Name, Steps: Controller.RawAlongTrack(Name, Start[Name], Points[0][Name], 1 - Steps / abs(
            Controller._slider_track_pos(Controller.servos[Name], Points[0][Name]) - Controller._slider_track_pos(Controller.servos[Name], Start[Name])))
        with Controller.lock:
            Controller.StartMotionRoute(Collision.RoutePath(Points))
            Controller.servos["shoulder_pan"].present_raw = Short("shoulder_pan", 20)
            Controller.servos["shoulder_lift"].present_raw = Short("shoulder_lift", 80)
            Speeds = Controller.RouteSpeeds()
            Self.assertGreater(abs(Speeds.get("shoulder_pan", 0)), 0)
            Self.assertAlmostEqual(abs(Speeds["shoulder_pan"]) / abs(Speeds["shoulder_lift"]), 38 / 132, delta=0.08)
            Controller.servos["shoulder_pan"].present_raw = Points[0]["shoulder_pan"]
            Controller.servos["shoulder_lift"].present_raw = Short("shoulder_lift", 10)
            Self.assertGreater(abs(Controller.RouteSpeeds().get("shoulder_pan", 0)), 0, "on its waypoint, carrying on")
            # Past the waypoint it slows as its room runs out, and stops at the edge.
            Pan, Room = Controller.servos["shoulder_pan"], Controller.RouteStopRoom(0, "shoulder_pan")[0]
            Way = Controller._slider_track_pos(Pan, Points[1]["shoulder_pan"]) - Controller._slider_track_pos(Pan, Points[0]["shoulder_pan"])
            Past = lambda Steps: Controller.RawAlongTrack("shoulder_pan", Points[0]["shoulder_pan"], Points[1]["shoulder_pan"], Steps / abs(Way))
            Pan.present_raw = Past(Room / 2)
            Self.assertLessEqual(abs(Controller.RouteSpeeds()["shoulder_pan"]), Controller.RouteBrakingSpeed(Room / 2) + 1)
            Pan.present_raw = Past(Room)
            Self.assertNotIn("shoulder_pan", Controller.RouteSpeeds())
        # The pan and the lift turning back at the waypoint: exactly on it, they have nothing to time against, and stop.
        Controller, Bus = MakeController()
        Controller.SetMotionSpeed(100)
        Start = {Name: Servo.present_raw for Name, Servo in Controller.servos.items()}
        Points = Self.StagedPanAndLift(Controller)[:1]
        Points.append({**Points[0], "shoulder_pan": Start["shoulder_pan"], "shoulder_lift": Start["shoulder_lift"]})
        with Controller.lock:
            Controller.StartMotionRoute(Collision.RoutePath(Points))
            Controller.servos["shoulder_pan"].present_raw = Points[0]["shoulder_pan"]
            Controller.servos["shoulder_lift"].present_raw = Points[0]["shoulder_lift"]
            Self.assertEqual(Controller.RouteSpeeds(), {})

    def RecordedStraightMove(Self, Reach=None):
        """The route of 2026-11-03 01:27 UTC: one straight line in joint space, chopped into eight legs. Reach: its
        waypoints' reach (default: the half reach on every waypoint before the end)."""
        Controller, Bus = MakeController()
        Controller.SetMotionSpeed(100)
        Start = [3375, 621, 1065, 1046, 1598, 705]
        Legs = [[3388, 428, 1268, 1022, 1597, 705], [3401, 235, 1470, 998, 1596, 705], [3414, 42, 1673, 974, 1595, 705],
                [3427, 3945, 1875, 951, 1594, 705], [3439, 3752, 2078, 927, 1593, 705], [3452, 3559, 2281, 903, 1592, 705],
                [3465, 3366, 2483, 879, 1591, 705], [3478, 3173, 2686, 855, 1590, 705]]
        Named = lambda Row: dict(zip(Bridge.MOTOR_NAMES, Row))
        for Name, Raw in Named(Start).items():
            Bus.position[Name] = Raw
        Controller.refresh()
        Wide = {"shoulder_pan": 32, "shoulder_lift": 96, "elbow_flex": 101, "wrist_flex": 32, "wrist_roll": 32, "gripper": 32}
        with Controller.lock:
            Controller.StartMotionRoute(Collision.RoutePath([Named(Row) for Row in Legs], Reach=Reach or dict.fromkeys(range(7), Wide)))
        return Controller, Bus

    def TestAJointOutOfRoomOrWithAShortLegDoesNotCarryOnOrStopTheOthers(Self):
        """2026-11-03 on the arm: a pan with legs of 11-13 steps lurched past its reach, and once one joint had no room left
        every joint was timed to it, stood still, and the stall protection tripped after 3 s."""
        Controller, Bus = MakeController()
        Controller.SetMotionSpeed(100)
        Start = {Name: Servo.present_raw for Name, Servo in Controller.servos.items()}
        Pan, Lift = Controller.servos["shoulder_pan"], Controller.servos["shoulder_lift"]
        Toward = {"shoulder_pan": Pan.range_max, "shoulder_lift": Lift.range_min}
        Starts = dict(Start)
        Track = lambda Servo, Steps: Controller.RawAlongTrack(Servo.name, Starts[Servo.name], Toward[Servo.name], Steps / abs(
            Controller._slider_track_pos(Servo, Toward[Servo.name]) - Controller._slider_track_pos(Servo, Starts[Servo.name])))
        Short = [Track(Pan, 13 * Leg) for Leg in (1, 2, 3)]
        Long = [Track(Lift, 200 * Leg) for Leg in (1, 2, 3)]
        Points = [{**Start, "shoulder_pan": S, "shoulder_lift": L} for S, L in zip(Short, Long)]
        with Controller.lock:
            Controller.StartMotionRoute(Collision.RoutePath(Points))
            Self.assertEqual(Controller.RouteRunEnd(), 2, "one straight run")
            Pan.present_raw = Track(Pan, 40)  # past its waypoint: a short leg waits there
            Speeds = Controller.RouteSpeeds()
            Self.assertNotIn("shoulder_pan", Speeds)
            Self.assertGreater(abs(Speeds["shoulder_lift"]), 100)
        Controller, Bus = MakeController()
        Controller.SetMotionSpeed(100)
        Start = {Name: Servo.present_raw for Name, Servo in Controller.servos.items()}
        Pan, Lift = Controller.servos["shoulder_pan"], Controller.servos["shoulder_lift"]
        Points = [{**Start, "shoulder_pan": Track(Pan, 100 * Leg), "shoulder_lift": Track(Lift, 200 * Leg)} for Leg in (1, 2, 3)]
        with Controller.lock:
            Controller.StartMotionRoute(Collision.RoutePath(Points))
            Room = Controller.RouteStopRoom(0, "shoulder_pan")[0]
            Pan.present_raw = Track(Pan, 100 + Room + 5)  # beyond its checked room: it waits, the lift goes on
            Speeds = Controller.RouteSpeeds()
            Self.assertNotIn("shoulder_pan", Speeds)
            Self.assertGreater(abs(Speeds["shoulder_lift"]), 100)

    def TestAStraightRunIsFlownAtASteadySpeed(Self):
        """2026-11-03: the lift and the elbow took turns at zero twice a second on a straight move, measured speed 0 to
        900 steps/s. On a servo with the real 0.18 s of latency neither stops, and the commands never fall below half
        their peak. (Since 2026-11-10 the bound at each waypoint grows all the way back along the leg, not only to 120
        short of it: the commands saw between about 300 and 510, mean 416 for the lift, where the cap held them under 432.)"""
        Controller, Bus = Self.RecordedStraightMove()
        Commands = {"shoulder_lift": [], "elbow_flex": []}
        Each = lambda _: [Commands[Name].append(Controller.servos[Name].command_speed) for Name in Commands]
        with Patch.dict(JointCaps, SpecCaps):
            Execute(Self, Controller, Bus, Each=Each, Model=LaggingServoModel(Bus))
        for Name, Speeds in Commands.items():
            Middle = [abs(Speed) for Speed in Speeds[len(Speeds) // 6:len(Speeds) * 3 // 4]]
            Self.assertEqual(Middle.count(0), 0, Name)
            Self.assertGreater(min(Middle), max(Middle) / 2, Name)
            Self.assertGreater(Np.mean(Middle), 400, Name)

    def TestAJointThatStopsHoldsTheOthersInsideTheirCheckedRoom(Self):
        """Flying past waypoints must not outrun the checked region: with the lift stuck for 2 s partway along, every other
        joint stops inside its stage's room, so the monitor never trips, and the route then finishes. With the full
        reach on the first legs and the half after (MixedReach), the stuck lift is caught on either, at any time."""
        for Reach in (None, Self.MixedReach(), "run"):
            for Stick in (15, 30, 45, 60, 75):
                Controller, Bus = Self.RecordedStraightMove(None if Reach == "run" else Reach)
                if Reach == "run":
                    Self.GiveRunReach(Controller)
                Model, Frames, Stopped = LaggingServoModel(Bus), [0], []

                def Each(_):
                    Frames[0] += 1
                    Model.Stuck = {"shoulder_lift"} if Stick <= Frames[0] < Stick + 60 else set()
                    if Frames[0] == Stick + 59:
                        Stopped.append(Controller.servos["elbow_flex"].command_speed)
                with Patch.dict(JointCaps, SpecCaps), Self.subTest(Reach=bool(Reach), Stick=Stick):
                    Execute(Self, Controller, Bus, Each=Each, Model=Model)
                    Self.assertEqual(Stopped, [0], "the elbow waits for the lift")

    @staticmethod
    def GiveRunReach(Controller):
        """The running route's waypoints the run reach, last first from the full reach before the end: the most room
        AssignRunReach can give a straight run (the lift's reach at waypoint 0 runs to the route end)."""
        Route = Controller.MotionRoute
        Path, Last = Route["Path"], len(Route["Path"]) - 1
        Path = Collision.RoutePath(Path, Route["Tight"], Route["Arrive"], Route["Reach"])
        Before = lambda Index: Path[Index - 1] if Index else Route["Start"]
        Reach = {Last - 1: Controller.FullWaypointReach(Before(Last - 1), Path[Last - 1], Path[Last])}
        for Index in range(Last - 2, -1, -1):
            Reach[Index] = Controller.RunWaypointReach(Before(Index), Path[Index], Path[Index + 1], Reach[Index + 1])
        Route["Reach"] = Reach
        return Reach

    @staticmethod
    def MixedReach():
        """RecordedStraightMove's reach with the full reach (the whole next leg) on its first three waypoints."""
        Full = {"shoulder_pan": 32, "shoulder_lift": 193, "elbow_flex": 202, "wrist_flex": 32, "wrist_roll": 32, "gripper": 32}
        Wide = {"shoulder_pan": 32, "shoulder_lift": 96, "elbow_flex": 101, "wrist_flex": 32, "wrist_roll": 32, "gripper": 32}
        return {Index: Full if Index < 3 else Wide for Index in range(7)}

    def TestAWaypointWithMoreRoomIsFlownFasterThoughOneFurtherOnHasLess(Self):
        """On a straight run the lead joint's bound at its current waypoint stops growing ROUTE_RUN_AHEAD_RAW short of it,
        and each waypoint further on bounds it by the run's legs to it beyond that. So a stage whose waypoint has the full
        reach is flown at the braking speed for that room, where the run's lowest room (the half reach on its later
        waypoints) used to cap every stage; and never faster than it could stop from inside any waypoint's room, at
        its true distance."""
        Controller, Bus = Self.RecordedStraightMove(Self.MixedReach())
        with Controller.lock:
            Speeds = Controller.RouteSpeeds()
            Lift, Route = Controller.servos["shoulder_lift"], Controller.MotionRoute
            Track = lambda Raw: Controller._slider_track_pos(Lift, Raw)
            Present = Controller._slider_track_present(Lift)[0]
            Room, Overshoot = Controller.RouteStopRoom(0, "shoulder_lift")
            Self.assertEqual(Room, 193 + Collision.Model["JointTrackingAllowanceRaw"] - Bridge.ROUTE_BRAKE_GUARD_RAW)
            Ahead = abs(Track(Route["Path"][0]["shoulder_lift"]) - Present)
            Steady = Controller.RouteBrakingSpeed(min(Ahead, Bridge.ROUTE_RUN_AHEAD_RAW) + Room, Overshoot)
            Self.assertLessEqual(abs(Speeds["shoulder_lift"]), Steady + 1)  # timed with the elbow, at most this
            Before = Controller.RouteBrakingSpeed(120 + Controller.RouteStopRoom(3, "shoulder_lift")[0])  # 2026-11-04's cap
            Self.assertGreater(abs(Speeds["shoulder_lift"]), Before + 50, "faster than the half reach further on allowed")
            for Index in range(len(Route["Path"]) - 1):
                Distance = abs(Track(Route["Path"][Index]["shoulder_lift"]) - Present)
                Self.assertLessEqual(abs(Speeds["shoulder_lift"]),
                                     Controller.RouteBrakingSpeed(Distance + Controller.RouteStopRoom(Index, "shoulder_lift")[0]) + 1, Index)

    def TestRouteEndAcceptsWhatTheStageBeforeLetAJointOvershoot(Self):
        """2026-10-04 23:50:01 (bridge_events.jsonl), the hover beside the pill bottle opening the jaws on the way:
        the stage into the last waypoint accepted the pan up to its 32-step reach plus the allowance past it, but
        the pan had only 17 steps left to the route end, and the last stage accepted 16 past that. The pan stood 36
        past the waypoint (19 past the end) when the last stage began, and the monitor coasted the arm over the
        desk. The end now takes, for each joint carrying on, the reach the last stage's travel does not cover,
        certified with it, and accepts there what the stage before did; braking at the end is unchanged.

        The reach this route gets depended on ROUTE_REACH_ASSIGN_SECONDS (1.2 s of wall clock): on a slower or busier
        PC it ran out, the wider reaches went untried and the route differed (it passed 1 run in 5, audit L5; KeyError
        11 below). setUpModule gives the reach pass all the time it needs."""
        Self.enterContext(StockGripperGeometry.Active())  # recorded with the stock gripper: replayed on its geometry
        Self.enterContext(RecordedAlignment.Active(4))  # and with CAD alignment v4 (RecordedAlignment.py)
        Self.assertEqual(Bridge.ROUTE_REACH_ASSIGN_SECONDS, 60.0)
        Controller, Bus = Self.PlaceRaw(100, Home2348Raw)
        Target = Self.DisplayTarget(Controller, Hover2349Display, Hover2349Pitch)
        MonitorInsideCertificates(Self, Controller, lambda: Controller.send_ik(Target=Target, GripperRaw=Open2349))
        Controller, Bus = Self.PlaceRaw(100, Home2348Raw)
        Ok, Message = Controller.send_ik(Target=Target, GripperRaw=Open2349)
        Self.assertTrue(Ok, Message)
        Route = Controller.MotionRoute
        Path, Last = Route["Path"], len(Route["Path"]) - 1
        # The logged last stage: pan 3037 -> 3020, lift 790 -> 856 (791 logged), elbow and wrist on.
        Self.assertEqual((Path[Last - 1]["shoulder_pan"], Path[Last]["shoulder_pan"]), (3037, 3020))
        Self.assertEqual(Route["Reach"][Last - 1]["shoulder_pan"], Collision.WaypointReachRaw)
        Self.assertEqual(Route["Reach"][Last], {"shoulder_pan": 32 - 17, "wrist_flex": 32 - 20})
        Self.assertEqual(Controller.RouteStopRoom(Last, "shoulder_pan"),
                         (Collision.Model["JointTrackingAllowanceRaw"] - Bridge.ROUTE_BRAKE_GUARD_RAW, Bridge.ROUTE_BRAKE_OVERSHOOT))
        Trips = []
        Controller.StopMotion = lambda Reason="", Latch=False: Trips.append(Reason)
        Pan = Controller.servos["shoulder_pan"]

        def Switch(Reach, PanRaw):
            Route["Reach"] = Reach
            Route["Index"], Route["Start"], Route["Displaced"] = Last - 1, dict(Path[Last - 2]), {}
            for Name, Servo in Controller.servos.items():
                Servo.present_raw = {**Fault2350Raw, "shoulder_pan": PanRaw}[Name]
            Controller.MotionRoute = Route
            with Controller.lock:
                Controller.CheckMotionRoute()
                Self.assertFalse(Trips, "the stage before accepts it")
                Route["Index"] = Last
                Controller.BeginRouteStage()
            Found = list(Trips)
            Trips.clear()
            return Found
        Reach = dict(Route["Reach"])
        Self.assertEqual(Switch(Reach, Fault2350Raw["shoulder_pan"]), [])
        # As far past the end as the stage before accepted it (its reach and the allowance), and no further.
        Furthest = Path[Last - 1]["shoulder_pan"] - Collision.WaypointReachRaw - Collision.Model["JointTrackingAllowanceRaw"]
        Self.assertEqual(Switch(Reach, Furthest), [])
        Pan.present_raw = Furthest - 1
        with Controller.lock:
            Controller.CheckMotionRoute()
        Self.assertTrue(Trips)
        Trips.clear()
        # Without the end reach (the rule before), the logged pose leaves the checked route at the switch.
        Old = {Index: Value for Index, Value in Reach.items() if Index != Last}
        Self.assertEqual(Switch(Old, Fault2350Raw["shoulder_pan"]), ["shoulder_pan left the checked basket route"])

    def SprungBack(Self, Spring, Windup, Breakaway=True, Percent=100):
        """2026-11-08 03:27:22Z (route_timing.jsonl, SprungStartRaw), flown on simulated time with the lift springing
        back Spring raw at the route end and sticking until Windup. Returns the
        model, the route's frames and its fault, the lift's error each frame (raw, positive short of the target), on
        the route and for a second after it ended, its commands while it was stuck, and the route end's tracking
        allowance, the edge of what the monitor accepts past the target."""
        Controller, Bus = Self.PlaceRaw(Percent, SprungStartRaw)
        Ok, Message = Controller.SendJointMotion(SprungGoalRaw, "Test")
        Self.assertTrue(Ok, Message)
        Lift = Controller.servos["shoulder_lift"]
        Target = Controller._slider_track_pos(Lift, SprungGoalRaw["shoulder_lift"])
        Way = 1 if Target > Controller._slider_track_pos(Lift, SprungStartRaw["shoulder_lift"]) else -1
        Model = SpringBackServoModel(Bus, Spring=Spring, Windup=Windup)
        Errors, Commands = [], []

        def Each(_):
            Errors.append(Way * (Target - Controller._slider_track_pos(Lift, Lift.present_raw)))
            Commands.append((Model.Phase, abs(Lift.command_speed)))
        Clock = SimulatedClock()
        with Patch.object(Bridge.time, "monotonic", Clock), Patch.object(Bridge, "ROUTE_BREAKAWAY_S", 0.3 if Breakaway else Math.inf):
            Frames, Fault = ExecuteTimed(Controller, Bus, Model, Clock, Each=Each, After=30)
        Stuck = [Speed for Phase, Speed in Commands if Phase == "stuck" and Speed]
        return Model, Frames, Fault, Errors, Stuck, Collision.Model["JointTrackingAllowanceRaw"]

    def HoverJitter(Self, Springs=JitterSprings, HoldS=0.0, Each=None, Late=None):
        """JitterStartRaw to JitterGoalRaw at the default speed, flown on simulated time with Springs ({joint: (Spring,
        Windup)}) springing back every time the bridge stops them within the tolerance (SpringBackServoModel, Repeat), or
        on LaggingServoModel alone when Springs is empty (Late: as SpringBackServoModel's, JitterLate by default). HoldS:
        how long the arm holds once the route ended. Each(Controller, Bus, Frame) after every frame. Returns the
        controller, the bus, the model, the frame the route ended (None when it did not within 30 s), its fault, each
        joint's Operating_Mode writes as (frame, mode) (-1: as the route started), and the bridge events recorded."""
        Controller, Bus = Self.PlaceRaw(Bridge.DefaultMotionSpeedPercent, JitterStartRaw)
        Events = []
        Controller.EventSink = Events.append
        Seen = len(Bus.writes)
        Ok, Message = Controller.SendJointMotion(JitterGoalRaw, "Test")
        Self.assertTrue(Ok, Message)
        Model = SpringBackServoModel(Bus, Springs=Springs, Repeat=True,
                                     Late=JitterLate if Late is None else Late)
        Modes = {Name: [] for Name in Bridge.MOTOR_NAMES}

        def Record(Frame):
            nonlocal Seen
            for Register, Name, Value in Bus.writes[Seen:]:
                if Register == "Operating_Mode":
                    Modes[Name].append((Frame, Value))
            Seen = len(Bus.writes)
        Record(-1)

        def Watch(Frame):
            Record(Frame)
            if Each:
                Each(Controller, Bus, Frame)
        Clock = SimulatedClock()
        with Patch.object(Bridge.time, "monotonic", Clock):
            Frames, Fault = ExecuteTimed(Controller, Bus, Model, Clock, Frames=30 * 30 + round(HoldS * 30), Each=Watch,
                                         After=round(HoldS * 30))
        return Controller, Bus, Model, Frames, Fault, Modes, Events

    @staticmethod
    def Rearms(Modes, Name):
        """The frames a joint was switched to velocity mode after its first stop (a position-mode write)."""
        First = next(Frame for Frame, Mode in Modes[Name] if Mode == OperatingMode.POSITION.value)
        return [Frame for Frame, Mode in Modes[Name] if Mode == OperatingMode.VELOCITY.value and Frame > First]

    # The bounded re-arm chase (hold-settle-v2) as it runs without the hold integral and the gravity feedforward
    # (gravity-ff-v1, which keep a joint resting within the band from re-arming at all: TestGravityHold).
    @Patch.object(Bridge, "HoldIntegral", False)
    @Patch.object(Bridge, "GravityFeedforward", False)
    def TestAJointSpringingBackAtEveryStopSettlesInsteadOfBeingChasedForEver(Self):
        """2026-11-11 16:08-16:10 (JitterStartRaw): at a far, level-wrist hover the lift and the pan sprang back after every
        stop, the hold re-armed them, they lurched back to the edge of the tolerance and stopped, and round again: a
        17-step route took 11 s, and the hold went on chasing. Now each joint re-arms at most HOLD_SETTLE_REARMS times at
        its target, then stays in its position hold within HOLD_SETTLED_BAND_RAW, and the route counts it arrived."""
        # The chase without a bound (the rule before): the route does not end within 10 s.
        with Patch.object(Bridge, "HOLD_SETTLE_REARMS", 10 ** 6):
            Controller, Bus, Model, Frames, Fault, Modes, Events = Self.HoverJitter()
        Self.assertIn(Fault, (None, "did not finish"))
        Self.assertTrue(Frames is None or Frames * FrameSeconds > 10, Frames)
        Self.assertGreater(len(Self.Rearms(Modes, "shoulder_lift")), 5)
        Controller, Bus, Model, Frames, Fault, Modes, Events = Self.HoverJitter(HoldS=20.0)
        Self.assertIsNone(Fault)
        Self.assertLessEqual(Frames * FrameSeconds, 5.0)
        Self.assertGreaterEqual(min(Joint["Sprung"] for Joint in Model.Joints.values()), 2, "both sprang back again")
        for Name in ("shoulder_pan", "shoulder_lift"):
            Self.assertLessEqual(len(Self.Rearms(Modes, Name)), Bridge.HOLD_SETTLE_REARMS, (Name, Modes[Name]))
            Joint = Controller.servos[Name]
            Self.assertLessEqual(abs(Controller._slider_track_error(Joint)), Bridge.HOLD_SETTLED_BAND_RAW)
            Self.assertIsNone(Joint.command_raw)
        # Then 20 s of holding without a single mode switch.
        Self.assertEqual([(Name, Frame) for Name, Writes in Modes.items() for Frame, _ in Writes if Frame > Frames], [])
        # Each re-arm and each settle is a diagnostic record.
        Rearmed = [Event["joint"] for Event in Events if Event["kind"] == "hold_rearm"]
        Settled = [Event["joint"] for Event in Events if Event["kind"] == "hold_settled"]
        Self.assertEqual(sorted(Rearmed), sorted(["shoulder_pan", "shoulder_lift"] * Bridge.HOLD_SETTLE_REARMS))
        Self.assertEqual(sorted(Settled), ["shoulder_lift", "shoulder_pan"])
        Self.assertIsNone(Controller.LastBridgeEvent, "diagnostic only")
        # v2 since 2026-11-18: the gripper held open of its close settles too (TestAGripperHeldOpenOfItsClose...).
        Self.assertEqual(Controller.state_snapshot()["hold_settle_version"], "hold-settle-v2")
        Self.assertEqual(Bridge.health()["hold_settle_version"], "hold-settle-v2")

    # The bounded re-arm chase (hold-settle-v2) as it runs without the hold integral and the gravity feedforward
    # (gravity-ff-v1, which keep a joint resting within the band from re-arming at all: TestGravityHold).
    @Patch.object(Bridge, "HoldIntegral", False)
    @Patch.object(Bridge, "GravityFeedforward", False)
    def TestASettledJointDriftingPastTheBandIsReArmed(Self):
        """A settled joint stays in its position hold only within HOLD_SETTLED_BAND_RAW: pushed 40 steps off (beyond the
        band), the hold re-arms it as before, and it settles again."""
        Lift, Kick = "shoulder_lift", {}

        def Each(Controller, Bus, Frame):
            if Controller.MotionRoute is None and not Kick and Controller.servos[Lift].HoldSettled:
                Kick["Frame"] = Frame
                Bus.position[Lift] = JitterGoalRaw[Lift] + 40  # further back the way it sagged
                Kick["Error"] = abs(Controller._slider_track_pos(Controller.servos[Lift], JitterGoalRaw[Lift])
                                    - Controller._slider_track_pos(Controller.servos[Lift], Bus.position[Lift]))
        Controller, Bus, Model, Frames, Fault, Modes, Events = Self.HoverJitter(HoldS=10.0, Each=Each)
        Self.assertIsNone(Fault)
        Self.assertIn("Frame", Kick)
        Self.assertGreater(Kick["Error"], Bridge.HOLD_SETTLED_BAND_RAW)
        Again = [Frame for Frame, Mode in Modes[Lift] if Mode == OperatingMode.VELOCITY.value and Frame > Kick["Frame"]]
        Self.assertGreaterEqual(len(Again), 1, Modes[Lift])
        Self.assertTrue(any(Event["kind"] == "hold_rearm" and Event["joint"] == Lift and Event["details"]["error_raw"] > 32
                            for Event in Events))
        Self.assertLessEqual(abs(Controller._slider_track_error(Controller.servos[Lift])), Bridge.HOLD_SETTLED_BAND_RAW)
        Self.assertIsNone(Controller.servos[Lift].command_raw)

    def TestWithoutSpringBackTheBoundedChaseChangesNothing(Self):
        """A joint that stays where it is stopped never uses its re-arms: the same route, frame for frame and write for
        write, as the chase without a bound."""
        Runs = []
        for Limit in (Bridge.HOLD_SETTLE_REARMS, 10 ** 6):
            with Patch.object(Bridge, "HOLD_SETTLE_REARMS", Limit):
                Controller, Bus, Model, Frames, Fault, Modes, Events = Self.HoverJitter(Springs={}, HoldS=5.0)
            Self.assertIsNone(Fault)
            Runs.append((Frames, Modes, list(Bus.writes)))
        Self.assertEqual(Runs[0], Runs[1])
        Self.assertLessEqual(Runs[0][0] * FrameSeconds, 1.0)

    def GripperHeld(Self, Spring=9, Closing=True, HoldS=20.0):
        """2026-11-13 18:09 (route_timing 02:09:28Z, bridge_events hold_rearm): the gripper closed from raw 1710 to its
        closed end, 595, at Torque_Limit 600; the soft pads stopped it at 604-605, 9-10 steps open of its hold point
        (GRIPPER_GOAL_TOLERANCE_RAW is 8), and the hold re-armed it every ~1.6 s (the 24 steps/s floor winding up against
        the pads), 11 times while it held. Here the gripper springs back Spring raw the way it came every time it is stopped
        within the tolerance (SpringBackServoModel, Repeat); the arm joints stand. Closing False: it opens from the closed
        end instead, so it springs back CLOSED of its hold point (an opening something blocks). Returns the controller, the
        bus, the frame the close ended, its fault, the gripper's Operating_Mode writes as (frame, mode) and the events."""
        Gripper = "gripper"
        Controller, Bus = Self.PlaceRaw(Bridge.DefaultMotionSpeedPercent, JitterGoalRaw)
        Servo = Controller.servos[Gripper]
        Closed = Servo.range_max if Servo.arc_inverted else Servo.range_min
        Open = Servo.range_min if Servo.arc_inverted else Servo.range_max
        Start, Goal = (Open - 285, Closed) if Closing else (Closed, Open - 285)
        Servo.present_raw = Servo.target_raw = Servo.HardwareRaw = Bus.position[Gripper] = Start
        Controller.refresh()
        Events, Seen, Modes = [], len(Bus.writes), []
        Controller.EventSink = Events.append
        Ok, Message = Controller.SendJointMotion({**JitterGoalRaw, Gripper: Goal}, "Test")
        Self.assertTrue(Ok, Message)
        Model = SpringBackServoModel(Bus, Springs={Gripper: (Spring, 38.0)}, Repeat=True, Late={})

        def Watch(Frame):
            nonlocal Seen
            Modes.extend((Frame, Value) for Register, Name, Value in Bus.writes[Seen:]
                         if Register == "Operating_Mode" and Name == Gripper)
            Seen = len(Bus.writes)
        Clock = SimulatedClock()
        with Patch.object(Bridge.time, "monotonic", Clock):
            Frames, Fault = ExecuteTimed(Controller, Bus, Model, Clock, Each=Watch, After=round(HoldS * 30))
        return Controller, Bus, Frames, Fault, Modes, Events

    @staticmethod
    def GripperRearms(Modes, After):
        return [Frame for Frame, Mode in Modes if Mode == OperatingMode.VELOCITY.value and Frame > After]

    def TestAGripperHeldOpenOfItsCloseSettlesAndTheNextMoveIsNotRefused(Self):
        """The 18:09 close: under hold-settle-v1 (the gripper never settled) it re-armed for as long as it held, each re-arm
        a motion in flight that refuses the next move; the chained lift 6.5 s after the close was refused ("Wait for this
        motion to finish"). Now it re-arms at most HOLD_SETTLE_REARMS times, then rests in its position hold, pressing
        toward the hold point, no grasp claimed, and the next move starts."""
        with Patch.object(Bridge, "GRIPPER_SETTLED_BAND_RAW", 0):  # v1: the gripper never settles
            Controller, Bus, Frames, Fault, Modes, Events = Self.GripperHeld()
        Self.assertIsNone(Fault)
        Self.assertGreater(len(Self.GripperRearms(Modes, Frames)), 5, "v1 chased it for as long as it held")
        Controller, Bus, Frames, Fault, Modes, Events = Self.GripperHeld()
        Self.assertIsNone(Fault)
        Gripper = Controller.servos["gripper"]
        Rearms = Self.GripperRearms(Modes, Frames)
        Self.assertLessEqual(len(Rearms), Bridge.HOLD_SETTLE_REARMS, Modes)
        Self.assertTrue(Gripper.HoldSettled)
        Self.assertIsNone(Gripper.command_raw)
        Self.assertTrue(Bridge.BridgeController.GripperHeldOpen(Gripper))
        Self.assertFalse(Gripper.GraspHold, "a settle is no grasp")
        # Quiet once settled: no velocity stream for the rest of the 20 s hold (counted above), its last write the
        # position hold it rests in.
        Self.assertEqual(Modes[-1][1], OperatingMode.POSITION.value)
        Self.assertIn("gripper", [Event["joint"] for Event in Events if Event["kind"] == "hold_settled"])
        # The goal written last is the hold point itself: the servo keeps pressing toward it.
        Self.assertEqual(Bus.reg("gripper", "Goal_Position"), Gripper.target_raw)
        # The next move (the arm back where it came from, the gripper held) is not refused.
        Ok, Message = Controller.SendJointMotion({**JitterStartRaw, "gripper": Gripper.target_raw}, "Lift")
        Self.assertTrue(Ok, Message)
        Self.assertEqual(Controller.state_snapshot()["hold_settle_version"], "hold-settle-v2")

    def TestAGripperHeldClosedOfItsHoldPointOrFarOpenIsChasedAsBefore(Self):
        """Only a gripper held OPEN of its hold point, by at most GRIPPER_SETTLED_BAND_RAW, settles: one that something
        holds closed of where it opens to, or one held open further out, re-arms for as long as it holds, as before."""
        for Options in ({"Closing": False}, {"Spring": Bridge.GRIPPER_SETTLED_BAND_RAW + 16}):
            with Self.subTest(**Options):
                Controller, Bus, Frames, Fault, Modes, Events = Self.GripperHeld(**Options)
                Self.assertIsNone(Fault)
                Self.assertGreater(len(Self.GripperRearms(Modes, Frames)), Bridge.HOLD_SETTLE_REARMS + 2, Modes)
                Gripper = Controller.servos["gripper"]
                Self.assertFalse(Gripper.HoldSettled and not Bridge.BridgeController.GripperHeldOpen(Gripper),
                                 "never left settled outside the band")
                if not Options.get("Closing", True):
                    # Held closed of where it opens to: never settled at all.
                    Self.assertNotIn("gripper", [Event["joint"] for Event in Events if Event["kind"] == "hold_settled"])
                # Far open: on its way out it passes through the band and may settle there for a moment, as an arm joint
                # does (TestASettledJointDriftingPastTheBandIsReArmed); past it, it is re-armed (counted above).

    def TestHoldSettleRecordsAreRateLimited(Self):
        """hold_rearm / hold_settled are at most HoldSettleEventsPerWindow per joint in HoldSettleEventWindowS; the next one
        recorded counts the ones left out."""
        Controller, Bus = MakeController()
        Events = []
        Controller.EventSink = Events.append
        Clock = SimulatedClock()
        Pan = Controller.servos["shoulder_pan"]
        with Patch.object(Bridge.time, "monotonic", Clock):
            for _ in range(Bridge.HoldSettleEventsPerWindow + 5):
                Controller.NoteHoldSettle(Pan, "hold_rearm", "test", 20)
                Clock.Tick()
            Controller.NoteHoldSettle(Controller.servos["shoulder_lift"], "hold_rearm", "test", 20)
            Self.assertEqual(len(Events), Bridge.HoldSettleEventsPerWindow + 1)
            Clock.Now += Bridge.HoldSettleEventWindowS
            Controller.NoteHoldSettle(Pan, "hold_settled", "test", 20)
        Self.assertEqual((Events[-1]["kind"], Events[-1]["details"]["skipped"]), ("hold_settled", 5))

    @staticmethod
    def SprungBy(Errors):
        """The furthest a joint was from its target (raw) once it had first come within the tolerance."""
        return max(Errors[next(Frame for Frame, Error in enumerate(Errors) if Error <= Bridge.SLIDER_GOAL_TOLERANCE_RAW):])

    def TestALiftSprungBackAtTheRouteEndBreaksAwayInsideItsRoom(Self):
        """2026-11-08 (route_timing 03:27:22Z, 03:34:25Z, two of 17 routes): the lift reached the route end, sprang
        back 14 raw past the tolerance and sat still 1.5-1.9 s at the 24 steps/s floor. Now its hold correction
        breaks away after 0.3 s: it ramps, bounded so that a lurch free at twice the command still stops inside
        the route end's allowance, and the route ends about a second sooner, inside its certificates."""
        Model, Frames, Fault, Errors, Stuck, Allowance = Self.SprungBack(14, 38.0, Breakaway=False)
        Self.assertIsNone(Fault)
        Self.assertGreater(Model.StuckFrames * FrameSeconds, 1.4, "as logged: 1.5-1.9 s at the floor")
        Self.assertEqual(set(Stuck), {Bridge.SLIDER_VELOCITY_MIN_SPEED})
        Self.assertGreater(Self.SprungBy(Errors), Bridge.SLIDER_GOAL_TOLERANCE_RAW, "it sprang back past the tolerance")
        Before = Frames
        Model, Frames, Fault, Errors, Stuck, Allowance = Self.SprungBack(14, 38.0)
        Self.assertIsNone(Fault)
        Self.assertLess(Model.StuckFrames * FrameSeconds, 0.9)
        Self.assertLess(Frames * FrameSeconds, Before * FrameSeconds - 0.6, (Frames, Before))
        Self.assertGreater(max(Stuck), Bridge.SLIDER_VELOCITY_MIN_SPEED, "it ramped")
        # Past the target the lift stays inside the allowance, with the braking guard to spare.
        Self.assertGreaterEqual(min(Errors), -(Allowance - Bridge.ROUTE_BRAKE_GUARD_RAW), min(Errors))
        # The monitor accepts exactly what was certified for this route (MonitorInsideCertificates); the breakaway
        # changes only speeds, never that region.
        Controller, Bus = Self.PlaceRaw(100, SprungStartRaw)
        MonitorInsideCertificates(Self, Controller, lambda: Controller.SendJointMotion(SprungGoalRaw, "Test"))

    def TestASpringBackPastTheStallThresholdBreaksAwayInsteadOfTripping(Self):
        """Sprung back past 30 raw of error (ProtectionStallSeconds' threshold), the same stuck lift at the floor trips
        the stall protection after 3 s and coasts the arm. The breakaway frees it first; it still stops inside the
        route end's room when it lurches free at twice its command."""
        # 2026-12-16 (StallNearRaw): stuck 40 steps short is no stall any more (a held load's sag tripped a healthy arm).
        Model, Frames, Fault, Errors, Stuck, Allowance = Self.SprungBack(40, 90.0, Breakaway=False)
        Self.assertNotIn("stalled", Fault or "")
        Model, Frames, Fault, Errors, Stuck, Allowance = Self.SprungBack(40, 90.0)
        Self.assertIsNone(Fault)
        Self.assertGreater(Self.SprungBy(Errors), 40, "it sprang back past the stall threshold")
        Self.assertLess(Model.StuckFrames * FrameSeconds, 1.5)
        Self.assertGreaterEqual(min(Errors), -(Allowance - Bridge.ROUTE_BRAKE_GUARD_RAW), min(Errors))

    def TestBreakawayRampsOnlyAStuckJointAtTheFloorAndOnlyWithinItsBounds(Self):
        """RouteSpeeds' breakaway: a routed joint at the floor speed that has not gained 2 steps on its waypoint for
        0.3 s (longer for a slower command) ramps at ROUTE_BREAKAWAY_RAMP_PER_S2, never past its other bounds or the
        braking speed for its rooms at twice its command; progress ends it, as does a new stage; the gripper and a
        joint carrying on through its waypoint never ramp."""
        Controller, Bus = MakeController()
        Controller.SetMotionSpeed(10)
        Start = {Name: Servo.present_raw for Name, Servo in Controller.servos.items()}
        Point = {**Start, "shoulder_pan": Self.Along(Controller, "shoulder_pan", 20), "shoulder_lift": Self.Along(Controller, "shoulder_lift", 132)}
        Clock = SimulatedClock()
        Self.enterContext(Patch.object(Bridge.time, "monotonic", Clock))
        Pan = Controller.servos["shoulder_pan"]
        with Controller.lock:
            Controller.StartMotionRoute(Collision.RoutePath([Point]))  # one stage: the pan and the lift settle at its end
            Base = Controller.RouteSpeeds()
            Self.assertLessEqual(abs(Base["shoulder_pan"]), Bridge.SLIDER_VELOCITY_MIN_SPEED, "the pan is at the floor")
            Self.assertGreater(abs(Base["shoulder_lift"]), Bridge.SLIDER_VELOCITY_MIN_SPEED)
            Seen = []
            for Frame in range(60):  # 2 s, nothing moves
                Clock.Tick()
                Seen.append(Controller.RouteSpeeds())
            Delay = max(Bridge.ROUTE_BREAKAWAY_S, 2 * Bridge.ROUTE_BREAKAWAY_PROGRESS_RAW / abs(Base["shoulder_pan"]))
            Self.assertEqual(Seen[round(Delay * 30) - 2]["shoulder_pan"], Base["shoulder_pan"], "not before its delay")
            Self.assertEqual(Seen[-1]["shoulder_lift"], Base["shoulder_lift"], "the lift is not at the floor")
            Raised = [abs(Speeds["shoulder_pan"]) for Speeds in Seen]
            Self.assertGreater(max(Raised), abs(Base["shoulder_pan"]) + 15)
            Self.assertEqual(Raised, sorted(Raised), "it only ramps up while stuck")
            # Never past the speed it could stop from inside its rooms at twice its command, nor the end's ease.
            Error = abs(Controller._slider_track_pos(Pan, Point["shoulder_pan"]) - Controller._slider_track_pos(Pan, Pan.present_raw))
            Room = Controller.RouteStopRoom(0, "shoulder_pan")[0]
            Self.assertLessEqual(max(Raised), Controller.RouteBrakingSpeed(Error + Room, Bridge.ROUTE_TIGHT_BRAKE_OVERSHOOT))
            Self.assertLessEqual(max(Raised), Error * Bridge.ROUTE_END_EASE_PER_S)
            # It moves: back to its own speed at once.
            Pan.present_raw = Controller.RawAlongTrack("shoulder_pan", Pan.present_raw, Point["shoulder_pan"], 3 / Error)
            Clock.Tick()
            Self.assertLessEqual(abs(Controller.RouteSpeeds()["shoulder_pan"]), abs(Base["shoulder_pan"]))
            # A joint carrying on through a straight run's waypoint is not at the floor: it never ramps.
            Pan.present_raw = Start["shoulder_pan"]
            Controller.StartMotionRoute(Collision.RoutePath([Point, {**Point, "shoulder_pan": Self.Along(Controller, "shoulder_pan", 40),
                                                                     "shoulder_lift": Self.Along(Controller, "shoulder_lift", 264)}]))
            Base = Controller.RouteSpeeds()
            Clock.Now += 5
            Self.assertEqual(Controller.RouteSpeeds(), Base)
        # The gripper never breaks away: a jaw stopped while closing is a grasp.
        Gripper = Controller.servos["gripper"]
        Self.assertEqual(Controller.RouteBreakaway(Gripper, 40, 10, 100, "route"), 10)
        Clock.Now += 5
        Self.assertEqual(Controller.RouteBreakaway(Gripper, 40, 10, 100, "route"), 10)
        Self.assertIsNone(Gripper.Breakaway)

    def TestEndReachOnlyForJointsCarryingOnWithLessTravelThanTheirReach(Self):
        Controller, Bus = MakeController()
        Start = {Name: Servo.present_raw for Name, Servo in Controller.servos.items()}
        Plain = dict.fromkeys(Bridge.MOTOR_NAMES, Collision.WaypointReachRaw)
        Waypoint = {**Start, "shoulder_pan": Self.Along(Controller, "shoulder_pan", 60),
                    "elbow_flex": Self.Along(Controller, "elbow_flex", 60), "wrist_flex": Self.Along(Controller, "wrist_flex", 60)}
        End = {**Waypoint, "shoulder_pan": Self.Along(Controller, "shoulder_pan", 70),    # carries on 10
               "elbow_flex": Self.Along(Controller, "elbow_flex", 100),                  # carries on 40: its travel covers it
               "wrist_flex": Self.Along(Controller, "wrist_flex", 50),                   # turns back
               "shoulder_lift": Self.Along(Controller, "shoulder_lift", 10)}             # starts moving here
        Self.assertEqual(Controller.EndReach(Start, Waypoint, End, Plain), {"shoulder_pan": 22})
        Self.assertEqual(Controller.EndReach(Start, Waypoint, End, dict.fromkeys(Bridge.MOTOR_NAMES, Bridge.ROUTE_REDUCED_REACH_RAW)),
                         {"shoulder_pan": 6})
        Self.assertEqual(Controller.EndReach(Start, Waypoint, End, {}), {})  # after a tight waypoint
        # Assigned only where it certifies: otherwise the end keeps the plain allowance, as before.
        Points = [Waypoint, End]
        Asked = []

        def Validate(Check, Targets, Calibration=False, Relief=None, Reach=({}, 0), Budget=256):
            Index = Points.index(Targets)
            Asked.append((Index, dict(Reach[1]) if isinstance(Reach[1], dict) else Reach[1]))
            if Index == 1 and Reach[1]:
                raise ValueError("end reach blocked")
        Controller.SetMotionSpeed(100)
        with Patch.object(Bridge.BridgeController, "ValidateMotionPath", Validate):
            Assigned = Controller.AssignRouteReach(Collision.RoutePath(Points))
        Self.assertIn((1, {"shoulder_pan": 22}), Asked)
        Self.assertNotIn(1, Assigned.Reach)
        Self.assertEqual((Assigned.Tight, Assigned.Arrive), (set(), set()))
        with Patch.object(Bridge.BridgeController, "ValidateMotionPath", lambda *Arguments, **Options: None):
            Self.assertEqual(Controller.AssignRouteReach(Collision.RoutePath(Points)).Reach[1], {"shoulder_pan": 22})


def load_tests(Loader, Tests, Pattern):
    """`python -m unittest TestFlyByRoutes` runs the Test* methods too (unittest names this hook)."""
    Prefixed = Unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return Prefixed.loadTestsFromTestCase(FlyByRouteTests)


if __name__ == "__main__":
    Loader = Unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    Result = Unittest.TextTestRunner(verbosity=2).run(Loader.loadTestsFromTestCase(FlyByRouteTests))
    raise SystemExit(not Result.wasSuccessful())
