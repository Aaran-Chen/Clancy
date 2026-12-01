"""Both arms moving at once (Aaran, 2026-11-17: "I want to be able to have the two arms at once").

Each arm's route monitor (bridge_server CheckMotionRoute) keeps every joint inside its stage's envelope: the box from the
stage's start to its goal, joint by joint, widened by the waypoint reach and the tracking allowance; a joint confirmed
further out holds the arm (within ROUTE_EXIT_HOLD_MARGIN_RAW) or coasts it. So the region a moving arm can occupy for the
rest of its route is known in joint space: one box per remaining stage (the bridge's RouteEnvelopes). A second route may
start beside it only when no pose in any of its own stage boxes meets any pose in any of the moving arm's boxes
(RouteClash). Those are swept volumes, independent of timing: neither arm's lag or lead can bring them together while
both stay inside their envelopes, which their monitors enforce. On top of that, either arm leaving its timeline (RouteLag)
or its route ending other than as planned holds both (the bridge's PeerMovedReason).

RouteClash certifies a pair of joint boxes by subdivision, as the planner certifies a stage against the basket: each
link's CAD box (CollisionModel.json ArmBoxes) at the box's centre pose, as an axis-aligned box grown by how far any pose
in the joint box can carry it (BasketCollision.CollisionWorld.MotionRadii), against the other arm's the same way, in one
model frame (the two mounts differ by their pan offset alone). Boxes apart: certified. Otherwise the wider joint box is
split along its widest joint, until it separates, or it is a pair of near-exact poses (LeafReachCm).

Since 2026-11-18 (Aaran: refuse a move only when sure it collides) a pair of poses is judged as a standing other arm is
(ArmSurface): this arm's link boxes against the other arm's CAD triangles at those poses, with no padding. Each pair of
joint boxes that does not separate has its two middle poses tested so (when even their bare link boxes meet): a contact
is a clash, refused, with the two poses both routes may take as its witness. A pair that never separates and never
shows a contact, down to near-exact poses or until the budget runs out: a near miss (RouteMeeting's second answer), a
warning, never a refusal. The boxes keep no clearance between them (ArmClearanceCm 0; it was 1 cm).

Pure functions: no bridge, no hardware. Tests: TestTwoArmConcurrent.py.
"""
from __future__ import annotations

import itertools
import math

import numpy as Np

import ArmSurface
import BasketCollision as Collision
import CadKinematics as Cad

Names = Collision.Names
Degrees = math.pi / 180

# Space kept between the two arms' link boxes on top of the boxes' own padding (cm): two moving arms. 0 since 2026-11-18
# (CAD-exact: only a contact refuses); it was 1 cm.
ArmClearanceCm = 0.0
# A joint box whose largest reach (spread times the farthest link box's lever arm) is below this is a pose (cm).
LeafReachCm = 0.4
# Subdivisions RouteClash may spend on one check before refusing as a clash: about 0.5 ms each, off the motor lock.
ClashBudget = 800

# The timeline (RouteLag): each stage's expected time is its longest joint travel at that joint's route ceiling plus a
# ramp; a stage taking LagFactor times that plus LagSlackS is behind. Generous: holding both arms is the safe side, but a
# false hold of a healthy pair would make two-arm motion useless. Only judged while the other arm also moves.
StageRampS = 0.5
StageSettleS = 1.0
LagFactor = 3.0
LagSlackS = 3.0


def _Table():
    Out = []
    for Box in Collision.Model["ArmBoxes"]:
        Bounds = Np.array(Box["BoundsCm"], dtype=float)
        Corners = Np.array(list(itertools.product(*zip(Bounds[0], Bounds[1]))))
        Radii = Collision.CollisionWorld.MotionRadii(Box["Link"], float(Np.max(Np.linalg.norm(Corners, axis=1))))
        Out.append((Box["Name"].split("__")[0].replace("_", " "), Box["Link"], Corners, Radii))
    return Out


Table = _Table()
# Each joint's farthest lever arm over every link box (cm per radian): how far a spread on it can carry a box.
Lever = Np.max(Np.array([Radii for _, _, _, Radii in Table]), axis=0)


def MountShift(Side: str, OtherSide: str):
    """The offset (cm) from Side's model frame to OtherSide's: their pan axes' difference (CollisionModel.json Mounts)."""
    Mounts = Collision.Model["Mounts"]
    return Np.array(Mounts[OtherSide]["PanCm"], dtype=float) - Np.array(Mounts[Side]["PanCm"], dtype=float)


def LinkBounds(Geometry, Low, High, Shift):
    """Every link box's axis-aligned bounds over every pose in the joint box [Low, High] (degrees, Names order), shifted
    by Shift (cm): (lows, highs), each len(Table) x 3."""
    Low, High = Np.asarray(Low, dtype=float), Np.asarray(High, dtype=float)
    Spread = (High - Low) / 2 * Degrees
    Links, _ = Cad.Forward(Geometry, dict(zip(Names, (Low + High) / 2)))
    Lows, Highs = Np.empty((len(Table), 3)), Np.empty((len(Table), 3))
    for Index, (_, Link, Corners, Radii) in enumerate(Table):
        Transform = Links[Link]
        World = Corners @ Transform[:3, :3].T + Transform[:3, 3] + Shift
        Pad = float(Radii @ Spread)
        Lows[Index], Highs[Index] = World.min(axis=0) - Pad, World.max(axis=0) + Pad
    return Lows, Highs


def Meeting(A, B, ClearanceCm=ArmClearanceCm):
    """The first pair of link boxes (index in A, index in B) that come within ClearanceCm, or None."""
    (LowA, HighA), (LowB, HighB) = A, B
    Apart = Np.any((LowA[:, None, :] - ClearanceCm >= HighB[None, :, :]) | (LowB[None, :, :] - ClearanceCm >= HighA[:, None, :]), axis=2)
    Hits = Np.argwhere(~Apart)
    return None if not len(Hits) else (int(Hits[0][0]), int(Hits[0][1]))


def Reach(Low, High) -> tuple[float, int]:
    """How far the joint box's spread can carry a link box at most (cm: each joint's half spread times its lever arm,
    summed, as LinkBounds pads), and the joint that carries it furthest (the one to split)."""
    Spread = (Np.asarray(High, dtype=float) - Np.asarray(Low, dtype=float)) / 2 * Degrees * Lever
    return float(Spread.sum()), int(Np.argmax(Spread))


def Split(Low, High, Index):
    Low, High = Np.asarray(Low, dtype=float), Np.asarray(High, dtype=float)
    Middle = (Low[Index] + High[Index]) / 2
    LeftHigh, RightLow = High.copy(), Low.copy()
    LeftHigh[Index] = RightLow[Index] = Middle
    return (Low, LeftHigh), (RightLow, High)


def ContactAt(GeometryA, AnglesA, GeometryB, AnglesB, Shift, LabelB) -> str | None:
    """Which of arm A's link boxes meets which part of arm B's CAD (ArmSurface.PeerArm, no padding) with A at AnglesA and
    B at AnglesB (degrees, Names order; B's frame Shift from A's), or None."""
    Peer = ArmSurface.PeerArm(GeometryB, dict(zip(Names, AnglesB)), Shift, f"the {LabelB}'s")
    Links, _ = Cad.Forward(GeometryA, dict(zip(Names, AnglesA)))
    for Label, Link, Corners, _ in Table:
        Low, High = Corners.min(axis=0), Corners.max(axis=0)
        Transform = Links[Link]
        Part = Peer.Overlaps(Transform[:3, :3] @ ((Low + High) / 2) + Transform[:3, 3], Transform[:3, :3], (High - Low) / 2)
        if Part:
            return f"its {Label} and {Part.replace(' (', ' ').rstrip(')')}"
    return None


def RouteMeeting(GeometryA, StagesA, SideA, GeometryB, StagesB, SideB, LabelB="other arm", Budget=ClashBudget,
                 ClearanceCm=ArmClearanceCm) -> tuple[str | None, str | None]:
    """(Clash, Near) for arm A's stage boxes (StagesA: [(Low, High)], degrees) beside arm B's (StagesB), each arm on its
    own mount. Clash: why a pair of near-exact poses meets in the CAD (A's link boxes against B's triangles), or None.
    Near: when there is no clash, why the pair could not be certified apart by their link boxes (they pass close, or the
    budget ran out), or None when every pair is certified apart."""
    Shift = MountShift(SideA, SideB)
    Left = [Budget]
    Near = [None]

    def Pair(BoxA, BoxB, StageA, StageB):
        Pending = [(BoxA, BoxB)]
        Stages = f"its stage {StageA + 1} against the {LabelB}'s stage {StageB + 1}"
        while Pending:
            (LowA, HighA), (LowB, HighB) = Pending.pop()
            Hit = Meeting(LinkBounds(GeometryA, LowA, HighA, Np.zeros(3)), LinkBounds(GeometryB, LowB, HighB, Shift), ClearanceCm)
            if Hit is None:
                continue
            ReachA, JointA = Reach(LowA, HighA)
            ReachB, JointB = Reach(LowB, HighB)
            Where = f"its {Table[Hit[0]][0]} and the {LabelB}'s {Table[Hit[1]][0]}"
            # The two middle poses, when even their bare link boxes meet: a contact there in the CAD is a pair of poses
            # both routes may take that collide (the witness of a clash), found long before the leaves.
            MiddleA, MiddleB = (Np.asarray(LowA) + HighA) / 2, (Np.asarray(LowB) + HighB) / 2
            if Meeting(LinkBounds(GeometryA, MiddleA, MiddleA, Np.zeros(3)), LinkBounds(GeometryB, MiddleB, MiddleB, Shift),
                       0.0) is not None:
                Contact = ContactAt(GeometryA, MiddleA, GeometryB, MiddleB, Shift, LabelB)
                if Contact:
                    return f"{Contact} meet in the CAD ({Stages})"
            if max(ReachA, ReachB) < LeafReachCm:
                Near[0] = Near[0] or f"{Where} pass within {LeafReachCm:g} cm of each other's boxes ({Stages})"
                continue
            if Left[0] <= 0:
                Near[0] = Near[0] or f"{Where} come too close to be certified apart ({Stages})"
                continue
            Left[0] -= 1
            if ReachA >= ReachB:
                Pending.extend((Half, (LowB, HighB)) for Half in Split(LowA, HighA, JointA))
            else:
                Pending.extend(((LowA, HighA), Half) for Half in Split(LowB, HighB, JointB))
        return None

    # The cheapest refusal first: whole stages that cannot meet are skipped at one test each.
    for StageA, BoxA in enumerate(StagesA):
        for StageB, BoxB in enumerate(StagesB):
            Reason = Pair(BoxA, BoxB, StageA, StageB)
            if Reason:
                return Reason, None
    return None, Near[0]


def RouteClash(GeometryA, StagesA, SideA, GeometryB, StagesB, SideB, LabelB="other arm", Budget=ClashBudget,
               ClearanceCm=ArmClearanceCm) -> str | None:
    """Why some pose in one of arm A's stage boxes could meet some pose in one of arm B's in the CAD, or None
    (RouteMeeting's clash: a near miss or an exhausted budget is not one)."""
    return RouteMeeting(GeometryA, StagesA, SideA, GeometryB, StagesB, SideB, LabelB, Budget, ClearanceCm)[0]


def InsideStages(Angles, Stages, ToleranceDegrees) -> bool:
    """Whether a pose (degrees per joint name) lies in one of the stage boxes, each widened by ToleranceDegrees."""
    Pose = Np.array([float(Angles[Name]) for Name in Names])
    return any(bool(Np.all(Pose >= Np.asarray(Low) - ToleranceDegrees) and Np.all(Pose <= Np.asarray(High) + ToleranceDegrees))
               for Low, High in Stages)


def StageExpectS(TravelRaw: dict[str, float], CeilingRaw: dict[str, float], Settles: bool) -> float:
    """A stage's expected time (s): its longest joint travel at that joint's route ceiling (encoder steps and steps/s),
    plus the ramp, plus the settling of a stage the arm must arrive at (a tight or arrive waypoint, or the route end)."""
    Cruise = max((abs(Travel) / max(1.0, CeilingRaw[Name]) for Name, Travel in TravelRaw.items()), default=0.0)
    return Cruise + StageRampS + (StageSettleS if Settles else 0.0)


def LagReason(ElapsedS: float, ExpectS: float, Stage: int, Stages: int) -> str | None:
    """Why a stage that has run ElapsedS against ExpectS is behind its timeline, or None."""
    if ElapsedS <= LagFactor * ExpectS + LagSlackS:
        return None
    return f"stage {Stage + 1}/{Stages} has run {ElapsedS:.1f} s against about {ExpectS:.1f} s expected"
