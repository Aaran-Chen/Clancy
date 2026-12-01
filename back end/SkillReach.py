"""SPLIT REACH: where the arm's own IK takes the hand before a skill's policy takes over (the "Qwen + Skills" framework,
SkillRunner.py; Settings > AI framework > Split reach, on by default).

Why (back end/sim/VlaTargetBench/RESULTS.md, branch worktree-agent-aef810de7f9e6b5cb): the skill policy mostly ignores
where System 2 says the target is. Letting the bridge's IK do the reach and the policy only the last few centimetres took
an unchanged no-target policy from about 9% to 85-90% in simulation, the real SmolVLA from 54% to 86-88%, and was the
fastest learned route (7.5 s a skill, 5.5 s with a 2 cm standoff and no stop between the reach and the first chunk). No
retraining.

This module is the geometry only: the pre-pose for a skill and its target, as a tool point and a wrist pitch in the
arm's own model frame (cm; x across, y forward from the pan axis, z up). It moves nothing and plans no route:
SkillRunner asks the bridge to plan it (PrePlanIk) and sends it as the arm's ordinary checked tip move (send_ik), with
every gate any other move has. Ported from the benchmark's Expert.PrePose, adapted to the real arm:

  pick   above the grasp spot. The tool point is on the fixed finger's pad, so it goes beside the object (PadClearCm off
         its side, away from the moving jaw: the object ends up between the open jaws), and StandoffCm above the object's
         top, the hand's lowest point counted (Hang), not the tool point: the fingers hang a little below it.
  place  above the place spot the same way, with what the hand holds counted as hanging below it (HeldDropCm).
  push   behind the object along the push (away from the pan axis, or toward the place System 2 gave): the hand's
         leading point StandoffCm short of the object's near side, its underside PushRiseCm above the object's top.

The standoff is the distance left to where contact begins: default 2 cm, kept within 1 to 6. The wrist pitch is tried in
order (Pitches): for a pick the app's wrist preset (GraspPlan.ts GraspRules.WristPresets: horizontal 0, 45 down, from
above -90; Auto by the object's height, as the GRASP PLAN's Auto does), for a place the pitch the hand has now (what it
holds keeps its tilt), for a push 45 down; where the bridge's IK says another pitch reaches the point, SkillRunner
tries that one.

The hand's size is the bridge's own (CollisionModel.json ArmBoxes on the gripper link and the moving jaw, what its route
checks take the hand to be), at the pose the bridge's IK (CadKinematics.Solve) gives for the point. Only a point on the
object is known, so its width is a nominal one (NominalHalfCm, the benchmark's).
"""
from __future__ import annotations

import itertools
import math
from typing import Any

import numpy as np

import BasketCollision as Collision
import CadKinematics as Cad

Skills = ("pick", "place", "push")
StandoffDefaultCm, StandoffMinCm, StandoffMaxCm = 2.0, 1.0, 6.0
# The wrist pitches a GRASP PLAN tries (AI Controlled WebApp/src/lib/GraspPlan.ts GraspRules.WristPresets), and its Auto
# rule by the object's shape: upright grasps level then at 45, low from above then at 45, the rest at 45.
WristPresets = {"horizontal": 0.0, "angled": -45.0, "above": -90.0}
PresetNames = ("auto", *WristPresets)
UprightMinHeightCm, UprightHeightPerWidth, LowMaxHeightCm = 4.0, 0.8, 3.0
NominalHalfCm = 1.8      # half the width an object is taken to have when only a point on it is known (Expert.NominalHalfCm)
# The fixed pad stops this far from the object's side (GraspPlan.ts FixedJawExtraStandoffCm is 1.27; the benchmark's
# ClearCm was 0.7 on true poses, and System 2's point is about 1 cm off).
PadClearCm = 1.3
PushRiseCm = 1.0         # a push's pre-pose has the hand's underside this far above the object's top
HeldDropCm = 4.0         # how far below the tool point a held object is taken to hang when its pick was not seen
HeldDropMaxCm = 12.0
OpenFraction = 0.85      # the jaws' opening a pick's reach ends with (SkillRunner.DropOpenFraction, the open_gripper skill)
MaxAttempts = 4          # wrist pitches tried for one pre-pose
# Without the CAD model (or where the IK does not reach the first guess) the hand is taken to hang and lead this far.
NominalHangCm, NominalLeadCm = 2.5, 2.5
MinLevelClosing = 0.3    # the jaws' closing axis counts as level enough to stand beside the object from this much of it
HandLinks = ("gripper_link", "moving_jaw_so101_v1_link")
SolveJoints = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex")
SolveSlackCm, SolvePitchSlackDeg = 0.5, 5.0   # how far a pose may miss and still tell the hand's size there (Solve)
Zero = {Joint: 0.0 for Joint in Cad.JointNames}


def ClampStandoff(Value: Any) -> float:
    """The standoff in cm: Value within StandoffMinCm..StandoffMaxCm, the default for anything that is not a number."""
    if isinstance(Value, bool) or not isinstance(Value, (int, float)) or not math.isfinite(Value):
        return StandoffDefaultCm
    return float(min(StandoffMaxCm, max(StandoffMinCm, float(Value))))


def NormalizePreset(Value: Any) -> str:
    """The wrist preset a start names ("auto", "horizontal", "angled", "above"); anything else is Auto."""
    return Value if isinstance(Value, str) and Value in PresetNames else "auto"


def AutoOrder(HeightCm: float | None) -> list[str]:
    """The presets Auto tries for an object this tall (its top above the desk), GraspPlan.ts WristPresetOrder's rule on a
    nominal width; with no height known, 45 down."""
    if HeightCm is None:
        return ["angled"]
    if HeightCm >= UprightMinHeightCm and HeightCm >= UprightHeightPerWidth * 2 * NominalHalfCm:
        return ["horizontal", "angled"]
    if HeightCm <= LowMaxHeightCm:
        return ["above", "angled"]
    return ["angled"]


def Pitches(Skill: str, Preset: str, HeightCm: float | None, NowPitch: float | None) -> list[float]:
    """The wrist pitches a pre-pose is tried at, in order (degrees: 0 level, -90 straight down)."""
    if Skill == "pick":
        Out = [WristPresets[Name] for Name in ([Preset] if Preset in WristPresets else AutoOrder(HeightCm))]
    elif Skill == "place":
        Out = ([round(float(NowPitch), 1)] if NowPitch is not None and math.isfinite(NowPitch) else []) + [WristPresets["angled"]]
    else:
        Out = [WristPresets["angled"]]
    Kept: list[float] = []
    for Pitch in Out:
        if not any(abs(Pitch - Each) < 1.0 for Each in Kept):
            Kept.append(float(Pitch))
    return Kept


def NowPitch(Arm: Any) -> float | None:
    """The wrist pitch the hand has now (degrees), or None without the CAD model."""
    try:
        return float(Cad.Pitch(Arm.arm_geometry, Arm._current_ik_angles()))
    except Exception:
        return None


def Solve(Arm: Any, Point: np.ndarray, Pitch: float) -> dict[str, float] | None:
    """The joint angles (IK degrees) the bridge's IK gives for the tool point at Point with the wrist at Pitch, the other
    joints as they are, or None where it comes nowhere near. For the hand's pose only: the bridge plans the move itself."""
    try:
        Current = {Joint: float(Angle) for Joint, Angle in Arm._current_ik_angles().items()}
        Result = Cad.Solve(Arm.arm_geometry, *(float(Value) for Value in Point), wrist_pitch_deg=float(Pitch),
                           joint_limits=Arm._ik_joint_limits(), initial_angles=Current, preferred_angles=Current,
                           elbow=getattr(Arm, "elbow_mode", "up"))
    except Exception:
        return None
    # A pose that misses by a few millimetres or degrees still says how the hand lies there (the bridge's own limits,
    # 0.1 cm and 0.25 deg, decide whether the move is made, and name the pitch that does reach).
    if not Result or not isinstance(Result.get("joint_angles_degrees"), dict):
        return None
    if abs(float(Result.get("wrist_pitch_error_deg", 0.0))) > SolvePitchSlackDeg or float(Result.get("error_cm", 0.0)) > SolveSlackCm:
        return None
    return {**Current, **{Joint: float(Result["joint_angles_degrees"][Joint]) for Joint in SolveJoints}}


def Hand(Arm: Any, Angles: dict[str, float]) -> tuple[np.ndarray, np.ndarray, np.ndarray] | None:
    """The hand at Angles, in the arm's model frame: the tool point, the jaws' closing axis (gripper_link x: from the
    fixed finger's pad toward the moving jaw) and every corner of the hand's collision boxes. None without the CAD model."""
    Geometry = Arm.arm_geometry
    if Geometry.get("model") != "SO101Cad":
        return None
    try:
        Links, _ = Cad.Forward(Geometry, {**Zero, **Angles})
    except Exception:
        return None
    Corners = []
    for Box in Collision.Model["ArmBoxes"]:
        if Box["Link"] in HandLinks:
            Bounds = np.asarray(Box["BoundsCm"], dtype=float)
            Local = np.array(list(itertools.product(*zip(Bounds[0], Bounds[1]))))
            Corners.append(Local @ Links[Box["Link"]][:3, :3].T + Links[Box["Link"]][:3, 3])
    if not Corners:
        return None
    return Links[Cad.Model["ToolLink"]][:3, 3].copy(), Links["gripper_link"][:3, 0].copy(), np.concatenate(Corners)


def Words(Skill: str, StandoffCm: float) -> str:
    """Where a skill's pre-pose is, in a few words (the app's status line and the record)."""
    return {"pick": f"{StandoffCm:g} cm above the grasp spot", "place": f"{StandoffCm:g} cm above the place spot",
            "push": f"{StandoffCm:g} cm behind it along the push"}[Skill]


def Level(Vector: np.ndarray) -> np.ndarray | None:
    """Vector's level part as a unit vector, or None when it has next to none."""
    Flat = np.array([float(Vector[0]), float(Vector[1]), 0.0])
    Length = float(np.linalg.norm(Flat))
    return Flat / Length if Length > 1e-6 else None


def PrePose(Arm: Any, Skill: str, Target: Any, StandoffCm: float, Pitch: float, JawFraction: float | None = None,
            HeldDropCm_: float = 0.0, Toward: Any = None, HalfCm: float = NominalHalfCm) -> dict[str, Any]:
    """The pre-pose of Skill for Target (a point on the object's top, or the place spot; Arm's model frame, cm) with the
    wrist at Pitch: {"point": the tool point {"x", "y", "z"}, "wrist_pitch", "approach": the unit vector from there toward
    contact, "standoff_cm", "hang_cm" (how far the hand's lowest point is below the tool point there), "side_cm" (how
    far the tool point stands beside the target), "lead_cm" (a push: how far the hand reaches past the tool point along
    it), "solved": whether the bridge's IK reached it here (False: the hand's size is the nominal one), "words"}.
    JawFraction: the jaws' opening the hand has there (None: as they are). HeldDropCm_: a place's held object, below the
    tool point. Toward: where a push goes (a model point), else straight away from the pan axis."""
    Target = np.asarray(Target, dtype=float)
    Standoff = float(StandoffCm)
    Away = Level(Target) if Level(Target) is not None else np.array([0.0, 1.0, 0.0])
    Along = None
    if Skill == "push":
        Along = (Level(np.asarray(Toward, dtype=float) - Target) if Toward is not None else None)
        Along = Along if Along is not None else Away
    Side, Hang, Lead, Solved = np.zeros(3), NominalHangCm, NominalLeadCm, False
    Jaw = None if JawFraction is None else float(Arm._ik_angle_from_raw(Arm.servos["gripper"],
                                                                         Arm._fraction_to_raw(Arm.servos["gripper"], JawFraction)))

    def Where() -> np.ndarray:
        if Skill == "push":
            Back = HalfCm + Standoff + Lead
            return np.array([Target[0] - Along[0] * Back, Target[1] - Along[1] * Back, Target[2] + PushRiseCm + Hang])
        Beside = Side * (HalfCm + PadClearCm)
        Below = max(Hang, HeldDropCm_) if Skill == "place" else Hang
        return np.array([Target[0] - Beside[0], Target[1] - Beside[1], Target[2] + Standoff + Below])

    for _ in range(2):   # the hand's pose there sets where "beside" and "above" are, which moves the point a little
        Angles = Solve(Arm, Where(), Pitch)
        Seen = None if Angles is None else Hand(Arm, Angles if Jaw is None else {**Angles, "gripper": Jaw})
        if Seen is None:
            break
        Tool, Closing, Corners = Seen
        Flat = Closing * np.array([1.0, 1.0, 0.0])
        Side = Flat / float(np.linalg.norm(Flat)) if float(np.linalg.norm(Flat)) >= MinLevelClosing else np.zeros(3)
        Hang = max(0.0, float(Tool[2] - Corners[:, 2].min()))
        Lead = max(0.0, float(((Corners - Tool) @ Along).max())) if Along is not None else 0.0
        Solved = True
    Point = Where()
    return {"skill": Skill, "point": {Axis: round(float(Value), 2) for Axis, Value in zip("xyz", Point)}, "wrist_pitch": float(Pitch),
            "approach": [round(float(Value), 3) for Value in (Along if Along is not None else np.array([0.0, 0.0, -1.0]))],
            "standoff_cm": Standoff, "hang_cm": round(Hang, 2),
            "side_cm": round(HalfCm + PadClearCm, 2) if Skill != "push" and float(np.linalg.norm(Side)) > 0 else 0.0,
            "lead_cm": round(Lead, 2) if Skill == "push" else 0.0, "solved": Solved, "words": Words(Skill, Standoff)}


def Clearance(Arm: Any, Pose: dict[str, Any], Target: Any, JawFraction: float | None = None, HalfCm: float = NominalHalfCm) -> float | None:
    """How far the hand is from where contact begins at a pre-pose (cm): for a pick or place, its lowest point above the
    target's height; for a push, its leading point short of the object's near side. None where the IK does not reach
    the pre-pose here. What the standoff is meant to be: the tests and the record read it."""
    Target = np.asarray(Target, dtype=float)
    Point = np.array([Pose["point"][Axis] for Axis in "xyz"], dtype=float)
    Angles = Solve(Arm, Point, Pose["wrist_pitch"])
    if Angles is None:
        return None
    if JawFraction is not None:
        Angles = {**Angles, "gripper": float(Arm._ik_angle_from_raw(Arm.servos["gripper"], Arm._fraction_to_raw(Arm.servos["gripper"], JawFraction)))}
    Seen = Hand(Arm, Angles)
    if Seen is None:
        return None
    Tool, _, Corners = Seen
    if Pose["skill"] == "push":
        Along = np.asarray(Pose["approach"], dtype=float)
        return float((Target - Tool) @ Along - HalfCm - ((Corners - Tool) @ Along).max())
    return float(Corners[:, 2].min() - Target[2])
