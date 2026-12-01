"""Open a water bottle with both arms (Aaran's demo, 2026-11-17): the geometry and the sequence, no hardware.

The right arm (camera-calibrated) grasps the bottle with the existing AI/depth grasp pipeline and brings it to the
handover pose: upright, cap up, in front of the cart between the two arms, its jaws GripBelowCapCm below the cap's top,
gripper level. The left arm comes down on the cap from above, wrist pitched straight down, and unscrews it by ratcheting:
close firm, roll RatchetDegrees counter-clockwise seen from above, open, roll back, close again, until the cap comes free
(it lifts, or the twist stops meeting resistance), then lifts it away. Everything here is in the right arm's model
frame (CadKinematics' frame on the right mount) unless a name says Left; the left arm's frame differs by the mounts' pan
offset (CollisionModel.json Mounts, BasketCollision.OtherArmBoxes), which the left mount calibration must confirm.

This module only plans and judges; it moves nothing. BottleDemoRun.py runs the plan through the bridge's own checked
moves, and only once the left arm's mount is touch-calibrated (MountCalibration.py).

THE STANCE THE DEMO RUNS (2026-11-18, PlanStance below; FindHandover above was the first plan). Aaran left the stance to
the agent ("likely a short ~10 cm bottle standing on the desk, right arm steadies, left unscrews straight down"). The CAD
models (soft gripper, the slider limits) rule out every straight-down stance:
- the desk: with the wrist straight down the tool point reaches no higher than z 1 (the wrist flex stops at -100.7 deg),
  and at z 0 no further than Y 22 from the pan axes (Y 27 at z -6), while the desk's front edge is at Y 25.5 (the desk top
  at z -7.0), so a bottle on the desk stands out of reach;
- the basket's floor (z -13.5) is in reach, but the right arm cannot steady a bottle there: no level grip clears the
  basket, and every pitched one puts its 13 cm gripper above the bottle's shoulder, where the left jaws must go;
- held up in the air upright: the right's level grip clears the basket's rim only at z -2 or higher, which puts the cap
  above z 3, out of the straight-down reach.
Steep wrists (80 deg down) reach a cap held up in the air, but there the right's padded gripper (the bridge grows the
other arm's boxes by its peer tolerance) and its basket leave the left no room. What clears, every move put to the
bridge's own planners (TestBottleDemoRun PlanTests): the left wrist 50 deg down (CapPitches: 45, 55, 40, 60 next) and the
bottle TILTED about 40 deg so its axis runs along the left fingers. So:
1. the left arm folds out of the way, its wrist up (LeftRest: the right's moves are checked against it standing there);
2. the right arm picks the bottle up off the desk, fingers square to it (PickPoses: in along the fingers, close firm, up);
3. it holds it up to the left arm, tilted, cap at about (-22, 22, 12) for a 16 cm bottle (HoldPose, PreferredPresent);
4. the left comes down the cap's axis, then ratchets: close firm, both arms squeeze, twist RatchetDegrees about the
   cap's axis (unscrewing), squeeze off, open, back off the cap radially (UntwistClearCm), turn back, in again; until
   the cap rides up its thread or the twist stops meeting resistance (CapFree);
5. it lifts the cap up the axis and folds back, holding it; the right stands the bottle back and lets go.
The twist turns the gripper about the CAP's axis, not the wrist roll's: the jaws close against the fixed finger's pad, so
the cap's axis lies its radius off the roll axis, and a pure roll would swing the cap around (TwistPath). The tilt means
the bottle must be half full or less (empty for the first runs).
"""
from __future__ import annotations

import itertools
import math
import time
from typing import Any

import numpy as np

import BasketCollision as Collision
import CadKinematics as Cad

# The bottle (a 500 ml water bottle; measure the real one and change these): cm.
Bottle = {"DiameterCm": 6.5, "HeightCm": 21.0, "CapDiameterCm": 3.0, "CapHeightCm": 1.4, "NeckDiameterCm": 2.8,
          "ShoulderBelowCapCm": 4.5}  # the body's full width starts this far below the cap's top (the neck and shoulder above)
GripBelowCapCm = 11.0       # the right jaws' centre this far below the cap's top: mid-body, clear of the left gripper
                            # (at 7 cm the two grippers' boxes met in 121 of 172 reachable handovers, TestBottleDemo)
CapGripBelowTopCm = 0.7     # the left jaws' centre this far below the cap's top: the cap's middle
CapApproachCm = 6.0         # the left gripper comes straight down from this far above its cap grip
RatchetDegrees = 150.0      # one twist of the wrist roll
MaxRatchetCycles = 6        # about 1.5 to 2 turns open a water bottle's cap: 4 to 5 twists, one spare
CapFreeLiftCm = 0.35        # the cap (the left tip) rose this much since the first grip: it rides up its thread, free
LoadDropFraction = 0.35     # a twist that met under this share of the first twist's peak roll load: nothing holds it
LiftAwayCm = 8.0
# Where the handover is searched (right model frame, cm): in front of the pan axes, between the two mounts.
HandoverSearch = {"X": np.arange(-30.0, 2.0, 2.0), "Y": np.arange(10.0, 34.0, 3.0), "Z": np.arange(-6.0, 18.0, 2.0)}
# The left wrist's pitch on the cap, steepest first: straight down keeps the roll on the bottle's axis, which the twist
# needs. Measured on the CAD models with the derived left limits (2026-11-17, a 3 cm grid of cap tops X -30..0, Y 10..31,
# Z -6..16 in the right frame, the right jaws 11 cm below the cap): both arms reach 107 handovers, and only 4 clear
# everything (each arm's basket and body, the other arm, the bottle's body), all near X -27..-30, Y 19, Z 4..6 with the left
# wrist at -60 deg; none straight down. So with a 21 cm bottle held in the air the twist would run 30 deg off the
# bottle's axis, at the right arm's reach, with the bottle's bottom 12 cm below the desk's height (the cart clear of
# the desk). Aaran's decision: a shorter bottle, the bottle standing on the desk (cap at about z 3, where straight down
# reaches), or accept the tilt.
LeftPitches = (-90.0, -75.0, -60.0)
# The lowest the bottle's bottom may hang (right model frame z, cm), or None: nothing below it (the cart clear of the desk).
BottleBottomMinZ: float | None = None


def MountShift(FromSide: str = "Right", ToSide: str = "Left") -> np.ndarray:
    """Add this to a point in FromSide's model frame to get it in ToSide's (both mounts face the cart's front)."""
    Mounts = Collision.Model["Mounts"]
    return np.asarray(Mounts[FromSide]["PanCm"], dtype=float) - np.asarray(Mounts[ToSide]["PanCm"], dtype=float)


def Solve(Geometry: dict, Point: np.ndarray, PitchDegrees: float, Limits: dict | None = None) -> dict | None:
    """The arm's joint angles putting its tip at Point with that wrist pitch (degrees, 0 level, -90 straight down), or None."""
    Result = Cad.Solve(Geometry, *map(float, Point), wrist_pitch_deg=PitchDegrees, joint_limits=Limits)
    if not Result or not Result.get("reachable"):
        return None
    if abs(float(Result.get("wrist_pitch_error_deg", 0.0))) > 3.0 or float(Result.get("error_cm", 0.0)) > 0.3:
        return None
    return dict(Result["joint_angles_degrees"])


def HandoverPoses(CapTop: np.ndarray, RightGeometry: dict, LeftGeometry: dict, RightLimits=None, LeftLimits=None,
                  Pitches=None) -> dict | None:
    """The two arms' poses at a handover with the cap's top at CapTop (right frame): the right jaws on the bottle, level;
    the left jaws on the cap, pitched down (the steepest of Pitches it reaches), and above it before the descent. None when
    either cannot reach, or the bottle would hang below BottleBottomMinZ."""
    if BottleBottomMinZ is not None and CapTop[2] - Bottle["HeightCm"] < BottleBottomMinZ:
        return None
    Grip = CapTop - [0.0, 0.0, GripBelowCapCm]
    Right = Solve(RightGeometry, Grip, 0.0, RightLimits)
    if Right is None:
        return None
    Shift = MountShift("Right", "Left")
    CapGrip = CapTop - [0.0, 0.0, CapGripBelowTopCm] + Shift
    for Pitch in Pitches or LeftPitches:
        Left = Solve(LeftGeometry, CapGrip, Pitch, LeftLimits)
        Above = Solve(LeftGeometry, CapGrip + [0.0, 0.0, CapApproachCm], Pitch, LeftLimits)
        if Left is not None and Above is not None:
            return {"cap_top": CapTop.tolist(), "right_grip": Right, "left_cap": Left, "left_above": Above, "left_pitch": Pitch}
    return None


def BottleBoxes(CapTop: np.ndarray) -> dict[str, np.ndarray]:
    """The bottle as axis-aligned boxes (right frame): its body from the shoulder down (a solid to everything), and its cap
    and neck above it (where the left jaws close and straddle: their only allowed contact)."""
    R, CapR, NeckR = Bottle["DiameterCm"] / 2, Bottle["CapDiameterCm"] / 2, Bottle["NeckDiameterCm"] / 2
    CapBottom, Shoulder = CapTop[2] - Bottle["CapHeightCm"], CapTop[2] - Bottle["ShoulderBelowCapCm"]
    Body = np.array([[CapTop[0] - R, CapTop[1] - R, CapTop[2] - Bottle["HeightCm"]], [CapTop[0] + R, CapTop[1] + R, Shoulder]])
    Neck = np.array([[CapTop[0] - NeckR, CapTop[1] - NeckR, Shoulder], [CapTop[0] + NeckR, CapTop[1] + NeckR, CapBottom]])
    Cap = np.array([[CapTop[0] - CapR, CapTop[1] - CapR, CapBottom], [CapTop[0] + CapR, CapTop[1] + CapR, CapTop[2]]])
    return {"body": Body, "neck": Neck, "cap": Cap}


def HandoverClearance(Poses: dict, RightGeometry: dict, LeftGeometry: dict) -> str | None:
    """Why the handover poses would touch where they must not, or None: the two arms' link boxes against each other
    (the left arm's gripper and moving jaw excepted against the cap only), the left arm against the bottle's body, and
    each arm against its own basket and body. The bounded exception of the handover: the left jaws may close on the cap,
    nothing else of either arm may meet the other or the bottle."""
    CapTop = np.asarray(Poses["cap_top"], dtype=float)
    Shift = MountShift("Right", "Left")
    Boxes = BottleBoxes(CapTop)
    RightFrame = {"RobotFrame": {"ControlledArm": "Right"}}
    LeftFrame = {"RobotFrame": {"ControlledArm": "Left"}}
    for Name, Angles in (("left_cap", Poses["left_cap"]), ("left_above", Poses["left_above"])):
        Full = {**{Joint: 0.0 for Joint in Cad.JointNames}, **Angles}
        RightArm = Collision.OtherArmBoxes(RightGeometry, {**{Joint: 0.0 for Joint in Cad.JointNames}, **Poses["right_grip"]},
                                           "Left", "Right", 0.0, "right arm")
        World = Collision.CollisionWorld(LeftGeometry, {**LeftFrame, "OtherArmBoxes": RightArm + [
            {"label": "the bottle", "bounds": (Boxes["body"] + Shift).tolist()}]})
        Reason = World.PoseReason(Full, Tracking=False)
        if Reason:
            return f"{Name}: {Reason}"
    RightWorld = Collision.CollisionWorld(RightGeometry, RightFrame)
    Reason = RightWorld.PoseReason({**{Joint: 0.0 for Joint in Cad.JointNames}, **Poses["right_grip"]}, Tracking=False)
    return f"right_grip: {Reason}" if Reason else None


def FindHandover(RightGeometry: dict, LeftGeometry: dict, RightLimits=None, LeftLimits=None, Search=None) -> dict | None:
    """The handover nearest the middle between the arms that both arms reach and that clears (HandoverPoses,
    HandoverClearance), searched over HandoverSearch; None when there is none."""
    Search = Search or HandoverSearch
    Middle = MountShift("Right", "Left")[0] / 2  # x halfway between the two pan axes
    Points = sorted(itertools.product(Search["X"], Search["Y"], Search["Z"]),
                    key=lambda P: (abs(P[0] - Middle), abs(P[1] - 24.0), abs(P[2] - 6.0)))
    for Point in Points:
        Poses = HandoverPoses(np.array(Point, dtype=float), RightGeometry, LeftGeometry, RightLimits, LeftLimits)
        if Poses is not None and HandoverClearance(Poses, RightGeometry, LeftGeometry) is None:
            return Poses
    return None


def RatchetSteps(Cycles: int = MaxRatchetCycles) -> list[dict[str, Any]]:
    """The left arm's unscrewing, in order: close firm on the cap, twist counter-clockwise seen from above, open, twist
    back, and again; the caller stops at the first twist after which CapFree says it is free. The roll's sign for
    counter-clockwise-from-above with the wrist pointing down is the arm's to confirm (TwistSign)."""
    Steps: list[dict[str, Any]] = []
    for Cycle in range(Cycles):
        Steps += [{"kind": "close", "grip": "firm", "cycle": Cycle},
                  {"kind": "twist", "degrees": RatchetDegrees, "cycle": Cycle, "judge": True},
                  {"kind": "open", "cycle": Cycle},
                  {"kind": "untwist", "degrees": -RatchetDegrees, "cycle": Cycle}]
    return Steps


def CapFree(Twists: list[dict[str, Any]]) -> tuple[bool, str]:
    """Whether the cap is off its thread after the twists so far, each {"peak_load": the roll's peak Present_Load magnitude
    during the twist, "tip_z": the left tip's height after it (cm)}, and why."""
    if not Twists:
        return False, "no twist yet"
    First, Last = Twists[0], Twists[-1]
    Rise = float(Last["tip_z"]) - float(First["tip_z"])
    if Rise >= CapFreeLiftCm:
        return True, f"the cap rose {Rise:.2f} cm on its thread"
    if len(Twists) >= 2 and float(First["peak_load"]) > 0 and float(Last["peak_load"]) < LoadDropFraction * float(First["peak_load"]):
        return True, f"the last twist met {float(Last['peak_load']):.0f} of the first's {float(First['peak_load']):.0f}: nothing holds it"
    return False, f"still held (rise {Rise:.2f} cm, last twist {float(Last['peak_load']):.0f})"


def GripTorqueEstimate(NormalForceN: float, RadiusCm: float, Friction: float = 0.5) -> float:
    """The twist (N m) two jaws pressing NormalForceN each can hold on a cylinder of RadiusCm: 2 mu N r."""
    return 2 * Friction * NormalForceN * RadiusCm / 100.0


# ---------------------------------------------------------------------------------------------------------------------
# THE DEMO'S STANCE (the module's docstring says why): the right arm picks the bottle up off the desk, holds it up to the
# left arm tilted onto the left wrist's axis, the left unscrews the cap and lifts it away, and the right stands the bottle
# back where it was. Every angle here is the arms' IK angles (degrees, CadKinematics), each arm in its own model frame;
# Right and Left are the two controllers (bridge_server.BridgeController / SecondArmController, or any object with their
# arm_geometry, servos, _ik_joint_limits, _ik_angle_from_raw, _ik_raw_from_angle, _contains_raw, _slider_track_pos,
# _fraction_to_raw and _arc_span). A bottle axis ("Axis") is a unit vector from its cap down to its bottom.

# The bottle the demo is planned for: a small water bottle, 16 cm tall with its cap and 6 cm across, on a standard 28 mm
# cap (2026-11-18, every move put to the bridge's checks, the right jaws closed on the body: the right holds it 6.5 cm up
# from its bottom, and shorter bottles put its jaws in the way of the left's twist (14 and 12 cm: no plan); at 18 cm the
# body meets the basket held up). Measure yours and change these (it is planned again). Open
# it once by hand and screw it back finger-tight first: a factory seal's tamper ring takes more twist than the jaws'
# friction holds (GripTorqueEstimate: about 0.4 N m on the cap at the full squeeze).
StandingBottle = {"DiameterCm": 6.0, "HeightCm": 16.0, "CapDiameterCm": 3.0, "CapHeightCm": 1.4, "ShoulderBelowCapCm": 3.0}
PickHeightCm = 6.5          # the right fingertip pads this high above the bottle's bottom (on the desk: above the desk;
                            # at 5.5 the bridge's check of the way in, with its tracking allowance, meets the basket's rim)
PickApproachCm = 6.0        # the right jaws come in along their fingers from this far back, and leave the same way
PickLiftCm = 3.0            # straight up off the desk before the carry, straight down the same way to put it back
CapPitches = (-50.0, -45.0, -55.0, -40.0, -60.0)  # the left wrist on the cap, preferred first (the docstring says why)
TwistStepDegrees = 15.0     # the twist about the cap's axis, as waypoints this far apart
UntwistClearCm = 0.6        # the open left jaws' fixed pad backs off the cap this far (out from its axis, at its height:
                            # the steep reach ends close above the cap) to turn back, then comes in again
UntwistLiftCm = 0.5         # and this far up the cap's axis, away from the right jaws below (the bridge's checks of the
                            # turn back, every pose between its waypoints, met them at the cap's height; 1.0 leaves
                            # the left's reach at most presentations)
CapAboveCm = 1.5            # the open left jaws come down the cap's axis from this far (their tips clear the cap's top)
CapAwayCm = 2.0             # the cap, once free, is lifted this far up its axis (off its thread); a planned route then
                            # takes the arm away
StepCm = 0.5                # straight moves (in, out, up, down) as waypoints at most this far apart: each leg is
                            # certified over every pose between its ends joint by joint (EdgeReason), which strays
                            # further from the line the longer the leg (at 2 cm the way in met the basket's rim)
# The right fingers' lean from square to the bottle toward its bottom (HoldPose), tried in turn: the pads lie flat on the
# body at any lean, and leaning down lifts the gripper and the wrist clear of the basket's rim and floor. The pick and the
# presentation share it (the bottle does not turn in the jaws).
HoldLeans = (0.0,)  # (20 finds no pick whose way in the bridge's leg checks pass, 35 none at all: the approach leaves
                    # the reach; each costs 15 s of the plan's search for nothing)
LeftOpenFraction = 0.55     # the left jaws' opening over the cap, of their travel (0 closed, 1 open)
RightOpenFraction = 0.85    # the right jaws' opening round the body
# Where the right's moving jaw stops on a 6 cm bottle, the squeeze's 120 steps (10 deg) included, as fractions of its
# travel: the left is checked against it at each (the bridge checks it against where it stopped). On the CAD the jaw's
# box reaches 5.3 cm out from the fixed pad at 0.1, 7.5 at 0.2 and 9.4 at 0.3 (the soft fingers bend round the body).
RightJawFractions = (0.1, 0.2, 0.3)
RollMarginDegrees = 10.0    # the twist's wrist roll stays this far inside the roll's slider limits
ClosingToleranceDegrees = 3.0  # a pose's jaws' axis within this of the one asked for (SolveOriented): at a fixed pitch the
                            # fingers turn with the arm's heading, so they stray off a cap's axis as the pad goes round it
OpenToleranceDegrees = 6.0  # the open jaws turning back, the pad 2.1 cm off the cap's axis: 3 found the turn back at one
                            # yaw in 24 (2026-11-18), and the jaws' plane matters nothing while they are open
WaitWristFlexDegrees = 90.0  # the left wrist turned straight up while it waits (LeftRest)
SettleRaw = 3               # the planner's contact checks allow each joint this many steps off the plan (ArmWorld)
RollReachMarginDegrees = 3.0  # every other planned pose's wrist roll this far inside them (a raw outside is clamped
                            # to the arc's end by the conversion: the jaws turned, the pose not the one checked)
# While the left arm works on the cap, the bridge checks it against the right arm (holding the bottle still) grown by
# this on each joint (steps), and stops the left's move if the right moves further (bridge_server PeerTolerances). The
# usual 24 steps grow the right gripper by 3.8 cm on every side, which keeps the left jaws off any cap the right jaws
# hold; 10 steps (0.9 deg) is 1.6 cm, and an arm holding still stays within a few. The gripper keeps 24: its squeeze may
# creep while the cap turns, and it moves only the jaw.
DemoPeerToleranceRaw = {"shoulder_pan": 10, "shoulder_lift": 10, "elbow_flex": 10, "wrist_flex": 10, "wrist_roll": 10,
                        "gripper": 24}
PeerToleranceDegrees = {Joint: Raw * 360 / 4096 for Joint, Raw in DemoPeerToleranceRaw.items()}
DeskFrontEdgeYCm = 25.5     # DepthGeometry.DeskFrontEdgeYCm: the desk's front edge (right frame Y; the frames share Y)
DeskZCm = -7.03             # the desk's top in the right frame (WorkspaceFrame TableZCm -2.3 less the frame offset 4.73)
DeskSlackCm = 1.5           # the bottle stands ON the desk: against the right arm carrying it the desk is taken this much
                            # lower (each leg of the lift is checked over every pose between its ends: at 0.5 the bridge
                            # refuses the first, at 1.0 it passes only from exactly the planned start, SettleRaw)
# Where the right arm holds the bottle up to the left (its cap's top, right frame), searched outward from the preferred.
# (2026-11-18, the CAD models, every move put to the bridge's checks: a 16 cm bottle clears at (-22, 22, 12) with the left
# wrist at -50 deg.)
PresentSearch = {"X": np.arange(-30.0, -7.0, 2.0), "Y": np.arange(12.0, 29.0, 2.0), "Z": np.arange(4.0, 17.0, 2.0)}
PreferredPresent = (-22.0, 22.0, 12.0)
# Where the bottle stands on the desk (its axis, right frame), searched outward from the preferred: the level grip reaches
# no nearer than about 29 cm from the right pan axis, so the bottle stands 35 cm or more from it.
DeskSearch = {"X": np.arange(-30.0, 2.0, 2.0), "Y": np.arange(29.0, 36.0, 1.0)}
PreferredDesk = (-20.0, 30.0)
Zero = {Joint: 0.0 for Joint in Cad.JointNames}
Upright = np.array([0.0, 0.0, -1.0])
JawLinks = ("gripper_link", "moving_jaw_so101_v1_link")


def Unit(Vector) -> np.ndarray:
    Vector = np.asarray(Vector, dtype=float)
    return Vector / max(1e-12, float(np.linalg.norm(Vector)))


def GripperAxes(Geometry: dict, Angles: dict) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """The gripper at Angles, in the model frame: its jaw-closing axis (gripper_link x: the fixed finger's pad faces along
    it, the moving jaw closes against it), the way the fingers point (the tool z), and the tool point (on the fixed pad)."""
    Links, _ = Cad.Forward(Geometry, {**Zero, **Angles})
    Tool = Links[Cad.Model["ToolLink"]]
    return Links["gripper_link"][:3, 0].copy(), Tool[:3, 2].copy(), Tool[:3, 3].copy()


def SolveOriented(Arm, Point, PitchDegrees: float, Closing, Seed: dict | None = None,
                  Tolerance: float = ClosingToleranceDegrees) -> dict | None:
    """Arm's joint angles putting its tool point at Point, the wrist at PitchDegrees and the jaws closing along Closing (a
    unit vector square to the fingers), or None. The four solve joints by IK, then the wrist roll turned until the
    closing axis lies along Closing, and solved again (the tool point sits 0.1 cm off the roll axis). Seed: the angles to
    stay near (the roll is carried on from it, unwrapped, so a path of these turns one way); unseeded, the roll starts
    from the middle of its slider arc (RollMiddle), so it lands inside the arc when any turn of it does."""
    Geometry, Limits = Arm.arm_geometry, Arm._ik_joint_limits()
    Closing, Point = Unit(Closing), np.asarray(Point, dtype=float)
    Seed = dict(Seed or {})
    Roll = float(Seed.get("wrist_roll", RollMiddle(Arm)))
    Angles = None
    for _ in range(4):
        Result = Cad.Solve(Geometry, *map(float, Point), wrist_pitch_deg=PitchDegrees, joint_limits=Limits,
                           initial_angles={**Seed, "wrist_roll": Roll}, preferred_angles={**Seed, "wrist_roll": Roll})
        if not Result or not Result.get("reachable"):
            return None
        Angles = {Joint: float(Value) for Joint, Value in Result["joint_angles_degrees"].items() if Joint != "gripper"}
        Angles["wrist_roll"] = Roll
        Across, _, _ = GripperAxes(Geometry, Angles)
        Quarter, _, _ = GripperAxes(Geometry, {**Angles, "wrist_roll": Roll + 90.0})
        Turn = math.degrees(math.atan2(float(Closing @ Quarter), float(Closing @ Across)))
        if abs(Turn) < 0.2:
            break
        Roll += Turn
        Seed = {**Angles, "wrist_roll": Roll}
    Across, _, Tip = GripperAxes(Geometry, Angles)
    if float(Across @ Closing) < math.cos(math.radians(Tolerance)) or float(np.linalg.norm(Tip - Point)) > 0.3:
        return None
    if abs(Cad.Pitch(Geometry, Angles) - PitchDegrees) > 3.0:
        return None
    return Angles


def RollMiddle(Arm) -> float:
    """The wrist roll's angle at the middle of its slider arc (the arc is about 343 deg; IK angles outside it are no
    position of the servo)."""
    Servo = Arm.servos["wrist_roll"]
    return float(Arm._ik_angle_from_raw(Servo, Arm._fraction_to_raw(Servo, 0.5)))


def RollInside(Arm, Rolls: list[float], Margin: float = RollMarginDegrees, OneWay: bool = True) -> str | None:
    """Why a run of wrist roll angles (a path's, in order) cannot be driven on Arm's roll, or None: every one inside the
    roll's slider arc with Margin to spare, and (OneWay) the track going one way (the servo's position is one turn: a path
    that crossed the arc's gap would turn the long way round)."""
    Servo = Arm.servos["wrist_roll"]
    Span, Spare, Track = Arm._arc_span(Servo), Margin / 360.0 * 4096, []
    for Roll in Rolls:
        Raw = int(Arm._ik_raw_from_angle(Servo, Roll))
        if not Arm._contains_raw(Servo, Raw):
            return f"the wrist roll would leave its limits ({Roll:.0f} deg)"
        Position = float(Arm._slider_track_pos(Servo, Raw))
        if Position < Spare or Position > Span - Spare:
            return f"the wrist roll would come within {Margin:g} deg of its limits ({Roll:.0f} deg)"
        Track.append(Position)
    if not OneWay:
        return None
    Steps = np.diff(Track)
    Steps = Steps[np.abs(Steps) > 0.5]  # a pose that keeps the roll where it was turns it neither way
    if len(Steps) and not (np.all(Steps > 0) or np.all(Steps < 0)):
        return "the wrist roll would not turn one way along the twist"
    return None


def GripperDegrees(Arm, Fraction: float) -> float:
    Servo = Arm.servos["gripper"]
    return float(Arm._ik_angle_from_raw(Servo, Arm._fraction_to_raw(Servo, Fraction)))


def LinkBoxes(Geometry: dict, Angles: dict, Skip=()) -> list[tuple[str, np.ndarray, np.ndarray, np.ndarray]]:
    """Each collision box of the arm at Angles (BasketCollision ArmBoxes, the collar excepted) as (link, centre, rotation,
    half size) in the model frame; links in Skip left out."""
    Links, _ = Cad.Forward(Geometry, {**Zero, **Angles})
    Out = []
    for Box in Collision.Model["ArmBoxes"]:
        if Box["Link"] == "shoulder_link" or Box["Link"] in Skip:
            continue
        Bounds = np.array(Box["BoundsCm"], dtype=float)
        Transform = Links[Box["Link"]]
        Out.append((Box["Link"], Transform[:3, :3] @ Bounds.mean(axis=0) + Transform[:3, 3], Transform[:3, :3],
                    (Bounds[1] - Bounds[0]) / 2))
    return Out


def AxisBasis(Axis) -> tuple[np.ndarray, np.ndarray]:
    """Two unit vectors square to a bottle axis and to each other, the second a quarter turn counter-clockwise from the
    first seen from the cap's side (so a turn from the first toward the second unscrews): yaw 0 and yaw 90."""
    Up = -Unit(Axis)
    First = np.cross(Up, [0.0, 0.0, 1.0])
    First = np.array([1.0, 0.0, 0.0]) if float(np.linalg.norm(First)) < 1e-6 else Unit(First)
    # First is horizontal: for an upright bottle (Up = +z) the yaw is the closing axis' heading from +x.
    if abs(float(Up[2])) > 0.999:
        First = np.array([1.0, 0.0, 0.0])
    return First, Unit(np.cross(Up, First))


def Closing(Axis, Yaw: float) -> np.ndarray:
    First, Second = AxisBasis(Axis)
    return math.cos(math.radians(Yaw)) * First + math.sin(math.radians(Yaw)) * Second


def CylinderBox(Ends, Axis, Radius: float) -> np.ndarray:
    """The axis-aligned bound of a cylinder (its two end centres, its axis, its radius): along each axis the ends' range
    and the end discs' half-extent, Radius * sqrt(1 - a^2)."""
    Ends, Axis = np.asarray(Ends, dtype=float), Unit(Axis)
    Reach = Radius * np.sqrt(np.clip(1.0 - Axis ** 2, 0.0, 1.0))
    return np.array([Ends.min(axis=0) - Reach, Ends.max(axis=0) + Reach])


def BottleBox(CapTop, Axis, Bottle: dict = StandingBottle, FromCm: float = 0.0) -> np.ndarray:
    """The axis-aligned bound of the bottle from FromCm below its cap's top to its bottom (CylinderBox)."""
    CapTop, Axis = np.asarray(CapTop, dtype=float), Unit(Axis)
    return CylinderBox([CapTop + FromCm * Axis, CapTop + Bottle["HeightCm"] * Axis], Axis, Bottle["DiameterCm"] / 2)


def BottleItem(CapTop, Axis, Bottle: dict = StandingBottle, FromCm: float = 0.0, Label: str = "the bottle") -> dict:
    """The bottle from FromCm below its cap's top down, as a solid for CollisionWorld (an OtherArmBoxes entry): the box
    round its cylinder along its axis, and its axis-aligned bound (BottleBox). A tilted bottle's bound alone reaches up
    beside its cap (its shoulder's rim rises R sin(tilt)), where the left jaws go."""
    CapTop, Axis = np.asarray(CapTop, dtype=float), Unit(Axis)
    First, Second = AxisBasis(Axis)
    Length, Radius = Bottle["HeightCm"] - FromCm, Bottle["DiameterCm"] / 2
    return {"label": Label, "bounds": BottleBox(CapTop, Axis, Bottle, FromCm).tolist(),
            "box": {"center": (CapTop + (FromCm + Length / 2) * Axis).tolist(),
                    "rotation": np.column_stack([First, Second, Axis]).tolist(), "half": [Radius, Radius, Length / 2]}}


def DeskBox(DeskZ: float = DeskZCm) -> np.ndarray:
    """The desk as a solid (right frame): its top at DeskZ from its front edge out."""
    return np.array([[-120.0, DeskFrontEdgeYCm, DeskZ - 60.0], [120.0, 160.0, DeskZ]])


def HeldBox(Right, Angles: dict, CapTop, Axis, Bottle: dict = StandingBottle) -> list[list[float]]:
    """The bottle held in the right jaws at Angles as a box in gripper_link's own frame (CollisionWorld's "SceneCarried"
    bounds): its cylinder's ends and its radius about them, so it goes where the gripper goes."""
    Links, _ = Cad.Forward(Right.arm_geometry, {**Zero, **Angles})
    Transform = Links["gripper_link"]
    CapTop, Axis = np.asarray(CapTop, dtype=float), Unit(Axis)
    Ends = (np.array([CapTop, CapTop + Bottle["HeightCm"] * Axis]) - Transform[:3, 3]) @ Transform[:3, :3]
    return CylinderBox(Ends, Axis @ Transform[:3, :3], Bottle["DiameterCm"] / 2).tolist()


def LeanPitch(Toward, Axis, Lean: float) -> float | None:
    """The pitch (radians) of fingers in the arm's plane (its horizontal heading Toward) that lean Lean degrees from square
    to a bottle's Axis toward its bottom (fingers . axis = sin(Lean)), pointing out from the arm; None when none does."""
    A, B = float(Toward @ Axis[:2]), float(Axis[2])
    Size = math.hypot(A, B)
    if Size < 1e-9 or abs(math.sin(math.radians(Lean))) > Size:
        return None
    Phase, Spread = math.atan2(B, A), math.acos(math.sin(math.radians(Lean)) / Size)
    Square = math.atan(-A / B) if abs(B) > 1e-9 else 0.0
    Roots = [Root for Root in ((Phase + Spread), (Phase - Spread)) if math.cos(Root) > 0.05]
    Roots = [math.atan2(math.sin(Root), math.cos(Root)) for Root in Roots]
    return min(Roots, key=lambda Root: abs(Root - (Square - math.radians(Lean))), default=None)


def HoldPose(Right, Grip, Axis, Side: float, Radius: float, Seed: dict | None = None, Lean: float = 0.0):
    """The right arm's hold on a bottle whose axis passes through Grip along Axis: the fingers in the arm's own plane,
    leaning Lean degrees from square to the axis toward the bottle's bottom (the pitch that makes them so), the jaws
    closing square to both (so the pads lie flat on the body whatever the lean), the fixed pad on the body's side Side (+1
    or -1: the bottle sits the same way in the jaws for the same Side and Lean, whatever the tilt). (angles, pitch,
    closing axis, pad) or None."""
    Grip, Axis = np.asarray(Grip, dtype=float), Unit(Axis)
    Pad, Across, Pitch = Grip.copy(), None, 0.0
    for _ in range(3):  # the arm's plane passes through the pad, not the axis: settle it
        Toward = Unit(Pad[:2])
        Pitch = LeanPitch(Toward, Axis, Lean)
        if Pitch is None:
            return None
        Fingers = np.array([math.cos(Pitch) * Toward[0], math.cos(Pitch) * Toward[1], math.sin(Pitch)])
        Across = Side * Unit(np.cross(Axis, Fingers))
        Pad = Grip - Radius * Across
    Angles = SolveOriented(Right, Pad, math.degrees(Pitch), Across, Seed)
    return None if Angles is None else (Angles, math.degrees(Pitch), Across, Pad)


def StraightPath(Arm, Start, End, Pitch: float, Across, Seed: dict,
                 Tolerance: float = ClosingToleranceDegrees) -> list[dict] | None:
    """Poses along the straight line Start..End (tool point), StepCm apart at most, the pitch and the jaws' axis kept;
    Start itself left out. None when one does not solve."""
    Start, End = np.asarray(Start, dtype=float), np.asarray(End, dtype=float)
    Count = max(1, int(math.ceil(float(np.linalg.norm(End - Start)) / StepCm)))
    Out = []
    for Index in range(1, Count + 1):
        Pose = SolveOriented(Arm, Start + (End - Start) * Index / Count, Pitch, Across, Seed, Tolerance)
        if Pose is None:
            return None
        Out.append(Pose)
        Seed = Pose
    return Out


def LeftRest(Right) -> dict[str, float]:
    """Where the left arm waits while the right picks the bottle up, holds it up and puts it back, and where it goes back
    to with the cap (the runner takes it there first): the right arm's Home mirrored (its pan turned the other way: IK
    angles of the left arm), the wrist turned up (WaitWristFlexDegrees). Folded so, the whole arm stays within 13 cm of the
    pan axis in front (the bottle is held up at 19 cm and more). Not the left's own Home: that is wherever it was set
    (unset, the zero pose: the arm stretched out in front, through the bottle), and the right's Home mirrored points its
    jaws forward into the bottle held up."""
    Rest = {Name: float(Right._ik_angle_from_raw(Servo, Right.home_preset.get(Name, Servo.present_raw)))
            for Name, Servo in Right.servos.items()}
    Rest["shoulder_pan"] = -Rest["shoulder_pan"]
    Rest["wrist_flex"] = WaitWristFlexDegrees
    return Rest


def RestPeers(Right, Left) -> list[dict]:
    """The left arm at rest (LeftRest) as the bridge checks the right's moves against it: its boxes grown by the usual
    peer tolerance (bridge_server PeerTolerances)."""
    Degrees = {Name: Raw * 360 / 4096 for Name, Raw in Right.PeerTolerances().items()}
    return Collision.OtherArmBoxes(Left.arm_geometry, LeftRest(Right), "Right", "Left", Degrees, "left arm")


def ArmWorld(Arm, Boxes: list, Carried=None):
    """The bridge's own collision world for Arm (ArmFrame: its mount's basket, body and rearward limit, the workspace's
    settings) with Boxes as OtherArmBoxes (the other arm where the plan has it, the demo's solids) and Carried in its jaws
    (SceneCarried): what CollisionFrame gives the bridge's checks while the demo runs."""
    Frame = Arm.ArmFrame()
    if Boxes:
        Frame["OtherArmBoxes"] = list(Boxes)
    if Carried is not None:
        Frame["SceneCarried"] = {"bounds": Carried, "label": "the bottle"}
    World = Collision.CollisionWorld(Arm.arm_geometry, Frame)
    # Contact checked over every pose within SettleRaw of the planned on each joint, where the bridge checks the exact
    # ones: each move starts where the arm settled (a step or two off, and a raw step is 0.09 deg), not where it was
    # planned, and a plan with no margin is refused for that (2026-11-18: the lift, 0.04 deg off, met the desk).
    World.ContactSlack = max(float(getattr(World, "ContactSlack", 0.0)), SettleRaw * 360 / 4096)
    return World


def LegsReason(World, Poses: list[dict], Gripper: float, From: dict | None = None) -> str | None:
    """Why the bridge would refuse a waypoint route through Poses (from From, else from the first), as PlanWaypointRoute
    certifies its stages (CertifyRoutePath): each leg by EdgeReason (every pose the route monitor accepts along it); the
    leading legs, until one passes in full, may use the start pose's own measured clearance (StartRelief: the jaws in
    round the bottle, a bottle lifted off the desk start within the tracking allowance of it). None when all clear."""
    Run = ([From] if From is not None else []) + list(Poses)
    Angles = [np.array([float({**Pose, "gripper": Gripper}[Name]) for Name in Collision.Names]) for Pose in Run]
    try:
        Relief = World.StartRelief(Angles[0])
    except ValueError as Refused:
        return str(Refused)
    for Index in range(1, len(Angles)):
        Reason = World.EdgeReason(Angles[Index - 1], Angles[Index])
        if Reason is None:
            Relief = None
        elif Relief is not None:
            Reason = World.EdgeReason(Angles[Index - 1], Angles[Index], Relief=Relief)
        if Reason:
            return f"{Reason} (leg {Index} of {len(Angles) - 1})"
    return None


def RightReason(Right, Poses: list[dict], Open: float, Solids: list, Held=None, Bottle=None, Peers=None,
                Legs: bool = False, From: dict | None = None) -> str | None:
    """Why any of the right arm's poses (jaws at Open degrees) has its wrist roll off the servo's arc, meets its basket or
    body, a solid (the desk), the left arm (Peers: OtherArmBoxes entries), or with a bottle held (Held: HeldBox) carries
    it into one; or, the bottle standing free (Bottle: its box), meets it with any link but its jaws; or (Legs) the
    bridge would refuse the waypoint route through them (LegsReason, from From). The bridge's own checks (its tracking
    allowance on). None when every pose clears."""
    Reason = RollInside(Right, [Pose["wrist_roll"] for Pose in Poses], RollReachMarginDegrees, OneWay=False)
    if Reason:
        return Reason
    World = ArmWorld(Right, [{"label": Label, "bounds": Box.tolist()} for Label, Box in Solids] + list(Peers or []), Held)
    for Pose in Poses:
        Full = {**Pose, "gripper": Open}
        Reason = World.PoseReason(Full)
        if Reason:
            return Reason
        if Bottle is not None:
            for Link, Middle, Turn, Half in LinkBoxes(Right.arm_geometry, Full, JawLinks):
                if Collision.BoxesOverlap(Middle, Turn, Half, Bottle):
                    return f"its {Link.replace('_', ' ')} meets the bottle"
    if Legs:
        return LegsReason(World, Poses, Open, From)
    return None


def PickPoses(Right, Side: float, Bottle: dict = StandingBottle, DeskZ: float = DeskZCm, Spots=None,
              Lean: float = 0.0, Peers=None) -> dict | None:
    """Where the bottle stands on the desk for the right arm to pick it up with the fixed pad on side Side, the fingers
    Lean degrees down from level (HoldPose), and the poses: the approach (PickApproachCm back along the fingers, jaws
    open), the hold, the path in, the path up off the desk (PickLiftCm) and the lifted pose. The first desk spot that
    clears (the left arm at rest too: Peers, RestPeers), outward from PreferredDesk; None for none."""
    Radius = Bottle["DiameterCm"] / 2
    Open = GripperDegrees(Right, RightOpenFraction)
    Desk = DeskBox(DeskZ)
    if Spots is None:
        Spots = sorted(itertools.product(DeskSearch["X"], DeskSearch["Y"]),
                       key=lambda P: math.hypot(P[0] - PreferredDesk[0], P[1] - PreferredDesk[1]))
    for X, Y in Spots:
        CapTop = np.array([float(X), float(Y), DeskZ + Bottle["HeightCm"]])
        Hold = HoldPose(Right, CapTop + (Bottle["HeightCm"] - PickHeightCm) * Upright, Upright, Side, Radius, Lean=Lean)
        if Hold is None:
            continue
        Angles, Pitch, Across, Pad = Hold
        _, Fingers, _ = GripperAxes(Right.arm_geometry, Angles)
        Back = Pad - PickApproachCm * Fingers
        Approach = SolveOriented(Right, Back, Pitch, Across, Angles)
        In = StraightPath(Right, Back, Pad, Pitch, Across, Approach) if Approach else None
        Up = StraightPath(Right, Pad, Pad + [0.0, 0.0, PickLiftCm], Pitch, Across, Angles)
        if Approach is None or In is None or Up is None:
            continue
        Held = HeldBox(Right, Angles, CapTop, Upright, Bottle)
        Standing = BottleBox(CapTop, Upright, Bottle)
        # (Lifting off, the bottle starts on the desk: the desk's top is taken half a centimetre lower for it.)
        # (Each run checked leg by leg too, as the bridge certifies the waypoint routes: in, and up from the hold.)
        if (RightReason(Right, [Approach] + In, Open, [("the desk", Desk)], Bottle=Standing, Peers=Peers, Legs=True)
                or RightReason(Right, Up, Open, [("the desk", DeskBox(DeskZ - DeskSlackCm))], Held=Held, Peers=Peers,
                               Legs=True, From=Angles)):
            continue
        return {"spot_cm": [float(X), float(Y)], "cap_top_cm": CapTop.tolist(), "side": Side, "lean": Lean, "pitch": Pitch,
                "closing": Across.tolist(), "approach": Approach, "in": In, "hold": Angles, "up": Up, "held_box": Held}
    return None


def TwistPath(Left, Centre, Axis, Pitch: float, Yaw: float, Degrees: float, Seed: dict | None = None,
              Lift: float = 0.0, Clear: float = 0.0, Tolerance: float = ClosingToleranceDegrees) -> list[dict] | None:
    """The left arm turning its jaws Degrees about the cap's axis (counter-clockwise seen from the cap's side when
    positive: unscrewing), the fingers along the axis, from closing yaw Yaw (AxisBasis): one pose every TwistStepDegrees,
    the fixed pad always the cap's radius off the axis, so the cap turns in place. Centre: the cap's middle (left frame);
    Lift: cm back up the axis from it; Clear: cm further out from the axis (the open jaws turning back); Tolerance: how far
    the jaws' axis may stray (SolveOriented). None when a pose does not solve."""
    Steps = max(1, int(math.ceil(abs(Degrees) / TwistStepDegrees)))
    Radius, Axis = StandingBottle["CapDiameterCm"] / 2, Unit(Axis)
    Out = []
    for Index in range(Steps + 1):
        Across = Closing(Axis, Yaw + Degrees * Index / Steps)
        Pose = SolveOriented(Left, np.asarray(Centre, dtype=float) - (Radius + Clear) * Across - Lift * Axis, Pitch, Across, Seed,
                             Tolerance)
        if Pose is None:
            return None
        Out.append(Pose)
        Seed = Pose
    return Out


def CapPoses(Left, Centre, Axis, Pitch: float, Yaw: float) -> dict | None:
    """The left arm's whole part from closing yaw Yaw (left frame): above the cap (CapAboveCm up its axis), the descent,
    the twist, the way back with the jaws open (the fixed pad UntwistClearCm off the cap, turned back, in again) and the
    lift away (CapAwayCm up the axis)
    from the twist's end. None when any pose fails."""
    Radius, Axis, Centre = StandingBottle["CapDiameterCm"] / 2, Unit(Axis), np.asarray(Centre, dtype=float)
    Start, End = Closing(Axis, Yaw), Closing(Axis, Yaw + RatchetDegrees)
    Pad, EndPad = Centre - Radius * Start, Centre - Radius * End
    Grip = SolveOriented(Left, Pad, Pitch, Start)
    if Grip is None:
        return None
    Above = SolveOriented(Left, Pad - CapAboveCm * Axis, Pitch, Start, Grip)
    Twist = TwistPath(Left, Centre, Axis, Pitch, Yaw, RatchetDegrees, Grip)
    if Above is None or Twist is None:
        return None
    Descent = StraightPath(Left, Pad - CapAboveCm * Axis, Pad, Pitch, Start, Above)
    # (The jaws open, turning back: their axis may stray further from the cap's yaw, OpenToleranceDegrees.)
    Rise = StraightPath(Left, EndPad, EndPad - UntwistClearCm * End - UntwistLiftCm * Axis, Pitch, End, Twist[-1],
                        OpenToleranceDegrees)
    Back = TwistPath(Left, Centre, Axis, Pitch, Yaw + RatchetDegrees, -RatchetDegrees, Rise[-1], Clear=UntwistClearCm,
                     Lift=UntwistLiftCm, Tolerance=OpenToleranceDegrees) if Rise else None
    Down = StraightPath(Left, Pad - UntwistClearCm * Start - UntwistLiftCm * Axis, Pad, Pitch, Start, Back[-1],
                        OpenToleranceDegrees) if Back else None
    Away = StraightPath(Left, EndPad, EndPad - CapAwayCm * Axis, Pitch, End, Twist[-1])
    if None in (Descent, Rise, Back, Down, Away):
        return None
    return {"yaw": Yaw, "pitch": Pitch, "above": Above, "descent": Descent, "twist": Twist,
            "untwist": Rise + Back[1:] + Down, "away": Away}


def YawTries(Yaw: float) -> list[float]:
    """The closing yaws to try, ChooseYaw's first, then outward from it a step at a time each way, 90 deg at most: the
    roll arc holds a sweep starting anywhere in about 175 deg, and the reach takes only some of those (2026-11-18, the
    live roll limits put the arc's middle 180 deg from the committed ones')."""
    Out = [Yaw % 360.0]
    for Step in range(1, int(90 / TwistStepDegrees) + 1):
        Out += [(Yaw + Step * TwistStepDegrees) % 360.0, (Yaw - Step * TwistStepDegrees) % 360.0]
    return Out


def ChooseYaw(Left, Centre, Axis, Pitch: float) -> tuple[float | None, str]:
    """The closing yaw the twist starts from: the one whose roll sweep (RatchetDegrees, one way) sits in the middle of the
    left wrist roll's slider arc. Two solves give it: about the fingers, the roll turns the yaw one for one."""
    Radius = StandingBottle["CapDiameterCm"] / 2
    Rolls = {}
    for Yaw in (0.0, 90.0):
        Across = Closing(Axis, Yaw)
        Pose = SolveOriented(Left, np.asarray(Centre, dtype=float) - Radius * Across, Pitch, Across)
        if Pose is None:
            return None, f"the left arm cannot reach the cap at pitch {Pitch:.0f}"
        Rolls[Yaw] = Pose["wrist_roll"]
    Sign = 1.0 if ((Rolls[90.0] - Rolls[0.0] + 180.0) % 360.0) - 180.0 > 0 else -1.0  # roll degrees per degree of yaw
    Middle = RollMiddle(Left)
    # The sweep's middle (yaw Y + RatchetDegrees / 2) at the arc's middle, with roll(Y) = Rolls[0] + Sign * Y.
    Yaw = ((Middle - Rolls[0.0]) * Sign - RatchetDegrees / 2) % 360.0
    return round(Yaw / TwistStepDegrees) * TwistStepDegrees % 360.0, f"the roll turns {Sign:+.0f} deg per deg of yaw"


class Frames:
    """The right model frame to the left's: the CAD's mounts (MountShift), or the left mount's touch calibration
    (MountCalibration.Fit: a turn about the vertical and an offset)."""

    def __init__(Self, Fit: dict | None = None):
        Self.Shift = MountShift("Right", "Left")
        Self.Fit = Fit if Fit and Fit.get("ok") else None
        Yaw = math.radians(Self.Fit["yaw_deg"]) if Self.Fit else 0.0
        Self.Rotation = np.array([[math.cos(Yaw), -math.sin(Yaw), 0.0], [math.sin(Yaw), math.cos(Yaw), 0.0], [0.0, 0.0, 1.0]])
        Self.Offset = np.asarray(Self.Fit["offset_cm"], dtype=float) if Self.Fit else np.zeros(3)

    def Point(Self, Right) -> np.ndarray:
        return Self.Rotation @ (np.asarray(Right, dtype=float) + Self.Shift) + Self.Offset

    def Vector(Self, Right) -> np.ndarray:
        return Self.Rotation @ np.asarray(Right, dtype=float)

    def RightVector(Self, Left) -> np.ndarray:
        return Self.Rotation.T @ np.asarray(Left, dtype=float)

    def Box(Self, Bounds) -> np.ndarray:
        Corners = np.array(list(itertools.product(*zip(Bounds[0], Bounds[1]))))
        Moved = np.array([Self.Point(Corner) for Corner in Corners])
        return np.array([Moved.min(axis=0), Moved.max(axis=0)])

    def Item(Self, Item: dict) -> dict:
        """A solid (an OtherArmBoxes entry, right frame: BottleItem, the desk) in the left frame."""
        Out = {"label": Item["label"], "bounds": Self.Box(np.asarray(Item["bounds"], dtype=float)).tolist()}
        if Item.get("box"):
            Out["box"] = {"center": Self.Point(Item["box"]["center"]).tolist(),
                          "rotation": (Self.Rotation @ np.asarray(Item["box"]["rotation"], dtype=float)).tolist(),
                          "half": list(Item["box"]["half"])}
        return Out


def LeftReason(Left, Right, Poses: dict, RightAngles: dict, Solids: list, Mount: Frames) -> str | None:
    """Why any of the left arm's poses would meet the right arm (holding the bottle up, its boxes grown as the bridge grows
    them), a solid (OtherArmBoxes entries, right frame: the bottle's body, BottleItem; the desk), its own basket or body,
    or the bridge would refuse a waypoint route through them (LegsReason: the descent from above, the twist, the turn back
    and the lift away from the twist's end); None when none does. Every pose with the jaws open, the widest they are."""
    Open = GripperDegrees(Left, LeftOpenFraction)
    # The right's moving jaw wherever it stops on the bottle (unknown until it closes): RightJawFractions.
    Jaws = [GripperDegrees(Right, Fraction) for Fraction in RightJawFractions]
    RightBoxes = Collision.OtherArmBoxes(Right.arm_geometry, {**RightAngles, "gripper": Jaws[-1]}, "Left", "Right",
                                         PeerToleranceDegrees, "right arm")
    for Jaw in Jaws[:-1]:
        RightBoxes += [Box for Box in Collision.OtherArmBoxes(Right.arm_geometry, {**RightAngles, "gripper": Jaw}, "Left", "Right",
                                                              PeerToleranceDegrees, "right arm") if "moving jaw" in Box["label"]]
    World = ArmWorld(Left, RightBoxes + [Mount.Item(Solid) for Solid in Solids])
    Runs = {Name: Poses[Name] if isinstance(Poses[Name], list) else [Poses[Name]] for Name in ("above", "descent", "twist", "untwist", "away")}
    for Name, Run in Runs.items():
        Reason = RollInside(Left, [Pose["wrist_roll"] for Pose in Run], RollReachMarginDegrees, OneWay=False)
        if Reason:
            return f"left {Name}: {Reason}"
        for Pose in Run:
            Reason = World.PoseReason({**Pose, "gripper": Open})
            if Reason:
                return f"left {Name}: {Reason}"
    for Name, From in (("descent", Poses["above"]), ("twist", None), ("untwist", Poses["twist"][-1]), ("away", Poses["twist"][-1])):
        Reason = LegsReason(World, Runs[Name], Open, From)
        if Reason:
            return f"left {Name}: {Reason}"
    return None


def PlanStance(Right, Left, Fit: dict | None = None, Bottle: dict = StandingBottle, DeskZ: float = DeskZCm,
               Deadline: float | None = None, Presents=None) -> tuple[dict | None, str]:
    """The demo's plan, or None and why: where the bottle stands on the desk and how the right arm picks it up
    (PickPoses), where it holds it up to the left arm and tilted how (the left wrist's axis at a pitch of CapPitches), and
    every pose of the left arm on the cap (CapPoses). The presentations are tried outward from PreferredPresent (Presents:
    [(x, y, z)] cap tops instead) until one clears; Deadline: a time.monotonic() to give up at. Fit: the left mount's touch
    calibration (MountCalibration.Fit), else the CAD's mounts. The right's moves are checked against the left at its
    waiting pose (LeftRest), the left's against the right holding the bottle up; every pose and every waypoint leg as the
    bridge will check it (ArmWorld, LegsReason), with SettleRaw to spare."""
    Mount = Frames(Fit)
    Radius = Bottle["DiameterCm"] / 2
    OpenRight = GripperDegrees(Right, RightOpenFraction)
    Desk = DeskBox(DeskZ)
    Reason = ArmWorld(Left, []).PoseReason(LeftRest(Right))
    if Reason:
        return None, f"the left arm's waiting pose (the right's Home mirrored, the wrist up): {Reason}"
    Rest = RestPeers(Right, Left)
    Picks = {(Side, Lean): PickPoses(Right, Side, Bottle, DeskZ, Lean=Lean, Peers=Rest) for Lean in HoldLeans for Side in (1.0, -1.0)}
    if not any(Picks.values()):
        return None, "the right arm cannot pick the bottle up anywhere on the desk in reach"
    if Presents is None:
        Grid = sorted(itertools.product(PresentSearch["X"], PresentSearch["Y"], PresentSearch["Z"]),
                      key=lambda P: math.dist(P, PreferredPresent))
        Presents = [PreferredPresent] + [tuple(map(float, P)) for P in Grid]
    Why = "no presentation tried"
    for Pitch in CapPitches:
        for X, Y, Z in Presents:
            if Deadline is not None and time.monotonic() > Deadline:
                return None, f"no plan found in time (the last: {Why})"
            CapTop = np.array([X, Y, Z])
            Where = f"cap at ({X:.0f}, {Y:.0f}, {Z:.1f}), left {Pitch:.0f} deg"
            # The left wrist at the cap fixes the bottle's axis: its fingers' way (left frame, then the right's).
            Base = Solve(Left.arm_geometry, Mount.Point(CapTop - [0.0, 0.0, CapGripBelowTopCm]), Pitch, Left._ik_joint_limits())
            if Base is None:
                Why = f"{Where}: the left arm cannot reach it"
                continue
            AxisLeft = Unit(GripperAxes(Left.arm_geometry, Base)[1])
            Axis = Unit(Mount.RightVector(AxisLeft))
            Body = BottleItem(CapTop, Axis, Bottle, Bottle["ShoulderBelowCapCm"])
            Whole = BottleItem(CapTop, Axis, Bottle)["box"]
            Check = Collision.CollisionWorld(Right.arm_geometry, {"RobotFrame": {"ControlledArm": "Right"},
                                                                  "OtherArmBoxes": [{"label": "the desk", "bounds": Desk.tolist()}]})
            Reason = Check.ObstacleReason(np.array(Whole["center"]), np.array(Whole["rotation"]), np.array(Whole["half"]))
            if Reason:
                Why = f"{Where}: the bottle would meet the {Reason}"
                continue
            for (Side, Lean), Pick in Picks.items():
                if Pick is None:
                    continue
                Hold = HoldPose(Right, CapTop + (Bottle["HeightCm"] - PickHeightCm) * Axis, Axis, Side, Radius, Pick["up"][-1], Lean)
                if Hold is None:
                    Why = f"{Where}: the right arm cannot hold it there"
                    continue
                Present = Hold[0]
                Reason = RightReason(Right, [Present], OpenRight, [("the desk", Desk)], Held=Pick["held_box"], Peers=Rest)
                if Reason:
                    Why = f"{Where}: the right arm holding it there: {Reason}"
                    continue
                Centre = Mount.Point(CapTop) + CapGripBelowTopCm * AxisLeft
                Yaw, Note = ChooseYaw(Left, Centre, AxisLeft, Pitch)
                if Yaw is None:
                    Why = f"{Where}: {Note}"
                    continue
                for Try in YawTries(Yaw):
                    Poses = CapPoses(Left, Centre, AxisLeft, Pitch, Try)
                    if Poses is None:
                        Why = f"{Where}: the left arm cannot turn the cap from yaw {Try:.0f}"
                        continue
                    Problem = (RollInside(Left, [Pose["wrist_roll"] for Pose in Poses["twist"]])
                               or LeftReason(Left, Right, Poses, Present, [Body, {"label": "the desk", "bounds": Desk.tolist()}], Mount))
                    if Problem:
                        Why = f"{Where}, yaw {Try:.0f}: {Problem}"
                        continue
                    return {"bottle": dict(Bottle), "desk_z_cm": DeskZ, "fit": Mount.Fit is not None, "pick": Pick,
                            "present": {"cap_top_cm": CapTop.tolist(), "axis": Axis.tolist(), "tilt_deg": round(math.degrees(
                                math.acos(min(1.0, -float(Axis[2])))), 1), "pitch": Hold[1], "hold": Present},
                            "left": Poses, "left_rest": LeftRest(Right), "cap_centre_left_cm": Centre.tolist(), "axis_left": AxisLeft.tolist(),
                            "right_open": RightOpenFraction, "left_open": LeftOpenFraction}, \
                        f"the bottle at ({Pick['spot_cm'][0]:.0f}, {Pick['spot_cm'][1]:.0f}) on the desk; {Where}"
    return None, Why
