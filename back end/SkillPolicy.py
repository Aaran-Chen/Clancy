"""Where a learned skill (a vision-language-action policy, VLA) plugs into Clancy: the interface, the gate every
proposal must pass, the units a policy speaks, and the skills themselves (the "Qwen + Skills" framework,
SkillRunner.py; Settings > AI framework, off by default).

The rule a skill lives under, the same as the spatial stage (SpatialGrounding.py): it only PROPOSES. A proposal is
a short chunk of joint goals for one arm. It passes this module's gate first (CheckChunk: known arm, every goal inside
the arm's own joint limits, small steps, a bounded chunk and travel, the tool point inside the skill workspace box, a
confident policy on input it has seen the like of), then goes to the bridge the way every motion does
(SendJointMotion through waypoints: route certification against the basket, the body, the floor and the other arm,
motor protection, the route monitor, a lower speed cap, Stop and the emergency stop), never to the servos directly.
A chunk that fails anything is dropped and control goes back to Qwen (SkillRunner).

The VLA is one of two policies (Policies; Settings > AI framework picks which, and the page sends it with each start):
  "smolvla"  SmolVLA (lerobot/smolvla_base, Apache-2.0, about 450M parameters) fine-tuned on open SO-100/SO-101 LeRobot
             datasets (training/TrainSmolVla.py): "Clancy + SmolVLA", the stored framework value "skills".
  "pi05"     pi0.5 (Physical Intelligence's pi05 in LeRobot's port, lerobot/pi05_base, about 4B parameters, Gemma terms)
             with a LoRA fine-tune on the same data (training/TrainPi05.py): "Clancy + π0.5", the framework value "pi05".
Each runs in its own Python (TrainingCache\\venv-vla, lerobot and torch) as a localhost server (SkillPolicyServer.py
--policy, one port each: PolicyUrls); the bridge's Python never imports lerobot. A VlaSkill here is the client of the
one it was made for. Both speak the same units (ToPolicy/FromPolicy) and pass the same gate: nothing in this file is
looser for either. The hardware sign-off is per policy and per checkpoint (PolicyFingerprint, SignOffPathFor): signing
off SmolVLA never signs off pi0.5, and a checkpoint that is not fine-tuned (the pi0.5 base) cannot be signed off at
all (PolicyTrained), so it only ever runs dry.

  class MySkill(NotAvailable):        # or implement SkillPolicy directly
      Name = "my_skill"
      def Ready(Self): return True, ""
      def Propose(Self, Seen): return SkillProposal(Name, "right", [{...joint: raw...}], Hz=10.0)
"""

from __future__ import annotations

import base64
import hashlib
import json
import math
import os
import threading
import time
import urllib.error
import urllib.request
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Protocol

import numpy as np

import SkillTargetView

Root = Path(__file__).resolve().parent
Joints = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
ArmJoints = Joints[:5]
# Per joint between two goals of a chunk (about 5 degrees). A VLA chunk is cut before a later goal that jumps further
# (Truncate: the arm looks again sooner; the fast open-data sets jump in 33-41% of their recorded chunks, the slow ones
# in under 5%), and CheckChunk refuses any chunk that still carries a jump.
MaxStepRaw = 60
MaxChunk = 50            # goals in one proposal: it must come back and look again
MinHz, MaxHz = 1.0, 30.0
# A skill's moves run at this share of full speed at most, whatever the throttle says (the bridge's SpeedCap): slower
# than the 18% default, and above ContactStop's 10% only a little.
SpeedCapPercent = 12
# The first goal of a chunk may be this far from where the arm stands (about 20 degrees): the open data's actions are
# the leader arm's, which runs ahead of the follower (2026-11-18, every frame of the open sets: lead p50 3-6 degrees,
# p99 12-29; at 10.5 degrees four SO-101 sets would refuse 11-33% of chunks, at 20 degrees 0-8%). The bridge plans the
# route from where the arm stands at the skill speed cap (20 degrees take about 0.6 s), so this is a plausibility
# check, not the speed the arm moves at: a chunk that starts far from the arm (a units mix-up) is still refused.
FirstStepRaw = 228
# One chunk may carry any joint this far in all (raw steps, about 35 degrees); a VLA chunk that goes further is cut
# there (Truncate: the arm looks again sooner), and CheckChunk refuses any chunk still past it.
MaxChunkTravelRaw = 400
# Below this the policy is unsure (its samples disagree): the chunk is dropped.
ConfidenceFloor = 0.35  # demo band-aid 2026-11-20 (was 0.5; 06:57 chunk 5 handed back at 0.44)
# A joint this many of the training set's standard deviations from its mean is input the policy has not seen.
StateZMax = 4.0
# The camera frame a chunk is proposed from may be at most this old (s).
# 2026-11-19: 1.0 dropped every first chunk (the policy's round trip alone is ~0.7 s with the 27B on the GPU). The arm
# moves at the 12% speed cap and every goal is still route-checked against the live arm, so an older frame only
# makes the policy less sharp, not unsafe.
FrameMaxAgeS = 5.0   # Aaran 2026-11-22: 3 s dropped a pi0.5 chunk at 3.2 s ("WAY to causious")
# Of the policy's 30 Hz actions, how many run before it looks again, and every how many one becomes a goal (1: every
# one, so the gate's step check is at the policy's own 30 Hz; SkillRunner.Thin then merges them into fewer waypoints).
ExecuteActions = 24
WaypointEvery = 1
# The policy's chunk is smoothed over this many actions (a moving average in its own units) before it becomes goals:
# its samples wobble from action to action (2026-11-18, 1275 steps in: p90 4-8 degrees per action on most joints and
# 11-13 on the wrist roll, against 0-4 in the recorded data), so the 5.3 degree step rule cut chunks after about 1
# action; smoothed, 10-14 of 24 run. The gate checks the smoothed goals, which are what is sent: a real jump is still cut.
SmoothActions = 5
# A gripper goal that differs from where the jaws are by more than this share of their travel is its own move.
GripperMoveFraction = 0.08
# What the policy is shown of System 2's target (SkillTargetView.py; Aaran 2026-11-19: SmolVLA missed objects with only a
# flat image and a sentence): on, the frame it gets has the target's 3D box and a crosshair drawn in through the camera
# calibration, its words say so and give the point ("... (outlined in green) at X 10.6, Y 33.2, Z -2.0 cm."), and each
# call's frame and words are kept (recording/skills/, the app's Skills strip). Off: the raw frame and the plain sentence.
AnnotateTarget = True

# The policies System 1 can be. The default is the one a start without a "policy" gets (a page from before pi0.5).
Policies = ("smolvla", "pi05")
DefaultPolicy = "smolvla"
PolicyLabels = {"smolvla": "SmolVLA", "pi05": "π0.5"}
PolicyModels = {"smolvla": "SmolVLA (lerobot/smolvla_base), fine-tuned on open SO-100/SO-101 data",
                "pi05": "π0.5 (lerobot/pi05_base), LoRA fine-tuned on open SO-100/SO-101 data"}
PolicyUrl = os.environ.get("SO101_SKILL_POLICY_URL", "http://127.0.0.1:8766")
PolicyUrls = {"smolvla": PolicyUrl, "pi05": os.environ.get("SO101_PI05_POLICY_URL", "http://127.0.0.1:8767")}
PolicyTimeoutS = 15.0   # Aaran 2026-11-22: pi0.5 timed out at 5 s beside qwen on a full GPU (warm calls take ~0.3 s, a cold or contended one 2-6 s)
UnitsPath = Root / "SkillUnits.json"
WorkspacePath = Root / "SkillWorkspace.json"
SignOffPath = Root / "SkillSignOff.json"     # Aaran's hardware sign-off (git-ignored): without it, dry runs only
SignOffPaths = {"smolvla": SignOffPath, "pi05": Root / "SkillSignOffPi05.json"}   # one per policy, each git-ignored
SignOffPhrase = "I have a hand on Stop"


def NormalizePolicy(Value: Any) -> str | None:
    """The policy a command names: none named is the default (SmolVLA, what "skills" always meant); a name that is not
    one of Policies is None, and the caller refuses it rather than run another policy than the one asked for."""
    if Value is None or Value == "":
        return DefaultPolicy
    return Value if isinstance(Value, str) and Value in Policies else None


def SignOffPathFor(Policy: str) -> Path:
    return SignOffPaths[Policy]


@dataclass
class Observation:
    """What a skill sees: the colour view (H x W x 3, RGB), its aligned depth (mm, or None), every arm's present
    servo positions (raw steps by joint), the task's words, and when (unix s). Jpeg: the frame as the camera encoded
    it (what goes to the policy server); Target: the grounded 3D point and its grid point, when System 2 gave one.
    Camera: the calibration that puts Target in the frame ({"model", "intrinsics"}); Chunk: the run's count of this call."""
    Rgb: np.ndarray | None
    DepthMm: np.ndarray | None
    State: dict[str, dict[str, int]]
    Task: str
    Time: float
    Jpeg: bytes | None = None
    Target: dict[str, Any] | None = None
    FrameTime: float | None = None
    Camera: dict[str, Any] | None = None
    Chunk: int | None = None


@dataclass
class SkillProposal:
    """A chunk of joint goals for one arm (raw servo steps by joint, at Hz), and whether the skill thinks it is done.
    Problems: what the skill itself found wrong while making it (units out of range, an unsure policy, unseen input):
    the gate refuses a proposal with any."""
    Skill: str
    Arm: str
    Goals: list[dict[str, int]]
    Hz: float = 10.0
    Done: bool = False
    Confidence: float | None = None
    Note: str = ""
    Extra: dict[str, Any] = field(default_factory=dict)
    Problems: list[str] = field(default_factory=list)


class SkillPolicy(Protocol):
    Name: str
    Description: str

    def Ready(Self) -> tuple[bool, str]:
        """(usable now, why not)."""
        ...

    def Propose(Self, Seen: Observation) -> SkillProposal:
        """The next chunk. Never sends anything: the caller gates it (CheckChunk) and hands it to the bridge."""
        ...


class NotAvailable:
    """A skill that is named but not built: never ready, proposes nothing."""
    Name = "not_available"
    Description = ""
    Model = ""
    Why = "not built yet"
    Kind = "none"

    def Ready(Self) -> tuple[bool, str]:
        return False, Self.Why

    def Propose(Self, Seen: Observation) -> SkillProposal:
        raise RuntimeError(f"{Self.Name} is not available: {Self.Why}")


class UnscrewCap(NotAvailable):
    Name = "unscrew_cap"
    Description = "Twist a bottle's cap off while the other arm holds the bottle (the bottle demo's twist)."
    Model = "SmolVLA (lerobot/smolvla_base), fine-tuned"
    Why = ("not built: needs a fine-tune with Clancy's own successful twists (lerobot is installed in its own venv now); "
           "the bottle demo runs it scripted meanwhile, see training/README.md")


class HandOver(NotAvailable):
    Name = "hand_over"
    Description = "Pass the held object from one arm to the other."
    Model = "SmolVLA, two arms (round 2: armnet bimanual SO-101 data)"
    Why = "not built: no two-arm policy yet; the planner path does it"


# --- units: Clancy's raw servo steps <-> the policy's (LeRobot SO-101: -100..100 per arm joint, gripper 0..100)

def LoadUnits(Path_: Path = UnitsPath) -> dict[str, Any]:
    return json.loads(Path_.read_text(encoding="utf-8"))


def ToPolicy(Arm: Any, Raw: dict[str, int], Table: dict[str, Any]) -> list[float]:
    """An arm's raw positions in the policy's units: the bridge's IK angle (degrees, zero at the CAD zero pose) per arm
    joint through Table's sign, zero and scale; the gripper's share of its travel (0 closed) times 100."""
    Out = []
    for Joint in Joints:
        Servo = Arm.servos[Joint]
        Map = Table["joints"][Joint]
        if Joint == "gripper":
            Out.append(float(Map.get("scale", 100.0)) * float(Arm._raw_to_track_fraction(Servo, Raw[Joint])) + float(Map.get("zero", 0.0)))
        else:
            Angle = float(Arm._ik_angle_from_raw(Servo, Raw[Joint]))
            Out.append(float(Map["sign"]) * (Angle - float(Map["zero_deg"])) * float(Map["units_per_deg"]) + float(Map.get("zero_units", 0.0)))
    return Out


# A policy goal at most this far past a joint limit is trimmed to the limit; further, the gate refuses the chunk.
LimitTrimDeg = 3.0


def FromPolicy(Arm: Any, Values: list[float] | np.ndarray, Table: dict[str, Any]) -> tuple[dict[str, int], list[str]]:
    """One action of the policy as raw goals for Arm, and what lies outside the arm's own limits: a goal within
    LimitTrimDeg past a limit is trimmed to it; one further is reported, and the gate refuses it."""
    Goal, Problems = {}, []
    for Joint, Value in zip(Joints, Values):
        Servo = Arm.servos[Joint]
        Map = Table["joints"][Joint]
        Value = float(Value)
        if not math.isfinite(Value):
            Problems.append(f"{Joint}: the policy gave {Value}")
            Goal[Joint] = int(Servo.present_raw)
            continue
        if Joint == "gripper":
            Fraction = (Value - float(Map.get("zero", 0.0))) / float(Map.get("scale", 100.0))
            # The jaws' own travel: a goal a little past either end is the policy's way of saying open or shut.
            Goal[Joint] = int(Arm._fraction_to_raw(Servo, min(1.0, max(0.0, Fraction))))
            continue
        Angle = float(Map["zero_deg"]) + (Value - float(Map.get("zero_units", 0.0))) / (float(Map["units_per_deg"]) * float(Map["sign"]))
        Ends = sorted((float(Arm._ik_angle_from_raw(Servo, Servo.range_min)), float(Arm._ik_angle_from_raw(Servo, Servo.range_max))))
        if not (Ends[0] <= Angle <= Ends[1]):
            Nearest = min(max(Angle, Ends[0]), Ends[1])
            if abs(Angle - Nearest) <= LimitTrimDeg:
                # 2026-11-18: an arm resting against a limit (the folded elbow at -89.8) got every first chunk dropped
                # for goals 0.9 deg past it, so Qwen + Skills always handed back to Base. A goal this close is trimmed
                # to the limit: it stays inside the arm's own limits.
                Angle = Nearest
            else:
                Problems.append(f"{Joint} to {Angle:.1f} deg, outside its limits {Ends[0]:.1f}..{Ends[1]:.1f}")
        Goal[Joint] = int(Arm._ik_raw_from_angle(Servo, Angle))
    return Goal, Problems


# --- the workspace box: the tool point of every goal must lie in it (the arm's own frame, cm)

def LoadWorkspace(Path_: Path = WorkspacePath) -> dict[str, Any]:
    return json.loads(Path_.read_text(encoding="utf-8"))


def TipOf(Arm: Any, Goal: dict[str, int]) -> np.ndarray:
    import arm_geometry
    Angles = {Joint: float(Arm._ik_angle_from_raw(Arm.servos[Joint], Raw)) for Joint, Raw in Goal.items() if Joint in ArmJoints}
    Present = {Joint: float(Arm._ik_angle_from_raw(Arm.servos[Joint], Arm.servos[Joint].present_raw)) for Joint in ArmJoints}
    Tip = arm_geometry.forward_tip_position(Arm.arm_geometry, {**Present, **Angles})
    return np.array([Tip["x"], Tip["y"], Tip["z"]], dtype=float)


FloorSlackCm = 2.5


def OutsideWorkspace(Tip: np.ndarray, Box: dict[str, Any]) -> str | None:
    for Axis, Value in zip("xyz", Tip):
        Low, High = Box[Axis]
        # Demo band-aid (Aaran 2026-11-20 "just put the tip on the table"): a pick may press 2.5 cm below the floor
        # bound (06:16:11 chunk 11 handed back at z -1.1 against -1); the bridge's own floor and protection still hold.
        Low = Low - FloorSlackCm if Axis == "z" else Low
        if not (Low <= Value <= High):
            return f"the tool point's {Axis} {Value:.1f} cm is outside the skill workspace {Low:g}..{High:g} cm"
    Reach = float(np.hypot(Tip[0], Tip[1]))
    if Reach > float(Box["reach"]):
        return f"the tool point is {Reach:.1f} cm out, past the skill workspace's {Box['reach']:g} cm"
    return None


# --- the gate

def CheckProposal(Proposal: SkillProposal, Limits: dict[str, dict[str, tuple[int, int]]],
                  Present: dict[str, dict[str, int]]) -> list[str]:
    """Why a proposal must not go on to the bridge ([] when it may), against plain (raw min, max) limits that do not
    wrap. Present: each arm's present positions, where the chunk starts from. The bridge uses CheckChunk, which asks
    the arm itself (its limits wrap through 4095, its arc direction). Passing either is not permission to move: the
    bridge's own checks still decide."""
    Problems = []
    if Proposal.Arm not in Limits or Proposal.Arm not in Present:
        return [f'unknown arm "{Proposal.Arm}"']
    if not Proposal.Goals:
        return ["no goals"]
    if len(Proposal.Goals) > MaxChunk:
        Problems.append(f"{len(Proposal.Goals)} goals in one chunk (at most {MaxChunk})")
    if not (MinHz <= float(Proposal.Hz) <= MaxHz):
        Problems.append(f"{Proposal.Hz} Hz (from {MinHz:g} to {MaxHz:g})")
    Previous = Present[Proposal.Arm]
    for Number, Goal in enumerate(Proposal.Goals):
        Unknown = set(Goal) - set(Joints)
        if Unknown:
            Problems.append(f"goal {Number}: unknown joints {sorted(Unknown)}")
            break
        for Joint, Value in Goal.items():
            Low, High = Limits[Proposal.Arm].get(Joint, (0, 4095))
            if not isinstance(Value, (int, np.integer)) or isinstance(Value, bool) or not (Low <= int(Value) <= High):
                Problems.append(f"goal {Number}: {Joint} {Value} outside {Low}..{High}")
            elif Joint in Previous and abs(int(Value) - int(Previous[Joint])) > MaxStepRaw:
                Problems.append(f"goal {Number}: {Joint} jumps {abs(int(Value) - int(Previous[Joint]))} steps (at most {MaxStepRaw})")
        Previous = {**Previous, **{Joint: int(Value) for Joint, Value in Goal.items() if isinstance(Value, (int, np.integer))}}
        if len(Problems) >= 5:
            break
    return Problems


def CheckChunk(Proposal: SkillProposal, Arm: Any, Workspace: dict[str, Any] | None = None,
               Now: float | None = None) -> list[str]:
    """Why a proposal for Arm (the bridge's controller of the arm it names) must not go on to the bridge ([] when it
    may): what the skill found itself (Problems), the policy's confidence, the frame's age, the chunk's shape, every
    goal inside the arm's own limits (they wrap), each step and the whole chunk's travel small, and every goal's tool
    point inside the workspace box. Passing is not permission to move: the bridge's route checks still decide."""
    Problems = list(Proposal.Problems[:5])
    if Proposal.Confidence is not None and not (Proposal.Confidence >= ConfidenceFloor):
        Problems.append(f"the policy is unsure (confidence {Proposal.Confidence:.2f}, at least {ConfidenceFloor} asked)")
    Seen = Proposal.Extra.get("frame_time")
    if Seen is not None and (Now if Now is not None else time.time()) - float(Seen) > FrameMaxAgeS:
        Problems.append(f"the camera frame was {(Now or time.time()) - float(Seen):.1f} s old (at most {FrameMaxAgeS:g} s)")
    if not Proposal.Goals:
        return Problems + ["no goals"]
    if len(Proposal.Goals) > MaxChunk:
        Problems.append(f"{len(Proposal.Goals)} goals in one chunk (at most {MaxChunk})")
    if not (MinHz <= float(Proposal.Hz) <= MaxHz):
        Problems.append(f"{Proposal.Hz} Hz (from {MinHz:g} to {MaxHz:g})")
    Track = lambda Joint, Raw: float(Arm._slider_track_pos(Arm.servos[Joint], int(Raw)))
    Present = {Joint: int(Servo.present_raw) for Joint, Servo in Arm.servos.items() if Joint in Joints}
    Previous, Travel = dict(Present), {Joint: 0.0 for Joint in Joints}
    for Number, Goal in enumerate(Proposal.Goals):
        Unknown = set(Goal) - set(Joints)
        if Unknown:
            Problems.append(f"goal {Number}: unknown joints {sorted(Unknown)}")
            break
        for Joint, Value in Goal.items():
            if not isinstance(Value, (int, np.integer)) or isinstance(Value, bool):
                Problems.append(f"goal {Number}: {Joint} {Value!r} is not a whole servo step")
                continue
            Servo = Arm.servos[Joint]
            if not Arm._contains_raw(Servo, int(Value)):
                Problems.append(f"goal {Number}: {Joint} {Value} outside its limits ({Servo.range_min}..{Servo.range_max})")
                continue
            Step = abs(Track(Joint, Value) - Track(Joint, Previous[Joint]))
            Allowed = FirstStepRaw if Number == 0 else MaxStepRaw
            if Joint != "gripper" and Step > Allowed:
                Problems.append(f"goal {Number}: {Joint} jumps {Step:.0f} steps (at most {Allowed})")
            Travel[Joint] += Step
            Previous[Joint] = int(Value)
        if len(Problems) >= 5:
            break
    for Joint in ArmJoints:
        if Travel[Joint] > MaxChunkTravelRaw:
            Problems.append(f"{Joint} travels {Travel[Joint]:.0f} steps in one chunk (at most {MaxChunkTravelRaw})")
    if Workspace is not None and not Problems:
        Box = Workspace.get(getattr(Arm, "MountSide", lambda: "Right")(), Workspace.get("default"))
        for Number, Goal in enumerate(Proposal.Goals):
            Why = OutsideWorkspace(TipOf(Arm, Goal), Box)
            if Why:
                Problems.append(f"goal {Number}: {Why}")
                break
    return Problems


def SmoothChunk(Actions: np.ndarray, Width: int) -> np.ndarray:
    """A centred moving average over Width actions per joint (the ends repeat the first and last action), same shape."""
    Actions = np.asarray(Actions, dtype=float)
    if Width <= 1 or len(Actions) < 2:
        return Actions
    Half = Width // 2
    Padded = np.concatenate([np.repeat(Actions[:1], Half, 0), Actions, np.repeat(Actions[-1:], Half, 0)])
    Kernel = np.ones(2 * Half + 1) / (2 * Half + 1)
    return np.stack([np.convolve(Padded[:, Joint], Kernel, mode="valid") for Joint in range(Actions.shape[1])], 1)


def Truncate(Goals: list[dict[str, int]], Arm: Any) -> list[dict[str, int]]:
    """The chunk's goals up to where any arm joint's travel from where it stands would pass MaxChunkTravelRaw, or a
    later goal would jump more than MaxStepRaw from the one before (at least the first goal: CheckChunk judges it)."""
    Track = lambda Joint, Raw: float(Arm._slider_track_pos(Arm.servos[Joint], int(Raw)))
    Previous = {Joint: int(Arm.servos[Joint].present_raw) for Joint in ArmJoints}
    Travel = dict.fromkeys(ArmJoints, 0.0)
    for Number, Goal in enumerate(Goals):
        Jump = 0.0
        for Joint in ArmJoints:
            if Joint in Goal:
                Step = abs(Track(Joint, Goal[Joint]) - Track(Joint, Previous[Joint]))
                Travel[Joint] += Step
                Jump = max(Jump, Step)
                Previous[Joint] = int(Goal[Joint])
        if Number and (max(Travel.values()) > MaxChunkTravelRaw or Jump > MaxStepRaw):
            return Goals[:Number]
    return Goals


# --- the hardware sign-off: without it a skill only runs dry (plans and checks, sends nothing)

def PolicyFingerprint(Health: dict[str, Any] | None, Policy: str = DefaultPolicy) -> str:
    """What the sign-off is tied to: the policy and its checkpoint (its hash, from the server's /health). SmolVLA's is
    the bare hash, as its sign-offs were always written; any other policy's carries its name, so the same hash under
    two policies is two fingerprints and a sign-off for one is never a sign-off for the other."""
    Sha = str((Health or {}).get("checkpoint_sha") or "")
    if not Sha:
        return ""
    return Sha if Policy == DefaultPolicy else f"{Policy}:{Sha}"


def PolicyTrained(Health: dict[str, Any] | None, Policy: str = DefaultPolicy) -> tuple[bool, str]:
    """(the running checkpoint is a fine-tuned one, why not). The server says so in /health ("trained": false with a
    "note", for the pi0.5 base checkpoint or a smoke test's); a server that says nothing is one from before the flag,
    SmolVLA's, which only ever loaded fine-tuned runs."""
    if Health is not None and Health.get("trained") is False:
        Label = PolicyLabels.get(Policy, Policy)
        return False, str(Health.get("note") or f"the {Label} checkpoint is not trained yet") + ": dry runs only"
    return True, ""


def SignOffState(Policy: str, Health: dict[str, Any] | None, Why: str = "", Path_: Path | None = None) -> tuple[bool, str]:
    """(the arm may move under Policy's running checkpoint, why not): its server up, the checkpoint a fine-tuned one,
    and Aaran's sign-off for exactly this policy and checkpoint."""
    if Health is None:
        return False, Why or "the policy server is not running"
    Trained, Note = PolicyTrained(Health, Policy)
    if not Trained:
        return False, Note
    return SignedOff(PolicyFingerprint(Health, Policy), Path_ or SignOffPathFor(Policy))


def TakeSignOff(Policy: str, Health: dict[str, Any] | None, Phrase: str, Path_: Path | None = None) -> tuple[bool, str]:
    """Aaran's typed sign-off for Policy's running checkpoint; refused for a checkpoint that is not fine-tuned."""
    Trained, Note = PolicyTrained(Health, Policy)
    if not Trained:
        return False, f"Not signed off: {Note}"
    return SignOff(PolicyFingerprint(Health, Policy), Phrase, Path_ or SignOffPathFor(Policy), Policy)


def SignedOff(Fingerprint: str, Path_: Path = SignOffPath) -> tuple[bool, str]:
    """(the arm may move under this checkpoint, why not)."""
    try:
        Flag = json.loads(Path_.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return False, "no hardware sign-off yet: skills run dry (plan and check, nothing sent)"
    except (OSError, ValueError) as Exc:
        return False, f"the sign-off file is unreadable ({Exc}): skills run dry"
    if Flag.get("phrase") != SignOffPhrase or Flag.get("by") != "Aaran":
        return False, "the sign-off file is not Aaran's: skills run dry"
    if not Fingerprint or Flag.get("checkpoint_sha") != Fingerprint:
        return False, "the sign-off was for another checkpoint: sign off again for this one (skills run dry until then)"
    return True, ""


def SignOff(Fingerprint: str, Phrase: str, Path_: Path = SignOffPath, Policy: str = DefaultPolicy) -> tuple[bool, str]:
    """Aaran's sign-off for this checkpoint (the bridge takes it from this PC only, typed)."""
    if Phrase.strip() != SignOffPhrase:
        return False, f'Type "{SignOffPhrase}" exactly to sign off'
    if not Fingerprint:
        return False, "No policy is running to sign off for: start SkillPolicyServer.py first"
    Path_.write_text(json.dumps({"by": "Aaran", "phrase": SignOffPhrase, "checkpoint_sha": Fingerprint, "policy": Policy,
                                 "at": time.strftime("%Y-%m-%dT%H:%M:%S")}, indent=1), encoding="utf-8")
    return True, f"Signed off: {PolicyLabels.get(Policy, Policy)} skills may move the arm under this checkpoint, at the skill speed cap"


def WithdrawSignOff(Path_: Path = SignOffPath) -> tuple[bool, str]:
    try:
        Path_.unlink()
    except FileNotFoundError:
        pass
    return True, "Sign-off withdrawn: skills run dry"


# --- the VLA client

def PolicyRequest(Path_: str, Payload: dict[str, Any] | None = None, TimeoutS: float = PolicyTimeoutS,
                  Url: str | None = None) -> dict[str, Any]:
    Base = (Url or PolicyUrl).rstrip("/")
    Data = None if Payload is None else json.dumps(Payload).encode("utf-8")
    Request = urllib.request.Request(Base + Path_, data=Data, headers={"Content-Type": "application/json"},
                                     method="GET" if Data is None else "POST")
    with urllib.request.urlopen(Request, timeout=TimeoutS) as Reply:
        return json.loads(Reply.read())


class PolicyServer:
    """The localhost policy server (SkillPolicyServer.py). Its health is cached and refreshed off the caller's thread
    (the bridge's state goes out many times a second, and a closed localhost port takes about 2 s to refuse on
    Windows); Wait asks now (the sign-off, a run's start)."""

    def __init__(Self, Url: str | None = None, Ask: Callable[..., dict[str, Any]] = PolicyRequest, Model: str | None = None):
        Self.Url = Url
        Self.Ask = Ask
        # The policy this server must be (its /health "model"): another policy answering on this port is not ready, so
        # a SmolVLA server started on pi0.5's port never stands in for pi0.5. None: any (a test's stub).
        Self.Model = Model
        Self.Last: tuple[float, dict[str, Any] | None, str] = (-1e9, None, "checking the policy server")
        Self.Refreshing = threading.Lock()

    def Refresh(Self) -> None:
        try:
            Health, Why = Self.Ask("/health", None, 3.0, Self.Url), ""
            if not Health.get("ok"):
                Health, Why = None, str(Health.get("error") or "the policy server is not ready")
            elif Self.Model and Health.get("model") != Self.Model:
                Health, Why = None, (f"the policy server at {Self.Url or PolicyUrl} runs {Health.get('model') or 'another policy'}, not "
                                     f"{Self.Model}: start the {PolicyLabels.get(Self.Model, Self.Model)} policy server there")
        except (urllib.error.URLError, OSError, ValueError) as Exc:
            Other = Self.Model in PolicyLabels and Self.Model != DefaultPolicy
            Health, Why = None, (f"start the {PolicyLabels[Self.Model] + ' ' if Other else ''}skill policy server (SkillPolicyServer.py"
                                 f"{' --policy ' + Self.Model if Other else ''}; {Self.Url or PolicyUrl}: {Exc})")
        Self.Last = (time.monotonic(), Health, Why)

    def Health(Self, MaxAgeS: float = 5.0, Wait: bool = False) -> tuple[dict[str, Any] | None, str]:
        At, Health, Why = Self.Last
        if time.monotonic() - At < MaxAgeS:
            return Health, Why
        if Wait:
            with Self.Refreshing:
                Self.Refresh()
            return Self.Last[1], Self.Last[2]
        if Self.Refreshing.acquire(blocking=False):
            def Background():
                try:
                    Self.Refresh()
                finally:
                    Self.Refreshing.release()
            threading.Thread(target=Background, name="skill-policy-health", daemon=True).start()
        return Health, Why

    def Act(Self, Payload: dict[str, Any]) -> dict[str, Any]:
        return Self.Ask("/act", Payload, PolicyTimeoutS, Self.Url)


Servers = {Name: PolicyServer(PolicyUrls[Name], Model=Name) for Name in Policies}
Server = Servers[DefaultPolicy]


class VlaSkill:
    """A skill the fine-tuned VLA runs: the task's words (with the grounded target, when System 2 gave one), the colour
    frame and the arm's state in the policy's units go to the policy server; the action chunk that comes back is
    turned into raw goals (FromPolicy) and thinned to waypoints, with what looked wrong in Problems."""
    Kind = "vla"

    def __init__(Self, Name: str, Description: str, Words: str, Policy: PolicyServer | None = None, Which: str = DefaultPolicy):
        Self.Name, Self.Description, Self.Words = Name, Description, Words
        Self.Policy = Policy or Servers[Which]
        Self.Which = Which       # which of Policies proposes for this skill
        Self.Model = PolicyModels[Which]
        Self.Units: dict[str, Any] | None = None
        Self.Arm: Any = None   # the controller the next proposal is for (SkillRunner sets it)
        Self.ArmName = "right"

    def Ready(Self) -> tuple[bool, str]:
        Health, Why = Self.Policy.Health(Wait=True)
        return (Health is not None), Why

    def TaskText(Self, Seen: Observation) -> str:
        Text = Self.Words.format(object=(Seen.Target or {}).get("phrase") or Seen.Task)
        return Text

    def Propose(Self, Seen: Observation) -> SkillProposal:
        if Self.Arm is None:
            raise RuntimeError("no arm given to the skill")
        Units = Self.Units if Self.Units is not None else LoadUnits()
        State = ToPolicy(Self.Arm, Seen.State[Self.ArmName], Units)
        if Seen.Jpeg is None:
            return SkillProposal(Self.Name, Self.ArmName, [], Problems=["no camera frame"])
        Text, Jpeg = Self.TaskText(Seen), Seen.Jpeg
        if AnnotateTarget:
            Sent = SkillTargetView.Prepare(Self.Words, Seen)
            Text, Jpeg = Sent.Text, Sent.Jpeg
            SkillTargetView.Keep(Sent, Self.Name, Self.ArmName, Seen.Chunk, Seen.Target)
        Reply = Self.Policy.Act({"skill": Self.Name, "task": Text, "state": State,
                                 "image_jpeg": base64.b64encode(Jpeg).decode("ascii"), "samples": 3})
        if not Reply.get("ok"):
            return SkillProposal(Self.Name, Self.ArmName, [], Problems=[f"the policy server: {Reply.get('error') or 'failed'}"])
        Actions = np.asarray(Reply.get("actions") or [], dtype=float)
        Problems = []
        if Actions.ndim != 2 or Actions.shape[1] != len(Joints) or len(Actions) == 0:
            return SkillProposal(Self.Name, Self.ArmName, [], Problems=[f"the policy's actions have shape {Actions.shape}"])
        Actions = SmoothChunk(Actions, SmoothActions)
        Ood = Reply.get("ood") or {}
        if float(Ood.get("state_z", 0.0)) > StateZMax:
            Problems.append(f"the arm's state is {float(Ood['state_z']):.1f} standard deviations from what the policy was trained on")
        if Ood.get("image"):
            Problems.append(f"the camera frame looks unlike the training data ({Ood['image']})")
        Used = Actions[:ExecuteActions]
        Picked = list(range(WaypointEvery - 1, len(Used), WaypointEvery))
        if not Picked or Picked[-1] != len(Used) - 1:
            Picked.append(len(Used) - 1)
        Goals, Outside = [], []
        for Index in Picked:
            Goal, Why = FromPolicy(Self.Arm, Used[Index], Units)
            Goals.append(Goal)
            Outside.append([f"action {Index}: {Each}" for Each in Why])
        Kept = Truncate(Goals, Self.Arm)
        Problems += [Each for Whys in Outside[:len(Kept)] for Each in Whys]
        Hz = float(Reply.get("fps", 30)) / WaypointEvery
        return SkillProposal(Self.Name, Self.ArmName, Kept, Hz=min(MaxHz, max(MinHz, Hz)), Confidence=Reply.get("confidence"),
                             Note=f"{len(Used)} of {len(Actions)} actions, {len(Kept)} goals ({len(Goals) - len(Kept)} cut at the travel or step limit)",
                             Extra={"infer_ms": Reply.get("infer_ms"), "spread": Reply.get("spread"), "frame_time": Seen.FrameTime,
                                    "checkpoint_sha": Reply.get("checkpoint_sha"), "policy": Self.Which, "ood": Ood or None},
                             Problems=Problems[:5])


class GripperSkill:
    """A scripted skill: the jaws open or shut (one move_servo, its own checked move)."""
    Kind = "scripted"
    Model = "scripted"

    def __init__(Self, Name: str, Description: str, Fraction: float):
        Self.Name, Self.Description, Self.Fraction = Name, Description, Fraction

    def Ready(Self) -> tuple[bool, str]:
        return True, ""


def SkillSet(Which: str) -> dict[str, Any]:
    """The skills as one policy runs them: the same names, words and scripted jaws; only whose server proposes differs."""
    return {
        "pick": VlaSkill("pick", "Pick up the named object and lift it.", "Pick up the {object}.", Which=Which),
        "place": VlaSkill("place", "Put the held object down at the named place.", "Place the object {object}.", Which=Which),
        "push": VlaSkill("push", "Push the named object a short way.", "Push the {object}.", Which=Which),
        "open_gripper": GripperSkill("open_gripper", "Open the jaws.", 0.85),
        "close_gripper": GripperSkill("close_gripper", "Close the jaws (on what is between them).", 0.0),
        HandOver.Name: HandOver(),
        UnscrewCap.Name: UnscrewCap(),
    }


SkillSets: dict[str, dict[str, Any]] = {Name: SkillSet(Name) for Name in Policies}
Skills: dict[str, Any] = SkillSets[DefaultPolicy]


def Describe(Policy: str = DefaultPolicy) -> list[dict[str, Any]]:
    Out = []
    for Name, Skill in SkillSets[Policy].items():
        Ready, Why = Skill.Ready()
        Out.append({"name": Name, "description": Skill.Description, "model": getattr(Skill, "Model", ""),
                    "kind": getattr(Skill, "Kind", ""), "ready": Ready, "why": Why})
    return Out


def Sha(Data: bytes) -> str:
    return hashlib.sha256(Data).hexdigest()[:16]
