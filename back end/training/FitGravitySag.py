"""Fits the bridge's gravity feedforward (bridge_server.GravitySagDegPerNcm) from the arm's recorded rests.

Every right-arm snapshot the bridge recorded in back end/captures/<date>/recording/bridge_events.jsonl with a hold_rearm
or hold_settled event carries every joint's present and target raw; route_timing.jsonl's stream flights end with every
joint at rest on its position hold. Each pitch joint (shoulder_lift, elbow_flex, wrist_flex) resting on its hold there is
one sample: its sag (present - target, in IK degrees) against gravity's torque on it at that pose
(bridge_server.GravityTorques over bridge_server.GravityPointMasses). The fit is least squares through the origin per joint:
sag_deg = K * torque_Ncm. Samples: the event's own joint (rests that re-armed or settled), the other pitch joints at rest in
the same snapshot, and the last frame of each stream flight. Raw to IK degrees uses today's calibration (read only).

  python FitGravitySag.py [--since 2026-11-07]   prints n, K and the residual (raw steps) before and after, per source
"""
from __future__ import annotations

import argparse
import glob
import json
import os
import sys
from pathlib import Path

import numpy as np

Here = Path(__file__).resolve().parent
sys.path.insert(0, str(Here.parent))
os.environ.setdefault("SO101_DEPTH_CAMERA", "0")
os.environ.setdefault("SO101_RECORDER", "0")

import bridge_server as Bridge  # noqa: E402

PitchJoints = tuple(Bridge.GravityJointLinks)
ArmJoints = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex")


def Wrap(Value: int) -> int:
    return (int(Value) + Bridge.RESOLUTION // 2) % Bridge.RESOLUTION - Bridge.RESOLUTION // 2


class Model:
    def __init__(Self) -> None:
        Self.Controller = Bridge.BridgeController()

    def DegreesPerRaw(Self, Name: str) -> float:
        Servo = Self.Controller.servos[Name]
        return 360.0 / Bridge.RESOLUTION * Self.Controller._servo_sign(Name) * (-1 if Servo.arc_inverted else 1)

    def Sample(Self, Present: dict[str, int], Target: dict[str, int], Joint: str) -> tuple[float, float]:
        """(gravity torque N cm, sag IK degrees) of Joint at the pose Present."""
        Angles = {Name: Self.Controller._ik_angle_from_raw(Self.Controller.servos[Name], Raw) for Name, Raw in Present.items()}
        Torque = Bridge.GravityTorques(Self.Controller.arm_geometry, Angles)[Joint]
        return Torque, Wrap(Present[Joint] - Target[Joint]) * Self.DegreesPerRaw(Joint)


def Samples(Root: Path, Since: str, Fit: Model) -> list[tuple[str, str, str, float, float]]:
    """(source, date, joint, torque, sag_deg) for every rest found."""
    Band = Bridge.HOLD_SETTLED_BAND_RAW
    Out = []
    for File in sorted(glob.glob(str(Root / "*" / "recording" / "bridge_events.jsonl"))):
        Date = Path(File).parent.parent.name
        if Date < Since:
            continue
        for Line in open(File, encoding="utf-8"):
            if '"hold_' not in Line:
                continue
            try:
                Event = json.loads(Line)
            except ValueError:
                continue
            Details = Event.get("details") or {}
            Servos = Details.get("servos")
            if (Event.get("kind") not in ("hold_rearm", "hold_settled") or Event.get("arm") or not isinstance(Servos, dict)
                    or not all(Name in Servos for Name in Bridge.MOTOR_NAMES) or Details.get("calibration_active")
                    or Details.get("torque") is False):
                continue
            Own = Event.get("joint")
            # The arm at rest: no other arm joint streaming or more than the tolerance off its target.
            if any(Servos[Name]["command_raw"] is not None
                   and abs(Wrap(Servos[Name]["present_raw"] - Servos[Name]["target_raw"])) > Bridge.SLIDER_GOAL_TOLERANCE_RAW
                   for Name in ArmJoints if Name != Own):
                continue
            Present = {Name: Servos[Name]["present_raw"] for Name in Bridge.MOTOR_NAMES}
            Target = {Name: Servos[Name]["target_raw"] for Name in Bridge.MOTOR_NAMES}
            for Joint in PitchJoints:
                if abs(Wrap(Present[Joint] - Target[Joint])) > Band:
                    continue
                if Joint == Own:
                    Out.append((Event["kind"], Date, Joint, *Fit.Sample(Present, Target, Joint)))
                elif Servos[Joint]["command_raw"] is None:
                    Out.append(("at_rest", Date, Joint, *Fit.Sample(Present, Target, Joint)))
    for File in sorted(glob.glob(str(Root / "*" / "recording" / "route_timing.jsonl"))):
        Date = Path(File).parent.parent.name
        if Date < Since:
            continue
        for Line in open(File, encoding="utf-8"):
            try:
                Entry = json.loads(Line)
            except ValueError:
                continue
            if Entry.get("route_flight") != "stream" or Entry.get("calibration") or Entry.get("arm") or not Entry.get("frames"):
                continue
            Joints, Last = Entry.get("joints") or list(Bridge.MOTOR_NAMES), Entry["frames"][-1][2]
            Present = dict(zip(Joints, Last))
            Target = Entry["waypoints_raw"][-1]
            if not all(Name in Present and Name in Target for Name in Bridge.MOTOR_NAMES):
                continue
            for Joint in PitchJoints:
                if abs(Wrap(Present[Joint] - Target[Joint])) <= Band:
                    Out.append(("stream_last_frame", Date, Joint, *Fit.Sample(Present, Target, Joint)))
    return Out


def Report(Rows, K: dict[str, float], Fit: Model, Label: str) -> None:
    for Joint in PitchJoints:
        Data = np.array([(T, S) for _, _, J, T, S in Rows if J == Joint])
        if not len(Data):
            print(f"  {Label} {Joint}: no samples")
            continue
        Steps = 1 / abs(Fit.DegreesPerRaw(Joint))
        Before = float(np.sqrt(np.mean(Data[:, 1] ** 2))) * Steps
        After = float(np.sqrt(np.mean((Data[:, 1] - K[Joint] * Data[:, 0]) ** 2))) * Steps
        Mean = float(np.mean(np.abs(Data[:, 1]))) * Steps
        MeanAfter = float(np.mean(np.abs(Data[:, 1] - K[Joint] * Data[:, 0]))) * Steps
        print(f"  {Label} {Joint}: n {len(Data)}, rms {Before:.2f} -> {After:.2f} steps, mean |sag| {Mean:.2f} -> "
              f"{MeanAfter:.2f} steps, torque {Data[:, 0].min():.1f}..{Data[:, 0].max():.1f} N cm")


def FitK(Rows) -> dict[str, float]:
    K = {}
    for Joint in PitchJoints:
        Data = np.array([(T, S) for _, _, J, T, S in Rows if J == Joint])
        K[Joint] = float(Data[:, 0] @ Data[:, 1] / (Data[:, 0] @ Data[:, 0])) if len(Data) else 0.0
        K[Joint] = max(0.0, K[Joint])  # a sag that rises against gravity is no physics: no feedforward
    return K


def main() -> None:
    Parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    Parser.add_argument("--since", default="2026-11-07", help="first capture date used (soft gripper since 2026-11-07)")
    Parser.add_argument("--holdout", default="2026-12-10", help="dates from this one are held out for a check fit")
    Args = Parser.parse_args()
    Fit = Model()
    Rows = Samples(Here.parent / "captures", Args.since, Fit)
    K = FitK(Rows)
    print(f"samples {len(Rows)} since {Args.since}")
    print("K (IK degrees of sag per N cm):", json.dumps({J: round(V, 6) for J, V in K.items()}))
    print("bridge_server.GravitySagDegPerNcm now:", json.dumps(Bridge.GravitySagDegPerNcm))
    Report(Rows, K, Fit, "all")
    for Source in sorted({Row[0] for Row in Rows}):
        Report([Row for Row in Rows if Row[0] == Source], K, Fit, Source)
    Train = [Row for Row in Rows if Row[1] < Args.holdout]
    Test = [Row for Row in Rows if Row[1] >= Args.holdout]
    if Train and Test:
        KTrain = FitK(Train)
        print(f"hold-out: fit on dates < {Args.holdout} (n {len(Train)}):", json.dumps({J: round(V, 6) for J, V in KTrain.items()}))
        Report(Test, KTrain, Fit, f"held-out >= {Args.holdout}")


if __name__ == "__main__":
    main()
