"""Fits Clancy's joints to the policy's units (back end/SkillUnits.json, SkillPolicy.ToPolicy/FromPolicy).

LeRobot's SO-101 follower reports each arm joint as -100..100 over its calibrated range, rising with the servo's raw
position (no joint is reversed in software), and the gripper as 0..100 (0 shut). Clancy's arms are the same SO-101
with the same STS3215 servos, so per joint:
  sign         the direction raw steps rise in, per degree of the bridge's IK angle (BridgeController._ik_raw_from_angle)
  zero_deg     the middle of the joint's limits (the calibrated range's middle is 0 units)
  units_per_deg 200 over the joint's range in degrees (Clancy's own limits stand in for the community's calibrated
               range, which no dataset records)
Checked against the open data: their rest pose (first frames: shoulder_lift about -100, elbow_flex about +98) is
Clancy's folded Home through this map, and their mean working poses land at desk height with the jaws pitched down
(the wrist's sign: the other sign puts them 30 cm up pointing at the ceiling). Unverifiable from data: shoulder_pan's
and wrist_roll's zero (each dataset's roll differs), and every scale (community ranges are not recorded).

  python FitUnits.py [--datasets <TrainingCache\\vla\\datasets>]   writes back end/SkillUnits.json and prints the check
"""
from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path

Here = Path(__file__).resolve().parent
sys.path.insert(0, str(Here.parent))
os.environ.setdefault("SO101_DEPTH_CAMERA", "0")
os.environ.setdefault("SO101_RECORDER", "0")


def Fit(Arm) -> dict:
    Joints = {}
    for Joint in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"):
        Servo = Arm.servos[Joint]
        Ends = sorted((Arm._ik_angle_from_raw(Servo, Servo.range_min), Arm._ik_angle_from_raw(Servo, Servo.range_max)))
        Middle = (Ends[0] + Ends[1]) / 2
        # Which way raw rises with the angle, measured on the track (raw wraps through 4095).
        Low = Arm._slider_track_pos(Servo, Arm._ik_raw_from_angle(Servo, Middle - 5))
        High = Arm._slider_track_pos(Servo, Arm._ik_raw_from_angle(Servo, Middle + 5))
        TrackRises = High > Low
        RawRises = TrackRises != bool(Servo.arc_inverted)
        Joints[Joint] = {"sign": 1 if RawRises else -1, "zero_deg": round(Middle, 3),
                         "units_per_deg": round(200.0 / (Ends[1] - Ends[0]), 5), "zero_units": 0.0,
                         "limits_deg": [round(Ends[0], 2), round(Ends[1], 2)]}
    Joints["gripper"] = {"scale": 100.0, "zero": 0.0}
    return Joints


def Main() -> int:
    import bridge_server as Bridge
    import SkillPolicy
    Parser = argparse.ArgumentParser()
    Parser.add_argument("--datasets", default=str(Here.parents[2] / "TrainingCache" / "vla" / "datasets"))
    Parser.add_argument("--write", action="store_true", help="write back end/SkillUnits.json")
    Args = Parser.parse_args()
    Arm = Bridge.BridgeController()
    Table = {"note": ("Clancy's joints in the policy's units (SkillPolicy.ToPolicy/FromPolicy): LeRobot SO-101 range_m100_100 for the "
                      "five arm joints (units = sign * (IK degrees - zero_deg) * units_per_deg + zero_units), the gripper range_0_100 "
                      "(units = scale * share of the jaws' travel, 0 shut). Fitted by training/FitUnits.py from the servos' raw "
                      "direction and Clancy's own limits; see its notes for what the open data confirms and what it cannot."),
             "verified": "signs and rest pose against open SO-101 data; pan and roll zero and all scales are estimates",
             "joints": Fit(Arm)}
    Home = json.loads((Here.parent / "home_preset.json").read_text(encoding="utf-8"))
    print("Clancy's Home in policy units:", [round(V, 1) for V in SkillPolicy.ToPolicy(Arm, Home, Table)])
    for Folder in sorted(Path(Args.datasets).glob("*/meta/stats.json")):
        Stats = json.loads(Folder.read_text(encoding="utf-8"))["observation.state"]
        print(f"{Folder.parents[1].name}: min {[round(V) for V in Stats['min']]} max {[round(V) for V in Stats['max']]}")
    if Args.write:
        (Here.parent / "SkillUnits.json").write_text(json.dumps(Table, indent=1) + "\n", encoding="utf-8")
        print("wrote", Here.parent / "SkillUnits.json")
    else:
        print(json.dumps(Table["joints"], indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(Main())
