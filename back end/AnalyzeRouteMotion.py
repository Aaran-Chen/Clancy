"""How fast and how steadily the arm really flew its routes, from route_timing.jsonl (offline, reads files only).

Each completed route keeps every 30 Hz control frame: seconds from its start, the stage, each joint's position and its
commanded speed (RecordRouteTiming). From those this reports, per route and in total:

- flight: start to the stage that settles at the route end; settle: the time in that last stage
- the lead joint (the arm joint with the longest travel): its mean speed over the flight against its ceiling at the
  route's throttle, and its mean commanded speed (what the executor asked for)
- saw: how often the lead joint's command jumped back up by 30% or more within a flight (a new stage's braking bound),
  per second of flight
- tracking: measured speed over commanded, frames commanded 100+ steps/s
- wobble: reversals of a moving joint's measured speed (beyond 25 steps/s each way) while its command kept its sign
- end overshoot: how far each joint went past its final target, the way it travelled

Usage:  python AnalyzeRouteMotion.py <route_timing.jsonl> [more ...] [--json out.json] [--routes]
"""

from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
from pathlib import Path

Resolution = 4096
Joints = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
# The 100% ceilings (bridge_server MotionSpeedCeilings: 70 x 25 for every joint, capped by feetech_simple
# JOINT_GOAL_SPEED_LIMITS).
TopCeiling = 1750
JointCeilings = {"shoulder_lift": 1050, "elbow_flex": 1250, "wrist_flex": 1650, "gripper": 1050}
SawJump = 1.3
SawMinimum = 60.0
WobbleBand = 25.0
TrackingMinimum = 100.0


def Ceiling(Name: str, Percent: float) -> float:
    return min(TopCeiling * Percent / 100.0, JointCeilings.get(Name, TopCeiling))


def Unwrap(Values: list[int]) -> list[float]:
    """Encoder positions made continuous across the 4095 -> 0 wrap."""
    Out = [float(Values[0])]
    for Value in Values[1:]:
        Delta = (Value - Out[-1]) % Resolution
        if Delta > Resolution / 2:
            Delta -= Resolution
        Out.append(Out[-1] + Delta)
    return Out


def Percentile(Values: list[float], Share: float) -> float:
    if not Values:
        return float("nan")
    Ordered = sorted(Values)
    return Ordered[min(len(Ordered) - 1, max(0, int(round(Share * (len(Ordered) - 1)))))]


def AnalyzeRoute(Route: dict) -> dict | None:
    Frames = Route.get("frames") or []
    if len(Frames) < 6 or Route.get("fault") or Route.get("held") or Route.get("calibration"):
        return None
    Percent = float(Route.get("speed_percent") or 100)
    Times = [Frame[0] for Frame in Frames]
    Stages = Route["stages"]
    Positions = {Name: Unwrap([Frame[2][Index] for Frame in Frames]) for Index, Name in enumerate(Joints)}
    Commands = {Name: [float(Frame[3][Index]) for Frame in Frames] for Index, Name in enumerate(Joints)}
    Final = {Name: Positions[Name][0] + ((Route["waypoints_raw"][-1][Name] - Route["start_raw"][Name] + Resolution // 2)
                                         % Resolution - Resolution // 2) for Name in Joints}
    Travel = {Name: Final[Name] - Positions[Name][0] for Name in Joints}
    Arm = [Name for Name in Joints if Name != "gripper"]
    Lead = max(Arm, key=lambda Name: abs(Travel[Name]))
    if abs(Travel[Lead]) < 60:
        return None
    LastStage = next((Index for Index, Frame in enumerate(Frames) if Frame[1] is not None and Frame[1] >= Stages - 1),
                     len(Frames) - 1)
    Flight = max(Times[LastStage], 1e-3)
    # The lead joint's own arrival: its first frame within 24 steps of its final target.
    Arrive = next((Index for Index in range(len(Frames)) if abs(Final[Lead] - Positions[Lead][Index]) <= 24), len(Frames) - 1)
    ArriveS = max(Times[Arrive], 1e-3)
    MeanSpeed = abs(Positions[Lead][Arrive] - Positions[Lead][0]) / ArriveS
    LeadCommands = [abs(Value) for Value in Commands[Lead][:Arrive + 1]]
    Moving = [Value for Value in LeadCommands if Value > 0]
    Jumps = sum(1 for Before, After in zip(LeadCommands, LeadCommands[1:])
                if After >= SawMinimum and Before > 0 and After >= SawJump * Before)
    Ratios, Wobbles, Accels = [], 0, []
    for Name in Arm:
        if abs(Travel[Name]) < 60:
            continue
        Speeds = []
        for Index in range(1, len(Frames)):
            Dt = Times[Index] - Times[Index - 1]
            if Dt <= 0.005:
                Speeds.append(None)
                continue
            Speeds.append((Positions[Name][Index] - Positions[Name][Index - 1]) / Dt)
        Sign = 0
        for Index, Speed in enumerate(Speeds, start=1):
            if Speed is None:
                continue
            Command = Commands[Name][Index - 1]
            if abs(Command) >= TrackingMinimum:
                Ratios.append(Speed / Command)
            if Command == 0 or Index > LastStage:
                Sign = 0
                continue
            Way = 1 if Command > 0 else -1
            if Speed * Way < -WobbleBand:
                if Sign == 1:
                    Wobbles += 1
                Sign = -1
            elif Speed * Way > WobbleBand:
                Sign = 1
        Valid = [Speed for Speed in Speeds[:LastStage] if Speed is not None]
        Accels += [abs(After - Before) / (1 / 30) for Before, After in zip(Valid, Valid[1:])]
    Overshoot = {}
    for Name in Arm:
        if abs(Travel[Name]) < 30:
            continue
        Way = 1 if Travel[Name] > 0 else -1
        Overshoot[Name] = max(0.0, max((Position - Final[Name]) * Way for Position in Positions[Name]))
    return {
        "time": Route.get("time"), "percent": Percent, "stages": Stages, "tight": len(Route.get("tight") or []),
        "run_s": Route.get("run_s"), "plan_s": Route.get("plan_s"), "flight_s": round(Flight, 3),
        "settle_s": round((Route.get("run_s") or Times[-1]) - Flight, 3), "lead": Lead, "lead_travel": round(abs(Travel[Lead])),
        "lead_mean_speed": round(MeanSpeed, 1), "lead_ceiling": Ceiling(Lead, Percent),
        "lead_share_of_ceiling": round(MeanSpeed / Ceiling(Lead, Percent), 3),
        "lead_mean_command": round(statistics.fmean(Moving), 1) if Moving else 0.0,
        "lead_peak_command": max(LeadCommands) if LeadCommands else 0.0,
        "saw_per_s": round(Jumps / ArriveS, 2), "tracking_ratios": Ratios, "wobbles": Wobbles,
        "wobbles_per_s": round(Wobbles / Flight, 2), "accel_p95": round(Percentile(Accels, 0.95)) if Accels else None,
        "end_overshoot": {Name: round(Value, 1) for Name, Value in Overshoot.items()},
        "frame_dt": [After - Before for Before, After in zip(Times, Times[1:])],
    }


def Summarize(Results: list[dict]) -> dict:
    Ratios = [Ratio for Result in Results for Ratio in Result["tracking_ratios"]]
    Dts = [Dt for Result in Results for Dt in Result["frame_dt"]]
    Overshoots = {}
    for Result in Results:
        for Name, Value in Result["end_overshoot"].items():
            Overshoots.setdefault(Name, []).append(Value)

    def Median(Key):
        Values = [Result[Key] for Result in Results if Result[Key] is not None]
        return round(statistics.median(Values), 3) if Values else None

    return {
        "routes": len(Results),
        "median_stages": Median("stages"), "median_run_s": Median("run_s"), "median_flight_s": Median("flight_s"),
        "median_settle_s": Median("settle_s"), "settle_share_of_run": round(sum(R["settle_s"] for R in Results)
                                                                            / max(1e-9, sum(R["run_s"] or 0 for R in Results)), 3),
        "median_lead_mean_speed": Median("lead_mean_speed"), "median_lead_share_of_ceiling": Median("lead_share_of_ceiling"),
        "median_lead_mean_command": Median("lead_mean_command"), "median_lead_peak_command": Median("lead_peak_command"),
        "median_saw_per_s": Median("saw_per_s"), "median_wobbles_per_s": Median("wobbles_per_s"),
        "wobbles_total": sum(R["wobbles"] for R in Results), "median_accel_p95": Median("accel_p95"),
        "tracking_ratio_median": round(Percentile(Ratios, 0.5), 3), "tracking_ratio_p05": round(Percentile(Ratios, 0.05), 3),
        "tracking_ratio_p95": round(Percentile(Ratios, 0.95), 3),
        "end_overshoot_median": {Name: round(statistics.median(Values), 1) for Name, Values in Overshoots.items()},
        "end_overshoot_p90": {Name: round(Percentile(Values, 0.9), 1) for Name, Values in Overshoots.items()},
        "frame_dt_median_ms": round(1000 * Percentile(Dts, 0.5), 1), "frame_dt_p99_ms": round(1000 * Percentile(Dts, 0.99), 1),
        "frames_over_60ms": sum(1 for Dt in Dts if Dt > 0.06),
    }


def Main(Arguments: list[str]) -> int:
    Parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    Parser.add_argument("files", nargs="+")
    Parser.add_argument("--json")
    Parser.add_argument("--routes", action="store_true", help="one line per route")
    Parser.add_argument("--percent", type=float, help="only routes at this throttle")
    Options = Parser.parse_args(Arguments)
    Results = []
    for File in Options.files:
        for Line in Path(File).read_text(encoding="utf-8").splitlines():
            try:
                Route = json.loads(Line)
            except ValueError:
                continue
            if Route.get("kind") != "route_timing":
                continue
            if Options.percent is not None and float(Route.get("speed_percent") or 0) != Options.percent:
                continue
            Result = AnalyzeRoute(Route)
            if Result is not None:
                Results.append(Result)
    if Options.routes:
        for R in Results:
            print(f"{R['time']} {R['percent']:.0f}% stages {R['stages']:2d} run {R['run_s']:6.2f} flight {R['flight_s']:5.2f} "
                  f"settle {R['settle_s']:5.2f} lead {R['lead']:13s} {R['lead_travel']:5d} steps mean {R['lead_mean_speed']:6.1f}"
                  f" ({100 * R['lead_share_of_ceiling']:4.1f}% of {R['lead_ceiling']:.0f}) cmd {R['lead_mean_command']:6.1f}"
                  f" peak {R['lead_peak_command']:5.0f} saw/s {R['saw_per_s']:4.2f} wob/s {R['wobbles_per_s']:4.2f}"
                  f" over {R['end_overshoot']}")
    Summary = Summarize(Results) if Results else {"routes": 0}
    print(json.dumps(Summary, indent=1))
    if Options.json:
        Path(Options.json).write_text(json.dumps({"summary": Summary, "routes": [
            {Key: Value for Key, Value in R.items() if Key not in ("tracking_ratios", "frame_dt")} for R in Results]}, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(Main(sys.argv[1:]))
