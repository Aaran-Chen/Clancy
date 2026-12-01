"""Time from send_ik to the first servo command, planned on send vs planned ahead (PrePlanIk). Offline only.

Never opens a serial port: MeasureRouteSpeed's FakeBus controller stands in for the servos, and the depth camera
opener and the priority raise are guarded the way the tests guard them. Each tip case of MeasureRouteSpeed.Cases is
sent twice from the same start on fresh controllers: once as today (the route is planned when the send arrives), once
after POST /ik/preplan's PrePlanIk planned it while the target sat still.

    python MeasurePrePlanLatency.py               # every tip case, 3 repeats each
    python MeasurePrePlanLatency.py --repeats 5
"""
from __future__ import annotations

import argparse
import statistics
import time
from unittest.mock import patch

import bridge_server as Bridge
import MeasureRouteSpeed as Measure


def FirstCommandSeconds(Controller, Bus, Send):
    """Seconds from calling Send() to the first register write on the bus, and Send's result."""
    Written: list[float] = []
    Write = Bus.write

    def Timed(*Args, **Options):
        if not Written:
            Written.append(time.perf_counter())
        return Write(*Args, **Options)
    Bus.write = Timed
    try:
        Started = time.perf_counter()
        Result = Send()
    finally:
        Bus.write = Write
    return (Written[0] - Started) if Written else None, Result


def Target(Controller, Request):
    Kind, X, Y, Z, Pitch, Gripper = Request
    Point = {"x": X, "y": Y, "z": Z} if Kind == "model" else Controller.ModelPointFromVisualPoint({"x": -X, "y": Y, "z": Z})
    return {**Point, "wrist_pitch": Pitch}, Gripper


def Main():
    Parser = argparse.ArgumentParser()
    Parser.add_argument("--repeats", type=int, default=3)
    Arguments = Parser.parse_args()
    Rows = []
    with patch.object(Bridge.depth_camera, "Opener", side_effect=RuntimeError("offline: no camera")), \
            patch.object(Bridge, "RaiseProcessPriority", return_value="normal"):
        for Name, Start, Request in Measure.Cases:
            if Request[0] not in ("tip", "model"):
                continue
            Before, After, Ahead = [], [], []
            for _ in range(Arguments.repeats):
                Controller, Bus = Measure.MakeController(Start)
                Goal, Gripper = Target(Controller, Request)
                Seconds, (Ok, Message) = FirstCommandSeconds(Controller, Bus, lambda: Controller.send_ik(Target=Goal, GripperRaw=Gripper))
                if not Ok:
                    print(f"{Name}: send refused: {Message}")
                    break
                Before.append(Seconds)
                Controller, Bus = Measure.MakeController(Start)
                Goal, Gripper = Target(Controller, Request)
                Planned = Controller.PrePlanIk(Goal, Gripper)
                if not Planned.get("ok"):
                    print(f"{Name}: pre-plan failed: {Planned}")
                    break
                Ahead.append(Planned["plan_s"])
                Seconds, (Ok, Message) = FirstCommandSeconds(Controller, Bus, lambda: Controller.send_ik(Target=Goal, GripperRaw=Gripper))
                if not Ok or Controller.MotionRoute.get("PrePlanSeconds") is None:
                    print(f"{Name}: pre-planned send did not use the pre-plan: {Ok} {Message}")
                    break
                After.append(Seconds)
            if Before and After:
                Rows.append((Name, statistics.median(Before), statistics.median(After), statistics.median(Ahead)))
    print(f"{'case':48s} {'send->cmd now':>14s} {'pre-planned':>12s} {'plan ahead':>11s}")
    for Name, B, A, P in Rows:
        print(f"{Name[:48]:48s} {B * 1000:11.0f} ms {A * 1000:9.0f} ms {P * 1000:8.0f} ms")
    if Rows:
        print(f"{'median':48s} {statistics.median(R[1] for R in Rows) * 1000:11.0f} ms "
              f"{statistics.median(R[2] for R in Rows) * 1000:9.0f} ms {statistics.median(R[3] for R in Rows) * 1000:8.0f} ms")


if __name__ == "__main__":
    Main()
