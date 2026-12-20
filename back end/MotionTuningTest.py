"""Arm test of motion tuning: the same fixed moves under each candidate setting, measured. MOVES THE RIGHT ARM.

Runs only through a bridge already running this checkout's code (set_motion_tuning, set_servo_tuning) and connected to
the right arm: every move is an ordinary certified route (move_servo, go_home), so the planner's CAD checks, the route
monitor, motor protection and every stop stay active. It never opens a serial port and never sends anything to the
left arm (every command names "arm": "right").

    python MotionTuningTest.py --plan                  # print the plan, move nothing
    python MotionTuningTest.py --go                    # run every candidate
    python MotionTuningTest.py --go --only baseline,stream51

Each candidate: its motion tuning (route flight) and servo tuning (RAM only: Lock 1, originals read and kept by the
bridge, restored after the candidate and in every exit path), then the move set from Home, twice. Measured from the
bridge's 30 Hz state stream (and its route_timing record when --captures is given): time from the command to the arm at
rest, the lead joint's overshoot past its target, settling time (first inside 8 steps to staying inside 4), measured
speed reversals while moving (wobble), the final error and the hottest servo.

Stops at once, stops the arm holding (stop_motion), restores the servo registers and the default tuning, and reports,
when: a fault or protection trip, a route exit, a servo at 55 C or more, a move not done in 20 s, a joint still swinging
more than 12 steps peak to peak a second after the move, or the depth view changing as if someone came near (a grid of
depth readings against the start, --person-check off to skip it).
"""
from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
import threading
import time
import urllib.request
from pathlib import Path

from websockets.sync.client import connect as Connect

Bridge = "http://127.0.0.1:8000"
Socket = "ws://127.0.0.1:8000/ws"
ArmId = "right"
ArmJoints = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")
HotC = 55
MoveTimeoutS = 20.0
RestS = 0.5
SwingAfterS = 1.0
SwingLimitRaw = 12

# The moves, from Home: (label, [(joint, raw offset from Home), ...], then back Home). Steps in free space around the
# saved Home, a raised pose; each is certified by the bridge before it moves, and a refused one is skipped and reported.
Moves = [
    ("pan +300", [("shoulder_pan", 300)]),
    ("pan -300", [("shoulder_pan", -300)]),
    ("lift +200", [("shoulder_lift", 200)]),
    ("elbow -250", [("elbow_flex", -250)]),
    ("wrist flex +250", [("wrist_flex", 250)]),
    ("wrist flex -250", [("wrist_flex", -250)]),
    ("pan+lift+elbow, then Home together", [("shoulder_pan", 250), ("shoulder_lift", 150), ("elbow_flex", -200)]),
]

Loaded = ("shoulder_lift", "elbow_flex", "wrist_flex")
# (name, motion tuning, servo tuning {joint: {register: value}}). Factory servo values on this arm: P 32, D 32, I 0.
Candidates = [
    ("baseline", {"defaults": True, "flight": "velocity"}, {}),
    ("stream51", {"defaults": True, "flight": "stream"}, {}),
    ("stream30", {"defaults": True, "flight": "stream", "acceleration": 30, "braking": 2000}, {}),
    ("stream51 D48", {"defaults": True, "flight": "stream"}, {Name: {"D_Coefficient": 48} for Name in Loaded}),
    ("stream51 P24 D48", {"defaults": True, "flight": "stream"},
     {Name: {"P_Coefficient": 24, "D_Coefficient": 48} for Name in Loaded}),
    ("stream51 I1", {"defaults": True, "flight": "stream"}, {Name: {"I_Coefficient": 1} for Name in ("shoulder_lift", "elbow_flex")}),
    ("baseline D48", {"defaults": True, "flight": "velocity"}, {Name: {"D_Coefficient": 48} for Name in Loaded}),
]


class Abort(RuntimeError):
    pass


def Post(Path_: str, Payload: dict | None = None, Timeout: float = 30.0) -> dict:
    Request = urllib.request.Request(Bridge + Path_, data=None if Payload is None else json.dumps(Payload).encode(),
                                     headers={"Content-Type": "application/json"}, method="GET" if Payload is None else "POST")
    with urllib.request.urlopen(Request, timeout=Timeout) as Reply:
        return json.loads(Reply.read())


class Link:
    """The bridge's /ws: every state with the time it arrived, and the command replies in order."""

    def __init__(Self):
        Self.Socket = Connect(Socket, max_size=None, open_timeout=10)
        Self.States, Self.Replies, Self.Lock = [], [], threading.Lock()
        Self.Latest = None
        Self.Running = True
        Self.Thread = threading.Thread(target=Self.Read, daemon=True)
        Self.Thread.start()

    def Read(Self):
        while Self.Running:
            try:
                Message = json.loads(Self.Socket.recv(timeout=1.0))
            except TimeoutError:
                continue
            except Exception:
                break
            Now = time.monotonic()
            with Self.Lock:
                if Message.get("type") == "state":
                    Self.Latest = Message
                    Self.States.append((Now, {Name: Servo["present_raw"] for Name, Servo in Message["servos"].items()},
                                        any(Servo["moving"] for Servo in Message["servos"].values()),
                                        Message.get("motion_route"), Message.get("motion_fault"),
                                        (Message.get("protection") or {}).get("trip"),
                                        {Name: (Each or {}).get("temperature_c") for Name, Each in
                                         ((Message.get("protection") or {}).get("telemetry") or {}).items()}))
                elif Message.get("type") == "status":
                    Self.Replies.append(Message)

    def Send(Self, Message: dict, Timeout: float = 30.0) -> dict:
        with Self.Lock:
            Count = len(Self.Replies)
        Self.Socket.send(json.dumps({**Message, "arm": ArmId}))
        Until = time.monotonic() + Timeout
        while time.monotonic() < Until:
            with Self.Lock:
                if len(Self.Replies) > Count:
                    return Self.Replies[Count]
            time.sleep(0.01)
        raise Abort(f"no reply to {Message.get('type')} in {Timeout:g} s")

    def State(Self) -> dict:
        Until = time.monotonic() + 5
        while Self.Latest is None and time.monotonic() < Until:
            time.sleep(0.05)
        if Self.Latest is None:
            raise Abort("no state from the bridge")
        return Self.Latest

    def Since(Self, At: float) -> list:
        with Self.Lock:
            return [Each for Each in Self.States if Each[0] >= At]

    def Close(Self):
        Self.Running = False
        try:
            Self.Socket.close()
        except Exception:
            pass


def Wrap(Value: float) -> float:
    return (Value + 2048) % 4096 - 2048


class PersonCheck:
    """A grid of live depth readings against the view at the start: many cells much nearer than they were is someone
    (or something) come close. The arm's own moves change a few cells; a person changes many."""

    Grid = [(U, V) for U in range(80, 640, 80) for V in range(60, 480, 70)]
    NearerCm, ShareLimit = 15.0, 0.30

    def __init__(Self):
        Self.Baseline = Self.Read()

    @classmethod
    def Read(Cls) -> dict:
        Out = {}
        for U, V in Cls.Grid:
            try:
                Reply = Post(f"/depthcam/depth-at?u={U}&v={V}", Timeout=3)
            except Exception:
                continue
            if Reply.get("ok") and Reply.get("camera_cm"):
                Out[(U, V)] = float(Reply["camera_cm"][2])
        return Out

    def Clear(Self) -> tuple[bool, str]:
        if len(Self.Baseline) < len(Self.Grid) // 3:
            return False, f"the depth view gave {len(Self.Baseline)} of {len(Self.Grid)} readings at the start"
        Now = Self.Read()
        Common = [Key for Key in Self.Baseline if Key in Now]
        Nearer = [Key for Key in Common if Self.Baseline[Key] - Now[Key] > Self.NearerCm]
        Share = len(Nearer) / max(1, len(Common))
        return Share < Self.ShareLimit, f"{len(Nearer)} of {len(Common)} depth cells {Self.NearerCm:g}+ cm nearer than at the start"


BusFailuresAtStart: int | None = None


def BusFailures() -> int | None:
    """The bridge's count of failed servo transactions (a status packet that did not come, /bus/stats)."""
    try:
        Stats = Post("/bus/stats", Timeout=5)
    except Exception:
        return None
    return int(Stats["failures"]) if Stats.get("ok") else None


def Guard(State: dict) -> str | None:
    if not State.get("arm_connected") or not State.get("torque"):
        return "the arm is not connected and holding"
    Lost = [Name for Name, Servo in State["servos"].items() if not Servo.get("feedback_ok", True)]
    if Lost:
        return f"no feedback from {', '.join(Lost)}"
    if State.get("motion_fault"):
        return f"fault: {State['motion_fault']}"
    Protection = State.get("protection") or {}
    if Protection.get("trip"):
        return f"protection trip: {Protection['trip'].get('reason') if isinstance(Protection['trip'], dict) else Protection['trip']}"
    if Protection.get("acknowledge"):
        return "a trip waits to be acknowledged"
    for Name, Each in (Protection.get("telemetry") or {}).items():
        if (Each or {}).get("temperature_c") is not None and Each["temperature_c"] >= HotC:
            return f"{Name} at {Each['temperature_c']} C"
    return None


def WaitAtRest(Link_: Link, Started: float) -> list:
    """States from Started until the arm has been at rest (nothing moving, no route) for RestS."""
    RestSince = None
    while True:
        Now = time.monotonic()
        if Now - Started > MoveTimeoutS:
            raise Abort(f"the move was not done in {MoveTimeoutS:g} s")
        State = Link_.State()
        Problem = Guard(State)
        if Problem:
            raise Abort(Problem)
        Moving = State.get("motion_route") is not None or any(Servo["moving"] for Servo in State["servos"].values())
        if Moving:
            RestSince = None
        elif RestSince is None:
            RestSince = Now
        elif Now - RestSince >= RestS:
            return Link_.Since(Started)
        time.sleep(0.02)


def Measure(States: list, Start: dict, Targets: dict, Sent: float) -> dict:
    """The move's numbers from the state stream. Start/Targets: raw per joint."""
    Moving = [Name for Name in ArmJoints if abs(Wrap(Targets[Name] - Start[Name])) >= 20]
    Lead = max(Moving or ArmJoints, key=lambda Name: abs(Wrap(Targets[Name] - Start[Name])))
    Times = [Each[0] - Sent for Each in States]
    Track = {Name: [Wrap(Each[1][Name] - Targets[Name]) for Each in States] for Name in ArmJoints}
    Way = {Name: (1 if Wrap(Targets[Name] - Start[Name]) > 0 else -1) for Name in ArmJoints}
    Overshoot = {Name: max([0.0] + [Error * Way[Name] for Error in Track[Name]]) for Name in Moving}
    Error = Track[Lead]
    First = next((Index for Index, Value in enumerate(Error) if abs(Value) <= 8), None)
    Inside = None
    for Index in range(len(Error)):
        if all(abs(Value) <= 4 for Value in Error[Index:]):
            Inside = Index
            break
    MovingUntil = max((Index for Index, Each in enumerate(States) if Each[2]), default=0)
    Reversals = 0
    for Name in Moving:
        Sign = 0
        for Index in range(1, MovingUntil + 1):
            Dt = States[Index][0] - States[Index - 1][0]
            if Dt <= 0.005:
                continue
            Speed = Wrap(States[Index][1][Name] - States[Index - 1][1][Name]) / Dt
            if Speed * Way[Name] < -25:
                Reversals += Sign == 1
                Sign = -1
            elif Speed * Way[Name] > 25:
                Sign = 1
    Hottest = max((Temp for Each in States for Temp in Each[6].values() if Temp is not None), default=None)
    return {"lead": Lead, "travel_raw": round(abs(Wrap(Targets[Lead] - Start[Lead]))),
            "done_s": round(Times[MovingUntil], 3) if States else None,
            "lead_within_8_s": None if First is None else round(Times[First], 3),
            "settle_s": None if Inside is None or First is None else round(Times[Inside] - Times[First], 3),
            "overshoot_raw": {Name: round(Value, 1) for Name, Value in Overshoot.items()},
            "max_overshoot_raw": round(max(Overshoot.values(), default=0.0), 1),
            "reversals": Reversals,
            "final_error_raw": {Name: round(Track[Name][-1], 1) for Name in Moving},
            "hottest_c": Hottest, "samples": len(States)}


def SwingCheck(Link_: Link) -> None:
    """Every arm joint's peak to peak over SwingAfterS once at rest: a growing oscillation stops the run."""
    Began = time.monotonic()
    time.sleep(SwingAfterS)
    States = Link_.Since(Began)
    for Name in ArmJoints:
        Values = [Wrap(Each[1][Name] - States[0][1][Name]) for Each in States] if States else [0]
        if max(Values) - min(Values) > SwingLimitRaw:
            raise Abort(f"{Name} still swinging {max(Values) - min(Values):.0f} steps peak to peak {SwingAfterS:g} s after the move")


def Command(Link_: Link, Message: dict) -> tuple[bool, str]:
    Reply = Link_.Send(Message)
    return bool(Reply.get("ok")), str(Reply.get("text"))


def RunMove(Link_: Link, Message: dict, Targets: dict) -> dict:
    State = Link_.State()
    Start = {Name: State["servos"][Name]["present_raw"] for Name in ArmJoints}
    Sent = time.monotonic()
    Ok, Text = Command(Link_, Message)
    if not Ok:
        return {"refused": Text}
    States = WaitAtRest(Link_, Sent)
    Result = Measure(States, Start, Targets, Sent)
    SwingCheck(Link_)
    # Any servo transaction that failed since the start (2026-12-04: a "no status packet" trip on the lift): stop, no retry.
    Failures = BusFailures()
    if BusFailuresAtStart is not None and Failures is not None and Failures > BusFailuresAtStart:
        raise Abort(f"{Failures - BusFailuresAtStart} servo bus transaction(s) failed during the run (/bus/stats)")
    return Result


def Home(Link_: Link) -> dict:
    State = Link_.State()
    Targets = {Name: int(State["home_raw"][Name]) for Name in ArmJoints}
    return RunMove(Link_, {"type": "go_home"}, Targets)


# The test pose (--start): a tip target in the bridge's model frame (cm from the shoulder; the desk is near z -4.7) and
# its wrist pitch. Home rests the jaws in the basket, where most steps are refused, so the moves start here instead.
StartTip = {"x": 0.0, "y": 20.0, "z": 16.0, "wrist_pitch": -30.0}
StartRaw: dict = {}


def GoStart(Link_: Link) -> dict:
    """To the test pose by an ordinary certified tip move; its joint values become StartRaw (what the moves step from)."""
    Before = Link_.State()
    Guess = dict(StartRaw) or {Name: Before["servos"][Name]["present_raw"] for Name in ArmJoints}
    Result = RunMove(Link_, {"type": "send_ik", "target": dict(StartTip)}, Guess)
    if "refused" in Result:
        raise Abort(f"the test pose was refused: {Result['refused']}")
    State = Link_.State()
    StartRaw.update({Name: int(State["servos"][Name]["present_raw"]) for Name in ArmJoints})
    return Result


def RunCandidate(Link_: Link, Name: str, Motion: dict, Servos: dict, Repeats: int) -> dict:
    Out = {"candidate": Name, "motion_tuning": Motion, "servo_tuning": Servos, "moves": []}
    Ok, Text = Command(Link_, {"type": "set_motion_tuning", "tuning": Motion})
    if not Ok:
        raise Abort(f"set_motion_tuning: {Text}")
    if Servos:
        Ok, Text = Command(Link_, {"type": "set_servo_tuning", "joints": Servos})
        if not Ok:
            raise Abort(f"set_servo_tuning: {Text}")
    try:
        Out["start_first"] = GoStart(Link_)
        Origin = dict(StartRaw)
        for Repeat in range(Repeats):
            for Label, Steps in Moves:
                Record = {"move": Label, "repeat": Repeat, "legs": []}
                Targets = dict(Origin)
                for Joint, Offset in Steps:
                    Targets[Joint] = (Origin[Joint] + Offset) % 4096
                    Leg = RunMove(Link_, {"type": "move_servo", "name": Joint, "raw": Targets[Joint]}, dict(Targets))
                    Record["legs"].append({"leg": f"{Joint} {Offset:+d}", **Leg})
                    if "refused" in Leg:
                        break
                Record["back"] = RunMove(Link_, {"type": "send_ik", "target": dict(StartTip)}, dict(Origin))
                Out["moves"].append(Record)
                print(f"  {Name:20s} {Label:38s} " + "  ".join(
                    f"{Leg['leg']}: " + (f"refused ({Leg['refused'][:60]})" if "refused" in Leg else
                                          f"{Leg['done_s']}s over {Leg['max_overshoot_raw']} settle {Leg['settle_s']} rev {Leg['reversals']}")
                    for Leg in Record["legs"]) + f" | back {Record['back'].get('done_s')}s over {Record['back'].get('max_overshoot_raw')}",
                    flush=True)
    finally:
        if Servos:
            Command(Link_, {"type": "set_servo_tuning", "restore": True})
        Command(Link_, {"type": "set_motion_tuning", "tuning": {"defaults": True}})
    return Out


def Summary(Results: list[dict]) -> list[dict]:
    Rows = []
    for Result in Results:
        Legs = [Leg for Move in Result["moves"] for Leg in Move["legs"] + [Move["back"]] if "done_s" in Leg]
        if not Legs:
            continue

        def Mean(Key):
            Values = [Leg[Key] for Leg in Legs if Leg.get(Key) is not None]
            return round(statistics.fmean(Values), 3) if Values else None

        Rows.append({"candidate": Result["candidate"], "moves": len(Legs), "mean_done_s": Mean("done_s"),
                     "total_done_s": round(sum(Leg["done_s"] for Leg in Legs), 2),
                     "mean_overshoot_raw": Mean("max_overshoot_raw"),
                     "worst_overshoot_raw": max(Leg["max_overshoot_raw"] for Leg in Legs),
                     "mean_settle_s": Mean("settle_s"), "reversals": sum(Leg["reversals"] for Leg in Legs),
                     "worst_final_error_raw": max((abs(Value) for Leg in Legs for Value in Leg["final_error_raw"].values()), default=0),
                     "hottest_c": max((Leg["hottest_c"] for Leg in Legs if Leg["hottest_c"] is not None), default=None)})
    return Rows


def Main(Arguments: list[str]) -> int:
    Parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    Parser.add_argument("--go", action="store_true", help="move the arm (without it: the plan only)")
    Parser.add_argument("--plan", action="store_true")
    Parser.add_argument("--only", help="candidates by name, comma separated")
    Parser.add_argument("--repeats", type=int, default=2)
    Parser.add_argument("--speed", type=int, default=100, help="motion speed percent for the run (restored after)")
    Parser.add_argument("--person-check", choices=("on", "off"), default="on")
    Parser.add_argument("--bridge", default="127.0.0.1:8000", help="host:port of the bridge (an offline dry run uses another)")
    Parser.add_argument("--out", default=str(Path(__file__).resolve().parent / "TestArtifacts" / "MotionTuning"))
    Parser.add_argument("--start", help="test pose: x,y,z,wrist_pitch (model frame cm, degrees)")
    Parser.add_argument("--pose-only", action="store_true", help="go to the test pose and stop there (to look first)")
    Parser.add_argument("--home-after", action="store_true", help="Home once the run ends without a stop")
    Options = Parser.parse_args(Arguments)
    global Bridge, Socket
    Bridge, Socket = f"http://{Options.bridge}", f"ws://{Options.bridge}/ws"
    if Options.start:
        StartTip.update(dict(zip(("x", "y", "z", "wrist_pitch"), (float(Each) for Each in Options.start.split(",")))))
    print(f"Test pose (model frame): {StartTip}")
    Chosen = [Each for Each in Candidates if not Options.only or Each[0] in Options.only.split(",")]
    print("Candidates:")
    for Name, Motion, Servos in Chosen:
        print(f"  {Name:20s} motion {Motion}  servos {Servos or 'unchanged'}")
    print("Moves from the test pose (each then back to it by a tip move):")
    for Label, Steps in Moves:
        print(f"  {Label:38s} {Steps}")
    if not Options.go:
        print("Plan only: --go moves the right arm.")
        return 0
    if not Post("/motion", {"type": "set_motion_tuning", "tuning": {}, "arm": ArmId}).get("ok"):
        print("This bridge does not know set_motion_tuning: run the bridge from the motion-tuning branch first.")
        return 2
    Folder = Path(Options.out) / time.strftime("%Y%m%d_%H%M%S")
    Folder.mkdir(parents=True, exist_ok=True)
    Link_ = Link()
    Results, Stopped = [], None
    State = Link_.State()
    Problem = Guard(State)
    if Problem:
        print(f"Not started: {Problem}")
        Link_.Close()
        return 3
    if State.get("motion_route") is not None:
        print("Not started: the arm is moving")
        Link_.Close()
        return 3
    SpeedBefore = int(State.get("motion_speed_percent") or 18)
    global BusFailuresAtStart
    BusFailuresAtStart = BusFailures()
    print(f"bus failures at start: {BusFailuresAtStart}")
    Person = PersonCheck() if Options.person_check == "on" else None
    try:
        Ok, Text = Command(Link_, {"type": "set_motion_speed", "percent": Options.speed})
        if not Ok:
            raise Abort(Text)
        if Options.pose_only:
            print(f"test pose: {GoStart(Link_)}  raw {StartRaw}")
            Chosen = []
        for Name, Motion, Servos in Chosen:
            if Person is not None:
                Clear, Why = Person.Clear()
                if not Clear:
                    raise Abort(f"person check: {Why}")
            try:
                Frame = urllib.request.urlopen(Bridge + "/depthcam/frame.jpg", timeout=5).read()
                (Folder / f"{Name.replace(' ', '_')}_view.jpg").write_bytes(Frame)
            except Exception:
                pass
            print(f"{Name}:", flush=True)
            Results.append(RunCandidate(Link_, Name, Motion, Servos, Options.repeats))
            (Folder / "results.json").write_text(json.dumps(Results, indent=1))
    except Abort as Exc:
        Stopped = str(Exc)
        print(f"STOPPED: {Stopped}", flush=True)
        try:
            Link_.Send({"type": "stop_motion"})
        except Exception:
            pass
    except KeyboardInterrupt:
        Stopped = "interrupted"
        Link_.Send({"type": "stop_motion"})
    finally:
        for Message in ({"type": "set_servo_tuning", "restore": True}, {"type": "set_motion_tuning", "tuning": {"defaults": True}},
                        {"type": "set_motion_speed", "percent": SpeedBefore}):
            try:
                Ok, Text = Command(Link_, Message)
                print(f"  restore {Message['type']}: {Text}")
            except Exception as Exc:
                print(f"  restore {Message['type']} FAILED: {Exc}")
        if Options.home_after and not Stopped:
            try:
                print(f"  Home: {Home(Link_)}")
            except Exception as Exc:
                print(f"  Home FAILED: {Exc}")
        Link_.Close()
    Rows = Summary(Results)
    (Folder / "results.json").write_text(json.dumps({"results": Results, "summary": Rows, "stopped": Stopped}, indent=1))
    Lines = ["| candidate | legs | mean time s | total s | mean overshoot | worst overshoot | mean settle s | reversals | worst final error | hottest C |",
             "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
    Lines += [f"| {R['candidate']} | {R['moves']} | {R['mean_done_s']} | {R['total_done_s']} | {R['mean_overshoot_raw']} | "
              f"{R['worst_overshoot_raw']} | {R['mean_settle_s']} | {R['reversals']} | {R['worst_final_error_raw']} | {R['hottest_c']} |"
              for R in Rows]
    (Folder / "Summary.md").write_text("\n".join(Lines) + (f"\n\nStopped: {Stopped}\n" if Stopped else "\n"))
    print("\n".join(Lines))
    print(f"Results: {Folder}")
    return 1 if Stopped else 0


if __name__ == "__main__":
    sys.exit(Main(sys.argv[1:]))
