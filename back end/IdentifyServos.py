"""Find which servo is which by moving it by hand, then give it that joint's ID (1 shoulder_pan ... 6 gripper).

    python IdentifyServos.py              the left arm (Arms.json finds its adapter by USB serial)
    python IdentifyServos.py right        the right arm: disconnect it in the app first (the port must be free)
    python IdentifyServos.py --port COM3  a port by name

1. Scans the bus (1 Mbaud first, then the STS3215's other rates): which IDs answer and how cleanly. An ID with garbled
   or missing replies is shared by two or more servos. Nothing can tell those apart over the bus, so unplug all but one
   of them and run this again.
2. It asks for each joint in turn (shoulder_pan first): move that joint a lot by hand and stop. It watches every clean
   ID's position and marks the servo that moved the most as that joint.
3. If that servo's ID is not the joint's number, it shows the EEPROM write and changes nothing until you type y. If
   another servo already has that ID, the two are swapped through a free temporary ID.

Only Lock (register 55) and ID (register 5) are ever written, and only after a typed y. Torque is never written: a servo
with torque on will not turn by hand (power-cycle the arm's servo supply to drop it).
"""
from __future__ import annotations

import argparse
import sys
import time
from typing import Callable

import scservo_sdk as scs

Rates = (1_000_000, 500_000, 250_000, 128_000, 115_200, 57_600, 38_400)
Joints = {1: "shoulder_pan", 2: "shoulder_lift", 3: "elbow_flex", 4: "wrist_flex", 5: "wrist_roll", 6: "gripper"}
AddressId, AddressLock, AddressPosition = 5, 55, 56
MoveThreshold = 150  # steps (about 13 degrees) before a servo counts as moved: a neighbour jostled by the
                     # hand moved 60 on 2026-11-18, and was taken for the joint
StillSteps = 8       # steps of change below which the joint counts as still
SettleSeconds = 1.0  # still this long after moving: the move is over
TemporaryIds = range(20, 250)


def Verdict(Clean: int, Corrupt: int, Rounds: int) -> str:
    """'ok' when every ping came back clean; 'shared' when replies were garbled or dropped (two servos answering)."""
    return "ok" if Clean == Rounds else "shared"


def Signed(Value: int) -> int:
    return -(Value & 0x7FFF) if Value & 0x8000 else Value


def OpenBus(Device: str, MaxId: int = 253) -> tuple[object, object, int | None, list[int]]:
    """Opens Device and finds the first baud any servo answers at: (port, packets, rate, ids that answered)."""
    Port, Packets = scs.PortHandler(Device), scs.PacketHandler(0)
    if not Port.openPort():
        raise SystemExit(f"Cannot open {Device}: is the bridge or another program holding it? Disconnect that arm first.")
    for Rate in Rates:
        if not Port.setBaudRate(Rate):
            continue
        Found = [Id for Id in range(MaxId + 1) if Packets.ping(Port, Id)[1] == scs.COMM_SUCCESS]
        if Found:
            return Port, Packets, Rate, Found
    return Port, Packets, None, []


def Classify(Port, Packets, Ids: list[int], Rounds: int = 20) -> dict[int, str]:
    Result = {}
    for Id in Ids:
        Comms = [Packets.ping(Port, Id)[1] for _ in range(Rounds)]
        Result[Id] = Verdict(Comms.count(scs.COMM_SUCCESS), Comms.count(scs.COMM_RX_CORRUPT), Rounds)
    return Result


def ReadPositions(Port, Packets, Ids: list[int]) -> dict[int, int | None]:
    Positions = {}
    for Id in Ids:
        Value, Comm, _ = Packets.read2ByteTxRx(Port, Id, AddressPosition)
        Positions[Id] = Signed(Value) if Comm == scs.COMM_SUCCESS else None
    return Positions


def WatchForMove(Read: Callable[[], dict[int, int | None]], Timeout: float = 30.0,
                 Clock: Callable[[], float] = time.monotonic, Sleep: Callable[[float], None] = time.sleep,
                 Period: float = 0.05) -> dict[int, int] | None:
    """Each servo's travel (max - min) over one hand move: from the first servo past MoveThreshold until every servo
    has been still for SettleSeconds. None when nothing moved within Timeout."""
    Low: dict[int, int] = {}
    High: dict[int, int] = {}
    Last: dict[int, int] = {}
    Unwrapped: dict[int, int] = {}
    Start, Moved, StillSince = Clock(), False, None
    while True:
        Now = Clock()
        Changed = False
        for Id, Position in Read().items():
            if Position is None:
                continue
            # Unwrapped: a joint turned across 4095 -> 0 travelled a few steps, not 4090 (2026-11-18, shoulder_pan).
            Step = 0 if Id not in Last else (Position - Last[Id] + 2048) % 4096 - 2048
            Last[Id] = Position
            Here = Unwrapped[Id] = Unwrapped.get(Id, Position) + Step
            Low[Id], High[Id] = min(Low.get(Id, Here), Here), max(High.get(Id, Here), Here)
            if abs(Step) > StillSteps:
                Changed = True
        if not Moved and any(High[Id] - Low[Id] >= MoveThreshold for Id in High):
            Moved = True
        if Moved:
            if Changed:
                StillSince = None
            elif StillSince is None:
                StillSince = Now
            elif Now - StillSince >= SettleSeconds:
                return {Id: High[Id] - Low[Id] for Id in High}
        elif Now - Start >= Timeout:
            return None
        Sleep(Period)


def Winner(Travel: dict[int, int]) -> tuple[int, bool]:
    """The servo that moved the most, and whether it is clear (the runner-up moved under half as far)."""
    Ranked = sorted(Travel, key=Travel.get, reverse=True)
    Clear = len(Ranked) == 1 or Travel[Ranked[1]] * 2 < Travel[Ranked[0]]
    return Ranked[0], Clear


def PlanWrites(Current: int, Target: int, Used: set[int]) -> list[tuple[int, int]]:
    """The (old ID, new ID) changes that give servo Current the ID Target. A Target in use is swapped: that servo goes
    to a free temporary ID, Current takes Target, then the other servo takes Current's old ID."""
    if Current == Target:
        return []
    if Target not in Used:
        return [(Current, Target)]
    Temporary = next(Id for Id in TemporaryIds if Id not in Used)
    return [(Target, Temporary), (Current, Target), (Temporary, Current)]


def ChangeId(Port, Packets, Old: int, New: int) -> bool:
    """Unlock Old's EEPROM, write its new ID, lock it again under New, then check New answers and Old is silent."""
    Packets.write1ByteTxRx(Port, Old, AddressLock, 0)
    Packets.write1ByteTxRx(Port, Old, AddressId, New)
    time.sleep(0.1)
    Packets.write1ByteTxRx(Port, New, AddressLock, 1)
    NewAnswers = Packets.ping(Port, New)[1] == scs.COMM_SUCCESS
    OldSilent = Packets.ping(Port, Old)[1] != scs.COMM_SUCCESS
    return NewAnswers and OldSilent


def Name(Id: int) -> str:
    return f"ID {Id} ({Joints[Id]})" if Id in Joints else f"ID {Id}"


def ResolveDevice(Arm: str | None, Port: str | None) -> str:
    if Port:
        return Port
    import ArmPorts
    Arms = ArmPorts.LoadArms()
    ArmId = Arm or "left"
    if ArmId not in Arms["Arms"]:
        raise SystemExit(f"No arm {ArmId!r} in Arms.json (arms: {', '.join(Arms['Arms'])})")
    Device = ArmPorts.PortForArm(ArmId)
    if Device is None:
        raise SystemExit(f"The {ArmPorts.ArmLabel(ArmId, Arms)}'s adapter (USB serial {ArmPorts.ArmSerial(ArmId, Arms)}) "
                         "is not plugged in")
    print(f"{ArmPorts.ArmLabel(ArmId, Arms)} on {Device}")
    return Device


def main() -> None:
    Parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    Parser.add_argument("arm", nargs="?", help="the arm's id in Arms.json (default left)")
    Parser.add_argument("--port", help="a serial port by name instead, for example COM3")
    Args = Parser.parse_args()
    Device = ResolveDevice(Args.arm, Args.port)
    print("Scanning IDs 0-253...")
    Port, Packets, Rate, Found = OpenBus(Device)
    try:
        if Rate is None:
            raise SystemExit("No servo answered at any rate: check the servo power supply and the bus cable.")
        Health = Classify(Port, Packets, Found)
        print(f"{Rate} baud: " + ", ".join(f"{Name(Id)} {'ok' if Health[Id] == 'ok' else 'SHARED?'}" for Id in Found))
        Shared = [Id for Id in Found if Health[Id] != "ok"]
        if Shared:
            print(f"ID {', '.join(map(str, Shared))} gives garbled replies: two or more servos have it. Unplug all but one "
                  "of them (or run this with just one plugged in), then run this again to fix it.")
        Silent = [Joint for Joint in Joints if Joint not in Found]
        if Silent:
            print(f"Joint IDs {', '.join(map(str, Silent))} don't answer. If those servos are plugged in, they probably "
                  "share one ID (new STS3215s all ship as ID 1) and their replies collide. Fix: unplug the chain so only "
                  "ONE of them is on the bus, give it its joint number here, then plug in the next one.")
        Clean = {Id for Id in Found if Health[Id] == "ok"}
        if not Clean:
            raise SystemExit("No servo answers cleanly, so there is nothing to watch yet.")
        Done: dict[int, int] = {}  # servo ID now -> the joint it was given this run
        for Joint, JointName in Joints.items():
            while True:
                Typed = input(f"\nJoint {Joint} of 6: {JointName}. Press Enter, then move {JointName} a lot and stop "
                              "(s = skip, q = quit): ").strip().lower()
                if Typed in ("s", "q"):
                    break
                print(f"Watching (30 s): move {JointName}...")
                Travel = WatchForMove(lambda: ReadPositions(Port, Packets, sorted(Clean)))
                if not Travel:
                    print(f"No servo moved more than {MoveThreshold} steps. If you did move {JointName}, its servo is on "
                          "the shared ID (see above) and can't be read until it's on the bus alone. Enter = try again, "
                          "s = skip it.")
                    continue
                Id, IsClear = Winner(Travel)
                Others = ", ".join(f"ID {Each} {Travel[Each]}" for Each in sorted(Travel, key=Travel.get, reverse=True)[1:4])
                print(f"Moved most: ID {Id}, {Travel[Id]} steps" + (f" (others: {Others})" if Others else ""))
                if not IsClear:
                    print(f"Another servo moved nearly as much. Move only {JointName} and try again.")
                    continue
                if Id in Done and Done[Id] != Joint:
                    print(f"That's the servo you just marked {Joints[Done[Id]]}. Move {JointName} instead.")
                    continue
                if Id in Joints and Id != Joint and Id not in Done:
                    print(f"ID {Id} already has {Joints[Id]}'s number. If {JointName}'s own servo is on the shared ID it "
                          f"can't be seen, and ID {Id} may only have been jostled along.")
                    if input(f"Did you see ID {Id}'s horn turn under your hand, so it really is {JointName}? y/N: "
                             ).strip().lower() != "y":
                        print("Left as it is.")
                        Typed = "s"
                        break
                break
            if Typed == "q":
                break
            if Typed == "s":
                continue
            if Joint in Shared:
                print(f"ID {Joint} is shared by other servos right now, so writing it would make the clash worse. Skipped.")
                continue
            Writes = PlanWrites(Id, Joint, set(Found))
            if not Writes:
                print(f"{JointName} is already ID {Joint}.")
                Done[Id] = Joint
                if Id != 1 or not Silent or input(f"Will more servos that also have ID {Id} be plugged in after this one? y/N: "
                                       ).strip().lower() != "y":
                    continue
                Writes = [(Id, next(Each for Each in TemporaryIds if Each not in Found))]
                print(f"Then it gets parked on ID {Writes[0][1]} so they don't clash. When every servo is done, run this "
                      f"again and it goes back to {Joint}.")
            Plan = ", ".join(f"ID {Old} -> ID {New}" for Old, New in Writes)
            if input(f"Mark it {JointName}: write {Plan} to EEPROM? y/N: ").strip().lower() != "y":
                print("Nothing written.")
                continue
            for Old, New in Writes:
                if not ChangeId(Port, Packets, Old, New):
                    raise SystemExit(f"ID {Old} -> {New} did not confirm. Power-cycle the servos and run this again.")
                Found = sorted((set(Found) - {Old}) | {New})
                Clean = (Clean - {Old}) | {New}
                Done = {(New if Each == Old else Each): Mark for Each, Mark in Done.items()}
            Final = Writes[0][1] if len(Writes) == 1 else Joint
            Done[Final] = Joint
            print(f"Done: {JointName} is now ID {Final}.")
        Missing = [Joint for Joint in Joints if Joint not in Found]
        print("\nOn the bus now: " + ", ".join(Name(Id) for Id in Found)
              + (f". Not answering: {', '.join(Name(Id) for Id in Missing)}" if Missing else ""))
    finally:
        Port.closePort()


if __name__ == "__main__":
    sys.exit(main())
