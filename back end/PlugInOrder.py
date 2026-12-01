"""Number the arm's servos by plugging them in one at a time: shoulder_pan first, then down the chain to the gripper.

    python PlugInOrder.py            the left arm
    python PlugInOrder.py right      the right arm (disconnect it in the app first)

Start with ONLY shoulder_pan connected. Each time you press Enter, the servo that just appeared on the bus gets the next
joint's number. While you go, each one waits on a parking ID (11-16) so a new servo arriving on its factory ID never
clashes with one already done; at the end they all move to 1-6. Only ID (5) and Lock (55) are written. Torque is never
touched.
"""
from __future__ import annotations

import argparse
import sys

import scservo_sdk as scs

import IdentifyServos as Identify

Joints = Identify.Joints
Parking = 10


def Scan(Port, Packets) -> set[int]:
    return {Id for Id in range(254) if Packets.ping(Port, Id)[1] == scs.COMM_SUCCESS}


def Number(Port, Packets, Ask=input, Say=print) -> dict[int, int]:
    """Runs the plug-in-one-at-a-time loop; returns joint -> final ID for every joint numbered."""
    Parked: dict[int, int] = {}  # joint -> its parking ID
    Joint = 1
    while Joint in Joints:
        Name = Joints[Joint]
        Typed = Ask(f"\n{Name} ({Joint} of 6): " + ("make sure ONLY shoulder_pan is connected" if Joint == 1 else
                    f"plug in {Name}") + ". Enter = number it, d = done, q = quit without finishing: ").strip().lower()
        if Typed == "q":
            Say("Stopped. Servos done so far stay on their parking IDs: " + ", ".join(
                f"{Joints[Each]} {Id}" for Each, Id in Parked.items()))
            return {}
        if Typed == "d":
            break
        Found = Scan(Port, Packets)
        New = Found - set(Parked.values())
        if len(New) != 1:
            Say(f"Expected 1 new servo, found {len(New)} ({sorted(New) or 'none'}). "
                + ("Check the cable." if not New else "Only one new servo can be plugged in at a time.")
                + " If a new one doesn't show at all, it may share an ID with another new one: plug in just one.")
            continue
        Id = New.pop()
        Clean = sum(Packets.ping(Port, Id)[1] == scs.COMM_SUCCESS for _ in range(10))
        if Clean < 10:
            Say(f"ID {Id} answers only {Clean}/10 times: two servos may share it. Plug in just one new servo.")
            continue
        Target = Parking + Joint
        if not Identify.ChangeId(Port, Packets, Id, Target):
            raise SystemExit(f"ID {Id} -> {Target} did not confirm. Power-cycle the servos and run this again.")
        Parked[Joint] = Target
        Say(f"{Name}: found on ID {Id}, done.")
        Joint += 1
    Final = {}
    for Each, Id in Parked.items():
        if not Identify.ChangeId(Port, Packets, Id, Each):
            raise SystemExit(f"ID {Id} -> {Each} did not confirm. Power-cycle the servos and run this again.")
        Final[Each] = Each
    Say("\nAll set: " + ", ".join(f"{Joints[Each]} = ID {Each}" for Each in Final))
    return Final


def main() -> None:
    Parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    Parser.add_argument("arm", nargs="?", help="the arm's id in Arms.json (default left)")
    Parser.add_argument("--port", help="a serial port by name instead, for example COM3")
    Args = Parser.parse_args()
    Device = Identify.ResolveDevice(Args.arm, Args.port)
    Port, Packets = scs.PortHandler(Device), scs.PacketHandler(0)
    if not Port.openPort() or not Port.setBaudRate(1_000_000):
        raise SystemExit(f"Cannot open {Device}: is the bridge or another program holding it?")
    try:
        Number(Port, Packets)
    finally:
        Port.closePort()


if __name__ == "__main__":
    sys.exit(main())
