"""Read-only survey of a second arm's servo bus: which IDs answer, at which baud, and their registers.

    python SurveyArm.py left            the arm's port from its USB serial (Arms.json, ArmPorts.py)
    python SurveyArm.py left --json F   also write everything read to F

Nothing is ever written to a servo: every packet that leaves is a PING or a READ (any other instruction raises before
it is sent), so no torque, goal, lock or EEPROM change can happen. The primary arm is refused (the bridge owns its
port; GET /servo/dump reads its registers). It pings IDs 0-253 at 1 Mbaud, then at the STS3215's other rates if nothing
answered, and reads registers 0-86 of every ID found, Present_Position ten times.

2026-11-17, the left arm on COM3: no byte came back at any rate (servo power off, or the bus cable unplugged).
"""
from __future__ import annotations

import argparse
import json
import sys
import time

import scservo_sdk as scs

import ArmPorts

Rates = (1_000_000, 500_000, 250_000, 128_000, 115_200, 57_600, 38_400)
Joints = {1: "shoulder_pan", 2: "shoulder_lift", 3: "elbow_flex", 4: "wrist_flex", 5: "wrist_roll", 6: "gripper"}


def ReadOnly() -> None:
    """Every packet the SDK sends must be a PING (1) or a READ (2): FF FF id length instruction ..."""
    Handler = type(scs.PacketHandler(0))
    Send = Handler.txPacket

    def Guarded(Self, Port, Packet):
        if Packet[4] not in (1, 2):
            raise RuntimeError(f"instruction {Packet[4]} refused: this survey only pings and reads")
        return Send(Self, Port, Packet)
    Handler.txPacket = Guarded


def Word(Data: list[int], At: int) -> int:
    return Data[At] | (Data[At + 1] << 8)


def Signed(Value: int, Bit: int = 15) -> int:
    return -(Value & ~(1 << Bit)) if Value & (1 << Bit) else Value


def Decode(Data: list[int]) -> dict[str, int]:
    """STS3215 registers 0-86 by name (offset reg 31 is sign-magnitude at bit 11, load at bit 10)."""
    return {"firmware_major": Data[0], "firmware_minor": Data[1], "model_number": Word(Data, 3), "id": Data[5],
            "baud_index": Data[6], "return_delay": Data[7], "status_return_level": Data[8],
            "min_angle_limit": Word(Data, 9), "max_angle_limit": Word(Data, 11), "max_temperature_c": Data[13],
            "max_voltage_dv": Data[14], "min_voltage_dv": Data[15], "max_torque": Word(Data, 16), "phase": Data[18],
            "unload_condition": Data[19], "led_alarm": Data[20], "p": Data[21], "d": Data[22], "i": Data[23],
            "min_startup_force": Word(Data, 24), "cw_dead_zone": Data[26], "ccw_dead_zone": Data[27],
            "protection_current": Word(Data, 28), "angular_resolution": Data[30],
            "position_offset": Signed(Word(Data, 31), 11), "operating_mode": Data[33], "protective_torque": Data[34],
            "protection_time": Data[35], "overload_torque": Data[36], "torque_enable": Data[40],
            "acceleration": Data[41], "goal_position": Signed(Word(Data, 42)), "goal_time": Word(Data, 44),
            "goal_speed": Signed(Word(Data, 46)), "torque_limit": Word(Data, 48), "lock": Data[55],
            "present_position": Signed(Word(Data, 56)), "present_speed": Signed(Word(Data, 58)),
            "present_load": Signed(Word(Data, 60), 10), "voltage_dv": Data[62], "temperature_c": Data[63],
            "status": Data[65], "moving": Data[66], "present_current": Signed(Word(Data, 69)),
            "maximum_velocity_limit": Data[84], "maximum_acceleration": Data[85]}


def Read(Packets, Port, Id: int, Address: int, Length: int) -> list[int] | None:
    for _ in range(3):
        Data, Comm, _ = Packets.readTxRx(Port, Id, Address, Length)
        if Comm == scs.COMM_SUCCESS and len(Data) == Length:
            return [int(Each) for Each in Data]
    return None


def Survey(Device: str) -> dict:
    ReadOnly()
    Port, Packets = scs.PortHandler(Device), scs.PacketHandler(0)
    if not Port.openPort():
        raise SystemExit(f"Cannot open {Device} (is another program holding it?)")
    Report = {"port": Device, "baud": None, "ids": [], "servos": {}}
    try:
        for Rate in Rates:
            if not Port.setBaudRate(Rate):
                continue
            Found = [Id for Id in range(254) if Packets.ping(Port, Id)[1] == scs.COMM_SUCCESS]
            print(f"{Rate} baud: {'IDs ' + ', '.join(map(str, Found)) if Found else 'nothing answers'}")
            if Found:
                Report["baud"], Report["ids"] = Rate, Found
                break
        for Id in Report["ids"]:
            Pings = [Packets.ping(Port, Id) for _ in range(20)]
            Low, High = Read(Packets, Port, Id, 0, 71), Read(Packets, Port, Id, 71, 16)
            Positions = []
            for _ in range(10):
                Value, Comm, _ = Packets.read2ByteTxRx(Port, Id, 56)
                if Comm == scs.COMM_SUCCESS:
                    Positions.append(Signed(Value))
                time.sleep(0.02)
            Report["servos"][Id] = {"pings_ok": sum(Each[1] == scs.COMM_SUCCESS for Each in Pings), "pings": 20,
                                    "raw": (Low or []) + (High or []) if Low and High else None,
                                    "registers": Decode(Low + High) if Low and High else None, "positions": Positions}
    finally:
        Port.closePort()
    return Report


def main() -> None:
    Parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    Parser.add_argument("arm", help="the arm's id in Arms.json, for example left")
    Parser.add_argument("--json", help="write everything read to this file")
    Args = Parser.parse_args()
    Arms = ArmPorts.LoadArms()
    if Args.arm not in Arms["Arms"]:
        raise SystemExit(f"No arm {Args.arm!r} in Arms.json (arms: {', '.join(Arms['Arms'])})")
    if Args.arm == Arms["Primary"]:
        raise SystemExit(f"The {ArmPorts.ArmLabel(Args.arm, Arms)} is the bridge's: read it with GET /servo/dump instead")
    Device = ArmPorts.PortForArm(Args.arm)
    if Device is None:
        raise SystemExit(f"The {ArmPorts.ArmLabel(Args.arm, Arms)}'s adapter (USB serial {ArmPorts.ArmSerial(Args.arm, Arms)}) "
                         "is not plugged in")
    print(f"{ArmPorts.ArmLabel(Args.arm, Arms)} on {Device} (USB serial {ArmPorts.ArmSerial(Args.arm, Arms)}), read only")
    Report = Survey(Device)
    for Id, Servo in Report["servos"].items():
        R = Servo["registers"]
        if R is None:
            print(f"ID {Id}: answers pings ({Servo['pings_ok']}/20) but a full register read failed")
            continue
        print(f"ID {Id} ({Joints.get(Id, '?')}): model {R['model_number']}, firmware {R['firmware_major']}.{R['firmware_minor']}, "
              f"pings {Servo['pings_ok']}/20, position {R['present_position']} (samples {min(Servo['positions'], default='-')}.."
              f"{max(Servo['positions'], default='-')}), torque {R['torque_enable']}, lock {R['lock']}, mode {R['operating_mode']}, "
              f"offset {R['position_offset']}, limits {R['min_angle_limit']}..{R['max_angle_limit']}, {R['voltage_dv'] / 10:.1f} V, "
              f"{R['temperature_c']} C, status {R['status']}, P/D/I {R['p']}/{R['d']}/{R['i']}, unload {R['unload_condition']}")
    if not Report["ids"]:
        print("No servo answered at any rate: check the arm's servo power supply and the cable from the bus board to the "
              "first servo, then run this again.")
    if Args.json:
        with open(Args.json, "w", encoding="utf-8") as File:
            json.dump(Report, File, indent=1)


if __name__ == "__main__":
    sys.exit(main())
