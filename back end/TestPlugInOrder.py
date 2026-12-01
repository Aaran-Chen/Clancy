"""Offline test for PlugInOrder.py on the fake servo bus: today's left arm, plugged in one servo at a time."""
from __future__ import annotations

import unittest
from unittest.mock import patch

import scservo_sdk as scs

import FakeServoSerial as Fake
import PlugInOrder
from TestIdentifyServos import DeviceWithIdWrites


def QuickScan(Port, Packets):
    return {Id for Id in range(31) if Packets.ping(Port, Id)[1] == scs.COMM_SUCCESS}


class TestPlugInOrder(unittest.TestCase):
    def test_todays_left_arm(Self) -> None:
        # 2026-11-18 21:00: shoulder_pan on 2, shoulder_lift and elbow_flex both on 1, wrist_flex on 3, roll 5, gripper 6.
        Arriving = [(2, 100), (1, 200), (1, 300), (3, 400), (5, 500), (6, 600)]  # (ID, position) in chain order
        Device = DeviceWithIdWrites(dict([Arriving[0]]))
        Step = iter(range(1, 7))

        def Ask(Prompt):
            Index = next(Step)
            if Index > 1:  # plug in the next servo
                Id, Position = Arriving[Index - 1]
                Device.Tables[Id] = DeviceWithIdWrites({Id: Position}).Tables[Id]
            return ""
        with Fake.Installed(Device), patch.object(PlugInOrder, "Scan", QuickScan):
            Port, Packets = scs.PortHandler(Fake.FakePort), scs.PacketHandler(0)
            Port.openPort()
            Port.setBaudRate(1_000_000)
            Final = PlugInOrder.Number(Port, Packets, Ask=Ask, Say=lambda *_: None)
            Port.closePort()
        Self.assertEqual(Final, {1: 1, 2: 2, 3: 3, 4: 4, 5: 5, 6: 6})
        Positions = {Id: int.from_bytes(Device.Tables[Id][56:58], "little") for Id in Device.Tables}
        Self.assertEqual(Positions, {1: 100, 2: 200, 3: 300, 4: 400, 5: 500, 6: 600})

    def test_two_new_at_once_is_refused(Self) -> None:
        Device = DeviceWithIdWrites({2: 100, 7: 200})
        Answers = iter(["", "q"])
        Said = []
        with Fake.Installed(Device), patch.object(PlugInOrder, "Scan", QuickScan):
            Port, Packets = scs.PortHandler(Fake.FakePort), scs.PacketHandler(0)
            Port.openPort()
            Port.setBaudRate(1_000_000)
            PlugInOrder.Number(Port, Packets, Ask=lambda _: next(Answers), Say=Said.append)
            Port.closePort()
        Self.assertIn("Expected 1 new servo, found 2", Said[0])
        Self.assertEqual(sorted(Device.Tables), [2, 7])


if __name__ == "__main__":
    unittest.main()
