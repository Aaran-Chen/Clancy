"""Offline tests for IdentifyServos.py on the fake servo bus (FakeServoSerial): no real port is ever opened."""
from __future__ import annotations

import unittest

import FakeServoSerial as Fake
import IdentifyServos as Identify


def DeviceWithIdWrites(Positions: dict[int, int]) -> Fake.FakeServoDevice:
    """A fake bus whose servos take a new ID the way an STS3215 does: a write to register 5 with Lock 0 re-addresses it."""
    Device = Fake.FakeServoDevice(Positions)
    Answer = Device.Answer

    def Readdressing(Packet: bytes) -> bytes:
        Id, Instruction = Packet[2], Packet[4]
        Table = Device.Tables.get(Id)
        if Instruction == 3 and Table is not None and Packet[5] == Identify.AddressId and Table[Identify.AddressLock] == 0:
            New = Packet[6]
            Reply = Answer(Packet)
            Device.Tables[New] = Device.Tables.pop(Id)
            return Reply
        return Answer(Packet)
    Device.Answer = Readdressing
    return Device


class FakeClock:
    def __init__(Self) -> None:
        Self.Now = 0.0

    def __call__(Self) -> float:
        return Self.Now

    def Sleep(Self, Seconds: float) -> None:
        Self.Now += Seconds


class TestWatch(unittest.TestCase):
    def Run(Self, Moves: dict[float, dict[int, int]], Timeout: float = 30.0):
        """Moves: time -> the positions from then on (a hand move as a series of steps)."""
        Clock = FakeClock()
        State = {1: 2048, 2: 2048, 3: 2048}

        def Read():
            for At in sorted(Moves):
                if At <= Clock.Now:
                    State.update(Moves[At])
            return dict(State)
        return Identify.WatchForMove(Read, Timeout=Timeout, Clock=Clock, Sleep=Clock.Sleep)

    def test_names_the_servo_that_moved_most(Self) -> None:
        Travel = Self.Run({1.0: {2: 2100}, 1.2: {2: 2300, 1: 2060}, 1.4: {2: 2500}})
        Self.assertEqual(Travel[2], 452)
        Self.assertEqual(Identify.Winner(Travel), (2, True))

    def test_a_jostle_is_not_a_move(Self) -> None:
        Self.assertIsNone(Self.Run({1.0: {1: 2108}}, Timeout=5))

    def test_a_turn_across_zero_is_a_few_steps(Self) -> None:
        Clock = FakeClock()

        def Read():
            return {1: 4080 if Clock.Now < 1 else (4090 if Clock.Now < 1.1 else 200), 2: 2048}
        Travel = Identify.WatchForMove(Read, Clock=Clock, Sleep=Clock.Sleep)
        Self.assertEqual(Travel[1], 216)

    def test_nothing_moved_times_out(Self) -> None:
        Self.assertIsNone(Self.Run({1.0: {1: 2058}}, Timeout=5))

    def test_two_servos_moving_alike_is_not_clear(Self) -> None:
        Travel = Self.Run({1.0: {1: 2300, 3: 2250}})
        Self.assertFalse(Identify.Winner(Travel)[1])

    def test_a_dropped_read_is_skipped(Self) -> None:
        Clock = FakeClock()

        def Read():
            return {1: None, 2: 2048 if Clock.Now < 1 else 2400}
        Travel = Identify.WatchForMove(Read, Clock=Clock, Sleep=Clock.Sleep)
        Self.assertEqual(Travel, {2: 352})


class TestPlan(unittest.TestCase):
    def test_free_target_is_one_write(Self) -> None:
        Self.assertEqual(Identify.PlanWrites(7, 2, {1, 7}), [(7, 2)])

    def test_right_already_writes_nothing(Self) -> None:
        Self.assertEqual(Identify.PlanWrites(3, 3, {3}), [])

    def test_taken_target_is_swapped_through_a_free_id(Self) -> None:
        Self.assertEqual(Identify.PlanWrites(4, 2, {2, 4, 20}), [(2, 21), (4, 2), (21, 4)])

    def test_garbled_or_dropped_replies_mean_shared(Self) -> None:
        Self.assertEqual(Identify.Verdict(20, 0, 20), "ok")
        Self.assertEqual(Identify.Verdict(12, 8, 20), "shared")
        Self.assertEqual(Identify.Verdict(17, 0, 20), "shared")


class TestBus(unittest.TestCase):
    def test_scan_read_and_readdress_on_the_fake_bus(Self) -> None:
        Device = DeviceWithIdWrites({1: 1000, 7: 3000})
        with Fake.Installed(Device):
            Port, Packets, Rate, Found = Identify.OpenBus(Fake.FakePort, MaxId=10)
            try:
                Self.assertEqual((Rate, Found), (1_000_000, [1, 7]))
                Self.assertEqual(Identify.Classify(Port, Packets, Found, Rounds=5), {1: "ok", 7: "ok"})
                Self.assertEqual(Identify.ReadPositions(Port, Packets, Found), {1: 1000, 7: 3000})
                for Old, New in Identify.PlanWrites(7, 2, set(Found)):
                    Self.assertTrue(Identify.ChangeId(Port, Packets, Old, New))
                Self.assertEqual(sorted(Device.Tables), [1, 2])
                Self.assertEqual(Identify.ReadPositions(Port, Packets, [2]), {2: 3000})
                Self.assertEqual(Device.Tables[2][Identify.AddressLock], 1)  # locked again
                # A swap: servo 2 (position 3000) becomes 1 and servo 1 (position 1000) becomes 2.
                for Old, New in Identify.PlanWrites(2, 1, {1, 2}):
                    Self.assertTrue(Identify.ChangeId(Port, Packets, Old, New))
                Self.assertEqual(Identify.ReadPositions(Port, Packets, [1, 2]), {1: 3000, 2: 1000})
            finally:
                Port.closePort()
        Written = {(Id, Address) for Instruction, Id, Address, _ in Device.Received if Instruction == 3}
        Self.assertTrue(all(Address in (Identify.AddressId, Identify.AddressLock) for _, Address in Written),
                        f"only ID and Lock may be written, saw {Written}")


class TestSession(unittest.TestCase):
    """main() end to end on the fake bus, with typed answers and the hand move stubbed."""

    def Session(Device, Answers: list[str], Moved: list[int]) -> list[str]:
        import builtins
        import functools
        import io
        from contextlib import redirect_stdout
        from unittest.mock import patch
        Typed, Moves = iter(Answers), iter(Moved)
        Out = io.StringIO()
        with Fake.Installed(Device), \
                patch.object(builtins, "input", lambda Prompt="": next(Typed)), \
                patch.object(Identify, "OpenBus", functools.partial(Identify.OpenBus, MaxId=30)), \
                patch.object(Identify, "WatchForMove", lambda Read: (lambda Id: {Each: (500 if Each == Id else 0) for Each in Read()})(next(Moves))), \
                patch("sys.argv", ["IdentifyServos.py", "--port", Fake.FakePort]), redirect_stdout(Out):
            Identify.main()
        return Out.getvalue().splitlines()

    def test_three_servos_on_id_1_one_at_a_time(Self) -> None:
        # Only shoulder_pan plugged in, still on the factory ID 1: it's right, but two more ID 1s are coming, so park it.
        Device = DeviceWithIdWrites({1: 1000})
        Lines = TestSession.Session(Device, ["", "y", "y", "q"], Moved=[1])
        Self.assertIn("parked on ID 20", "\n".join(Lines))
        Self.assertEqual(sorted(Device.Tables), [20])
        # shoulder_lift plugged in (factory ID 1): give it 2.
        Device.Tables[1] = DeviceWithIdWrites({1: 2000}).Tables[1]
        TestSession.Session(Device, ["s", "", "y", "y", "q"], Moved=[1])
        Self.assertEqual(sorted(Device.Tables), [2, 20])
        # elbow_flex plugged in (factory ID 1). shoulder_pan (parked on 20) swaps with it to 1, shoulder_lift is already 2,
        # and elbow_flex (now on 20) gets 3.
        Device.Tables[1] = DeviceWithIdWrites({1: 3000}).Tables[1]
        TestSession.Session(Device, ["", "y", "", "", "y", "q"], Moved=[20, 2, 20])
        Self.assertEqual(sorted(Device.Tables), [1, 2, 3])
        Self.assertEqual({Id: Device.Tables[Id][56] | Device.Tables[Id][57] << 8 for Id in Device.Tables},
                         {1: 1000, 2: 2000, 3: 3000})

    def test_the_same_servo_twice_is_refused(Self) -> None:
        Device = DeviceWithIdWrites({4: 1000, 5: 2000})
        Lines = TestSession.Session(Device, ["", "y", "y", "", "q"], Moved=[4, 1])
        Self.assertIn("That's the servo you just marked shoulder_pan. Move shoulder_lift instead.", Lines)
        Self.assertEqual(sorted(Device.Tables), [1, 5])

    def test_a_servo_with_another_joints_number_needs_a_yes(Self) -> None:
        # 2026-11-18: elbow_flex was on the shared ID, the hanging wrist (ID 4) swung along and was renamed 3.
        Device = DeviceWithIdWrites({4: 1000, 5: 2000})
        Lines = TestSession.Session(Device, ["s", "s", "", "n", "q"], Moved=[4])
        Self.assertIn("Left as it is.", Lines)
        Self.assertEqual(sorted(Device.Tables), [4, 5])

    def test_answer_n_writes_nothing(Self) -> None:
        Device = DeviceWithIdWrites({7: 1000})
        Lines = TestSession.Session(Device, ["", "n", "q"], Moved=[7])
        Self.assertIn("Nothing written.", Lines)
        Self.assertEqual(sorted(Device.Tables), [7])


if __name__ == "__main__":
    unittest.main()
