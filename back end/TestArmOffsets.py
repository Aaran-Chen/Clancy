"""Servo offsets per arm (2026-11-18, .claude/TwoArmUi.md): Hold on the left arm moved it. Its servos' Position Correction
(register 31) was 85..2030, and Hold's sag corrections stream in velocity mode, which ignores the register, so a joint
jumps by its offset. Both arms now get the same handling: offsets read at connect, Hold refused while one is not 0 (the
bridge, not only the page), and an offset zeroing flow with the right arm's 2026-09-12 safeguards. Offline: fake buses in
scratch folders; no serial port, live file or live bridge is touched (every arm's files, the primary's too, are in a
scratch folder, and the live back end files are checked unchanged at the end).

Hold      refused (toggle_torque enable, and a bare toggle from coasting) on an arm whose offsets read nonzero at connect,
          on a second arm also while one is unread; Coast, and Hold pressed while holding (a stop), never refused; the
          primary arm's offsets are read at connect and gate it the same way; nothing is written to a servo by a refusal.
Zeroing   only with "ZERO <ARM>" typed, connected, coasting with every servo's torque read off; the backup is written
          first (offsets, positions, saved files), and nothing is written to a servo if it cannot be; each nonzero servo's
          register 31 is written 0 and read back, its Lock as it was; Home and own limits shift by the old offsets; the zero
          pose is stale (moves wait, setup needs it) until recorded again, across a restart too; all 0: nothing written.
State     "arm_setup" for the primary arm, and each other arm's hold_block, zero_pose_stale and setup checks.

Run:  python TestArmOffsets.py
"""
import json
import os
import shutil
import unittest
from unittest.mock import patch

os.environ.setdefault("SO101_DEPTH_CAMERA", "0")
os.environ.setdefault("SO101_RECORDER", "0")

import ArmPorts  # noqa: E402
import bridge_server as Bridge  # noqa: E402
from TestTwoArms import ConnectingBus, Folder, Hub, MakeLeft, Names, RecordedAlignment, Scratch  # noqa: E402
from FakeServoSerial import FakePort, FakeServoDevice, Installed  # noqa: E402
from test_bridge_home import FakeBus  # noqa: E402

LeftOffsets = {"shoulder_pan": 85, "shoulder_lift": 85, "elbow_flex": 85, "wrist_flex": -2023, "wrist_roll": 795, "gripper": 2030}
LiveFiles = [Bridge.BACKEND_ROOT / Name for Name in ("home_preset.json", "gui_limits.json", "CadAlignment.json", "OffsetZeroing.json",
                                                     "servo_offset_zeroing_backup.json")]
LiveBefore = {str(Path_): (Path_.stat().st_mtime_ns if Path_.exists() else None) for Path_ in LiveFiles}
LiveListing = sorted(Path_.name for Path_ in Bridge.BACKEND_ROOT.iterdir())


def ServoWrites(Bus):
    return [Write for Write in Bus.writes if Write[0] in ("Position_Offset", "Torque_Enable", "Goal_Position", "Goal_Speed", "Operating_Mode")]


def CoastingLeft(Name, Offsets=LeftOffsets, Home=True, Limits=True):
    """The left arm connected and coasting, its servos reporting Offsets (register 31) as surveyed at connect, with its own
    Home and limits files when asked."""
    Left, Bus = MakeLeft(Name=Name)
    Left.ArmId = "left"  # (MakeLeft names it after its scratch folder; the page and the confirmation use "left")
    if Home:
        (Left.DataFolder / "home_preset.json").write_text(json.dumps(dict.fromkeys(Names, 1000)), encoding="utf-8")
    if Limits:
        (Left.DataFolder / "gui_limits.json").write_text(json.dumps({"motor_raw_limits": {
            Joint: {"min": 500, "max": 3500, "arc_inverted": False} for Joint in Names}}), encoding="utf-8")
    Left._reload_persistent_data()
    Left.HomeSaved = Left.home_path.is_file()
    for Joint, Value in Offsets.items():
        Bus.registers[("Position_Offset", Joint)] = Value
    Left.ServoOffsets = dict(Offsets)
    Ok, Text = Left.handle_command({"type": "toggle_torque", "enable": False})
    assert Ok and not Bus.torque_enabled, Text
    Bus.writes.clear()
    return Left, Bus


def PrimaryInScratch(Name):
    """The primary arm (ArmId "right") with every file of its own in a scratch folder (DataFolder: its backup and
    OffsetZeroing.json too), never back end/'s."""
    Data = Folder(Name)
    (Data / "CadAlignment.json").write_text(json.dumps(RecordedAlignment()), encoding="utf-8")
    shutil.copyfile(Bridge.BACKEND_ROOT / "home_preset.json", Data / "home_preset.json")
    shutil.copyfile(Bridge.BACKEND_ROOT / "gui_limits.json", Data / "gui_limits.json")

    class ScratchPrimary(Bridge.BridgeController):
        DataFolder = Data
    Right = ScratchPrimary(home_path=Data / "home_preset.json", limits_path=Data / "gui_limits.json", AlignmentPath=Data / "CadAlignment.json")
    Right.RouteResumeThreaded = False
    return Right, Data


class HoldTests(unittest.TestCase):
    def TestHoldIsRefusedOnAnArmWhoseOffsetsAreNotZero(Self):
        Left, Bus = CoastingLeft("hold-refused")
        for Message in ({"type": "toggle_torque", "enable": True}, {"type": "toggle_torque"}):
            with Self.subTest(Message=Message):
                Ok, Text = Left.handle_command(Message)
                Self.assertFalse(Ok)
                Self.assertIn("Hold refused", Text)
                Self.assertIn("wrist flex -2023", Text)
                Self.assertFalse(Left.torque_enabled)
                Self.assertFalse(Bus.torque_enabled, "torque never went on")
                Self.assertEqual(ServoWrites(Bus), [], "nothing written to a servo")
        # Through the bridge's own routing (the page's command names the arm) too.
        with patch.dict(Bridge.SecondArms, {"left": Left}, clear=True):
            Ok, Text = Bridge.RunArmCommand({"type": "toggle_torque", "enable": True, "arm": "left"})
        Self.assertFalse(Ok)
        Self.assertIn("Hold refused", Text)
        Self.assertIn("Hold refused", Left.ArmState()["hold_block"])
        # Coast is never refused; neither is Hold pressed while it already holds (it stops a motion and holds).
        Left.torque_enabled = Bus.torque_enabled = True
        Self.assertTrue(Left.handle_command({"type": "toggle_torque", "enable": True})[0], "Hold while holding: a stop")
        Self.assertTrue(Left.handle_command({"type": "toggle_torque", "enable": False})[0], "Coast")
        Self.assertFalse(Bus.torque_enabled)

    def TestASecondArmWithAnUnreadOffsetIsRefusedToo(Self):
        Left, Bus = CoastingLeft("hold-unread", Offsets={**dict.fromkeys(Names, 0), "gripper": None})
        Ok, Text = Left.handle_command({"type": "toggle_torque", "enable": True})
        Self.assertFalse(Ok)
        Self.assertIn("could not be read on gripper", Text)
        Self.assertFalse(Bus.torque_enabled)

    def TestHoldWorksOnceTheOffsetsAreZero(Self):
        Left, Bus = CoastingLeft("hold-zero", Offsets=dict.fromkeys(Names, 0))
        Self.assertIsNone(Left.HoldBlock())
        Ok, Text = Left.handle_command({"type": "toggle_torque", "enable": True})
        Self.assertTrue(Ok, Text)
        Self.assertTrue(Bus.torque_enabled)

    def TestThePrimaryArmReadsItsOffsetsAtConnectAndIsGatedTheSameWay(Self):
        for Case, Value, Refused in (("zero", 0, False), ("nonzero", 85, True)):
            with Self.subTest(Case):
                Right, _ = PrimaryInScratch(f"primary-{Case}")

                def MakeBus(Port, Value=Value):
                    Bus = ConnectingBus()
                    for Joint, Servo in Right.servos.items():
                        Bus.position[Joint] = Servo.present_raw
                    Bus.registers.update({("Position_Offset", Joint): 0 for Joint in Names})
                    Bus.registers[("Position_Offset", "wrist_roll")] = Value
                    return Bus
                with patch.object(Bridge, "_make_bus", MakeBus), patch.object(ArmPorts, "ComPorts", lambda: list(Hub)):
                    Ok, Text = Right.handle_command({"type": "connect", "port": "COM4", "explicit": True})
                Self.assertTrue(Ok, Text)
                Self.assertEqual(Right.ServoOffsets["wrist_roll"], Value, "read at connect")
                Self.assertIsNotNone(Right.OffsetsReadAt)
                Self.assertEqual(Right.ArmSetupState()["servo_offsets"]["wrist_roll"], Value)
                Right.handle_command({"type": "toggle_torque", "enable": False})
                Ok, Text = Right.handle_command({"type": "toggle_torque", "enable": True})
                Self.assertEqual(not Ok, Refused, Text)
                if Refused:
                    Self.assertIn("right arm", Text)
                    Self.assertIn("wrist roll 85", Right.ArmSetupState()["hold_block"])
        # A primary arm whose offsets were never read (an older connect path) is not refused: they were zeroed 2026-09-12.
        Right, _ = PrimaryInScratch("primary-unread")
        Right.bus, Right.port = FakeBus(), "FAKE"
        Self.assertIsNone(Right.HoldBlock())


class ZeroingTests(unittest.TestCase):
    def TestItNeedsTheTypedConfirmationAndCoast(Self):
        Left, Bus = CoastingLeft("zero-guards")
        for Confirm in (None, "", "zero left", "ZERO RIGHT", "ZERO"):
            Ok, Text = Left.handle_command({"type": "zero_servo_offsets", "confirm": Confirm})
            Self.assertFalse(Ok)
            Self.assertIn("Type ZERO LEFT", Text)
        Left.torque_enabled = Bus.torque_enabled = True
        Ok, Text = Left.handle_command({"type": "zero_servo_offsets", "confirm": "ZERO LEFT"})
        Self.assertFalse(Ok)
        Self.assertIn("Press Coast", Text)
        # The bridge thinks it coasts, but a servo still reads torque on: refused too.
        Left.torque_enabled = False
        Ok, Text = Left.handle_command({"type": "zero_servo_offsets", "confirm": "ZERO LEFT"})
        Self.assertFalse(Ok)
        Self.assertIn("Torque is still on", Text)
        # Another device (the page over the network, with the arm password) never zeroes, even typed and coasting.
        Bus.torque_enabled = False
        Ok, Text = Left.handle_command({"type": "zero_servo_offsets", "confirm": "ZERO LEFT"}, "password")
        Self.assertFalse(Ok)
        Self.assertIn("from the PC the arm is plugged into", Text)
        Self.assertEqual(ServoWrites(Bus), [])
        Self.assertEqual(list(Left.DataFolder.glob("ServoOffsetZeroingBackup-*.json")), [], "no backup either")
        Disconnected, _ = MakeLeft(Name="zero-disconnected", Connected=False)
        Disconnected.ArmId = "left"
        Self.assertIn("Connect the left arm first", Disconnected.handle_command({"type": "zero_servo_offsets", "confirm": "ZERO LEFT"})[1])

    def TestItBacksUpFirstThenZeroesShiftsAndMarksTheZeroPoseStale(Self):
        Left, Bus = CoastingLeft("zero-done")
        Bus.registers.update({("Lock", Joint): 0 for Joint in Names})
        Order = []
        Write, WriteJson = Bus.write, Bridge.BridgeController._WriteJson
        Bus.write = lambda Reg, Name, Value, **Options: (Order.append(("servo", Reg)), Write(Reg, Name, Value, **Options))[1]

        def Json(Path_, Data):
            Order.append(("file", Path_.name))
            WriteJson(Path_, Data)
        with patch.object(Bridge.BridgeController, "_WriteJson", staticmethod(Json)):
            Ok, Text = Left.handle_command({"type": "zero_servo_offsets", "confirm": " ZERO LEFT "})
        Self.assertTrue(Ok, Text)
        Self.assertIn("Record its zero pose again", Text)
        Self.assertTrue(Order[0][0] == "file" and Order[0][1].startswith("ServoOffsetZeroingBackup-left-"), Order[:3])
        Backup = json.loads((Left.DataFolder / Order[0][1]).read_text(encoding="utf-8"))
        Self.assertEqual(Backup["offsets_before"], LeftOffsets)
        Self.assertEqual(Backup["files_before"]["home_preset"], dict.fromkeys(Names, 1000))
        Self.assertIn("velocity mode", Backup["finding"])
        # Every nonzero servo written 0 (Lock opened, closed as it was) and read back; nothing else written.
        Self.assertEqual([Write for Write in Bus.writes if Write[0] == "Position_Offset"], [("Position_Offset", Joint, 0) for Joint in Names])
        Self.assertEqual({Bus.registers[("Position_Offset", Joint)] for Joint in Names}, {0})
        Self.assertEqual([Write[0] for Write in Bus.writes if Write[0] not in ("Position_Offset", "Lock")], [])
        Self.assertEqual({Bus.registers[("Lock", Joint)] for Joint in Names}, {0}, "each Lock as it was")
        Self.assertFalse(Bus.torque_enabled, "nothing energised")
        # Home and its own limits moved with what the servos now report (+ old offset, mod 4096).
        Home = json.loads((Left.DataFolder / "home_preset.json").read_text(encoding="utf-8"))
        Self.assertEqual(Home, {Joint: (1000 + LeftOffsets[Joint]) % 4096 for Joint in Names})
        Limits = json.loads((Left.DataFolder / "gui_limits.json").read_text(encoding="utf-8"))["motor_raw_limits"]
        Self.assertEqual(Limits["wrist_flex"], {"min": (500 - 2023) % 4096, "max": (3500 - 2023) % 4096, "arc_inverted": False})
        Self.assertEqual(Left.home_preset["gripper"], (1000 + 2030) % 4096, "reloaded")
        # Its zero pose is stale: moves wait, its setup needs it, Hold is offered again.
        Self.assertTrue(Left.ZeroPoseStale())
        Self.assertFalse(Left.ZeroPoseRecorded())
        Self.assertIn("no recorded zero pose", Left.MotionGate("move_servo"))
        Self.assertIn("zero pose", Left.SetupNeeds())
        State = Left.ArmState()
        Self.assertTrue(State["zero_pose_stale"])
        Self.assertIsNone(State["hold_block"])
        Self.assertEqual(State["setup"]["checks"]["offsets"], {"ok": True, "text": "all 0"})
        Self.assertEqual(Left.ServoOffsets, dict.fromkeys(Names, 0), "surveyed again")
        Self.assertEqual(json.loads((Left.DataFolder / "Survey.json").read_text(encoding="utf-8"))["Offsets"], dict.fromkeys(Names, 0))
        # Kept across a bridge restart, until the zero pose is recorded again.
        Again = Bridge.SecondArmController(Left.ArmId, {"Data": str(Left.DataFolder), "Mount": "Left"})
        Self.assertTrue(Again.ZeroPoseStale())
        Result = Left.CaptureCadReference(True)
        Self.assertTrue(Result.get("ok"), Result)
        Self.assertFalse(Left.ZeroPoseStale())
        Self.assertTrue(Left.ZeroPoseRecorded())
        Self.assertFalse(Bridge.SecondArmController(Left.ArmId, {"Data": str(Left.DataFolder), "Mount": "Left"}).ZeroPoseStale())

    def TestNothingIsWrittenWhenTheBackupCannotBe(Self):
        Left, Bus = CoastingLeft("zero-nobackup")

        def Fail(Path_, Data):
            raise OSError("disk full")
        with patch.object(Bridge.BridgeController, "_WriteJson", staticmethod(Fail)):
            Ok, Text = Left.handle_command({"type": "zero_servo_offsets", "confirm": "ZERO LEFT"})
        Self.assertFalse(Ok)
        Self.assertIn("Could not write the backup", Text)
        Self.assertEqual(ServoWrites(Bus), [])
        Self.assertEqual({Bus.registers[("Position_Offset", Joint)] for Joint in Names}, set(LeftOffsets.values()))
        Self.assertFalse(Left.ZeroPoseStale())

    def TestAFailedWriteStopsAndKeepsWhatWasDone(Self):
        Left, Bus = CoastingLeft("zero-partial")
        Write = Bus.write

        def Flaky(Reg, Name, Value, **Options):
            if Reg == "Position_Offset" and Name == "elbow_flex":
                raise ConnectionError("no status packet")
            return Write(Reg, Name, Value, **Options)
        Bus.write = Flaky
        Ok, Text = Left.handle_command({"type": "zero_servo_offsets", "confirm": "ZERO LEFT"})
        Self.assertFalse(Ok)
        Self.assertIn("stopped at elbow flex", Text)
        Self.assertEqual([Write[1] for Write in Bus.writes if Write[0] == "Position_Offset"], ["shoulder_pan", "shoulder_lift"])
        Home = json.loads((Left.DataFolder / "home_preset.json").read_text(encoding="utf-8"))
        Self.assertEqual((Home["shoulder_pan"], Home["elbow_flex"]), (1085, 1000), "only the zeroed servos shifted")
        Self.assertTrue(Left.ZeroPoseStale())
        Self.assertIn("Hold refused", Left.HoldBlock(), "the servos left nonzero still block Hold")

    def TestAllZeroWritesNothing(Self):
        Left, Bus = CoastingLeft("zero-none", Offsets=dict.fromkeys(Names, 0))
        Ok, Text = Left.handle_command({"type": "zero_servo_offsets", "confirm": "ZERO LEFT"})
        Self.assertTrue(Ok, Text)
        Self.assertIn("nothing to zero", Text)
        Self.assertEqual(ServoWrites(Bus), [])
        Self.assertEqual(list(Left.DataFolder.glob("ServoOffsetZeroingBackup-*.json")), [])
        Self.assertFalse(Left.ZeroPoseStale())

    def TestTheRealDriverOverTheFakeSerialRefusesHoldThenZeroes(Self):
        # The real FeetechMotorsBus and scservo SDK over FakeServoSerial, the left arm's registers of 2026-11-17/18
        # (register 31 sign-magnitude, bit 11): Hold refused with no torque write; the zeroing writes 0 to each, read back.
        Left, _ = MakeLeft(Name="realdriver", Connected=False)
        Left.ArmId = "left"
        Device = FakeServoDevice({1: 2048, 2: 2048, 3: 2048, 4: 2123, 5: 2004, 6: 2889})
        for Id, Offset in zip(range(1, 7), LeftOffsets.values()):
            Device.Tables[Id][31:33] = ((-Offset | 0x800) if Offset < 0 else Offset).to_bytes(2, "little")
        with Installed(Device):
            Ok, Text = Left.connect(FakePort)
            Self.assertTrue(Ok, Text)
            Self.assertEqual(Left.ServoOffsets, LeftOffsets)
            Self.assertTrue(Left.handle_command({"type": "toggle_torque", "enable": False})[0])
            Self.assertEqual(Device.Torque(), dict.fromkeys(range(1, 7), 0))
            Before = len(Device.Received)
            Ok, Text = Left.handle_command({"type": "toggle_torque", "enable": True})
            Self.assertFalse(Ok)
            Self.assertIn("Hold refused", Text)
            Self.assertFalse([Packet for Packet in Device.Received[Before:] if Packet[0] == 3], "nothing written to a servo")
            Self.assertEqual(Device.Torque(), dict.fromkeys(range(1, 7), 0))
            Locks = {Id: Device.Register(Id, 55) for Id in range(1, 7)}
            Ok, Text = Left.handle_command({"type": "zero_servo_offsets", "confirm": "ZERO LEFT"})
            Self.assertTrue(Ok, Text)
            Self.assertEqual({Id: Device.Register(Id, 31, 2) for Id in range(1, 7)}, dict.fromkeys(range(1, 7), 0))
            Self.assertEqual({Id: Device.Register(Id, 55) for Id in range(1, 7)}, Locks, "each Lock as it was")
            Self.assertEqual(Device.Torque(), dict.fromkeys(range(1, 7), 0), "nothing energised")
            Self.assertEqual(Left.ServoOffsets, dict.fromkeys(Names, 0))
            Self.assertIsNone(Left.HoldBlock())
            Left.disconnect()

    def TestThePrimaryArmZeroesTheSameWayInItsOwnFolder(Self):
        Right, Data = PrimaryInScratch("primary-zero")
        Bus = FakeBus()
        for Joint, Servo in Right.servos.items():
            Bus.position[Joint] = Servo.present_raw
        Bus.configure_motors()
        Bus.registers[("Position_Offset", "shoulder_pan")] = 1449
        Right.bus, Right.port = Bus, "FAKE"
        Right.refresh()
        Right.ReadServoOffsets()
        Self.assertIn("shoulder pan 1449", Right.HoldBlock())
        Ok, Text = Right.handle_command({"type": "zero_servo_offsets", "confirm": "ZERO RIGHT"})
        Self.assertTrue(Ok, Text)
        Self.assertEqual(len(list(Data.glob("ServoOffsetZeroingBackup-right-*.json"))), 1)
        Self.assertTrue((Data / "OffsetZeroing.json").is_file())
        Self.assertTrue(Right.ZeroPoseStale())
        Self.assertIsNone(Right.HoldBlock())
        Self.assertTrue(Right.ArmSetupState()["zero_pose_stale"])


class StateTests(unittest.TestCase):
    def TestTheStateCarriesEachArmsOffsets(Self):
        State = Bridge.StateMessage()
        Self.assertEqual(State["arm_setup_version"], Bridge.ArmSetupVersion)
        Self.assertEqual(set(State["arm_setup"]), {"servo_offsets", "offsets_read_at", "zero_pose_stale", "hold_block"})
        Left = State["arms"]["left"]
        for Key in ("hold_block", "zero_pose_stale", "offsets_read_at", "servo_offsets"):
            Self.assertIn(Key, Left)
        Self.assertEqual(set(Left["setup"]["checks"]), {"servos", "offsets", "angle_limits"})
        Arm, _ = CoastingLeft("state")
        Checks = Arm.ArmState()["setup"]["checks"]
        Self.assertEqual(Checks["servos"]["ok"], True)
        Self.assertEqual(Checks["offsets"]["ok"], False)
        Self.assertIn("wrist flex -2023", Checks["offsets"]["text"])


Cases = (HoldTests, ZeroingTests, StateTests)


def load_tests(Loader, Tests, Pattern):
    Prefixed = unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return unittest.TestSuite(Prefixed.loadTestsFromTestCase(Case) for Case in Cases)


class LiveFilesUntouched(unittest.TestCase):
    def TestNoLiveBackEndFileChanged(Self):
        Self.assertEqual({str(Path_): (Path_.stat().st_mtime_ns if Path_.exists() else None) for Path_ in LiveFiles}, LiveBefore)
        Self.assertEqual(sorted(Path_.name for Path_ in Bridge.BACKEND_ROOT.iterdir()), LiveListing, "no new file in back end/")


if __name__ == "__main__":
    Loader = unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    try:
        Result = unittest.TextTestRunner(verbosity=2).run(unittest.TestSuite(
            [Loader.loadTestsFromTestCase(Case) for Case in Cases] + [Loader.loadTestsFromTestCase(LiveFilesUntouched)]))
    finally:
        shutil.rmtree(Scratch, ignore_errors=True)
    raise SystemExit(not Result.wasSuccessful())
