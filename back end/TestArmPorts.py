"""Arms are told apart by their adapters' USB serial numbers, never by COM order (ArmPorts.py; 2026-11-17: both arms'
bus boards on one USB hub, COM4 the right arm, COM3 the second). Offline: fake port listings and the fake motor bus, no
serial port is opened.

Listing  each port's arm from Arms.json; a serial two adapters share is nobody's; a listing that fails identifies nothing.
Order    /ports lists the primary arm first whatever COM number or list position Windows gave it.
Connect  an automatic connect opens only the primary arm's own adapter; the second arm's port is refused even on a
         Connect click; a port no arm claims connects only on a click; nothing is opened for a refused connect.

Run:  python TestArmPorts.py
"""
import json
import os
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

os.environ.setdefault("SO101_DEPTH_CAMERA", "0")
os.environ.setdefault("SO101_RECORDER", "0")
Scratch = Path(tempfile.mkdtemp(prefix="TestArmPorts"))
os.environ.setdefault("SO101_REMOTE_PASSWORD_FILE", str(Scratch / "RemotePassword.json"))
os.environ.setdefault("SO101_CONNECT_INTENT_FILE", str(Scratch / "ConnectIntent.json"))

import ArmPorts  # noqa: E402
import bridge_server as Bridge  # noqa: E402
from TestSafety import LocalClient, MakeController  # noqa: E402
from test_bridge_home import FakeBus  # noqa: E402

RightSerial, LeftSerial = "5AE6083452", "5AE6085304"


class ConnectingBus(FakeBus):
    """The fake motor bus as connect meets the arm (TestRemoteAccess's): it opens, and the Goal_Position seeds energise it."""

    def connect(Self):
        Self.is_connected = True

    def configure_motors(Self, acceleration: int = 0, goal_speed: int = 0) -> None:
        super().configure_motors(acceleration, goal_speed)
        Self.torque_enabled = True


def Port(Device, Serial, Vid=0x1A86, Pid=0x55D3):
    """A comports() entry as pyserial gives it on Windows."""
    return SimpleNamespace(device=Device, serial_number=Serial, vid=Vid, pid=Pid,
                           description=f"USB-Enhanced-SERIAL CH343 ({Device})", location="1-1.3")


Hub = [Port("COM4", RightSerial), Port("COM3", LeftSerial)]   # as on 2026-11-17
Swapped = [Port("COM3", RightSerial), Port("COM4", LeftSerial)]  # the right arm on COM3, listed first by Windows
LeftFirst = [Port("COM3", LeftSerial), Port("COM4", RightSerial)]  # Windows lists the second arm first


class ArmsFileTests(unittest.TestCase):
    def TestTheRepositoryArmsFileNamesBothAdapters(Self):
        Arms = ArmPorts.LoadArms()
        Self.assertEqual(Arms["Primary"], "right")
        Self.assertEqual(ArmPorts.ArmSerial("right", Arms), RightSerial)
        Self.assertEqual(ArmPorts.ArmSerial("left", Arms), LeftSerial)
        Self.assertEqual(Bridge.controller.ArmId, "right", "the bridge's controller drives the primary arm")

    def TestAMissingFileIdentifiesNothing(Self):
        Arms = ArmPorts.LoadArms(Scratch / "NoSuchArms.json")
        Self.assertEqual(Arms["Primary"], "right")
        Self.assertIsNone(ArmPorts.ArmSerial("right", Arms))
        Self.assertIsNone(ArmPorts.ArmForSerial(RightSerial, Arms))

    def TestAnUnreadableFileIdentifiesNothing(Self):
        File = Scratch / "BrokenArms.json"
        File.write_text("{ not json", encoding="utf-8")
        Self.assertIsNone(ArmPorts.ArmForSerial(RightSerial, ArmPorts.LoadArms(File)))


class ListingTests(unittest.TestCase):
    def Listing(Self, Ports):
        with patch.object(ArmPorts, "ComPorts", lambda: list(Ports)):
            return ArmPorts.ListPorts()

    def TestEachPortIsTheArmItsSerialSays(Self):
        for Ports in (Hub, Swapped, LeftFirst):
            Listing = Self.Listing(Ports)
            Arms = {Each["device"]: Each["arm"] for Each in Listing}
            Expected = {Each.device: "right" if Each.serial_number == RightSerial else "left" for Each in Ports}
            Self.assertEqual(Arms, Expected)
            Self.assertEqual(ArmPorts.PortForArm("right", Listing), next(P.device for P in Ports if P.serial_number == RightSerial))

    def TestSerialsMatchWhateverTheirCase(Self):
        Listing = Self.Listing([Port("COM9", RightSerial.lower())])
        Self.assertEqual(Listing[0]["arm"], "right")

    def TestAnUnknownAdapterIsNoArm(Self):
        Listing = Self.Listing([*Hub, Port("COM7", "DEADBEEF"), Port("COM1", None, None, None)])
        Self.assertEqual([Each["arm"] for Each in Listing], ["right", "left", None, None])

    def TestASerialTwoAdaptersShareIsNobodys(Self):
        Listing = Self.Listing([Port("COM4", RightSerial), Port("COM8", RightSerial), Port("COM3", LeftSerial)])
        Self.assertEqual([Each["arm"] for Each in Listing], [None, None, "left"])
        Self.assertIsNone(ArmPorts.PortForArm("right", Listing))
        Self.assertTrue(ArmPorts.Identify("COM4", Listing)["ambiguous"])

    def TestAFailedListingIdentifiesNothing(Self):
        def Fails():
            raise OSError("SetupAPI failed")
        with patch.object(ArmPorts.serial.tools.list_ports, "comports", Fails):
            Self.assertEqual(ArmPorts.ListPorts(), [])
            Self.assertIsNone(ArmPorts.Identify("COM4")["arm"])

    def TestPortSpellingsAreOnePort(Self):
        Listing = Self.Listing(Hub)
        for Spelling in ("COM4", "com4", "\\\\.\\COM4", " COM4 "):
            Self.assertEqual(ArmPorts.Identify(Spelling, Listing)["arm"], "right", Spelling)
        Self.assertFalse(ArmPorts.Identify("COM44", Listing)["listed"])

    def TestThePrimaryArmIsListedFirst(Self):
        for Ports in (Hub, Swapped, LeftFirst):
            Listing = Self.Listing([Port("COM1", None, None, None), *Ports, Port("COM7", "DEADBEEF")])
            Order = ArmPorts.SortedDevices(Listing)
            Right = next(P.device for P in Ports if P.serial_number == RightSerial)
            Left = next(P.device for P in Ports if P.serial_number == LeftSerial)
            Self.assertEqual(Order, [Right, Left, "COM1", "COM7"])

    def TestThePortsEndpointKeepsItsListAndGivesTheDetailOnRequest(Self):
        with patch.object(ArmPorts, "ComPorts", lambda: list(LeftFirst)):
            Client = LocalClient()
            Self.assertEqual(Client.get("/ports").json(), ["COM4", "COM3"], "an older page's ports[0] is the right arm")
            Report = Client.get("/ports", params={"detail": 1}).json()
        Self.assertEqual(Report["primary"], "right")
        Self.assertEqual(Report["arms"]["right"], {"label": "right arm", "usb_serial": RightSerial, "port": "COM4"})
        Self.assertEqual(Report["arms"]["left"]["port"], "COM3")
        Self.assertEqual(Report["order"], ["COM4", "COM3"])
        Self.assertEqual({Each["device"]: Each["label"] for Each in Report["ports"]}, {"COM3": "left arm", "COM4": "right arm"})


class ConnectTests(unittest.TestCase):
    def setUp(Self):
        Self.Controller, _ = MakeController()
        Self.Controller.disconnect(disable_torque=True)
        Self.Controller.DisconnectIntent = None
        Self.Opened = []

        def MakeBus(Port):
            Bus = ConnectingBus()
            for Name, Servo in Self.Controller.servos.items():
                Bus.position[Name] = Servo.present_raw
            Self.Opened.append(Port)
            return Bus
        for Patcher in (patch.object(Bridge, "_make_bus", MakeBus), patch.object(Bridge, "controller", Self.Controller)):
            Patcher.start()
            Self.addCleanup(Patcher.stop)
        Self.Ports(Hub)

    def Ports(Self, Ports):
        Patcher = patch.object(ArmPorts, "ComPorts", lambda: list(Ports))
        Patcher.start()
        Self.addCleanup(Patcher.stop)

    def Connect(Self, Port, Explicit=False, Access="local"):
        Message = {"type": "connect", "port": Port, **({"explicit": True} if Explicit else {})}
        return Self.Controller.handle_command(Message, Access)

    def TestAnAutomaticConnectOpensTheRightArmWhateverItsComNumber(Self):
        for Ports, Right in ((Hub, "COM4"), (Swapped, "COM3"), (LeftFirst, "COM4")):
            with Self.subTest(Right=Right):
                Self.Ports(Ports)
                Ok, Text = Self.Connect(Right)
                Self.assertTrue(Ok, Text)
                Self.assertEqual(Self.Opened[-1], Right)
                Self.Controller.disconnect(disable_torque=True)
                Self.Controller.DisconnectIntent = None

    def TestTheSecondArmsPortIsNeverConnectedAsTheRightArm(Self):
        for Ports, Left in ((Hub, "COM3"), (Swapped, "COM4"), (LeftFirst, "COM3")):
            Self.Ports(Ports)
            for Explicit in (False, True):
                with Self.subTest(Left=Left, Explicit=Explicit):
                    Ok, Text = Self.Connect(Left, Explicit)
                    Self.assertFalse(Ok)
                    Self.assertIn(f"{Left} is the left arm (USB serial {LeftSerial}), not the right arm", Text)
        Self.assertEqual(Self.Opened, [], "no serial port was opened")
        Self.assertFalse(Self.Controller.arm_connected)

    def TestAPortNoArmClaimsConnectsOnlyOnAClick(Self):
        Self.Ports([*Hub, Port("COM7", "DEADBEEF")])
        Ok, Text = Self.Connect("COM7")
        Self.assertFalse(Ok)
        Self.assertIn("Not connecting COM7 by itself: it is not the right arm's adapter", Text)
        Self.assertIn("COM7 has USB serial DEADBEEF", Text)
        Self.assertEqual(Self.Opened, [])
        Ok, Text = Self.Connect("COM7", Explicit=True)
        Self.assertTrue(Ok, Text)
        Self.assertEqual(Self.Opened, ["COM7"], "a Connect click is the operator's decision, as before")

    def TestNothingConnectsByItselfWhenThePortsCannotBeListed(Self):
        Self.Ports([])
        for Name in ("COM4", "COM3", "FAKE", ""):
            Ok, Text = Self.Connect(Name)
            Self.assertFalse(Ok, Name)
            Self.assertIn("Not connecting", Text)
        Self.assertEqual(Self.Opened, [])

    def TestTheOtherRulesStillComeFirst(Self):
        Ok, Text = Self.Connect("COM4", Access="password")
        Self.assertIn("only when its Connect button is pressed", Text)
        Self.Controller.DisconnectIntent = {"by": "this PC", "at": "now"}
        Ok, Text = Self.Connect("COM4")
        Self.assertIn("disconnected on purpose", Text)
        Self.assertEqual(Self.Opened, [])

    def TestTheSocketRefusesTheSecondArmsPortAndSaysWhy(Self):
        Self.Ports(LeftFirst)
        with LocalClient().websocket_connect("/ws", headers={"origin": "http://127.0.0.1:5181"}) as Socket:
            Self.assertEqual(Socket.receive_json()["type"], "state")
            Socket.send_json({"type": "connect", "port": "COM3"})
            for _ in range(400):
                Reply = Socket.receive_json()
                if Reply.get("type") == "status":
                    break
            Self.assertFalse(Reply["ok"])
            Self.assertIn("COM3 is the left arm", Reply["text"])
            Self.assertIn("The right arm is on COM4", Reply["text"])
        Self.assertEqual(Self.Opened, [])


Cases = (ArmsFileTests, ListingTests, ConnectTests)


def load_tests(Loader, Tests, Pattern):
    """`python -m unittest TestArmPorts` runs the Test* methods too (unittest names this hook)."""
    Prefixed = unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return unittest.TestSuite(Prefixed.loadTestsFromTestCase(Case) for Case in Cases)


if __name__ == "__main__":
    Loader = unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    Result = unittest.TextTestRunner(verbosity=2).run(unittest.TestSuite(Loader.loadTestsFromTestCase(Case) for Case in Cases))
    raise SystemExit(not Result.wasSuccessful())
