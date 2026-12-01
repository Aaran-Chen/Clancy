"""Each arm's Cartesian target (2026-11-18, ArmIkVersion; Aaran: "it will switch between each arm as I switch between which
arm I'm controlling while in the manual. For now, the inverse kinematics thingy only shows up for the right arm"). The left
arm takes set_target, toggle_elbow and send_ik in its own model frame (its zero pose, its limits, its mount and collision
world, the right arm where it stands), POST /ik/preview takes "arm", and its state carries "ik". Every gate the left arm's
joint moves pass holds for its tip moves too. Offline: fake buses (test_bridge_home.FakeBus) and the real FeetechMotorsBus
over FakeServoSerial, scratch folders; no serial port, camera, live bridge or live back-end file is touched.

Preview   in its own frame (the same tip the right arm previews lands elsewhere for it), with the solved pose in URDF
          degrees for the page's 3D view; refused before its zero pose; /ik/preview routes by "arm".
Send      a tip move runs on its own bus only, on a checked route; refused before its zero pose, with nonzero offsets,
          unconfirmed mount, coasting, while the right arm moves (one at a time), and with anything but a plain target.
State     "ik": its staged target and elbow, its tip and pitch while live with a zero pose, its IK limits.

Run:  python TestArmIk.py
"""
import os
import unittest
from unittest.mock import patch

os.environ.setdefault("SO101_DEPTH_CAMERA", "0")
os.environ.setdefault("SO101_RECORDER", "0")

import bridge_server as Bridge  # noqa: E402
from FakeServoSerial import FakePort, FakeServoDevice, Installed  # noqa: E402
from TestSafety import LocalClient  # noqa: E402
from TestTwoArms import MakeLeft, Names, Pair, Scratch, tearDownModule as RemoveScratch  # noqa: E402

LiveFiles = [Bridge.BACKEND_ROOT / Name for Name in ("home_preset.json", "gui_limits.json", "CadAlignment.json")]
LiveBefore = {str(Path_): (Path_.stat().st_mtime_ns if Path_.exists() else None) for Path_ in LiveFiles}


def Near(Arm, Dz=2.0):
    """A target Dz cm above the arm's tip now, at its wrist pitch now (its own frame)."""
    Ik = Arm.ArmState()["ik"]
    Tip = Ik["tip_cm"]
    return {"x": Tip["x"], "y": Tip["y"], "z": Tip["z"] + Dz, "wrist_pitch": Ik["tip_pitch"]}


class PreviewTests(unittest.TestCase):
    def setUp(Self):
        Self.Right, Self.RightBus, Self.Left, Self.LeftBus = Pair()

    def TestItsPreviewIsInItsOwnFrameWithItsPoseForThe3dView(Self):
        Target = Near(Self.Left)
        Result = Self.Left.preview_ik(Target)
        Self.assertTrue(Result["ok"], Result)
        Self.assertTrue(Result["reachable"], Result)
        Self.assertEqual(Result["arm"], Self.Left.ArmId)
        Expected = Bridge.Cad.ToUrdf(Result["angles"], Self.Left.arm_geometry["CadAlignment"])
        for Joint in Names:
            Self.assertAlmostEqual(Result["urdf_deg"][Joint], Bridge.math.degrees(Expected[Joint]), places=1)
        # Its tip is the mirror of the right arm's (it stands at the right arm's Home mirrored): its own frame.
        Right = Bridge.forward_tip_position(Self.Right.arm_geometry, Self.Right._current_ik_angles())
        Self.assertAlmostEqual(Self.Left.ArmState()["ik"]["tip_cm"]["x"], -Right["x"], delta=4.0)
        Self.assertNotIn("urdf_deg", Self.Right.preview_ik(Target), "the right arm's preview is as it was")

    def TestNoPreviewBeforeItsZeroPose(Self):
        Left, _ = MakeLeft(Name="ik-unrecorded", Recorded=False)
        Result = Left.preview_ik({"x": 0, "y": 20, "z": 10, "wrist_pitch": 0})
        Self.assertFalse(Result["ok"])
        Self.assertIn("no recorded zero pose", Result["status"])

    def TestTheHttpPreviewRoutesByArm(Self):
        Target = Near(Self.Left)
        with patch.object(Bridge, "controller", Self.Right), patch.dict(Bridge.SecondArms, {"left": Self.Left}, clear=True):
            Client = LocalClient()
            Reply = Client.post("/ik/preview", json={**Target, "arm": "left"}).json()
            Self.assertTrue(Reply["ok"] and Reply["reachable"], Reply)
            Self.assertEqual(Reply["arm"], "left")
            Primary = Client.post("/ik/preview", json=Target).json()
            Self.assertNotIn("arm", Primary, "no arm: the primary's preview, as before")
            Self.assertFalse(Client.post("/ik/preview", json={**Target, "arm": "middle"}).json()["ok"])
            State = Bridge.StateMessage()
        Self.assertEqual(State["arm_ik_version"], Bridge.ArmIkVersion)
        Ik = State["arms"]["left"]["ik"]
        Self.assertEqual(set(Ik), {"target_cm", "wrist_pitch", "elbow_mode", "tip_cm", "tip_pitch", "joint_limits"})
        Self.assertIsNotNone(Ik["tip_cm"])

    def TestItsTipIsKnownOnlyWhileLive(Self):
        Self.Left.servos["wrist_flex"].FeedbackOk = False
        Self.assertIsNone(Self.Left.ArmState()["ik"]["tip_cm"])
        Unrecorded, _ = MakeLeft(Name="ik-tipless", Recorded=False)
        Self.assertIsNone(Unrecorded.ArmState()["ik"]["tip_cm"])

    def TestSetTargetAndElbowAreItsOwn(Self):
        Target = Near(Self.Left, 1.0)
        Ok, Text = Self.Left.handle_command({"type": "set_target", "arm": "left", **Target})
        Self.assertTrue(Ok, Text)
        Self.assertAlmostEqual(Self.Left.ArmState()["ik"]["target_cm"]["z"], Target["z"], places=2)
        Before = Self.Right.elbow_mode
        Ok, Text = Self.Left.handle_command({"type": "toggle_elbow", "arm": "left"})
        Self.assertTrue(Ok, Text)
        Self.assertNotEqual(Self.Left.ArmState()["ik"]["elbow_mode"], Before)
        Self.assertEqual(Self.Right.elbow_mode, Before, "the right arm's elbow is its own")


class SendTests(unittest.TestCase):
    def setUp(Self):
        Self.Right, Self.RightBus, Self.Left, Self.LeftBus = Pair()

    def Send(Self, Arm=None, **Extra):
        Arm = Arm or Self.Left
        return Arm.handle_command({"type": "send_ik", "arm": Arm.ArmId, "target": Near(Arm), **Extra})

    def TestATipMoveRunsOnItsOwnBusOnACheckedRoute(Self):
        Before = list(Self.RightBus.writes)
        Ok, Text = Self.Send()
        Self.assertTrue(Ok, Text)
        Self.assertIsNotNone(Self.Left.MotionRoute)
        Self.assertEqual(set(Self.Left.MotionRoute["Peers"]), {Self.Right.ArmId}, "certified against the right arm")
        Self.assertTrue(Self.LeftBus.writes)
        Self.assertEqual(Self.RightBus.writes, Before, "nothing reached the right arm's bus")

    def TestOnlyAPlainTargetIsTaken(Self):
        for Extra in ({"scene_id": "s1"}, {"plan_id": "p1"}, {"until_contact": True}, {"gripper_raw": 2000}):
            Ok, Text = Self.Send(**Extra)
            Self.assertFalse(Ok, Extra)
            Self.assertIn("plain tip move", Text)
        Ok, Text = Self.Left.handle_command({"type": "send_ik", "arm": "left"})
        Self.assertFalse(Ok)
        Self.assertIn("needs a target", Text)
        Self.assertFalse(Self.LeftBus.writes)

    def TestEveryGateOfItsJointMovesHolds(Self):
        Unrecorded, Bus = MakeLeft(Name="ik-gate-zero", Recorded=False)
        Ok, Text = Unrecorded.handle_command({"type": "send_ik", "target": {"x": 0, "y": 20, "z": 10, "wrist_pitch": 0}})
        Self.assertFalse(Ok)
        Self.assertIn("no recorded zero pose", Text)
        Self.assertFalse(Bus.writes)
        Offsets, Bus = MakeLeft(Name="ik-gate-offsets", Offsets=85)
        Ok, Text = Self.Send(Offsets)
        Self.assertFalse(Ok)
        Self.assertIn("nonzero Position Correction", Text)
        Self.assertFalse(Bus.writes)
        Unconfirmed, Bus = MakeLeft(Name="ik-gate-mount", MountOk=False)
        Ok, Text = Self.Send(Unconfirmed)
        Self.assertFalse(Ok)
        Self.assertIn("mount is not confirmed", Text)
        Self.assertFalse(Bus.writes)
        Self.Left.handle_command({"type": "toggle_torque", "enable": False})
        Self.LeftBus.writes.clear()
        Ok, Text = Self.Send()
        Self.assertFalse(Ok)
        Self.assertIn("enable Hold", Text)
        Self.assertIsNone(Self.Left.MotionRoute)

    def TestOneArmMovesAtATime(Self):
        for Arm in (Self.Right, Self.Left):
            Arm.ArmsConfig = {**Arm.ArmsConfig, "Motion": "one-at-a-time"}
        Self.Right.servos["elbow_flex"].command_raw = Self.Right.servos["elbow_flex"].present_raw + 50  # the right arm streaming
        Ok, Text = Self.Send()
        Self.assertFalse(Ok)
        Self.assertIn("the right arm is moving or about to", Text)
        Self.assertIsNone(Self.Left.MotionRoute)


class RealDriverTests(unittest.TestCase):
    def TestATipMoveOverTheRealDriverOnTheFakeSerial(Self):
        """The real FeetechMotorsBus and scservo SDK over FakeServoSerial: connect (offsets read 0, windows cleared), Hold,
        then a tip move 2 cm up: refused nothing, a checked route started, goals written to its servos only."""
        Left, _ = MakeLeft(Name="ik-realdriver", Connected=False)
        Left.ArmId = "left"
        Device = FakeServoDevice({1: 2048, 2: 1400, 3: 2700, 4: 2300, 5: 2048, 6: 2048})
        with Installed(Device):
            Ok, Text = Left.connect(FakePort)
            Self.assertTrue(Ok, Text)
            Self.assertEqual(Left.ServoOffsets, dict.fromkeys(Names, 0))
            Ok, Text = Left.handle_command({"type": "toggle_torque", "enable": True})
            Self.assertTrue(Ok, Text)
            Self.assertIsNone(Left.ArmState()["motion_gate"])
            Target = Near(Left)
            Preview = Left.preview_ik(Target)
            Self.assertTrue(Preview["ok"] and Preview["reachable"], Preview)
            Before = len(Device.Received)
            Ok, Text = Left.handle_command({"type": "send_ik", "arm": "left", "target": Target})
            Self.assertTrue(Ok, Text)
            Self.assertIsNotNone(Left.MotionRoute)
            for _ in range(5):
                Left.refresh()
            Self.assertTrue([Packet for Packet in Device.Received[Before:] if Packet[0] in (3, 0x83)], "commands reached its servos")
            Left.handle_command({"type": "stop_motion"})
            Left.disconnect()


class LiveFilesTests(unittest.TestCase):
    def TestNoLiveFileWasTouched(Self):
        Self.assertEqual({str(Path_): (Path_.stat().st_mtime_ns if Path_.exists() else None) for Path_ in LiveFiles}, LiveBefore)


Cases = (PreviewTests, SendTests, RealDriverTests, LiveFilesTests)


def load_tests(Loader, Tests, Pattern):
    Prefixed = unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return unittest.TestSuite(Prefixed.loadTestsFromTestCase(Case) for Case in Cases)


def tearDownModule():
    RemoveScratch()


if __name__ == "__main__":
    Loader = unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    try:
        Result = unittest.TextTestRunner(verbosity=2).run(unittest.TestSuite(Loader.loadTestsFromTestCase(Case) for Case in Cases))
    finally:
        tearDownModule()
    raise SystemExit(not Result.wasSuccessful())
