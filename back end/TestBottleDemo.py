"""The bottle demo's geometry and sequence (BottleDemo.py), offline: the CAD kinematics and collision models of both arms,
no hardware. A handover both arms reach and that clears; the left jaws reach the cap from above; the ratchet sequence;
when the cap counts as free; what a grip can hold against the twist.

Run:  python TestBottleDemo.py
"""
import copy
import json
import os
import time
import unittest
from unittest.mock import patch

import numpy as np

os.environ.setdefault("SO101_DEPTH_CAMERA", "0")
os.environ.setdefault("SO101_RECORDER", "0")

import BottleDemo as Demo  # noqa: E402
import BasketCollision as Collision  # noqa: E402
import CadKinematics as Cad  # noqa: E402
import bridge_server as Bridge  # noqa: E402
from TestTwoArms import Folder, MakeLeft  # noqa: E402


class GeometryTests(unittest.TestCase):
    @classmethod
    def setUpClass(Class):
        Class.Right = Bridge.BridgeController()
        Class.Left, _ = MakeLeft(Name="bottle-demo", Connected=False)
        Class.Limits = (Class.Right._ik_joint_limits(), Class.Left._ik_joint_limits())
        Class.Handover = Demo.FindHandover(Class.Right.arm_geometry, Class.Left.arm_geometry, *Class.Limits)

    def TestTheMountsAreMirrorImages(Self):
        Shift = Demo.MountShift("Right", "Left")
        np.testing.assert_allclose(Shift, [26.6, 0.0, 0.0], atol=1e-3)  # a right-frame point is 26.6 cm further +X for the left
        np.testing.assert_allclose(Demo.MountShift("Left", "Right"), -Shift)

    def TestAHandoverExistsThatBothArmsReachAndThatClears(Self):
        Poses = Self.Handover
        Self.assertIsNotNone(Poses, "no handover pose both arms reach")
        CapTop = np.array(Poses["cap_top"])
        # Where the tips really are (forward kinematics of the solved angles), each in its own frame.
        Right = Cad.Positions(Self.Right.arm_geometry, Poses["right_grip"])[-1]
        np.testing.assert_allclose([Right[A] for A in "xyz"], CapTop - [0, 0, Demo.GripBelowCapCm], atol=0.35)
        Self.assertAlmostEqual(Cad.Pitch(Self.Right.arm_geometry, Poses["right_grip"]), 0.0, delta=3.0)
        Left = Cad.Positions(Self.Left.arm_geometry, Poses["left_cap"])[-1]
        np.testing.assert_allclose([Left[A] for A in "xyz"], CapTop - [0, 0, Demo.CapGripBelowTopCm] + Demo.MountShift(), atol=0.35)
        Self.assertAlmostEqual(Cad.Pitch(Self.Left.arm_geometry, Poses["left_cap"]), Poses["left_pitch"], delta=3.0)
        Self.assertIsNone(Demo.HandoverClearance(Poses, Self.Right.arm_geometry, Self.Left.arm_geometry))
        # In front of the cart, between the arms (the right pan axis is x 0 in its frame, the left's x -26.6).
        Self.assertTrue(-26.6 < CapTop[0] < 0.0 and CapTop[1] > 10.0, CapTop)
        print(f"  the first plan's handover (FindHandover; the demo runs PlanStance): cap top at "
              f"{np.round(CapTop, 1).tolist()} (right frame), left wrist {Poses['left_pitch']:.0f} deg")

    def TestTheLeftArmMayNotTouchTheBottlesBodyOrTheRightArm(Self):
        Poses = dict(Self.Handover)
        # The left jaws pushed 6 cm down from the cap: into the bottle's body. Refused.
        CapTop = np.array(Poses["cap_top"])
        Deep = Demo.Solve(Self.Left.arm_geometry, CapTop - [0, 0, 6.0] + Demo.MountShift(), -90.0)
        if Deep is not None:
            Reason = Demo.HandoverClearance({**Poses, "left_cap": Deep}, Self.Right.arm_geometry, Self.Left.arm_geometry)
            Self.assertIsNotNone(Reason)
            Self.assertTrue("the bottle" in Reason or "right arm" in Reason, Reason)
        # The bottle and its cap: the cap is the only part the left jaws may close on, above the body.
        Boxes = Demo.BottleBoxes(CapTop)
        Self.assertAlmostEqual(Boxes["cap"][1][2], CapTop[2])
        Self.assertAlmostEqual(Boxes["neck"][1][2], Boxes["cap"][0][2])
        Self.assertAlmostEqual(Boxes["body"][1][2], Boxes["neck"][0][2])

    def TestTheRightGripHoldsTheBottleClearOfTheLeftGripperComingDown(Self):
        Poses = Self.Handover
        Links, _ = Cad.Forward(Self.Right.arm_geometry, {**{J: 0.0 for J in Cad.JointNames}, **Poses["right_grip"]})
        Highest = max(float((Links[Box["Link"]][:3, :3] @ np.array(Corner) + Links[Box["Link"]][:3, 3])[2])
                      for Box in Collision.Model["ArmBoxes"] if Box["Link"] in ("gripper_link", "moving_jaw_so101_v1_link")
                      for Corner in np.array(np.meshgrid(*np.array(Box["BoundsCm"]).T)).T.reshape(-1, 3))
        Self.assertLess(Highest, Poses["cap_top"][2] - Demo.Bottle["CapHeightCm"], "the right gripper stays below the cap")


class SequenceTests(unittest.TestCase):
    def TestTheRatchetClosesTwistsOpensAndTwistsBack(Self):
        Steps = Demo.RatchetSteps(2)
        Self.assertEqual([Step["kind"] for Step in Steps], ["close", "twist", "open", "untwist"] * 2)
        Self.assertTrue(all(Step["grip"] == "firm" for Step in Steps if Step["kind"] == "close"))
        Self.assertEqual({Step["degrees"] for Step in Steps if Step["kind"] == "twist"}, {Demo.RatchetDegrees})
        Self.assertEqual([Step for Step in Steps if Step.get("judge")], [Steps[1], Steps[5]], "judged after each twist")
        Self.assertLessEqual(4, Demo.MaxRatchetCycles)

    def TestTheCapIsFreeWhenItRisesOrStopsResisting(Self):
        Self.assertEqual(Demo.CapFree([])[0], False)
        Held = [{"peak_load": 300, "tip_z": 10.0}, {"peak_load": 280, "tip_z": 10.1}]
        Self.assertFalse(Demo.CapFree(Held)[0])
        Self.assertTrue(Demo.CapFree(Held + [{"peak_load": 260, "tip_z": 10.4}])[0])
        Free, Why = Demo.CapFree(Held + [{"peak_load": 60, "tip_z": 10.1}])
        Self.assertTrue(Free)
        Self.assertIn("nothing holds it", Why)

    def TestWhatAGripHoldsAgainstTheTwist(Self):
        # Two jaws, friction 0.5: the stall's ~28 N on the cap (r 1.5 cm) holds 0.42 N m; the grasp hold's ~2 N (72 of 1000
        # units, GripStrength.py) 0.03 N m. On the bottle (r 3.25 cm) 0.91 and 0.065 N m.
        self_check = Demo.GripTorqueEstimate
        Self.assertAlmostEqual(self_check(28, 1.5), 0.42, places=2)
        Self.assertAlmostEqual(self_check(2, 1.5), 0.03, places=2)
        Self.assertAlmostEqual(self_check(28, 3.25), 0.91, places=2)


class StanceTests(unittest.TestCase):
    """The stance's pieces (PlanStance's search itself is the planner's: TestBottleDemoRun runs the sequence)."""

    @classmethod
    def setUpClass(Class):
        Class.Right = Bridge.BridgeController()
        Class.Left, _ = MakeLeft(Name="bottle-stance", Connected=False)

    def TestTheLeanTiltsTheFingersAndTheJawsStaySquareToTheBottle(Self):
        Upright = np.array([0.0, 0.0, -1.0])
        for Lean in (0.0, 20.0, 35.0):
            Self.assertAlmostEqual(np.degrees(Demo.LeanPitch(np.array([0.0, 1.0]), Upright, Lean)), -Lean, places=6)
        Axis, Toward = Demo.Unit([0.1, 0.2, -0.97]), Demo.Unit([-0.6, 0.8])
        for Lean in (0.0, 20.0, 35.0):
            Pitch = Demo.LeanPitch(Toward, Axis, Lean)
            Fingers = np.array([np.cos(Pitch) * Toward[0], np.cos(Pitch) * Toward[1], np.sin(Pitch)])
            Self.assertAlmostEqual(float(Fingers @ Axis), np.sin(np.radians(Lean)), places=9)
            Self.assertGreater(np.cos(Pitch), 0, "the fingers point out from the arm")

    def TestATiltedBottleIsASolidAsItLies(Self):
        Axis = Demo.Unit([0.3, 0.4, -0.866])
        Item = Demo.BottleItem([-20.0, 20.0, 8.0], Axis, Demo.StandingBottle, 3.0)
        Box = Item["box"]
        Rotation = np.array(Box["rotation"])
        np.testing.assert_allclose(Rotation.T @ Rotation, np.eye(3), atol=1e-9)
        np.testing.assert_allclose(Rotation[:, 2], Axis, atol=1e-9)
        Self.assertAlmostEqual(Box["half"][2], (Demo.StandingBottle["HeightCm"] - 3.0) / 2)
        # Beside the cap, under the bound's top corner but off the tilted body: clear as it lies.
        Entry = Collision.OrientedItem(Item)
        Beside = np.array([-20.0, 20.0, 8.0]) + 3.5 * Demo.AxisBasis(Axis)[0] + 1.0 * Axis
        Self.assertFalse(Collision.OtherArmOverlap(Entry, Beside, np.eye(3), np.full(3, 0.2)))
        Self.assertTrue(Collision.OtherArmOverlap(Entry, np.array(Box["center"]), np.eye(3), np.full(3, 0.2)))
        # In the left frame it moves with the mount (the CAD's: a shift along x).
        Moved = Demo.Frames(None).Item(Item)
        np.testing.assert_allclose(np.subtract(Moved["box"]["center"], Box["center"]), Demo.MountShift("Right", "Left"), atol=1e-9)

    def TestTheTwistTurnsTheJawsAboutTheCapsAxisAndTheRollOneWay(Self):
        # The preferred stance, on whatever roll limits this machine has (gui_limits.json: the live arm's arc sits 180 deg
        # from the committed one's, 2026-11-18, so the twist starts from the other side of the cap there).
        Left, Mount = Self.Left, Demo.Frames(None)
        CapTop = np.array(Demo.PreferredPresent)
        Pitch = Demo.CapPitches[0]
        Base = Demo.Solve(Left.arm_geometry, Mount.Point(CapTop - [0.0, 0.0, Demo.CapGripBelowTopCm]), Pitch, Left._ik_joint_limits())
        Self.assertIsNotNone(Base)
        Axis = Demo.Unit(Demo.GripperAxes(Left.arm_geometry, Base)[1])
        Centre = Mount.Point(CapTop) + Demo.CapGripBelowTopCm * Axis
        Yaw, _ = Demo.ChooseYaw(Left, Centre, Axis, Pitch)
        Poses = None
        for Try in Demo.YawTries(Yaw):
            Poses = Demo.CapPoses(Left, Centre, Axis, Pitch, Try)
            if Poses and Demo.RollInside(Left, [Pose["wrist_roll"] for Pose in Poses["twist"]]) is None:
                break
            Poses = None
        Self.assertIsNotNone(Poses, "the left reaches the cap and turns it, the roll inside its arc")
        Radius = Demo.StandingBottle["CapDiameterCm"] / 2
        for Pose in Poses["twist"]:
            Closing, Fingers, Tip = Demo.GripperAxes(Left.arm_geometry, Pose)
            Off = Tip - Centre
            Self.assertAlmostEqual(float(np.linalg.norm(Off - (Off @ Axis) * Axis)), Radius, delta=0.35, msg="the pad on the cap")
            Self.assertGreater(float(Fingers @ Axis), np.cos(np.radians(4)), "the fingers along the cap's axis")
        Self.assertIsNone(Demo.RollInside(Left, [Pose["wrist_roll"] for Pose in Poses["twist"]]))
        Turned = np.degrees(np.arccos(np.clip(Demo.GripperAxes(Left.arm_geometry, Poses["twist"][0])[0]
                                              @ Demo.GripperAxes(Left.arm_geometry, Poses["twist"][-1])[0], -1, 1)))
        Self.assertAlmostEqual(Turned, Demo.RatchetDegrees, delta=4)
        # Turning back, the open jaws' fixed pad stands off the cap.
        Back = Poses["untwist"][len(Poses["untwist"]) // 2]
        Tip = Demo.GripperAxes(Left.arm_geometry, Back)[2] - Centre
        Self.assertGreater(float(np.linalg.norm(Tip - (Tip @ Axis) * Axis)), Radius + Demo.UntwistClearCm - 0.35)

    def TestTheRightArmPicksTheBottleOffTheDesk(Self):
        Pick = Demo.PickPoses(Self.Right, 1.0, Demo.StandingBottle, Lean=Demo.HoldLeans[0])
        Self.assertIsNotNone(Pick)
        Self.assertGreaterEqual(Pick["spot_cm"][1], Demo.DeskFrontEdgeYCm + Demo.StandingBottle["DiameterCm"] / 2)
        Tip = Demo.GripperAxes(Self.Right.arm_geometry, Pick["hold"])[2]
        Self.assertAlmostEqual(float(Tip[2]), Demo.DeskZCm + Demo.PickHeightCm, delta=0.3)
        Lifted = Demo.GripperAxes(Self.Right.arm_geometry, Pick["up"][-1])[2]
        Self.assertAlmostEqual(float(Lifted[2] - Tip[2]), Demo.PickLiftCm, delta=0.3)
        # Every roll a position of the servo: an IK roll off its arc converts to the arc's end (the jaws turned).
        Rolls = [Pose["wrist_roll"] for Pose in [Pick["approach"], *Pick["in"], Pick["hold"], *Pick["up"]]]
        Self.assertIsNone(Demo.RollInside(Self.Right, Rolls, Demo.RollReachMarginDegrees, OneWay=False))
        for Roll in Rolls:
            Servo = Self.Right.servos["wrist_roll"]
            Self.assertAlmostEqual(Self.Right._ik_angle_from_raw(Servo, Self.Right._ik_raw_from_angle(Servo, Roll)), Roll, delta=0.1)

    def TestThePlanHoldsOnEitherRollWindow(Self):
        """The committed gui_limits.json, and the live arm's of 2026-11-18 (wrist_roll 2446..2616 inverted where the file
        says 374..571: the roll's arc 180 deg round, its middle at 4 deg instead of -175). The twist then starts from the
        other side of the cap (YawTries); every planned roll of both arms is a position of its servo."""
        # (Both windows spelled out: on the live machine this file is the live one.)
        Base = json.loads(Bridge.DEFAULT_LIMITS.read_text(encoding="utf-8"))
        Committed, Live = copy.deepcopy(Base), copy.deepcopy(Base)
        Committed["motor_raw_limits"]["wrist_roll"] = {"min": 374, "max": 571, "arc_inverted": True}
        Live["motor_raw_limits"]["wrist_roll"] = {"min": 2446, "max": 2616, "arc_inverted": True}
        Scratch = Folder("bottle-roll-windows")
        Middles = {}
        for Name, Limits in (("committed", Committed), ("live", Live)):
            File = Scratch / f"gui_limits_{Name}.json"
            File.write_text(json.dumps(Limits), encoding="utf-8")
            with patch.object(Bridge, "DEFAULT_LIMITS", File):  # the left carries the right's limits over from it
                Right = Bridge.BridgeController(limits_path=File)
                Left, _ = MakeLeft(Name=f"bottle-roll-{Name}", Connected=False)
                Middles[Name] = Demo.RollMiddle(Left)
                Plan, Why = Demo.PlanStance(Right, Left, Deadline=time.monotonic() + 120)
                Self.assertIsNotNone(Plan, f"{Name}: {Why}")
                for Key in ("approach", "hold"):
                    Self.assertIsNone(Demo.RollInside(Right, [Plan["pick"][Key]["wrist_roll"]], Demo.RollReachMarginDegrees, OneWay=False), Name)
                Self.assertIsNone(Demo.RollInside(Right, [Plan["present"]["hold"]["wrist_roll"]], Demo.RollReachMarginDegrees, OneWay=False), Name)
                Self.assertIsNone(Demo.RollInside(Left, [Pose["wrist_roll"] for Pose in Plan["left"]["twist"]]), Name)
                for Run in ("descent", "untwist", "away"):
                    Self.assertIsNone(Demo.RollInside(Left, [Pose["wrist_roll"] for Pose in Plan["left"][Run]],
                                                      Demo.RollReachMarginDegrees, OneWay=False), f"{Name} {Run}")
        Self.assertAlmostEqual(abs(Middles["live"] - Middles["committed"]), 179.1, delta=2.0)

    def TestTheLeftWaitsFoldedClearOfTheBottleHeldUp(Self):
        Rest = Demo.LeftRest(Self.Right)
        Self.assertEqual(Rest["wrist_flex"], Demo.WaitWristFlexDegrees)
        World = Collision.CollisionWorld(Self.Left.arm_geometry, {"RobotFrame": {"ControlledArm": "Left"}})
        Self.assertIsNone(World.PoseReason(Rest), "clear of its own basket and body")
        Front = max(Box["bounds"][1][1] for Box in Demo.RestPeers(Self.Right, Self.Left))
        Self.assertLess(Front, 15.0, "the whole arm (grown by the peer tolerance) within 15 cm in front")


Cases = (GeometryTests, SequenceTests, StanceTests)


def load_tests(Loader, Tests, Pattern):
    Prefixed = unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return unittest.TestSuite(Prefixed.loadTestsFromTestCase(Case) for Case in Cases)


if __name__ == "__main__":
    Loader = unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    Result = unittest.TextTestRunner(verbosity=2).run(unittest.TestSuite(Loader.loadTestsFromTestCase(Case) for Case in Cases))
    raise SystemExit(not Result.wasSuccessful())
