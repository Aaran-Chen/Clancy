"""The basket drop pose Aaran placed by hand (AI Controlled WebApp/src/lib/BasketDrop.ts BasketDropPose), checked on the CAD.

2026-12-04 00:25 (Aaran): "make the current location the drop off point for large stuff like the cup and smaller is just
lower on the z axis", then "this location for the drop off point or lower". Read from the bridge at 00:25:52 and 00:26:02.
Fake motors only.

Run:  python TestBasketDropPose.py
"""
import json
import unittest

import BasketCollision as Collision
import CadKinematics as Cad
from TestSafety import MakeController

# lib/BasketDrop.ts BasketDropPose and LoweredDropPitchDeg.
PoseRaw = {"shoulder_pan": 2755, "shoulder_lift": 3166, "elbow_flex": 2217, "wrist_flex": 1222, "wrist_roll": 1708, "gripper": 664}
PoseDisplay = (2.07, 9.4, 19.53)
PosePitch = -4.13
LoweredPitch = -20
# The display frame the app and the model use, from the bridge's FK frame (workspace_offset): X = -x - 13.3, Z = z + 4.73.
OffsetZ = 4.732434233134427


def Display(Tip):
    return (-Tip["x"] - 13.3, Tip["y"], Tip["z"] + OffsetZ)


def ModelPoint(X, Y, Z):
    return -(X + 13.3), Y, Z - OffsetZ


class BasketDropPose(unittest.TestCase):
    @classmethod
    def setUpClass(Class):
        Class.Controller, Class.Bus = MakeController()
        Class.World = Collision.CollisionWorld(Class.Controller.arm_geometry, json.load(open("WorkspaceFrame.json")))

    def Angles(Self, Raw):
        for Name, Value in Raw.items():
            Self.Bus.position[Name] = Value
        Self.Controller.refresh()
        return Self.Controller._current_ik_angles()

    def test_frame_matches_the_logged_check_ins(self):
        # Q14 08:20:50 and 08:21:17 check-ins: raw joints and the tip the app reported from them.
        for Raw, Reported in (({"shoulder_pan": 2995, "shoulder_lift": 3577, "elbow_flex": 2298, "wrist_flex": 1240, "wrist_roll": 1526, "gripper": 894}, (-1.713, 15.136, 5.255)),
                              ({"shoulder_pan": 3375, "shoulder_lift": 155, "elbow_flex": 2108, "wrist_flex": 775, "wrist_roll": 1525, "gripper": 887}, (-11.346, 26.986, 0.085))):
            Tip = Display(Cad.Positions(self.Controller.arm_geometry, self.Angles(Raw))[-1])
            for Got, Want in zip(Tip, Reported):
                self.assertAlmostEqual(Got, Want, delta=0.5)

    def test_saved_pose_is_the_saved_point_and_clear(self):
        Angles = self.Angles(PoseRaw)
        Tip = Display(Cad.Positions(self.Controller.arm_geometry, Angles)[-1])
        for Got, Want in zip(Tip, PoseDisplay):
            self.assertAlmostEqual(Got, Want, delta=0.05)
        self.assertAlmostEqual(Cad.Pitch(self.Controller.arm_geometry, Angles), PosePitch, delta=0.05)
        self.assertIsNone(self.World.PoseReason(Angles), "the saved pose touches nothing (basket, robot body, other arm)")

    def test_release_opens_to_0_65_clear_of_the_camera_head(self):
        # Q16 00:49:43: the bridge refused the 0.8 release here (moving jaw against the robot body or camera head).
        Angles = self.Angles(PoseRaw)
        Gripper = self.Controller.servos["gripper"]
        def Open(Fraction):
            return dict(Angles, gripper=self.Controller._ik_angle_from_raw(Gripper, int(Gripper.range_min + Fraction * (Gripper.range_max - Gripper.range_min))))
        self.assertIsNone(self.World.PoseReason(Open(0.65)))
        self.assertIsNone(self.World.PoseReason(Open(0.7)))
        self.assertIsNotNone(self.World.PoseReason(Open(0.8)))

    def test_lowered_drops_reach_and_clear_the_rim(self):
        Seed = self.Angles(PoseRaw)
        Limits = self.Controller._ik_joint_limits()
        for Tenth in range(135, 196, 5):
            X, Y, Z = ModelPoint(PoseDisplay[0], PoseDisplay[1], Tenth / 10)
            Solved = Cad.Solve(self.Controller.arm_geometry, X, Y, Z, wrist_pitch_deg=LoweredPitch, initial_angles=Seed, joint_limits=Limits)
            self.assertTrue(Solved["reachable"], Tenth / 10)
            Angles = dict(Seed)
            Angles.update(Solved["joint_angles_degrees"])
            self.assertIsNone(self.World.PoseReason(Angles), Tenth / 10)


if __name__ == "__main__":
    unittest.main()
