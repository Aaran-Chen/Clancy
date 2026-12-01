"""CheckCapture: the robot's own witnesses decide every capture; the desk in view is never compared (Aaran, 2026-10-31).

The camera is assumed where it was calibrated and the robot's witnesses check it (RobotReference.Check, robot_mode
"desk_absent"): the rim off past its limits blocks, the tape within its limit verifies (with the rim, or alone where the
rim cannot judge), the rim within its limits overrules a tape that is moved or cannot judge (2026-11-01: verified, by the
rim alone), and with the rim not judging a moved tape blocks and one that cannot judge passes as "assumed" with a warning. A calibration with no baseline, or a capture with no depth, still blocks. The desk path (_DeskCapture) is
patched to fail loudly: it must never be called. The tape and the rim are patched here where their own results are
beside the point; TestRobotReference.py and TestShelfCapture.py check them on real frames. No hardware.

Run:  python TestRobotReferenceGate.py
"""
import unittest
from unittest.mock import patch

import numpy as np

import CameraDrift
import RobotCameraReference
import RobotReference

Model = {"fitted_at": "2026-10-02T21:09:22"}
Reference = {"fitted_at": "2026-10-02T21:09:22", "tape_pose": {"wrist_roll_raw": 1570, "gripper_raw": 704}}
Depth = np.zeros((4, 4), np.uint16)
Image = np.zeros((4, 4, 3), np.uint8)
Intrinsics = {"fx": 600.0, "fy": 600.0, "cx": 2.0, "cy": 2.0, "width": 4, "height": 4}
Arm = {"ok": True, "joints": [[0.0, 0.0, 0.0], [0.0, 10.0, 10.0]], "servos_raw": {"wrist_roll": 1420, "gripper": 699}}


def Desk(Ok=False, Code="camera_check_failed", Reason="fewer than 200 cells of the calibrated desk are visible as desk", **Fields):
    Result = {"ok": Ok, "angle_deg": None, "offset_cm": None, "reason": "desk matches the calibration" if Ok else Reason,
              "reference_fitted_at": "2026-10-02T21:09:22", "seq": 7, **Fields}
    if not Ok:
        Result.update(error_code=Code, error=f"desk path: {Code}")
    return Result


Tapes = {"ok": {"tape_check": "ok", "tape_error_cm": 0.52, "tape_model": "roll_aware"},
         "moved": {"tape_check": "moved", "tape_error_cm": 2.66, "tape_model": "roll_aware"},
         "not_visible": {"tape_check": "not_visible", "tape_error_cm": None, "tape_reason": "no tape-sized red blob near where the arm puts the tape"},
         "pose_differs": {"tape_check": "pose_differs", "tape_error_cm": None, "tape_reason": "gripper differs from the calibration's by 300 steps"},
         "arm moving": {"tape_check": "unavailable", "tape_error_cm": None, "tape_reason": "arm moving"},
         "torque off": {"tape_check": "unavailable", "tape_error_cm": None, "tape_reason": "torque off"},
         "ambiguous": {"tape_check": "ambiguous", "tape_error_cm": 0.6, "tape_reason": "more than one red blob near the predicted tape"},
         "no offset": {"tape_check": "unavailable", "tape_error_cm": None, "tape_reason": "the calibration has no tape offset on the gripper"}}
RimMoved = {"rim_check": "moved", "rim_yaw_deg": -3.1, "rim_shift_cm": [0.41, 0.63], "rim_bins": 24, "rim_agreeing_bins": 18}
# The rim not judging: the tape decides alone. Since 2026-11-01 a rim that reads ok overrules a tape that is moved or cannot judge.
RimUnjudged = {"rim_check": "not_judgeable", "rim_reason": "only 12 of 28 cm of the rim are clear, 8 agreeing"}


class GateOrderTests(unittest.TestCase):
    def setUp(Self):
        Self.Patches = [patch.object(CameraDrift, "VerifiedReference", return_value=(Reference, ""))]
        for Patch in Self.Patches:
            Patch.start()

    def tearDown(Self):
        for Patch in reversed(Self.Patches):
            Patch.stop()

    def Capture(Self, DeskResult, Absent, Tape="ok", Rim=None, Depth_=Depth):
        with patch.object(CameraDrift, "_DeskCapture", side_effect=AssertionError("the desk path decided the gate")), \
                patch.object(RobotReference, "TapeCheck", return_value=dict(Tapes[Tape])), \
                patch.object(RobotReference, "RimCheck", return_value=dict(Rim or {"rim_check": "ok", "rim_yaw_deg": 0.2})):
            return CameraDrift.CheckCapture(Depth_, Intrinsics, Model, 7, Image, Arm)

    def TestTheDeskInViewNeverDecides(Self):
        # Whatever the desk in view would have said (it is not asked), the robot's reading decides alone.
        for Name, Result, Tape, Rim, Expected in (("desk passes, tape moved", Desk(Ok=True), "moved", RimUnjudged, (False, "moved")),
                                                  ("desk passes, tape moved, rim ok", Desk(Ok=True), "moved", None, (True, "verified")),
                                                  ("desk moved, tape ok", Desk(Code="camera_moved", Reason="desk plane changed by 0.80 deg"), "ok", None, (True, "verified")),
                                                  ("cluttered desk", Desk(Reason="only 52% of the calibrated desk in view agrees"), "ok", None, (True, "verified")),
                                                  ("desk moved, tape not judged", Desk(Code="desk_changed_unverified", Reason="the desk moved"), "not_visible", RimUnjudged, (True, "assumed"))):
            with Self.subTest(Name):
                Checked = Self.Capture(Result, False, Tape, Rim=Rim)
                Self.assertEqual((Checked["ok"], Checked["robot_check"]), Expected, Checked)
                Self.assertEqual((Checked["alignment_source"], Checked["robot_mode"]), ("robot", RobotReference.DeskAbsent))
                Self.assertNotIn(RobotReference.ShadowKey, Checked)
                Self.assertNotIn("desk_check", Checked)
                Self.assertTrue(Checked["reason"].startswith("the desk is not checked; "), Checked["reason"])

    def TestDeskOutOfViewTheTipTapeDecides(Self):
        Failed = Desk()
        Verified = Self.Capture(Failed, True, "ok")
        Self.assertEqual((Verified["ok"], Verified["alignment_source"], Verified["robot_check"]), (True, "robot", "verified"), Verified)
        Self.assertNotIn("error_code", Verified)
        Self.assertNotIn("desk_check", Verified)
        Self.assertIn("0.52 cm from where the arm puts it", Verified["reason"])
        Self.assertEqual((Verified["seq"], Verified["reference_fitted_at"]), (7, "2026-10-02T21:09:22"))
        Moved = Self.Capture(Failed, True, "moved", Rim=RimUnjudged)
        Self.assertEqual((Moved["ok"], Moved["error_code"], Moved["robot_check"]), (False, "camera_moved", "moved"))
        Self.assertEqual(Moved["error"], "The gripper tip is 2.7 cm from where the calibration at 21:09 puts it, so the camera moved "
                                         "on the robot: recalibrate (Automatic calibration).")
        # The no-plane-at-all failure is out of view too.
        NoPlane = Desk(Reason="no desk plane within 35 deg of the calibrated desk, 30-70 cm away")
        Self.assertEqual(Self.Capture(NoPlane, True, "ok")["robot_check"], "verified")
        # So is a cart-move block whose plane was the basket's own paper (2026-10-06 15:01).
        Beyond = Desk(Reason="fewer than 200 cells ...; the desk moved 6.16 deg / -1.58 cm against the camera since calibration, more than moving the cart does")
        Self.assertEqual(Self.Capture(Beyond, True, "ok")["robot_check"], "verified")
        Unverified = Desk(Code="desk_changed_unverified", Reason="the desk moved 2.0 deg, and the gripper tape could not check the camera")
        Self.assertEqual(Self.Capture(Unverified, True, "moved", Rim=RimUnjudged)["error_code"], "camera_moved")

    def TestTheRimOverrulesATapeThatIsMovedOrCannotJudge(Self):
        # 2026-11-01: in sunlight the tape's blob came and went and the arm's red wire read as the tape 11.39 cm off. The rim,
        # within its limits, says the camera is where it was calibrated: verified by the rim alone, the tape's reading kept.
        for Tape in Tapes:
            if Tape == "ok":
                continue
            with Self.subTest(Tape):
                Checked = Self.Capture(Desk(), True, Tape)
                Self.assertEqual((Checked["ok"], Checked["robot_check"], Checked["robot_witnesses"], Checked["tape_check"]),
                                 (True, "verified", ["rim"], Tapes[Tape]["tape_check"]), Checked)
                Self.assertNotIn("error_code", Checked)
                Self.assertNotIn("warning", Checked)
                Self.assertIn("the gripper tape did not check it", Checked["reason"])

    def TestAnUnjudgeableTipPassesAsAssumedWithAWarning(Self):
        for Tape, Why in (("not_visible", "is not seen where the arm puts it"), ("pose_differs", "the jaw is not where it was at calibration"),
                          ("arm moving", "the arm was moving around the capture"), ("torque off", "the arm's torque is off"),
                          ("ambiguous", "more than one red thing near the gripper"),
                          ("no offset", "the calibration has no tape offset on the gripper")):
            with Self.subTest(Tape):
                Checked = Self.Capture(Desk(), True, Tape, Rim=RimUnjudged)
                Self.assertEqual((Checked["ok"], Checked["robot_check"], Checked["alignment_source"]), (True, "assumed", "robot"), Checked)
                Self.assertNotIn("error_code", Checked)
                Self.assertTrue(Checked["warning"].startswith("Camera assumed where it was calibrated at 21:09: the gripper tip could not be checked ("),
                                Checked["warning"])
                Self.assertIn(Why, Checked["warning"])
                Self.assertEqual(Checked["warning"].count("\n"), 0)

    def TestTheRimBlocksWhenItReadsMovedAndIsNotRequiredWithNoDesk(Self):
        # Either witness off past its limits blocks (2026-10-25): the rim reading moved beside a tape within its limit, or
        # beside a tape that cannot judge (which used to pass as assumed, the tripwire catching it only after the model call).
        for Tape in ("ok", "not_visible"):
            with Self.subTest(Tape):
                Moved = Self.Capture(Desk(), True, Tape, Rim=RimMoved)
                Self.assertEqual((Moved["ok"], Moved["error_code"], Moved["robot_check"], Moved["rim_check"]), (False, "camera_moved", "moved", "moved"))
                Self.assertEqual(Moved["error"], "The camera turned on the robot since calibration at 21:09: the basket's front rim looks 3.10 deg / "
                                                 "0.63 cm off (limits 3 deg / 2 cm). Lock the camera head, then run Automatic calibration.")
                Self.assertNotIn("warning", Moved)
        Both = Self.Capture(Desk(), True, "ok")
        Self.assertEqual((Both["ok"], Both["robot_check"], Both["robot_witnesses"], Both["robot_mode"]), (True, "verified", ["tape", "rim"], "desk_absent"))
        # With no desk in view the rim is not required (Aaran, 2026-10-06): the tape within its limit verifies alone.
        for Rim in ({"rim_check": "unavailable", "rim_reason": RobotReference.NoRimReason},
                    {"rim_check": "not_judgeable", "rim_reason": "only 12 of 28 cm of the rim are clear, 8 agreeing"}):
            with Self.subTest(Rim["rim_check"]):
                Alone = Self.Capture(Desk(), True, "ok", Rim=Rim)
                Self.assertEqual((Alone["ok"], Alone["robot_check"], Alone["robot_witnesses"]), (True, "verified", ["tape"]), Alone)
                Self.assertIn(Rim["rim_reason"], Alone["reason"])
        Assumed = Self.Capture(Desk(), True, "not_visible", Rim={"rim_check": "not_judgeable", "rim_reason": "only 12 of 28 cm"})
        Self.assertEqual((Assumed["ok"], Assumed["robot_check"]), (True, "assumed"))
        # A rim keyframe match that fails outright (RobotCameraReference) is reported, never raised.
        with patch.object(RobotCameraReference, "Check", side_effect=RuntimeError("keyframe unreadable")), \
                patch.object(RobotReference, "RimBaseline", return_value=None):
            Rim = RobotReference.RimCheck(Image, Depth, Intrinsics, Model, Arm)
        Self.assertEqual(Rim["rim_check"], "unavailable")
        Self.assertIn("keyframe unreadable", Rim["rim_reason"])

    def TestAFaultInTheTipCheckFailsClosed(Self):
        # A fault in the check itself is no verdict on the camera: blocked, never passed as assumed.
        with patch.object(RobotReference, "TapeCheck", side_effect=RuntimeError("detector crashed")), \
                patch.object(RobotReference, "RimCheck", return_value={"rim_check": "ok"}):
            Checked = CameraDrift.CheckCapture(Depth, Intrinsics, Model, 7, Image, Arm)
        Self.assertEqual((Checked["ok"], Checked["error_code"], Checked["robot_check"]), (False, "camera_check_failed", "failed"), Checked)
        Self.assertIn("detector crashed", Checked["reason"])
        Self.assertNotIn("warning", Checked)
        Self.assertEqual(CameraDrift.Verdict(Checked), "camera_check_failed")

    def TestUnverifiedOrUnmeasuredCapturesKeepTheirBlocks(Self):
        # No calibration baseline, or no depth: nothing to check against, so the capture blocks before the robot is asked.
        with patch.object(CameraDrift, "VerifiedReference", return_value=(None, "the calibration has no camera-position baseline")), \
                patch.object(RobotReference, "Check", side_effect=AssertionError("the robot was asked")):
            Checked = CameraDrift.CheckCapture(Depth, Intrinsics, Model, 7, Image, Arm)
        Self.assertEqual((Checked["ok"], Checked["error_code"], Checked["reason"]),
                         (False, "camera_not_verified", "the calibration has no camera-position baseline"), Checked)
        Self.assertEqual(CameraDrift.Verdict(Checked), "camera_not_verified")
        with patch.object(RobotReference, "Check", side_effect=AssertionError("the robot was asked")):
            Checked = CameraDrift.CheckCapture(None, Intrinsics, Model, 7, Image, Arm)
        Self.assertEqual((Checked["ok"], Checked["error_code"], Checked["reason"]), (False, "camera_check_failed", "no depth frame for this capture"), Checked)
        Self.assertEqual((Checked["seq"], Checked["reference_fitted_at"]), (7, "2026-10-02T21:09:22"))

    def TestADeskInViewThatDisagreesIsDecidedByTheRobotAlone(Self):
        # The cart-move path's old blocks (2026-10-25 22:15 at the shelf, 2026-10-31 14:57 at the cabinet): the desk
        # is not asked, so they decide nothing; the robot's witnesses decide as with no desk in view.
        Change = {"plane_angle_deg": 4.17, "plane_offset_cm": 3.771, "error_code": "camera_check_failed"}
        Cases = {"beyond a cart": Desk(Reason="only 55% of the calibrated desk in view agrees ...; more than moving the cart does",
                                       tape_check="ok", tape_error_cm=0.58, desk_change=Change),
                 "desk moved beyond a cart": Desk(Code="camera_moved", Reason="desk plane changed by 6.10 deg / +0.20 cm; ... more than moving the cart does",
                                                  tape_check="ok", tape_error_cm=0.5, desk_change=dict(Change, plane_angle_deg=6.1, error_code="camera_moved")),
                 "tape could not judge": Desk(Code="desk_changed_unverified", Reason="the desk moved 2.0 deg ...", tape_check="not_visible",
                                              desk_change=dict(Change, plane_angle_deg=2.0))}
        for Name, Result in Cases.items():
            with Self.subTest(Name):
                Verified = Self.Capture(Result, False, "ok")
                Self.assertEqual((Verified["ok"], Verified["alignment_source"], Verified["robot_mode"], Verified["robot_check"], Verified["robot_witnesses"]),
                                 (True, "robot", "desk_absent", "verified", ["tape", "rim"]), Verified)
                Self.assertNotIn("error_code", Verified)
                Moved = Self.Capture(Result, False, "ok", Rim=RimMoved)
                Self.assertEqual((Moved["ok"], Moved["error_code"], Moved["robot_check"]), (False, "camera_moved", "moved"))
                Self.assertIn("limits 3 deg / 2 cm", Moved["error"])  # widened 2026-11-01
                Self.assertEqual(Self.Capture(Result, False, "moved", Rim=RimUnjudged)["error_code"], "camera_moved")
                # The tape alone verifies where the rim cannot judge; a tape that cannot judge is assumed, with a warning.
                Alone = Self.Capture(Result, False, "ok", Rim={"rim_check": "unavailable", "rim_reason": RobotReference.NoRimReason})
                Self.assertEqual((Alone["ok"], Alone["robot_check"], Alone["robot_witnesses"]), (True, "verified", ["tape"]), Alone)
                Unjudged = Self.Capture(Result, False, "not_visible", Rim=RimUnjudged)
                Self.assertEqual((Unjudged["ok"], Unjudged["robot_check"]), (True, "assumed"), Unjudged)
                Self.assertIn("warning", Unjudged)

    def TestVerdictNamesEachOutcome(Self):
        Self.assertEqual(CameraDrift.Verdict(Desk(Ok=True)), "desk_verified")
        Self.assertEqual(CameraDrift.Verdict(dict(Desk(Ok=True), desk_remeasured=True)), "desk_remeasured")
        Self.assertEqual(CameraDrift.Verdict(Self.Capture(Desk(), True, "ok")), "verified")
        Self.assertEqual(CameraDrift.Verdict(Self.Capture(Desk(), True, "not_visible", Rim=RimUnjudged)), "assumed")
        Self.assertEqual(CameraDrift.Verdict(Self.Capture(Desk(), True, "moved", Rim=RimUnjudged)), "camera_moved")
        Self.assertEqual(CameraDrift.Verdict(Self.Capture(Desk(), True, "moved")), "verified")  # the rim overrules it (2026-11-01)
        Self.assertEqual(CameraDrift.Verdict(Desk(Code="camera_not_verified")), "camera_not_verified")


def load_tests(Loader, Tests, Pattern):
    """`python -m unittest TestRobotReferenceGate` runs the Test* methods too (unittest names this hook)."""
    Prefixed = unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return Prefixed.loadTestsFromTestCase(GateOrderTests)


if __name__ == "__main__":
    Loader = unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    Result = unittest.TextTestRunner(verbosity=2).run(Loader.loadTestsFromTestCase(GateOrderTests))
    raise SystemExit(not Result.wasSuccessful())
