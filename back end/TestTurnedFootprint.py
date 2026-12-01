"""An object's footprint's long side (DepthGeometry _OrientedFootprint, 2026-11-18). Offline.

The 2026-11-18 20:20 "grab the tape measure" (Aaran's "ruler", .claude/RulerGrab-2026-11-18.md): the bridge measured every
footprint as its 5-95% extent along X and Y, so the tape measure standing on its edge, turned about 45 deg from the arm's
jaws, read 3.1 x 5.4 and the planner could not tell which way its narrow side faced. Now MeasureBox also reports "yaw_deg"
(its long side's direction from +X, -90 to 90) and "oriented_size_cm" ([long, short] along and across it) where the
footprint has a clear long side (OrientedMinRatio, OrientedMinDifferenceCm), and object_locator sends both with the object.
Everything it measured before is unchanged. The recorded frames: back end/TestFixtures/RulerGrab-2026-11-18 (the depth
around the box, as the whole frame measures). Never opens the camera or talks to the bridge.

Run:  python TestTurnedFootprint.py
"""
import json
import math
import unittest

import cv2
import numpy as np

import DepthGeometry as DG
import RecordedCaptures as RC

Fixture = json.loads(RC.Fixture("RulerGrab-2026-11-18", "Capture.json").read_text(encoding="utf-8"))
Width, Height = 1280, 720


def Rectangle(Long, Short, YawDeg, Centre=(10.0, 35.0), Step=0.1, Rng=None):
    """A filled rectangle's points seen from above (display XY), turned YawDeg."""
    Along, Across = np.meshgrid(np.arange(-Long / 2, Long / 2, Step), np.arange(-Short / 2, Short / 2, Step))
    Points = np.stack([Along.ravel(), Across.ravel()], axis=1)
    if Rng is not None:
        Points = Points + Rng.normal(0, 0.15, Points.shape)
    Yaw = math.radians(YawDeg)
    Turn = np.array([[math.cos(Yaw), -math.sin(Yaw)], [math.sin(Yaw), math.cos(Yaw)]])
    return Points @ Turn.T + np.asarray(Centre)


def AngleOff(A, B):
    return abs((A - B + 90.0) % 180.0 - 90.0)


class OrientedFootprintTests(unittest.TestCase):
    def TestATurnedRectangleReportsItsLongSideAndSizes(Self):
        Rng = np.random.default_rng(3)
        for Yaw in (-80, -45, -10, 0, 30, 60, 89):
            with Self.subTest(Yaw=Yaw):
                Result = DG._OrientedFootprint(Rectangle(6.5, 3.4, Yaw, Rng=Rng))
                Self.assertIsNotNone(Result)
                Self.assertLessEqual(AngleOff(Result[0], Yaw), 2.0, Result)
                Self.assertTrue(-90 < Result[0] <= 90, Result)
                # The 5-95% convention of size_cm: 90% of each side.
                Self.assertAlmostEqual(Result[1][0], 0.9 * 6.5, delta=0.4)
                Self.assertAlmostEqual(Result[1][1], 0.9 * 3.4, delta=0.4)

    def TestASquareOrRoundTopHasNoDirection(Self):
        Self.assertIsNone(DG._OrientedFootprint(Rectangle(5.0, 5.0, 20)))
        Rng = np.random.default_rng(1)
        Disc = Rng.uniform(-1, 1, (4000, 2))
        Self.assertIsNone(DG._OrientedFootprint(Disc[np.hypot(*Disc.T) <= 1] * 3.0))
        # Long by less than the ratio (5.5 x 4.6) or by under a centimetre (2.0 x 1.4): none either.
        Self.assertIsNone(DG._OrientedFootprint(Rectangle(5.5, 4.6, 30)))
        Self.assertIsNone(DG._OrientedFootprint(Rectangle(2.0, 1.4, 30)))
        Self.assertIsNone(DG._OrientedFootprint(Rectangle(2.0, 1.0, 30)[:10]))  # too few points


class RecordedTapeMeasureTests(unittest.TestCase):
    """The 20:20:03 and 20:20:45 /locates of the tape measure (the 20:20:25 one read the gripper over it)."""

    @classmethod
    def setUpClass(Class):
        Class.Model = Fixture["model"]
        Class.Camera = {Key: Class.Model[Key] for Key in ("fx", "fy", "cx", "cy", "dist")} | {"width": Width, "height": Height}

    def Measure(Self, Frame):
        Depth = np.zeros((Height, Width), np.uint16)
        Crop = cv2.imread(str(RC.Fixture("RulerGrab-2026-11-18", Frame["depth"])), cv2.IMREAD_UNCHANGED)
        U, V = Frame["origin"]
        Depth[V:V + Crop.shape[0], U:U + Crop.shape[1]] = Crop
        return DG.MeasureBox(Depth, tuple(Frame["box"]), Self.Camera, Self.Model, float(Self.Model["table_z"]), Frame["mirrored"])

    def TestItsLongSideIsMeasuredTurnedFromTheJaws(Self):
        Frames = [Frame for Frame in Fixture["frames"] if Frame["clock"] in ("20:20:03", "20:20:45")]
        Self.assertEqual([Frame["seq"] for Frame in Frames], [674433, 675041])
        # The right arm's pan axis (X -13.3, Y 0): the jaws at a level wrist close square to the line from it.
        for Frame, (Yaw, Size) in zip(Frames, ((-74.7, [5.7, 2.4]), (-82.3, [6.7, 3.4]))):
            with Self.subTest(Frame["clock"]):
                Result, Recorded = Self.Measure(Frame), Frame["recorded"]
                Self.assertTrue(Result["ok"], Result)
                Self.assertEqual((Result["yaw_deg"], Result["oriented_size_cm"]), (Yaw, Size))
                # Where it is and its axis-aligned size: as the bridge measured them (here without the live arm mask).
                Self.assertLess(math.hypot(Result["x"] - Recorded["x"], Result["y"] - Recorded["y"]), 0.5)
                Self.assertTrue(all(abs(A - B) <= 0.4 for A, B in zip(Result["size_cm"], Recorded["size_cm"])), (Result["size_cm"], Recorded["size_cm"]))
                Jaws = math.degrees(math.atan2(Result["y"], Result["x"] + 13.3)) + 90.0
                Off = AngleOff(Jaws, Result["yaw_deg"] + 90.0)
                Self.assertTrue(38 <= Off <= 52, f"the jaws close {Off:.1f} deg off its narrow side")

    def TestWithoutALongSideNothingNewIsSaid(Self):
        Frame = Fixture["frames"][0]
        Original = DG._OrientedFootprint
        try:
            DG._OrientedFootprint = lambda Points: None
            Plain = Self.Measure(Frame)
        finally:
            DG._OrientedFootprint = Original
        Turned = Self.Measure(Frame)
        Self.assertNotIn("yaw_deg", Plain)
        Self.assertEqual({Key for Key in set(Plain) | set(Turned) if Plain.get(Key) != Turned.get(Key)}, {"yaw_deg", "oriented_size_cm"})


class LocatorTests(unittest.TestCase):
    def TestTheLocatorSendsItWithTheObject(Self):
        Source = (RC.Fixture("..", "object_locator.py")).read_text(encoding="utf-8")
        Self.assertIn('entry.update(yaw_deg=measured["yaw_deg"], oriented_size_cm=measured["oriented_size_cm"])', Source)


def load_tests(Loader, Tests, Pattern):
    """`python -m unittest TestTurnedFootprint` runs the Test* methods too (unittest names this hook)."""
    Prefixed = unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return unittest.TestSuite([Prefixed.loadTestsFromTestCase(Each) for Each in (OrientedFootprintTests, RecordedTapeMeasureTests, LocatorTests)])


if __name__ == "__main__":
    Loader = unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    Suite = unittest.TestSuite([Loader.loadTestsFromTestCase(Each) for Each in (OrientedFootprintTests, RecordedTapeMeasureTests, LocatorTests)])
    Result = unittest.TextTestRunner(verbosity=2).run(Suite)
    raise SystemExit(not Result.wasSuccessful())
