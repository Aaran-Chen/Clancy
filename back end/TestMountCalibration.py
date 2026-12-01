"""The left mount's touch calibration (MountCalibration.py), on synthetic touches: no hardware.

Run:  python TestMountCalibration.py
"""
import math
import unittest

import numpy as np

import BottleDemo as Demo
import MountCalibration as MC

Shift = Demo.MountShift("Right", "Left")


def Touches(Yaw=2.0, Offset=(0.8, -0.5, 0.3), Noise=0.1, Points=None, Seed=3):
    Random = np.random.default_rng(Seed)
    Points = Points if Points is not None else [(-26, 16, 4), (-18, 26, 8), (-30, 24, 2), (-22, 20, 10)]
    Truth = {"yaw_deg": Yaw, "offset_cm": list(Offset)}
    return [{"right": list(P), "left": (MC.Apply(Truth, P, Shift) + Random.normal(0, Noise, 3)).tolist()} for P in Points]


class FitTests(unittest.TestCase):
    def TestTheMountIsRecoveredFromFourTouches(Self):
        # 1 mm of noise per touch. The turn and the offset trade off against each other (the left frame's origin is ~20 cm
        # from the touches), so the fit is judged where it is used: a point between the touches, the handover's cap.
        Result = MC.Fit(Touches(), Shift)
        Self.assertTrue(Result["ok"], Result)
        Self.assertAlmostEqual(Result["yaw_deg"], 2.0, delta=1.5)
        Self.assertLess(Result["rms_cm"], 0.3)
        Truth = {"yaw_deg": 2.0, "offset_cm": [0.8, -0.5, 0.3]}
        Cap = (-26.0, 19.0, 4.0)
        Self.assertLess(float(np.linalg.norm(MC.Apply(Result, Cap, Shift) - MC.Apply(Truth, Cap, Shift))), 0.3)

    def TestTheCadMountFitsAsItIs(Self):
        Result = MC.Fit(Touches(Yaw=0.0, Offset=(0, 0, 0), Noise=0.0), Shift)
        Self.assertTrue(Result["ok"])
        Self.assertAlmostEqual(Result["yaw_deg"], 0.0, places=6)
        np.testing.assert_allclose(Result["offset_cm"], [0, 0, 0], atol=1e-9)

    def TestTooFewTooCloseOrTooFarIsRefused(Self):
        Self.assertIn("at least 3", MC.Fit(Touches()[:2], Shift)["problem"])
        Close = Touches(Points=[(-20, 20, 4), (-21, 21, 6), (-20, 22, 8)])
        Self.assertIn("span under", MC.Fit(Close, Shift)["problem"])
        Self.assertIn("from the CAD's left mount", MC.Fit(Touches(Offset=(4.0, 0, 0)), Shift)["problem"])
        Self.assertIn("from the CAD's left mount", MC.Fit(Touches(Yaw=9.0), Shift)["problem"])
        Self.assertIn("disagree", MC.Fit(Touches(Noise=3.0), Shift)["problem"])
        # Aaran's 1.40 cm: saves, with a warning.
        Loose = MC.Fit(Touches(Noise=0.7, Points=[(-26, 16, 4), (-18, 26, 8), (-30, 24, 2), (-22, 20, 10), (-14, 18, 6), (-32, 14, 8)]), Shift)
        Self.assertTrue(Loose["ok"], Loose["problem"])
        Self.assertGreater(Loose["rms_cm"], MC.WarnResidualCm)
        Self.assertIn("may miss", Loose["warning"])
        Self.assertIsNone(MC.Fit(Touches(), Shift)["warning"])


Cases = (FitTests,)


def load_tests(Loader, Tests, Pattern):
    Prefixed = unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return unittest.TestSuite(Prefixed.loadTestsFromTestCase(Case) for Case in Cases)


if __name__ == "__main__":
    Loader = unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    Result = unittest.TextTestRunner(verbosity=2).run(unittest.TestSuite(Loader.loadTestsFromTestCase(Case) for Case in Cases))
    raise SystemExit(not Result.wasSuccessful())
