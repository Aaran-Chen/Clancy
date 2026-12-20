"""The 2026-12-04 /locate speed pass gives the same answers: SceneGeometry.ArmPoints tests only the points in a link
box's axis-aligned bounds, and DepthGeometry._Level builds its cell set from the distinct cells. Each is checked here
against the plain form it replaced, on random points and boxes (rotated, unrotated, skewed axes, on the edges).

  python -m unittest TestLocateSpeed
"""
from __future__ import annotations

import unittest

import numpy as np

import DepthGeometry as DG
import SceneGeometry as SG


def PlainArmPoints(Points, Boxes, MarginCm=SG.ArmMarginCm):
    Inside = np.zeros(len(Points), dtype=bool)
    for Box in Boxes or []:
        Local = (Points - np.asarray(Box["centre"], dtype=np.float64)) @ np.asarray(Box["axes"], dtype=np.float64)
        Grown = np.asarray(Box["half"], dtype=np.float64) + (SG.RobotMarginCm if Box.get("fixed") else MarginCm)
        Inside |= np.all(np.abs(Local) <= Grown, axis=1)
    return Inside


def PlainLevel(Points) -> bool:
    if len(Points) < DG.RingMinPoints:
        return False
    Cells = {(int(X), int(Y)) for X, Y in np.floor(Points[:, :2] / DG.LevelCellCm)}
    Interior = sum(1 for X, Y in Cells if {(X - 1, Y), (X + 1, Y), (X, Y - 1), (X, Y + 1)} <= Cells)
    return Interior >= DG.LevelMinInteriorCells


def Rotation(Rng):
    Q, R = np.linalg.qr(Rng.normal(size=(3, 3)))
    return Q * np.sign(np.diag(R))


class ArmPointsTests(unittest.TestCase):
    def TestTheBoundsSkipNoPointInABox(Self):
        Rng = np.random.default_rng(20261204)
        for Trial in range(200):
            Boxes = []
            for _ in range(Rng.integers(0, 6)):
                Axes = np.eye(3) if Trial % 5 == 0 else Rotation(Rng)
                if Trial % 7 == 0:
                    Axes = Axes + Rng.normal(scale=0.2, size=(3, 3))  # not a rotation: every point is tested
                Boxes.append({"centre": Rng.uniform(-30, 30, 3).tolist(), "axes": Axes.tolist(),
                              "half": Rng.uniform(0.5, 8, 3).tolist(), **({"fixed": True} if Rng.random() < 0.2 else {})})
            Points = Rng.uniform(-45, 45, (3000, 3))
            # Points on the grown boxes' faces and corners too.
            for Box in Boxes:
                Grown = np.asarray(Box["half"]) + (SG.RobotMarginCm if Box.get("fixed") else SG.ArmMarginCm)
                Corners = np.array([[A, B, C] for A in (-1, 1) for B in (-1, 1) for C in (-1, 1)]) * Grown
                Points = np.vstack([Points, np.asarray(Box["centre"]) + Corners @ np.asarray(Box["axes"]).T])
            with Self.subTest(Trial=Trial):
                np.testing.assert_array_equal(SG.ArmPoints(Points, Boxes), PlainArmPoints(Points, Boxes))

    def TestNoBoxesAndNoPoints(Self):
        Self.assertEqual(SG.ArmPoints(np.zeros((0, 3)), [{"centre": [0, 0, 0], "axes": np.eye(3).tolist(), "half": [1, 1, 1]}]).shape, (0,))
        Self.assertFalse(SG.ArmPoints(np.ones((4, 3)), None).any())


class LevelTests(unittest.TestCase):
    def TestTheDistinctCellsGiveTheSameAnswer(Self):
        Rng = np.random.default_rng(7)
        for Trial in range(300):
            Count = int(Rng.integers(0, 400))
            Spread = Rng.uniform(0.2, 12.0)
            Points = np.column_stack([Rng.normal(Rng.uniform(-20, 20), Spread, Count), Rng.normal(Rng.uniform(10, 60), Spread / Rng.uniform(1, 20), Count),
                                      Rng.normal(0, 0.2, Count)])
            with Self.subTest(Trial=Trial):
                Self.assertEqual(DG._Level(Points), PlainLevel(Points))


def load_tests(Loader, Tests, Pattern):
    Prefixed = unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return unittest.TestSuite(Prefixed.loadTestsFromTestCase(Case) for Case in (ArmPointsTests, LevelTests))


if __name__ == "__main__":
    unittest.main()
