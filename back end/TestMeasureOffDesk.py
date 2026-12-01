"""Measuring off the desk (2026-11-01), the pieces on their own: what is left of an object once what stands behind it, its
near face and the arm are accounted for, the held envelope, and the box growth that must not swallow the surroundings.

The whole path is checked on real recorded frames by TestShelfCapture and TestAutomaticScene, and on the desk unchanged by
TestDeskMeasureGolden. Run:  python TestMeasureOffDesk.py
"""
import math
import unittest

import numpy as np

import BasketCollision as BC
import DepthGeometry as DG
import object_locator as OL
import SceneGeometry as SG

Camera = {"at": np.array([0.0, 0.0, 36.0]), "cut": False, "arm": None}


def NearFace(Axis, Radius, Low, High, Step=0.1):
    """The side of an upright cylinder facing the camera at (0, 0), as display points."""
    Axis = np.asarray(Axis, dtype=float)
    Facing = -Axis / np.hypot(*Axis)
    Angles = np.radians(np.arange(-85.0, 85.1, 2.0))
    Points = []
    for Height in np.arange(Low, High + 1e-9, Step * 5):
        for Angle in Angles:
            C, S = math.cos(Angle), math.sin(Angle)
            Out = np.array([Facing[0] * C - Facing[1] * S, Facing[0] * S + Facing[1] * C])
            Points.append([*(Axis + Radius * Out), Height])
    return np.array(Points)


class NearFaceTests(unittest.TestCase):
    def TestATopLevelWithTheCameraTakesItsCentreARadiusBehindTheFace(Self):
        Axis = (-5.0, 40.0)
        Points = NearFace(Axis, 3.0, 28.0, 35.0)
        Top = Points[Points[:, 2] >= 34.5]
        Centre, Width = DG._NearFace(Points, Top, 35.0, Camera, False)
        Self.assertLess(np.hypot(*(Centre - Axis)), 0.5, Centre)
        Self.assertAlmostEqual(Width, 6.0, delta=0.5)

    def TestATopCutByTheImageIsNoTopAtAnyHeight(Self):
        Axis = (-5.0, 40.0)
        Points = NearFace(Axis, 3.0, 10.0, 18.0)
        Top = Points[Points[:, 2] >= 17.5]
        Self.assertIsNone(DG._NearFace(Points, Top, 18.0, Camera, True), "the box does not start at the image's top")
        Centre, _ = DG._NearFace(Points, Top, 18.0, {**Camera, "cut": True}, True)
        Self.assertLess(np.hypot(*(Centre - Axis)), 0.5, Centre)

    def TestATopSeenAsDeepAsWideNeedsNothingAdded(Self):
        Axis = np.array([-5.0, 40.0])
        Side = NearFace(Axis, 3.0, 28.0, 35.0)
        Rng = np.random.default_rng(1)
        Disc = Axis + 3.0 * np.sqrt(Rng.random((500, 1))) * np.column_stack([np.cos(A := Rng.random(500) * 6.283), np.sin(A)])
        Top = np.column_stack([Disc, np.full(500, 35.0)])
        Self.assertIsNone(DG._NearFace(np.vstack([Side, Top]), Top, 35.0, Camera, False))


class OwnPointsTests(unittest.TestCase):
    def TestBooksBesideAndBehindACanAreNotTheCan(Self):
        Axis = (-5.0, 35.0)
        Can = NearFace(Axis, 3.3, 8.0, 20.0)
        Rng = np.random.default_rng(2)
        # The spines 4.2 cm behind its axis, 14 cm wide, joined to it across the far edge of its top.
        Books = np.column_stack([Rng.uniform(-12.0, 2.0, 2000), np.full(2000, 39.2), Rng.uniform(8.0, 30.0, 2000)])
        Keep = DG._OwnPoints(np.vstack([Can, Books]), Camera)
        Self.assertGreater(Keep[:len(Can)].mean(), 0.95)
        Self.assertLess(Keep[len(Can):].mean(), 0.2, "what stands behind it is left out")

    def TestAnObjectOnItsOwnKeepsItsPoints(Self):
        Can = NearFace((-5.0, 35.0), 2.5, 8.0, 16.0)
        Self.assertGreater(DG._OwnPoints(Can, Camera).mean(), 0.97)


class ArmHidesBaseTests(unittest.TestCase):
    def Parts(Self, ArmDepth):
        Crop = np.full((100, 100), 45.0)
        Component = np.zeros((100, 100), dtype=bool)
        Component[10:60, 30:70] = True
        Arm = np.zeros((100, 100), dtype=bool)
        Arm[60:80, 30:70] = True
        Crop[Arm] = ArmDepth
        return Component, Crop, {**Camera, "arm": Arm}

    def TestAnArmInFrontOfTheBaseHidesIt(Self):
        Self.assertTrue(DG._ArmHidesBase(*Self.Parts(25.0)))

    def TestAnArmAtTheObjectsDistanceMayBeHoldingItUp(Self):
        Self.assertFalse(DG._ArmHidesBase(*Self.Parts(45.5)))

    def TestNoArmInTheBoxHidesNothing(Self):
        Component, Crop, Case = Self.Parts(25.0)
        Self.assertFalse(DG._ArmHidesBase(Component, Crop, {**Case, "arm": None}))
        Self.assertFalse(DG._ArmHidesBase(Component, Crop, None))
        Case["arm"][:] = False
        Self.assertFalse(DG._ArmHidesBase(Component, Crop, Case))


class RobotMaskTests(unittest.TestCase):
    Joints = [[-13.3, 0.0, 4.7], [-15.3, 3.0, 10.2], [-14.8, -8.6, 10.3], [-15.3, 4.3, 14.1], [-13.8, 10.4, 13.2], [-13.4, 20.2, 11.9]]
    Boxes = [{"centre": [-14.0, 15.0, 13.0], "axes": np.eye(3).tolist(), "half": [6.0, 6.0, 3.0]}]

    def TestTheArmsPartsAreMaskedAndItsLineIsWhatItsShareCounts(Self):
        Mask = SG.RobotMask(Self.Joints, Self.Boxes)
        # Well outside the 3 cm radius of the link lines, inside the wide box.
        Point = np.array([[-19.5, 15.0, 13.0]])
        Self.assertTrue(Mask(Point)[0])
        Self.assertFalse(Mask.Line(Point)[0])

    def TestABottleOnTheDeskInFrontOfTheBasketRimIsNotTheCartsWires(Self):
        Mask = SG.RobotMask(Self.Joints, [])
        # A real bottle stood at Y 27.9, within the cart's outer bounds (Y 29.06), its top above the rim.
        Self.assertFalse(Mask(np.array([[2.0, 27.9, 3.0]]))[0])
        # A wire loop over the basket is.
        Self.assertTrue(Mask(np.array([[2.0, 20.0, 3.0]]))[0])
        Self.assertFalse(Mask(np.array([[2.0, 20.0, -3.0]]))[0], "what lies in the basket stays observed")


class TaskEnvelopeTests(unittest.TestCase):
    Object = {"label": "pill bottle", "x": -1.58, "y": 32.8, "z": -2.8, "top_z": 5.9, "size_cm": [3.3, 3.1],
              "bounds_cm": {"min": [-3.581, 30.579, -2.293], "max": [0.835, 42.822, 6.476]}}

    def TestStrayPointsDoNotStretchIt(Self):
        Bounds = SG.TaskBounds(Self.Object)
        # As recorded 2026-10-03: 13.2 cm long raw, for a bottle 3.3 cm across.
        Self.assertLess(Bounds["max"][1] - Bounds["min"][1], 8.0, Bounds)
        Self.assertLess(Bounds["max"][1], 37.0, Bounds)

    def TestAnEnvelopeInsideTheReachStaysAsMeasured(Self):
        Object = {**Self.Object, "bounds_cm": {"min": [-3.4, 31.0, -2.3], "max": [0.2, 34.6, 6.4]}}
        Bounds = SG.TaskBounds(Object)
        Self.assertAlmostEqual(Bounds["min"][0], -3.4 - SG.DepthUncertaintyCm)
        Self.assertAlmostEqual(Bounds["max"][1], 34.6 + SG.DepthUncertaintyCm)


class HoldingBoxTests(unittest.TestCase):
    def TestHoldingTheHeldBoxAndTheGripperPassSceneCellsAndTheArmDoesNot(Self):
        World = BC.CollisionWorld.__new__(BC.CollisionWorld)
        World.Carrying = True
        Self.assertTrue(World.HoldingBox("held object", "gripper_link"))
        Self.assertTrue(World.HoldingBox("wrist__part", "gripper_link"))
        Self.assertTrue(World.HoldingBox("jaw__part", "moving_jaw_so101_v1_link"))
        Self.assertFalse(World.HoldingBox("forearm__part", "lower_arm_link"))
        World.Carrying = False
        Self.assertFalse(World.HoldingBox("jaw__part", "moving_jaw_so101_v1_link"))


class DepthRefineTests(unittest.TestCase):
    """_DepthRefine with its measurement faked: a tight 100 x 100 pixel box in a 1280 x 720 frame."""
    Tight = {"x": 5.0, "y": 34.0, "z": -2.9, "top_z": 5.9, "size_cm": [3.3, 3.1]}

    def Refine(Self, Measures):
        """Measures: (entry, component pixel bounds or "touch"); "touch" reaches the side of the box it was given."""
        Calls = iter(Measures)

        def Measure(Label, U, V, Box, Note, only=None, trace=None):
            Entry, Component = next(Calls)
            Native = [Box[0] * 1280, Box[1] * 720, Box[2] * 1280, Box[3] * 720]
            trace["component_px"] = ([round(Native[0]), round(Native[1]) + 20, round(Native[2]) - 20, round(Native[3]) - 20] if Component == "touch"
                                     else [round(Native[0]) + 20, round(Native[1]) + 20, round(Native[2]) - 20, round(Native[3]) - 20])
            Diagnostics.append({"measured": Entry})
            return Entry, None

        Diagnostics = [{"measured": Self.Tight}]
        Box = (400 / 1280, 300 / 720, 500 / 1280, 400 / 720)
        return OL._DepthRefine(Measure, "pill bottle", Box, Self.Tight, {}, 1280, 720, False, Diagnostics, {}), Box

    def TestAnObjectInsideThePaddedBoxStands(Self):
        (Box, Entry, Whole), Tight = Self.Refine([(dict(Self.Tight), "inside")])
        Self.assertIs(Entry, Self.Tight)
        Self.assertEqual(Box, Tight)
        Self.assertTrue(Whole)

    def TestAGrownBoxTwiceAsWideSwallowedItsSurroundings(Self):
        # 2026-10-03: a real bottle 3.3 x 3.1 cm in its box, 12.6 x 18.2 cm grown, then refused as too wide.
        Grown = {**Self.Tight, "size_cm": [12.6, 18.2]}
        (Box, Entry, Whole), Tight = Self.Refine([(dict(Self.Tight), "touch"), (Grown, "inside")])
        Self.assertIs(Entry, Self.Tight)
        Self.assertEqual(Box, Tight)
        Self.assertTrue(Whole, "the tight box's measurement is whole")

    def TestAGrownBoxThatFoundTheRestOfTheObjectStands(Self):
        Grown = {**Self.Tight, "size_cm": [5.0, 4.5], "top_z": 8.0}
        (Box, Entry, Whole), Tight = Self.Refine([(dict(Self.Tight), "touch"), (Grown, "inside")])
        Self.assertIs(Entry, Grown)
        Self.assertNotEqual(Box, Tight)
        Self.assertTrue(Whole)

    def TestAPaddedBoxReachingFurtherDownFoundTheBase(Self):
        # 2026-10-04: a tight box left out the base, a row across the bottle's side read as a surface at Z 2.6.
        Cut = {**Self.Tight, "z": 2.65, "top_z": 10.9, "size_cm": [3.6, 2.8]}
        Padded = {**Self.Tight, "z": -2.87, "top_z": 10.9, "size_cm": [4.1, 3.1]}
        Saved = Self.Tight
        Self.Tight = Cut
        try:
            (Box, Entry, Whole), Tight = Self.Refine([(Padded, "inside")])
        finally:
            Self.Tight = Saved
        Self.assertIs(Entry, Padded)
        Self.assertTrue(Whole)

    def TestAPaddedBoxThatTookInTheCabinetFrontIsNotTheBase(Self):
        # 2026-10-25: on the cabinet the padded box reached the desk's height past its front, 7.9 x 6.4 cm.
        Top = {**Self.Tight, "z": 3.4, "top_z": 11.1, "size_cm": [3.6, 2.7]}
        Padded = {**Self.Tight, "z": -3.8, "top_z": 11.2, "size_cm": [7.9, 6.4]}
        Saved = Self.Tight
        Self.Tight = Top
        try:
            (Box, Entry, Whole), Tight = Self.Refine([(Padded, "inside")])
        finally:
            Self.Tight = Saved
        Self.assertIs(Entry, Top)


def load_tests(Loader, Tests, Pattern):
    Prefixed = unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return unittest.TestSuite(Prefixed.loadTestsFromTestCase(Case) for Case in (
        NearFaceTests, OwnPointsTests, ArmHidesBaseTests, RobotMaskTests, TaskEnvelopeTests, HoldingBoxTests, DepthRefineTests))


if __name__ == "__main__":
    Loader = unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    unittest.main(testLoader=Loader, verbosity=1)
