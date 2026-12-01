"""An open top is centred on its rim's circle, not on the rim (DepthGeometry._RimCircle, the OpenTop notes). No hardware.

On 2026-11-13 and 11-14 the arm reached for a black tube (an open cylinder 6.5 cm across, 6.4 tall) and came down on
its far rim: its black near wall gave no depth, the top band was the far rim alone, and the band's median is on that
arc, 2.8-2.9 cm behind the axis (Y 32.83 for 29.9, the size 6.6 x 3.4). Here:

- the four recorded /locates replay (TestFixtures/OpenTopTube-2026-11-14, kept in git: each frame's depth cut to its box
  and ring, with the calibration of those days): the tube's centre comes out within 1 cm of the truth (the centre the
  fix was asked for, and the circle of its base in the colour frame), its diameter 6.4-7.2 cm, "centre_method":
  "rim_circle"; with the rim's circle switched off every frame measures as recorded, key for key, and with it on only
  the centre, the footprint's size and bounds and the rim's own keys differ;
- the arc's test and fit on points (_RimCircle): a whole ring, the far half of one, an arc whose ends the depth smears
  outward (the radius is the object's width, not the arc's curvature), noise and flying pixels; and what keeps its
  median: a filled disc, a straight top edge, the near side's arc (a ball, a bag, a box), a top seen from too low, a
  scattered band, a body outside the circle, a radius out of range, too few points;
- through MeasureBox on a ray-cast desk (TestDepthCamera's camera and workspace, a tube cast into it): the tube with its
  near wall and near rim giving no depth, the same with all of it seen, depth noise; a solid cylinder and a box
  measure exactly as with the rim's circle switched off;
- through the locator (TestSingleCallLocate's faked model): the tube's object says "centre_method" and "rim_radius_cm",
  a solid can's does not.

The desk's recorded boxes of 2026-10-03/04 are TestDeskMeasureGolden's: the 21 there that are open tops name themselves.

Run:  python TestOpenTopRim.py
"""
import json
import math
import unittest
from unittest.mock import patch

import cv2
import numpy as np

import TestSingleCallLocate as TSL  # noqa: E402  (the faked model; sets the scratch captures folder, no declared surfaces)
import CameraDrift as CD  # noqa: E402
import DepthGeometry as DG  # noqa: E402
import RecordedCaptures as RC  # noqa: E402

T, TDC = TSL.T, TSL.T.TDC
TableZ, Width, Height = T.TableZ, T.Width, T.Height
Fixture = json.loads(RC.Fixture("OpenTopTube-2026-11-14", "Capture.json").read_text(encoding="utf-8"))
# What a locate's diagnostic holds beside MeasureBox's own keys, and the arm's share (the replay masks no arm).
NoteKeys = {"label", "box", "refine", "task_row", "outline", "withheld", "depth_refined", "arm_fraction"}
RimKeys = {"centre_method", "rim_radius_cm", "rim_residual_cm", "rim_arc_deg"}
# A footprint's long side (DepthGeometry _OrientedFootprint, 2026-11-18): the far half of a tube reads long and thin (6.5 x
# 3.3), so its median path says one; its rim's circle is round and drops it.
TurnKeys = {"yaw_deg", "oriented_size_cm"}
# The camera of the recordings, and where the tube stood.
Eye = np.array([1.3, -3.8, 36.0])
Axis = np.array([-2.1, 29.9])


def Plain(Value):
    """A result as its JSON record holds it."""
    return json.loads(json.dumps(Value, default=float))


def Arc(Centre, Radius, From, To, Count, Rng, Thick=0.3, Noise=0.0):
    """Display X, Y on a ring's arc From..To degrees (0 = +X, 90 = +Y), Thick wide inward from Radius."""
    Angles = np.radians(Rng.uniform(From, To, Count))
    Radii = Radius - Rng.uniform(0.0, Thick, Count) + Rng.normal(0.0, Noise, Count) if Noise else Radius - Rng.uniform(0.0, Thick, Count)
    return np.asarray(Centre) + np.column_stack([Radii * np.cos(Angles), Radii * np.sin(Angles)])


def Disc(Centre, Radius, Count, Rng):
    Angles, Radii = Rng.uniform(0.0, 2 * math.pi, Count), Radius * np.sqrt(Rng.uniform(0.0, 1.0, Count))
    return np.asarray(Centre) + np.column_stack([Radii * np.cos(Angles), Radii * np.sin(Angles)])


def Rim(Top, Points=None, At=Eye, TopZ=2.5):
    """(_RimCircle's circle or None, what it read)."""
    Why = {}
    return DG._RimCircle(Top, Top if Points is None else Points, At, TopZ, Why), Why


class RimCircleTests(unittest.TestCase):
    """The arc's test and fit, on points: a tube 3.3 cm in radius at the recorded tube's place, seen by its camera."""

    def setUp(Self):
        Self.Rng = np.random.default_rng(11)

    def Inside(Self, From=10, To=170, Radius=3.3):
        """What the camera sees below a far rim: the inside wall, drawn in toward the axis as the tube's depth read."""
        return np.vstack([Arc(Axis, Radius * Share, From, To, 400, Self.Rng) for Share in (0.9, 0.75, 0.6, 0.45)])

    def TestAWholeRingIsItsCircle(Self):
        Top = Arc(Axis, 3.3, 0, 360, 1500, Self.Rng)
        Circle, Why = Rim(Top)
        Self.assertIsNotNone(Circle, Why)
        Self.assertLess(float(np.hypot(*(Circle["centre"] - Axis))), 0.1, Circle)
        Self.assertAlmostEqual(Circle["radius"], 3.15, delta=0.15)  # the rim's middle: it is 3.0 to 3.3
        Self.assertEqual(Circle["arc"], 360.0)
        # The median of a whole ring is near its middle too; of the arcs below it is not.
        Self.assertLess(float(np.hypot(*(np.median(Top, axis=0) - Axis))), 0.5)

    def TestTheFarHalfOfARimIsCentredOnTheAxisNotOnTheRim(Self):
        # The width is read short (5-95%, as size_cm is), and shorter where the rim's sides are not seen: on clean points
        # the centre comes out that much toward the arc. (The recorded depth smears outward by about as much.)
        for From, To, Limit in ((0, 180, 0.35), (20, 160, 0.5), (30, 150, 0.8), (40, 200, 0.5)):
            with Self.subTest(arc=(From, To)):
                Top = Arc(Axis, 3.3, From, To, 900, Self.Rng)
                Points = np.vstack([Top, Self.Inside(0, 180)])
                Circle, Why = Rim(Top, Points)
                Self.assertIsNotNone(Circle, Why)
                Self.assertLess(float(np.hypot(*(Circle["centre"] - Axis))), Limit, (Circle, Why))
                Self.assertTrue(5.0 <= 2 * Circle["radius"] <= 6.7, Circle)
                Self.assertGreater(float(np.hypot(*(np.median(Top, axis=0) - Axis))), 2.0, "the median is on the rim")
                Self.assertGreater(Why["far"], 0.5)

    def TestTheRadiusIsTheObjectsWidthNotTheArcsCurvature(Self):
        # The recorded tube: the depth's edges smear outward at the arc's ends (0.4-0.7 cm at the sides, 0.2 in the
        # middle), which flattens the arc: fitted alone it read 4.4-5.0 cm for 3.25, the centre 1 cm too near.
        Angles = np.radians(Self.Rng.uniform(25, 155, 1000))
        Smear = 0.2 + 0.5 * np.abs(np.cos(Angles)) ** 1.5
        Radii = 3.3 + Smear - Self.Rng.uniform(0.0, 0.5, len(Angles))
        Top = Axis + np.column_stack([Radii * np.cos(Angles), Radii * np.sin(Angles)])
        Circle, Why = Rim(Top, np.vstack([Top, Self.Inside()]))
        Self.assertIsNotNone(Circle, Why)
        Self.assertGreater(Why["curve"], 1.15, "the arc's own circle is flatter than the tube")
        Self.assertLess(float(np.hypot(*(Circle["centre"] - Axis))), 0.5, (Circle, Why))
        Self.assertTrue(5.9 <= 2 * Circle["radius"] <= 7.2, Circle)

    def TestNoiseAndFlyingPixelsLeaveItOnTheAxis(Self):
        for Seed in range(5):
            with Self.subTest(seed=Seed):
                Rng = np.random.default_rng(Seed)
                Top = Arc(Axis, 3.3, 15, 165, 900, Rng, Noise=0.1)
                Flying = Axis + Rng.uniform(-5.0, 5.0, (45, 2))  # 5% anywhere about it
                Points = np.vstack([Top, Self.Inside(), Flying])
                Circle, Why = Rim(np.vstack([Top, Flying]), Points)
                Self.assertIsNotNone(Circle, Why)
                Self.assertLess(float(np.hypot(*(Circle["centre"] - Axis))), 0.35, (Circle, Why))

    def TestAFilledDiscKeepsItsMedian(Self):
        for Radius in (1.6, 3.3, 6.0):
            with Self.subTest(radius=Radius):
                Circle, Why = Rim(Disc(Axis, Radius, 2000, Self.Rng))
                Self.assertIsNone(Circle)
                Self.assertEqual(Why["refused"], "filled")
        # A solid top of which the depth lost a bite, and one whose far half alone is in the band (a tilted top).
        Bitten = Disc(Axis, 3.3, 2000, Self.Rng)
        Circle, Why = Rim(Bitten[np.hypot(*(Bitten - Axis - [1.5, 1.5]).T) > 1.2])
        Self.assertIsNone(Circle, Why)
        Half = Disc(Axis, 3.3, 3000, Self.Rng)
        Circle, Why = Rim(Half[Half[:, 1] > Axis[1]], Half)
        Self.assertIsNone(Circle, Why)

    def TestAStraightTopEdgeIsNoRim(Self):
        # A slab seen face on (a standing bag, a book): its top edge, and its face below it.
        for Half, Bow in ((6.0, 0.0), (4.5, 0.0), (3.0, 0.0), (3.0, 0.3), (6.0, 0.6)):
            with Self.subTest(half=Half, bow=Bow):
                X = Self.Rng.uniform(-Half, Half, 800)
                Edge = np.column_stack([X - 2.0, 30.0 + Bow * (1.0 - (X / Half) ** 2) + Self.Rng.uniform(0.0, 0.3, 800)])
                Face = np.column_stack([Self.Rng.uniform(-Half, Half, 2000) - 2.0, 30.0 - Self.Rng.uniform(0.0, 3.5, 2000)])
                for Points in (Edge, np.vstack([Edge, Face])):
                    Circle, Why = Rim(Edge, Points)
                    Self.assertIsNone(Circle, Why)
                    Self.assertIn(Why["refused"], ("curve", "filled", "depth"), Why)

    def TestTheNearSidesArcIsATopEdgeNotARim(Self):
        # A ball, a bag, a box seen from the side: the band is the near face's top edge, bulging toward the camera, and
        # the body is in front of it. Read -0.9 to -1.0 on the recordings.
        Top = Arc(Axis, 3.3, 200, 340, 900, Self.Rng)
        Circle, Why = Rim(Top, np.vstack([Top, Arc(Axis, 3.3, 180, 360, 1500, Self.Rng)]))
        Self.assertIsNone(Circle, Why)
        Self.assertEqual(Why["refused"], "near side")
        Self.assertLess(Why["far"], -0.9)
        # A side's arc, the other side hidden (the cup holder past the arm): taken.
        Top = Arc(Axis, 3.3, 80, 280, 900, Self.Rng)
        Circle, Why = Rim(Top, np.vstack([Top, Self.Inside(80, 280)]))
        Self.assertIsNotNone(Circle, Why)
        Self.assertLess(float(np.hypot(*(Circle["centre"] - Axis))), 0.3)

    def TestATopSeenFromTooLowKeepsItsMedian(Self):
        # The mouse 110 cm out, 15 degrees under the camera: its rounded top's band read as a clean arc.
        Far = np.array([12.0, 112.0])
        Top = Arc(Far, 4.5, 20, 160, 600, Self.Rng)
        Circle, Why = Rim(Top, np.vstack([Top, Arc(Far, 4.0, 0, 180, 600, Self.Rng, Thick=2.0)]), TopZ=5.5)
        Self.assertIsNone(Circle, Why)
        Self.assertEqual(Why["refused"], "elevation")
        Self.assertLess(Why["elevation"], DG.OpenTopMinElevationDeg)
        # The same arc in the workspace is a rim.
        Top = Arc(Axis, 4.5, 20, 160, 600, Self.Rng)
        Self.assertIsNotNone(Rim(Top, np.vstack([Top, Arc(Axis, 4.0, 0, 180, 600, Self.Rng, Thick=2.0)]))[0])

    def TestAScatteredBandABodyOutsideAndOddSizesKeepTheirMedian(Self):
        Cases = {
            # Crumpled paper, a cloth: an arc 1.2 cm thick.
            "scatter": (Arc(Axis, 3.6, 10, 170, 900, Self.Rng, Thick=1.4), None),
            # The band on one side of a wider body (a keyboard's raised edge).
            "footprint": (Arc(Axis, 3.3, 20, 160, 900, Self.Rng),
                          np.vstack([Arc(Axis, 3.3, 20, 160, 900, Self.Rng), Arc(Axis + [0.0, 3.0], 3.3, 20, 160, 2500, Self.Rng, Thick=3.3)])),
            "radius": (Arc(Axis, 9.0, 0, 360, 2000, Self.Rng), None),
            "points": (Arc(Axis, 3.3, 0, 360, DG.OpenTopMinPoints - 1, Self.Rng), None),
            "arc": (Arc(Axis, 3.3, 60, 120, 600, Self.Rng), np.vstack([Arc(Axis, 3.3, 60, 120, 600, Self.Rng), Self.Inside(0, 180)])),
        }
        for Limit, (Top, Points) in Cases.items():
            with Self.subTest(limit=Limit):
                Circle, Why = Rim(Top, Points)
                Self.assertIsNone(Circle, Why)
                Self.assertEqual(Why["refused"], Limit, Why)


class RealTubeTests(unittest.TestCase):
    """The recorded /locates of the black tube."""

    @classmethod
    def setUpClass(Class):
        Class.Model = Fixture["model"]
        Class.Camera = {Key: Class.Model[Key] for Key in ("fx", "fy", "cx", "cy", "dist")} | {"width": Width, "height": Height}
        # As object_locator measured them: the desk a support, automatic supports on (the camera gate passed).
        Class.Surfaces = DG.WorkspaceSurfaces(CD.DisplayDeskPlane(Class.Model), Class.Model.get("table_z"), Declared=[], Automatic=True, Desk=True)
        Class.Frames = []
        for Frame in Fixture["frames"]:
            Depth = np.zeros((Height, Width), np.uint16)
            Crop = cv2.imread(str(RC.Fixture("OpenTopTube-2026-11-14", Frame["depth"])), cv2.IMREAD_UNCHANGED)
            U, V = Frame["origin"]
            Depth[V:V + Crop.shape[0], U:U + Crop.shape[1]] = Crop
            Class.Frames.append((Frame, Depth))

    def Measure(Self, Frame, Depth):
        return DG.MeasureBox(Depth, tuple(Frame["box"]), Self.Camera, Self.Model, float(Self.Model["table_z"]), Frame["mirrored"],
                             Surfaces=Self.Surfaces)

    def TestTheTubeIsCentredOnItsAxis(Self):
        Self.assertEqual([(Frame["day"], Frame["clock"]) for Frame, _ in Self.Frames],
                         [("2026-11-13", "14:45:45"), ("2026-11-14", "06:59:53"), ("2026-11-14", "07:01:25"), ("2026-11-14", "07:01:51")])
        Self.assertEqual(Self.Frames[2][0]["seq"], 501586)
        for Frame, Depth in Self.Frames:
            with Self.subTest(Frame["time"]):
                Result, Recorded = Self.Measure(Frame, Depth), Frame["recorded"]
                Self.assertTrue(Result["ok"], Result)
                Self.assertEqual(Result["centre_method"], "rim_circle")
                Error = math.hypot(Result["x"] - Frame["truth"][0], Result["y"] - Frame["truth"][1])
                Base = math.hypot(Result["x"] - Frame["silhouette"][0], Result["y"] - Frame["silhouette"][1])
                Before = math.hypot(Recorded["x"] - Frame["truth"][0], Recorded["y"] - Frame["truth"][1])
                Self.assertLess(Error, 1.0, Result)
                Self.assertLess(Base, 1.0, Result)
                Self.assertGreater(Before, 2.7, "as recorded: on the far rim")
                # Its diameter: the rim's, and the footprint's size both ways (it was 6.6 x 3.4: the far half).
                Self.assertTrue(6.4 <= 2 * Result["rim_radius_cm"] <= 7.2, Result)
                Self.assertTrue(all(6.4 <= Size <= 7.2 for Size in Result["size_cm"]), Result)
                Self.assertLess(min(Recorded["size_cm"]), 3.7)
                # The whole circle is the object's: the hidden near half too, where the arm must not take it for free space.
                Low, High = Result["bounds_cm"]["min"], Result["bounds_cm"]["max"]
                for Index in (0, 1):
                    Centre = (Result["x"], Result["y"])[Index]
                    Self.assertLessEqual(Low[Index], Centre - Result["rim_radius_cm"] + 0.02)
                    Self.assertGreaterEqual(High[Index], Centre + Result["rim_radius_cm"] - 0.02)
                Self.assertLess(Low[1], Recorded["bounds_cm"]["min"][1] - 2.0)
                Self.assertTrue(110 <= Result["rim_arc_deg"] <= 180 and Result["rim_residual_cm"] <= 0.4, Result)
                print(f"  {Frame['day']} {Frame['clock']} {Frame['label']}: recorded X {Recorded['x']} Y {Recorded['y']}, {Recorded['size_cm']} "
                      f"({Before:.2f} cm off) -> X {Result['x']} Y {Result['y']}, {Result['size_cm']}, rim {2 * Result['rim_radius_cm']:.2f} cm across, "
                      f"arc {Result['rim_arc_deg']} deg, scatter {Result['rim_residual_cm']} cm: {Error:.2f} cm from the truth {Frame['truth']}, "
                      f"{Base:.2f} from its base in the colour frame {Frame['silhouette'][:2]}")

    def TestWithoutTheRimsCircleEveryFrameMeasuresAsRecorded(Self):
        for Frame, Depth in Self.Frames:
            with Self.subTest(Frame["time"]):
                with patch.object(DG, "_RimCircle", return_value=None):
                    Median = Plain(Self.Measure(Frame, Depth))
                Self.assertEqual({Key: Value for Key, Value in Median.items() if Key not in TurnKeys},
                                 {Key: Value for Key, Value in Frame["recorded"].items() if Key not in NoteKeys})
                # And with it, only the centre, the footprint and the rim's own keys differ (and its long side is gone).
                Result = Plain(Self.Measure(Frame, Depth))
                Self.assertFalse(TurnKeys & set(Result), Result)
                Self.assertEqual({Key for Key in set(Result) | set(Median) if Result.get(Key) != Median.get(Key)},
                                 {"x", "y", "size_cm", "bounds_cm"} | RimKeys | (TurnKeys & set(Median)))
                Self.assertEqual(Result["bounds_cm"]["min"][2], Median["bounds_cm"]["min"][2])
                Self.assertEqual(Result["bounds_cm"]["max"][2], Median["bounds_cm"]["max"][2])

    def TestItsReadingsAreWellInsideTheLimits(Self):
        for Frame, Depth in Self.Frames:
            with Self.subTest(Frame["time"]):
                Read, Fit = {}, DG._RimCircle
                with patch.object(DG, "_RimCircle", side_effect=lambda Top, Points, At, TopZ: Fit(Top, Points, At, TopZ, Read)):
                    Self.assertEqual(Self.Measure(Frame, Depth)["centre_method"], "rim_circle")
                Self.assertNotIn("refused", Read)
                Self.assertGreater(Read["elevation"], DG.OpenTopMinElevationDeg + 10.0)
                Self.assertLess(Read["curve"], 0.8 * DG.OpenTopMaxCurveRatio)
                Self.assertGreater(Read["curve"], 1.2, "the smeared arc: its own curvature would put the radius 1.3-1.5 times too large")
                Self.assertGreater(Read["depth"], DG.OpenTopMinDepthShare + 0.15)
                Self.assertLess(Read["sigma"], DG.OpenTopSigmaShare - 0.015)
                Self.assertGreater(Read["on"], DG.OpenTopMinOnShare + 0.05)
                Self.assertEqual(Read["inside"], 0.0)
                Self.assertGreaterEqual(Read["arc"], DG.OpenTopMinArcDeg + 20.0)
                Self.assertGreater(Read["far"], 0.95)
                Self.assertLess(Read["footprint"], DG.OpenTopFootprintShare - 0.2)


def Sight(Model):
    """The camera's display position and each pixel's ray (display, a unit of depth long), as TestDepthCamera.RenderDepth casts them."""
    Flat = DG.RayMap(TDC.Intrinsics).astype(np.float64).reshape(-1, 2)
    Rotation, _, Mirror = DG.PoseFromModel(Model)
    World = np.column_stack([Flat, np.ones(len(Flat))]) @ Rotation
    return DG.CameraToDisplay(np.zeros(3), Model)[0], World * DG.MirrorVector if Mirror else World


def WithTube(Model, Depth, Centre, Outer, Inner, Top, Floor=None, Hidden=(), NoiseMm=0.0, Seed=0):
    """A depth frame (mm) with an upright tube ray-cast into it: its outer wall (radius Outer, from the desk to Top), its rim
    (Inner..Outer at Top), its inside wall and its inside floor at Floor (Inner 0: a solid cylinder, its top a disc).
    Hidden: the surfaces that give no depth, of "outer" (the outer wall) and "near rim" (the rim's half on the camera's
    side). NoiseMm: Gaussian depth noise on the tube's pixels."""
    At, World = Sight(Model)
    Hit = np.where(Depth.reshape(-1) > 0, Depth.reshape(-1) / 10.0, np.inf)
    Kind = np.zeros(len(Hit), dtype=np.int8)
    Dx, Dy, Dz = World.T
    Ox, Oy = At[0] - Centre[0], At[1] - Centre[1]
    A, B = Dx ** 2 + Dy ** 2, 2.0 * (Ox * Dx + Oy * Dy)

    def Take(Depths, Ok, Code):
        Nearer = Ok & (Depths < Hit)
        Hit[Nearer], Kind[Nearer] = Depths[Nearer], Code

    def Wall(Radius, Sign, Low, High, Code):
        with np.errstate(invalid="ignore", divide="ignore"):
            Depths = (-B + Sign * np.sqrt(B ** 2 - 4.0 * A * (Ox ** 2 + Oy ** 2 - Radius ** 2))) / (2.0 * A)
        Z = At[2] + Depths * Dz
        Take(Depths, np.isfinite(Depths) & (Depths > 0) & (Z >= Low) & (Z <= High), Code)

    def Level(Z, Low, High, Code):
        with np.errstate(invalid="ignore", divide="ignore"):
            Depths = (Z - At[2]) / Dz
        Radius = np.hypot(Ox + Depths * Dx, Oy + Depths * Dy)
        Take(Depths, np.isfinite(Depths) & (Depths > 0) & (Radius >= Low) & (Radius <= High), Code)
    Wall(Outer, -1.0, TableZ, Top, 1)
    Level(Top, Inner, Outer, 2)
    if Inner > 0:
        Wall(Inner, 1.0, Floor, Top, 3)
        Level(Floor, 0.0, Inner, 4)
    Tube = Kind > 0
    if NoiseMm:
        Hit[Tube] += np.random.default_rng(Seed).normal(0.0, NoiseMm / 10.0, int(Tube.sum()))
    Gone = np.zeros(len(Hit), dtype=bool)
    if "outer" in Hidden:
        Gone |= Kind == 1
    if "near rim" in Hidden:
        Point = At[:2] + Hit[:, None] * World[:, :2]
        Gone |= (Kind == 2) & ((Point - Centre) @ (np.asarray(Centre) - At[:2]) < 0)
    Out = np.where(np.isfinite(Hit) & ~Gone, np.round(Hit * 10.0), 0).astype(np.uint16)
    return Out.reshape(Depth.shape)


TubeAxis, TubeOuter, TubeInner, TubeTop = np.array([-13.7, 39.3]), 3.3, 2.8, TableZ + 6.4
TubeBounds = (np.array([TubeAxis[0] - TubeOuter, TubeAxis[1] - TubeOuter, TableZ]), np.array([TubeAxis[0] + TubeOuter, TubeAxis[1] + TubeOuter, TubeTop]))
Desk = TDC.RenderDepth(T.Camera, TDC.Workspace(), FloorZ=TDC.RoomFloorZ)


def Tube(Hidden=("outer", "near rim"), Inner=TubeInner, **More):
    return WithTube(T.Camera, Desk, TubeAxis, TubeOuter, Inner, TubeTop, TableZ + 0.6, Hidden, **More)


class SyntheticTubeTests(unittest.TestCase):
    """A tube ray-cast onto TestDepthCamera's desk, through MeasureBox."""

    @classmethod
    def setUpClass(Class):
        Class.Model = TDC.Verified(T.Camera, TDC.Workspace(), FloorZ=TDC.RoomFloorZ)
        Class.Surfaces = DG.WorkspaceSurfaces(CD.DisplayDeskPlane(Class.Model), TableZ)
        Class.Box = TDC.CaptureBox(T.Camera, *TubeBounds)

    def Measure(Self, Depth, Box=None):
        return DG.MeasureBox(Depth, Box or Self.Box, TDC.Intrinsics, Self.Model, TableZ, True, Surfaces=Self.Surfaces)

    def Off(Self, Result):
        return math.hypot(Result["x"] - TubeAxis[0], Result["y"] - TubeAxis[1])

    def TestATubeWhoseNearWallGivesNoDepthIsCentredOnItsAxis(Self):
        Depth = Tube()
        Result = Self.Measure(Depth)
        Self.assertTrue(Result["ok"], Result)
        Self.assertEqual(Result["centre_method"], "rim_circle")
        Self.assertLess(Self.Off(Result), 0.5, Result)
        # Read short, as size_cm is (5-95%): the rim is 5.6 to 6.6 cm across.
        Self.assertTrue(2 * TubeInner <= 2 * Result["rim_radius_cm"] <= 2 * TubeOuter, Result)
        Self.assertTrue(all(2 * TubeInner <= Size <= 2 * TubeOuter + 0.2 for Size in Result["size_cm"]), Result)
        Self.assertAlmostEqual(Result["top_z"], TubeTop, delta=0.3)
        with patch.object(DG, "_RimCircle", return_value=None):
            Median = Self.Measure(Depth)
        Self.assertGreater(Self.Off(Median), 0.7 * TubeOuter, "the median is on the far rim")
        Self.assertNotIn("centre_method", Median)
        Self.assertFalse(TurnKeys & set(Result), Result)
        Self.assertEqual({Key for Key in set(Result) | set(Median) if Plain(Result).get(Key) != Plain(Median).get(Key)},
                         {"x", "y", "size_cm", "bounds_cm"} | RimKeys | (TurnKeys & set(Median)))
        print(f"  far rim alone: the median {Self.Off(Median):.2f} cm from the axis, {Median['size_cm']}; the rim's circle {Self.Off(Result):.2f} cm, "
              f"{Result['size_cm']}, arc {Result['rim_arc_deg']} deg")

    def TestATubeSeenAllRoundIsCentredOnItsAxis(Self):
        Result = Self.Measure(Tube(Hidden=()))
        Self.assertTrue(Result["ok"], Result)
        Self.assertEqual(Result["centre_method"], "rim_circle")
        Self.assertGreaterEqual(Result["rim_arc_deg"], 300)
        Self.assertLess(Self.Off(Result), 0.4, Result)
        Self.assertTrue(2 * TubeInner <= 2 * Result["rim_radius_cm"] <= 2 * TubeOuter, Result)

    def TestDepthNoiseLeavesItOnTheAxis(Self):
        for Seed in range(4):
            with Self.subTest(seed=Seed):
                Result = Self.Measure(Tube(NoiseMm=1.5, Seed=Seed))
                Self.assertTrue(Result["ok"], Result)
                Self.assertEqual(Result.get("centre_method"), "rim_circle", Result)
                Self.assertLess(Self.Off(Result), 0.6, Result)

    def TestASolidCylinderAndABoxMeasureAsBefore(Self):
        Box = (np.array([-17.0, 36.0, TableZ]), np.array([-10.4, 42.6, TableZ + 6.4]))
        Scenes = {"cylinder": (Tube(Hidden=(), Inner=0.0), Self.Box),
                  "cylinder, its near wall without depth": (Tube(Hidden=("outer",), Inner=0.0), Self.Box),
                  "noisy cylinder": (Tube(Hidden=(), Inner=0.0, NoiseMm=1.5), Self.Box),
                  "box": (TDC.RenderDepth(T.Camera, TDC.Workspace([Box]), FloorZ=TDC.RoomFloorZ), TDC.CaptureBox(T.Camera, *Box))}
        for Name, (Depth, Drawn) in Scenes.items():
            with Self.subTest(Name):
                Result = Self.Measure(Depth, Drawn)
                Self.assertTrue(Result["ok"], Result)
                Self.assertFalse(RimKeys & set(Result), Result)
                with patch.object(DG, "_RimCircle", return_value=None):
                    Self.assertEqual(Plain(Result), Plain(Self.Measure(Depth, Drawn)))
                Self.assertLess(Self.Off(Result), 0.6, Result)


class LocateTests(unittest.TestCase):
    """The locator's object carries the method."""

    def Objects(Self, Depth, Label, Bounds):
        Fake = TSL.FakeOllama(TSL.Single([[Label, *TSL.Grid(TDC.CaptureBox(T.Camera, *Bounds))]], 1))
        Result, Records = TSL.Locate(Fake, Task=(f"the {Label}", Label), DepthMm=Depth)
        Self.assertTrue(Result["ok"], Result)
        return {Item["label"]: Item for Item in Result["objects"]}, Records[-1][3]

    def TestAnOpenTopsObjectSaysItWasCentredOnItsRim(Self):
        Objects, Diagnostics = Self.Objects(Tube(), "tube", TubeBounds)
        Self.assertIn("tube", Objects, Diagnostics)
        Entry = Objects["tube"]
        Self.assertEqual(Entry["centre_method"], "rim_circle")
        Self.assertTrue(2 * TubeInner <= 2 * Entry["rim_radius_cm"] <= 2 * TubeOuter, Entry)
        Self.assertLess(math.hypot(Entry["x"] - TubeAxis[0], Entry["y"] - TubeAxis[1]), 0.5, Entry)
        Self.assertTrue(all(2 * TubeInner <= Size <= 2 * TubeOuter + 0.2 for Size in Entry["size_cm"]), Entry)
        Measured = [Item for Item in Diagnostics if Item["label"] == "tube" and Item.get("ok")]
        Self.assertTrue(Measured and all(Item["centre_method"] == "rim_circle" and Item["rim_arc_deg"] >= 110 for Item in Measured), Diagnostics)

    def TestASolidCansObjectDoesNot(Self):
        Objects, Diagnostics = Self.Objects(TSL.Depth, "can", TSL.DeskCan)
        Self.assertIn("can", Objects, Diagnostics)
        Self.assertFalse({"centre_method", "rim_radius_cm"} & set(Objects["can"]), Objects["can"])
        Self.assertFalse(any(RimKeys & set(Item) for Item in Diagnostics), Diagnostics)


Cases = (RimCircleTests, RealTubeTests, SyntheticTubeTests, LocateTests)


def load_tests(Loader, Tests, Pattern):
    """`python -m unittest TestOpenTopRim` runs the Test* methods too (unittest names this hook)."""
    Prefixed = unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return unittest.TestSuite(Prefixed.loadTestsFromTestCase(Case) for Case in Cases)


if __name__ == "__main__":
    Loader = unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    Suite = unittest.TestSuite(Loader.loadTestsFromTestCase(Case) for Case in Cases)
    Result = unittest.TextTestRunner(verbosity=2).run(Suite)
    raise SystemExit(not Result.wasSuccessful())
