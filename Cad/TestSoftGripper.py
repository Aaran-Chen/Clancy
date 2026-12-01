"""Check the soft gripper deliverable: files, fit, opening, unchanged mounting features and a collision-free sweep.

Run after PrepareSoftGripper.py:
  & .venv\\Scripts\\python.exe TestSoftGripper.py
"""
import hashlib as Hashlib
import json as Json
import math as Math
import os as Os
import sys as Sys
import unittest as Unittest
import zipfile as Zipfile

import numpy as Np
import trimesh as Trimesh
from OCP.BRepCheck import BRepCheck_Analyzer
from scipy.integrate import solve_ivp as SolveIvp
from scipy.optimize import brentq as BrentQ

import cadquery as Cq

from scipy.spatial import cKDTree as KdTree

from PrepareLargeGripper import (Box, CommonVolume, Distance, Frames, JawToBody, LoadStep, MountingFaces, PivotX, PivotZ, RotateXz, ServoStl as StockServo, SourceRoot, Solids,
                                 StockBodyStep, StockJawStep, Transform, Volume)
from PrepareSoftGripper import (BoltCentres, BuildFinger, BuildFixedSocket, BuildMovingSocket, ClosingDeg, Design, FixedMap, FixedProfile, JawYCentre, MovingCheckZ, MovingMap, MovingProfile, Output, TargetOpeningMm,
                                TipGap)
import SoftFingerFrame as FrameModel
from SoftFingerProfile import ArcPoints, LineCircle, Normal, WallArc

Parts = ["SoftGripperFixedJawBody", "SoftGripperMovingJaw", "SoftFingerFixed", "SoftFingerMoving"]
Images = ["SoftGripperClosed.png", "SoftGripperClosedFront.png", "SoftGripperHandOpening.png", "SoftGripperHandOpeningFront.png", "SoftFingerUnderLoad.png"]


class SoftGripperTests(Unittest.TestCase):
    @classmethod
    def setUpClass(Class):
        Class.Report = Json.loads((Output / "Verification.json").read_text())
        Class.Body = LoadStep(Output / "SoftGripperFixedJawBody.step")
        Class.Jaw = LoadStep(Output / "SoftGripperMovingJaw.step")
        Class.StockBody = LoadStep(SourceRoot / StockBodyStep)
        Class.StockJaw = LoadStep(SourceRoot / StockJawStep)
        Class.Fixed, Class.Moving = FixedProfile(), MovingProfile()
        Half = Design["FingerWidth"] / 2
        Class.FixedFinger = BuildFinger(Class.Fixed, FixedMap, -Half)
        Class.MovingFinger = BuildFinger(Class.Moving, MovingMap, JawYCentre - Half)
        Class.FixedEnvelope = BuildFinger(Class.Fixed, FixedMap, -Half, Hollow=False)
        Class.MovingEnvelope = BuildFinger(Class.Moving, MovingMap, JawYCentre - Half, Hollow=False)

    def TestOutputsExist(Self):
        for Name in [f"{Part}{Suffix}" for Part in Parts for Suffix in (".step", ".stl")] + Images + ["Verification.json", "License.txt"]:
            Self.assertGreater((Output / Name).stat().st_size, 1000, Name)
        Self.assertEqual((Output / "License.txt").read_bytes(), (SourceRoot / "Original/LICENSE").read_bytes())
        for Name, Digest in Self.Report["Files"].items():
            Self.assertEqual(Hashlib.sha256((Output / Name).read_bytes()).hexdigest(), Digest, Name)

    def TestPartsArePrintableSolids(Self):
        for Part in Parts:
            Shape = LoadStep(Output / f"{Part}.step")
            Self.assertEqual(Solids(Shape), 1, Part)
            Self.assertTrue(BRepCheck_Analyzer(Shape.wrapped).IsValid(), Part)
            Mesh = Trimesh.load(Output / f"{Part}.stl", force="mesh")
            Self.assertTrue(Mesh.is_watertight, Part)
            Self.assertLess(max(Mesh.extents), 250, Part)   # Kobra S1 bed

    def TestFingersLieFlatForPrinting(Self):
        """The profile on the bed: the part's height is the finger width, and it sits on z = 0."""
        for Part in ("SoftFingerFixed", "SoftFingerMoving"):
            Mesh = Trimesh.load(Output / f"{Part}.stl", force="mesh")
            Self.assertAlmostEqual(float(Mesh.extents[2]), Design["FingerWidth"], places=2)
            Self.assertAlmostEqual(float(Mesh.bounds[0][2]), 0.0, places=3)
            Self.assertAlmostEqual(float(Mesh.bounds[0][0]), 0.0, places=2)
            Self.assertAlmostEqual(float(Mesh.bounds[0][1]), 0.0, places=2)

    def TestPrintPlacementRoundTrip(Self):
        """FingerPlacement takes the printed finger exactly back to where the checks assumed it."""
        for Part, Solid in (("SoftFingerFixed", Self.FixedFinger), ("SoftFingerMoving", Self.MovingFinger)):
            Back = Transform(LoadStep(Output / f"{Part}.step"), Self.Report["FingerPlacement"][Part])
            Bounds, Expected = Back.BoundingBox(), Solid.BoundingBox()
            for Got, Want in zip((Bounds.xmin, Bounds.xmax, Bounds.ymin, Bounds.ymax, Bounds.zmin, Bounds.zmax),
                                 (Expected.xmin, Expected.xmax, Expected.ymin, Expected.ymax, Expected.zmin, Expected.zmax)):
                Self.assertAlmostEqual(Got, Want, places=2, msg=Part)
            Self.assertAlmostEqual(Volume(Back), Volume(Solid), delta=1.0, msg=Part)

    def TestMountingFeaturesMatchUpstream(Self):
        Placed = JawToBody(0)
        Palm = Self.Report["Dimensions"]["PalmZ"]
        Checks = (MountingFaces(Self.Body, Self.StockBody, Palm), MountingFaces(Transform(Self.Jaw, Placed), Transform(Self.StockJaw, Placed), MovingCheckZ))
        for Record in Checks:
            Self.assertGreater(Record["UpstreamFacesBelowCut"], 90)
            Self.assertGreater(Record["CylindricalFacesBelowCut"], 30)   # screw holes, horn and pocket features
            Self.assertEqual(Record["Missing"], [])
        # Negative control: a 0.01 mm shift must be detected.
        Shifted = Transform(Self.Body, [[1, 0, 0, 0.01], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])
        Self.assertTrue(MountingFaces(Shifted, Self.StockBody, Palm)["Missing"])
        Region = Box(-34.0, 100, -100, 100, -50, Palm - 8)   # the gusset is outside this, on the body's outer side
        Self.assertAlmostEqual(Volume(Self.Body.intersect(Region)), Volume(Self.StockBody.intersect(Region)), delta=0.5)

    def TestRootFitsSocketWithClearance(Self):
        """The finger root sits in the pocket without touching, within the clearance on the sides that carry the load."""
        ToJaw = Np.linalg.inv(JawToBody(0))
        for Rigid, Finger in ((Self.Body, Self.FixedFinger), (Self.Jaw, Transform(Self.MovingFinger, ToJaw))):
            Self.assertLess(CommonVolume(Rigid, Finger), 1e-3)
            Self.assertLess(Distance(Rigid, Finger), Design["SocketClearance"] + 0.01)

    def TestBoltHolesLineUp(Self):
        """A straight rod along y through the bolt centres passes PLA, TPU, PLA and leaves no material in its way."""
        Half = Design["FingerWidth"] / 2 + Design["SocketClearance"] + Design["CheekWall"]
        Radius = 1.5   # an M3 shank
        Moved = Np.linalg.inv(JawToBody(0))
        for Profile, Map, Rigid, Finger, Centre, Place in ((Self.Fixed, FixedMap, Self.Body, Self.FixedFinger, 0.0, None),
                                                            (Self.Moving, MovingMap, Self.Jaw, Self.MovingFinger, JawYCentre, Moved)):
            for Point in BoltCentres(Profile):
                X, Z = Map(Point)[0]
                Rod = Cq.Solid.makeCylinder(Radius, 2 * Half + 2, Cq.Vector(float(X), Centre - Half - 1, float(Z)), Cq.Vector(0, 1, 0))
                Self.assertLess(CommonVolume(Finger, Rod), 1e-3)
                Self.assertLess(CommonVolume(Rigid, Transform(Rod, Place) if Place is not None else Rod), 1e-3)
                # Negative control: the same rod 3 mm over runs into the TPU root.
                Beside = Cq.Solid.makeCylinder(Radius, 2 * Half + 2, Cq.Vector(float(X) + 3, Centre - Half - 1, float(Z)), Cq.Vector(0, 1, 0))
                Self.assertGreater(CommonVolume(Finger, Beside), 1.0)

    def TestBoltLengthSuits35mmScrews(Self):
        """Head on one cheek, the nut in its pocket on the other, the screw through the nut and inside the part."""
        Seat = Design["CheekWall"] + Design["FingerWidth"] + 2 * Design["SocketClearance"] + Design["CheekWall"] - Design["NutDepth"]
        NutHeight = 2.4
        Self.assertGreaterEqual(35, Seat + NutHeight)   # engages the whole nut
        Self.assertLessEqual(35, Seat + Design["NutDepth"] + 1.5)   # does not stick far out of the pocket

    def TestPadsCloseWhereStockCloses(Self):
        """The pads touch at the stock closing angle, so the calibrated closed position still applies."""
        ToJaw = Np.linalg.inv(JawToBody(0))
        Jaw = Transform(Self.MovingEnvelope, ToJaw)
        Self.assertGreater(CommonVolume(Self.FixedEnvelope, Transform(Jaw, JawToBody(ClosingDeg - 0.3))), 1e-3)
        Self.assertGreater(Distance(Self.FixedEnvelope, Transform(Jaw, JawToBody(ClosingDeg + 0.3))), 0)
        Self.assertAlmostEqual(Self.Report["Travel"]["NoseContactDeg"], ClosingDeg, places=1)

    def TestPadsAreParallelWhenClosed(Self):
        Fixed = FixedMap(Np.array([Self.Fixed["PadBottom"], Self.Fixed["PadTop"]]))
        Moving = MovingMap(Np.array([Self.Moving["PadBottom"], Self.Moving["PadTop"]]), ClosingDeg)
        for Pair in (Fixed, Moving):
            Self.assertAlmostEqual(float(Pair[0][0]), float(Pair[1][0]), places=6)   # both vertical
        Self.assertAlmostEqual(float(Fixed[0][0]), float(Moving[0][0]), places=6)    # on the same plane
        Self.assertAlmostEqual(float(Fixed[1][1]), float(Moving[1][1]), places=6)    # at the same height

    def TestOpeningMatchesSmallHand(Self):
        """110 mm between the tips with plenty of servo travel to spare."""
        Opening = Self.Report["Opening"]
        Angle = Opening["HandOpeningJawAngleDeg"]
        Self.assertAlmostEqual(TipGap(Self.Fixed, Self.Moving, Angle), TargetOpeningMm, delta=0.1)
        Self.assertAlmostEqual(TipGap(Self.Fixed, Self.Moving, ClosingDeg), 0.0, delta=1e-6)
        Limits = Self.Report["Travel"]["UrdfLimitsDeg"]
        Self.assertLess(Angle, Limits[1] - 20)
        # Independent check of the gap: from the rendered pose of the nose circle centres, by hand.
        Nose = Np.array([Design["ClosureX"] - Design["NoseRadius"], Design["ClosureZ"]])
        Other = Np.array([Design["ClosureX"] + Design["NoseRadius"], Design["ClosureZ"]])
        Delta = Other - [PivotX, PivotZ]
        Turn = Math.radians(Angle - ClosingDeg)
        Rotated = Np.array([Delta[0] * Math.cos(Turn) + Delta[1] * Math.sin(Turn), -Delta[0] * Math.sin(Turn) + Delta[1] * Math.cos(Turn)]) + [PivotX, PivotZ]
        Self.assertAlmostEqual(float(Np.linalg.norm(Rotated - Nose)) - 2 * Design["NoseRadius"], TargetOpeningMm, delta=0.2)

    def TestHeldObjectsAreHandSized(Self):
        """Largest object held by opposed contact is near the hand span, and well past the stock gripper's 68 mm."""
        Strict = Self.Report["Grasps"]["Strict"]
        Self.assertGreaterEqual(Strict["LargestHeldCylinder"]["DiameterMm"], 100)
        Self.assertLessEqual(Strict["LargestHeldCylinder"]["DiameterMm"], 125)
        Self.assertGreaterEqual(Strict["LargestCagedCylinder"]["DiameterMm"], 44)   # the small hand's closed-ring grip is 43
        Self.assertLess(Strict["LargestHeldCylinder"]["CentreXZ"][1], Self.Report["Dimensions"]["FingertipZ"])   # inside the fingers, not on the tips
        for Name in ("Cylinder10mm", "Cylinder20mm", "Cylinder40mm", "Cylinder66mm"):
            Self.assertIsNotNone(Strict[Name], Name)

    def TestSweepHasNoCollisions(Self):
        """Step the jaw from just open of the closing contact to the open stop, about the real servo axis."""
        Travel = Self.Report["Travel"]
        Stop = Travel["NewOpenStopDeg"] - 0.25
        Self.assertGreater(Travel["NewOpenStopDeg"], 100.0)   # past the URDF limit, as stock
        ToJaw = Np.linalg.inv(JawToBody(0))
        Jaw = Transform(Self.MovingEnvelope, ToJaw)
        for Angle in list(Np.arange(ClosingDeg + 0.5, Stop, 6.0)) + [Stop]:
            Placement = JawToBody(float(Angle))
            Self.assertLess(CommonVolume(Self.Body, Transform(Self.Jaw, Placement)), 1e-3, f"jaw on body at {Angle:.2f} deg")
            Self.assertGreater(Distance(Self.Body, Transform(Jaw, Placement)), 0.5, f"finger on body at {Angle:.2f} deg")
            Self.assertGreater(Distance(Self.FixedEnvelope, Transform(Jaw, Placement)), 0.0, f"finger on finger at {Angle:.2f} deg")
        Self.assertEqual(Self.Report["Sweep"]["Collisions"], [])

    def TestBoltHeadsClearInTravel(Self):
        """The moving socket's screw heads stand 3 mm proud of the cheek: they must clear the body through the whole sweep."""
        Half = Design["FingerWidth"] / 2 + Design["SocketClearance"] + Design["CheekWall"]
        Side = -1 if JawToBody(0)[1, 2] > 0 else 1   # opposite the nut pockets
        for Point in BoltCentres(Self.Moving):
            X, Z = MovingMap(Point)[0]
            Start = JawYCentre + Side * Half
            Head = Cq.Solid.makeCylinder(2.75, 3.0, Cq.Vector(float(X), Start, float(Z)), Cq.Vector(0, Side, 0))
            for Angle in Np.arange(ClosingDeg + 0.5, Self.Report["Travel"]["NewOpenStopDeg"], 8.0):
                Placement = JawToBody(float(Angle)) @ Np.linalg.inv(JawToBody(0))
                Self.assertGreater(Distance(Self.Body, Transform(Head, Placement)), 0.5, f"head at {Angle:.1f} deg")

    def TestSocketsClearTheServo(Self):
        """The added PLA stays off the servo through the whole travel, and leaves the way the servo slides in open."""
        Servo = Trimesh.load(SourceRoot / StockServo, force="mesh")
        Servo.apply_scale(1000)
        Servo.apply_transform(Frames["ServoInBody"])
        Tree = KdTree(Trimesh.sample.sample_surface(Servo, 400000, seed=1)[0])

        def Points(Shape):
            Cq.exporters.export(Cq.Workplane().add(Shape), str(Output / "_Socket.stl"), tolerance=0.05, angularTolerance=0.2)
            Mesh = Trimesh.load(Output / "_Socket.stl", force="mesh")
            (Output / "_Socket.stl").unlink()
            return Np.vstack([Mesh.vertices, Trimesh.sample.sample_surface(Mesh, 60000, seed=1)[0]])

        Fixed = Points(BuildFixedSocket(Self.Fixed, Self.Report["Dimensions"]["PalmZ"]))
        Moving = Points(BuildMovingSocket(Self.Moving, 1 if JawToBody(0)[1, 2] > 0 else -1))
        Self.assertGreater(float(Tree.query(Fixed)[0].min()), 1.0)
        for Angle in Np.arange(ClosingDeg, Self.Report["Travel"]["NewOpenStopDeg"], 5.0):
            Turned = RotateXz(Moving[:, [0, 2]], float(Angle))
            Self.assertGreater(float(Tree.query(Np.stack([Turned[:, 0], Moving[:, 1], Turned[:, 1]], 1))[0].min()), 2.5, f"{Angle:.1f} deg")
        # The servo slides in along +x, from the jaw side. Nothing added may sit in that path.
        Low, High = Servo.bounds
        for Points_ in (Fixed, Moving):
            Path = (Points_[:, 0] > High[0]) & (Points_[:, 1] > Low[1]) & (Points_[:, 1] < High[1]) & (Points_[:, 2] > Low[2] + 1.5) & (Points_[:, 2] < High[2] - 1.5)
            Self.assertEqual(int(Path.sum()), 0)

    def TestPlaJobSupportsTheServoCage(Self):
        """Build-plate-only supports would leave the servo cage roof and idler plate to sag."""
        Project = Zipfile.ZipFile(Output / "Print/1 PLA Body And Moving Jaw.3mf")
        Settings = Json.loads(Project.read("Metadata/project_settings.config"))
        Self.assertEqual(Settings["enable_support"], "1")
        Self.assertEqual(Settings["support_on_build_plate_only"], "0")
        Self.assertEqual(Settings["sparse_infill_density"], "15%")
        Self.assertEqual(Settings["sparse_infill_pattern"], "gyroid")

    def TestTpuPlateHoldsBothFingers(Self):
        Project = Zipfile.ZipFile(Output / "Print/2 TPU 90A Both Fingers.3mf")
        Settings = Json.loads(Project.read("Metadata/project_settings.config"))
        Self.assertEqual(Settings["enable_support"], "0")
        Self.assertEqual(Settings["filament_type"], ["TPU"])
        Code = Project.read("Metadata/plate_1.gcode").decode("utf8", "replace")
        for Name in ("SoftFingerFixed", "SoftFingerMoving"):
            Self.assertIn(f"EXCLUDE_OBJECT_DEFINE NAME={Name}", Code)
        Self.assertIn("G1 E1.4 F60", Code)   # the slow purge line
        Self.assertIn("M140 S35", Code)
        # Stringing: one finger finished before the other, and no lift on retraction.
        Self.assertEqual(Settings["print_sequence"], "by object")
        Starts = [Line.split("NAME=")[1] for Line in Code.splitlines() if Line.startswith("EXCLUDE_OBJECT_START")]
        Self.assertEqual(sum(1 for A, B in zip(Starts, Starts[1:]) if A != B), 1)
        Self.assertEqual(Settings["z_hop"], ["0"])

    def TestWallsAreSized(Self):
        """At the nominal modulus a 20 N grip gives usefully without collapsing, and the strain is modest."""
        Results = Self.Report["FrameAnalysis"]["Results"]["Nominal20MPa"]
        for Case in ("Diameter50", "Diameter100"):
            Row = Results[Case]["20N"]
            Self.assertIsNotNone(Row, Case)
            Self.assertGreater(Row["TravelMm"], 3, Case)
            Self.assertLess(Row["TravelMm"], 20, Case)
            Self.assertGreater(Row["WrapDeg"], 10, Case)
            Self.assertLess(Row["PeakStrainPct"], 25, Case)
        # Still holds 10 N at the soft end of the data sheets, and gives at all at the stiff end.
        Self.assertIsNotNone(Results["Diameter50"]["10N"])
        Self.assertIsNotNone(Self.Report["FrameAnalysis"]["Results"]["Soft10MPa"]["Diameter50"]["10N"])
        Self.assertGreater(Self.Report["FrameAnalysis"]["Results"]["Stiff30MPa"]["Diameter50"]["20N"]["TravelMm"], 2)

    def TestFrameSolverAgainstBeamTheory(Self):
        """A straight cantilever from the same element code: small loads match F L^3 / 3 E I, large ones an elastica integrated separately."""
        Length, Thick, Width, Modulus = 100.0, 4.0, 20.0, 20.0
        Count = 40
        Xy = Np.stack([Np.linspace(0, Length, Count + 1), Np.zeros(Count + 1)], 1)
        EI = Modulus * Width * Thick**3 / 12
        Elements = [{"A": I, "B": I + 1, "L0": Length / Count, "Beta0": 0.0, "Thick": Thick, "EA": Modulus * Width * Thick, "EI": EI} for I in range(Count)]
        Frame = {"Xy": Xy, "Elements": Elements}
        Free = Np.arange(3, 3 * (Count + 1))

        def TipDeflection(Load):
            U = Np.zeros(3 * (Count + 1))
            External = Np.zeros(3 * (Count + 1))
            External[3 * Count + 1] = Load
            for Step in range(1, 21):   # ramp the load so Newton stays on the path
                for _ in range(10):
                    Force, Stiffness, _Peak = FrameModel.Assemble(Frame, U)
                    U[Free] += Np.linalg.solve(Stiffness[Np.ix_(Free, Free)], (External * Step / 20 - Force)[Free])
            return float(U[3 * Count + 1])

        Small = 0.002
        Self.assertAlmostEqual(TipDeflection(Small), Small * Length**3 / (3 * EI), delta=Small * Length**3 / (3 * EI) * 0.01)

        Alpha = 1.0   # F L^2 / E I: a large bend, where the small-deflection formula is 10 % out
        def Shoot(Slope):
            """theta'' = -Alpha cos(theta) along the beam, clamped at the root, no moment at the tip: returns theta'(1) and y(1)."""
            Solved = SolveIvp(lambda S, Y: [Y[1], -Alpha * Math.cos(Y[0]), Math.sin(Y[0])], (0, 1), [0.0, Slope, 0.0], rtol=1e-9, atol=1e-10)
            return Solved.y[1, -1], Solved.y[2, -1]
        Root = BrentQ(lambda Slope: Shoot(Slope)[0], 0.1, 3.0)
        Elastica = Shoot(Root)[1] * Length
        Self.assertAlmostEqual(TipDeflection(Alpha * EI / Length**2), Elastica, delta=Elastica * 0.01)

    def TestArcHelpers(Self):
        """The curved walls end tangent to their circles, on the circle, and curl the stated amount."""
        Arc = WallArc(Np.array([0.0, 0.0]), Np.array([10.0, 80.0]), 3.0, Math.radians(40.0), 1)
        Self.assertAlmostEqual(float(Np.linalg.norm(Arc.End - [10.0, 80.0])), 3.0, places=6)
        Self.assertAlmostEqual(Math.degrees(Arc.LeanEnd - Arc.LeanStart), 40.0, places=6)
        Self.assertAlmostEqual(float(Np.linalg.norm(Arc.At(1.0) - Arc.End)), 0.0, places=6)
        Self.assertAlmostEqual(Arc.FractionOf(Arc.At(0.37)), 0.37, places=6)
        Self.assertAlmostEqual(float((Arc.End - [10.0, 80.0]) @ [Math.sin(Arc.LeanEnd), Math.cos(Arc.LeanEnd)]), 0.0, places=6)
        Points = Np.array(ArcPoints(Np.array([1.0, 0.0]), Np.array([0.0, 1.0]), Np.array([-1.0, 0.0]), 0.1))
        Self.assertTrue(Np.allclose(Np.linalg.norm(Points, axis=1), 1.0))    # on the circle
        Self.assertTrue((Points[:, 1] > -1e-9).all())                        # the way round through the middle point
        Self.assertLess(float(Np.linalg.norm(Points - [0.0, 1.0], axis=1).min()), 0.1)
        Self.assertTrue(Np.allclose(Points[[0, -1]], [[1.0, 0.0], [-1.0, 0.0]]))
        Hit = LineCircle(Np.array([-5.0, 0.0]), Np.array([1.0, 0.0]), Np.zeros(2), 2.0, Np.array([3.0, 0.0]))
        Self.assertAlmostEqual(float(Hit[0]), 2.0, places=9)
        Self.assertAlmostEqual(float(Normal(0.0)[0]), 1.0, places=9)


if __name__ == "__main__":
    Loader = Unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    Result = Unittest.TextTestRunner(verbosity=2).run(Loader.loadTestsFromTestCase(SoftGripperTests))
    Sys.stdout.flush()
    Sys.stderr.flush()
    Os._exit(0 if Result.wasSuccessful() else 1)
