"""The other arm's CAD for the check between two arms (ArmSurface.py, 2026-11-18). Offline: no serial port or camera.

Current     ArmSurface.npz was built from the SO101Parts.glb the 3D view draws (Cad/PrepareArmSurface.py), every moving
            part, the base link left out (as CollisionModel.json's ArmBoxes).
Exact       a part's cell filter answers as every one of its triangles does (BasketSurface's triangle test, and an odd
            crossing count for a box inside a solid piece), for boxes all around and through each part.
Posed       PeerArm puts each part where the other arm's joints put it, on its own mount, and names what a box meets.
Itself      an arm's own link boxes meet its own CAD where it stands (the check sees the arm where it is), and one
            15 cm away meets nothing.

Run:  python TestArmSurface.py
"""
import unittest as Unittest
from pathlib import Path

import numpy as Np

import ArmSurface
import BasketCollision as Collision
import CadKinematics as Cad
from BasketSurface import RayDirection, Surface

Glb = Path(__file__).resolve().parents[1] / "AI Controlled WebApp/public/Cad/SO101Parts.glb"
# CadKinematics.Forward's geometry: the URDF's own angles (no zero-pose offset, every direction +1), and a bent pose.
Geometry = {"CadAlignment": {"Direction": dict.fromkeys(Cad.JointNames, 1), "UrdfAtReferenceDegrees": dict.fromkeys(Cad.JointNames, 0)}}
Home = {"shoulder_pan": 10.0, "shoulder_lift": 30.0, "elbow_flex": -40.0, "wrist_flex": 15.0, "wrist_roll": 20.0, "gripper": 5.0}


def BruteContains(Part, Point) -> bool:
    """Every triangle of the part along the fixed ray, piece by piece: inside a solid piece is an odd crossing count."""
    Corner, First, Second = Part.Triangles[:, 0], Part.Triangles[:, 1] - Part.Triangles[:, 0], Part.Triangles[:, 2] - Part.Triangles[:, 0]
    Cross = Np.cross(RayDirection, Second)
    Determinant = Np.einsum("ij,ij->i", First, Cross)
    Valid = Np.abs(Determinant) > 1e-12
    Inverse = Np.divide(1., Determinant, out=Np.zeros_like(Determinant), where=Valid)
    Delta = Point - Corner
    U = Np.einsum("ij,ij->i", Delta, Cross) * Inverse
    Q = Np.cross(Delta, First)
    V = Q @ RayDirection * Inverse
    Distance = Np.einsum("ij,ij->i", Second, Q) * Inverse
    Hit = Valid & (U >= -1e-10) & (V >= -1e-10) & (U + V <= 1 + 1e-10) & (Distance > ArmSurface.Epsilon)
    for Component in Np.unique(Part.Components[Hit]):
        if Part.Solids[Component]:
            Hits = Np.sort(Distance[Hit & (Part.Components == Component)])
            if (1 + int(Np.count_nonzero(Np.diff(Hits) > ArmSurface.Epsilon))) % 2:
                return True
    return False


def BruteOverlaps(Part, Center, Rotation, Half, Padding) -> bool:
    Expanded = Half + Padding + ArmSurface.Epsilon
    return bool(Surface.TriangleContact((Part.Triangles - Center) @ Rotation, Expanded)) or BruteContains(Part, Center)


class ArmSurfaceTests(Unittest.TestCase):
    def TestItWasBuiltFromTheGlbThe3DViewDraws(Self):
        Self.assertEqual(ArmSurface.SourceSha256(), ArmSurface.GlbSha256(Glb),
                         "SO101Parts.glb changed: rebuild ArmSurface.npz (python Cad/PrepareArmSurface.py)")
        Links = {Part.Link for Part in ArmSurface.Parts()}
        Self.assertNotIn(Cad.Model["Root"], Links, "the base link stays out, as in the ArmBoxes")
        Self.assertEqual(Links, {Box["Link"] for Box in Collision.Model["ArmBoxes"]} - {Cad.Model["Root"]})
        for Part in ArmSurface.Parts():
            Self.assertTrue(Part.Solids.any(), f"{Part.Name}: no watertight piece")
            Self.assertEqual(int(Part.CellStarts[-1]), len(Part.Triangles), f"{Part.Name}: every triangle in one cell")
            Inside = Np.all((Part.Triangles.min(axis=1) >= Part.CellLow[Np.searchsorted(Part.CellStarts, Np.arange(len(Part.Triangles)), "right") - 1] - 1e-9))
            Self.assertTrue(Inside, f"{Part.Name}: a cell's box holds each of its triangles")

    def TestTheCellFilterAnswersAsEveryTriangleDoes(Self):
        Rng = Np.random.default_rng(20261118)
        Checked = Met = 0
        for Part in ArmSurface.Parts():
            Low, High = Part.Bounds
            for _ in range(24):
                Center = Rng.uniform(Low - 2, High + 2)
                Rotation, _ = Np.linalg.qr(Rng.normal(size=(3, 3)))
                Half = Rng.uniform(0.1, 2.5, size=3)
                Padding = float(Rng.choice([0.0, 0.25]))
                Expected = BruteOverlaps(Part, Center, Rotation, Half, Padding)
                Self.assertEqual(Part.Check(Center, Rotation, Half, Padding), Expected, f"{Part.Name} at {Center}")
                Checked, Met = Checked + 1, Met + Expected
        Self.assertGreater(Met, Checked // 5, "boxes meeting the parts were tested too")
        Self.assertLess(Met, Checked, "and boxes missing them")

    def TestASmallBoxInsideASolidPieceMeetsIt(Self):
        for Part in ArmSurface.Parts():
            Piece = int(Np.flatnonzero(Part.Solids)[0])
            Triangles = Part.Triangles[Part.Components == Piece]
            # A point just inside the piece: a triangle's centre, stepped against its outward normal (the piece's centroid
            # side), checked by brute force first.
            Center = Triangles.reshape(-1, 3).mean(axis=0)
            for Triangle in Triangles[:: max(1, len(Triangles) // 40)]:
                Middle = Triangle.mean(axis=0)
                Normal = Np.cross(Triangle[1] - Triangle[0], Triangle[2] - Triangle[0])
                if not Np.linalg.norm(Normal):
                    continue
                Normal /= Np.linalg.norm(Normal)
                Point = Middle - Normal * 0.05 * (1 if Np.dot(Middle - Center, Normal) > 0 else -1)
                if BruteContains(Part, Point):
                    break
            else:
                Self.skipTest(f"{Part.Name}: no inside point found")
            Self.assertTrue(Part.Contains(Point), Part.Name)
            Self.assertTrue(Part.Check(Point, Np.eye(3), Np.full(3, 0.01), 0.0), Part.Name)

    def TestAPosedArmNamesWhatABoxMeets(Self):
        Shift = Np.array([10.0, 0.0, 0.0])
        Peer = ArmSurface.PeerArm(Geometry, Home, Shift, "left arm")
        Links, _ = Cad.Forward(Geometry, Home)
        Gripper = Links["gripper_link"]
        # The gripper link's triangle farthest from its origin (the fixed jaw's tip): a 1 mm box on it, on the shifted
        # mount, meets it, and is named.
        Part = next(Each for Each in ArmSurface.Parts() if Each.Link == "gripper_link")
        Tip = Part.Triangles[int(Np.argmax(Np.linalg.norm(Part.Triangles.mean(axis=1), axis=1)))].mean(axis=0)
        Point = Gripper[:3, :3] @ Tip + Gripper[:3, 3]
        Self.assertEqual(Peer.Overlaps(Point + Shift, Np.eye(3), Np.full(3, 0.05)), "left arm (gripper link)")
        # The same box where the tip would be without the shift: 10 cm from the arm, met by nothing.
        Self.assertIsNone(Peer.Overlaps(Point, Np.eye(3), Np.full(3, 0.05)))
        # A box 1 cm clear of the arm's bound meets nothing.
        Clear = Np.array([Peer.High[0] + 1.5, (Peer.Low[1] + Peer.High[1]) / 2, (Peer.Low[2] + Peer.High[2]) / 2])
        Self.assertIsNone(Peer.Overlaps(Clear, Np.eye(3), Np.full(3, 0.5)))

    def TestAnArmsOwnLinkBoxesMeetItsOwnCadAndNotOneMovedAway(Self):
        for Shift, Expected in ((Np.zeros(3), True), (Np.array([0.0, 0.0, 60.0]), False)):
            Peer = ArmSurface.PeerArm(Geometry, Home, Shift, "other arm")
            Links, _ = Cad.Forward(Geometry, Home)
            Met = []
            for Box in Collision.Model["ArmBoxes"]:
                if Box["Link"] == Cad.Model["Root"]:
                    continue
                Bounds = Np.array(Box["BoundsCm"])
                Transform = Links[Box["Link"]]
                Center = Transform[:3, :3] @ Bounds.mean(axis=0) + Transform[:3, 3]
                Met.append(Peer.Overlaps(Center, Transform[:3, :3], (Bounds[1] - Bounds[0]) / 2))
            Self.assertEqual(all(Met), Expected, Met)
            Self.assertEqual(any(Met), Expected, Met)


Cases = (ArmSurfaceTests,)


def load_tests(Loader, Tests, Pattern):
    """`python -m unittest TestArmSurface` runs the Test* methods too (unittest names this hook)."""
    Prefixed = Unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return Unittest.TestSuite(Prefixed.loadTestsFromTestCase(Case) for Case in Cases)


if __name__ == "__main__":
    Loader = Unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    Result = Unittest.TextTestRunner(verbosity=2).run(Unittest.TestSuite(Loader.loadTestsFromTestCase(Case) for Case in Cases))
    raise SystemExit(not Result.wasSuccessful())
