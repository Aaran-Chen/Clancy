"""The desk's front edge is where the frame shows it, not where it was on 2026-09-28 (DepthGeometry._DeskEdgeY). No hardware.

On 2026-10-30 at 20:51 "grab the pill bottle" was refused: "the pill bottle is in view but the camera could not measure it
(the object meets the desk surface at Y 23.0, in front of the desk's edge (Y 25.5))". The bottle stood on the desk right at
its front edge; the cart had moved nearer the desk since DeskFrontEdgeYCm (25.5) was measured. In that frame the bin's far
rim (top Z -0.7 at Y 22.0) hides the desk up to about Y 24.7, where the ray over it meets the desk (Y 24.8 measured beside
the bottle, DeskEdgeToleranceCm in front of which its contact may lie), and the bottle's base: its
lowest points seen, its contact, are 4 cm up its front at Y 23.02, 1.37 cm in front of its top's centre. Here:

- the 20:52:30 /locate replays (TestFixtures/DeskEdge-2026-10-30, kept in git, with the calibration as fitted): the bottle
  is measured on the desk at about X 12, Y 24.4, through MeasureBox and the locator's row (its outline and depth refine),
  and with no edge measured the old refusal comes back word for word; every other object measures as recorded;
- the edge still refuses: in that frame a desk contact more than DeskEdgeToleranceCm in front of the edge measured there,
  or at or in front of the bin's far rim (BinRimYCm) whatever edge is measured, and boxes drawn along the rim in front of
  the bottle are never measured on the desk;
- synthetic (TestDepthCamera's ray-caster, the desk's edge 0.5 cm behind a rim wall at the bin's far side): a block on
  the desk just behind the rim is measured on the desk, a block standing on the rim is not, and with the desk's edge
  3.5 cm behind the rim a block at the desk's height in the gap is refused with the edge measured there.

Run:  python TestDeskEdge.py
"""
import json
import os
import re
import unittest
from pathlib import Path
from unittest.mock import patch

import cv2
import numpy as np

# Records go to the test captures root, never the real one; no declared surfaces.
os.environ["SO101_CAPTURES_ROOT"] = str(Path(__file__).resolve().parent / "TestArtifacts" / "SessionCaptures")
os.environ["SO101_DECLARED_SURFACES"] = str(Path(__file__).resolve().parent / "TestArtifacts" / "NoDeclaredSurfaces.json")

import TestDepthCamera as TDC  # noqa: E402  (the ray-caster and camera models)
from TestOccludedDesk import ArmFromRaw  # noqa: E402
import CameraDrift as CD  # noqa: E402
import DepthGeometry as DG  # noqa: E402
import object_locator  # noqa: E402
import RecordedCaptures as RC  # noqa: E402
import RobotReference as RR  # noqa: E402

Fixture = json.loads(RC.Fixture("DeskEdge-2026-10-30", "Capture.json").read_text(encoding="utf-8"))
Width, Height = 1280, 720
# The keys of a diagnostic the locator adds beside MeasureBox's own.
NoteKeys = {"label", "box", "refine", "task_row", "outline", "withheld", "depth_refined"}


TurnKeys = {"yaw_deg", "oriented_size_cm"}


def Plain(Value):
    """A result as its JSON record holds it."""
    return json.loads(json.dumps(Value))


class RealDeskEdgeTests(unittest.TestCase):
    """The 20:52:30 /locate, as recorded."""

    @classmethod
    def setUpClass(Class):
        Class.Model = Fixture["model"]
        Class.Camera = {Key: Class.Model[Key] for Key in ("fx", "fy", "cx", "cy", "dist")} | {"width": Width, "height": Height}
        Class.Depth = cv2.imread(str(RC.Fixture("DeskEdge-2026-10-30", Fixture["depth"])), cv2.IMREAD_UNCHANGED)
        Arm = ArmFromRaw(Fixture["raws"], RR.ReferenceRaw(Class.Model))
        Class.Exclude = staticmethod(DG.ArmExclusion(Arm["joints"]))
        # As object_locator measured it: the calibrated desk verified, automatic supports on (the camera gate passed).
        Class.Surfaces = DG.WorkspaceSurfaces(CD.DisplayDeskPlane(Class.Model), Class.Model.get("table_z"), Declared=[],
                                              Automatic=True, Desk=True, DeskDiagnostics=True)
        Class.Rows = {Row["label"]: Row for Row in Fixture["detections"]}
        Class.Recorded = {Item["label"]: Item for Item in Fixture["recorded_diagnostics"]}

    def Measure(Self, Box, Only=None, Trace=None):
        Extra = {**({"Only": Only} if Only is not None else {}), **({"Trace": Trace} if Trace is not None else {})}
        return DG.MeasureBox(Self.Depth, tuple(Box), Self.Camera, Self.Model, float(Self.Model["table_z"]), Fixture["mirrored"],
                             Surfaces=Self.Surfaces, Exclude=Self.Exclude, **Extra)

    def Outline(Self, Row):
        return object_locator._OutlineMask(Row.get("outline"), tuple(Row["box"]), Width, Height, Fixture["mirrored"])

    def MeasureWithEdges(Self, Box, Only=None):
        """MeasureBox, and the edges _DeskEdgeY measured on the way."""
        Edges, Measured = [], DG._DeskEdgeY

        def Spy(*Arguments):
            Edges.append(Measured(*Arguments))
            return Edges[-1]
        with patch.object(DG, "_DeskEdgeY", Spy):
            return Self.Measure(Box, Only), Edges

    def TestThePillBottleAtTheEdgeIsMeasuredOnTheDesk(Self):
        Row, Recorded = Self.Rows["pill bottle"], Self.Recorded["pill bottle"]
        Self.assertIn("in front of the desk's edge (Y 25.5)", Recorded["error"])
        Self.assertIsNotNone(Self.Outline(Row), "the model's outline limits the bottle's pixels, as live")
        Result, Edges = Self.MeasureWithEdges(Row["box"], Self.Outline(Row))
        Self.assertTrue(Result["ok"], Result)
        Self.assertEqual(Result["support_branch"], "desk")
        # Where it was refused: the same contact, the same desk under it.
        Self.assertEqual(Result["contact_cm"], Recorded["contact_cm"])
        Self.assertEqual((Result["support_z_measured"], Result["desk_offset_cm"]), (Recorded["support_z_measured"], Recorded["desk_offset_cm"]))
        Self.assertTrue(11.0 <= Result["x"] <= 13.0 and 24.0 <= Result["y"] <= 26.0, Result)
        Self.assertAlmostEqual(Result["z"], float(DG.DeskHeight(Self.Surfaces, Result["x"], Result["y"])), delta=0.5)
        Self.assertTrue(7.0 <= Result["height_cm"] <= 9.0 and max(Result["size_cm"]) <= 4.0, Result)
        # The edge in that frame: the line the rim's shadow ends on, 1.6 cm behind the contact, within the tolerance.
        Self.assertEqual(len(Edges), 1)
        Self.assertTrue(24.2 <= Edges[0] <= 25.2, Edges)
        Self.assertGreater(Result["contact_cm"][1], Edges[0] - DG.DeskEdgeToleranceCm)
        print(f"  pill bottle: X {Result['x']} Y {Result['y']} Z {Result['z']}, {Result['height_cm']} cm tall; contact "
              f"Y {Result['contact_cm'][1]}, the desk's edge measured at Y {Edges[0]:.2f}")

    def TestWithNoEdgeMeasuredTheOldRefusalStands(Self):
        Row, Recorded = Self.Rows["pill bottle"], Self.Recorded["pill bottle"]
        with patch.object(DG, "_DeskEdgeY", lambda *Arguments: None):
            Result = Self.Measure(Row["box"], Self.Outline(Row))
        Self.assertFalse(Result["ok"])
        Self.assertEqual(Result["error"], Recorded["error"])
        Self.assertEqual(Plain(Result), {Key: Value for Key, Value in Recorded.items() if Key not in NoteKeys})

    def TestTheLocatorsRowMeasuresIt(Self):
        # The single call's task row as object_locator measures it: inside its outline, then the depth's refine.
        Row, Diagnostics = Self.Rows["pill bottle"], []

        def Measure(Label, U, V, Box, Note, only=None, trace=None):
            Result = Self.Measure(Box, only, trace)
            Diagnostics.append({"label": Label, "box": list(Box), **Note, **Result})
            return (Result, None) if Result["ok"] else (None, f"not measurable: {Result['error']}")
        Entry, Reason, Box, Whole = object_locator._MeasureRow(Measure, Row, Row["label"], Width, Height, Fixture["mirrored"],
                                                               Diagnostics, {}, {})
        Self.assertIsNone(Reason)
        Self.assertTrue(Entry["ok"] and Whole, (Entry, Whole))
        Self.assertEqual(tuple(Box), tuple(Row["box"]), "the tight box's measurement stands: the bottle ends inside it")
        Self.assertEqual(len(Diagnostics), 1)
        Self.assertTrue(Diagnostics[0]["outline"] and Diagnostics[0]["depth_refined"], Diagnostics[0])

    def TestTheOtherObjectsMeasureAsRecorded(Self):
        Others = [Row for Row in Fixture["detections"] if not Row["task_row"]]
        Self.assertEqual(sorted(Row["label"] for Row in Others), ["cloth", "keyboard", "mouse", "remote", "smartwatch"])
        for Row in Others:
            with Self.subTest(Row["label"]):
                Self.assertIsNone(Self.Outline(Row))
                Recorded = {Key: Value for Key, Value in Self.Recorded[Row["label"]].items() if Key not in NoteKeys}
                # (2026-11-18: a clearly long footprint's yaw_deg / oriented_size_cm are only added.)
                Measured = Plain(Self.Measure(Row["box"]))
                Self.assertIn(len(TurnKeys & set(Measured)), (0, 2), Measured)
                Self.assertEqual({Key: Value for Key, Value in Measured.items() if Key not in TurnKeys}, Recorded)

    def TestTheEdgeStillRefusesInThatFrame(Self):
        Row = Self.Rows["pill bottle"]
        _, Edges = Self.MeasureWithEdges(Row["box"], Self.Outline(Row))
        Edge, X = Edges[0], 10.81
        # Clearly in front of the edge measured there: refused, naming it.
        Self.assertEqual(DG._ContactMismatch("desk", X, Edge - DG.DeskEdgeToleranceCm - 0.1, None, Edge),
                         f"the object meets the desk surface at Y {Edge - DG.DeskEdgeToleranceCm - 0.1:.1f}, "
                         f"in front of the desk's edge (Y {Edge:.1f} in this frame)")
        Self.assertIsNone(DG._ContactMismatch("desk", X, Edge - DG.DeskEdgeToleranceCm + 0.1, None, Edge))
        # At or in front of the bin's far rim: refused whatever edge is measured, as before.
        for Y in (DG.BinRimYCm, DG.BinRimYCm - 0.5, 20.0):
            for Measured in (None, DG.BinRimYCm - 1.0, Edge):
                with Self.subTest(y=Y, edge=Measured):
                    Self.assertEqual(DG._ContactMismatch("desk", X, Y, None, Measured),
                                     f"the object meets the desk surface at Y {Y:.1f}, in front of the desk's edge (Y 25.5)")
        # No edge measured: DeskFrontEdgeYCm, as before; behind it nothing changes.
        Self.assertIsNotNone(DG._ContactMismatch("desk", X, 25.0, None, None))
        Self.assertIsNone(DG._ContactMismatch("desk", X, 25.6, None, None))
        Self.assertIsNone(DG._ContactMismatch("desk", X, 25.6, None, 30.0))
        # Only the desk branch uses it.
        Self.assertIsNone(DG._ContactMismatch("bin", X, 20.0, None, Edge))

    def TestTheRimInFrontOfTheBottleIsNeverTheDesk(Self):
        # Boxes along the bin's far rim, in front of the bottle and either side (native pixels; the capture is not mirrored).
        # Every one measures exactly as with no edge measured (DeskFrontEdgeYCm alone): none is on the desk in front of
        # the old edge. (Two behind it are, as before: something low on the desk at X -12, Y 26-29.)
        Boxes = OnTheDesk = 0
        for U0 in range(300, 751, 50):
            for V0, Size in ((420, (100, 80)), (450, (60, 60)), (450, (100, 80)), (480, (100, 80))):
                Box = (U0 / Width, V0 / Height, (U0 + Size[0]) / Width, (V0 + Size[1]) / Height)
                with Self.subTest(box=(U0, V0, *Size)):
                    Result = Self.Measure(Box)
                    with patch.object(DG, "_DeskEdgeY", lambda *Arguments: None):
                        Self.assertEqual(Result, Self.Measure(Box))
                    if Result["ok"] and Result["support_branch"] == "desk":
                        Self.assertGreaterEqual(Result["contact_cm"][1], DG.DeskFrontEdgeYCm, Result)
                        OnTheDesk += 1
                    Boxes += 1
        Self.assertEqual((Boxes, OnTheDesk), (40, 2))


TableZ, Camera = TDC.TableZ, TDC.HeadCamera
# A wall along the bin's far side, its top BinRimTopZCm, 1 cm thick.
RimWall = (np.array([-DG.BinHalfWidthCm, DG.BinRimYCm - 1.0, TDC.RoomFloorZ]), np.array([DG.BinHalfWidthCm, DG.BinRimYCm, DG.BinRimTopZCm]))


def RimWorkspace(EdgeY, Items=()):
    """TestDepthCamera's workspace with the desk's front edge at EdgeY and the rim wall."""
    Desk, Bin = TDC.Workspace()[:2]
    return [(np.array([Desk[0][0], EdgeY, Desk[0][2]]), Desk[1]), Bin, RimWall, *Items]


class SyntheticRimTests(unittest.TestCase):
    """The head camera over a bin with a far rim, the desk right behind it or 3.5 cm behind it."""

    @classmethod
    def setUpClass(Class):
        Class.Model = TDC.Verified(Camera, TDC.Workspace(), FloorZ=TDC.RoomFloorZ)
        Class.Surfaces = DG.WorkspaceSurfaces(CD.DisplayDeskPlane(Class.Model), TableZ)

    def Measure(Self, EdgeY, Item):
        # Drawn loose sideways (half the block's width each way), so it and its ring show the desk on both sides of it,
        # with an outline (the block's own pixels, grown 3 px) as the single call's model gives one: the rim wall in
        # front of the block is in the box too.
        Depth = TDC.RenderDepth(Camera, RimWorkspace(EdgeY, [Item]), FloorZ=TDC.RoomFloorZ)
        Bare = TDC.RenderDepth(Camera, RimWorkspace(EdgeY), FloorZ=TDC.RoomFloorZ)
        Only = cv2.dilate((Depth != Bare).astype(np.uint8), np.ones((7, 7), np.uint8)).astype(bool)
        Box = TDC.CaptureBox(Camera, *Item)
        Wide = 0.5 * (Box[2] - Box[0])
        Box = [Box[0] - Wide, Box[1], Box[2] + Wide, Box[3]]
        return DG.MeasureBox(Depth, Box, TDC.Intrinsics, Self.Model, TableZ, True, Surfaces=Self.Surfaces, Only=Only)

    def TestABlockOnTheDeskJustBehindTheRimIsMeasured(Self):
        # The desk's edge 0.5 cm behind the rim (2026-10-30's cart), a 3 x 3 x 7 cm block 1 cm behind that.
        EdgeY = DG.BinRimYCm + 0.5
        Block = (np.array([-12.0, EdgeY + 1.0, TableZ]), np.array([-9.0, EdgeY + 4.0, TableZ + 7.0]))
        Result = Self.Measure(EdgeY, Block)
        Self.assertTrue(Result["ok"], Result)
        Self.assertEqual(Result["support_branch"], "desk")
        Self.assertLess(Result["contact_cm"][1], DG.DeskFrontEdgeYCm, "the old edge would have refused it")
        Self.assertAlmostEqual(Result["z"], TableZ, delta=0.3)
        Self.assertAlmostEqual(Result["height_cm"], 7.0, delta=0.4)
        Self.assertAlmostEqual(Result["y"], EdgeY + 2.5, delta=0.5)

    def TestABlockOnTheRimIsNotOnTheDesk(Self):
        for EdgeY in (DG.BinRimYCm + 0.5, DG.BinRimYCm + 3.0):
            Block = (np.array([-12.0, DG.BinRimYCm - 1.0, DG.BinRimTopZCm]), np.array([-9.0, DG.BinRimYCm, DG.BinRimTopZCm + 5.0]))
            with Self.subTest(edge=EdgeY):
                Result = Self.Measure(EdgeY, Block)
                Self.assertFalse(Result["ok"] and Result["support_branch"] == "desk", Result)

    def TestADeskHeightContactInTheGapIsRefused(Self):
        # The desk's edge 3.5 cm behind the rim (as on 2026-09-28): a block at the desk's height in the gap past the
        # bin's side (no rim in front of it) meets nothing there; its contact is more than the tolerance in front of
        # the edge measured beside it, so it is refused, naming that edge.
        EdgeY = DG.BinRimYCm + 3.5
        Block = (np.array([-29.0, DG.BinRimYCm + 0.5, TableZ]), np.array([-26.0, DG.BinRimYCm + 1.5, TableZ + 6.0]))
        Result = Self.Measure(EdgeY, Block)
        Self.assertFalse(Result["ok"], Result)
        Self.assertEqual(Result["support_branch"], "desk", Result)
        Self.assertTrue(DG.BinRimYCm < Result["contact_cm"][1] < EdgeY - DG.DeskEdgeToleranceCm, Result)
        # The farther side's edge counts: on the bin's side the rim wall's shadow hides the desk's first 2 cm.
        Named = re.search(r"in front of the desk's edge \(Y (\d+\.\d) in this frame\)", Result["error"])
        Self.assertIsNotNone(Named, Result["error"])
        Self.assertTrue(EdgeY - 0.5 <= float(Named.group(1)) <= EdgeY + 2.5, Result["error"])


Cases = (RealDeskEdgeTests, SyntheticRimTests)


def load_tests(Loader, Tests, Pattern):
    """`python -m unittest TestDeskEdge` runs the Test* methods too (unittest names this hook)."""
    Prefixed = unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return unittest.TestSuite(Prefixed.loadTestsFromTestCase(Case) for Case in Cases)


if __name__ == "__main__":
    Loader = unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    Suite = unittest.TestSuite(Loader.loadTestsFromTestCase(Case) for Case in Cases)
    Result = unittest.TextTestRunner(verbosity=2).run(Suite)
    raise SystemExit(not Result.wasSuccessful())
