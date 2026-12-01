"""Build a soft SO-101 follower gripper: TPU 90A Fin Ray fingers on rigid PLA sockets, opening like a small adult hand.

Four printed parts:
  SoftGripperFixedJawBody (PLA): Wrist_Roll_Follower_SO101 with its finger replaced by a socket. Everything below
    the socket (servo pocket, screw holes, wrist roll interface) is the upstream solid, untouched.
  SoftGripperMovingJaw (PLA): Moving_Jaw_SO101 with its finger replaced by a socket. Hub, horn interface, idler side
    and crossbar are the upstream solid, untouched.
  SoftFingerFixed, SoftFingerMoving (TPU 90A): the fingers, bolted into the sockets with two M3 x 35 and nuts each.

Why not all TPU: at about 20 MPa the servo pocket, horn interface and wrist mount would flex under the arm's own load,
so only the fingers are soft.

Target: 110 mm between the fingertips, the 5th percentile female maximum functional hand spread (Pheasant's Bodyspace
table via a secondary source), reached well inside the servo's travel. The noses meet at the stock jaws' closing
angle, so the existing calibrated closed position still applies.

Geometry is built in the wrist roll follower part frame (the body frame), jaw axis along +Y, positive gripper angles
open, as in PrepareLargeGripper.py, whose helpers this reuses. The moving finger is laid out in the closed pose, x
mirrored, so both fingers come from the same profile code in SoftFingerProfile.py.

Run from the Cad folder with the Cad virtual environment:
  & .venv\\Scripts\\python.exe PrepareSoftGripper.py
It writes STEP/STL/PNG/Verification.json/License.txt to Aaran 3D Prints\\SO101\\Soft Gripper.
"""
import json as Json
import math as Math
import os as Os
from pathlib import Path
import shutil as Shutil
import subprocess as Subprocess
import sys as Sys

import cadquery as Cq
import numpy as Np
import trimesh as Trimesh
from OCP.BRepCheck import BRepCheck_Analyzer

import PrepareLargeGripper as Large
from PrepareLargeGripper import (Box, CommonVolume, Distance, JawToBody, LoadStep, MountingFaces, OverhangArea, PivotX, PivotZ, RotateXz,
                                 RoundedPrism, SectionPoints, Sha256, Solids, Transform, Volume)
import SoftFingerFrame as FrameModel
from SoftFingerProfile import BuildProfile, Normal, Sample

Output = Path.home() / "Aaran 3D Prints/SO101/Soft Gripper"

# Millimetres and degrees. Walls are whole 0.45 mm extrusion lines. See Verification.json FrameAnalysis for what they give.
Design = {
    "FingerWidth": 26.0,        # across the jaw plane; with the 4 mm cheeks the socket is about as wide as the body
    "RootDepth": 24.0,          # contact wall to back wall where the finger leaves the socket
    "RootLength": 14.0,         # clamped inside the socket
    "RootChamfer": 1.0,
    "RootLip": 2.0,             # solid above the socket so no cell corner sits on the socket's edge
    "ContactWall": 1.8,
    "BackWall": 2.7,
    "Rib": 2.25,
    "RibPitch": 9.0,
    "FirstCell": 14.0,          # long enough that the first tilted rib lands above the root
    "RibTiltDeg": 30.0,         # back end of each rib nearer the root; gives more wrap for the same stiffness
    "MinCellWidth": 3.0,        # the finger is solid where a cell would be narrower than this
    "NoseRadius": 2.5,
    "CurlDeg": 60.0,            # the contact wall turns this much toward the object, root to tip, so big objects sit inside the fingers
    "BackCurlDeg": 40.0,        # and the back wall with it, so the curl does not thin the finger
    "CellRound": 0.8,           # cell corners, against tearing
    "PadLength": 8.0,           # flat fingertip pad, parallel to the other one when closed
    "KnuckleRadius": 3.0,       # where the curled contact wall turns onto the pad
    "FixedRootX": -16.0,        # where the fixed contact wall leaves the socket
    "FixedRootZ": 52.0,
    "MovingRootX": 15.0,        # the same for the moving finger, jaw at 0 deg
    "MovingRootZ": 60.0,
    "ClosureX": -1.0,           # where the noses touch when the jaw closes
    "ClosureZ": 128.0,
    "MovingCutZ": 46.0,         # stock moving jaw kept below this (hub, yoke, crossbar)
    "SocketWall": 4.0,          # front and back of the pocket
    "CheekWall": 4.0,           # sides of the pocket, carrying the bolts
    "SocketClearance": 0.15,
    "BoltFractions": (0.27, 0.73),   # across the root depth
    "BoltClearance": 3.4,       # through the PLA cheeks
    "BoltInTpu": 3.2,           # through the TPU root
    "NutAcrossFlats": 5.7,      # M3 nut pocket
    "NutDepth": 2.6,
}
TargetOpeningMm = 110.0
Moduli = {"Soft": 10.0, "Nominal": 20.0, "Stiff": 30.0}   # MPa. Data sheets for 90A disagree: 5.3 (Bambu) to about 30 (Inslogic)
TpuDensity = 1.21                                         # g/cm3
ClosingDeg = -11.409                                      # stock jaw-on-jaw contact, measured by PrepareLargeGripper.py and checked below
JawYCentre = -0.12                                        # the upstream moving jaw is centred here
MovingCheckZ = 36.0                                       # horn and idler features are below this; the wedge changes the crossbar's outer faces above it
Pivot = Np.array([PivotX, PivotZ])
Mirror = Np.array([-1.0, 1.0])


def ClosedDirection(Vector):
    """A jaw-frame direction (jaw at 0 deg) as seen with the jaw closed."""
    return RotateXz(Pivot + Np.atleast_2d(Vector), ClosingDeg)[0] - Pivot


def FixedProfile(Spec=Design):
    Nose = [Spec["ClosureX"] - Spec["NoseRadius"], Spec["ClosureZ"]]
    return BuildProfile([Spec["FixedRootX"], Spec["FixedRootZ"]], [0, 1], [-1, 0], Nose, Spec)


def MovingProfile(Spec=Design):
    Root = RotateXz([[Spec["MovingRootX"], Spec["MovingRootZ"]]], ClosingDeg)[0]
    Nose = Np.array([Spec["ClosureX"] + Spec["NoseRadius"], Spec["ClosureZ"]])
    return BuildProfile(Root * Mirror, ClosedDirection([0, 1]) * Mirror, ClosedDirection([1, 0]) * Mirror, Nose * Mirror, Spec)


def FixedMap(Points):
    return Np.atleast_2d(Points)


def MovingMap(Points, AngleDeg=0.0):
    """Moving profile coordinates to the body frame with the jaw at AngleDeg."""
    return RotateXz(Np.atleast_2d(Points) * Mirror, AngleDeg - ClosingDeg)


def EdgesToWire(Edges, Map, Y):
    def Vector(Point):
        Mapped = Map(Point)[0]
        return Cq.Vector(float(Mapped[0]), Y, float(Mapped[1]))
    Built = [Cq.Edge.makeLine(Vector(E[1]), Vector(E[2])) if E[0] == "Line" else Cq.Edge.makeThreePointArc(Vector(E[1]), Vector(E[2]), Vector(E[3]))
             for E in Edges]
    return Cq.Wire.assembleEdges(Built)


def RoundedWire(Wire, Radius):
    for Sign in (1, -1):   # same trick as RoundedPrism: one order rounds convex corners, the other concave
        Wire = Wire.offset2D(Sign * Radius, "arc")[0].offset2D(-Sign * Radius, "arc")[0]
    return Wire


def BoltCentres(Profile):
    """Where the two M3 bolts pass through the root, in the profile's plane."""
    Depth = Design["RootDepth"]
    return [Profile["Root"] + Profile["RootBack"] * Depth * F - Profile["RootUp"] * Design["RootLength"] / 2 for F in Design["BoltFractions"]]


def BuildFinger(Profile, Map, Y0, Hollow=True):
    """The finger solid in the body frame. Hollow=False gives the outer envelope for grasp and collision checks."""
    Width = Design["FingerWidth"]
    Outer = EdgesToWire(Profile["Outline"], Map, Y0)
    Inners = []
    if Hollow:
        Inners = [RoundedWire(EdgesToWire(Cell, Map, Y0), Design["CellRound"]) for Cell in Profile["Cells"]]
        for Centre in BoltCentres(Profile):
            Point = Map(Centre)[0]
            Inners.append(Cq.Wire.makeCircle(Design["BoltInTpu"] / 2, Cq.Vector(float(Point[0]), Y0, float(Point[1])), Cq.Vector(0, 1, 0)))
    return Cq.Solid.extrudeLinear(Cq.Face.makeFromWires(Outer, Inners), Cq.Vector(0, Width, 0))


def HexPrism(CentreX, CentreZ, Y0, Y1, AcrossFlats):
    """Hexagonal prism along y with a point up, which prints without support on its side."""
    Radius = AcrossFlats / Math.sqrt(3)
    Points = [(CentreX + Radius * Math.sin(Math.radians(60 * K)), CentreZ + Radius * Math.cos(Math.radians(60 * K))) for K in range(6)]
    return RoundedPrism(Points, Y0, Y1, 0)


def BuildSocket(Outline, PocketX, Floor, Top, YCentre, Bolts, NutSide):
    """The pocket the finger root drops into, with bolt holes across the cheeks and nut pockets on one side."""
    D = Design
    Half = D["FingerWidth"] / 2 + D["SocketClearance"]
    Y0, Y1 = YCentre - Half - D["CheekWall"], YCentre + Half + D["CheekWall"]
    Socket = RoundedPrism(Outline, Y0, Y1, 0)
    Socket = Socket.cut(Box(PocketX[0], PocketX[1], YCentre - Half, YCentre + Half, Floor, Top + 5))
    for X, Z in Bolts:
        Bore = Cq.Solid.makeCylinder(D["BoltClearance"] / 2, Y1 - Y0 + 2, Cq.Vector(float(X), Y0 - 1, float(Z)), Cq.Vector(0, 1, 0))
        Socket = Socket.cut(Bore)
        Nut = (HexPrism(float(X), float(Z), Y1 - D["NutDepth"], Y1 + 1, D["NutAcrossFlats"]) if NutSide > 0
               else HexPrism(float(X), float(Z), Y0 - 1, Y0 + D["NutDepth"], D["NutAcrossFlats"]))
        Socket = Socket.cut(Nut)
    return Socket


def BuildFixedSocket(Profile, Floor):
    D = Design
    Top = D["FixedRootZ"]
    Inner = D["FixedRootX"] + D["SocketClearance"]
    Back = D["FixedRootX"] - D["RootDepth"] - D["SocketClearance"]
    Outer = Back - D["SocketWall"]
    BodySide = -35.2
    Overhang = BodySide - Outer
    # The part past the body's outer side is carried on a 45 deg gusset, so the body still prints upright.
    Outline = [(Inner + D["SocketWall"], Floor), (Inner + D["SocketWall"], Top), (Outer, Top), (Outer, Floor), (BodySide, Floor - Overhang), (BodySide, Floor)]
    Bolts = [FixedMap(Centre)[0] for Centre in BoltCentres(Profile)]
    return BuildSocket(Outline, (Back, Inner), Floor, Top, 0.0, Bolts, -1)


def BuildMovingSocket(Profile, NutSide):
    D = Design
    Floor, Top = D["MovingCutZ"], D["MovingRootZ"]
    Inner = D["MovingRootX"] - D["SocketClearance"]
    Back = D["MovingRootX"] + D["RootDepth"] + D["SocketClearance"]
    Outer = Back + D["SocketWall"]
    Bar = 27.9   # just inside the outer side of the stock crossbar at this height
    # Past the crossbar the pocket floor is carried on a shallow wedge; it stays outside the body flange's reach.
    Outline = [(Inner - D["SocketWall"], Floor), (Inner - D["SocketWall"], Top), (Outer, Top), (Outer, Floor - 3.0), (Bar, Floor - 6.0), (Bar, Floor)]
    Bolts = [MovingMap(Centre)[0] for Centre in BoltCentres(Profile)]
    return BuildSocket(Outline, (Inner, Back), Floor, Top, JawYCentre, Bolts, NutSide)


def TessellateClosed(Shape, File):
    """Large.Tessellate, then close any small face Open Cascade failed to mesh, and check against the B-rep volume."""
    Mesh = Large.Tessellate(Shape, File)
    if not Mesh.is_watertight:
        # Each open edge (A, B) of a face needs a new face running (B, A): walk those into loops and fan them shut.
        Used = {tuple(Edge) for Edge in Mesh.edges}
        Next = {B: A for A, B in Used if (B, A) not in Used}
        Added = []
        while Next:
            Start, Loop = next(iter(Next)), []
            Point = Start
            while Point in Next:
                Loop.append(Point)
                Point = Next.pop(Point)
            Added.extend([Loop[0], P, Q] for P, Q in zip(Loop[1:], Loop[2:]))
        Mesh = Trimesh.Trimesh(Mesh.vertices, Np.vstack([Mesh.faces, Added]), process=False)
        Mesh.export(File)
    assert Mesh.is_watertight, File
    assert abs(Mesh.volume / Volume(Shape) - 1) < 0.01, f"{File}: mesh {Mesh.volume:.1f} against B-rep {Volume(Shape):.1f} mm3"
    return Mesh


def TipGap(Fixed, Moving, AngleDeg):
    """Clear distance between the two noses with the jaw at AngleDeg."""
    Other = MovingMap(Moving["NoseCentre"], AngleDeg)[0]
    return float(Np.linalg.norm(Other - Fixed["NoseCentre"]) - 2 * Design["NoseRadius"])


def OpeningAngle(Fixed, Moving, Target):
    Low, High = ClosingDeg, 110.0
    for _ in range(40):
        Middle = (Low + High) / 2
        if TipGap(Fixed, Moving, Middle) < Target:
            Low = Middle
        else:
            High = Middle
    return Low


def FrameStudy(Fixed):
    """Press cylinders into the fixed finger at the data sheet moduli. Grip forces are per finger."""
    Study = {}
    Cases = {"Diameter10Tip": (10.0, None), "Diameter50": (50.0, 0.55), "Diameter100": (100.0, 0.85)}
    Traces = {}
    for Name, Modulus in Moduli.items():
        Frame = FrameModel.BuildFrame(Fixed, Design, Modulus)
        Study[f"{Name}{Modulus:.0f}MPa"] = {}
        for Case, (Dia, Fraction) in Cases.items():
            if Fraction is None:   # on the fingertip pad
                Touch, Inward = (Fixed["PadBottom"] + Fixed["PadTop"]) / 2, Np.array([1.0, 0.0])
            else:
                Touch = Fixed["Contact"].At(Fraction)
                Inward = Normal(Fixed["Contact"].LeanStart + Fixed["Contact"].Curl * Fraction)
            Results = FrameModel.Press(Frame, Touch + Inward * (Dia / 2 + 0.05), Dia / 2, -Inward, 26.0, Steps=40, Penalty=2.0 * Modulus, MaxForce=31.0)
            Row = {}
            for Force in (5, 10, 20, 30):
                Reached = next((R for R in Results if R["Force"] >= Force), None)
                Row[f"{Force}N"] = FrameModel.Summary(Frame, Reached, Fixed) if Reached else None
            Study[f"{Name}{Modulus:.0f}MPa"][Case] = Row
            Traces[(Name, Case)] = (Frame, Results, Dia)
    return Study, Traces


def PlotFrame(Traces, Fixed, File):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as Plot
    Cases = [("Diameter50", 20), ("Diameter100", 20), ("Diameter10Tip", 10)]
    Figure, Axes = Plot.subplots(1, 3, figsize=(15, 7))
    Outline = Sample(Fixed["Outline"])
    for Ax, (Case, Force) in zip(Axes, Cases):
        Frame, Results, Dia = Traces[("Nominal", Case)]
        Reached = next((R for R in Results if R["Force"] >= Force), Results[-1])
        Ax.plot(*Np.vstack([Outline, Outline[:1]]).T, color="0.75", lw=1)
        Now = FrameModel.Deformed(Frame, Reached["Displacement"])
        for Element in Frame["Elements"]:
            Ax.plot(*Now[[Element["A"], Element["B"]]].T, color="tab:orange", lw=max(0.8, Element["Thick"]))
        Ax.add_patch(Plot.Circle(Reached["Centre"], Dia / 2, color="tab:green", alpha=0.35))
        Ax.set_aspect("equal")
        Ax.set_xlim(-60, 60 + Dia * 0.7)
        Ax.set_ylim(35, 140)
        Ax.grid(True, alpha=0.3)
        Ax.set_title(f"{Dia:.0f} mm object, {Reached['Force']:.0f} N, E = 20 MPa\nunloaded outline in grey")
    Figure.tight_layout()
    Figure.savefig(File, dpi=90)
    Plot.close(Figure)


if __name__ == "__main__":
    Output.mkdir(parents=True, exist_ok=True)
    Manifest = Json.loads((Large.SourceRoot / "SourceManifest.json").read_text())
    Sources = []
    for Relative in (Large.StockBodyStep, Large.StockJawStep, Large.StockBodyStl, Large.StockJawStl, Large.UrdfFile, Large.ServoStl):
        Entry = next(Item for Item in Manifest["Files"] if Item["Path"] == Relative)
        assert Sha256(Large.SourceRoot / Relative) == Entry["Sha256"], f"Original file differs from recorded source: {Relative}"
        Sources.append({"File": Relative, "Source": Entry["SourceUrl"], "Sha256": Entry["Sha256"]})

    StockBody = LoadStep(Large.SourceRoot / Large.StockBodyStep)
    StockJaw = LoadStep(Large.SourceRoot / Large.StockJawStep)
    StockClosing = Large.Bisect(StockBody, StockJaw, -8.0, -16.0)
    StockOpenStop = Large.Bisect(StockBody, StockJaw, 108.0, 120.0)
    assert abs(StockClosing - ClosingDeg) < 0.01, StockClosing
    PlateTop = Large.BodyPlateTop(StockBody)
    Large.PalmZ = PlateTop
    print(f"Stock closes at {StockClosing:.3f} deg, open stop {StockOpenStop:.3f} deg, plate top {PlateTop}", flush=True)

    Fixed, Moving = FixedProfile(), MovingProfile()
    # The horn-side plate (jaw frame z = -24) is on the bed, so jaw frame +z is up: nuts drop in from there.
    NutSide = 1 if JawToBody(0)[1, 2] > 0 else -1

    # Rigid parts: stock below the cut, socket above.
    BodyKept = StockBody.cut(Box(-100, 100, -100, 100, PlateTop, 300))
    Body = BodyKept.fuse(BuildFixedSocket(Fixed, PlateTop))
    ToJaw = Np.linalg.inv(JawToBody(0))
    JawKept = StockJaw.cut(Transform(Box(-200, 200, -200, 200, Design["MovingCutZ"], 400), ToJaw))
    Jaw = JawKept.fuse(Transform(BuildMovingSocket(Moving, NutSide), ToJaw))
    for Name, Shape in (("SoftGripperFixedJawBody", Body), ("SoftGripperMovingJaw", Jaw)):
        assert Solids(Shape) == 1 and BRepCheck_Analyzer(Shape.wrapped).IsValid(), f"{Name} is not one valid solid"
        Cq.exporters.export(Cq.Workplane().add(Shape), str(Output / f"{Name}.step"))
    Body, Jaw = LoadStep(Output / "SoftGripperFixedJawBody.step"), LoadStep(Output / "SoftGripperMovingJaw.step")
    BodyMesh = TessellateClosed(Body, Output / "SoftGripperFixedJawBody.stl")
    JawMesh = TessellateClosed(Jaw, Output / "SoftGripperMovingJaw.stl")
    print("Rigid parts done", flush=True)

    # Fingers: in place in the body frame for the checks, exported lying flat for printing.
    Half = Design["FingerWidth"] / 2
    FixedFinger = BuildFinger(Fixed, FixedMap, -Half)
    MovingFinger = BuildFinger(Moving, MovingMap, JawYCentre - Half)
    FixedEnvelope = BuildFinger(Fixed, FixedMap, -Half, Hollow=False)
    MovingEnvelope = BuildFinger(Moving, MovingMap, JawYCentre - Half, Hollow=False)
    FingerMeshes = {}
    FingerPlacement = {}
    for Name, Solid in (("SoftFingerFixed", FixedFinger), ("SoftFingerMoving", MovingFinger)):
        assert Solids(Solid) == 1 and BRepCheck_Analyzer(Solid.wrapped).IsValid(), f"{Name} is not one valid solid"
        # Lay it on its side for printing: the profile on the bed, walls straight up, no supports.
        Turn = Trimesh.transformations.rotation_matrix(Math.pi / 2, [1, 0, 0])   # body y becomes print z
        Lying = Transform(Solid, Turn)
        Corner = Lying.BoundingBox()
        Shift = Trimesh.transformations.translation_matrix([-Corner.xmin, -Corner.ymin, -Corner.zmin])
        Lying = Transform(Lying, Shift)
        Cq.exporters.export(Cq.Workplane().add(Lying), str(Output / f"{Name}.step"))
        Mesh = TessellateClosed(LoadStep(Output / f"{Name}.step"), Output / f"{Name}.stl")
        FingerMeshes[Name] = Mesh
        FingerPlacement[Name] = Np.linalg.inv(Shift @ Turn).tolist()   # print frame to body frame (moving finger: jaw at 0 deg)
    print("Fingers done", flush=True)

    # Mounting regions: every upstream face wholly below the sockets reappears unchanged.
    Mounting = {"FixedJawBody": MountingFaces(Body, StockBody, PlateTop),
                "MovingJaw": MountingFaces(Transform(Jaw, JawToBody(0)), Transform(StockJaw, JawToBody(0)), MovingCheckZ)}
    for Name, Record in Mounting.items():
        print(Name, {K: V for K, V in Record.items() if K != "Missing"}, "missing", Record["Missing"][:8], flush=True)
        assert not Record["Missing"], f"{Name} mounting region changed: {Record['Missing'][:5]}"

    # Fit: the root in the socket, and the sweep about the real servo axis.
    FitFixed = CommonVolume(Body, FixedFinger)
    FitMoving = CommonVolume(Jaw, Transform(MovingFinger, ToJaw))
    print(f"Finger inside socket overlap: fixed {FitFixed:.3f}, moving {FitMoving:.3f} mm3", flush=True)
    assert FitFixed < 1e-3 and FitMoving < 1e-3

    ServoMesh = Trimesh.load(Large.SourceRoot / Large.ServoStl, force="mesh")
    ServoMesh.apply_scale(1000)
    ServoMesh.apply_transform(Large.Frames["ServoInBody"])
    S0, S1 = ServoMesh.bounds
    ServoBox = Box(S0[0], S1[0], S0[1], S1[1], S0[2], S1[2])
    JawEnvelope = Transform(MovingEnvelope, ToJaw)
    OpenStop = Large.Bisect(Body, Jaw, 90.0, 125.0)
    NewClosing = Large.Bisect(FixedEnvelope, JawEnvelope, ClosingDeg + 2.0, ClosingDeg - 2.0)
    print(f"Noses touch at {NewClosing:.3f} deg, jaw open stop {OpenStop:.3f} deg", flush=True)
    Sweep = []
    Angles = sorted(set(Np.round(Np.concatenate([[ClosingDeg + 0.25], Np.arange(Math.ceil(ClosingDeg + 1), OpenStop, 4.0)]), 2)))
    for AngleDeg in Angles:
        Placement = JawToBody(AngleDeg)
        Moved = Transform(Jaw, Placement)
        FingerMoved = Transform(JawEnvelope, Placement)
        Sweep.append({"AngleDeg": float(AngleDeg), "JawToBodyMm": round(Distance(Body, Moved), 3), "FingerToFingerMm": round(Distance(FixedEnvelope, FingerMoved), 3),
                      "MovingFingerToBodyMm": round(Distance(Body, FingerMoved), 3), "MovingFingerToServoEnvelopeMm": round(Distance(ServoBox, FingerMoved), 3),
                      "JawToFixedFingerMm": round(Distance(FixedEnvelope, Moved), 3)})
    print(Json.dumps(Sweep[:3]), "...", Json.dumps(Sweep[-2:]), flush=True)
    Collisions = [R["AngleDeg"] for R in Sweep if min(R["JawToBodyMm"], R["FingerToFingerMm"], R["MovingFingerToBodyMm"], R["JawToFixedFingerMm"]) < 1e-6]
    assert not Collisions, f"Contact in travel at {Collisions}"

    # Opening: fingertip gap, and the largest objects, against the small adult hand.
    HandAngle = OpeningAngle(Fixed, Moving, TargetOpeningMm)
    OpeningTable = [{"JawAngleDeg": round(float(A), 1), "TipGapMm": round(TipGap(Fixed, Moving, A), 1)} for A in list(Np.arange(ClosingDeg, 100.0, 10.0)) + [HandAngle]]
    PadsWithin20Deg = TipGap(Fixed, Moving, ClosingDeg + 20.0)
    print(f"110 mm between tips at jaw {HandAngle:.1f} deg; the pads stay within 20 deg of parallel up to a {PadsWithin20Deg:.1f} mm gap", flush=True)

    # Envelope sections, so a small cylinder cannot appear to sit inside a cell.
    Cq.exporters.export(Cq.Workplane().add(FixedEnvelope), str(Output / "_EnvelopeBody.stl"), tolerance=0.02, angularTolerance=0.1)
    Cq.exporters.export(Cq.Workplane().add(MovingEnvelope), str(Output / "_EnvelopeJaw.stl"), tolerance=0.02, angularTolerance=0.1)
    PlacedJaw = JawMesh.copy()
    PlacedJaw.apply_transform(JawToBody(0))
    EnvelopeBody = Trimesh.util.concatenate([BodyMesh, Trimesh.load(Output / "_EnvelopeBody.stl", force="mesh")])
    EnvelopeJaw = Trimesh.util.concatenate([PlacedJaw, Trimesh.load(Output / "_EnvelopeJaw.stl", force="mesh")])
    (Output / "_EnvelopeBody.stl").unlink()
    (Output / "_EnvelopeJaw.stl").unlink()
    Sections = (SectionPoints(EnvelopeBody), SectionPoints(EnvelopeJaw))
    Grasps = {"Strict": {}, "StrictWithinHandOpening": {}}
    for D in (10, 20, 40, 66):
        Grasps["Strict"][f"Cylinder{D}mm"] = Large.Grasp(*Sections, D, ClosingDeg)
    Grasps["Strict"].update(Large.LargestGrasps(*Sections, ClosingDeg))
    Grasps["StrictWithinHandOpening"] = Large.LargestGrasps(*Sections, ClosingDeg, HandAngle)
    print("Strict", Json.dumps(Grasps["Strict"]), flush=True)
    print("WithinHandOpening", Json.dumps(Grasps["StrictWithinHandOpening"]), flush=True)

    # Wall sizing check.
    Study, Traces = FrameStudy(Fixed)
    PlotFrame(Traces, Fixed, Output / "SoftFingerUnderLoad.png")
    print(Json.dumps(Study), flush=True)

    def Extent(Shape):
        Bounds = Shape.BoundingBox()
        return [round(V, 2) for V in (Bounds.xmin, Bounds.xmax, Bounds.ymin, Bounds.ymax, Bounds.zmin, Bounds.zmax)]

    NoseReach = float(Np.linalg.norm(MovingMap(Moving["NoseCentre"], 0.0)[0] - Pivot))
    Masses = {}
    for Name, Shape, Density in (("SoftGripperFixedJawBody", Body, Large.PlaDensity), ("SoftGripperMovingJaw", Jaw, Large.PlaDensity),
                                 ("SoftFingerFixed", FixedFinger, TpuDensity), ("SoftFingerMoving", MovingFinger, TpuDensity)):
        Masses[Name] = {"VolumeCm3": round(Volume(Shape) / 1000, 2), "SolidMassG": round(Volume(Shape) * Density / 1000, 1)}
    Files = [f"{Name}{Suffix}" for Name in ("SoftGripperFixedJawBody", "SoftGripperMovingJaw", "SoftFingerFixed", "SoftFingerMoving") for Suffix in (".step", ".stl")]
    Report = {
        "Part": "SO-101 follower soft gripper: TPU 90A Fin Ray fingers on PLA sockets",
        "SourceCommit": Manifest["Commit"], "Sources": Sources,
        "Files": {Name: Sha256(Output / Name) for Name in Files},
        "Frames": ("SoftGripperFixedJawBody and SoftGripperMovingJaw keep the upstream part frames. SoftFinger files lie flat for printing; "
                   "FingerPlacement maps them to the body frame (moving finger: jaw at 0 deg)."),
        "Design": {K: (list(V) if isinstance(V, tuple) else V) for K, V in Design.items()},
        "FingerPlacement": FingerPlacement,
        "Target": {"TipGapMm": TargetOpeningMm,
                   "Basis": "5th percentile female maximum functional hand spread: 109 mm (50th percentile female: 127). Bodyspace table via a secondary source.",
                   "GripDiameterMm": {"5thFemale": 43, "50thFemale": 48, "Note": "cylinder held with the thumb touching the middle finger, not the widest object a hand can pick up"}},
        "Opening": {"HandOpeningJawAngleDeg": round(HandAngle, 2), "HandOpeningTipGapMm": round(TipGap(Fixed, Moving, HandAngle), 2),
                    "Table": OpeningTable, "GapWithPadsWithin20DegOfParallelMm": round(PadsWithin20Deg, 1),
                    "NoseReachFromAxisMm": round(NoseReach, 1),
                    "ContactWall": {Label: {"LeanStartDeg": round(Math.degrees(P["Contact"].LeanStart), 1), "LeanEndDeg": round(Math.degrees(P["Contact"].LeanEnd), 1), "RadiusMm": round(P["Contact"].Radius, 0), "Cells": len(P["Cells"])}
                                    for Label, P in (("Fixed", Fixed), ("Moving", Moving))}},
        "Dimensions": {"PalmZ": PlateTop, "FingertipZ": round(FixedFinger.BoundingBox().zmax, 2), "StockFingertipZ": round(StockBody.BoundingBox().zmax, 2),
                       "FreeFingerLengthFixedMm": round(Fixed["Contact"].Length, 1), "FreeFingerLengthMovingMm": round(Moving["Contact"].Length, 1),
                       "FixedJawBodyExtentsMm": Extent(Body), "MovingJawExtentsMm": Extent(Jaw), "StockBodyExtentsMm": Extent(StockBody),
                       "PrintedFingerExtentsMm": {K: [round(float(V), 2) for V in M.extents] for K, M in FingerMeshes.items()}},
        "Travel": {"StockClosingContactDeg": round(StockClosing, 3), "NoseContactDeg": round(NewClosing, 3), "StockOpenStopDeg": round(StockOpenStop, 3), "NewOpenStopDeg": round(OpenStop, 3),
                   "CalibratedRange": Large.CalibratedRange(), "UrdfLimitsDeg": [round(V, 2) for V in Large.Frames["UrdfLimitsDeg"]]},
        "Sweep": {"Method": "B-rep distance, finger envelopes, jaw rotated about the URDF gripper axis", "Steps": len(Angles), "Collisions": Collisions,
                  "MinMovingFingerToBodyMm": min(R["MovingFingerToBodyMm"] for R in Sweep), "MinMovingFingerToServoEnvelopeMm": min(R["MovingFingerToServoEnvelopeMm"] for R in Sweep),
                  "MinJawToBodyUpTo100DegMm": min(R["JawToBodyMm"] for R in Sweep if R["AngleDeg"] <= 100), "Samples": Sweep},
        "Grasps": {"Method": "Same 2D check as the large gripper, rigid outlines, so it ignores the wrap the soft fingers add. Caged: contacts leave no gap of 180 deg or more. Pinch: normals within 20 deg of opposed.",
                   "StockForComparison": {"LargestCagedMm": None, "LargestHeldMm": 68}, "LargeGripperForComparison": {"LargestCagedMm": 108, "LargestHeldMm": 140}, **Grasps},
        "FrameAnalysis": {"Method": "Co-rotational beams (SoftFingerFrame.py), frictionless rigid cylinder, one finger, linear elastic, no self-contact. Sizes walls; not a measurement.",
                          "Results": Study},
        "GripForce": {"AssumedStallTorqueNm": round(Large.TorqueNm, 3), "NoseLeverMm": round(NoseReach, 1), "NoseForceAtStallN": round(Large.TorqueNm * 1000 / NoseReach, 1)},
        "Masses": Masses,
        "MountingRegionsIdenticalToUpstream": Mounting,
        "Print": {
            "Fingers": {"Material": "TPU 90A", "Orientation": "as exported: profile on the bed, walls straight up, no supports",
                        "Walls": "4 perimeters so every wall prints solid; gyroid 15 % only appears in the root and nose"},
            "Rigid": {"Material": "PLA, the PLA Gyroid 15 % preset", "FixedJawBody": {"Orientation": "as exported, base on the bed", "OverhangMm2": OverhangArea(BodyMesh)},
                      "MovingJaw": {"Orientation": "as exported, horn-side plate on the bed; supports under the socket as for stock", "OverhangMm2": OverhangArea(JawMesh)}},
            "Hardware": "4 x M3 x 35 socket head screws, 4 x M3 nuts",
        },
    }
    (Output / "Verification.json").write_text(Json.dumps(Report, indent=2, default=float) + "\n")
    Shutil.copy2(Large.SourceRoot / "Original/LICENSE", Output / "License.txt")

    Poses = {"Closed": ClosingDeg, "Hand": round(HandAngle, 2), "FingerPlacement": FingerPlacement, "Grasps": {}}
    for Name in ("Cylinder10mm", "Cylinder40mm", "LargestCagedCylinder", "LargestHeldCylinder"):
        Grasp = Grasps["Strict"].get(Name)
        if Grasp:
            Poses["Grasps"][str(Grasp["DiameterMm"])] = {"Angle": Grasp["JawAngleDeg"], "CentreXZ": Grasp["CentreXZ"]}
    Poses["JawToBody"] = {str(A): JawToBody(A).tolist() for A in [ClosingDeg, round(HandAngle, 2)] + [G["Angle"] for G in Poses["Grasps"].values()]}
    Poses["JawToBody0Inverse"] = ToJaw.tolist()
    Poses["ServoInBodyMetres"] = (Large.Frames["ServoInBody"] @ Np.diag([1000.0, 1000.0, 1000.0, 1.0])).tolist()
    (Output / "RenderPoses.json").write_text(Json.dumps(Poses, indent=2))
    if Large.BlenderExe.exists() and "--no-render" not in Sys.argv:
        Subprocess.run([str(Large.BlenderExe), "-b", "--python", str(Path(__file__).with_name("RenderSoftGripper.py"))], check=True, stdout=Subprocess.DEVNULL)
    print(Json.dumps({K: Report[K] for K in ("Opening", "Dimensions", "Travel", "GripForce", "Masses")}), flush=True)
    Sys.stdout.flush()
    Os._exit(0)
