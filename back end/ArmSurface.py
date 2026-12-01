"""The other arm's CAD, exact, for the check between two arms (Aaran, 2026-11-18 22:00: "It doesn't seem to contact it in
the CAD preview ... why would this be tweaking out?").

Each arm's routes are checked against the other arm as they are against the basket and the robot's body: a link box of
the moving arm (CollisionModel.json ArmBoxes, the held object's box too) against the other arm's CAD triangles, the very
meshes the 3D view draws (ArmSurface.npz, built from SO101Parts.glb by Cad/PrepareArmSurface.py), posed where the other
arm stands, with no padding: a move is refused only where a box meets those triangles (or lies inside one of its solid
parts). Before this the other arm was its own link boxes grown by 24 steps on every joint (BasketCollision.OtherArmBoxes),
which on 2026-11-18 refused moves whose meshes stayed 1.8 cm or more apart (.claude/PeerArmRefusals-2026-11-18.md). Those
padded boxes now only find a near miss: a warning, and the coast of the other arm (PeerCoast.py).

Speed: each part's triangles are sorted into small cells (at most about 1 cm); a box is tested against every cell box of
a part at once (NumPy), then against the triangles of the cells it meets only (BasketSurface.Surface.TriangleContact,
the basket's own triangle test). The answers for the very same numbers are kept (a route plan asks the same box again and
again). Pure geometry: no bridge, no hardware.
"""
from __future__ import annotations

import hashlib
import threading
from pathlib import Path

import numpy as Np

import BasketSurface
import CadKinematics as Cad

Root = Path(__file__).resolve().parent
AssetPath = Root / "ArmSurface.npz"
Version = "arm-surface-v1"
# The CAD-exact check of the other arm, named in the bridge's state (two_arm.peer_check).
PeerCheckVersion = "peer-cad-exact-v1"
Epsilon = BasketSurface.Epsilon
MemoLimit = 20000
_Lock = threading.Lock()
_Parts: list["Part"] | None = None


class Part:
    """One CAD part of an arm (a visual of CadModel.json) in its link's frame: its triangles, cells and solid pieces."""

    def __init__(Self, Name: str, Link: str, Vertices, Faces, Components, Cells, Solids):
        Self.Name, Self.Link = Name, Link
        Self.Label = Link.replace("_", " ")
        Self.Triangles = Np.asarray(Vertices, dtype=float)[Np.asarray(Faces)]
        Low, High = Self.Triangles.min(axis=1), Self.Triangles.max(axis=1)
        Starts = Np.asarray(Cells[:-1])
        Self.CellStarts = Np.asarray(Cells)
        Self.CellLow = Np.minimum.reduceat(Low, Starts, axis=0)
        Self.CellHigh = Np.maximum.reduceat(High, Starts, axis=0)
        Self.CellCenter = (Self.CellLow + Self.CellHigh) / 2
        Self.CellHalf = (Self.CellHigh - Self.CellLow) / 2 + Epsilon
        Self.Bounds = Np.array([Low.min(axis=0), High.max(axis=0)])
        Self.Components = Np.asarray(Components)
        Self.Solids = Np.asarray(Solids, dtype=bool)
        # The containment ray (BasketSurface.RayDirection): what depends on it and the triangles alone, once.
        Self.Corner = Self.Triangles[:, 0]
        Self.First = Self.Triangles[:, 1] - Self.Corner
        Self.Second = Self.Triangles[:, 2] - Self.Corner
        Self.RayCross = Np.cross(BasketSurface.RayDirection, Self.Second)
        Determinant = Np.einsum("ij,ij->i", Self.First, Self.RayCross)
        Self.RayValid = Np.abs(Determinant) > 1e-12
        Self.RayInverse = Np.divide(1., Determinant, out=Np.zeros_like(Determinant), where=Self.RayValid)
        Self.Memo: dict[bytes, bool] = {}

    def Contains(Self, Point) -> bool:
        """Whether Point lies inside one of the part's solid pieces (an odd number of crossings along the fixed ray)."""
        Point = Np.asarray(Point, dtype=float)
        if Np.any(Point < Self.Bounds[0]) or Np.any(Point > Self.Bounds[1]) or not Self.Solids.any():
            return False
        # The ray's direction is positive on every axis: it only reaches cells reaching past Point on every axis.
        Cells = Np.flatnonzero(Np.all(Self.CellHigh + Epsilon >= Point, axis=1))
        if not len(Cells):
            return False
        Faces = Self.CellFaces(Cells)
        Delta = Point - Self.Corner[Faces]
        Inverse = Self.RayInverse[Faces]
        U = Np.einsum("ij,ij->i", Delta, Self.RayCross[Faces]) * Inverse
        Q = Np.cross(Delta, Self.First[Faces])
        V = Q @ BasketSurface.RayDirection * Inverse
        Distance = Np.einsum("ij,ij->i", Self.Second[Faces], Q) * Inverse
        Valid = Self.RayValid[Faces] & (U >= -1e-10) & (V >= -1e-10) & (U + V <= 1 + 1e-10) & (Distance > Epsilon)
        Components = Self.Components[Faces]
        for Component in Np.unique(Components[Valid]):
            if not Self.Solids[Component]:
                continue
            Hits = Np.sort(Distance[Valid & (Components == Component)])
            if (1 + int(Np.count_nonzero(Np.diff(Hits) > Epsilon))) % 2:
                return True
        return False

    def Overlaps(Self, Center, Rotation, Half, Padding=0.0) -> bool:
        """Whether a box (Center and Rotation in this part's link frame, Half sizes, grown by Padding) touches the
        part's triangles or lies inside one of its solid pieces. Kept for the very same numbers."""
        Center = Np.ascontiguousarray(Center, dtype=float)
        Rotation = Np.ascontiguousarray(Rotation, dtype=float)
        Half = Np.ascontiguousarray(Half, dtype=float)
        Key = Center.tobytes() + Rotation.tobytes() + Half.tobytes() + Np.float64(Padding).tobytes()
        Answer = Self.Memo.get(Key)
        if Answer is None:
            Answer = Self.Memo[Key] = Self.Check(Center, Rotation, Half, float(Padding))
            if len(Self.Memo) > MemoLimit:
                Self.Memo = {}
        return Answer

    def Check(Self, Center, Rotation, Half, Padding) -> bool:
        Expanded = Half + Padding + Epsilon
        # The box against every cell box at once: separated along an axis of either box means apart (exact for two
        # boxes on those six axes, and only a filter: the triangles decide).
        Delta = Self.CellCenter - Center
        Near = Np.all(Np.abs(Delta) <= Self.CellHalf + Np.abs(Rotation) @ Expanded, axis=1)
        if Near.any():
            Local = Delta[Near] @ Rotation
            Near[Near] = Np.all(Np.abs(Local) <= Expanded + Self.CellHalf[Near] @ Np.abs(Rotation), axis=1)
        Cells = Np.flatnonzero(Near)
        if len(Cells) and BasketSurface.Surface.TriangleContact(
                (Self.Triangles[Self.CellFaces(Cells)] - Center) @ Rotation, Expanded):
            return True
        return Self.Contains(Center)

    def CellFaces(Self, Cells):
        """The triangle indices of these cells (each cell's triangles are one run)."""
        Starts = Self.CellStarts[Cells]
        Counts = Self.CellStarts[Cells + 1] - Starts
        return Np.arange(int(Counts.sum())) + Np.repeat(Starts - (Np.cumsum(Counts) - Counts), Counts)


def Parts() -> list[Part]:
    """The arm's parts (ArmSurface.npz), loaded once per process on first use (a planning process with no other arm
    never loads them)."""
    global _Parts
    if _Parts is None:
        with _Lock:
            if _Parts is None:
                with Np.load(AssetPath) as Data:
                    if str(Data["version"]) != Version:
                        raise ValueError(f"{AssetPath.name} is {Data['version']}, not {Version}: rebuild it "
                                         "(python Cad/PrepareArmSurface.py)")
                    _Parts = [Part(str(Name), str(Link), Data[f"{Index}_vertices"], Data[f"{Index}_faces"],
                                   Data[f"{Index}_components"], Data[f"{Index}_cells"], Data[f"{Index}_solids"])
                              for Index, (Name, Link) in enumerate(zip(Data["names"], Data["links"]))]
    return _Parts


def SourceSha256() -> str:
    """The SO101Parts.glb the parts were built from (TestArmSurface: it must be the one the 3D view draws)."""
    with Np.load(AssetPath) as Data:
        return str(Data["source_sha256"])


def GlbSha256(Glb: Path) -> str:
    return hashlib.sha256(Glb.read_bytes()).hexdigest()


class PeerArm:
    """The other arm's CAD where it stands (its own geometry, zero pose and joint angles, mounted at OtherSide), in the
    model frame of the arm mounted at Side: both mounts face the cart's front, so the frames differ by the mounts' pan
    offset alone (Shift, cm). Overlaps answers which of its parts a box meets, or None."""

    def __init__(Self, Geometry, Angles, Shift, Label: str = "other arm"):
        Links, _ = Cad.Forward(Geometry, Angles)
        Shift = Np.asarray(Shift, dtype=float)
        Self.Label = Label
        Self.Placed = []
        for Each in Parts():
            Transform = Links[Each.Link]
            Rotation, Origin = Transform[:3, :3].copy(), Transform[:3, 3] + Shift
            # Its bound in this frame (the corners of its link-frame bound): the first, cheapest rejection.
            Corners = Np.array([[X, Y, Z] for X in Each.Bounds[:, 0] for Y in Each.Bounds[:, 1] for Z in Each.Bounds[:, 2]])
            World = Corners @ Rotation.T + Origin
            Self.Placed.append((Each, Rotation, Origin, World.min(axis=0), World.max(axis=0)))
        Self.Low = Np.min([Low for *_, Low, _ in Self.Placed], axis=0)
        Self.High = Np.max([High for *_, High in Self.Placed], axis=0)

    def Overlaps(Self, Center, Rotation, Half, Padding=0.0) -> str | None:
        """The label of the first part a box (model frame) meets, grown by Padding: "left arm (gripper link)"; or None."""
        Center = Np.asarray(Center, dtype=float)
        Rotation = Np.asarray(Rotation, dtype=float)
        Extent = Np.abs(Rotation) @ (Np.asarray(Half, dtype=float) + Padding)
        if Np.any(Center - Extent > Self.High) or Np.any(Center + Extent < Self.Low):
            return None
        for Each, Turn, Origin, Low, High in Self.Placed:
            if Np.any(Center - Extent > High) or Np.any(Center + Extent < Low):
                continue
            if Each.Overlaps(Turn.T @ (Center - Origin), Turn.T @ Rotation, Half, Padding):
                return f"{Self.Label} ({Each.Label})"
        return None
