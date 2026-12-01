"""The 2D outline of a soft Fin Ray finger, shared by the CAD build and the frame analysis.

A finger is a contact wall and a back wall, both arcs curling toward the object, joined by thin ribs and meeting in a
solid fingertip with a flat pad. Everything here is in a local (p, q) plane: +p points at the other finger, +q runs from root to
tip. Edges are ("Line", A, B) or ("Arc", A, Mid, B), so a rigid move of the points gives the exact curve anywhere else.
"""
import math as Math

import numpy as Np


def Unit(Vector):
    return Np.asarray(Vector, float) / Np.linalg.norm(Vector)


def Normal(Lean):
    """Unit normal of a wall, pointing at the object, where the wall leans Lean radians toward it."""
    return Np.array([Math.cos(Lean), -Math.sin(Lean)])


def Tangent(Lean):
    return Np.array([Math.sin(Lean), Math.cos(Lean)])


def LineCircle(Point, Direction, Centre, Radius, Near):
    """The intersection of a line and a circle closest to Near."""
    Delta = Point - Centre
    B = float(Delta @ Direction)
    Root = Math.sqrt(B * B - (float(Delta @ Delta) - Radius * Radius))
    return min((Point + Direction * (-B + Sign * Root) for Sign in (1, -1)), key=lambda Item: Np.linalg.norm(Item - Near))


def LineLine(PointA, DirA, PointB, DirB):
    Delta = PointB - PointA
    Scale = (Delta[0] * DirB[1] - Delta[1] * DirB[0]) / (DirA[0] * DirB[1] - DirA[1] * DirB[0])
    return PointA + DirA * Scale


class WallArc:
    """An arc from Start, curling by Curl radians toward the object, ending tangent to the nose circle.

    Side is +1 for the contact wall (it meets the nose on the object side) and -1 for the back wall."""

    def __init__(Self, Start, NoseCentre, NoseRadius, Curl, Side):
        Self.Start, Self.Curl = Start, Curl
        End = NoseCentre + Side * NoseRadius * Normal(0.0)
        for _ in range(60):   # the end depends on the lean, which depends on the end: settle it by iterating
            Chord = End - Start
            Lean = Math.atan2(Chord[0], Chord[1])
            End = NoseCentre + Side * NoseRadius * Normal(Lean + Curl / 2)
        Self.End = End
        Self.LeanStart, Self.LeanEnd = Lean - Curl / 2, Lean + Curl / 2
        Self.Radius = float(Np.linalg.norm(End - Start)) / (2 * Math.sin(Curl / 2))
        Self.Centre = Start + Self.Radius * Normal(Self.LeanStart)
        Self.Length = Self.Radius * Curl

    def At(Self, Fraction, Toward=0.0):
        """Point along the wall. Positive Toward moves toward the arc's centre, which is on the object side."""
        return Self.Centre - (Self.Radius - Toward) * Normal(Self.LeanStart + Self.Curl * Fraction)

    def FractionOf(Self, Point):
        Delta = Self.Centre - Point
        Lean = Math.atan2(-Delta[1], Delta[0])
        return (Lean - Self.LeanStart) / Self.Curl


def BuildProfile(Root, RootUp, RootBack, NoseCentre, Spec):
    """Everything about one finger, from where it leaves the socket and where its nose sits.

    Root: contact-side corner where the finger leaves the socket. RootUp, RootBack: socket axis and the
    direction across it toward the back wall. Spec holds the wall, rib and root dimensions."""
    Root, RootUp, RootBack, NoseCentre = (Np.asarray(Item, float) for Item in (Root, RootUp, RootBack, NoseCentre))
    NoseRadius, KnuckleRadius = Spec["NoseRadius"], Spec["KnuckleRadius"]
    # The fingertip: a flat pad, square to the p axis, so the two pads close parallel. The contact wall curls in to its lower end.
    PadTop = NoseCentre + [NoseRadius, 0.0]
    PadBottom = PadTop - [0.0, Spec["PadLength"]]
    Knuckle = PadBottom - [KnuckleRadius, 0.0]
    Contact = WallArc(Root, Knuckle, KnuckleRadius, Math.radians(Spec["CurlDeg"]), 1)
    KnuckleMid = Knuckle + KnuckleRadius * Unit(Unit(Contact.End - Knuckle) + Unit(PadBottom - Knuckle))
    BackRoot = Root + RootBack * Spec["RootDepth"]
    Back = WallArc(BackRoot, NoseCentre, NoseRadius, Math.radians(Spec["BackCurlDeg"]), -1)
    NoseMid = NoseCentre + NoseRadius * Unit(Unit(PadTop - NoseCentre) + Unit(Back.End - NoseCentre))
    RootLength, Chamfer = Spec["RootLength"], Spec["RootChamfer"]
    Foot = Root - RootUp * RootLength
    BackFoot = BackRoot - RootUp * RootLength
    Outline = [("Arc", Root, Contact.At(0.5), Contact.End), ("Arc", Contact.End, KnuckleMid, PadBottom), ("Line", PadBottom, PadTop),
               ("Arc", PadTop, NoseMid, Back.End), ("Arc", Back.End, Back.At(0.5), BackRoot),
               ("Line", BackRoot, BackFoot + RootUp * Chamfer), ("Line", BackFoot + RootUp * Chamfer, BackFoot - RootBack * Chamfer),
               ("Line", BackFoot - RootBack * Chamfer, Foot + RootBack * Chamfer), ("Line", Foot + RootBack * Chamfer, Foot + RootUp * Chamfer),
               ("Line", Foot + RootUp * Chamfer, Root)]

    ContactWall, BackWall, Rib = Spec["ContactWall"], Spec["BackWall"], Spec["Rib"]
    ContactInner = Contact.Radius + ContactWall   # the walls' faces inside the finger, as circles about each arc's centre
    BackInner = Back.Radius - BackWall

    def RibLine(Fraction):
        """A rib's centreline: a point on the contact wall's centreline and the direction across to the back wall."""
        Lean = Contact.LeanStart + Contact.Curl * Fraction
        Tilt = Math.radians(Spec["RibTiltDeg"])
        Direction = Unit(-Normal(Lean) * Math.cos(Tilt) - Tangent(Lean) * Math.sin(Tilt))   # positive tilt: back end nearer the root
        return Contact.At(Fraction, -ContactWall / 2), Direction

    def InnerWidth(Fraction):
        Point, Direction = RibLine(Fraction)
        Hit = LineCircle(Point, Direction, Back.Centre, BackInner, Point + Direction * Spec["RootDepth"] / 2)
        return float((Hit - Contact.At(Fraction, -ContactWall)) @ Direction)

    Fractions, Along = [], Spec["FirstCell"]
    while True:
        Fraction = (Along + Rib / 2) / Contact.Length
        if Fraction >= 1 or InnerWidth(Fraction) < Spec["MinCellWidth"]:
            break
        Fractions.append(Fraction)
        Along += Spec["RibPitch"]
    if len(Fractions) < 2:
        raise ValueError("no room for ribs")

    def Side(Point, Direction, Offset):
        Sideways = Np.array([Direction[1], -Direction[0]])
        if Sideways @ RootUp < 0:   # toward the tip
            Sideways = -Sideways
        return Point + Sideways * Offset, Direction

    # The cells between ribs. The first starts above the socket lip so no corner sits on the socket's edge.
    Bottoms = [(Root + RootUp * Spec["RootLip"], RootBack)] + [Side(*RibLine(F), Rib / 2) for F in Fractions]
    Tops = [Side(*RibLine(F), -Rib / 2) for F in Fractions]
    Cells = []
    for Index, ((Bottom, BottomDir), (Top, TopDir)) in enumerate(zip(Bottoms, Tops)):
        A = LineCircle(Bottom, BottomDir, Contact.Centre, ContactInner, Bottom)
        D = LineCircle(Top, TopDir, Contact.Centre, ContactInner, Top)
        B = LineCircle(Bottom, BottomDir, Back.Centre, BackInner, Bottom + BottomDir * Spec["RootDepth"] / 2)
        C = LineCircle(Top, TopDir, Back.Centre, BackInner, Top + TopDir * Spec["RootDepth"] / 2)
        ContactMid = Contact.Centre + ContactInner * Unit(Unit(A - Contact.Centre) + Unit(D - Contact.Centre))
        if Index == 0 and (C - Bottom) @ RootUp < 0.5:   # a tilted first rib reaches the root before the back wall: a triangle
            Corner = LineLine(Bottom, BottomDir, Top, TopDir)
            Cells.append([("Line", A, Corner), ("Line", Corner, D), ("Arc", D, ContactMid, A)])
        else:
            BackMid = Back.Centre + BackInner * Unit(Unit(B - Back.Centre) + Unit(C - Back.Centre))
            Cells.append([("Line", A, B), ("Arc", B, BackMid, C), ("Line", C, D), ("Arc", D, ContactMid, A)])

    return {"Outline": Outline, "Cells": Cells, "Contact": Contact, "Back": Back, "BackRoot": BackRoot, "RibFractions": Fractions, "RibLine": RibLine,
            "Root": Root, "RootUp": RootUp, "RootBack": RootBack, "NoseCentre": NoseCentre, "PadBottom": PadBottom, "PadTop": PadTop}


def Sample(Edges, Spacing=1.0):
    """Points along edges in order, for plots."""
    Points = []
    for Edge in Edges:
        if Edge[0] == "Line":
            Count = max(1, int(Np.linalg.norm(Edge[2] - Edge[1]) / Spacing))
            Points.extend(Edge[1] + (Edge[2] - Edge[1]) * T for T in Np.linspace(0, 1, Count, endpoint=False))
        else:
            Points.extend(ArcPoints(Edge[1], Edge[2], Edge[3], Spacing)[:-1])
    return Np.array(Points)


def ArcPoints(A, Mid, B, Spacing=1.0):
    """Points along the circular arc through three points."""
    Ax, Ay = A
    Bx, By = Mid
    Cx, Cy = B
    Det = 2 * (Ax * (By - Cy) + Bx * (Cy - Ay) + Cx * (Ay - By))
    Ux = ((Ax**2 + Ay**2) * (By - Cy) + (Bx**2 + By**2) * (Cy - Ay) + (Cx**2 + Cy**2) * (Ay - By)) / Det
    Uy = ((Ax**2 + Ay**2) * (Cx - Bx) + (Bx**2 + By**2) * (Ax - Cx) + (Cx**2 + Cy**2) * (Bx - Ax)) / Det
    Centre = Np.array([Ux, Uy])
    Radius = float(Np.linalg.norm(A - Centre))

    def Wrap(Angle):
        return (Angle + Math.pi) % (2 * Math.pi) - Math.pi

    Start = Math.atan2(*(A - Centre)[::-1])
    ToMid = Wrap(Math.atan2(*(Mid - Centre)[::-1]) - Start)
    Sweep = Wrap(Math.atan2(*(B - Centre)[::-1]) - Start)
    if ToMid * Sweep < 0 or abs(ToMid) > abs(Sweep):   # take the way round that passes the middle point
        Sweep -= Math.copysign(2 * Math.pi, Sweep)
    Count = max(2, int(abs(Sweep) * Radius / Spacing) + 1)
    return [Centre + Radius * Np.array([Math.cos(Start + Sweep * T), Math.sin(Start + Sweep * T)]) for T in Np.linspace(0, 1, Count)]
