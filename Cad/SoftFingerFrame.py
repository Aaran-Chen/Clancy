"""Large-displacement frame analysis of one Fin Ray finger pressed by a cylinder.

Co-rotational 2D beams (Crisfield), Newton iterations, a penalty contact on the contact wall. It answers the
questions the wall and rib sizes depend on: how far the finger gives under a grip force, how far it wraps around the
object, and the peak bending strain in the TPU. It is a linear-elastic model with no self-contact and no friction, and
the modulus is a data sheet range, not a measurement of a printed part, so it sizes the walls, nothing more.
"""
import math as Math

import numpy as Np

from SoftFingerProfile import LineCircle, Normal


def BuildFrame(Profile, Spec, Modulus, Poisson=0.45, Spacing=2.5):
    """Nodes, beams and clamps from a SoftFingerProfile.BuildProfile result, in its local plane."""
    Plate = Modulus / (1 - Poisson**2)   # the walls are wide plates in cylindrical bending
    Width = Spec["FingerWidth"]
    ContactThick, BackThick, RibThick = Spec["ContactWall"], Spec["BackWall"], Spec["Rib"]
    Contact, Back = Profile["Contact"], Profile["Back"]
    Nodes, Beams = [], []

    def Add(Point):
        Nodes.append(Np.asarray(Point, float))
        return len(Nodes) - 1

    def Chain(Points, Thick):
        Ids = [Add(Point) for Point in Points]
        Beams.extend((A, B, Thick) for A, B in zip(Ids, Ids[1:]))
        return Ids

    def Link(A, B, Thick, Count):
        Start, Stop = Nodes[A], Nodes[B]
        Ids = [A] + [Add(Start + (Stop - Start) * T) for T in Np.linspace(0, 1, Count + 1)[1:-1]] + [B]
        Beams.extend((P, Q, Thick) for P, Q in zip(Ids, Ids[1:]))

    def Stations(Stops, Length):
        """Fractions along a wall that include every stop, about Spacing apart."""
        Result = []
        for Start, Stop in zip(Stops, Stops[1:]):
            Result.extend(Np.linspace(Start, Stop, max(1, int(round((Stop - Start) * Length / Spacing))), endpoint=False))
        return Result + [1.0]

    # Past the last cell the finger is solid: tie its walls with short stubby links so it acts solid here too.
    Last = Profile["RibFractions"][-1]
    SolidPitch = 5.0
    SolidCount = int((1.0 - Last) * Contact.Length / SolidPitch)
    Solid = [Last + (1.0 - Last) * (Index + 1) / (SolidCount + 1) for Index in range(SolidCount)]
    Ties = [(F, RibThick) for F in Profile["RibFractions"]] + [(F, SolidPitch) for F in Solid]

    Fractions = Stations(sorted({0.0, 1.0, *Profile["RibFractions"], *Solid}), Contact.Length)
    ContactIds = Chain([Contact.At(F, -ContactThick / 2) for F in Fractions], ContactThick)
    Lookup = {round(float(F), 9): Id for F, Id in zip(Fractions, ContactIds)}

    BackRadius = Back.Radius - BackThick / 2
    Hits = []
    for Fraction, Thick in Ties:
        Point, Direction = Profile["RibLine"](Fraction)
        Hit = LineCircle(Point, Direction, Back.Centre, BackRadius, Point + Direction * Spec["RootDepth"] / 2)
        At = Back.FractionOf(Hit)
        if 0.005 < At < 0.99:
            Hits.append((At, Fraction, Thick))
    BackFractions = Stations(sorted({0.0, 1.0, *[Item[0] for Item in Hits]}), Back.Length)
    BackIds = Chain([Back.At(F, BackThick / 2) for F in BackFractions], BackThick)
    for At, Fraction, Thick in Hits:
        Other = BackIds[int(Np.argmin([abs(F - At) for F in BackFractions]))]
        Link(Lookup[round(float(Fraction), 9)], Other, Thick, 6 if Thick == RibThick else 2)
    # The solid fingertip: the pad's nodes also take contact, tied to the end of each wall.
    Stiff = 2 * Spec["NoseRadius"]
    PadCount = max(2, int(round(Spec["PadLength"] / Spacing)))
    PadIds = Chain([Profile["PadBottom"] + (Profile["PadTop"] - Profile["PadBottom"]) * T for T in Np.linspace(0, 1, PadCount)], Stiff)
    Link(ContactIds[-1], PadIds[0], Stiff, 1)
    Link(PadIds[0], BackIds[-1], Stiff, 2)
    Link(PadIds[-1], BackIds[-1], Stiff, 2)
    ContactIds = ContactIds + PadIds

    Xy = Np.array(Nodes)
    Elements = []
    for A, B, Thick in Beams:
        Length = float(Np.linalg.norm(Xy[B] - Xy[A]))
        Elements.append({"A": A, "B": B, "L0": Length, "Beta0": Math.atan2(*(Xy[B] - Xy[A])[::-1]), "Thick": Thick,
                         "EA": Plate * Width * Thick, "EI": Plate * Width * Thick**3 / 12})
    # Both walls are held where they leave the socket: the first bit of each wall sits against the root block.
    Clamped = [ContactIds[0], BackIds[0]]
    return {"Xy": Xy, "Elements": Elements, "Clamped": Clamped, "Contact": ContactIds, "Back": BackIds, "ContactThick": ContactThick}


def Assemble(Frame, Displacement):
    """Internal force and tangent stiffness at a displacement vector (x, y, rotation per node)."""
    Count = len(Displacement)
    Force = Np.zeros(Count)
    Stiffness = Np.zeros((Count, Count))
    Peak = 0.0
    Xy = Frame["Xy"]
    for Element in Frame["Elements"]:
        A, B = Element["A"], Element["B"]
        Dofs = [3 * A, 3 * A + 1, 3 * A + 2, 3 * B, 3 * B + 1, 3 * B + 2]
        U = Displacement[Dofs]
        Delta = Xy[B] + U[3:5] - Xy[A] - U[:2]
        Length = float(Np.linalg.norm(Delta))
        Cos, Sin = Delta / Length
        Beta = Math.atan2(Sin, Cos)
        Rigid = (Beta - Element["Beta0"] + Math.pi) % (2 * Math.pi) - Math.pi
        Theta1 = (U[2] - Rigid + Math.pi) % (2 * Math.pi) - Math.pi
        Theta2 = (U[5] - Rigid + Math.pi) % (2 * Math.pi) - Math.pi
        L0, EA, EI = Element["L0"], Element["EA"], Element["EI"]
        Stretch = Length - L0
        Axial = EA * Stretch / L0
        Moment1 = EI / L0 * (4 * Theta1 + 2 * Theta2)
        Moment2 = EI / L0 * (2 * Theta1 + 4 * Theta2)
        R = Np.array([-Cos, -Sin, 0, Cos, Sin, 0])
        Z = Np.array([Sin, -Cos, 0, -Sin, Cos, 0])
        Bmat = Np.array([R, -Z / Length + [0, 0, 1, 0, 0, 0], -Z / Length + [0, 0, 0, 0, 0, 1]])
        Local = Np.array([[EA / L0, 0, 0], [0, 4 * EI / L0, 2 * EI / L0], [0, 2 * EI / L0, 4 * EI / L0]])
        Force[Dofs] += Bmat.T @ [Axial, Moment1, Moment2]
        Tangent = Bmat.T @ Local @ Bmat + Axial / Length * Np.outer(Z, Z) + (Moment1 + Moment2) / Length**2 * (Np.outer(R, Z) + Np.outer(Z, R))
        Stiffness[Np.ix_(Dofs, Dofs)] += Tangent
        Curvature = max(abs(Moment1), abs(Moment2)) / EI
        Peak = max(Peak, Curvature * Element["Thick"] / 2 + abs(Stretch / L0))
    return Force, Stiffness, Peak


def Press(Frame, Centre, Radius, Direction, Travel, Steps=40, Penalty=40.0, MaxForce=None):
    """Move a rigid frictionless cylinder along Direction into the finger.

    Returns one record per step: force on the cylinder along Direction, the deformed nodes and the contact nodes."""
    Count = 3 * len(Frame["Xy"])
    Free = Np.setdiff1d(Np.arange(Count), [3 * N + K for N in Frame["Clamped"] for K in range(3)])
    Displacement = Np.zeros(Count)
    Direction = Np.asarray(Direction, float) / Np.linalg.norm(Direction)
    Results = []
    Step = Travel / Steps
    Position = 0.0
    Contact = Frame["Contact"]
    Reach = Radius + Frame["ContactThick"] / 2
    while Position < Travel - 1e-9 and Step > 1e-3:
        Trial = Position + Step
        Now = Np.asarray(Centre) + Direction * Trial
        Try = Displacement.copy()
        Converged = False
        for _ in range(25):
            Force, Stiffness, Peak = Assemble(Frame, Try)
            Touching = []
            for Node in Contact:
                Point = Frame["Xy"][Node] + Try[3 * Node:3 * Node + 2]
                Gap = Point - Now
                Distance = float(Np.linalg.norm(Gap))
                if Distance < Reach:
                    Outward = Gap / Distance
                    Depth = Reach - Distance
                    Force[3 * Node:3 * Node + 2] -= Penalty * Depth * Outward
                    # Contact stiffness plus the rotation of the normal around the cylinder.
                    Tangential = Np.eye(2) - Np.outer(Outward, Outward)
                    Stiffness[Np.ix_([3 * Node, 3 * Node + 1], [3 * Node, 3 * Node + 1])] += Penalty * Np.outer(Outward, Outward) - Penalty * Depth / Distance * Tangential
                    Touching.append((Node, Penalty * Depth * Outward))
            Residual = Force[Free]
            if Np.linalg.norm(Residual) < 1e-3:
                Converged = True
                break
            Change = Np.linalg.solve(Stiffness[Np.ix_(Free, Free)], -Residual)
            Largest = float(Np.abs(Change).max())
            Try[Free] += Change * min(1.0, 3.0 / Largest)
        if not Converged:
            Step /= 2
            continue
        Displacement = Try
        Position = Trial
        Push = sum((Item[1] for Item in Touching), Np.zeros(2))     # what the finger receives from the cylinder
        Results.append({"Travel": Position, "Force": float(Push @ Direction), "Displacement": Displacement.copy(), "Touching": [Item[0] for Item in Touching],
                        "PeakStrain": Peak, "Centre": Now.copy()})
        if MaxForce is not None and Results[-1]["Force"] >= MaxForce:
            break
    return Results


def Deformed(Frame, Displacement):
    return Frame["Xy"] + Displacement.reshape(-1, 3)[:, :2]


def Summary(Frame, Result, Profile):
    """Numbers for one step: wrap angle around the cylinder and how far the tip moved toward the object."""
    Now = Deformed(Frame, Result["Displacement"])
    Tip = Frame["Contact"][-1]
    Move = Now[Tip] - Frame["Xy"][Tip]
    Touching = Now[Result["Touching"]] - Result["Centre"] if Result["Touching"] else Np.zeros((0, 2))
    # Measured from the mean contact direction, so the +-180 deg seam of atan2 cannot split the span.
    Mean = Touching.mean(0) if len(Touching) else Np.array([1.0, 0.0])
    Angles = Np.degrees(Np.arctan2(Touching[:, 0] * Mean[1] - Touching[:, 1] * Mean[0], Touching @ Mean)) if len(Touching) else Np.array([0.0])
    return {"ForceN": round(Result["Force"], 2), "TravelMm": round(Result["Travel"], 2), "ContactNodes": len(Result["Touching"]),
            "WrapDeg": round(float(Angles.max() - Angles.min()), 1), "TipTowardObjectMm": round(float(Move @ Normal(Profile["Contact"].LeanEnd)), 2),
            "PeakStrainPct": round(Result["PeakStrain"] * 100, 1)}
