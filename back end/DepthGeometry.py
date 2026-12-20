"""Depth-camera geometry: pixels plus metric depth to 3D, objects, and the camera pose.

Frames (all cm)
---------------
Camera: OpenCV, +X right, +Y down, +Z forward.
Display: the AI's frame, +X the arm's left, +Y farther, +Z up. It is a mirror
image of the physical world, so a calibrated camera model stores the pose as
    Pc = R @ (S @ Pw) + t,   S = diag(-1, 1, 1) when mirror_x else identity,
exactly like SelfCalibration's pinhole models, and Pw = S @ R.T @ (Pc - t).

Pixels
------
Depth arrives aligned to the color image, so one intrinsic set serves both.
Native pixels are OpenCV's (pixel centres on integers). Browser captures are
continuous and may be mirrored left-right; NativeFromCapture converts.
"""

from __future__ import annotations

import math
from typing import Any

import cv2
import numpy as np
from scipy.optimize import least_squares

MirrorVector = np.array([-1.0, 1.0, 1.0])

# Object segmentation: points this far above the (locally measured) support
# belong to an object; about three times the sensor's noise at arm's length.
ObjectMinHeightCm = 0.5
# The support is measured in a ring this fraction of the box size around it,
# among points within RingSearchCm of the expected height.
RingPadFraction = 0.35
RingSearchCm = 1.5
RingMinPoints = 50
ObjectMaxHeightCm = 40.0
ObjectMinPoints = 25
# Depth band (cm) under an object's top that counts as its top surface: about
# the sensor's noise at arm's-length range.
TopBandCm = 0.5
# Depth at a small blob: values within this band of the near cluster count.
ForegroundBandCm = 1.5
# Depth beyond this is background (the room floor, far walls), never a workspace object.
MaxDepthCm = 120.0
# A box needs usable depth over this share of its pixels: the 1-5% boxes of 2026-09-28
# became objects 225-553 cm away. The tape in the basket read 0.23-0.24; tune from logs.
MinValidFraction = 0.3
# Points this close to the arm's link centre lines (forward kinematics) are the arm; a
# detection whose points are mostly arm is the arm (the robot measured itself as "robot
# arm" at 130-147 cm, and its forearm made a cup 28 cm tall).
ArmRadiusCm = 3.0
MaxArmFraction = 0.5
ArmEdgePx = 9
# With no desk in view: a depth step that parts an object from what stands behind it (a cylinder's own edge steps far less
# from one pixel to the next at this range), and how the near face is read (_NearFace).
SeamNoDeskCm = 1.0
NearFaceElevationDeg = 12.0
NearFaceDepthShare = 0.7
ArmBelowPx = 20
ArmBelowMinPoints = 100
ArmBelowNearerCm = 3.0
OwnFrontCm = 3.0
OwnFrontShare = 0.35
OwnMarginCm = 0.5
OwnDeepShare = 1.1
# Never a support: this far below the table is the room floor.
MaxSupportDropCm = 20.0
# One component filling this much of a box with no support pixels in it: the box saw a
# misplaced desk as the object (the 7.5 cm tall eraser of 19:04:11).
WholeBoxFraction = 0.85

# Workspace surfaces, display frame (cm), measured on 2026-09-28: the desk's front edge
# at Y 25.5 (now only where no edge is measured: _DeskEdgeY), the bin's far rim at Y 22.5
# (top about Z 1), its floor about -8.5, |X| < 23.
DeskFrontEdgeYCm = 25.5
BinRimYCm = 22.5
BinRimTopZCm = 1.0
BinHalfWidthCm = 23.0
BinFloorZCm = -8.5
# Contacts between these Y values are near the rim and the edge, where a small pose error
# swaps desk and bin: there no stacked support is accepted, only the expected surface.
AmbiguousContactYCm = (21.0, 27.0)
# The desk's edge moves with the cart (2026-10-30: nearer than on 09-28), so a desk contact between the bin's far rim and
# DeskFrontEdgeYCm is checked against the edge its own frame shows (_DeskEdgeY); with none seen it is refused as before,
# and a contact at or in front of the rim (BinRimYCm, fixed to the robot) always is. The edge: on each side of the
# object (strips DeskEdgeStripCm wide beside its footprint), the nearest Y from which the points that do not stand above
# the desk are desk (within DeskEdgeBandCm of its measured height: the mixed pixels where the rim hides it read 0.8-1.7
# cm up) in DeskEdgeRunBins bins of DeskEdgeBinCm in a row, each with DeskEdgeMinPoints points, over half of them desk,
# DeskEdgeMinWidthCm across; both sides must show it, and the farther counts. Measured in the same frame as the contact,
# a pose error moves both alike. The contact may lie DeskEdgeToleranceCm in front of it: the contact is the object's
# lowest points seen, on its camera-facing side, up to its radius in front of where it stands, and the rim hides the
# desk just behind it. The pill bottle right at the edge at 20:51 that day: its base hidden by the rim, the contact 4 cm
# up its front at Y 23.02, 1.37 cm in front of its top's centre; the desk seen from Y 24.8 beside it, where the ray over
# the rim's top (Z -0.7 at Y 22.0 in that frame) meets the desk. 1.37 cm and the 0.5 cm band make 2 cm, which still keeps
# the rim seen there 0.8 cm short. Behind DeskFrontEdgeYCm nothing changes: there the nearest desk beside an object can
# be hidden by it or its neighbours (in that frame, boxes cutting through the bottle read the desk from Y 28-33 and would
# have refused contacts at Y 25.7-26.4 that pass today).
DeskEdgeStripCm = 3.0
DeskEdgeBandCm = 0.5
DeskEdgeBinCm = 0.5
DeskEdgeRunBins = 3
DeskEdgeMinPoints = 10
DeskEdgeMinWidthCm = 1.0
DeskEdgeToleranceCm = 2.0
DeskSupportToleranceCm = 1.5
BinSupportToleranceCm = 1.0
DeskOffsetSearchCm = 8.0

# Surfaces besides the desk and the bin count only where they are declared (DeclaredSurfaces.json):
# depth alone cannot tell a platform from a desk that moved or a camera that drooped (the 19:00:57 desk
# read 4.6 cm low). A box is over a declared surface when the ray through its bottom-centre or its
# centre pixel meets the surface's plane within DeclaredRayMarginCm of its extent: over a solid platform
# that pixel shows the platform or what stands on it, not the desk below.
DeclaredRayMarginCm = 2.0
# The surface is searched this far from its declared (hand-measured) height, in the ring over its
# extent grown by DeclaredRingMarginCm, and the object must touch it within DeclaredContactMarginCm.
DeclaredToleranceCm = 2.0
DeclaredRingMarginCm = 1.0
DeclaredContactMarginCm = 2.0
# Over no declared surface, an object no desk or bin supports may stand on a surface nobody declared:
# withheld as before, that surface's height beside the reason. A level peak of the ring's heights is such
# a surface unless more than UndeclaredBelowShare of the depth just under the object's bottom edge lies
# lower (a cut through it).
UndeclaredBelowShare = 0.5
UndeclaredBelowCm = 1.0
# A surface is level points covering an area: on a 1 cm grid, at least this many cells inside it.
LevelCellCm = 1.0
LevelMinInteriorCells = 4
# With no calibrated desk in view a measured support need not surround the object's footprint: books, a wall or a
# neighbour standing against it hide the support on that side (the pill bottle on the bookshelf cabinet of 2026-10-25,
# the cabinet top at Z 3.3 reaching Y 42.38 behind it, its footprint 42.45). It is enough that the level patch is
# measured right beside the footprint (within SupportSideBandCm outside it, or SupportSideInsideCm under its edge) on at
# least SupportMinSides of its four sides, each side's band holding SupportSideMinPoints of the patch over
# SupportSideCover of that side's length (in SupportSideBinCm bins) and SupportSideDepthCm outward (an area; the surface
# seen inside the box counts from SupportSideClearCm outside the footprint, never the object's own side; one side will do
# unless it is the near one, as the arm at Home hides another), and that the
# object reaches down to it: the lowest 5% of its points within SupportBaseGapCm of the surface (otherwise it floats, is
# held up, or its base is hidden). At a calibrated desk the patch must still lie around the whole footprint.
SupportSideBandCm = 2.0
SupportSideInsideCm = 0.5
SupportSideMinPoints = 25
SupportSideCover = 0.5
SupportSideBinCm = 0.5
SupportSideDepthCm = 1.0
SupportSideClearCm = 0.5
SupportMinSides = 1
SupportBaseGapCm = 3.0

# An open top (a tube, a cup, a cup holder): the camera looks into it, and the top band is the rim it sees, an arc, whose
# median lies on that arc, a radius from the axis. The black tube of 2026-11-13/14 (6.5 cm across, 6.4 tall, 30-36 cm
# out): its near wall gave no depth, the band was the far rim and the centre came out 2.8-3.1 cm behind the axis, the
# size 6.6 x 3.4; the cup holder at the desk's edge (10 cm across, 2026-10-03 to 11-10) 3-5 cm off. There the centre is
# the rim's circle's (_RimCircle, "centre_method": "rim_circle"), measured so:
# - its radius is half the object's 5-95% width across the arc (the size_cm convention; the band's own width where that
#   is wider), never the arc's own curvature: the depth's edges smear outward most at the sides (the tube's 130-150
#   degree arc alone fitted 4.4-5.0 cm for 3.25, the width 3.24-3.29). A width reads short where the rim's sides are
#   not seen, and the centre then comes out that much toward the arc (ray-cast, with no smear: 0.3 cm short, within
#   0.5 cm; on the cup holder half hidden by the arm, 1 cm short, within 2 cm where the median was 4-5 off);
# - its centre is the circle of that radius the band lies on (least squares, outliers weighed down).
# And only where the band is such an arc. The readings in brackets are the two objects' with nothing in front of them
# (2026-10-14 to 11-14, 50 measurements; the other 1033 of those days' kept their median); the cup holder half behind
# the arm (2026-10-03/04) reads at the limits, arc 110-120 and scatter 0.10-0.12, and is taken in some frames only:
# - the camera looks down on the top from OpenTopMinElevationDeg or more (the tube 31-43, the workspace 30 up; from
#   lower a rounded top's band is a sliver: the mouse at 110 cm, 15 degrees, read as a clean arc);
# - OpenTopMinPoints points, and a radius within OpenTopRadiusCm;
# - the band curves: its own fitted radius at most OpenTopMaxCurveRatio times that radius (read 0.96-1.47; a straight
#   top edge is no rim), and the object is OpenTopMinDepthShare of its width deep along the arc's axis or more
#   (0.36-1.02; half a circle is 0.5, a slab seen face on is not round);
# - the band is on the circle: its radial scatter (1.4826 x the median absolute deviation) within OpenTopSigmaShare of
#   the radius or OpenTopNoiseCm (0.04-0.11 of the radius; cloth, paper, a controller 0.13-0.38), OpenTopMinOnShare of
#   it within OpenTopBandShare of the radius or twice OpenTopNoiseCm (0.94-1.00);
# - nothing of the band in the middle: at most OpenTopMaxInsideShare within OpenTopInsideShare of the radius from the
#   centre (a solid top fills its circle, and keeps its median);
# - it covers OpenTopMinArcDeg of the circle or more (130-310; OpenTopArcBinDeg bins holding OpenTopArcBinShare of an
#   even share), and is not the near side's arc (the top edge of a near face: a ball, a bag, a box read -0.9 to -1.0):
#   the band's middle seen from the centre is within OpenTopMinFar (a cosine) of the line of sight, unless the arc is
#   OpenTopWholeArcDeg round;
# - the object is inside the circle: 95% of its points within OpenTopFootprintShare of the radius (1.07-1.37; the far
#   mouse and the keyboards 1.4-3.0).
OpenTopMinElevationDeg = 25.0
OpenTopMinPoints = 40
OpenTopFitPoints = 2000
OpenTopNoiseCm = 0.2
OpenTopRadiusCm = (1.5, 7.0)
OpenTopMaxCurveRatio = 2.0
OpenTopMinDepthShare = 0.3
OpenTopSigmaShare = 0.12
OpenTopBandShare = 0.25
OpenTopMinOnShare = 0.9
OpenTopInsideShare = 0.6
OpenTopMaxInsideShare = 0.02
OpenTopMinArcDeg = 110.0
OpenTopArcBinDeg = 10.0
OpenTopArcBinShare = 0.2
OpenTopWholeArcDeg = 270.0
OpenTopMinFar = -0.5
OpenTopFootprintShare = 1.4

# The object's footprint as an oriented rectangle (_OrientedFootprint, 2026-11-18 tape measure): size_cm is the 5-95%
# extent along the display X and Y axes, so an object turned on the desk read as its axis-aligned box and the grasp planner
# could not tell which way its narrow side faces. The 20:20 tape measure (6.3 cm tall, about 6.5 x 3.5 cm in plan, turned
# about 40 deg from the arm's reach direction) read 3.1 x 5.4, and the jaws closed on its corner. Now the principal axes of
# the object's points seen from above give "yaw_deg" (its long side's direction from +X, -90 to 90) and "oriented_size_cm"
# ([long, short], the same 5-95% convention along those axes), only where the long side is OrientedMinRatio times the
# short one and OrientedMinDifferenceCm longer: a square or round top has no direction to report (None both). An open
# top's rim circle (round) never reports one.
OrientedMinRatio = 1.25
OrientedMinDifferenceCm = 1.0

# Depth-aware camera fit noise model. Pixels are the tape centroid; depth adds
# stereo noise that grows with distance.
FitSigmaPx = 1.5
FitSigmaLateralCm = 0.5
FitSigmaDepthBaseCm = 0.2
FitSigmaDepthPerCm = 0.005


def CameraMatrix(Intrinsics: dict[str, Any]) -> np.ndarray:
    return np.array([[Intrinsics["fx"], 0.0, Intrinsics["cx"]],
                     [0.0, Intrinsics["fy"], Intrinsics["cy"]],
                     [0.0, 0.0, 1.0]], dtype=np.float64)


def Distortion(Intrinsics: dict[str, Any]) -> np.ndarray:
    return np.array(Intrinsics.get("dist") or [0.0] * 5, dtype=np.float64)


def NativeFromCapture(U, V, Width: int, Mirrored: bool):
    """Continuous capture pixel (maybe mirrored) to native OpenCV pixel."""
    U = np.asarray(U, dtype=np.float64)
    V = np.asarray(V, dtype=np.float64)
    return (Width - U if Mirrored else U) - 0.5, V - 0.5


def BoxToNative(Box, Width: int, Height: int, Mirrored: bool) -> tuple[int, int, int, int]:
    """Normalized capture box (x1, y1, x2, y2) to an inclusive-exclusive native pixel box."""
    X1, Y1, X2, Y2 = (float(Value) for Value in Box)
    if Mirrored:
        X1, X2 = 1.0 - X2, 1.0 - X1
    U0 = int(np.clip(math.floor(min(X1, X2) * Width), 0, Width - 1))
    U1 = int(np.clip(math.ceil(max(X1, X2) * Width), U0 + 1, Width))
    V0 = int(np.clip(math.floor(min(Y1, Y2) * Height), 0, Height - 1))
    V1 = int(np.clip(math.ceil(max(Y1, Y2) * Height), V0 + 1, Height))
    return U0, V0, U1, V1


_RayCache: dict[tuple, np.ndarray] = {}


def RayMap(Intrinsics: dict[str, Any]) -> np.ndarray:
    """Undistorted normalized ray (x/z, y/z) for every native pixel, cached per camera."""
    Key = (Intrinsics["width"], Intrinsics["height"], Intrinsics["fx"], Intrinsics["fy"],
           Intrinsics["cx"], Intrinsics["cy"], tuple(Distortion(Intrinsics)))
    Rays = _RayCache.get(Key)
    if Rays is None:
        Width, Height = int(Intrinsics["width"]), int(Intrinsics["height"])
        Us, Vs = np.meshgrid(np.arange(Width, dtype=np.float64), np.arange(Height, dtype=np.float64))
        Pixels = np.stack([Us.ravel(), Vs.ravel()], axis=-1).reshape(-1, 1, 2)
        Rays = cv2.undistortPoints(Pixels, CameraMatrix(Intrinsics), Distortion(Intrinsics)).reshape(Height, Width, 2)
        _RayCache.clear()
        _RayCache[Key] = Rays.astype(np.float32)
        Rays = _RayCache[Key]
    return Rays


def Deproject(U, V, DepthCm, Intrinsics: dict[str, Any]) -> np.ndarray:
    """Native pixels with depth (cm, along the optical axis) to camera points (N x 3, cm)."""
    Pixels = np.stack([np.atleast_1d(np.asarray(U, dtype=np.float64)),
                       np.atleast_1d(np.asarray(V, dtype=np.float64))], axis=-1).reshape(-1, 1, 2)
    Rays = cv2.undistortPoints(Pixels, CameraMatrix(Intrinsics), Distortion(Intrinsics)).reshape(-1, 2)
    Depth = np.atleast_1d(np.asarray(DepthCm, dtype=np.float64))
    return np.column_stack([Rays * Depth[:, None], Depth])


def Project(Points: np.ndarray, Intrinsics: dict[str, Any]) -> np.ndarray:
    """Camera points (N x 3, cm) to native pixels (N x 2)."""
    Points = np.asarray(Points, dtype=np.float64).reshape(-1, 3)
    Pixels, _ = cv2.projectPoints(Points, np.zeros(3), np.zeros(3), CameraMatrix(Intrinsics), Distortion(Intrinsics))
    return Pixels.reshape(-1, 2)


def ForegroundDepthCm(Values: np.ndarray) -> float | None:
    """Robust depth of the nearest surface among valid samples (cm), or None.

    A small blob's window mixes its own surface with whatever lies behind it.
    The near cluster, anchored at the 20th percentile, is the blob.
    """
    Values = np.asarray(Values, dtype=np.float64)
    Values = Values[np.isfinite(Values) & (Values > 0)]
    if Values.size < 3:
        return None
    Anchor = float(np.percentile(Values, 20))
    Near = Values[np.abs(Values - Anchor) <= ForegroundBandCm + 0.01 * Anchor]
    return float(np.median(Near)) if Near.size else None


def DepthAtBlob(DepthMm: np.ndarray, Contour: np.ndarray | None, Centroid, AreaPx: float | None = None) -> float | None:
    """Depth (cm) of a detected blob: its contour pixels, else a window at the centroid."""
    Height, Width = DepthMm.shape[:2]
    if Contour is not None and len(Contour) >= 3:
        Mask = np.zeros((Height, Width), dtype=np.uint8)
        cv2.drawContours(Mask, [np.asarray(Contour, dtype=np.int32)], -1, 1, thickness=-1)
        Eroded = cv2.erode(Mask, np.ones((3, 3), np.uint8))
        if Eroded.sum() >= 6:
            Mask = Eroded
        Result = ForegroundDepthCm(DepthMm[Mask.astype(bool)] / 10.0)
        if Result is not None:
            return Result
    U, V = (float(Value) for Value in Centroid)
    Radius = int(max(3, min(15, 0.5 * math.sqrt(max(AreaPx or 50.0, 1.0) / math.pi))))
    U0, U1 = max(0, int(round(U)) - Radius), min(Width, int(round(U)) + Radius + 1)
    V0, V1 = max(0, int(round(V)) - Radius), min(Height, int(round(V)) + Radius + 1)
    if U0 >= U1 or V0 >= V1:
        return None
    return ForegroundDepthCm(DepthMm[V0:V1, U0:U1].ravel() / 10.0)


def PoseFromModel(Model: dict[str, Any]) -> tuple[np.ndarray, np.ndarray, bool]:
    Rotation, _ = cv2.Rodrigues(np.asarray(Model["rvec"], dtype=np.float64))
    return Rotation, np.asarray(Model["tvec"], dtype=np.float64), bool(Model.get("mirror_x"))


def CameraToDisplay(Points: np.ndarray, Model: dict[str, Any]) -> np.ndarray:
    Rotation, Translation, Mirror = PoseFromModel(Model)
    World = (np.asarray(Points, dtype=np.float64).reshape(-1, 3) - Translation) @ Rotation
    return World * MirrorVector if Mirror else World


def DisplayToCamera(Points: np.ndarray, Model: dict[str, Any]) -> np.ndarray:
    Rotation, Translation, Mirror = PoseFromModel(Model)
    World = np.asarray(Points, dtype=np.float64).reshape(-1, 3)
    if Mirror:
        World = World * MirrorVector
    return World @ Rotation.T + Translation


def ModelUsesDepthCamera(Model: dict[str, Any] | None, Intrinsics: dict[str, Any] | None) -> bool:
    """True when the saved camera model was fitted to this depth camera's images."""
    if not Model or not Intrinsics or Model.get("type") != "pinhole_depth_v1":
        return False
    return list(Model.get("image_size") or []) == [int(Intrinsics["width"]), int(Intrinsics["height"])]


def WorkspaceSurfaces(DeskPlane=None, TableZ: float | None = None, Declared=None, Automatic: bool = False,
                      Desk: bool = True, DeskDiagnostics: bool | None = None) -> dict[str, Any]:
    """The surfaces a support may be: the desk, as the display plane m.P = e with m up (the
    calibrated, sloped desk; flat at TableZ when none is known), the bin floor, and the declared
    surfaces (DeclaredSurfaces.Load: horizontal at TopZCm over their X and Y range, display frame).

    Desk False: the capture's camera check found no calibrated desk in view and checked the camera
    against the robot (RobotReference). The desk is then no support and has no diagnostics (MeasureBox):
    objects stand on the bin floor, a declared surface or, with Automatic, the level surface measured
    around them. Its plane stays as the cart-fixed height the room floor is bounded by.

    DeskDiagnostics (default: Desk): measure the scene tripwire's desk readings (desk_area, the ring's
    offset from the desk) even where the desk is no support. True for a capture whose camera the gripper
    tip could not check ("assumed"): it is not verified, so the tripwire still runs on it (Aaran's
    decision, 2026-10-07 audit IH1)."""
    Normal, Offset = DeskPlane if DeskPlane is not None else (np.array([0.0, 0.0, 1.0]), float(TableZ))
    return {"desk": (np.asarray(Normal, dtype=np.float64), float(Offset)), "bin_floor_z": BinFloorZCm,
            "declared": [dict(Surface) for Surface in (Declared or [])], "automatic": bool(Automatic), "desk_support": bool(Desk),
            "desk_diagnostics": bool(Desk if DeskDiagnostics is None else DeskDiagnostics)}


def DeskSupport(Surfaces: dict[str, Any] | None) -> bool:
    """Whether the calibrated desk is a support in these surfaces (WorkspaceSurfaces Desk)."""
    return Surfaces is None or bool(Surfaces.get("desk_support", True))


def DeskDiagnostics(Surfaces: dict[str, Any] | None) -> bool:
    """Whether MeasureBox takes the scene tripwire's desk readings (WorkspaceSurfaces DeskDiagnostics)."""
    return Surfaces is None or bool(Surfaces.get("desk_diagnostics", DeskSupport(Surfaces)))


def _Over(Surface: dict[str, Any], X, Y, MarginCm: float):
    """Whether display X, Y lies over a declared surface's extent grown by MarginCm (arrays alike)."""
    (X0, X1), (Y0, Y1) = Surface["XRangeCm"], Surface["YRangeCm"]
    X, Y = np.asarray(X, dtype=np.float64), np.asarray(Y, dtype=np.float64)
    return (X >= X0 - MarginCm) & (X <= X1 + MarginCm) & (Y >= Y0 - MarginCm) & (Y <= Y1 + MarginCm)


def SurfaceText(Surface: dict[str, Any]) -> str:
    """"platform 'box platform' (Z 12.7)", as the reasons name a declared surface."""
    return f"{Surface['Kind']} '{Surface['Name']}' (Z {Surface['TopZCm']:.1f})"


def DeskHeight(Surfaces: dict[str, Any], X, Y):
    """Desk Z under display X, Y."""
    Normal, Offset = Surfaces["desk"]
    return (Offset - Normal[0] * np.asarray(X, dtype=np.float64) - Normal[1] * np.asarray(Y, dtype=np.float64)) / Normal[2]


def ArmExclusion(Joints, RadiusCm: float = ArmRadiusCm):
    """Mask function over display points: True within RadiusCm of the arm's link centre lines.

    Joints are the display-frame joint positions [base, shoulder, elbow, wrist, roll, tip].
    """
    Joints = np.asarray(Joints, dtype=np.float64).reshape(-1, 3)

    def Mask(Points):
        Points = np.asarray(Points, dtype=np.float64).reshape(-1, 3)
        Near = np.zeros(len(Points), dtype=bool)
        for Start, End in zip(Joints[:-1], Joints[1:]):
            Segment = End - Start
            Length = float(Segment @ Segment)
            Along = np.clip((Points - Start) @ Segment / Length, 0.0, 1.0) if Length > 1e-9 else np.zeros(len(Points))
            Gap = Points - Start - Along[:, None] * Segment
            Near |= np.einsum("ij,ij->i", Gap, Gap) <= RadiusCm ** 2
        return Near
    return Mask


def _Flat(Level: float):
    return lambda X, Y: np.full(np.shape(X), float(Level))


def MeasureBox(DepthMm: np.ndarray, Box, Intrinsics: dict[str, Any], Model: dict[str, Any],
               TableZ: float, Mirrored: bool, Surfaces: dict[str, Any] | None = None, Exclude=None,
               Only: np.ndarray | None = None, Trace: dict[str, Any] | None = None) -> dict[str, Any]:
    """Measure the object inside a normalized capture box with metric depth (_MeasureBox).

    Only (a native, full-frame boolean mask: the model's outline of the object) keeps the object's
    pixels inside it; the support is still measured around and inside the whole box. Trace, a dict,
    receives "component_px": the measured object's pixels' native bounding box [u0, v0, u1, v1]
    (exclusive ends), for the single-call locate's depth refine (object_locator). Without them the
    result is exactly as before.

    An open top's object is centred on its rim's circle here, last (the OpenTop notes): "centre_method":
    "rim_circle" with the rim's readings, the centre, size_cm and bounds_cm the circle's; the support was
    chosen, and everything else measured, on the footprint the depth shows."""
    Result = _MeasureBox(DepthMm, Box, Intrinsics, Model, TableZ, Mirrored, Surfaces, Exclude,
                         None if Only is None else np.asarray(Only, dtype=bool))
    Component, Rim = Result.pop("_component", None), Result.pop("_rim", None)
    if Rim is not None:
        Result.update(Rim)
        # A rim circle is round: no long side (_OrientedFootprint).
        Result.pop("yaw_deg", None)
        Result.pop("oriented_size_cm", None)
    if Trace is not None:
        Trace.pop("component_px", None)
        if Component is not None and Result.get("ok"):
            U0, V0, _, _ = BoxToNative(Box, DepthMm.shape[1], DepthMm.shape[0], Mirrored)
            Trace["component_px"] = [Component[0] + U0, Component[1] + V0, Component[2] + U0, Component[3] + V0]
    return Result


def _MeasureBox(DepthMm: np.ndarray, Box, Intrinsics: dict[str, Any], Model: dict[str, Any],
                TableZ: float, Mirrored: bool, Surfaces: dict[str, Any] | None = None, Exclude=None,
                Only: np.ndarray | None = None) -> dict[str, Any]:
    """Measure the object inside a normalized capture box with metric depth.

    Pixels above the support form candidate object points; the connected region
    nearest the box centre is the object (a box also catches table and
    whatever stands behind). The centre comes from the object's top surface,
    which an elevated camera sees whole, so it is not biased toward the camera
    the way the visible side faces are: its median, or for an open top, whose
    top is only the rim the camera sees, the centre of the rim's circle (the
    OpenTop notes; the result then has "centre_method": "rim_circle", the rim's
    "rim_radius_cm", the band's scatter about it "rim_residual_cm" and the arc
    seen "rim_arc_deg", its size_cm is at least the circle's diameter and its
    bounds_cm take in the whole circle; without these keys the centre is the median).

    The support is measured, never assumed: in a ring around the box, or inside
    it. With Surfaces (WorkspaceSurfaces) it is chosen by where the object touches
    it: the calibrated, sloped desk beyond the desk's front edge; the bin floor, or
    an object standing on it, inside the bin; over a declared surface (a platform,
    a box top, a shelf board: DeclaredSurfaces.json) that surface at the height the
    camera measures there, support_branch "surface" and support_surface its name.
    With automatic surfaces enabled after the camera gate, a unique level patch
    surrounding the object's footprint supplies its local support geometry.
    Otherwise undeclared_support_z is only a hint. Without Surfaces, the table, or the
    lowest surface when the box reaches well below it, never the room floor.
    Exclude (ArmExclusion) removes the arm's own points first. A failure says why.
    """
    Height, Width = DepthMm.shape[:2]
    U0, V0, U1, V1 = BoxToNative(Box, Width, Height, Mirrored)
    Crop = DepthMm[V0:V1, U0:U1].astype(np.float64) / 10.0
    Valid = (Crop > 0) & (Crop <= MaxDepthCm)
    Only = Only[V0:V1, U0:U1] if Only is not None else None
    Result: dict[str, Any] = {"ok": False, "valid_fraction": round(float(Valid.mean()) if Crop.size else 0.0, 3),
                              "support_measured": False, "support_z_measured": None, "support_branch": None}
    if Valid.sum() < ObjectMinPoints:
        Result["error"] = "no depth inside the box"
        return Result
    if Result["valid_fraction"] < MinValidFraction:
        Result["error"] = f"only {Result['valid_fraction']:.0%} of the box has depth within {MaxDepthCm:g} cm"
        return Result
    Rays = RayMap(Intrinsics)[V0:V1, U0:U1]
    Camera = np.concatenate([Rays * Crop[..., None], Crop[..., None]], axis=-1)
    World = CameraToDisplay(Camera.reshape(-1, 3), Model).reshape(Crop.shape + (3,))
    Eye = CameraToDisplay(np.zeros(3), Model)[0]  # the camera's own display position
    ArmPoints, InBox = 0, False
    if Exclude is not None:
        Arm = Valid & Exclude(World.reshape(-1, 3)).reshape(Crop.shape)
        # The arm's share of the box (arm_fraction) counts the centre lines' radius, however much more a mask takes
        # (SceneGeometry.RobotMask): an object under the gripper is no less an object for the gripper's real width.
        Line = getattr(Exclude, "Line", None)
        ArmPoints = int(Arm.sum()) if Line is None else int((Valid & Line(World.reshape(-1, 3)).reshape(Crop.shape)).sum())
        InBox = bool(Arm.any())
        Valid &= ~Arm
        if InBox and Line is not None:
            # A whole robot's mask takes its silhouette too: pixels at a depth edge read between the arm and what is behind it.
            Valid &= cv2.dilate(Arm.astype(np.uint8), np.ones((ArmEdgePx, ArmEdgePx), np.uint8)) == 0
        if Valid.sum() < ObjectMinPoints:
            Result.update(error="the box shows only the robot arm", robot_arm=True, arm_fraction=1.0)
            return Result
    Ring = _RingPoints(DepthMm, (U0, V0, U1, V1), Intrinsics, Model, Exclude)
    Lowest = float(np.percentile(World[..., 2][Valid], 5))
    Defaults: list[tuple[str, Any, dict[str, Any] | None]] = []
    Declared: list[tuple[str, Any, dict[str, Any] | None]] = []
    if Surfaces is None:
        # Objects stand on the table, unless the box reaches well below it (the basket).
        Basket = TableZ - MaxSupportDropCm <= Lowest < TableZ - 1.5
        Defaults = [("bin", _Flat(Lowest), None)] if Basket else [("desk", _Flat(TableZ), None)]
    else:
        # No calibrated desk in view (WorkspaceSurfaces Desk False): no desk branch, and no desk diagnostics
        # unless the tripwire still runs (an "assumed" camera, WorkspaceSurfaces DeskDiagnostics).
        OnDesk = DeskSupport(Surfaces)
        Diagnosed = OnDesk or DeskDiagnostics(Surfaces)
        if Diagnosed:
            Result.update(_DeskDiagnostics(Ring, Surfaces, (U0, V0, U1, V1), Intrinsics, Model))
        Defaults = ([("desk", lambda X, Y: DeskHeight(Surfaces, X, Y), None)] if OnDesk else []) + [("bin", _Flat(Surfaces["bin_floor_z"]), None)]
        if Surfaces["bin_floor_z"] + BinSupportToleranceCm < Lowest <= BinRimTopZCm:
            Defaults.append(("object", _Flat(Lowest), None))
        Under = _DeclaredUnder(Surfaces, (U0, V0, U1, V1), Intrinsics, Model)
        DeskArea = Result.get("desk_area")
        if Under:
            # Not the desk's area: the scene tripwire counts only objects on the desk.
            Result.update(declared_surface=Under[0][0]["Name"], **({"desk_area": False} if Diagnosed else {}))
            Declared = [("surface", _Flat(_SurfaceLevel(Ring, Surface)), Surface) for Surface, _ in Under]
        elif Surfaces.get("automatic"):
            # Try a measured support before the desk: otherwise a can on a box
            # can become one tall object including the box beneath it. Multiple
            # plausible support levels are ambiguous, never resolved by guessing.
            Candidates = _SupportCandidates(World, Valid, Crop, Ring, Surfaces, Only,
                                            {"at": Eye, "cut": V0 <= 1, "arm": Arm if InBox else None}, Eye)
            if len(Candidates) > 1 and DeskSupport(Surfaces):
                Result.update(error="more than one measured surface could support this object", support_branch="surface")
                return Result
            if Candidates:
                # With no desk, the highest that holds it without cutting through it: a lower one would count what the
                # object stands on as part of the object.
                Candidate = max(Candidates, key=lambda Item: Item["undeclared_support_z"])
                Result.update(Candidate["measured"])
                Result["support_geometry"] = Candidate["support_geometry"]
                Result["support_surface"] = Candidate["support_geometry"]["Name"]
                Result["support_kind"] = Candidate["support_geometry"]["Kind"]
                Result["automatic_surface"] = True
                if Diagnosed:
                    Result["desk_area"] = False
                if Exclude is not None:
                    Result["arm_fraction"] = round(ArmPoints / max(ArmPoints + Result.get("points", 0), 1), 3)
                    if ArmPoints >= ObjectMinPoints and Result["arm_fraction"] > MaxArmFraction:
                        Result.update(ok=False, error="the robot's arm makes up most of the box", robot_arm=True)
                return Result
    Failures = []
    for Branch, Prior, Surface in Declared:
        # Its ring is the part over its extent: the desk beside a low platform is no part of it.
        Over = Ring[_Over(Surface, Ring[:, 0], Ring[:, 1], DeclaredRingMarginCm)] if len(Ring) else Ring
        Outcome = _MeasureOn(World, Valid, Crop, Over, Branch, Prior, Surfaces, Surface, Only, Eye=Eye)
        if Outcome["ok"]:
            Result.update(Outcome)
            break
        Failures.append(Outcome)
    else:
        # Over a raised declared surface only that surface is tried: measured on the desk, a can on a 15 cm
        # box was the box and the can. A ray meets the plane of a surface below the desk beyond the desk's
        # objects too, so there the desk and the bin are tried next (the reason stays the declared surface's
        # when it was seen): a desk object measured short over it is never measured lower than it stands.
        Raised = any(Raises for _, Raises in Under) if Declared else False
        if not Raised:
            Seen = [Failure for Failure in Failures if Failure["support_found"]]
            Failures = []
            for Branch, Prior, Surface in Defaults:
                Outcome = _MeasureOn(World, Valid, Crop, Ring, Branch, Prior, Surfaces, Surface, Only, Eye=Eye)
                if Outcome["ok"]:
                    Result.update(Outcome)
                    if Declared:  # on the desk after all: the tripwire counts it again
                        Result.pop("declared_surface", None)
                        if DeskArea is not None:
                            Result["desk_area"] = DeskArea
                    break
                Failures.append(Outcome)
            Failures = Seen + Failures
        if not Result["ok"]:
            # One that found its support says more than "no support" from the others.
            Result.update(next((Failure for Failure in Failures if Failure["support_found"]), Failures[0]))
            Result.pop("support_found", None)
            if Surfaces is not None and not DeskSupport(Surfaces) and Result["support_branch"] is None and not Declared:
                # No calibrated desk in view and no level surface measured around it: "no bin floor" would name the wrong one.
                Result["error"] = NoDeskSupportError
            # Over no declared surface: the height of a level surface that holds it, if one does (still withheld,
            # its reason and branch as they were: on the recorded desks of 2026-10-03/04 such a "surface" was as
            # often a neighbour's top or the arm, so it only goes with the record and a task object's refusal).
            Elsewhere = _UndeclaredSupport(World, Valid, Crop, Ring, Surfaces, Only, Eye) if Surfaces is not None and not Declared else None
            if Elsewhere:
                Result["undeclared_support_z"] = Elsewhere["undeclared_support_z"]
    if Exclude is not None:
        # A detection whose points are mostly on the arm is the arm (or hidden behind it);
        # a failure to find the support keeps its own reason.
        Result["arm_fraction"] = round(ArmPoints / max(ArmPoints + Result.get("points", 0), 1), 3)
        if (ArmPoints >= ObjectMinPoints and Result["arm_fraction"] > MaxArmFraction
                and (Result["ok"] or Result["support_branch"] is not None)):
            Result.update(ok=False, error="the robot's arm makes up most of the box", robot_arm=True)
    return Result


_NoSupport = {"desk": "no desk surface around the object at the calibrated height",
              "bin": "no bin floor around the object at the calibrated height",
              "object": "no measured surface under the object in the bin",
              "surface": "no surface around the object at a height the camera measures"}
NoDeskSupportError = "no level surface measured around the object to stand on (no calibrated desk in view)"


def _MeasureOn(World, Valid, Crop, Ring, Branch: str, Prior, Surfaces, Surface: dict[str, Any] | None = None,
               Only=None, Camera: dict[str, Any] | None = None, Eye=None) -> dict[str, Any]:
    """The object above one support hypothesis, or why not ({"ok": False, "error"}).

    Branch "surface": a declared surface (Surface), or with none a surface nobody declared,
    which must not cut through the object (_UndeclaredSupport). Camera (no desk in view:
    {"at": display position, "cut": the box starts at the image's top row, "arm": the arm's mask over the box or None, and it may
    hide the object's base}): the object may show only its near face (_NearFace), and its seams are read closer (books right behind it).
    Eye: the camera's display position, with which an open top is centred on its rim's circle (_RimCircle); without it, never."""
    Outcome: dict[str, Any] = {"ok": False, "support_found": False}
    Local = RingZ = None
    if len(Ring):
        Residual = Ring[:, 2] - Prior(Ring[:, 0], Ring[:, 1])
        Near = np.abs(Residual) <= RingSearchCm
        # A surface besides the desk and bin is a level patch around the object, not a band across a wall.
        if Near.sum() >= RingMinPoints and (Branch != "surface" or _Level(Ring[Near])):
            Local, RingZ = float(np.median(Residual[Near])), float(np.median(Ring[Near, 2]))
    Above = World[..., 2] - Prior(World[..., 0], World[..., 1]) - (Local or 0.0)
    TableMask = Valid & (np.abs(Above) <= ObjectMinHeightCm)
    # Measure the support around the box, or at least inside it: the calibrated height can
    # be off by millimetres, which decides whether a thin object (a keyboard) stands out
    # or the bare table does. A support nobody measured is never assumed; a surface besides
    # the desk is measured around the box (inside it, a can's side is level with any height).
    if (Local is None and TableMask.sum() < ObjectMinPoints) or (Branch in ("object", "surface") and Local is None):
        Outcome["error"] = (f"no surface around the object at the height of the declared {SurfaceText(Surface)}: the camera sees none "
                            f"within {DeclaredToleranceCm:g} cm of it there" if Surface else _NoSupport[Branch])
        return Outcome
    if Surfaces is not None and Branch == "bin" and abs(Local or 0.0) > BinSupportToleranceCm:
        Outcome["error"] = f"the surface under the object is {Local:+.1f} cm from the calibrated bin floor"
        return Outcome
    Level = float(Prior(0.0, 0.0)) + (Local or 0.0) if Branch == "surface" else None
    if Surface and abs(Level - Surface["TopZCm"]) > DeclaredToleranceCm:
        Outcome["error"] = f"the surface under the object is {Level - Surface['TopZCm']:+.1f} cm from the declared {SurfaceText(Surface)}"
        return Outcome
    Outcome.update(support_found=True, support_measured=Local is not None, support_branch=Branch,
                   support_z_measured=round(float(np.median(World[..., 2][TableMask])), 2)
                   if TableMask.sum() >= ObjectMinPoints else round(RingZ, 2))
    if Branch == "surface":
        Outcome.update(support_surface=Surface["Name"] if Surface else None, support_kind=Surface["Kind"] if Surface else None)
    if Branch == "desk" and Local is not None:
        Outcome["desk_offset_cm"] = round(Local, 2)
    ObjectMask = Valid & (Above > ObjectMinHeightCm) & (Above < ObjectMaxHeightCm)
    if Branch == "surface" and Surface is None:
        # A distant shelf back can touch the target in image space. Break those
        # depth discontinuities before choosing a component; they are not one
        # object merely because both project above its supporting plane.
        Discontinuous = np.zeros_like(ObjectMask)
        Seam = 2.0 if Camera is None else SeamNoDeskCm
        Jump = (np.abs(np.diff(Crop, axis=0)) > Seam) & Valid[:-1] & Valid[1:]
        Discontinuous[:-1] |= Jump
        Discontinuous[1:] |= Jump
        Jump = (np.abs(np.diff(Crop, axis=1)) > Seam) & Valid[:, :-1] & Valid[:, 1:]
        Discontinuous[:, :-1] |= Jump
        Discontinuous[:, 1:] |= Jump
        if Camera is not None:
            # The components below join diagonally, so a seam must hold there too (a dropped pixel leaves only the diagonal).
            Jump = (np.abs(Crop[1:, 1:] - Crop[:-1, :-1]) > Seam) & Valid[1:, 1:] & Valid[:-1, :-1]
            Discontinuous[:-1, :-1] |= Jump
            Discontinuous[1:, 1:] |= Jump
            Jump = (np.abs(Crop[1:, :-1] - Crop[:-1, 1:]) > Seam) & Valid[1:, :-1] & Valid[:-1, 1:]
            Discontinuous[:-1, 1:] |= Jump
            Discontinuous[1:, :-1] |= Jump
        ObjectMask &= ~Discontinuous
        if Camera is not None:
            # A flying pixel reads between the two sides and bridges a seam, one or two pixels wide.
            ObjectMask = cv2.morphologyEx(ObjectMask.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0
    if Only is not None:
        ObjectMask &= Only  # the model's outline of the object (MeasureBox Only)
    Count, Labels, Stats, Centroids = cv2.connectedComponentsWithStats(ObjectMask.astype(np.uint8), connectivity=8)
    if Count <= 1:
        Outcome["error"] = f"nothing stands above the {'surface' if Branch == 'surface' else 'table'} inside the box"
        return Outcome
    BoxCentre = np.array([Crop.shape[1] / 2.0, Crop.shape[0] / 2.0])
    Diagonal = float(np.hypot(*Crop.shape))
    Best, BestScore = None, -np.inf
    for Label in range(1, Count):
        Area = float(Stats[Label, cv2.CC_STAT_AREA])
        if Area < ObjectMinPoints:
            continue
        Offset = float(np.linalg.norm(Centroids[Label] - BoxCentre)) / max(Diagonal, 1.0)
        Score = math.log(Area) - 4.0 * Offset
        if Score > BestScore:
            Best, BestScore = Label, Score
    if Best is None:
        Outcome["error"] = "object region too small in depth"
        return Outcome
    Component = Labels == Best
    if Component.sum() > WholeBoxFraction * Valid.sum() and TableMask.sum() < ObjectMinPoints:
        Outcome["error"] = "the whole box stands above the support: the support is not where the calibration expects it"
        return Outcome
    if Camera is not None:
        Component = Component.copy()
        Component[Component] = _OwnPoints(World[Component], Camera)
    Points, Rises = World[Component], Above[Component]
    # Where the object touches its support must be where that support is.
    Bottom = Rises <= np.percentile(Rises, 10) + 0.5
    ContactX, ContactY = float(np.median(Points[Bottom, 0])), float(np.median(Points[Bottom, 1]))
    Outcome["contact_cm"] = [round(ContactX, 2), round(ContactY, 2)]
    # Between the rim and the old edge, the desk's edge as this frame shows it on both sides of the object: around the
    # box and in it (a box drawn wide holds the desk beside the object, and its ring then only the desk behind).
    Edge = (_DeskEdgeY(np.vstack([Ring.reshape(-1, 3), World[Valid]]), Prior, Local or 0.0,
                       (Points[:, :2].min(axis=0), Points[:, :2].max(axis=0)))
            if Surfaces is not None and Branch == "desk" and BinRimYCm < ContactY < DeskFrontEdgeYCm else None)
    Mismatch = _ContactMismatch(Branch, ContactX, ContactY, Surface, Edge) if Surfaces is not None else None
    if Mismatch:
        Outcome["error"] = Mismatch
        return Outcome
    if Branch == "surface" and not Surface and _CutsThrough(Component, Valid, Above):
        Outcome["error"] = "the surface found cuts through the object: the object goes on below it"
        return Outcome
    if (Branch == "surface" and not Surface and Surfaces is not None and not DeskSupport(Surfaces)
            and not _ArmHidesBase(Component, Crop, Camera) and float(np.percentile(Rises, 5)) > SupportBaseGapCm):
        # No desk (SupportSides): the object must reach down to the surface that holds it.
        Outcome["error"] = (f"the object's lowest points are {float(np.percentile(Rises, 5)):.1f} cm above the surface measured under it: "
                            "it does not stand on it, or its base is hidden")
        return Outcome
    Rise = float(np.percentile(Rises, 95))
    Base = float(Prior(ContactX, ContactY)) + (Local or 0.0)
    # A thicker band would take in the upper strip of the side faces the
    # camera sees and pull the centre toward the camera.
    TopSurface = Points[Rises >= Rise - TopBandCm]
    if len(TopSurface) < ObjectMinPoints:
        TopSurface = Points[Rises >= Rise - max(1.0, 0.25 * Rise)]
    Centre = np.median(TopSurface[:, :2], axis=0)
    Low, High = np.percentile(Points[:, :2], 5, axis=0), np.percentile(Points[:, :2], 95, axis=0)
    Size = High - Low
    Bounds = Points.min(axis=0), Points.max(axis=0)
    Face = None if Camera is None else _NearFace(Points, TopSurface, Base + Rise, Camera, bool(Component[0].any()))
    # An open top shows its rim, an arc whose median is on the rim, not on the axis: the rim's circle instead (_RimCircle).
    # A near face read with no desk in view (_NearFace) stands as it is. The circle's centre and footprint go beside the
    # outcome ("_rim") and MeasureBox puts them in once the support is chosen: which support holds an object, and whether
    # one does, is judged on the footprint the depth shows, as before the circle (with the circle's, a jar standing in the
    # cup holder off the desk's edge, withheld as on no support, measured on the desk beside it).
    Rim = _RimCircle(TopSurface[:, :2], Points[:, :2], Eye, Base + Rise) if Face is None and Eye is not None else None
    if Rim is not None:
        Axis, Width = Rim["centre"], 2.0 * Rim["radius"]
        Whole = np.maximum(Size, Width)
        Outcome["_rim"] = {
            "x": round(float(Axis[0]), 2), "y": round(float(Axis[1]), 2), "size_cm": [round(float(Whole[0]), 1), round(float(Whole[1]), 1)],
            "bounds_cm": {"min": np.round(np.append(np.minimum(Bounds[0][:2], Axis - Width / 2), Bounds[0][2]), 3).tolist(),
                          "max": np.round(np.append(np.maximum(Bounds[1][:2], Axis + Width / 2), Bounds[1][2]), 3).tolist()},
            "centre_method": "rim_circle", "rim_radius_cm": round(Rim["radius"], 2), "rim_residual_cm": round(Rim["residual"], 2),
            "rim_arc_deg": int(Rim["arc"])}
    if Face is not None:
        Centre, Width = Face
        Size = np.maximum(Size, Width)
        Bounds = (np.append(np.minimum(Bounds[0][:2], Centre - Width / 2), Bounds[0][2]),
                  np.append(np.maximum(Bounds[1][:2], Centre + Width / 2), Bounds[1][2]))
        Outcome["near_face"] = True
    if Camera is not None:
        Outcome["no_desk"] = True
    Oriented = _OrientedFootprint(Points[:, :2])
    if Oriented is not None:
        Outcome.update(yaw_deg=Oriented[0], oriented_size_cm=Oriented[1])
    Outcome.update({
        "ok": True,
        "x": round(float(Centre[0]), 2),
        "y": round(float(Centre[1]), 2),
        "z": round(Base, 2),
        "top_z": round(Base + Rise, 2),
        "height_cm": round(Rise, 2),
        "size_cm": [round(float(Size[0]), 1), round(float(Size[1]), 1)],
        "points": int(len(Points)),
        "distance_cm": round(float(np.median(Crop[Component])), 1),
        "bounds_cm": {"min": np.round(Bounds[0], 3).tolist(),
                      "max": np.round(Bounds[1], 3).tolist()},
    })
    # The component's pixel bounds in the crop, for MeasureBox's Trace (popped there, never in a result).
    Rows, Columns = np.nonzero(Component.any(axis=1))[0], np.nonzero(Component.any(axis=0))[0]
    Outcome["_component"] = [int(Columns[0]), int(Rows[0]), int(Columns[-1]) + 1, int(Rows[-1]) + 1]
    Outcome.pop("support_found")
    return Outcome


def _OrientedFootprint(PointsXy) -> tuple[float, list[float]] | None:
    """The footprint's long side direction (deg from +X, in (-90, 90]) and its [long, short] 5-95% extents along its
    principal axes, or None where it has no clear long side (OrientedMinRatio, OrientedMinDifferenceCm)."""
    Xy = np.asarray(PointsXy, dtype=np.float64)
    if len(Xy) < ObjectMinPoints:
        return None
    Centred = Xy - Xy.mean(axis=0)
    Values, Vectors = np.linalg.eigh(np.cov(Centred.T))
    Long = Vectors[:, int(np.argmax(Values))]
    Short = np.array([-Long[1], Long[0]])
    Lengths = []
    for Axis in (Long, Short):
        Along = Centred @ Axis
        Lo, Hi = np.percentile(Along, [5, 95])
        Lengths.append(float(Hi - Lo))
    if Lengths[1] <= 0 or Lengths[0] < OrientedMinRatio * Lengths[1] or Lengths[0] - Lengths[1] < OrientedMinDifferenceCm:
        return None
    Yaw = math.degrees(math.atan2(Long[1], Long[0]))
    Yaw = Yaw - 180.0 if Yaw > 90.0 else Yaw + 180.0 if Yaw <= -90.0 else Yaw
    return round(Yaw, 1), [round(Lengths[0], 1), round(Lengths[1], 1)]


def _ArmHidesBase(Component, Crop, Camera: dict[str, Any] | None) -> bool:
    """Whether the arm's mask lies right under an object in the image (Camera "arm": the mask over the box, or None), well in
    front of it, where its base would be: seen past the arm at Home, the lowest points it shows are no measure of how far
    down it reaches. An arm at the object's own distance may be what holds it up."""
    Arm = None if Camera is None else Camera.get("arm")
    if Arm is None or not Component.any():
        return False
    Rows, Columns = np.nonzero(Component)
    Bottom, Left, Right = int(Rows.max()), int(Columns.min()), int(Columns.max())
    Below = Arm[Bottom:Bottom + ArmBelowPx, Left:Right + 1]
    if int(Below.sum()) < ArmBelowMinPoints:
        return False
    return float(np.median(Crop[Bottom:Bottom + ArmBelowPx, Left:Right + 1][Below])) < float(np.median(Crop[Component])) - ArmBelowNearerCm


def _OwnPoints(Points, Camera: dict[str, Any]):
    """Which of a component's display points are the object's own: within the side-to-side extent of what stands nearest
    the camera, and no farther back than about that width. Books less than a seam behind a can join it across the far
    edge of its top; they stand beside it and behind it. A wide object seen corner on keeps only its nearer part."""
    At = np.asarray(Camera["at"], dtype=np.float64)[:2]
    Middle = np.median(Points[:, :2], axis=0)
    Along = (Middle - At) / max(float(np.hypot(*(Middle - At))), 1e-6)
    Far, Side = (Points[:, :2] - At) @ Along, (Points[:, :2] - At) @ np.array([-Along[1], Along[0]])
    Nearest, Farthest = np.percentile(Far, [3, 99])
    Front = Far <= Nearest + max(OwnFrontCm, OwnFrontShare * float(Farthest - Nearest))
    Left, Right = np.percentile(Side[Front], [1, 99])
    return (Side >= Left - OwnMarginCm) & (Side <= Right + OwnMarginCm) & (Far <= Nearest + OwnDeepShare * max(float(Right - Left), OwnFrontCm))


def _NearFace(Points, Top, TopZ: float, Camera: dict[str, Any], TouchesTop: bool):
    """(centre, width) of an upright object whose top the camera does not see, or None when it does: a high shelf puts the
    top out of the image or level with the camera, and what it sees is the near face, a radius short of the axis
    (2.4 cm on a 6 cm bottle, toward the camera, so the fingers would close in front of it). The hidden side is taken as
    deep as the object is wide: right for round and square objects, too far on a wide flat one seen face on."""
    At = np.asarray(Camera["at"], dtype=np.float64)
    Middle = np.median(Points[:, :2], axis=0)
    Distance = float(np.hypot(*(Middle - At[:2])))
    if not (Camera["cut"] and TouchesTop) and math.degrees(math.atan2(At[2] - TopZ, Distance)) >= NearFaceElevationDeg:
        return None
    Along = (Middle - At[:2]) / max(Distance, 1e-6)
    Across = np.array([-Along[1], Along[0]])
    Side = (Points[:, :2] - At[:2]) @ Across
    Left, Right = np.percentile(Side, [1, 99])
    Width = float(Right - Left)
    # A top seen as deep as the object is wide needs nothing added.
    Depth = (Top[:, :2] - At[:2]) @ Along
    if float(np.percentile(Depth, 95) - np.percentile(Depth, 5)) >= NearFaceDepthShare * Width:
        return None
    Nearest = float(np.percentile((Points[:, :2] - At[:2]) @ Along, 3))
    return At[:2] + (Nearest + Width / 2) * Along + (Left + Right) / 2 * Across, Width


def _RimCircle(Top, Points, Eye, TopZ: float, Why: dict[str, Any] | None = None) -> dict[str, Any] | None:
    """The rim of an open top as a circle, {"centre" (display X, Y), "radius", "residual", "arc"}, or None where the top
    band is no such arc (the OpenTop notes): a solid top, a straight edge, a near face's top edge, a blob, a top seen
    from too low. Top: the top band's display X, Y (N x 2); Points: all the object's (M x 2); Eye: the camera's display
    position; TopZ: the top's height. "residual": the band's radial scatter about the circle (cm); "arc": the degrees
    of the circle the band covers. Why, a dict, receives each reading on the way and "refused", the first limit missed
    (the tests, and tuning from recordings)."""
    Why = {} if Why is None else Why

    def Refuse(Limit: str) -> None:
        Why["refused"] = Limit
    Top, Points, Eye = np.asarray(Top, dtype=np.float64), np.asarray(Points, dtype=np.float64), np.asarray(Eye, dtype=np.float64)
    if len(Top) < OpenTopMinPoints:
        return Refuse("points")
    Middle = Top.mean(axis=0)
    Why["elevation"] = math.degrees(math.atan2(float(Eye[2]) - TopZ, float(np.hypot(*(Middle - Eye[:2])))))
    if Why["elevation"] < OpenTopMinElevationDeg:
        return Refuse("elevation")
    Band = Top - Middle  # about its own middle: the algebraic fit loses digits far from the origin
    Use = Band[::max(1, len(Band) // OpenTopFitPoints)]
    # The band's own circle (algebraic, then geometric with outliers weighed down): which way the arc bulges, and how much.
    Solved = np.linalg.lstsq(np.c_[2.0 * Use, np.ones(len(Use))], (Use ** 2).sum(axis=1), rcond=None)[0]
    Start = np.array([Solved[0], Solved[1], math.sqrt(max(Solved[2] + Solved[0] ** 2 + Solved[1] ** 2, 1e-12))])
    if float((np.hypot(Band[:, 0] - Start[0], Band[:, 1] - Start[1]) < OpenTopInsideShare * Start[2]).mean()) > 5.0 * OpenTopMaxInsideShare:
        return Refuse("filled")  # a solid top: no fit needed to tell
    Own = least_squares(lambda P: np.hypot(Use[:, 0] - P[0], Use[:, 1] - P[1]) - P[2], Start, loss="soft_l1", f_scale=OpenTopNoiseCm).x
    Length = float(np.hypot(Own[0], Own[1]))
    Axis = -Own[:2] / Length if Length > 1e-6 else np.array([0.0, 1.0])  # from that circle's centre to the band's middle
    Across = np.array([-Axis[1], Axis[0]])
    (Left, Right), (Near, Far) = np.percentile((Points - Middle) @ Across, [5, 95]), np.percentile((Points - Middle) @ Axis, [5, 95])
    # Half the width across the arc: the object's, or the band's own where that is wider (a rim seen to its sides
    # with little under it: both read short of the true width, never over).
    Radius = max(float(Right - Left), float(np.subtract(*np.percentile(Band @ Across, [95, 5])))) / 2.0
    Why.update(radius=Radius, curve=abs(float(Own[2])) / max(Radius, 1e-6), depth=float(Far - Near) / max(2.0 * Radius, 1e-6))
    if not OpenTopRadiusCm[0] <= Radius <= OpenTopRadiusCm[1]:
        return Refuse("radius")
    if Why["curve"] > OpenTopMaxCurveRatio:
        return Refuse("curve")
    if Why["depth"] < OpenTopMinDepthShare:
        return Refuse("depth")
    Centre = least_squares(lambda P: np.hypot(Use[:, 0] - P[0], Use[:, 1] - P[1]) - Radius,
                           Own[:2] + (abs(float(Own[2])) - Radius) * Axis, loss="soft_l1", f_scale=OpenTopNoiseCm).x
    Distance = np.hypot(Band[:, 0] - Centre[0], Band[:, 1] - Centre[1])
    Radial = Distance - Radius
    Sigma = 1.4826 * float(np.median(np.abs(Radial - np.median(Radial))))
    Bins = np.bincount((np.degrees(np.arctan2(Band[:, 1] - Centre[1], Band[:, 0] - Centre[0])) % 360.0 // OpenTopArcBinDeg).astype(int),
                       minlength=int(round(360.0 / OpenTopArcBinDeg)))
    Arc = float((Bins >= max(2.0, OpenTopArcBinShare * len(Band) / len(Bins))).sum()) * OpenTopArcBinDeg
    # The band's middle seen from the centre against the camera's line of sight to the centre: 1 the far side, -1 the near.
    Sight, Mean = Centre + Middle - Eye[:2], Band.mean(axis=0) - Centre
    Why.update(centre=(Centre + Middle).tolist(), sigma=Sigma / Radius, arc=Arc,
               on=float((np.abs(Radial) <= max(OpenTopBandShare * Radius, 2.0 * OpenTopNoiseCm)).mean()),
               inside=float((Distance < OpenTopInsideShare * Radius).mean()),
               far=float(Mean @ Sight) / max(float(np.hypot(*Mean)) * float(np.hypot(*Sight)), 1e-9),
               footprint=float(np.percentile(np.hypot(Points[:, 0] - Middle[0] - Centre[0], Points[:, 1] - Middle[1] - Centre[1]), 95)) / Radius)
    if Sigma > max(OpenTopSigmaShare * Radius, OpenTopNoiseCm) or Why["on"] < OpenTopMinOnShare:
        return Refuse("scatter")
    if Why["inside"] > OpenTopMaxInsideShare:
        return Refuse("filled")
    if Arc < OpenTopMinArcDeg:
        return Refuse("arc")
    if Arc < OpenTopWholeArcDeg and Why["far"] < OpenTopMinFar:
        return Refuse("near side")
    if Why["footprint"] > OpenTopFootprintShare:
        return Refuse("footprint")
    return {"centre": Centre + Middle, "radius": Radius, "residual": Sigma, "arc": Arc}


def _ContactMismatch(Branch: str, X: float, Y: float, Surface: dict[str, Any] | None = None,
                     DeskEdge: float | None = None) -> str | None:
    """Why a support cannot be the one under a contact at display X, Y, or None.

    DeskEdge: the desk's front edge as the frame shows it near X (_DeskEdgeY), which lets a desk contact between the
    bin's far rim and DeskFrontEdgeYCm through within DeskEdgeToleranceCm of it; None, DeskFrontEdgeYCm alone."""
    if Branch == "surface":
        if Surface and not bool(_Over(Surface, X, Y, DeclaredContactMarginCm)):
            (X0, X1), (Y0, Y1) = Surface["XRangeCm"], Surface["YRangeCm"]
            return (f"the object meets the surface at X {X:.1f} Y {Y:.1f}, outside the declared {SurfaceText(Surface)}, "
                    f"which covers X {X0:g}..{X1:g}, Y {Y0:g}..{Y1:g}")
        return None
    InBin = Y <= BinRimYCm and abs(X) <= BinHalfWidthCm
    if Branch == "desk" and Y < DeskFrontEdgeYCm:
        # In front of the old edge only a measured edge lets it through, never at or in front of the rim.
        if DeskEdge is None or Y <= BinRimYCm:
            return f"the object meets the desk surface at Y {Y:.1f}, in front of the desk's edge (Y {DeskFrontEdgeYCm:g})"
        if Y < DeskEdge - DeskEdgeToleranceCm:
            return f"the object meets the desk surface at Y {Y:.1f}, in front of the desk's edge (Y {DeskEdge:.1f} in this frame)"
    if Branch in ("bin", "object") and not InBin:
        return f"the object meets the bin floor at X {X:.1f} Y {Y:.1f}, outside the bin"
    if Branch == "object" and Y > AmbiguousContactYCm[0]:
        return f"the object stands on something at the bin rim (Y {Y:.1f}), where desk and bin are ambiguous"
    return None


def _DeskEdgeY(Points, Prior, Local: float, Footprint) -> float | None:
    """The desk's front edge as a frame shows it beside an object (module notes, DeskEdgeToleranceCm), or None where it
    sees none. Points (display, N x 3): the ring and the box's own. Footprint: the object's points' display (low, high)
    X and Y, grown DeskEdgeBandCm (its base's lowest band is at the desk's height wherever it stands). On each side of
    it, in a strip DeskEdgeStripCm wide, the points not standing above the desk (objects and the rim hide it; past its
    edge the camera sees below it: the gap, the bin, the floor, the desk's front face) are binned along Y, and that
    side's edge is the nearest of the desk points (within DeskEdgeBandCm of the desk Prior plus the measured Local
    offset) in the first run of DeskEdgeRunBins bins mostly desk, each bin's desk points DeskEdgeMinWidthCm wide or more.
    A run, not a point: the rim's back and the desk's front face cross the desk's height in a line, not an area; and a
    width, not a sliver. Both sides must show the edge, and the farther counts: an object on the desk has the desk on
    either side, while the cup holder off the desk's right end (2026-10-03/04: a jar, a tumbler, cups in it, 28-30 cm
    out) has it on one side only and stays refused."""
    X0, X1 = float(Footprint[0][0]) - DeskEdgeBandCm, float(Footprint[1][0]) + DeskEdgeBandCm
    Edges = []
    for Low, High in ((X0 - DeskEdgeStripCm, X0), (X1, X1 + DeskEdgeStripCm)):
        Strip = Points[(Points[:, 0] >= Low) & (Points[:, 0] <= High)]
        Strip = Strip[Strip[:, 2] - Prior(Strip[:, 0], Strip[:, 1]) - Local <= DeskEdgeBandCm]
        if len(Strip) < DeskEdgeRunBins * DeskEdgeMinPoints:
            continue
        Desk = np.abs(Strip[:, 2] - Prior(Strip[:, 0], Strip[:, 1]) - Local) <= DeskEdgeBandCm
        Start = math.floor(float(Strip[:, 1].min()) / DeskEdgeBinCm) * DeskEdgeBinCm
        Bins = ((Strip[:, 1] - Start) / DeskEdgeBinCm).astype(int)
        Count = np.bincount(Bins)
        OnDesk = np.bincount(Bins, weights=Desk.astype(np.float64), minlength=len(Count))
        Good = (Count >= DeskEdgeMinPoints) & (OnDesk > 0.5 * Count)
        for Index in np.nonzero(Good)[0]:
            Across = Strip[(Bins == Index) & Desk, 0]
            Good[Index] = float(Across.max() - Across.min()) >= DeskEdgeMinWidthCm
        for Index in range(len(Good) - DeskEdgeRunBins + 1):
            if Good[Index:Index + DeskEdgeRunBins].all():
                Edges.append(float(Strip[(Bins == Index) & Desk, 1].min()))
                break
    return max(Edges) if len(Edges) == 2 else None


def _RingPoints(DepthMm, Box, Intrinsics, Model, Exclude=None) -> np.ndarray:
    """Display points of the depth in a ring around a native box (the object's surroundings)."""
    Height, Width = DepthMm.shape[:2]
    U0, V0, U1, V1 = Box
    PadU, PadV = max(8, int(RingPadFraction * (U1 - U0))), max(8, int(RingPadFraction * (V1 - V0)))
    R0, R1 = max(0, U0 - PadU), min(Width, U1 + PadU)
    S0, S1 = max(0, V0 - PadV), min(Height, V1 + PadV)
    Crop = DepthMm[S0:S1, R0:R1].astype(np.float64) / 10.0
    Ring = (Crop > 0) & (Crop <= MaxDepthCm)
    Ring[V0 - S0:V1 - S0, U0 - R0:U1 - R0] = False
    if Ring.sum() < RingMinPoints:
        return np.empty((0, 3))
    Rays = RayMap(Intrinsics)[S0:S1, R0:R1][Ring]
    Points = CameraToDisplay(np.column_stack([Rays * Crop[Ring][:, None], Crop[Ring]]), Model)
    return Points[~Exclude(Points)] if Exclude is not None else Points


def _PixelRay(U: float, V: float, Intrinsics, Model) -> tuple[np.ndarray, np.ndarray]:
    """The camera centre and the ray through a native pixel, display frame (a unit-depth step, not normalized)."""
    Centre = CameraToDisplay(np.zeros(3), Model)[0]
    return Centre, CameraToDisplay(Deproject(U, V, 1.0, Intrinsics), Model)[0] - Centre


def _DeclaredUnder(Surfaces, Box, Intrinsics, Model) -> list[tuple[dict[str, Any], bool]]:
    """The declared surfaces a native box is over, highest first, each with whether it is above the desk:
    the ray through the box's bottom-centre or its centre pixel meets the surface's plane over its extent."""
    U0, V0, U1, V1 = Box
    Rays = [_PixelRay((U0 + U1 - 1) / 2.0, V1 - 1.0, Intrinsics, Model), _PixelRay((U0 + U1 - 1) / 2.0, (V0 + V1 - 1) / 2.0, Intrinsics, Model)]
    Found = []
    for Surface in sorted(Surfaces.get("declared") or [], key=lambda Item: -float(Item["TopZCm"])):
        for Centre, Direction in Rays:
            Reach = (float(Surface["TopZCm"]) - Centre[2]) / Direction[2] if abs(Direction[2]) > 1e-9 else -1.0
            Hit = Centre + Reach * Direction
            if Reach > 0 and bool(_Over(Surface, Hit[0], Hit[1], DeclaredRayMarginCm)):
                Found.append((Surface, bool(float(Surface["TopZCm"]) > float(DeskHeight(Surfaces, Hit[0], Hit[1])))))
                break
    return Found


def _Level(Points) -> bool:
    """Whether display points (N x 3, at about one height) cover an area: a level surface around an object,
    not the bands a height cuts across walls and an object's sides (lines seen from above, an L at a corner).
    Counted on a grid of LevelCellCm cells: at least LevelMinInteriorCells with all four neighbours covered."""
    if len(Points) < RingMinPoints:
        return False
    # The distinct cells first (np.unique), then the set: the same cells as a set built over every point, far faster.
    Cells = {(int(X), int(Y)) for X, Y in np.unique(np.floor(Points[:, :2] / LevelCellCm), axis=0)}
    Interior = sum(1 for X, Y in Cells if {(X - 1, Y), (X + 1, Y), (X, Y - 1), (X, Y + 1)} <= Cells)
    return Interior >= LevelMinInteriorCells


def _SurfaceLevel(Ring, Surface: dict[str, Any]) -> float:
    """The height of a declared surface as the ring over its extent measures it near the declared height
    (the dominant level 0.5 cm band within DeclaredToleranceCm), or the declared height where the ring has none."""
    Top = float(Surface["TopZCm"])
    if len(Ring):
        Over = Ring[_Over(Surface, Ring[:, 0], Ring[:, 1], DeclaredRingMarginCm)]
        Near = Over[np.abs(Over[:, 2] - Top) <= DeclaredToleranceCm]
        if len(Near) >= RingMinPoints:
            Counts, Edges = np.histogram(Near[:, 2], bins=np.arange(Top - DeclaredToleranceCm, Top + DeclaredToleranceCm + 0.25, 0.5))
            Mode = float(Edges[int(np.argmax(Counts))]) + 0.25
            Around = Near[np.abs(Near[:, 2] - Mode) <= 1.0]
            if _Level(Around):
                return float(np.median(Around[:, 2]))
    return Top


def _Surrounds(Patch, Contact, MarginCm: float = 0.5) -> bool:
    """Whether a support patch's points (display, N x 3) lie around a contact: within their 5-95% X and Y
    span. A box in front of a cup hides its lower part, and its top would read as the cup's support."""
    Low, High = np.percentile(Patch[:, :2], 5, axis=0) - MarginCm, np.percentile(Patch[:, :2], 95, axis=0) + MarginCm
    return bool(np.all(Contact >= Low) and np.all(Contact <= High))


def _CutsThrough(Component, Valid, Above) -> bool:
    """Whether the depth just under the object's bottom edge (the 4 pixels below it in each column of the
    box) mostly lies lower than the support: the support cuts through the object, it does not hold it."""
    Rows = np.arange(Component.shape[0])[:, None]
    Bottom = np.where(Component, Rows, -1).max(axis=0)
    Columns = np.nonzero(Bottom >= 0)[0]
    On = Below = 0
    for Step in range(1, 5):
        Row = Bottom[Columns] + Step
        Inside = Row < Component.shape[0]
        R, C = Row[Inside], Columns[Inside]
        Seen = Valid[R, C] & ~Component[R, C]
        On += int((Seen & (np.abs(Above[R, C]) <= UndeclaredBelowCm)).sum())
        Below += int((Seen & (Above[R, C] < -UndeclaredBelowCm)).sum())
    return Below >= ObjectMinPoints and Below > UndeclaredBelowShare * (On + Below)


def _SupportCandidates(World, Valid, Crop, Ring, Surfaces, Only=None, Camera=None, Eye=None) -> list[dict[str, Any]]:
    """Candidates where an object may stand, on a measured surface nobody declared.
    Each has the measured height and object. The surface is a level peak of
    the ring's heights (not the desk's or the bin floor's, never the room floor) that holds the object
    without cutting through it and lies around where it touches.

    With no calibrated desk in view (DeskSupport False) the desk's height is no exclusion (the old desk
    is not there; the room floor is still bounded by its cart-fixed plane), and the peaks are tried
    largest first: at the bookshelf cabinet of 2026-10-06 15:01 the cabinet top under the pill bottle
    was the lowest of five peaks around it, with 2675 of the ring's 11035 points (the others the book
    spines behind it, 260-404 points each), so a cap on the peaks tried keeps it."""
    if len(Ring) < RingMinPoints:
        return []
    Desk = DeskHeight(Surfaces, Ring[:, 0], Ring[:, 1])
    InBin = (Ring[:, 1] <= BinRimYCm) & (np.abs(Ring[:, 0]) <= BinHalfWidthCm)
    OnDesk = DeskSupport(Surfaces)
    Keep = (Ring[:, 2] >= Desk - MaxSupportDropCm) & ~(InBin & (np.abs(Ring[:, 2] - Surfaces["bin_floor_z"]) <= DeskSupportToleranceCm))
    if OnDesk:
        Keep &= np.abs(Ring[:, 2] - Desk) > DeskSupportToleranceCm
    Points = Ring[Keep]
    if len(Points) < RingMinPoints:
        return []
    # With no desk, heights along the calibrated desk's slope: the display frame's Z is not vertical, and every level
    # surface recorded (the desk, the cabinet of 2026-11-01) rises 5 degrees with Y in it. A flat level on that makes the
    # surface behind an object "above" it, and joins it to the object.
    Slope = (lambda X, Y: 0.0) if OnDesk else (lambda X, Y: DeskHeight(Surfaces, X, Y) - DeskHeight(Surfaces, 0.0, 0.0))
    Heights = Points[:, 2] - Slope(Points[:, 0], Points[:, 1])
    Counts, Edges = np.histogram(Heights, bins=np.arange(math.floor(Heights.min()), Heights.max() + 0.75, 0.5))
    Peaks = [Index for Index in range(len(Counts)) if Counts[Index] >= RingMinPoints
             and Counts[Index] >= max(Counts[max(Index - 1, 0)], Counts[min(Index + 1, len(Counts) - 1)])]
    Found = []
    # At a desk, highest first as before (its recorded measurements are unchanged); with none, largest first.
    for Index in sorted(Peaks, key=(lambda Index: -Edges[Index]) if OnDesk else (lambda Index: (-Counts[Index], -Edges[Index])))[:8]:
        Near = np.abs(Heights - (Edges[Index] + 0.25)) <= 1.0
        Patch = Points[Near]
        if not _Level(Patch):
            continue
        Level = float(np.median(Heights[Near]))
        Prior = _Flat(Level) if OnDesk else (lambda X, Y, Level=Level: Level + Slope(X, Y))
        Outcome = _MeasureOn(World, Valid, Crop, Ring, "surface", Prior, Surfaces, None, **({"Only": Only} if Only is not None else {}),
                             Camera=None if OnDesk else Camera, **({"Eye": Eye} if Eye is not None else {}))
        # At a desk the patch must lie around the contact and the footprint; with none, beside enough of its sides (SupportSides).
        if not Outcome["ok"] or (OnDesk and not _Surrounds(Patch, np.asarray(Outcome["contact_cm"]))):
            continue
        if OnDesk:
            Geometry = _MeasuredSupportGeometry(Patch, Outcome)
        else:
            # Its sides are judged on the ring and on the surface seen inside the box (beside the object), all along the slope.
            Flat = Outcome["z"] - float(Slope(*Outcome["contact_cm"]))
            Along = World[..., 2] - Slope(World[..., 0], World[..., 1])
            Geometry = _MeasuredSupportGeometry(np.column_stack([Patch[:, :2], Heights[Near]]), {**Outcome, "z": Flat}, Sides=True,
                                                Inside=World[Valid & (np.abs(Along - Flat) <= 0.35)])
            if Geometry is not None:
                Geometry.update(Name=f"measured support at Z {Outcome['z']:.1f}", TopZCm=Outcome["z"])
        if Geometry is None:
            continue
        # A wide noisy peak may occupy adjacent histogram bins; it is one plane.
        if any(abs(Item["undeclared_support_z"] - Outcome["z"]) < 1.0 for Item in Found):
            continue
        Found.append({"undeclared_support_z": Outcome["z"], "measured": Outcome, "support_geometry": Geometry})
    return Found


def _UndeclaredSupport(World, Valid, Crop, Ring, Surfaces, Only=None, Eye=None) -> dict[str, Any] | None:
    """Legacy hint: an undeclared candidate is not itself an authorized support."""
    Found = _SupportCandidates(World, Valid, Crop, Ring, Surfaces, Only, Eye=Eye)
    return Found[0] if len(Found) == 1 else None


def SupportSides(Patch, Centre, Half, Inside=None) -> list[str]:
    """The sides of a footprint (display Centre +- Half, cm) a level patch (N x 3 display points) is measured right
    beside: "-x", "+x", "-y" (toward the arm), "+y". A side's band reaches SupportSideBandCm out from the footprint's
    edge and SupportSideInsideCm under it, along the side's length; it counts with SupportSideMinPoints of the patch in it
    covering SupportSideCover of that length and SupportSideDepthCm outward (an area, not the line a wall or the object's
    own side cuts at that height). Inside (the box's points at the surface's height) counts only from SupportSideClearCm
    outside the footprint: nearer, the object's own side is level with any height."""
    Centre, Half = np.asarray(Centre, dtype=np.float64), np.asarray(Half, dtype=np.float64)
    Inside = np.empty((0, 3)) if Inside is None else np.asarray(Inside, dtype=np.float64).reshape(-1, 3)
    Sides = []
    for Axis, Sign, Name in ((0, -1, "-x"), (0, 1, "+x"), (1, -1, "-y"), (1, 1, "+y")):
        Along = 1 - Axis
        Edge = Centre[Axis] + Sign * Half[Axis]
        Low, High = Centre[Along] - Half[Along], Centre[Along] + Half[Along]
        Band = []
        for Points, Nearest in ((Patch, -SupportSideInsideCm), (Inside, SupportSideClearCm)):
            Out = Sign * (Points[:, Axis] - Edge)
            Band.append(np.column_stack([Points[:, Along], Out])[(Out >= Nearest) & (Out <= SupportSideBandCm)
                                                               & (Points[:, Along] >= Low) & (Points[:, Along] <= High)])
        Band = np.vstack(Band)
        if len(Band) < SupportSideMinPoints or float(np.percentile(Band[:, 1], 90) - np.percentile(Band[:, 1], 10)) < SupportSideDepthCm:
            continue
        Bins = max(1, int(math.ceil((High - Low) / SupportSideBinCm)))
        Covered = len(np.unique(np.clip(((Band[:, 0] - Low) / SupportSideBinCm).astype(int), 0, Bins - 1)))
        if Covered >= SupportSideCover * Bins:
            Sides.append(Name)
    return Sides


def _MeasuredSupportGeometry(Patch, Outcome, Sides: bool = False, Inside=None) -> dict[str, Any] | None:
    """Observed local extent, not an extrapolated board or a claim of empty air.

    Sides (no calibrated desk in view): a patch that does not lie around the whole footprint still holds it when it is
    measured beside SupportMinSides of its sides (SupportSides, on the patch and Inside: the surface's points inside the
    box, display N x 3); its extent is then what it measured with the footprint."""
    Level = float(Outcome["z"])
    Patch = Patch[np.abs(Patch[:, 2] - Level) <= 0.35]
    if not _Level(Patch):
        return None
    Low, High = np.percentile(Patch[:, :2], 5, axis=0), np.percentile(Patch[:, :2], 95, axis=0)
    Centre = np.array([Outcome["x"], Outcome["y"]])
    Half = np.asarray(Outcome["size_cm"]) / 2
    Beside = None
    # Both the measured footprint and its contact must be surrounded by the
    # patch. A neighbour's top beside or in front of an object is not its base.
    if np.any(Low > Centre - Half - 0.25) or np.any(High < Centre + Half + 0.25):
        if not Sides:
            return None
        # No desk: books, a wall or a neighbour against the object hide its support there (they stay solids of their
        # own); the patch beside enough of its sides holds it, and its extent takes in the footprint it holds.
        Beside = SupportSides(Patch, Centre, Half, Inside)
        # The near side alone is what a box standing in front of the object shows.
        if len(Beside) < SupportMinSides or Beside == ["-y"]:
            return None
        Low, High = np.minimum(Low, Centre - Half), np.maximum(High, Centre + Half)
    if not -20.0 <= Level <= 50.0 or np.any(High - Low < 2.0):
        return None
    Evidence = {"points": int(len(Patch)), "height_spread_cm": round(float(np.percentile(Patch[:, 2], 95) - np.percentile(Patch[:, 2], 5)), 3)}
    if Beside is not None:
        Evidence["sides"] = Beside
    return {"Name": f"measured support at Z {Level:.1f}", "Kind": "platform", "Enabled": True,
            "TopZCm": Level, "XRangeCm": np.round([Low[0], High[0]], 2).tolist(),
            "YRangeCm": np.round([Low[1], High[1]], 2).tolist(), "BoardAboveZCm": None,
            "Frame": "cart", "Source": "depth", "ObservedOnly": True, "Evidence": Evidence}


def LocalSupportGeometry(DepthMm, Box, Intrinsics, Model, Mirrored, Measured, Exclude=None):
    """Observed local support extent for a legacy desk/bin/declared measurement."""
    Native = BoxToNative(Box, DepthMm.shape[1], DepthMm.shape[0], Mirrored)
    Ring = _RingPoints(DepthMm, Native, Intrinsics, Model, Exclude)
    Patch = Ring[np.abs(Ring[:, 2] - Measured["z"]) <= 1.0]
    return _MeasuredSupportGeometry(Patch, Measured) if _Level(Patch) else None


def _DeskDiagnostics(Ring, Surfaces, Box, Intrinsics, Model) -> dict[str, Any]:
    """For the scene tripwire: where the box's bottom meets the calibrated desk, and the ring's
    dominant surface against that desk, searched well beyond the support window (+-8 cm)."""
    U0, V0, U1, V1 = Box
    Normal, Offset = Surfaces["desk"]
    Centre = CameraToDisplay(np.zeros(3), Model)[0]
    Direction = CameraToDisplay(Deproject((U0 + U1 - 1) / 2.0, V1 - 1.0, 1.0, Intrinsics), Model)[0] - Centre
    Diagnostics: dict[str, Any] = {"desk_area": False, "desk_ring_offset_cm": None}
    Along = float(Normal @ Direction)
    Reach = (Offset - float(Normal @ Centre)) / Along if abs(Along) > 1e-9 else -1.0
    if Reach > 0:
        Contact = Centre + Reach * Direction
        Diagnostics.update(nominal_contact_cm=[round(float(Contact[0]), 2), round(float(Contact[1]), 2)],
                           desk_area=bool(Contact[1] >= AmbiguousContactYCm[1]))
    if len(Ring):
        Residual = Ring[:, 2] - DeskHeight(Surfaces, Ring[:, 0], Ring[:, 1])
        Residual = Residual[np.abs(Residual) <= DeskOffsetSearchCm]
        if Residual.size >= RingMinPoints:
            Counts, Edges = np.histogram(Residual, bins=np.arange(-DeskOffsetSearchCm, DeskOffsetSearchCm + 0.25, 0.5))
            Mode = float(Edges[int(np.argmax(Counts))]) + 0.25
            Around = Residual[np.abs(Residual - Mode) <= 1.0]
            if Around.size >= RingMinPoints:
                Diagnostics["desk_ring_offset_cm"] = round(float(np.median(Around)), 2)
    return Diagnostics


def PointAtPixel(DepthMm: np.ndarray, U: float, V: float, Intrinsics: dict[str, Any], Mirrored: bool,
                 Radius: int = 3) -> dict[str, Any]:
    """Camera point at a capture pixel from the near cluster of a small window."""
    Height, Width = DepthMm.shape[:2]
    UNative, VNative = (float(Value) for Value in NativeFromCapture(U, V, Width, Mirrored))
    Iu, Iv = int(round(UNative)), int(round(VNative))
    if not (0 <= Iu < Width and 0 <= Iv < Height):
        return {"ok": False, "error": "pixel outside the depth image"}
    Window = DepthMm[max(0, Iv - Radius):Iv + Radius + 1, max(0, Iu - Radius):Iu + Radius + 1]
    Depth = ForegroundDepthCm(Window.ravel() / 10.0)
    if Depth is None:
        return {"ok": False, "error": "no depth at that pixel"}
    return {"ok": True, "depth_cm": round(Depth, 2), "native_px": [UNative, VNative],
            "camera_cm": Deproject(UNative, VNative, Depth, Intrinsics)[0].tolist()}


def FitPlane(Points: np.ndarray, Iterations: int = 300, ToleranceCm: float = 0.6, Seed: int = 0):
    """RANSAC plane (unit normal n, offset d with n.p = d) and its inlier mask."""
    Points = np.asarray(Points, dtype=np.float64)
    if len(Points) < 3:
        return None
    Rng = np.random.default_rng(Seed)
    # All hypotheses at once: a Python loop of 300 full-cloud passes held the interpreter long
    # enough in the bridge process to starve the servo feedback loop.
    Samples = Points[Rng.integers(0, len(Points), size=(Iterations, 3))]
    Normals = np.cross(Samples[:, 1] - Samples[:, 0], Samples[:, 2] - Samples[:, 0])
    Norms = np.linalg.norm(Normals, axis=1)
    Keep = Norms > 1e-9
    if not Keep.any():
        return None
    Normals = Normals[Keep] / Norms[Keep, None]
    Offsets = np.einsum("ij,ij->i", Normals, Samples[Keep, 0])
    Counts = np.zeros(len(Normals), dtype=np.int64)
    for Start in range(0, len(Normals), 64):
        Block = slice(Start, Start + 64)
        Counts[Block] = (np.abs(Points @ Normals[Block].T - Offsets[Block]) <= ToleranceCm).sum(axis=0)
    Winner = int(np.argmax(Counts))
    Best = np.abs(Points @ Normals[Winner] - Offsets[Winner]) <= ToleranceCm
    if Best.sum() < 3:
        return None
    Inlier = Points[Best]
    Centre = Inlier.mean(axis=0)
    _, _, Vt = np.linalg.svd(Inlier - Centre, full_matrices=False)  # full U would be N x N (~1 GB)
    Normal = Vt[2]
    Final = np.abs((Points - Centre) @ Normal) <= ToleranceCm
    return Normal, float(Normal @ Centre), Final


def CheckPlane(DepthMm: np.ndarray, Intrinsics: dict[str, Any], Model: dict[str, Any] | None,
               Step: int = 8) -> dict[str, Any]:
    """Dominant plane in view; with a depth calibration, its height and tilt in the AI frame."""
    Depth = DepthMm[::Step, ::Step].astype(np.float64) / 10.0
    Rays = RayMap(Intrinsics)[::Step, ::Step]
    Valid = Depth > 0
    Points = np.concatenate([Rays * Depth[..., None], Depth[..., None]], axis=-1)[Valid]
    Plane = FitPlane(Points)
    if Plane is None:
        return {"ok": False, "error": "Not enough depth in view to fit a plane."}
    Normal, Offset, Inliers = Plane
    Result: dict[str, Any] = {"ok": True, "plane_inlier_fraction": round(float(Inliers.mean()), 3),
                              "camera_distance_to_plane_cm": round(abs(Offset), 1)}
    if ModelUsesDepthCamera(Model, Intrinsics):
        World = CameraToDisplay(Points[Inliers], Model)
        Rotation, _, _ = PoseFromModel(Model)
        Up = abs(float((Rotation.T @ Normal)[2]))  # a mirror in X leaves the vertical component alone
        PlaneZ = float(np.median(World[:, 2]))
        Result.update(plane_z_cm=round(PlaneZ, 2), table_z_cm=Model.get("table_z"),
                      plane_tilt_deg=round(math.degrees(math.acos(min(1.0, Up))), 2),
                      height_error_cm=round(PlaneZ - float(Model.get("table_z", 0.0)), 2))
    return Result


# --------------------------------------------------------------------------
# Camera pose from the arm's tip tape, with metric depth and known intrinsics
# --------------------------------------------------------------------------

def Kabsch(Source: np.ndarray, Target: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Proper rotation R and translation t minimizing |R @ Source + t - Target|."""
    SourceCentre, TargetCentre = Source.mean(axis=0), Target.mean(axis=0)
    U, _, Vt = np.linalg.svd((Source - SourceCentre).T @ (Target - TargetCentre))
    Sign = np.sign(np.linalg.det(Vt.T @ U.T)) or 1.0
    Rotation = Vt.T @ np.diag([1.0, 1.0, Sign]) @ U.T
    return Rotation, TargetCentre - Rotation @ SourceCentre


def _Predict(Params, Tips, Frames, Mirror):
    Rotation, _ = cv2.Rodrigues(Params[:3])
    World = Tips + np.einsum("nij,j->ni", Frames, Params[6:9])
    if Mirror:
        World = World * MirrorVector
    return World @ Rotation.T + Params[3:6]


def _DepthSigma(Depth):
    return FitSigmaDepthBaseCm + FitSigmaDepthPerCm * np.abs(Depth)


def _FitResiduals(Params, Tips, Frames, Pixels, CameraPoints, HasDepth, Intrinsics, Mirror):
    Predicted = _Predict(Params, Tips, Frames, Mirror)
    Safe = np.where(Predicted[:, 2:3] > 1e-3, Predicted, np.array([0.0, 0.0, 1e-3]))
    Projected = Project(Safe, Intrinsics)
    Residual = [((Projected - Pixels) / FitSigmaPx).ravel()]
    Behind = np.clip(1.0 - Predicted[:, 2], 0.0, None) * 100.0
    Residual.append(Behind)
    if HasDepth.any():
        Delta = (Predicted - CameraPoints)[HasDepth]
        Sigma = np.column_stack([np.full(HasDepth.sum(), FitSigmaLateralCm), np.full(HasDepth.sum(), FitSigmaLateralCm),
                                 _DepthSigma(CameraPoints[HasDepth, 2])])
        Residual.append((Delta / Sigma).ravel())
    return np.concatenate(Residual)


def _Errors(Params, Tips, Frames, Pixels, CameraPoints, HasDepth, Intrinsics, Mirror):
    Predicted = _Predict(Params, Tips, Frames, Mirror)
    PixelErrors = np.linalg.norm(Project(Predicted, Intrinsics) - Pixels, axis=1)
    FocalMean = 0.5 * (Intrinsics["fx"] + Intrinsics["fy"])
    PixelErrorsCm = PixelErrors * np.abs(Predicted[:, 2]) / FocalMean
    DepthErrors = np.where(HasDepth, np.linalg.norm(Predicted - np.nan_to_num(CameraPoints), axis=1), np.nan)
    return PixelErrors, PixelErrorsCm, DepthErrors, Predicted


def FitDepthCamera(Tips, Frames, Pixels, CameraPoints, Intrinsics: dict[str, Any], Mirror: bool,
                   Initial: np.ndarray | None = None, MaxEvaluations: int = 400) -> dict[str, Any] | None:
    """Camera pose and tape offset from tip poses, tape pixels and depth points.

    Tips, Frames: display-frame tip positions (N x 3) and gripper frames (N x 3 x 3).
    Pixels: native tape centroids (N x 2). CameraPoints: depth-measured tape
    points in the camera frame (N x 3, NaN rows where depth was missing).
    Intrinsics stay fixed at the camera's factory values.
    """
    Tips = np.asarray(Tips, dtype=np.float64)
    Frames = np.asarray(Frames, dtype=np.float64)
    Pixels = np.asarray(Pixels, dtype=np.float64)
    CameraPoints = np.asarray(CameraPoints, dtype=np.float64)
    HasDepth = np.isfinite(CameraPoints).all(axis=1)
    if Initial is None:
        World = Tips * MirrorVector if Mirror else Tips
        if HasDepth.sum() >= 3:
            Rotation, Translation = Kabsch(World[HasDepth], CameraPoints[HasDepth])
            Rvec, _ = cv2.Rodrigues(Rotation)
            Rvec, Translation = Rvec.ravel(), Translation
        else:
            Ok, Rvec, Tvec = cv2.solvePnP(World, Pixels, CameraMatrix(Intrinsics), Distortion(Intrinsics),
                                          flags=cv2.SOLVEPNP_SQPNP)
            if not Ok:
                return None
            Rvec, Translation = Rvec.ravel(), Tvec.ravel()
        Initial = np.concatenate([Rvec, Translation, np.zeros(3)])
    Lower = np.full(9, -np.inf)
    Upper = np.full(9, np.inf)
    Lower[6:], Upper[6:] = -15.0, 15.0  # the tape sits within 15 cm of the tip
    Start = np.clip(Initial, Lower + 1e-6, Upper - 1e-6)
    Result = least_squares(_FitResiduals, Start, args=(Tips, Frames, Pixels, CameraPoints, HasDepth, Intrinsics, Mirror),
                           bounds=(Lower, Upper), method="trf", loss="soft_l1", f_scale=2.0, x_scale="jac",
                           max_nfev=MaxEvaluations)
    Params = Result.x
    PixelErrors, PixelErrorsCm, DepthErrors, Predicted = _Errors(Params, Tips, Frames, Pixels, CameraPoints, HasDepth,
                                                                 Intrinsics, Mirror)
    if (Predicted[:, 2] <= 0).any():
        return None
    return {
        "params": Params,
        "mirror": bool(Mirror),
        "rms_px": float(np.sqrt(np.mean(PixelErrors ** 2))),
        "rms_cm": float(np.sqrt(np.mean(PixelErrorsCm ** 2))),
        "depth_rms_cm": float(np.sqrt(np.nanmean(DepthErrors ** 2))) if HasDepth.any() else None,
        "pixel_errors": PixelErrors,
        "pixel_errors_cm": PixelErrorsCm,
        "depth_errors_cm": DepthErrors,
        "cost": float(Result.cost),
    }


def PoseErrors(Params, Tips, Frames, Pixels, CameraPoints, Intrinsics, Mirror):
    CameraPoints = np.asarray(CameraPoints, dtype=np.float64)
    return _Errors(np.asarray(Params, dtype=np.float64), np.asarray(Tips, dtype=np.float64),
                   np.asarray(Frames, dtype=np.float64), np.asarray(Pixels, dtype=np.float64), CameraPoints,
                   np.isfinite(CameraPoints).all(axis=1), Intrinsics, Mirror)
