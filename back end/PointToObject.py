"""Point to object: one pixel the vision model put on an object, snapped to that object's 3D shape (Clancy Quick).

POST /point_to_object (bridge_server) calls Measure. The model looks at the colour capture the app sends it: the depth
camera's native colour frame (1280 x 720, depth aligned to it), mirrored left-right when the capture was (Settings >
camera view; the Orbbec on the robot's head is not). u, v are pixels in that image; image_width/image_height name the
size the model saw when it was resized, and u, v are scaled back to the native frame.

How the snap works
------------------
1. A window around the point is deprojected with the depth (DepthGeometry.RayMap) into the display frame (the AI's
   frame that /locate's x, y, z and the IK targets use, cm).
2. Height above the table: the calibrated desk plane (CameraDrift.DisplayDeskPlane, else the flat table_z), corrected
   by the window's own table level (the mode of the heights near it), so a desk a little off the calibration still reads 0.
3. Raised pixels (HeightMinCm up to ObjectMaxHeightCm) cut wherever depth jumps between neighbours (DepthJumpCm) form
   connected regions; the region nearest the point within SnapRadiusPx is the object (it is regrown on a larger window
   when it touches the window's edge).
4. Robust stats on its points (one pixel eroded off its edge): top = 95th percentile of Z, centre X, Y = median of the
   top surface's points, size = the trimmed points' minimum-area rectangle, outline = its contour (<= MaxOutline points),
   in the request's pixels.
5. Nothing raised near the point: a flat object (paper, a banknote) is the colour region flooded from the point, if it
   is bounded inside the window; height about 0, reason "flat". Bare table floods to the window's edge: ok False.
6. A centre (or the clicked point) over the basket (DepthGeometry's bin: Y <= BinRimYCm, |X| <= BinHalfWidthCm):
   in_basket True, ok False, reason "in basket". The red-line keep-out is deliberately not applied here.
Data only: nothing here moves the arm.
"""
from __future__ import annotations

import math
import time
from typing import Any, Callable

import cv2
import numpy as np

import DepthGeometry as DG

WindowPx = 140            # half-size of the first window (native pixels)
SnapRadiusPx = 30         # the point snaps to a raised region this close (native pixels)
HeightMinCm = 0.6         # raised: this far above the (re-levelled) table; DepthGeometry uses 0.5
DepthJumpCm = 1.5         # depth step between neighbours that parts two surfaces
MinPoints = 40
MaxOutline = 40
TableSearchCm = 6.0       # the local table level is looked for this far from the calibrated plane
FlatColorTolerance = 14   # floodFill tolerance per channel (Lab)
FlatMinPx = 150
FlatMaxFraction = 0.35    # a flat region bigger than this share of the window is the table itself
MaxObjectCm = 35.0        # a region longer than this is no graspable object (a wall, a shelf, the monitor)
# SPLIT AT NECKS (2026-12-14 04:09-04:13 UTC, "stack the paper ball onto the cube": both the ball and the cube measured as
# one 10.6 x 37.8 cm region, refused "not one object"). The basket's back rim stands about 3.6 cm over the desk right in
# front of the desk's edge (display Y about 23), 1 to 2 cm in front of the cube's front face and the cup beside the ball:
# in the camera's view the rim's top strip touches both, at depths within DepthJumpCm of them, so the region grown from
# either point ran along the rim into the other. A region longer than SplitAboveCm is opened (eroded, then grown back
# inside itself) at the radii SplitRadiiCm, smallest first, and the piece under the point kept when it is the object and
# not the whole: a thin strip (the rim, a cable) or a narrow neck (the ball's contact with the cup) does not survive the
# erosion, a compact object does. Over MaxObjectCm the first piece short enough is kept; between SplitAboveCm and
# MaxObjectCm only a piece that sheds at least SplitMinShed of the region's area and is at most SplitMaxKeep of its
# length (an object with a strip attached, the cube's 21 cm at 04:13): a book or a box survives every radius whole.
SplitAboveCm = 12.0
SplitRadiiCm = (0.6, 1.0, 1.5, 2.0, 2.5)
SplitMinShed = 0.3
SplitMaxKeep = 0.75
SplitFootSlackCm = 1.0
DepthFallbackMaxS = 15.0  # a capture's depth gone from the camera's history: the newest frame, at most this much newer


def _Fail(Reason: str, **Extra: Any) -> dict[str, Any]:
    return {"ok": False, "reason": Reason, "center_cm": None, "top_z_cm": None, "size_cm": None, "outline": [],
            "in_basket": False, **Extra}


def InBasket(X: float, Y: float) -> bool:
    return Y <= DG.BinRimYCm and abs(X) <= DG.BinHalfWidthCm


def DeskPlane(Model: dict[str, Any]) -> tuple[np.ndarray, float]:
    """The calibrated desk (m.P = e, display frame), else flat at table_z."""
    try:
        import CameraDrift
        Plane = CameraDrift.DisplayDeskPlane(Model)
    except Exception:
        Plane = None
    if Plane is not None:
        return np.asarray(Plane[0], dtype=np.float64), float(Plane[1])
    return np.array([0.0, 0.0, 1.0]), float(Model.get("table_z", 0.0))


def _Window(DepthMm, Intrinsics, Model, U: int, V: int, Half: int):
    Height, Width = DepthMm.shape[:2]
    U0, U1 = max(0, U - Half), min(Width, U + Half + 1)
    V0, V1 = max(0, V - Half), min(Height, V + Half + 1)
    Rays = DG.RayMap(Intrinsics)[V0:V1, U0:U1]
    DepthCm = DepthMm[V0:V1, U0:U1].astype(np.float32) / 10.0
    Valid = (DepthCm > 0) & (DepthCm < DG.MaxDepthCm)
    Camera = np.concatenate([Rays * DepthCm[..., None], DepthCm[..., None]], axis=-1).reshape(-1, 3)
    World = DG.CameraToDisplay(Camera, Model).reshape(V1 - V0, U1 - U0, 3)
    return (U0, V0, U1, V1), DepthCm, Valid, World


def _HeightAbove(World, Valid, Plane) -> tuple[np.ndarray, float | None]:
    """Height above the table, re-levelled by the window's own table (mode of heights near the plane)."""
    Normal, Offset = Plane
    Desk = (Offset - Normal[0] * World[..., 0] - Normal[1] * World[..., 1]) / Normal[2]
    Height = World[..., 2] - Desk
    Near = Height[Valid & (np.abs(Height) <= TableSearchCm)]
    Level = None
    if Near.size >= 200:
        Counts, Edges = np.histogram(Near, bins=np.arange(-TableSearchCm, TableSearchCm + 0.5, 0.5))
        Peak = int(np.argmax(Counts))
        Band = Near[(Near >= Edges[Peak] - 0.5) & (Near <= Edges[Peak + 1] + 0.5)]
        Level = float(np.median(Band))
        Height = Height - Level
    return Height, Level


def _Regions(DepthCm, Valid, Height, Excluded):
    Raised = Valid & (Height >= HeightMinCm) & (Height <= DG.ObjectMaxHeightCm) & ~Excluded
    Jump = np.zeros_like(Raised)
    Dx = np.abs(np.diff(DepthCm, axis=1)) > DepthJumpCm
    Dy = np.abs(np.diff(DepthCm, axis=0)) > DepthJumpCm
    # Part at the farther pixel of each step, so the nearer surface keeps its edge.
    Jump[:, 1:] |= Dx & (DepthCm[:, 1:] > DepthCm[:, :-1])
    Jump[:, :-1] |= Dx & (DepthCm[:, :-1] > DepthCm[:, 1:])
    Jump[1:, :] |= Dy & (DepthCm[1:, :] > DepthCm[:-1, :])
    Jump[:-1, :] |= Dy & (DepthCm[:-1, :] > DepthCm[1:, :])
    Mask = (Raised & ~Jump).astype(np.uint8)
    Mask = cv2.morphologyEx(Mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    Count, Labels, Stats, _ = cv2.connectedComponentsWithStats(Mask, connectivity=8)
    return Count, Labels, Stats


def _Nearest(Labels, Stats, Pu: int, Pv: int, Radius: int) -> int | None:
    H, W = Labels.shape
    V0, V1, U0, U1 = max(0, Pv - Radius), min(H, Pv + Radius + 1), max(0, Pu - Radius), min(W, Pu + Radius + 1)
    Patch = Labels[V0:V1, U0:U1]
    Vs, Us = np.nonzero(Patch)
    if not len(Vs):
        return None
    Distance = (Vs + V0 - Pv) ** 2 + (Us + U0 - Pu) ** 2
    Order = np.argsort(Distance)
    for Index in Order:
        if Distance[Index] > Radius ** 2:
            break
        Label = int(Patch[Vs[Index], Us[Index]])
        if Stats[Label, cv2.CC_STAT_AREA] >= MinPoints:
            return Label
    return None


def _Split(Mask: np.ndarray, World: np.ndarray, DepthCm: np.ndarray, Lu: int, Lv: int, Fx: float,
           Radius: int, Valid: np.ndarray | None = None) -> tuple[np.ndarray, float] | None:
    """SPLIT AT NECKS (module constants): (the piece of Mask under the point, the radius in cm it was opened at), or
    None when the region stays as it is. Valid (the pixels with depth): the region's holes of no depth (the camera's
    shadow on the object: 2026-12-14 the paper ball's left side read no depth in patches) are filled before the erosion,
    so the object's shape survives it whole; they never join anything (only holes the closing closes are filled) and
    never count as points (the piece is returned without them)."""
    Area = int(Mask.sum())
    _, Length, _ = _Footprint(World[Mask][:, :2])
    if Length <= SplitAboveCm or Area < MinPoints:
        return None
    Depths = DepthCm[Mask]
    Depth = float(np.median(Depths[Depths > 0])) if np.any(Depths > 0) else 50.0
    for Cm in SplitRadiiCm:
        R = int(round(Cm * Fx / max(Depth, 1.0)))
        if R < 1:
            continue
        Kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * R + 1, 2 * R + 1))
        Shape = Mask
        if Valid is not None:
            Shape = Mask | (cv2.morphologyEx(Mask.astype(np.uint8), cv2.MORPH_CLOSE, Kernel).astype(bool) & ~Valid)
        Core = cv2.erode(Shape.astype(np.uint8), Kernel)
        Count, Labels, Stats, _ = cv2.connectedComponentsWithStats(Core, connectivity=8)
        if Count <= 1:
            break  # nothing survives this radius: no larger one will keep more
        Label = _Nearest(Labels, Stats, Lu, Lv, Radius + R)
        if Label is None:
            continue
        Piece = cv2.dilate((Labels == Label).astype(np.uint8), Kernel).astype(bool) & Mask
        Kept = int(Piece.sum())
        if Kept < MinPoints or Kept >= Area:
            continue
        _, PieceLength, _ = _Footprint(World[Piece][:, :2])
        if Length > MaxObjectCm:
            if PieceLength <= MaxObjectCm:
                return Piece, Cm
        elif Kept <= (1 - SplitMinShed) * Area and PieceLength <= SplitMaxKeep * Length:
            return Piece, Cm
    return None


def _UnderTop(Xy: np.ndarray, TopXy: np.ndarray) -> np.ndarray | None:
    """Which of Xy (cm) lie under the top face's minimum-area rectangle (TopXy) grown by SplitFootSlackCm; None when
    that leaves fewer than MinPoints."""
    if len(TopXy) < 3:
        return None
    (Cx, Cy), (A, B), Angle = cv2.minAreaRect(TopXy.astype(np.float32))
    T = math.radians(Angle)
    D = Xy - np.array([Cx, Cy])
    Along = D @ np.array([math.cos(T), math.sin(T)])
    Across = D @ np.array([-math.sin(T), math.cos(T)])
    Inside = (np.abs(Along) <= A / 2 + SplitFootSlackCm) & (np.abs(Across) <= B / 2 + SplitFootSlackCm)
    return Inside if Inside.sum() >= MinPoints else None


def _Outline(Mask: np.ndarray, Offset, ToRequest: Callable) -> list[list[int]]:
    Contours, _ = cv2.findContours(Mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not Contours:
        return []
    Contour = max(Contours, key=cv2.contourArea)
    Epsilon = 1.0
    Poly = cv2.approxPolyDP(Contour, Epsilon, True)
    while len(Poly) > MaxOutline:
        Epsilon *= 1.5
        Poly = cv2.approxPolyDP(Contour, Epsilon, True)
    return [list(ToRequest(int(P[0][0]) + Offset[0], int(P[0][1]) + Offset[1])) for P in Poly]


def _Footprint(Xy: np.ndarray) -> tuple[float, float, float]:
    """(width, length, yaw deg) of the trimmed points' minimum-area rectangle (width <= length)."""
    if len(Xy) >= 20:
        Low, High = np.percentile(Xy, 3, axis=0), np.percentile(Xy, 97, axis=0)
        Xy = Xy[np.all((Xy >= Low) & (Xy <= High), axis=1)]
    (_, _), (A, B), Angle = cv2.minAreaRect(Xy.astype(np.float32))
    if A > B:
        A, B, Angle = B, A, Angle + 90.0
    return float(A), float(B), float(((Angle + 90.0) % 180.0) - 90.0)


def Measure(DepthMm: np.ndarray, Intrinsics: dict[str, Any], Model: dict[str, Any], U: float, V: float,
            ImageWidth: float | None = None, ImageHeight: float | None = None, Mirrored: bool = False,
            Bgr: np.ndarray | None = None, Exclude: Callable | None = None) -> dict[str, Any]:
    """The object under the model's point (module notes). DepthMm is the native depth frame aligned to the colour
    frame; Bgr that colour frame (native, unmirrored), for the flat fallback; Exclude a display-points mask of the
    robot (SceneGeometry.RobotMask), whose points are never the object."""
    Started = time.perf_counter()
    Height, Width = DepthMm.shape[:2]
    Sx = Width / float(ImageWidth) if ImageWidth else 1.0
    Sy = Height / float(ImageHeight) if ImageHeight else 1.0
    Nu, Nv = float(U) * Sx, float(V) * Sy
    if Mirrored:
        Nu = Width - 1 - Nu
    Pu, Pv = int(round(Nu)), int(round(Nv))
    if not (0 <= Pu < Width and 0 <= Pv < Height):
        return _Fail(f"point ({U}, {V}) is outside the {ImageWidth or Width} x {ImageHeight or Height} image")

    def ToRequest(Nu_: int, Nv_: int) -> tuple[int, int]:
        Uu = (Width - 1 - Nu_) if Mirrored else Nu_
        return int(round(Uu / Sx)), int(round(Nv_ / Sy))

    Plane = DeskPlane(Model)
    Half = WindowPx
    Radius = max(4, int(round(SnapRadiusPx * max(Width, Height) / 1280.0)))
    for Attempt in range(3):
        Box, DepthCm, Valid, World = _Window(DepthMm, Intrinsics, Model, Pu, Pv, Half)
        U0, V0, U1, V1 = Box
        Lu, Lv = Pu - U0, Pv - V0
        # The clicked pixel's own point (the nearest valid depth around it) says whether it is over the basket.
        if Attempt == 0:
            Ys, Xs = np.nonzero(Valid[max(0, Lv - 6):Lv + 7, max(0, Lu - 6):Lu + 7])
            if len(Ys):
                Near = World[max(0, Lv - 6):Lv + 7, max(0, Lu - 6):Lu + 7][Ys, Xs]
                Px, Py = float(np.median(Near[:, 0])), float(np.median(Near[:, 1]))
                if InBasket(Px, Py):
                    return {**_Fail("in basket"), "in_basket": True, "center_cm": {"x": round(Px, 2), "y": round(Py, 2),
                            "z": round(float(np.median(Near[:, 2])), 2)}, "elapsed_ms": round((time.perf_counter() - Started) * 1000, 1)}
        HeightCm, Level = _HeightAbove(World, Valid, Plane)
        Flat = World.reshape(-1, 3)
        Excluded = np.zeros(Valid.shape, dtype=bool)
        if Exclude is not None:
            Excluded[Valid] = np.asarray(Exclude(World[Valid]), dtype=bool)
        Count, Labels, Stats = _Regions(DepthCm, Valid, HeightCm, Excluded)
        Label = _Nearest(Labels, Stats, Lu, Lv, Radius)
        if Label is None:
            break
        L, T, Wd, Ht = (Stats[Label, K] for K in (cv2.CC_STAT_LEFT, cv2.CC_STAT_TOP, cv2.CC_STAT_WIDTH, cv2.CC_STAT_HEIGHT))
        Touches = (L == 0 and U0 > 0) or (T == 0 and V0 > 0) or (L + Wd >= U1 - U0 and U1 < Width) or (T + Ht >= V1 - V0 and V1 < Height)
        if not Touches or Attempt == 2:
            break
        Half *= 2
    if Label is None:
        Result = _FlatRegion(Bgr, World, Valid, HeightCm, Box, Lu, Lv, ToRequest)
        Result["elapsed_ms"] = round((time.perf_counter() - Started) * 1000, 1)
        Result["point_used"] = [int(round(U)), int(round(V))]
        return Result
    Mask = Labels == Label
    Split = _Split(Mask, World, DepthCm, Lu, Lv, float(Intrinsics.get("fx") or 600.0), Radius, Valid)
    SplitCm = None
    if Split is not None:
        Mask, SplitCm = Split
    Eroded = cv2.erode(Mask.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
    Use = Eroded if Eroded.sum() >= MinPoints else Mask
    Points, Heights = World[Use], HeightCm[Use]
    TopZ = float(np.percentile(Points[:, 2], 95))
    TopH = float(np.percentile(Heights, 95))
    TopBand = Heights >= TopH - max(0.5, 0.3 * TopH)
    Cx, Cy = (float(np.median(Points[TopBand, K])) for K in (0, 1))
    SupportZ = TopZ - TopH
    if SplitCm is not None:
        # A piece split off a larger region may keep a little of what it was split from at its foot (the rim strip
        # below the cube's front face, 2026-12-14): its footprint is the points under its top face's rectangle grown
        # by SplitFootSlackCm (an object's sides stand under its top), the whole piece when that leaves too few.
        Under = _UnderTop(World[Mask][:, :2], Points[TopBand][:, :2])
        if Under is not None:
            Mask = Mask.copy()
            Mask[Mask] = Under
    WidthCm, LengthCm, Yaw = _Footprint(World[Mask][:, :2])  # the whole region: erosion would shrink it
    # The pixel of the region nearest the model's point: where it snapped to.
    Vs, Us = np.nonzero(Mask)
    Nearest = int(np.argmin((Us - Lu) ** 2 + (Vs - Lv) ** 2))
    Snapped = ToRequest(int(Us[Nearest]) + U0, int(Vs[Nearest]) + V0)
    Basket = InBasket(Cx, Cy)
    TooBig = LengthCm > MaxObjectCm
    return {"ok": not (Basket or TooBig),
            "reason": "in basket" if Basket else (f"region {LengthCm:.0f} cm long: not one object" if TooBig else "raised"),
            "point_used": [int(round(U)), int(round(V))], "snapped_px": list(Snapped),
            "center_cm": {"x": round(Cx, 2), "y": round(Cy, 2), "z": round((TopZ + SupportZ) / 2, 2)},
            "top_z_cm": round(TopZ, 2), "support_z_cm": round(SupportZ, 2),
            "size_cm": {"width": round(WidthCm, 2), "length": round(LengthCm, 2), "height": round(TopH, 2)},
            "yaw_deg": round(Yaw, 1), "points": int(Use.sum()),
            "outline": _Outline(Mask, (U0, V0), ToRequest), "in_basket": Basket,
            "table_level_cm": None if Level is None else round(Level, 2), "split_cm": SplitCm,
            "elapsed_ms": round((time.perf_counter() - Started) * 1000, 1)}


def _FlatRegion(Bgr, World, Valid, HeightCm, Box, Lu: int, Lv: int, ToRequest) -> dict[str, Any]:
    """Nothing raised near the point: a flat object is the bounded colour region flooded from it (module notes 5)."""
    if Bgr is None:
        return _Fail("nothing raised above the table near the point (no colour frame for a flat object)")
    U0, V0, U1, V1 = Box
    Crop = cv2.cvtColor(cv2.GaussianBlur(Bgr[V0:V1, U0:U1], (5, 5), 0), cv2.COLOR_BGR2LAB)
    Flood = np.zeros((Crop.shape[0] + 2, Crop.shape[1] + 2), np.uint8)
    Tol = (FlatColorTolerance,) * 3
    cv2.floodFill(Crop, Flood, (int(Lu), int(Lv)), (0, 0, 0), Tol, Tol,
                  4 | cv2.FLOODFILL_MASK_ONLY | cv2.FLOODFILL_FIXED_RANGE | (255 << 8))
    Region = Flood[1:-1, 1:-1] > 0
    Area = int(Region.sum())
    Edge = Region[0, :].any() or Region[-1, :].any() or Region[:, 0].any() or Region[:, -1].any()
    if Area < FlatMinPx or Edge or Area > FlatMaxFraction * Region.size:
        return _Fail("nothing raised above the table near the point, and no bounded flat object there (bare table?)")
    Use = Region & Valid & (np.abs(HeightCm) <= 3.0)
    if Use.sum() < MinPoints:
        return _Fail("flat region has too little depth")
    Points = World[Use]
    WidthCm, LengthCm, Yaw = _Footprint(Points[:, :2])
    Cx, Cy, Cz = (float(np.median(Points[:, K])) for K in range(3))
    Basket = InBasket(Cx, Cy)
    return {"ok": not Basket, "reason": "in basket" if Basket else "flat",
            "center_cm": {"x": round(Cx, 2), "y": round(Cy, 2), "z": round(Cz, 2)}, "top_z_cm": round(Cz, 2),
            "size_cm": {"width": round(WidthCm, 2), "length": round(LengthCm, 2), "height": 0.0}, "yaw_deg": round(Yaw, 1),
            "points": int(Use.sum()), "outline": _Outline(Region, (U0, V0), ToRequest), "in_basket": Basket}


def _Number(Value: Any) -> float | None:
    return float(Value) if isinstance(Value, (int, float)) and not isinstance(Value, bool) and math.isfinite(Value) else None


def Handle(Payload: dict[str, Any], Camera: Any, Model: dict[str, Any] | None, ArmPose: Callable | None = None) -> dict[str, Any]:
    """POST /point_to_object: {"u", "v", "arm"?: "right", "seq"?: the capture's depth frame (X-Frame-Seq; default the
    newest), "mirrored"?: bool, "image_width"?, "image_height"?: the size the model saw}. Camera is the bridge's
    OrbbecCamera.DepthCamera; ArmPose(frame time) the arm's capture pose (bridge controller.CaptureArmPose), whose
    links are masked out. Data only: nothing moves."""
    Payload = Payload if isinstance(Payload, dict) else {}
    U, V = _Number(Payload.get("u")), _Number(Payload.get("v"))
    if U is None or V is None:
        return {**_Fail("u and v must be numbers (pixels in the image the model saw)"), "point_used": None, "frame_time": None}
    Arm = str(Payload.get("arm") or "right").lower()
    Size = [_Number(Payload.get("image_width")), _Number(Payload.get("image_height"))]
    if (Size[0] is None) != (Size[1] is None) or any(S is not None and S <= 0 for S in Size):
        return {**_Fail("image_width and image_height go together, both positive"), "point_used": [U, V], "frame_time": None}
    Intrinsics = Camera.Intrinsics()
    if not DG.ModelUsesDepthCamera(Model, Intrinsics):
        return {**_Fail("the depth camera is not streaming or not calibrated"), "point_used": [U, V], "frame_time": None}
    Seq = Payload.get("seq")
    Seq = int(Seq) if isinstance(Seq, (int, float)) and not isinstance(Seq, bool) and Seq > 0 else None
    Pin = Camera.Depth(Seq)
    Fallback = None
    if Pin is None and Seq is not None:
        # THE CAPTURE'S DEPTH IS GONE (2026-12-14: 9 of 40 measures read "no depth frame for capture N"): the camera keeps
        # about 1.5 s of depth (OrbbecCamera.HistoryFrames) and Qwen's look takes 1 to 4 s. Nothing moves the arm between
        # a look and its measure, so the newest depth frame (DepthFallbackMaxS at most after the capture) stands in for it.
        Newest = Camera.Depth(None)
        if Newest is not None and Newest["seq"] > Seq and _Age(Camera, Newest, Seq) <= DepthFallbackMaxS:
            Pin, Fallback = Newest, Seq
    if Pin is None:
        return {**_Fail("no depth frame" + (f" for capture {Seq}" if Seq else "")), "point_used": [U, V], "frame_time": None}
    Jpeg = Camera.Jpeg(Pin["seq"])
    Bgr = cv2.imdecode(np.frombuffer(Jpeg, np.uint8), cv2.IMREAD_COLOR) if Jpeg else None
    Exclude = None
    if ArmPose is not None:
        try:
            import SceneGeometry
            Pose = ArmPose(Pin["time"])
            if Pose and Pose.get("ok") and Pose.get("joints"):
                Exclude = SceneGeometry.RobotMask(Pose["joints"], Pose.get("link_boxes"))
        except Exception as Exc:  # the mask only helps; a point is still measured without it
            print(f"[point_to_object] no arm mask: {type(Exc).__name__}: {Exc}", flush=True)
    Result = Measure(Pin["depth_mm"], Intrinsics, Model, U, V, Size[0], Size[1], bool(Payload.get("mirrored", False)),
                     Bgr, Exclude)
    Result.setdefault("point_used", [int(round(U)), int(round(V))])
    Result.update({"frame_time": Pin["time"], "seq": Pin["seq"], "arm": Arm, "frame": "display"})
    if Fallback is not None:
        Result["depth_fallback_from_seq"] = Fallback
    return Result


def _Age(Camera: Any, Newest: dict[str, Any], Seq: int) -> float:
    """How much newer the newest depth frame is than capture Seq: from the frame rate (the capture's own time has left
    the history with it)."""
    Fps = None
    try:
        Fps = float((Camera.Status() or {}).get("fps") or 0) or None
    except Exception:
        Fps = None
    return (Newest["seq"] - Seq) / (Fps or 15.0)
