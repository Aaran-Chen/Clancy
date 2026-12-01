"""The reward for tuning a pointing model by reinforcement (GRPO), from depth and automatic outcomes only.

No person scores anything (training/README.md, step 4). For one model reply to one example (an ExportPointingSft row,
or an open dataset row), the reward adds:
  format    the strict JSON the Qwen + Spatial stage reads (SpatialGrounding.ParseReply), else the whole reward is -1
  presence  +1 for a point when the object is there, or for null when it is not (absent rows); -1 otherwise
  on_object +1 when the point lies on the object: inside its depth mask (the pixels in its measured box that stand
            above the surface around it, ObjectMask), or inside the box when there is no depth
  distance  up to -1 as the point moves away from the object's centre: by the 3D distance in cm through the recorded
            depth (DistanceScaleCm for -1), else by the image distance (PixelScale of the image's width for -1)
  grasp     +0.25 when the grasp spot also lies on the object
The row's tier weights it (TierWeights): a label a strong automatic success confirmed counts most, the locator's own
labels least. Pure Python and NumPy: TRL's GRPOTrainer (or any GRPO trainer) calls Score through a small adapter.
"""

from __future__ import annotations

import json
import math
from typing import Any

import numpy as np

import ClancyData

import SpatialGrounding  # noqa: E402

DistanceScaleCm = 10.0
PixelScale = 0.1
MaskStandCm = 1.0
PadFraction = 0.15
TierWeights = {"verified_success": 1.0, "task_match_depth": 0.8, "self_label": 0.5, "absent_by_locator": 0.3}


def ObjectMask(DepthMm: np.ndarray, Box: list[float], Mirrored: bool) -> np.ndarray:
    """The object's pixels inside its measured box (capture coordinates 0..1): those nearer the camera than the surface
    around the box (the median of a ring just outside it) by MaskStandCm or more. Shaped like the capture (mirrored
    back if it was)."""
    Height, Width = DepthMm.shape[:2]
    X1, Y1, X2, Y2 = Box
    if Mirrored:
        X1, X2 = 1 - X2, 1 - X1
    U0, U1 = int(max(0, math.floor(X1 * Width))), int(min(Width, math.ceil(X2 * Width)))
    V0, V1 = int(max(0, math.floor(Y1 * Height))), int(min(Height, math.ceil(Y2 * Height)))
    Mask = np.zeros((Height, Width), dtype=bool)
    if U1 - U0 < 3 or V1 - V0 < 3:
        return Mask
    Region = DepthMm[V0:V1, U0:U1].astype(np.float64)
    # The surface: a ring just outside the box (the box hugs the object; the locator pads the same way, 15%).
    PadU, PadV = max(6, int((U1 - U0) * PadFraction)), max(6, int((V1 - V0) * PadFraction))
    A0, A1, B0, B1 = max(0, U0 - PadU), min(Width, U1 + PadU), max(0, V0 - PadV), min(Height, V1 + PadV)
    Ring = DepthMm[B0:B1, A0:A1].astype(np.float64).copy()
    Ring[V0 - B0:V1 - B0, U0 - A0:U1 - A0] = 0
    Border = Ring[Ring > 0]
    if not Border.size:
        return Mask
    Surface = float(np.median(Border))
    Mask[V0:V1, U0:U1] = (Region > 0) & (Region <= Surface - MaskStandCm * 10)
    return Mask[:, ::-1] if Mirrored else Mask


def _OnObject(Grid: list[float], Row: dict[str, Any], Mask: np.ndarray | None) -> bool:
    Box = Row.get("box")
    if Mask is not None and Mask.any():
        Height, Width = Mask.shape
        U, V = int(min(Width - 1, Grid[0] / 1000 * Width)), int(min(Height - 1, Grid[1] / 1000 * Height))
        return bool(Mask[V, U])
    return bool(Box) and Box[0] * 1000 <= Grid[0] <= Box[2] * 1000 and Box[1] * 1000 <= Grid[1] <= Box[3] * 1000


def Score(Reply: str, Row: dict[str, Any], DepthMm: np.ndarray | None = None,
          Intrinsics: dict[str, Any] | None = None) -> dict[str, Any]:
    """The reward for Reply on Row (module notes): {"reward", "weight", "parts", "error"?}."""
    Weight = TierWeights.get(Row.get("tier"), 0.5)
    try:
        Parsed = SpatialGrounding.ParseReply(Reply)
    except SpatialGrounding.ReplyError as Exc:
        return {"reward": -1.0, "weight": Weight, "parts": {"format": -1.0}, "error": str(Exc)}
    Parts: dict[str, float] = {"format": 0.2}
    Target, Expected = Parsed["target"], Row.get("point")
    if Expected is None:
        Parts["presence"] = 1.0 if Target is None else -1.0
        return {"reward": round(sum(Parts.values()), 4), "weight": Weight, "parts": Parts}
    if Target is None:
        Parts["presence"] = -1.0
        return {"reward": round(sum(Parts.values()), 4), "weight": Weight, "parts": Parts}
    Parts["presence"] = 1.0
    Mask = ObjectMask(DepthMm, Row["box"], bool(Row.get("mirrored"))) if DepthMm is not None and Row.get("box") else None
    Parts["on_object"] = 1.0 if _OnObject(Target["grid"], Row, Mask) else 0.0
    Distance = None
    if DepthMm is not None and Intrinsics is not None:
        Got = _LiftArray(DepthMm, Target["grid"], bool(Row.get("mirrored")), Intrinsics)
        Want = _LiftArray(DepthMm, Expected, bool(Row.get("mirrored")), Intrinsics)
        if Got is not None and Want is not None:
            Distance = float(np.linalg.norm(np.array(Got) - np.array(Want)))
            Parts["distance"] = -min(1.0, Distance / DistanceScaleCm)
    if "distance" not in Parts:
        Pixels = math.hypot(Target["grid"][0] - Expected[0], Target["grid"][1] - Expected[1]) / 1000
        Parts["distance"] = -min(1.0, Pixels / PixelScale)
    if Parsed["grasp"] is not None and _OnObject(Parsed["grasp"]["grid"], Row, Mask):
        Parts["grasp"] = 0.25
    Result = {"reward": round(sum(Parts.values()), 4), "weight": Weight, "parts": Parts}
    if Distance is not None:
        Result["distance_cm"] = round(Distance, 2)
    return Result


def _LiftArray(DepthMm: np.ndarray, Grid: list[float], Mirrored: bool, Intrinsics: dict[str, Any]) -> list[float] | None:
    import DepthGeometry
    Height, Width = DepthMm.shape[:2]
    Sx, Sy = Width / float(Intrinsics.get("width") or Width), Height / float(Intrinsics.get("height") or Height)
    Scaled = {**Intrinsics, "fx": Intrinsics["fx"] * Sx, "cx": Intrinsics["cx"] * Sx, "fy": Intrinsics["fy"] * Sy, "cy": Intrinsics["cy"] * Sy}
    Result = DepthGeometry.PointAtPixel(DepthMm, min(Grid[0] / 1000 * Width, Width - 0.5), min(Grid[1] / 1000 * Height, Height - 0.5), Scaled, Mirrored)
    return Result["camera_cm"] if Result.get("ok") else None


def TrlReward(prompts: list[Any], completions: list[Any], **Columns: Any) -> list[float]:
    """The adapter for TRL's GRPOTrainer reward_funcs, which passes the prompts, the completions and every other
    dataset column as a list (point, box, tier, depth_file, mirrored): each completion's weighted reward, with the
    row's recorded depth when it has one. (Names as TRL passes them; unverified until trl is installed.)"""
    import cv2
    Out = []
    Intrinsics = ClancyData.Intrinsics()
    Rows = [{Key: Values[Index] for Key, Values in Columns.items() if isinstance(Values, list) and len(Values) == len(completions)}
            for Index in range(len(completions))]
    for Completion, Row in zip(completions, Rows):
        Text = Completion if isinstance(Completion, str) else (Completion[-1].get("content") if Completion else "")
        Depth = cv2.imread(Row["depth_file"], cv2.IMREAD_UNCHANGED) if Row.get("depth_file") else None
        Result = Score(Text if isinstance(Text, str) else json.dumps(Text), Row, Depth, Intrinsics)
        Out.append(Result["reward"] * Result["weight"])
    return Out
