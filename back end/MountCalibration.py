"""Where the left arm really stands relative to the right one, from touches (the bottle demo's calibration step), no hardware.

The left arm's mount is the CAD's (CollisionModel.json Mounts "Left", the right's mirror image) until measured. The demo
puts the left jaws on a cap the right arm holds, so a centimetre matters: it refuses to run until this calibration fits.
The measurement: the right arm holds still with its tip at a point it knows (its forward kinematics, right frame), the
left arm's tip is jogged until it touches that point, and both tips are recorded (the left one in its own frame). Three
or more touches spread over the work area, a few cm apart, give the left mount's true offset (3 numbers) and its turn about
the vertical (one angle) from the nominal one: Fit.

Fit's model: Left = Rz(Yaw) @ (Right + MountShift) + Offset, all in cm, Yaw in degrees, solved by least squares (2D
Procrustes in x, y; the mean in z). Usable (Usable) when its residual and its departures from the CAD mount are small.
"""
from __future__ import annotations

import math
from typing import Any

import numpy as np

MinTouches = 3
MinSpreadCm = 6.0       # the touches must span at least this much in x or y, or the turn is not measured
# Rms of the touches about the fit. Aaran, 2026-11-18: hand-held touches are "never gonna be exact, accept it" (his
# best was 1.40 cm): past WarnResidualCm the fit saves with a warning; only past MaxResidualCm (a touch clearly wrong)
# is it refused.
WarnResidualCm = 0.8
MaxResidualCm = 2.0
MaxOffsetCm = 3.0       # a mount further than this from the CAD's is a different build: check it, do not fit it
MaxYawDegrees = 6.0


def Fit(Touches: list[dict[str, Any]], NominalShift: np.ndarray) -> dict[str, Any]:
    """Touches: [{"right": [x, y, z] (right frame), "left": [x, y, z] (left frame)}]. Returns {"ok", "yaw_deg",
    "offset_cm", "rms_cm", "max_cm", "count", "problem"}."""
    Out: dict[str, Any] = {"ok": False, "count": len(Touches), "problem": None}
    if len(Touches) < MinTouches:
        Out["problem"] = f"{len(Touches)} touches: at least {MinTouches} are needed"
        return Out
    Right = np.array([Each["right"] for Each in Touches], dtype=float) + np.asarray(NominalShift, dtype=float)
    Left = np.array([Each["left"] for Each in Touches], dtype=float)
    if float(np.max(np.ptp(Right[:, :2], axis=0))) < MinSpreadCm:
        Out["problem"] = f"the touches span under {MinSpreadCm:g} cm: spread them over the work area"
        return Out
    A, B = Right[:, :2] - Right[:, :2].mean(axis=0), Left[:, :2] - Left[:, :2].mean(axis=0)
    Yaw = math.atan2(float(np.sum(A[:, 0] * B[:, 1] - A[:, 1] * B[:, 0])), float(np.sum(A[:, 0] * B[:, 0] + A[:, 1] * B[:, 1])))
    Rotation = np.array([[math.cos(Yaw), -math.sin(Yaw), 0.0], [math.sin(Yaw), math.cos(Yaw), 0.0], [0.0, 0.0, 1.0]])
    Offset = (Left - Right @ Rotation.T).mean(axis=0)
    Errors = np.linalg.norm(Left - (Right @ Rotation.T + Offset), axis=1)
    Out.update(yaw_deg=math.degrees(Yaw), offset_cm=Offset.tolist(), rms_cm=float(np.sqrt(np.mean(Errors ** 2))),
               max_cm=float(Errors.max()))
    Out["problem"] = Problem(Out)
    Out["ok"] = Out["problem"] is None
    Out["warning"] = (f"the touches disagree by {Out['rms_cm']:.2f} cm rms (best under {WarnResidualCm:g}): the bottle demo "
                      "may miss by about that much" if Out["ok"] and Out["rms_cm"] > WarnResidualCm else None)
    return Out


def Problem(Result: dict[str, Any]) -> str | None:
    """Why a fit is not usable for the demo, or None."""
    if Result["rms_cm"] > MaxResidualCm:
        return f"the touches disagree by {Result['rms_cm']:.2f} cm rms (at most {MaxResidualCm:g}): touch again, more carefully"
    if float(np.linalg.norm(Result["offset_cm"])) > MaxOffsetCm or abs(Result["yaw_deg"]) > MaxYawDegrees:
        return (f"the left arm stands {float(np.linalg.norm(Result['offset_cm'])):.1f} cm and {Result['yaw_deg']:.1f} deg from "
                "the CAD's left mount: check how it is mounted before the demo")
    return None


def Apply(Result: dict[str, Any], RightPoint, NominalShift) -> np.ndarray:
    """A right-frame point in the left frame, through the fitted mount."""
    Yaw = math.radians(Result["yaw_deg"])
    Rotation = np.array([[math.cos(Yaw), -math.sin(Yaw), 0.0], [math.sin(Yaw), math.cos(Yaw), 0.0], [0.0, 0.0, 1.0]])
    return Rotation @ (np.asarray(RightPoint, dtype=float) + np.asarray(NominalShift, dtype=float)) + np.asarray(Result["offset_cm"])
