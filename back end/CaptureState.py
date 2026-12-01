"""Where every arm was when a workspace photo was taken: one sidecar JSON beside each capture.

The bridge archives every frame the AI sees as captures/<date>/HHMMSS_mmm_<kind>.jpg (POST /captures). Until 2026-11-18
that was the pixels alone: where the gripper's tool point was lived only in the prompt's text ("The arm is currently
at: X ..."), so training could not ask gripper-relative questions of a frame ("is the object left of the gripper?")
without parsing prose. Now HHMMSS_mmm_<kind>.json beside it says, for every arm the bridge drives:

  joints_raw          each joint's encoder reading at the capture: the page's own reading taken with the frame
                      ("joints_from": "page") for the arm the page drives, else the bridge's when it saved it ("bridge")
  joint_angles_deg    the same, as the IK's joint angles
  tool_point_cm       the tool point (the fixed jaw pad's centre, the point every IK target means) by the bridge's forward
                      kinematics of those joints: "model" (the arm's CAD frame, its pan axis the origin), "visual" (the
                      workspace frame the bridge plans in), and for the primary arm "display" (the frame the AI's prompts
                      and ai.jsonl use: the visual frame with X mirrored)
  wrist_pitch_deg     the gripper's pitch (0 level, negative down), as the prompts give it
  gripper_fraction    0 closed .. 1 open, along the gripper's calibrated arc
  connected, torque   whether the bridge had the arm's bus open, and its torque on

and the capture's own facts: kind, mirrored (the jpg is saved un-mirrored), the page's depth_seq and capture time, the
bridge's save time, and the page-to-bridge reading gap per joint ("page_vs_bridge_raw") so a frame taken mid-motion
can be told apart. Nothing here moves or reads the hardware: it reads the joint state the control loop already keeps.
"""

from __future__ import annotations

import json
import math
import time
from pathlib import Path
from typing import Any, Mapping

from arm_geometry import forward_tip_position, wrist_tip_pitch_degrees

Version = "capture-state-v1"


def _Rounded(Point: Mapping[str, Any], Digits: int = 2) -> dict[str, float]:
    return {Axis: round(float(Point[Axis]), Digits) for Axis in ("x", "y", "z")}


def _PageRaw(Page: Mapping[str, Any] | None, Names) -> dict[str, int] | None:
    """The page's joint reading at the capture, when it sent one whole and in range (0..4095 each)."""
    Joints = (Page or {}).get("joints_raw")
    if not isinstance(Joints, Mapping):
        return None
    Raw = {}
    for Name in Names:
        Value = Joints.get(Name)
        if isinstance(Value, bool) or not isinstance(Value, (int, float)) or not math.isfinite(Value) or not 0 <= Value <= 4095:
            return None
        Raw[Name] = int(round(Value))
    return Raw


def ArmState(Controller: Any, PageRaw: Mapping[str, int] | None = None, Primary: bool = False) -> dict[str, Any]:
    """One arm's record (see the module notes). PageRaw: the page's reading at the capture, used for the joints and the
    tool point when given; the bridge's own reading is kept beside it as the gap."""
    Servos = Controller.servos
    Names = list(Servos)
    Bridge = {Name: int(Servos[Name].present_raw) for Name in Names}
    Raw = dict(PageRaw) if PageRaw else Bridge
    Angles = {Name: float(Controller._ik_angle_from_raw(Servos[Name], Raw[Name])) for Name in Names}
    Record: dict[str, Any] = {"arm": str(getattr(Controller, "ArmId", "") or ""), "primary": Primary,
                              "connected": getattr(Controller, "bus", None) is not None,
                              "torque": bool(getattr(Controller, "torque_enabled", False)),
                              "joints_from": "page" if PageRaw else "bridge", "joints_raw": Raw,
                              "joint_angles_deg": {Name: round(Angle, 3) for Name, Angle in Angles.items()}}
    if PageRaw:
        Record["page_vs_bridge_raw"] = {Name: Raw[Name] - Bridge[Name] for Name in Names}
    try:
        Tip = forward_tip_position(Controller.arm_geometry, Angles)
        Visual = Controller.VisualPointFromModelPoint(Tip)
        Points = {"model": _Rounded(Tip), "visual": _Rounded(Visual)}
        if Primary:
            Points["display"] = _Rounded({"x": -float(Visual["x"]), "y": Visual["y"], "z": Visual["z"]})
        Record["tool_point_cm"] = Points
        Record["wrist_pitch_deg"] = round(float(wrist_tip_pitch_degrees(Controller.arm_geometry, Angles)), 2)
    except Exception as Exc:  # a geometry that cannot answer leaves the joints, which still say where the arm was
        Record["tool_point_cm"] = None
        Record["tool_point_error"] = f"{type(Exc).__name__}: {Exc}"
    if "gripper" in Servos:
        Record["gripper_fraction"] = round(float(Controller._raw_to_track_fraction(Servos["gripper"], Raw["gripper"])), 4)
    return Record


def Build(Arms: Mapping[str, Any], Page: Mapping[str, Any] | None, Kind: str, Mirrored: bool,
          Now: float | None = None) -> dict[str, Any]:
    """The sidecar for one capture. Arms: every controller, the primary first (bridge_server.ArmControllers()). Page: the
    page's "arm_state" ({"arm", "joints_raw", "depth_seq", "captured_at"}), whose joints stand for its arm (the primary
    when it names none)."""
    Page = Page if isinstance(Page, Mapping) else {}
    Ids = list(Arms)
    PageArm = str(Page.get("arm") or (Ids[0] if Ids else ""))
    Records = []
    for Index, (Id, Controller) in enumerate(Arms.items()):
        PageRaw = _PageRaw(Page, list(Controller.servos)) if Id == PageArm else None
        Records.append(ArmState(Controller, PageRaw, Primary=Index == 0))
    Seq = Page.get("depth_seq")
    Captured = Page.get("captured_at")
    return {"version": Version, "kind": Kind, "mirrored": bool(Mirrored),
            "depth_seq": Seq if isinstance(Seq, int) and not isinstance(Seq, bool) else None,
            "captured_at": Captured if isinstance(Captured, str) else None,
            "saved_at_s": round(time.time() if Now is None else Now, 3), "arms": Records}


def Write(Path_: Path, Arms: Mapping[str, Any], Page: Mapping[str, Any] | None, Kind: str, Mirrored: bool) -> dict[str, Any]:
    """Build and write the sidecar; never raises (a capture is never lost to its sidecar): a failure is written as
    {"version", "error"} instead."""
    try:
        Record = Build(Arms, Page, Kind, Mirrored)
    except Exception as Exc:
        Record = {"version": Version, "kind": Kind, "error": f"{type(Exc).__name__}: {Exc}"}
    try:
        Path_.write_text(json.dumps(Record, indent=1), encoding="utf-8")
    except OSError as Exc:
        Record = {"version": Version, "kind": Kind, "error": f"not written: {Exc}"}
    return Record
