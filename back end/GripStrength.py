"""GRIP STRENGTH: how hard the gripper presses when it closes on an object (2026-11-13, Aaran: "when grasping something,
it can determine how hard the gripper should press. Like for the bag of chips, maybe it doesn't need to press at its max
servo strength in order to grip it").

What squeezes an object today (bridge_server.py): a gripper-only close runs in velocity mode, and a jaw that an object
stops pushes on it with the servo's whole output (Torque_Limit 1000, about 28 N at the jaw: HandGuideCalibration.py
GripperSweepUnits) for up to GRIPPER_GRASP_STALL_SECONDS (0.5 s), until HoldGrasp turns it into a position hold
GRIPPER_GRASP_SQUEEZE_RAW (8) steps past where the jaws stopped: about 72 of 1000 units from the position loop (8 units a
step past the 1-step dead zone, plus the punch of 16), which the gear's friction keeps. So the object is pressed hardest
while the jaws stall on it, and that push is what a level lowers: the gripper's Torque_Limit (register 48, RAM only: it
caps the servo's output in every mode and goes back to 1000 on its own when the servo restarts), written before the close
starts. The hold after it is the same at every level: its 72 units are under every level's limit, so a gentle grip holds
exactly as a firm one does once the jaws have stopped.

Levels: "firm" is today's close (the full 1000, never more: Full is the ceiling every level is held to); "normal" 600
(about 17 N at the jaw); "gentle" 300 (about 8 N; the gripper's calibration sweep opens and closes at 250). A close sent
without a level is today's. The servo's own overload protection needs more than 80 % output with the joint not moving
for 2 s, so a lowered limit cannot trip it; the bridge's stall check (GRIPPER_GRASP_STALL_SECONDS: a stopped close
becomes a grasp hold) and every other protection read positions, not force, and run the same at every level.

Who chooses: the page sends "grip" with a gripper move_servo that closes (the AI's grip_strength for the object, the
task's words or Settings: AI Controlled WebApp/src/lib/GripStrength.ts). The limit is lowered for that close and the
hold that follows it, and is back at Full before the gripper next moves any other way: an opening, a close without a
level, a tip move that opens the jaws on the way, Home. Hold (enable_torque) and connect (configure_motors) write the
full limit to every joint, so a Coast, a protection trip, an emergency stop or a reconnect never leaves it lowered.
"""
from __future__ import annotations

from typing import Any

from feetech_simple import NORMAL_TORQUE_LIMIT

# Reported by /health and the state (grip_strength_version): the page sends "grip" only to a bridge that reports it.
Version = "torque-limit-v1"
# The gripper's Torque_Limit without a level: what every close ran with before, and the most any level writes.
Full = NORMAL_TORQUE_LIMIT
# Torque_Limit (0..1000, 0.1 % of the servo's stall output) the gripper closes with, by level.
Levels: dict[str, int] = {"gentle": 300, "normal": 600, "firm": Full}
# The level a close without one runs at.
Default = "firm"


def Normalize(Value: Any) -> str | None:
    """Value as a level's name ("Gentle", " firm "), or None when it names none."""
    Name = Value.strip().lower() if isinstance(Value, str) else None
    return Name if Name in Levels else None


def TorqueLimit(Level: str | None) -> int:
    """The gripper's Torque_Limit for Level (None, or a name that is no level: the default's), never above Full."""
    return max(1, min(Full, int(Levels.get(Level if Level in Levels else Default, Full))))
