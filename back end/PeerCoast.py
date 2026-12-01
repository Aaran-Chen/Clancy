"""Coasting the other arm for a close pass (Aaran, 2026-11-18 22:00: "if you think it may contact the other arm, I guess
you should make the other arm coast if it's in a safe position").

A route of one arm that passes the other arm closer than the old padded check allowed (a near miss: no contact in the CAD,
ArmSurface) warns; and when the other arm stands idle, holding, and in a pose gravity cannot pull it out of, the bridge
coasts it for the length of that route, so a light touch pushes it aside instead of two position loops fighting, then
holds it again where it then stands (never driven back). This module is the pose rule; bridge_server does the rest
(PeerNearMiss, ServicePeerCoast).

SAFE TO COAST (SafeReason): with its torque off, gravity turns each of the shoulder lift and the elbow, which carry the
forearm and the gripper (up to about 0.5 N m), either
  - onto its own joint limit: the slider end gravity turns it toward is within RestBandRaw of where it stands, or it
    stands past it (a folded rest, the lower arm resting on its stop: the left arm's Home on 2026-11-18, elbow 1 step
    from its limit with 0.43 N m pressing it there), or
  - hardly at all: the gravity torque is at most HoldNm here and still at most HoldNm SwingGuardRaw either way (a joint
    near balance, not one about to tip over).
The torque is the URDF's link masses and centres of mass (SO101.urdf) on the arm's own CAD kinematics, gravity along the
model frame's -Z (the cart standing level). The wrist flex carries the gripper alone (at most about 0.12 N m) and the pan,
roll and jaw carry nothing against gravity: those are left to the swing guard, which holds the arm again at once when any
joint has moved SwingGuardRaw from where it was coasted (and the moving arm's route then holds too: the other arm moved).
HoldNm is what the unpowered STS3215's 1:345 gear train is taken to hold: an assumption, kept small.

Pure functions: no bridge, no hardware. Tests: TestPeerCoast.py.
"""
from __future__ import annotations

import math

import numpy as Np

import CadKinematics as Cad

# The URDF's inertials (SO101.urdf, the same file CadModel.json comes from): link -> (kg, centre of mass in the link frame, m).
LinkMasses = {"shoulder_link": (0.100006, (-0.0307604, -1.66727e-05, -0.0252713)),
              "upper_arm_link": (0.103, (-0.0898471, -0.00838224, 0.0184089)),
              "lower_arm_link": (0.104, (-0.0980701, 0.00324376, 0.0182831)),
              "wrist_link": (0.079, (-0.000103312, -0.0386143, 0.0281156)),
              "gripper_link": (0.087, (0.000213627, 0.000245138, -0.025187)),
              "moving_jaw_so101_v1_link": (0.012, (-0.00157495, -0.0300244, 0.0192755))}
GravityJoints = ("shoulder_lift", "elbow_flex")
Gravity = 9.81
# A joint resting on its limit: the limit gravity turns it toward is at most this far (encoder steps, about 4.2 degrees).
RestBandRaw = 48
# A joint gravity hardly turns (N m), here and SwingGuardRaw either way.
HoldNm = 0.05
# The swing guard (bridge_server ServicePeerCoast): any joint this far (steps) from where it was coasted holds the arm again.
# The other arm's settle tolerance beside a route (bridge_server PeerToleranceRaw): the route holds at the same point.
SwingGuardRaw = 24
# The setting (bridge_server PeerCoastSetting): on unless turned off (Aaran: on).
DefaultEnabled = True


def Energy(Geometry, Angles) -> float:
    """The arm's potential energy (J) at Angles (degrees): its links' masses at their centres of mass, height = model Z."""
    Links, _ = Cad.Forward(Geometry, Angles)
    Total = 0.0
    for Link, (Mass, Centre) in LinkMasses.items():
        Transform = Links[Link]
        Height = float(Transform[2, :3] @ (Np.array(Centre) * 100) + Transform[2, 3]) / 100
        Total += Mass * Gravity * Height
    return Total


def GravityTorque(Geometry, Angles, Joint, StepDegrees=0.25) -> float:
    """Gravity's torque on Joint at Angles (N m), positive toward increasing angle: minus the energy's slope."""
    Up, Down = dict(Angles), dict(Angles)
    Up[Joint] = float(Angles[Joint]) + StepDegrees
    Down[Joint] = float(Angles[Joint]) - StepDegrees
    return -(Energy(Geometry, Up) - Energy(Geometry, Down)) / (2 * math.radians(StepDegrees))


def SafeReason(Geometry, Angles, LimitAhead) -> str | None:
    """Why the arm may not coast at Angles (degrees), or None when gravity cannot pull it out of this pose.

    LimitAhead(Joint, Sign) -> steps from where the joint stands to its slider limit in the direction Sign (+1: toward
    increasing angle), negative when it stands past it. SwingGuardRaw is 4096 steps per turn, as every joint."""
    Guard = SwingGuardRaw * 360 / 4096
    for Joint in GravityJoints:
        Torque = GravityTorque(Geometry, Angles, Joint)
        Sign = 1 if Torque > 0 else -1
        if LimitAhead(Joint, Sign) <= RestBandRaw:
            continue  # gravity presses it onto its own limit
        Around = [abs(GravityTorque(Geometry, {**Angles, Joint: float(Angles[Joint]) + Shift}, Joint))
                  for Shift in (-Guard, Guard)]
        if max(abs(Torque), *Around) <= HoldNm:
            continue  # near balance
        Name = Joint.replace("_", " ")
        return (f"its {Name} is not resting on its limit and gravity turns it with {abs(Torque):.2f} N m "
                f"(it would sag when coasted)")
    return None
