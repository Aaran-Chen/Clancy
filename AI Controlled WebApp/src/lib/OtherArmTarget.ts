// Another arm's Cartesian target on the page (2026-11-18, the bridge's ArmIkVersion; Aaran: "it will switch between each
// arm as I switch between which arm I'm controlling while in the manual"). The target is in that arm's own model frame
// (its base, its zero pose): the Target and Current position panels show it in the same user-facing convention as the
// right arm's, about its own base. The 3D view draws it where that arm stands: the two arms' model frames differ by their
// mounts' pan offset alone (back end/BasketCollision.py OtherArmBoxes, CollisionModel.json Mounts), the same offset the
// view places the other arm by (XLeRobotAssembly.ts AssemblyPlacement).
import { XLeRobotScene } from "./XLeRobotAssembly";
import type { ArmJoint } from "./SecondArm";

type Point = { x: number; y: number; z: number };
type MountSide = "Left" | "Right";

/** How far the other arm's model frame sits from the live arm's (cm, model frame): its pan centre less the live one's. */
export function MountShiftCm(Side: MountSide, LiveSide: MountSide): Point {
  const Other = XLeRobotScene.Mounts[Side].PanCm, Live = XLeRobotScene.Mounts[LiveSide].PanCm;
  return { x: Other[0] - Live[0], y: Other[1] - Live[1], z: Other[2] - Live[2] };
}

/** A point of the other arm's model frame in the live arm's model frame (the 3D view's frame, before its own mapping). */
export function InLiveFrame<T extends Point>(Target: T, Shift: Point): T {
  return { ...Target, x: Target.x + Shift.x, y: Target.y + Shift.y, z: Target.z + Shift.z };
}

/** The bridge's /ik/preview answer for another arm, for one target (Key). */
export type OtherArmPreview = { Arm: string; Key: string; Ok: boolean; Reachable: boolean; Reason: string | null; Status: string;
  /** The solved pose in the CAD model's joint angles (URDF radians), for the 3D view's ghost of that arm. */
  UrdfRadians: Record<ArmJoint, number> | null; EffectivePitch: number | null };

const Joints: ArmJoint[] = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"];

export function ReadOtherPreview(Data: unknown, Arm: string, Key: string): OtherArmPreview {
  const Record_ = Data && typeof Data === "object" ? Data as Record<string, unknown> : {};
  const Ok = Record_.ok === true;
  const Urdf = Record_.urdf_deg && typeof Record_.urdf_deg === "object" ? Record_.urdf_deg as Record<string, unknown> : null;
  const UrdfRadians = Urdf && Joints.every(Joint => typeof Urdf[Joint] === "number" && Number.isFinite(Urdf[Joint]))
    ? Object.fromEntries(Joints.map(Joint => [Joint, (Urdf[Joint] as number) * Math.PI / 180])) as Record<ArmJoint, number> : null;
  const Reason = typeof Record_.collision_reason === "string" && Record_.collision_reason ? Record_.collision_reason : null;
  return { Arm, Key, Ok, Reachable: Ok && Record_.reachable === true, Reason,
    Status: typeof Record_.status === "string" && Record_.status ? Record_.status : Ok ? "" : "The bridge could not preview this target",
    UrdfRadians, EffectivePitch: typeof Record_.effective_wrist_pitch === "number" ? Record_.effective_wrist_pitch : null };
}

/** Why Send may not move the other arm to its target now, or null. Preview: the bridge's preview of this very target. */
export function OtherSendBlock(Arm: { Label: string; Connected: boolean; Torque: boolean; MotionGate: string | null; SerialLinkDown: boolean },
  Preview: OtherArmPreview | null): string | null {
  if (!Arm.Connected) return `Connect the ${Arm.Label} first.`;
  if (Arm.MotionGate) return Arm.MotionGate;
  if (Arm.SerialLinkDown) return `The ${Arm.Label}'s USB serial link is down.`;
  if (!Arm.Torque) return `Press Hold for the ${Arm.Label} first.`;
  if (!Preview) return `Checking the ${Arm.Label}'s target...`;
  if (!Preview.Ok) return Preview.Status;
  if (!Preview.Reachable) return Preview.Reason ? `Blocked: ${Preview.Reason}.` : `The ${Arm.Label} cannot reach this target.`;
  return null;
}
