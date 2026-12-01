// The arm at the moment a camera frame is captured, for the record (2026-11-18). The photo the bridge archives
// (POST /captures, back end/CaptureState.py) gets a sidecar with every arm's joints and tool point by the bridge's
// forward kinematics; the page's own joint reading, taken with the pixels, stands for the arm it drives. The vision record
// (ai.jsonl) gets the tool point in the AI's frame. Before, where the gripper was at a capture lived only in prompt text.

export type CapturePoint = { x: number; y: number; z: number };

export type ArmCapture = {
  // POST /captures's arm_state: the bridge reads it for the arm this page drives (the primary, when "arm" is absent).
  Sidecar: { joints_raw: Record<string, number>; depth_seq: number | null; captured_at: string };
  // The tool point in the AI's display frame (X left+, Y far+, Z up+), and the wrist pitch, as the prompts state them.
  Tip: { x: number; y: number; z: number; wrist_pitch: number } | null;
};

const Rounded = (Value: number, Digits: number) => Number(Value.toFixed(Digits));

/** The capture's record from the joint readings (name, raw), the tool point in the display frame and the wrist pitch. A
 * reading that is not a whole encoder value (0..4095) is left out, and a tip that is not finite is null. */
export function CaptureArmState(Joints: Array<[string, number]>, DisplayTip: CapturePoint | null, WristPitch: number | null,
  DepthSeq: number | null, At: Date): ArmCapture {
  const Raw: Record<string, number> = {};
  for (const [Name, Value] of Joints) {
    if (Number.isFinite(Value) && Value >= 0 && Value <= 4095) Raw[Name] = Math.round(Value);
  }
  const Finite = DisplayTip != null && [DisplayTip.x, DisplayTip.y, DisplayTip.z, WristPitch ?? NaN].every(Number.isFinite);
  return {
    Sidecar: { joints_raw: Raw, depth_seq: Number.isInteger(DepthSeq) ? DepthSeq : null, captured_at: At.toISOString() },
    Tip: Finite ? { x: Rounded(DisplayTip!.x, 2), y: Rounded(DisplayTip!.y, 2), z: Rounded(DisplayTip!.z, 2), wrist_pitch: Rounded(WristPitch!, 1) } : null,
  };
}
