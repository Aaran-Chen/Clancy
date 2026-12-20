// THE BASKET DROP: where the app's own carry lets go of a held object over the right arm's basket (App.tsx BasketCarry).
// Since 2026-12-04 00:26 it is the pose Aaran placed the arm at by hand (BasketDropPose below), not a computed point.

// THE SAVED DROP POSE (Aaran 2026-12-04 00:25: "make the current location the drop off point for large stuff like the
// cup and smaller is just lower on the z axis"; then "this location for the drop off point or lower"). He placed the
// right arm by hand over the basket; read from the bridge at 00:25:52 and again at 00:26:02 (identical), tool point by
// the bridge's FK of those joints in the display frame (X = -FK x - 13.3, Z = FK z + 4.73; checked against the logged
// check-ins). A drop never goes higher than this pose: large objects drop exactly here, smaller ones lower in Z only.
export const BasketDropPose = {
  x: 2.07, y: 9.4, z: 19.53, wristPitchDeg: -4.13,
  WristRollRaw: 1708,
  Raw: { shoulder_pan: 2755, shoulder_lift: 3166, elbow_flex: 2217, wrist_flex: 1222, wrist_roll: 1708, gripper: 664 },
} as const;
// How far the jaws open to let go at the drop pose: the moving jaw reaches the robot's camera head at 0.75 open there
// (CAD, back end/TestBasketDropPose.py; Q16 00:49:43 the bridge refused the 0.8 release), clear at 0.7.
export const BasketDropOpenFraction = 0.65;
// Kept for the older callers' X/Y.
export const BasketDropXY = { x: BasketDropPose.x, y: BasketDropPose.y };
// The cart's top (the tray's rim) is exactly the display frame's Z 0 (lib/AiTargetSnap.ts RimZ).
export const BasketRimZCm = 0;
export const DropClearCm = 5;
// Taller than this is "large stuff" (the cup, a bottle): dropped exactly at the saved pose.
export const LargeHeldCm = 6;
// Never higher than the saved pose.
export const DropMaxZCm = BasketDropPose.z;

export type HeldMeasurement = { z: number; topZ?: number | null; heightCm?: number | null; sizeCm?: number[] | null };
// Below the saved Z the saved wrist (-4.13 deg) is past the shoulder_lift limit: every drop Z from 13.5 to 19.5 at this
// pitch is reachable and clear of the basket, the robot and the other arm (CAD check, back end/TestBasketDropPose.py).
export const LoweredDropPitchDeg = -20;

/** The held object's height as measured on the desk (its box, else top minus base), or null when unknown. */
export function HeldHeightCm(Held: HeldMeasurement | null | undefined): number | null {
  if (!Held) return null;
  const Height = Held.heightCm ?? (Held.topZ != null ? Held.topZ - Held.z : null);
  return Height != null && Number.isFinite(Height) && Height > 0 ? Height : null;
}

/**
 * How far the held object can hang below the jaws: its measured height or its longest side, whichever is more (a
 * crumpled cup lying on its side measured 2.7 cm tall and 6.7 cm long, 2026-12-04 Q14), or null when unmeasured.
 */
export function HeldExtentCm(Held: HeldMeasurement | null | undefined): number | null {
  const Sides = (Held?.sizeCm ?? []).filter(Side => Number.isFinite(Side) && Side > 0);
  const Values = [HeldHeightCm(Held), ...Sides].filter((Value): Value is number => Value != null);
  return Values.length ? Math.max(...Values) : null;
}

/**
 * The tip's drop point over the basket for this held object, at the saved pose's X/Y: a large (or unmeasured) object
 * at the saved pose exactly; a smaller one lower by (LargeHeldCm - its extent), at LoweredDropPitchDeg, never below the
 * rim + its extent + DropClearCm (its bottom still clears the rim) and never above the saved pose.
 */
export function BasketDropPoint(Held: HeldMeasurement | null | undefined): { x: number; y: number; z: number; wristPitch: number } {
  const Extent = HeldExtentCm(Held);
  if (Extent == null || Extent > LargeHeldCm) return { x: BasketDropPose.x, y: BasketDropPose.y, z: BasketDropPose.z, wristPitch: BasketDropPose.wristPitchDeg };
  const Z = Math.min(BasketDropPose.z, Math.max(BasketDropPose.z - (LargeHeldCm - Extent), BasketRimZCm + Extent + DropClearCm));
  return { x: BasketDropPose.x, y: BasketDropPose.y, z: Math.round(Z * 100) / 100, wristPitch: LoweredDropPitchDeg };
}

// Where the basket's tray ends toward the desk, display Y (lib/AiTableFloor.ts TrayFrontRimYCm, measured 23.3): an object
// nearer the robot than that stands over the tray.
export const TrayFrontYCm = 23.3;

/**
 * Whether a classified item is in the basket already: its measurement stands on the basket ("bin" support), or it is
 * nearer the robot than the tray's front rim.
 */
export function InBasketNow(Item: { X: number; Y: number }, Objects: { x: number; y: number; supportBranch?: string | null }[]): boolean {
  const Measured = Objects.find(Object_ => Math.hypot(Object_.x - Item.X, Object_.y - Item.Y) < 0.05);
  return Measured?.supportBranch === "bin" || Item.Y < TrayFrontYCm;
}
