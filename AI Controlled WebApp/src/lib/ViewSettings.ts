export type ViewSettings = {
  ShowGraph: boolean; CoordinateLabels: "Hidden" | "PositiveY" | "All";
  ShowGrid: boolean; AxisWidth: number; GridOpacity: number; ShowOrigin: boolean;
  ShowBody: boolean; ShowParkedArm: boolean; ShowPosePreview: boolean; ShowJointMarkers: boolean;
  ShowApproachRay: boolean; ShowAngleGuide: boolean; ShowViewCube: boolean;
  ShowHints: boolean; Shadows: boolean; ScanLines: boolean; ZoomSpeed: number; OrbitSpeed: number; PanSpeed: number;
  ShowBottomText: boolean; CameraProfile: "Smooth" | "Detail"; RenderQuality: "Ultra" | "Balanced";
  // Auto uses the Orbbec depth camera whenever the bridge is streaming it.
  CameraSource: "Auto" | "Depth" | "Webcam";
  // Where each camera looks from. "Facing" (the camera faces the arm) flips
  // captures left-right so image-left is the arm's left; "Behind" (looking
  // forward over the arm, like the Orbbec on the robot's head) needs no flip.
  DepthCameraView: "Behind" | "Facing"; WebcamView: "Behind" | "Facing";
  DepthOverlay: boolean;
  // Degrees added to each joint where the 3D view draws the arm, so the CAD matches the real arm when the calibration is
  // off. The view only: commands, IK, collision checks and the AI never see it.
  CadJointOffsets: Record<CadOffsetJoint, number>;
};
export const CadOffsetJoints = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"] as const;
export type CadOffsetJoint = typeof CadOffsetJoints[number];
export const CadJointOffsetRangeDeg = 30;
const NoCadJointOffsets = () => Object.fromEntries(CadOffsetJoints.map(Name => [Name, 0])) as Record<CadOffsetJoint, number>;
export const DefaultViewSettings: ViewSettings = {
  ShowGraph: true, CoordinateLabels: "Hidden", ShowGrid: true, AxisWidth: 3, GridOpacity: .35, ShowOrigin: true,
  ShowBody: true, ShowParkedArm: true, ShowPosePreview: true, ShowJointMarkers: true, ShowApproachRay: true, ShowAngleGuide: true,
  ShowViewCube: true, ShowHints: true, Shadows: true, ScanLines: true, ZoomSpeed: 1, OrbitSpeed: 1, PanSpeed: 1,
  ShowBottomText: true, CameraProfile: "Smooth", RenderQuality: "Ultra", CameraSource: "Auto",
  DepthCameraView: "Behind", WebcamView: "Facing", DepthOverlay: false, CadJointOffsets: NoCadJointOffsets(),
};
export const ViewSettingsStorageKey = "SO101.ViewSettings.v1";

export function NormalizeViewSettings(Value: unknown): ViewSettings {
  const Result = { ...DefaultViewSettings, CadJointOffsets: NoCadJointOffsets() };
  if (Value === null || typeof Value !== "object" || Array.isArray(Value)) return Result;
  const Saved = Value as Record<string, unknown>;
  for (const Key of ["ShowGraph", "ShowGrid", "ShowOrigin", "ShowBody", "ShowParkedArm", "ShowPosePreview",
    "ShowJointMarkers", "ShowApproachRay", "ShowAngleGuide", "ShowViewCube", "ShowHints", "Shadows",
    "ScanLines", "ShowBottomText", "DepthOverlay"] as const) {
    if (typeof Saved[Key] === "boolean") Result[Key] = Saved[Key];
  }
  if (Saved.CoordinateLabels === "Hidden" || Saved.CoordinateLabels === "PositiveY" || Saved.CoordinateLabels === "All") Result.CoordinateLabels = Saved.CoordinateLabels;
  if (Saved.CameraProfile === "Smooth" || Saved.CameraProfile === "Detail") Result.CameraProfile = Saved.CameraProfile;
  if (Saved.RenderQuality === "Ultra" || Saved.RenderQuality === "Balanced") Result.RenderQuality = Saved.RenderQuality;
  if (Saved.CameraSource === "Auto" || Saved.CameraSource === "Depth" || Saved.CameraSource === "Webcam") Result.CameraSource = Saved.CameraSource;
  for (const Key of ["DepthCameraView", "WebcamView"] as const) {
    if (Saved[Key] === "Behind" || Saved[Key] === "Facing") Result[Key] = Saved[Key];
  }
  for (const [Key, Min, Max] of [["AxisWidth", 1, 6], ["GridOpacity", .1, .8],
    ["ZoomSpeed", .25, 2], ["OrbitSpeed", .25, 2], ["PanSpeed", .25, 2]] as const) {
    const NumberValue = Saved[Key];
    if (typeof NumberValue === "number" && Number.isFinite(NumberValue)) Result[Key] = Math.max(Min, Math.min(Max, NumberValue));
  }
  const Offsets = Saved.CadJointOffsets;
  if (Offsets !== null && typeof Offsets === "object" && !Array.isArray(Offsets)) {
    for (const Name of CadOffsetJoints) {
      const Deg = (Offsets as Record<string, unknown>)[Name];
      if (typeof Deg === "number" && Number.isFinite(Deg)) Result.CadJointOffsets[Name] = Math.max(-CadJointOffsetRangeDeg, Math.min(CadJointOffsetRangeDeg, Deg));
    }
  }
  return Result;
}

/** Angles as the 3D view draws them: each joint plus its CadJointOffsets. */
export function WithCadJointOffsets<T extends Record<string, number>>(Angles: T, Offsets: Partial<Record<CadOffsetJoint, number>> | undefined): T {
  if (!Offsets || CadOffsetJoints.every(Name => !Offsets[Name])) return Angles;
  const Out: Record<string, number> = { ...Angles };
  for (const Name of CadOffsetJoints) if (Offsets[Name] && typeof Out[Name] === "number") Out[Name] += Offsets[Name]!;
  return Out as T;
}

export function ReadViewSettings(): ViewSettings {
  try { return NormalizeViewSettings(JSON.parse(localStorage.getItem(ViewSettingsStorageKey) ?? "null")); }
  catch { return { ...DefaultViewSettings }; }
}

// The 3D view joint offsets are also kept on the robot's PC (back end/CadJointOffsets.json through the dev server's
// /view-offsets, Aaran 2026-11-22: "make sure theese get saved"), so every device and browser shows the same ones and
// clearing browser storage loses nothing. null: none saved there yet, or the server could not be reached.
export async function LoadSharedJointOffsets(): Promise<Record<CadOffsetJoint, number> | null> {
  try {
    const Reply = await fetch("/view-offsets", { cache: "no-store" });
    if (!Reply.ok) return null;
    const Saved = await Reply.json();
    if (!Saved || typeof Saved !== "object") return null;
    return NormalizeViewSettings({ CadJointOffsets: Saved }).CadJointOffsets;
  } catch { return null; }
}

export function SaveSharedJointOffsets(Offsets: Record<CadOffsetJoint, number>): void {
  void fetch("/view-offsets", { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(Offsets) })
    .catch(() => { /* The browser's own copy still holds them. */ });
}

export function SaveViewSettings(Settings: ViewSettings) {
  try { localStorage.setItem(ViewSettingsStorageKey, JSON.stringify(Settings)); }
  catch { /* Display controls still work if browser storage is unavailable. */ }
}
