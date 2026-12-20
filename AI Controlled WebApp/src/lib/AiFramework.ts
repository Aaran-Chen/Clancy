// THE AI FRAMEWORK (Settings > AI framework, Aaran 2026-11-17: "a branch so that I can choose to either do like base Qwen
// framework or Qwen plus this current new framework"; four choices and Clancy's name on each since 2026-11-21):
//   "base"     Base Clancy: the task loop exactly as it was. Nothing below runs; not one extra request reaches the model or
//              the bridge's motion (the training-data recorder still logs it, passively, like the session record).
//   "spatial"  Clancy + Spatial: after the bridge measures the objects (/locate), a spatial grounding stage asks a pointing
//              model (lib/SpatialGrounding.ts, back end/SpatialGrounding.py) for the task object's pixel and its grasp spot,
//              lifts them to 3D with the aligned depth, and uses them to verify or pick among the locator's measurements.
//              On low confidence, a disagreement or any failure it falls back to the base behaviour and says why. It never
//              moves the arm itself and never passes by a bridge check: the planner, the GRASP PLAN and every collision
//              check run on its result as they always do.
//   "skills"   Clancy + SmolVLA (the Qwen + Skills pipeline, Aaran 2026-11-18, lib/Skills.ts, back end/SkillRunner.py): the
//              bridge runs the task. Qwen plans each step and points at the target, a small learned policy (SmolVLA) does
//              the simple skills in short chunks, each gated and sent only as the arm's own checked moves; anything else, or
//              any doubt, hands the task back to the Base loop here. Without Aaran's sign-off (typed in Settings) it runs
//              dry: nothing moves. The stored value stays "skills", which always meant SmolVLA, so a saved choice keeps
//              its meaning.
//   "pi05"     Clancy + π0.5: the same Qwen + Skills pipeline, every gate and check the same, with Physical Intelligence's
//              π0.5 as the skill policy instead of SmolVLA (its own policy server, its own sign-off: signing off SmolVLA
//              never signs off π0.5). Until a fine-tuned π0.5 checkpoint runs it only runs dry.
// IsSkillsFramework is true for the last two: every place that runs, shows or gates the skills pipeline asks it, and
// SkillPolicyOf says which policy the bridge is to use (the start command's "policy").
// Kept in this browser; the task log and each training-data episode say which one ran. Settings and the AI tab's picker
// (components/AiFrameworkPicker.tsx) read this one stored value through lib/UseAiFramework.ts, so each shows the other's change.

//   "quick"    Clancy Quick (Aaran 2026-12-11, booth demo; lib/ClancyQuick.ts): Qwen drives the arm directly, one item at a
//              time: it points at the item on the camera image, the bridge measures it (/point_to_object), Qwen writes the
//              route's waypoints and the bridge runs them (/run_route) with its own checks. No red-line keep-out here.
//   "dual"     Clancy Dual (Aaran 2026-12-17; lib/ClancyDual.ts): Qwen plans for BOTH arms: a step's roles (e.g. one arm holds
//              a bag down while the other unzips it) and phases, each arm's waypoints run at once on the bridge (/run_route
//              per arm), the next phase only when both finished; "lockstep" phases move two hands on one item together.
export type AiFramework = "base" | "spatial" | "skills" | "pi05" | "quick" | "dual";
/** The skill policies System 1 can be (back end/SkillPolicy.py Policies): the bridge's names for them. */
export type SkillPolicyName = "smolvla" | "pi05";
export const AiFrameworks: { Value: AiFramework; Label: string; Detail: string }[] = [
  { Value: "base", Label: "Base Clancy", Detail: "The task loop as it always was." },
  { Value: "spatial", Label: "Clancy + Spatial", Detail: "Adds a pointing stage that checks the measured object against the model's own point on it, and falls back to Base when they disagree." },
  { Value: "skills", Label: "Clancy + SmolVLA", Detail: "Qwen plans each step and points at the target; a small learned policy (SmolVLA) does simple skills (pick, place, push) in short checked chunks; anything else, or any doubt, goes back to Base. Off by default; moves the arm only after your sign-off." },
  { Value: "pi05", Label: "Clancy + π0.5", Detail: "The same skills pipeline with π0.5 (Physical Intelligence's larger policy) doing the simple skills instead of SmolVLA: Qwen plans and points, every chunk passes the same checks, anything else, or any doubt, goes back to Base. Its sign-off is its own (SmolVLA's does not count), and until a fine-tuned π0.5 checkpoint runs it only runs dry." },
  { Value: "quick", Label: "Clancy Quick", Detail: "Qwen points at one item at a time, the bridge measures it, and Qwen writes the arm's route (waypoints) itself; the bridge runs and checks each route. Fast, for the demo." },
  { Value: "dual", Label: "Clancy Dual", Detail: "Qwen plans both arms together: one arm can hold something down or steady while the other works, or both take one large item. Each phase runs both arms at once and the next starts when both are done; the bridge checks every move, the other arm included." },
];
/** Whether the framework runs the Qwen + Skills pipeline (the bridge runs the task with a learned skill policy). */
export function IsSkillsFramework(Value: unknown): Value is "skills" | "pi05" {
  return Value === "skills" || Value === "pi05";
}
/** The skill policy a skills framework runs on (the start command's "policy"); null for Base and Spatial. */
export function SkillPolicyOf(Value: unknown): SkillPolicyName | null {
  return Value === "skills" ? "smolvla" : Value === "pi05" ? "pi05" : null;
}
/** The framework that runs a bridge skill policy ("smolvla", or none named: "skills"), for the label of a run the bridge reports. */
export function FrameworkOfSkillPolicy(Policy: unknown): "skills" | "pi05" {
  return Policy === "pi05" ? "pi05" : "skills";
}
const FrameworkKey = "SO101.AiFramework";
const SpatialModelKey = "SO101.SpatialModel";
const ChangeEvent = "SO101.AiFrameworkChange";

function Read(Key: string): string | null {
  try { return localStorage.getItem(Key); } catch { return null; }
}
function Write(Key: string, Value: string | null): void {
  try { if (Value == null) localStorage.removeItem(Key); else localStorage.setItem(Key, Value); } catch { /* Storage optional. */ }
  if (typeof window !== "undefined") window.dispatchEvent(new Event(ChangeEvent));
}
/** Calls OnChange when the framework or the pointing model changes, on this page (Write) or in another tab (storage). */
export function SubscribeAiFramework(OnChange: () => void): () => void {
  if (typeof window === "undefined") return () => {};
  window.addEventListener(ChangeEvent, OnChange);
  window.addEventListener("storage", OnChange);
  return () => { window.removeEventListener(ChangeEvent, OnChange); window.removeEventListener("storage", OnChange); };
}

export function NormalizeAiFramework(Value: unknown): AiFramework {
  return Value === "spatial" || Value === "skills" || Value === "pi05" || Value === "quick" || Value === "dual" ? Value : "base";
}
export function GetAiFramework(): AiFramework {
  return NormalizeAiFramework(Read(FrameworkKey));
}
export function SetAiFramework(Value: AiFramework): void {
  Write(FrameworkKey, NormalizeAiFramework(Value));
}
export function AiFrameworkLabel(Value: AiFramework): string {
  return AiFrameworks.find(Item => Item.Value === Value)?.Label ?? "Base Clancy";
}
/** The spatial stage's Ollama model: empty means the task's own model (qwen3.8:27b), later a fine-tuned pointer model. */
export function GetSpatialModel(): string {
  return (Read(SpatialModelKey) ?? "").trim();
}
export function SetSpatialModel(Value: string): void {
  Write(SpatialModelKey, Value.trim() || null);
}

// SPLIT REACH (both skills frameworks; back end/SkillReach.py, SkillRunner.Reach): before a skill's policy takes over, the
// bridge's own IK takes the hand to a pre-pose a short standoff from the target Qwen and the depth camera located, as one
// of the arm's ordinary checked moves, and the policy does only the last few centimetres. On unless switched off here;
// the standoff is 2 cm unless changed, kept within 1 to 6. Kept in this browser like the framework itself, and sent
// with each start ("split_reach", "standoff_cm"); the bridge keeps the same bounds.
const SplitReachKey = "SO101.SkillSplitReach";
const SkillStandoffKey = "SO101.SkillStandoffCm";
export const SkillStandoffRange = { DefaultCm: 2, MinCm: 1, MaxCm: 6, StepCm: 0.5 };
/** A standoff in cm within the range; the default for anything that is not a number. */
export function ClampSkillStandoff(Value: unknown): number {
  if (typeof Value !== "number" || !Number.isFinite(Value)) return SkillStandoffRange.DefaultCm;
  return Math.round(Math.min(SkillStandoffRange.MaxCm, Math.max(SkillStandoffRange.MinCm, Value)) * 10) / 10;
}
export function GetSplitReach(): boolean {
  return Read(SplitReachKey) !== "off";
}
export function SetSplitReach(On: boolean): void {
  Write(SplitReachKey, On ? null : "off");
}
export function GetSkillStandoffCm(): number {
  const Stored = Read(SkillStandoffKey);
  return ClampSkillStandoff(Stored == null || Stored.trim() === "" ? null : Number(Stored));
}
export function SetSkillStandoffCm(Value: number): void {
  const Kept = ClampSkillStandoff(Value);
  Write(SkillStandoffKey, Kept === SkillStandoffRange.DefaultCm ? null : String(Kept));
}
