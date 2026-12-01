import { ReadDashboardSetting, SaveDashboardSetting } from "./DashboardLayout";
import { WristPresetNames, type WristPresetName, type WristPresetSetting } from "./GraspPlan";

// THE WRIST PRESET (Settings > Grasp > Wrist angle, and the task's own words): the wrist pitch a GRASP PLAN tries first
// (GraspPlan.ts GraspRules.WristPresets: horizontal 0, 45 deg down, from above -90), saved in this browser. Auto: the app
// picks by the object's shape (upright: level; low: from above; else 45). A task that names one ("grab the can from above")
// plans with that one for that task. A task plans with the choice made when it was sent (App.tsx), as the grasp gap does.
// With Auto and no words, the AI's preset for the object comes before the shape (ResolveWristPreset, below).
const WristPresetKey = "WristPreset";
export const WristPresetChoices: { Value: WristPresetSetting; Label: string }[] = [
  { Value: "auto", Label: "Auto (the AI picks by the object, else by its shape)" },
  { Value: "horizontal", Label: "Horizontal (level with the ground)" },
  { Value: "angled", Label: "45 deg down" },
  { Value: "above", Label: "From above (straight down)" }];

export function NormalizeWristPreset(Value: unknown): WristPresetSetting {
  return Value === "auto" || WristPresetNames.includes(Value as WristPresetName) ? Value as WristPresetSetting : "auto";
}
export function ReadWristPreset(): WristPresetSetting {
  return NormalizeWristPreset(ReadDashboardSetting(WristPresetKey));
}
export function SaveWristPreset(Value: WristPresetSetting) {
  SaveDashboardSetting(WristPresetKey, NormalizeWristPreset(Value));
}

/** The preset a task's words ask for ("grab it from above", "horizontally", "at 45 degrees"), or null when they name none. */
export function TaskWristPreset(Task: string): WristPresetName | null {
  const Text = Task.toLowerCase();
  if (/\b(from (the )?(above|top)|top[- ]down|straight down|overhead)\b/.test(Text)) return "above";
  if (/\b(horizontal(ly)?|level (with|to) the (ground|table|desk)|from the side|sideways|side[- ]on)\b/.test(Text)) return "horizontal";
  if (/\b(45|forty[- ]five)[- ]?(deg|degree|degrees|°)?\b|\b(at an angle|angled|diagonal(ly)?)\b/.test(Text)) return "angled";
  return null;
}

/** The preset the model's wrist_preset names ("above", "Horizontal", "45", "from the top"), or null when it names none. */
export function AiWristPreset(Value: unknown): WristPresetName | null {
  if (typeof Value === "number") return Math.abs(Value) === 45 ? "angled" : Math.abs(Value) === 90 ? "above" : Value === 0 ? "horizontal" : null;
  if (typeof Value !== "string") return null;
  const Text = Value.trim().toLowerCase();
  if (WristPresetNames.includes(Text as WristPresetName)) return Text as WristPresetName;
  // The whole value must be one of these: "not horizontal" names none.
  if (/^(from (the )?(above|top)|top|top[- ]down|straight down|overhead|vertical|down|downward|-?90( ?(deg|degrees))?)$/.test(Text)) return "above";
  if (/^(horizontally|level|flat|side|from the side|sideways|side[- ]on|0( ?(deg|degrees))?)$/.test(Text)) return "horizontal";
  if (/^(-?45( ?(deg|degrees))?( down)?|at an angle|diagonal|diagonally|angle)$/.test(Text)) return "angled";
  return null;
}

// THE AI'S WRIST PRESET (2026-11-13, Aaran: "for stuff like the popcorn bag, make it so it will intelligently figure out what
// wrist angle, because for the popcorn bag it's probably not the best idea to use a horizontal wrist angle to the table"):
// Auto picks by the measured shape alone, so a bag standing up plans level like a can. The model names a preset for the
// object from what it is (GraspChoice.ts: its reply's wrist_preset), and the task plans with it where neither the task's
// words nor Settings chose one.
// Preset: what the GRASP PLAN is planned with (GraspPlan.ts GraspContext.WristPreset). By: who chose it.
export type WristChoice = { Preset: WristPresetSetting; By: "task" | "setting" | "ai" | "auto" };

/** The task's wrist preset: its words, else a Settings choice other than Auto, else the AI's for the object, else Auto (by shape). */
export function ResolveWristPreset(From: { Words?: WristPresetName | null; Setting?: WristPresetSetting | null; Ai?: WristPresetName | null }): WristChoice {
  if (From.Words) return { Preset: From.Words, By: "task" };
  if (From.Setting && From.Setting !== "auto") return { Preset: From.Setting, By: "setting" };
  if (From.Ai) return { Preset: From.Ai, By: "ai" };
  return { Preset: "auto", By: "auto" };
}
