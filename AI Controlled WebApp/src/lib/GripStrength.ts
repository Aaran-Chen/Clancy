import { ReadDashboardSetting, SaveDashboardSetting } from "./DashboardLayout";

// GRIP STRENGTH (2026-11-13, Aaran: "when grasping something, it can determine how hard the gripper should press. Like for
// the bag of chips, maybe it doesn't need to press at its max servo strength in order to grip it"). How hard the jaws press
// when they close on an object: the bridge lowers the gripper's Torque_Limit for that close (back end/GripStrength.py:
// gentle 300, normal 600, firm 1000 of 1000, firm being the full strength every close ran with before) and writes it back
// to full before the gripper next opens. The hold after the close is the same small squeeze at every level.
// Who chooses, in this order (ResolveGripStrength): the task's words ("gently pick up the bag"), a Settings choice other
// than Auto (Settings > Grasp > Grip strength, saved in this browser), the AI's grip_strength for the object
// (GraspChoice.ts). None of them: no level is sent, and the close runs at full strength as before.
export type GripStrengthName = "gentle" | "normal" | "firm";
export type GripStrengthSetting = GripStrengthName | "auto";
export const GripStrengthNames: GripStrengthName[] = ["gentle", "normal", "firm"];
// The bridge's grip_strength_version (GripStrength.py Version): a gripper close carries "grip" only to a bridge reporting it.
export const GripStrengthVersion = "torque-limit-v1";
// The gripper's Torque_Limit by level, as GripStrength.py has them (TestGripStrength.mjs holds the two files to each other).
export const GripStrengthLimits: Record<GripStrengthName, number> = { gentle: 300, normal: 600, firm: 1000 };
export const GripStrengthWords: Record<GripStrengthName, string> = {
  gentle: "gentle (30% of the gripper's strength)", normal: "normal (60% of the gripper's strength)", firm: "firm (the gripper's full strength)" };

const GripStrengthKey = "GripStrength";
export const GripStrengthChoices: { Value: GripStrengthSetting; Label: string }[] = [
  { Value: "auto", Label: "Auto (the AI picks by the object)" },
  { Value: "gentle", Label: "Gentle (30%)" },
  { Value: "normal", Label: "Normal (60%)" },
  { Value: "firm", Label: "Firm (full strength)" }];

export function NormalizeGripStrength(Value: unknown): GripStrengthSetting {
  return Value === "auto" || GripStrengthNames.includes(Value as GripStrengthName) ? Value as GripStrengthSetting : "auto";
}
export function ReadGripStrength(): GripStrengthSetting {
  return NormalizeGripStrength(ReadDashboardSetting(GripStrengthKey));
}
export function SaveGripStrength(Value: GripStrengthSetting) {
  SaveDashboardSetting(GripStrengthKey, NormalizeGripStrength(Value));
}

// Words that say how to grip only count in the part of the task about the grasp. A fallback ("If the grasp is refused or
// misses, gently push the cup toward the basket", Q24 2026-12-04 09:15: the close went gentle) or a push, nudge or slide
// is another action: its sentence, or its clause, is left out (GraspWords).
const FallbackSentence = /^\s*(if|when|unless|otherwise|or else|else|in case|should|failing that)\b/;
const NotGraspClause = /\b(push(es|ed|ing)?|nudg(e|es|ed|ing)|slid(e|es|ing)|tap(s|ped|ping)?|knock(s|ed|ing)?|tip(s|ped|ping)? (it|the)|sweep(s|ing)?|roll(s|ed|ing)? (it|the))\b/;
/** The task's words about the grasp itself: every sentence and clause but a fallback's or a push's. */
export function GraspWords(Task: string): string {
  return Task.toLowerCase().split(/[.;!?\n]+/).filter(Sentence => !FallbackSentence.test(Sentence))
    .flatMap(Sentence => Sentence.split(/,|\b(?:and then|then|and)\b/)).filter(Clause => !NotGraspClause.test(Clause)).join(" , ");
}

/** The level a task's words ask for ("gently grab the bag", "grip it firmly"), or null when they name none. Only the
 * words about the grasp count (GraspWords): not a fallback's or a push's. */
export function TaskGripStrength(Task: string): GripStrengthName | null {
  const Text = GraspWords(Task);
  if (/\b(gentl[ey]|soft(ly)?|light(ly)?|delicate(ly)?|careful(ly)?|without (crushing|squashing|squeezing)|(do not|don't|dont) (crush|squash|squeeze))\b/.test(Text)) return "gentle";
  if (/\b(firm(ly)?|tight(ly)?|hard|strong(ly)?|full (strength|force))\b/.test(Text)) return "firm";
  return null;
}

/** The level the model's grip_strength names ("gentle", "Firm", "medium"), or null when it names none. */
export function AiGripStrength(Value: unknown): GripStrengthName | null {
  if (typeof Value !== "string") return null;
  const Text = Value.trim().toLowerCase();
  if (GripStrengthNames.includes(Text as GripStrengthName)) return Text as GripStrengthName;
  if (/^(soft|light|low|delicate|weak|gently|softly|lightly)$/.test(Text)) return "gentle";
  if (/^(medium|moderate|default|regular|normally)$/.test(Text)) return "normal";
  if (/^(hard|strong|tight|high|full|max|maximum|firmly|tightly)$/.test(Text)) return "firm";
  return null;
}

// Level: what a gripper close of the task is sent with (null: none, full strength as before). By: who chose it.
export type GripChoice = { Level: GripStrengthName | null; By: "task" | "setting" | "ai" | null };

/** The task's grip strength: its words, else a Settings choice other than Auto, else the AI's, else none. */
export function ResolveGripStrength(From: { Words?: GripStrengthName | null; Setting?: GripStrengthSetting | null; Ai?: GripStrengthName | null }): GripChoice {
  if (From.Words) return { Level: From.Words, By: "task" };
  if (From.Setting && From.Setting !== "auto") return { Level: From.Setting, By: "setting" };
  if (From.Ai) return { Level: From.Ai, By: "ai" };
  return { Level: null, By: null };
}

/**
 * The "grip" a gripper move from fraction From to fraction To (0 closed, 1 open) is sent with: the task's level, only for a
 * move that closes, and only to a bridge that takes it (its grip_strength_version). Null: nothing is sent with the move.
 */
export function CloseGrip(Choice: GripChoice | null | undefined, From: number, To: number, BridgeVersion: unknown): GripStrengthName | null {
  return Choice?.Level && To < From && BridgeVersion === GripStrengthVersion ? Choice.Level : null;
}

const ByWords: Record<NonNullable<GripChoice["By"]>, string> = { task: "the task's words", setting: "Settings", ai: "the AI's choice for this object" };
/** For the approval card and the log: "Grip strength: gentle (30% of the gripper's strength), the AI's choice for this object". */
export function GripChoiceText(Choice: GripChoice): string | null {
  return Choice.Level && Choice.By ? `Grip strength: ${GripStrengthWords[Choice.Level]}, ${ByWords[Choice.By]}` : null;
}
