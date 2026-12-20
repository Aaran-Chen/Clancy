import { WristPresetWords, type GraspPlan, type WristPresetName } from "./GraspPlan";
import { AiGripStrength, GripStrengthWords, type GripStrengthName } from "./GripStrength";
import { AiWristPreset, type WristChoice } from "./WristPreset";

// GRASP CHOICES: what the AI decides about a grasp from what the object IS (its name, how it looks in the image), which
// the measurements cannot tell. 2026-11-13, Aaran: "when grasping something, it can determine how hard the gripper should
// press. Like for the bag of chips, maybe it doesn't need to press at its max servo strength", and "for stuff like the
// popcorn bag, make it so it will intelligently figure out what wrist angle, because for the popcorn bag it's probably not
// the best idea to use a horizontal wrist angle to the table" (a bag standing up measures like a can, so Auto planned it level).
// The model's reply carries two keys beside task_status: "wrist_preset" (GraspPlan.ts GraspRules.WristPresets) and
// "grip_strength" (GripStrength.ts). They are not part of motion_proposal: the NEXT STEP's JSON is still copied exactly.
// The app takes them where neither the task's words nor Settings chose (WristPreset.ts ResolveWristPreset, GripStrength.ts
// ResolveGripStrength): the grasp is planned with the wrist preset (planned again when the plan the model was shown used
// another one, App.tsx), and the gripper closes with the grip strength.
export type GraspChoice = { Wrist: WristPresetName | null; Grip: GripStrengthName | null };
export const NoGraspChoice: GraspChoice = { Wrist: null, Grip: null };

const RecordOf = (Value: unknown): Record<string, unknown> | null => Value !== null && typeof Value === "object" && !Array.isArray(Value)
  ? Value as Record<string, unknown> : null;

/**
 * The reply's grasp choices (its parsed JSON): "wrist_preset" and "grip_strength" beside task_status, or inside a
 * "grasp_choice" object or motion_proposal, where a model may put them. A key that is missing, null or names nothing the
 * app knows is null: the app then chooses as before (the wrist by the object's shape, the close at full strength).
 */
export function ReadGraspChoice(Parsed: unknown): GraspChoice {
  const Reply = RecordOf(Parsed);
  if (!Reply) return NoGraspChoice;
  const Places = [Reply, RecordOf(Reply.grasp_choice), RecordOf(Reply.motion_proposal)].filter((Place): Place is Record<string, unknown> => Place !== null);
  const First = <T,>(Keys: string[], Read: (Value: unknown) => T | null): T | null => {
    for (const Place of Places) for (const Key of Keys) { const Value = Read(Place[Key]); if (Value) return Value; }
    return null;
  };
  return { Wrist: First(["wrist_preset", "wristPreset", "wrist_angle", "wrist"], AiWristPreset),
    Grip: First(["grip_strength", "gripStrength", "grip_force", "grip"], AiGripStrength) };
}

// The system prompt's rule (App.tsx AiSystemPromptBase). Two contrasting examples, and none in the reply's JSON shape: the
// model copies an example's values (it copied a -45 wrist pitch into grasps the arm could not reach).
export const GraspChoiceRule = "GRASP CHOICES: when the task is to grasp, pick up or carry an object, add two keys to your reply beside task_status, chosen from what the object IS (its name and how it looks in the image), not from its measured size: \"wrist_preset\" and \"grip_strength\". "
  + "wrist_preset is how the wrist comes at the object: \"horizontal\" (level with the ground) for rigid things gripped across their sides (a can, a bottle, a jar, a cup, a tube, a box standing up), where the jaws can come down just short of it and push in level until it rests against the gripper (the PUSH-IN APPROACH); \"above\" (straight down) for flat or low things and for soft or deformable things whose top is the best place to grip (a bag of chips or popcorn, a pouch, a cloth, a sponge); \"angled\" (45 deg down) for anything between, and for a soft thing too tall to reach from above. A soft bag is never \"horizontal\", even standing upright: gripped level across its middle it bulges and slips. "
  + "grip_strength is how hard the jaws press when they close: \"gentle\" for anything that crushes, dents or bursts (a bag of chips or popcorn, a paper or foam cup, an empty can, soft fruit, an egg, thin plastic), \"normal\" for ordinary things (a full can, a box, a plastic bottle, a marker), \"firm\" for heavy, rigid or slippery things (a full glass bottle, a tool, a metal part). "
  + "Soft or crushable things (crumpled paper, an empty wrapper, a thin bag) are \"gentle\" too, and get a lighter, PARTIAL close: the app then closes the jaws only partway on them (about 30% open, further when the object is narrower than the jaws would be there) instead of fully, and its NEXT STEP's close says so; copy that gripper value, do not close further. "
  + "Give both in your first reply of the task and keep the same values in later replies, e.g. \"wrist_preset\":\"above\",\"grip_strength\":\"gentle\" for a bag of chips, or \"wrist_preset\":\"horizontal\",\"grip_strength\":\"normal\" for a can. They are not part of motion_proposal: the NEXT STEP's JSON is still copied exactly. "
  + "The app plans the grasp with your wrist_preset (the GRASP PLAN's WRIST PRESET line says which preset it used: if it is not yours, the app plans the grasp again and gives you its new NEXT STEP), and closes the gripper with your grip_strength, unless the user's task or Settings chose them. Leave a key out when you cannot tell what the object is: the app then picks the wrist by the object's measured shape and closes at full strength.";

/** Whether a plan was made with preset Name: then the AI naming it changes nothing, and nothing is planned again. */
export function PlannedWithPreset(Plan: GraspPlan | null | undefined, Name: WristPresetName): boolean {
  return Plan?.WristPreset?.Name === Name;
}

/**
 * What the AI's wrist_preset does to the task (App.tsx, after a reply that names one).
 * "same": it is what the task already plans with; "overruled": the task's words or Settings chose another (they come first);
 * "closed": the jaws are closed on the object, too late to plan the grasp another way; "take": the task plans with it from now on.
 */
export function WristChoiceVerdict(Before: WristChoice, After: WristChoice, Ai: WristPresetName, Closed: boolean): "same" | "overruled" | "closed" | "take" {
  if (After.By !== "ai" || After.Preset !== Ai) return "overruled";
  if (Before.Preset === After.Preset) return "same";
  return Closed ? "closed" : "take";
}

/** The model's turn after the app planned the grasp again with its wrist_preset: the new TASK OBJECT line and NEXT STEP. */
export function WristReplanPrompt(Ai: WristPresetName, Label: string, TaskLine: string, Reminder: string | null): string {
  return [`WRIST PRESET: you chose "${Ai}" (${WristPresetWords[Ai]}) for the ${Label}, and the GRASP PLAN you were given was made with another wrist preset. The app has planned the grasp again with yours. The earlier GRASP PLAN, its points and its NEXT STEP no longer apply: do not use them.`,
    TaskLine, Reminder ?? "",
    "Reply again with the same JSON shape: your motion_proposal is this new NEXT STEP's JSON copied exactly, and keep your wrist_preset and grip_strength."].filter(Boolean).join("\n");
}

/** For the log and the session record: what was taken from a reply's choices. */
export function GraspChoiceText(Choice: GraspChoice): string {
  return [Choice.Wrist ? `wrist ${WristPresetWords[Choice.Wrist]}` : null, Choice.Grip ? `grip ${GripStrengthWords[Choice.Grip]}` : null].filter(Boolean).join(", ");
}
