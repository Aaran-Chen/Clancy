import type { ChatContentPart, ChatMessage } from "./OllamaChat";
import type { Waypoint } from "./ClancyQuickBridge";
import { CheckWaypoint, DescribeMeasure, ExtractJson, GridToPixel, QuickFacts, WaypointsLine, type Parsed, type QuickFrame } from "./ClancyQuick";
import { ArmSides, type ArmSide, type DualArmReply, type DualBridge, type DualMeasureReply, type DualMeasuredTarget, type DualStep, type DualStepResult, type DualWaypoint,
  type RunDualReply, type RunDualRequest } from "./ClancyDualBridge";
import { ArmReaches, BestArm, DualFacts, ExpandRecipe, ParseRecipe, PhaseList, ReachCm, RecipeNames, RecipeRules, WorkPoint, type DualPhase, type DualPlan, type RecipeCall } from "./ClancyDualRecipes";

export { ArmSides, DualFacts, PhaseList };
export type { ArmSide, DualBridge, DualPhase, DualPlan, DualWaypoint };

// CLANCY DUAL (Aaran 2026-12-17 ~15:45 UTC: "I want the dual-arm agent to work on creating a framework that allows Quan to
// control both arms in order to do more advanced tasks (like grabbing, holding down a bag with one arm and then opening the
// zipper with another arm, or, say, grabbing a larger item)"; ~15:50: "It needs to be actually efficient and
// time-effective, okay?"): Qwen plans for BOTH arms at once, and both arms move at once.
//   1 Look & point  ONE model call: Qwen sees the head camera frame and the task, names the next step (which may use both
//                   arms), 0-4 things it needs measured, and, when the step is a two-arm move Clancy knows by heart, the
//                   RECIPE for it (lib/ClancyDualRecipes.ts). Or says done.
//   2 Measure       ONE bridge call (/dual_measure): every target's shape, the surface point under Qwen's pixel, and each
//                   arm's reach to it.
//   3 Plan          a recipe: the app writes both arms' waypoints from the measurements (no second model call).
//                   Anything else: Qwen writes the two-arm plan: its roles (e.g. stabilizer / manipulator) and PHASES. A
//                   phase is one waypoint list per arm, run at the same time; the next phase starts when BOTH arms
//                   finished theirs (a sync). An empty list holds that arm still (torque on: a press or a grip stays).
//                   "lockstep": the two arms move together and take the same time (two hands on one item).
//   4 Run           ONE bridge call for the whole plan (/run_dual, back end/DualRoute.py): both arms' lists with the sync
//                   points in them. The bridge checks BOTH lists before either arm moves (a plan that cannot run moves
//                   nothing), runs both arms at the same time, and stops both if either stops. Only a phase marked
//                   check "contact" (the squeeze before a two-hand lift) splits the plan in two calls, so the lift is
//                   sent only when both hands met the item.
//   5 Next          a step Qwen marked final ends the task when it finished: no further look. Else it looks again.
// A plan that did not finish (refused, or an arm stopped) goes back to Qwen with the reason and where each arm is.
// Qwen's numbers go to the bridge as they are: this file never edits a waypoint. Pure apart from the injected calls:
// TestClancyDual.mjs runs it against a mock bridge.

// Logged at each task's start (a task keeps the code it started with).
export const DualLoopVersion = "dual-v2-2026-12-17";
export const DualLimits = { MaxSteps: 6, MaxPhases: 10, MaxWaypointsPerArm: 16, MaxReplans: 2, MaxBadReplies: 1, MaxTargets: 4, MaxMeasureFails: 2, CloseCm: 8 };

// ---------- the plan ----------

const IsNum = (Value: unknown): Value is number => typeof Value === "number" && Number.isFinite(Value);
const Obj = (Value: unknown): Record<string, unknown> | null => Value && typeof Value === "object" && !Array.isArray(Value) ? Value as Record<string, unknown> : null;
type AbsMove = Extract<Waypoint, { x: number }>;
const IsAbs = (W: DualStep): W is AbsMove => "x" in W && !("action" in W);
const IsBy = (W: DualStep): W is { dx?: number; dy?: number; dz?: number; pitch?: number } => !("action" in W) && !("x" in W) && !("pose" in W) && !("sync" in W) && ("dx" in W || "dy" in W || "dz" in W);
const IsPress = (W: DualStep): W is Extract<DualWaypoint, { action: "press_down" | "push" }> => "action" in W && (W.action === "press_down" || W.action === "push");

/** One waypoint of a two-arm list checked for shape only (its numbers kept exactly), or why not. */
export function CheckDualWaypoint(Value: unknown, Index: number): string | null {
  const W = Obj(Value);
  if (!W) return `waypoint ${Index} is not an object`;
  if (W.action === "push") {
    const Along = ["dx", "dy", "dz"].map(Key => W[Key] ?? 0);
    if (!Along.every(IsNum)) return `waypoint ${Index}: push needs dx, dy, dz as numbers (cm)`;
    const Length = Math.hypot(...(Along as number[]));
    return Length >= 0.2 && Length <= 6 ? null : `waypoint ${Index}: a push goes 0.2 to 6 cm (dx, dy, dz together), got ${Length.toFixed(2)}`;
  }
  if (!("action" in W) && !("pose" in W) && !("x" in W) && ("dx" in W || "dy" in W || "dz" in W)) {
    for (const Key of ["dx", "dy", "dz", "pitch"]) if (W[Key] != null && !IsNum(W[Key])) return `waypoint ${Index}: ${Key} must be a number`;
    return null;
  }
  if (W.action === "checkpoint") return `waypoint ${Index}: no checkpoint in a two-arm plan (use phases; "check": "contact" on a phase pauses after it)`;
  return CheckWaypoint(Value, Index);
}

function CheckArmList(Value: unknown, Side: ArmSide, Phase: number): string | null {
  if (Value == null) return null;
  if (!Array.isArray(Value)) return `phases[${Phase}].${Side} must be a list of waypoints`;
  if (Value.length > DualLimits.MaxWaypointsPerArm) return `phases[${Phase}].${Side}: at most ${DualLimits.MaxWaypointsPerArm} waypoints per arm per phase`;
  for (let Index = 0; Index < Value.length; Index += 1) {
    const Problem = CheckDualWaypoint(Value[Index], Index);
    if (Problem) return `phases[${Phase}].${Side} ${Problem}`;
    const W = Value[Index] as Record<string, unknown>;
    // RouteRunner.PoseTargets / ShowPointCm: the basket drop and the show pose are the right arm's; show stops a route.
    if (W.pose === "show") return `phases[${Phase}].${Side} waypoint ${Index}: no show pose in a two-arm plan`;
    if (Side === "left" && W.pose === "basket") return `phases[${Phase}].left waypoint ${Index}: the basket pose is the right arm's only`;
    if (W.look_after) return `phases[${Phase}].${Side} waypoint ${Index}: no look_after in a two-arm plan`;
  }
  return null;
}

export function ParseDualPlan(Text: string): Parsed<DualPlan> {
  let Data: Record<string, unknown> | null;
  try { Data = Obj(ExtractJson(Text)); } catch (Failure) { return { Ok: false, Error: (Failure as Error).message }; }
  if (!Data) return { Ok: false, Error: "the reply is not a JSON object" };
  if (!Array.isArray(Data.phases) || !Data.phases.length) return { Ok: false, Error: "no phases" };
  if (Data.phases.length > DualLimits.MaxPhases) return { Ok: false, Error: `at most ${DualLimits.MaxPhases} phases` };
  const Phases: DualPhase[] = [];
  for (const [Index, Each] of Data.phases.entries()) {
    const P = Obj(Each);
    if (!P) return { Ok: false, Error: `phases[${Index}] is not an object` };
    for (const Side of ArmSides) {
      const Problem = CheckArmList(P[Side], Side, Index);
      if (Problem) return { Ok: false, Error: Problem };
    }
    const Left = (P.left ?? []) as DualWaypoint[], Right = (P.right ?? []) as DualWaypoint[];
    if (!Left.length && !Right.length) return { Ok: false, Error: `phases[${Index}] has no waypoints for either arm` };
    const Lockstep = P.lockstep === true || P.lockstep === "true";
    if (Lockstep) {
      if (Left.length !== Right.length) return { Ok: false, Error: `phases[${Index}] is lockstep: both arms need the same number of waypoints (left ${Left.length}, right ${Right.length})` };
      if (![...Left, ...Right].every(W => IsAbs(W) || IsBy(W))) return { Ok: false, Error: `phases[${Index}] is lockstep: moves only (x, y, z, pitch or dx, dy, dz), no actions or poses` };
    }
    const Check = P.check === "contact" ? "contact" : null;
    if (Check && ![...Left, ...Right].some(IsPress)) return { Ok: false, Error: `phases[${Index}] has "check": "contact" but no press_down or push to check` };
    Phases.push({ Name: typeof P.name === "string" && P.name.trim() ? P.name.trim() : `phase ${Index + 1}`, Left, Right, Lockstep, ...(Check ? { Check } : {}) });
  }
  const Roles = Obj(Data.roles) ?? {};
  const Role = (Side: ArmSide) => typeof Roles[Side] === "string" && (Roles[Side] as string).trim() ? (Roles[Side] as string).trim() : "unassigned";
  return { Ok: true, Value: { Reasoning: typeof Data.reasoning === "string" ? Data.reasoning.trim() : "", Roles: { left: Role("left"), right: Role("right") }, Phases } };
}

/** The last absolute move of an arm's list (where its tool point ends the phase), or null (a pose, or moves by, after it). */
export function LastMoveOf(List: DualWaypoint[]): AbsMove | null {
  for (let I = List.length - 1; I >= 0; I -= 1) { const W = List[I]; if (IsAbs(W)) return W; if ("pose" in W || IsBy(W) || IsPress(W)) return null; }
  return null;
}

/** App-side notes only, never a refusal (the bridge's checks decide): a phase whose two tool points end closer than
 * DualLimits.CloseCm (outside lockstep, where two hands on one item are meant to be close), an arm working past the
 * other arm's pan axis, or a waypoint beyond its arm's reach (the other arm's job). */
export function DualWarnings(Plan: DualPlan): string[] {
  const Out: string[] = [];
  Plan.Phases.forEach((Phase, I) => {
    const L = LastMoveOf(Phase.Left), R = LastMoveOf(Phase.Right);
    if (L && R && !Phase.Lockstep) {
      const Gap = Math.hypot(L.x - R.x, L.y - R.y, L.z - R.z);
      if (Gap < DualLimits.CloseCm) Out.push(`phase ${I + 1} (${Phase.Name}): the tool points end ${Gap.toFixed(1)} cm apart`);
    }
    for (const Side of ArmSides) {
      const Moves = PhaseList(Phase, Side).filter(IsAbs);
      const Across = Moves.find(W => Side === "right" ? W.x > DualFacts.PanAxis.left.x : W.x < DualFacts.PanAxis.right.x);
      if (Across) Out.push(`phase ${I + 1} (${Phase.Name}): the ${Side} arm reaches past the other arm's pan axis (X ${Across.x})`);
      const Far = Moves.find(W => ReachCm(W, Side) > QuickFacts.MaxReachCm + QuickFacts.ReachMarginCm);
      if (Far) Out.push(`phase ${I + 1} (${Phase.Name}): the ${Side} arm's waypoint (${Far.x}, ${Far.y}) is ${ReachCm(Far, Side).toFixed(1)} cm from its pan axis (it reaches ${QuickFacts.MaxReachCm})`);
    }
  });
  return Out;
}

const Signed = (Value: number | undefined) => `${(Value ?? 0) >= 0 ? "+" : ""}${Value ?? 0}`;
/** One step of an arm's list in a few characters. */
export function DualStepLine(W: DualStep): string {
  if ("sync" in W) return `[sync ${W.sync}${W.lockstep ? ", lockstep" : ""}]`;
  if ("action" in W && W.action === "press_down") return `press_down${W.max_cm != null ? ` ${W.max_cm}` : ""}${W.hold ? " hold" : ""}`;
  if ("action" in W && W.action === "push") return `push (${Signed(W.dx)}, ${Signed(W.dy)}, ${Signed(W.dz)})${W.hold === false ? "" : " hold"}`;
  if (IsBy(W)) return `by (${Signed(W.dx)}, ${Signed(W.dy)}, ${Signed(W.dz)})`;
  return WaypointsLine([W as Waypoint]);
}
/** An arm's list in one line; "hold" when empty. */
export function DualWaypointsLine(List: DualStep[]): string {
  return List.length ? List.map(DualStepLine).join(" → ") : "hold";
}

/** One line per phase ("1 approach [lockstep]: L (…) → close | R hold"). */
export function PlanLines(Plan: DualPlan): string[] {
  return Plan.Phases.map((P, I) => `${I + 1} ${P.Name}${P.Lockstep ? " [lockstep]" : ""}${P.Check ? " [check contact]" : ""}: L ${DualWaypointsLine(P.Left)} | R ${DualWaypointsLine(P.Right)}`);
}

// ---------- prompts ----------

export const DualLookSystemPrompt = [
  "You are Clancy, a robot with TWO arms (a left arm and a right arm, each with soft gripper jaws) and a head camera, doing the user's task one step at a time.",
  "Two arms make harder tasks possible: one arm holds something down or steady while the other works on it (hold a bag down and pull its zipper open); both arms take one large item between them and lift or carry it; or each arm does its own part at the same time.",
  "Reply with JSON only, no other text:",
  '{"reasoning": "<15 words at most>", "previous_done": true | false | null, "done": false, "step": "<the NEXT step in 15 words at most, saying what each arm does>", "final": true | false, "targets": [{"label": "<short name>", "point": [x, y], "kind": "item" | "spot"}, ...], "recipe": {...} | null}',
  `targets: 0 to ${DualLimits.MaxTargets} things the step needs measured. A recipe names them by number: 1 is the FIRST target in your list, 2 the second.`,
  '  kind "item": a whole thing to grab, lift, or put something on: point at the middle of its top face (its size is measured).',
  '  kind "spot": a place to work at: a part of a bigger thing (a zipper pull, a handle, a lid\'s edge), the place to press to hold something down, where a pull ends, or a bare desk spot. The exact surface point under your point is used, so point precisely.',
  "point: integers on a 0-1000 grid over the image (0,0 top-left, 1000,1000 bottom-right). Two targets are never the same point.",
  "recipe: a two-arm move Clancy knows by heart, much faster and more precise than a written plan. ALWAYS name it when the step is one of these two: one arm holds something still while the other pulls, drags or slides a part to a spot (hold_and_pull); both arms lift one wide item (lift_together). Only for anything else: null, and the plan is written next.",
  '  {"name": "hold_and_pull", "hold": <target number>, "grab": <target number>, "pull_to": <target number>, "grip": "pinch" | "push", "hold_arm": "auto"}: one arm presses down on the hold spot and stays there; the other takes the part at the grab spot and pulls it in a straight line to the pull_to spot; then both let go. All three targets are spots.',
  "    For a zipper: grab is the zipper pull, pull_to is the spot on the zipper line where the pull should end, hold is a spot on the bag beside where the zipper STARTS (the end the pull moves away from), at least 5 cm from the zipper line.",
  '    grip "pinch" closes the jaws on the part; "push" pushes it along with a fingertip (a slider too small or too flat to pinch). hold_arm "auto" lets the arms be chosen by reach ("left" or "right" to force one).',
  '  {"name": "lift_together", "item": <target number>, "place": <target number or null>, "lift_cm": 8, "keep": false}: for ONE light item too wide for one gripper (wider than 9 cm): both arms push in from its left and right sides until they hold it, lift it together, carry it to place (a spot, or an item it goes on; null: it is set back down where it was) and let go. keep true: it stays lifted, held by both arms. item is kind "item".',
  "final: true when this step is the last one the task needs (a two-arm task is usually ONE step): the task then ends when it has run, with no further look. false only when another step must follow it.",
  "Every word you write costs time: keep reasoning and step short.",
  "The cameras already see the whole workspace: never plan a scan or a search with the arms.",
  "previous_done: whether the previous step happened (false ONLY when it obviously did not); null when there was none.",
  'When the task is complete: {"reasoning": "...", "previous_done": ..., "done": true, "summary": "<what was done, and what was not and why>"}.',
].join("\n");

export function DualPlanSystemPrompt(): string {
  const F = QuickFacts, P = DualFacts.PanAxis, R = RecipeRules;
  return [
    "You are Clancy's two-arm motion planner. You write BOTH arms' motion for one step of the user's task. Reply with JSON only:",
    '{"reasoning": "<short>", "roles": {"left": "<e.g. stabilizer: holds the bag down>", "right": "<e.g. manipulator: pulls the zipper>"}, "phases": [{"name": "<short>", "left": [waypoints], "right": [waypoints], "lockstep": false}, ...]}',
    "PHASES are the sync points. Within a phase both arms run their own waypoint list AT THE SAME TIME; the next phase starts only when BOTH arms have finished theirs. Use as few phases as the step needs: a new phase only where one arm must wait for the other.",
    "  An empty list ([]) holds that arm still where it is, torque on: a press stays pressed and a grip stays closed. That is how one arm holds something while the other works.",
    "  lockstep: true (two hands on one item): both lists have the SAME number of waypoints, moves only; the two arms move together and are timed to take the same time. Give both arms the same displacement at each waypoint, 3 cm or less a waypoint, so the item stays level.",
    '  "check": "contact" on a phase with a press_down or push: the plan goes on past it only if every one of them met something; otherwise you re-plan.',
    "  The whole plan is checked before anything moves; if either arm stops, both stop where they are and you re-plan from there.",
    "Waypoint kinds (each arm runs its own in order, exactly as written):",
    '  {"x": cm, "y": cm, "z": cm, "pitch": deg, "jaws": cm (optional), "wrist": "flipped" | "normal" (optional)}',
    '  {"dx": cm, "dy": cm, "dz": cm}: a move BY that much from where the arm is (any left out is 0). After a press_down or a push the arm is wherever it met the item, so every move after one is a move by, until a pose.',
    '  {"action": "open", "jaws": cm}   {"action": "close", "grip": "gentle" | "normal"}',
    `  {"action": "press_down", "max_cm": ${R.HoverCm + R.HoldPressCm}, "hold": true}: the tool straight down until it meets the item or the desk (max_cm at most 6) and it STAYS there pressing: a hold-down. Start it 4 cm above the spot. Without "hold" it backs off 0.5 cm (a touch).`,
    '  {"action": "push", "dx": cm, "dy": cm, "dz": cm}: the tool along that line until it meets something, at most its length (6 cm), and it stays there pressing: one hand of a two-hand squeeze.',
    '  {"pose": "ready"} (out of the camera\'s view, the jaws as they are)   {"pose": "home"}   {"pose": "basket"}: the RIGHT arm only.',
    "Frame: the head camera's desk frame in cm, the SAME for both arms; +X is toward the left arm, -X toward the right arm, +Y forward, +Z up. The desk top is at Z " + F.DeskZCm + ".",
    `The right arm's pan axis is at about X ${P.right.x} Y ${P.right.y}; the left arm's at about X ${P.left.x} Y ${P.left.y}. Each target comes with its distance from EACH arm's pan axis, the steepest pitch each arm reaches it with, and the best arm for it: give a target to that arm, and never use a pitch steeper than that arm's.`,
    `Reach by pitch, at desk height, as distance from that arm's pan axis: ${F.DeskReachCm.map(([Pitch, Reach]) => `${Pitch} deg: ${Reach} cm`).join(", ")}; never more than ${F.MaxReachCm} cm.`,
    "x, y, z is the tool point: the centre of the fixed finger's tip pad. pitch: wrist pitch, 0 level, -90 jaws straight down.",
    `Gripper (each arm): soft fingers ${F.FingerWidthCm} cm wide, ${F.FingerLengthCm} cm long; jaws open up to ${F.MaxJawOpeningCm} cm between the pads; a full close leaves ${F.FullCloseGapCm} cm. The jaws close sideways: across the line from that arm's base to the item (about along X for things in front of the robot).`,
    "Keep the arms apart: each arm works on its own side where it can (the right arm at lower X, the left at higher X); when both work near the middle, keep their tool points at least 8 cm apart, except two hands on one item. Never cross one arm over the other.",
    "Recipes (adapt them to the step):",
    `  hold down (stabilizer): a move to ${R.HoverCm} cm above the spot with "jaws": ${R.ClosedJawsCm} (closed), then the press_down with hold; in the next phases its list is [] (it keeps pressing) while the other arm works; at the end {"dz": ${R.LiftAfterCm}}, then ready. In that first phase the other arm only comes to hover above its part: it goes down and grabs in the NEXT phase, once the hold is on.`,
    `  grab a small part and pull (manipulator, e.g. a zipper pull or a tab): above it with "jaws": ${R.PinchJawsCm}, straight down to ${R.PinchDepthCm} cm below its top, close normal, then pull it in a straight line TOWARD the spot where it should end (a target: check the sign of each step against that spot's X and Y) in waypoints ${R.StageCm} cm apart, then open, up 5 cm, ready.`,
    `  two hands on one large item (wider than the jaws): each arm with "jaws": ${R.ClosedJawsCm}, above then down to a point ${R.StandoffCm} cm outside the item's side face (the right arm on its -X side, the left on its +X side: centre X -/+ (half its X width + ${R.StandoffCm})), 1 to 3 cm over its bottom; then one phase with "check": "contact" where each pushes inward (right {"action": "push", "dx": ${R.StandoffCm + R.SqueezeCm}}, left {"action": "push", "dx": ${-(R.StandoffCm + R.SqueezeCm)}}); then lockstep phases of moves by (the same dz, or dx and dy, on both arms) to lift, carry and lower; then each a move by ${R.LetGoCm} cm outward, {"dz": 6}, ready.`,
    "  each arm its own item at the same time: one phase, each arm's whole pick and place in its own list.",
    "  one arm only: the other arm's lists are [] (it stays) or it goes to ready first, out of the way.",
    "Grasp height: the pads close ON the item, between its bottom and its top, never above its top.",
    // A worked example (2026-12-17: three plans the real Qwen wrote for this step without one each parsed and each was
    // wrong: the pull away from its end spot, the grab before the hold was on, both arms pressing).
    "A worked example, for the SHAPE of a plan (your numbers come from the targets you are given, never from here). Step: hold the bag down and pull its zipper open. Targets: a hold spot at X 11 Y 27 Z 2.6 (best arm left), the zipper pull at X 8 Y 33 Z 2.8 and the zipper's end at X -6 Y 33 Z 2.8 (best arm right for the pull as a whole):",
    '{"reasoning": "left holds beside the zipper start; right pinches the pull and takes it from X 8 to X -6, so every pull step lowers X", "roles": {"left": "stabilizer: holds the bag down", "right": "manipulator: pulls the zipper"}, "phases": ['
      + '{"name": "hold, and hover over the pull", "left": [{"x": 11, "y": 27, "z": 6.6, "pitch": -70, "jaws": 1.2}, {"action": "press_down", "max_cm": 5.2, "hold": true}], "right": [{"x": 8, "y": 33, "z": 7.8, "pitch": -60, "jaws": 4}]}, '
      + '{"name": "grab and pull", "left": [], "right": [{"x": 8, "y": 33, "z": 2.2, "pitch": -60}, {"action": "close", "grip": "normal"}, {"x": 4, "y": 33, "z": 2.5, "pitch": -60}, {"x": 0, "y": 33, "z": 2.5, "pitch": -60}, {"x": -4, "y": 33, "z": 2.5, "pitch": -60}, {"x": -6, "y": 33, "z": 2.5, "pitch": -60}]}, '
      + '{"name": "let go", "left": [{"dz": 5}, {"pose": "ready"}], "right": [{"action": "open", "jaws": 6}, {"x": -6, "y": 33, "z": 7.5, "pitch": -60}, {"pose": "ready"}]}]}',
    "Start with the arms where they are (see the arm states). End the step with both arms at {\"pose\": \"ready\"} in the last phase, unless the task wants something still held.",
    "Use hundredths precisely (e.g. 12.34): your numbers are used exactly as written.",
  ].join("\n");
}

const PitchText = (Pitch: number | null | undefined) => Pitch == null ? "none found" : `${Pitch.toFixed(1)} deg`;

/** A measured target for the planner: what it is, where, each arm's reach to it and the arm it suits (by reach). */
export function DescribeDualTarget(T: DualMeasuredTarget): string {
  const Lines: string[] = [];
  const Point = T.point_cm, Item = T.item;
  if (T.kind === "item" && Item?.ok) {
    Lines.push(DescribeMeasure(T.label, { ...Item, reach: null }));
    if (Point) Lines.push(`Surface under your point: X ${Point.x.toFixed(2)} Y ${Point.y.toFixed(2)} Z ${Point.z.toFixed(2)}.`);
  } else if (Point) {
    Lines.push(`Spot: ${T.label}. Surface point: X ${Point.x.toFixed(2)} Y ${Point.y.toFixed(2)} Z ${Point.z.toFixed(2)} cm.`);
    if (Item?.ok && Item.size_cm && Item.center_cm) Lines.push(`It lies on a thing ${Item.size_cm.width.toFixed(1)} x ${Item.size_cm.length.toFixed(1)} x ${Item.size_cm.height.toFixed(1)} cm centred at X ${Item.center_cm.x.toFixed(2)} Y ${Item.center_cm.y.toFixed(2)}.`);
  } else return `${T.kind === "spot" ? "Spot" : "Item"}: ${T.label}. Not measured${Item?.reason ? ` (${Item.reason})` : ""}.`;
  for (const Side of ArmSides) {
    const R = T.reach?.[Side];
    const Name = Side === "right" ? "Right arm" : "Left arm";
    if (!R || R.error || R.distance_cm == null) { Lines.push(`${Name}: reach UNKNOWN${R?.error ? ` (${R.error})` : ""}.`); continue; }
    Lines.push(`${Name}: ${R.distance_cm.toFixed(2)} cm from its pan axis; steepest pitch there ${PitchText(R.grasp?.steepest_pitch)}, ${T.kind === "spot" ? "5" : "10"} cm above it ${PitchText(R.lift?.steepest_pitch)}${ArmReaches(T, Side) ? "" : " (OUT OF ITS REACH)"}.`);
  }
  const Best = BestArm(T);
  Lines.push(Best ? `Best arm: ${Best}.` : "Neither arm reaches it.");
  return Lines.join(" ");
}

// Unavailable: why no route can start on the arm now (the bridge's word: not connected, torque off, a fault), or null.
export type ArmState = { Holding: boolean; Pressing: boolean; Together: boolean; Last: string; Unavailable: string | null };
const Fresh = (): ArmState => ({ Holding: false, Pressing: false, Together: false, Last: "where it stands (start with a move or ready)", Unavailable: null });
export const FreshArms = (): Record<ArmSide, ArmState> => ({ right: Fresh(), left: Fresh() });
export function DescribeArms(Arms: Record<ArmSide, ArmState>): string {
  return ArmSides.map(Side => {
    const A = Arms[Side];
    if (A.Unavailable) return `The ${Side} arm: NOT AVAILABLE (${A.Unavailable}): give it nothing to do (every list of its is []), and name no recipe that needs both arms.`;
    return `The ${Side} arm: ${A.Last}; ${A.Holding ? "HOLDING something in its jaws (a close completed, no open since)" : "jaws holding nothing"}`
      + `${A.Pressing ? "; pressing down (a press_down with hold, no move since): leave with a move by" : ""}${A.Together ? "; pressing on an item's side (a push, no absolute move since): leave with a move by" : ""}.`;
  }).join("\n");
}

export function BuildDualPlanMessages(Task: string, Step: string, Targets: DualMeasuredTarget[], Arms: Record<ArmSide, ArmState>, Feedback: string | null = null): ChatMessage[] {
  const Lines = [`Task: ${Task}`, `Step: ${Step}`];
  Targets.forEach((T, I) => Lines.push(`Target ${I + 1}: ${DescribeDualTarget(T)}`));
  if (!Targets.length) Lines.push("No targets: the step needs no measured item.");
  Lines.push(DescribeArms(Arms));
  if (Feedback) Lines.push(Feedback);
  Lines.push(Feedback ? "Write a new two-arm plan for the rest of the step, from where the arms are now." : "Write the two-arm plan for this step.");
  return [{ role: "system", content: DualPlanSystemPrompt() }, { role: "user", content: Lines.join("\n") }];
}

export type DualLookTarget = { Label: string; Point: [number, number]; Kind: "item" | "spot" };
export type DualLookReply = { Reasoning: string; PreviousDone: boolean | null } &
  ({ Done: true; Summary: string } | { Done: false; Step: string; Final: boolean; Targets: DualLookTarget[]; Recipe: RecipeCall | null; RecipeError: string | null });

export function ParseDualLook(Text: string): Parsed<DualLookReply> {
  let Data: Record<string, unknown> | null;
  try { Data = Obj(ExtractJson(Text)); } catch (Failure) { return { Ok: false, Error: (Failure as Error).message }; }
  if (!Data) return { Ok: false, Error: "the reply is not a JSON object" };
  const Reasoning = typeof Data.reasoning === "string" ? Data.reasoning.trim() : "";
  const Prev = Data.previous_done ?? Data.previous_gone;
  const PreviousDone = Prev === true || Prev === "true" ? true : Prev === false || Prev === "false" ? false : null;
  if (Data.done === true || Data.done === "true")
    return { Ok: true, Value: { Done: true, Reasoning, PreviousDone, Summary: typeof Data.summary === "string" && Data.summary.trim() ? Data.summary.trim() : Reasoning || "Done." } };
  if (typeof Data.step !== "string" || !Data.step.trim()) return { Ok: false, Error: "no step (and done is not true)" };
  const Raw = Array.isArray(Data.targets) ? Data.targets : [];
  if (Raw.length > DualLimits.MaxTargets) return { Ok: false, Error: `at most ${DualLimits.MaxTargets} targets` };
  const Targets: DualLookTarget[] = [];
  for (const [Index, Each] of Raw.entries()) {
    const T = Obj(Each), Point = T?.point;
    if (!T || !Array.isArray(Point) || Point.length !== 2 || !Point.every(IsNum) || (Point as number[]).some(V => V < 0 || V > 1000))
      return { Ok: false, Error: `targets[${Index}].point must be [x, y] on the 0-1000 grid` };
    Targets.push({ Label: typeof T.label === "string" && T.label.trim() ? T.label.trim() : `target ${Index + 1}`, Point: [Point[0] as number, Point[1] as number], Kind: T.kind === "spot" ? "spot" : "item" });
  }
  // A recipe that cannot be read is not a bad reply: the step is then planned by Qwen itself (the slower path), and said.
  const Recipe = ParseRecipe(Data.recipe, Targets.length);
  return { Ok: true, Value: { Done: false, Reasoning, PreviousDone, Step: Data.step.trim(), Final: Data.final === true || Data.final === "true", Targets,
    Recipe: Recipe.Ok ? Recipe.Call : null, RecipeError: Recipe.Ok ? null : Recipe.Error } };
}

export type DualPrevious = { Step: string; Outcome: string };
export function BuildDualLookMessages(Input: { Task: string; Frame: QuickFrame; Previous: DualPrevious | null; Arms: Record<ArmSide, ArmState>; Feedback: string | null }): ChatMessage[] {
  const Lines = [`Task: ${Input.Task}`, `Image: ${Input.Frame.Width} x ${Input.Frame.Height} px, answer on the 0-1000 grid.`, DescribeArms(Input.Arms)];
  Lines.push(Input.Previous ? `Previous step: ${Input.Previous.Step} (${Input.Previous.Outcome}). Say in previous_done whether it happened.` : "previous_done: null (no previous step).");
  if (Input.Feedback) Lines.push(Input.Feedback);
  const Content: ChatContentPart[] = [{ type: "text", text: Lines.join("\n") }, { type: "image_url", image_url: { url: Input.Frame.Image } }];
  return [{ role: "system", content: DualLookSystemPrompt }, { role: "user", content: Content }];
}

// ---------- a plan as bridge requests ----------

/** Where a step of an arm's compiled list came from: phase and waypoint (0-based), or the sync before a phase. */
export type StepOrigin = { Phase: number; Index: number } | { Sync: number };
/** One /run_dual request: phases From..To (0-based, inclusive) of the plan. Checked: phase To has check "contact". */
export type DualPart = { From: number; To: number; Request: RunDualRequest; Origins: Partial<Record<ArmSide, StepOrigin[]>>; Checked: boolean };

/**
 * The plan as /run_dual requests: each arm's phases joined into one list with a sync between phases (named after the
 * phase it opens; lockstep phases open with a lockstep sync), an arm with nothing to do in the whole part left out (it
 * holds). ONE request for the whole plan, split only after a phase with check "contact" (the app decides there).
 * From: the first phase to send (the phases before it are done).
 */
export function CompileDual(Plan: DualPlan, Arms: Record<ArmSide, ArmState>, From = 0): DualPart[] {
  const Parts: DualPart[] = [];
  let Start = From;
  while (Start < Plan.Phases.length) {
    let End = Start;
    while (End < Plan.Phases.length - 1 && !Plan.Phases[End].Check) End += 1;
    const Request: RunDualRequest = { arms: {} };
    const Origins: Partial<Record<ArmSide, StepOrigin[]>> = {};
    for (const Side of ArmSides) {
      const Steps: DualStep[] = [], Where: StepOrigin[] = [];
      for (let I = Start; I <= End; I += 1) {
        const Phase = Plan.Phases[I];
        if (I > Start) { Steps.push({ sync: `${I + 1} ${Phase.Name}`, ...(Phase.Lockstep ? { lockstep: true } : {}) }); Where.push({ Sync: I }); }
        // A part that opens with a lockstep phase: both arms' lists start with the lockstep sync.
        else if (Phase.Lockstep) { Steps.push({ sync: `${I + 1} ${Phase.Name}`, lockstep: true }); Where.push({ Sync: I }); }
        PhaseList(Phase, Side).forEach((W, K) => { Steps.push(W); Where.push({ Phase: I, Index: K }); });
      }
      if (!Steps.some(W => !("sync" in W))) continue;
      // holding: the bridge then releases a held item in place on this list's first open (only the first part knows it).
      Request.arms[Side] = { waypoints: Steps, ...(Arms[Side].Holding && Start === From ? { holding: true } : {}) };
      Origins[Side] = Where;
    }
    Parts.push({ From: Start, To: End, Request, Origins, Checked: Boolean(Plan.Phases[End].Check) });
    Start = End + 1;
  }
  return Parts;
}

/** How many steps of an arm's list completed. */
export function Completed(List: DualStep[], Reply: DualArmReply | undefined): number {
  if (!Reply) return 0;
  if (Reply.ok && !Reply.refused && Reply.stopped_at == null && !Reply.stop_reason) return List.length;
  if (Reply.refused) return 0;
  return Math.max(0, Math.min(List.length, Reply.stopped_at ?? 0));
}

/** What an arm's run did to its state (holding, pressing, where it is), from the steps it completed. */
export function ArmAfter(Was: ArmState, List: DualStep[], Reply: DualArmReply | undefined): ArmState {
  const Next = { ...Was };
  const Result = (Index: number): DualStepResult | undefined => (Reply?.results ?? []).find(R => R.index === Index);
  List.slice(0, Completed(List, Reply)).forEach((W, Index) => {
    if ("sync" in W) return;
    if ("pose" in W) { Next.Last = W.pose === "ready" || W.pose === "home" ? `at ${W.pose}` : `at the ${W.pose} pose`; Next.Pressing = Next.Together = false; return; }
    if (IsAbs(W)) { Next.Last = `at X ${W.x} Y ${W.y} Z ${W.z} pitch ${W.pitch}`; Next.Pressing = Next.Together = false; if (W.jaws != null && W.jaws > QuickFacts.FullCloseGapCm + 1) Next.Holding = false; return; }
    if (IsBy(W)) { Next.Last = `${Next.Last}, then moved by (${Signed(W.dx)}, ${Signed(W.dy)}, ${Signed(W.dz)})`.slice(-160); Next.Pressing = false; return; }
    if (W.action === "close") Next.Holding = Result(Index)?.jaws_empty !== true;
    else if (W.action === "open") Next.Holding = false;
    else if (W.action === "press_down") { Next.Pressing = W.hold === true; Next.Last = W.hold ? "pressing down where the press stopped" : "just above where the press touched"; }
    else if (W.action === "push") { Next.Together = W.hold !== false; Next.Last = `where its push ${Result(Index)?.contact === false ? "ended (it met nothing)" : "met the item"}`; }
  });
  return Next;
}

const BridgeCallFailed = "the bridge call failed";

/** Why a part's run did not finish, for the log and for Qwen (null: it finished). Says which arm ended first, where in
 * the plan each arm stopped, and whether anything moved. */
export function DescribeDualRun(Plan: DualPlan, Part: DualPart, Reply: RunDualReply): string | null {
  if (Reply.ok) return null;
  if (Reply.error && !Object.keys(Reply.arms ?? {}).length) return `${BridgeCallFailed}: ${Reply.error}`;
  const Where = (Side: ArmSide, Index: number | null | undefined): string => {
    const Origin = Index == null ? undefined : Part.Origins[Side]?.[Index];
    if (!Origin) return "";
    if ("Sync" in Origin) return ` (waiting at the start of phase ${Origin.Sync + 1} "${Plan.Phases[Origin.Sync].Name}")`;
    const Phase = Plan.Phases[Origin.Phase];
    return ` (phase ${Origin.Phase + 1} "${Phase.Name}", waypoint ${Origin.Index}: ${DualStepLine(PhaseList(Phase, Side)[Origin.Index])})`;
  };
  const Lines: string[] = [];
  const Sides = ArmSides.filter(Side => Reply.arms?.[Side]);
  const Refused = Sides.filter(Side => Reply.arms[Side]!.refused);
  if (Refused.length && Refused.length === Sides.length) {
    for (const Side of Refused) {
      const R = Reply.arms[Side]!.refused!;
      if (!R.peer) Lines.push(`the ${Side} arm's list was refused${Where(Side, R.index)}: ${R.reason}`);
    }
    if (!Lines.length) Lines.push(`refused: ${Refused.map(Side => Reply.arms[Side]!.refused!.reason).join("; ")}`);
    return `${Lines.join("; ")}. Nothing moved on either arm.`;
  }
  const First = Reply.stopped_by ?? Sides.find(Side => !Reply.arms[Side]!.ok) ?? null;
  for (const Side of First ? [First, ...Sides.filter(Each => Each !== First)] : Sides) {
    const A = Reply.arms[Side]!;
    if (A.ok) { Lines.push(`the ${Side} arm finished its list`); continue; }
    if (A.refused) { Lines.push(`the ${Side} arm did not start (${A.refused.reason})`); continue; }
    Lines.push(`the ${Side} arm stopped${Where(Side, A.stopped_at)}: ${A.stop_reason ?? A.error ?? "no reason"}`);
  }
  if (!Lines.length) Lines.push(Reply.stop_reason ?? Reply.error ?? "the run did not finish");
  return Lines.join("; ");
}

/** A part that ends in a phase with check "contact": which of that phase's presses and pushes met nothing (null: all met
 * the item, or the phase has no check). */
export function ContactProblem(Plan: DualPlan, Part: DualPart, Reply: RunDualReply): string | null {
  if (!Part.Checked) return null;
  const Missed: string[] = [];
  for (const Side of ArmSides) {
    const List = Part.Request.arms[Side]?.waypoints ?? [];
    List.forEach((W, Index) => {
      const Origin = Part.Origins[Side]?.[Index];
      if (!Origin || "Sync" in Origin || Origin.Phase !== Part.To || !IsPress(W)) return;
      const Result = (Reply.arms?.[Side]?.results ?? []).find(R => R.index === Index);
      if (Result?.contact !== true) Missed.push(`the ${Side} arm's ${W.action} met nothing${Result?.pressed_cm != null ? ` (it went ${Result.pressed_cm} cm)` : ""}`);
    });
  }
  return Missed.length ? `phase ${Part.To + 1} (${Plan.Phases[Part.To].Name}): ${Missed.join("; ")}; the plan stopped there, both arms holding where they are` : null;
}

// ---------- the loop ----------

export type DualEvent =
  | { Kind: "look"; Step: number; Reply: DualLookReply; Ms: number }
  | { Kind: "bad_reply"; Step: number; Stage: "look" | "plan"; Error: string; Reply: string }
  | { Kind: "measure"; Step: number; Pixels: [number, number][]; Reply: DualMeasureReply | null; Error: string | null; Ms: number }
  | { Kind: "recipe_refused"; Step: number; Recipe: string; Error: string }
  | { Kind: "plan"; Step: number; Plan: number; Source: "recipe" | "qwen"; Reply: DualPlan; Warnings: string[]; Ms: number }
  // Sent (Reply null), then answered. Part n of Parts; Phases: the plan's phases it covers (1-based, inclusive).
  | { Kind: "run"; Step: number; Plan: number; Part: number; Parts: number; Phases: [number, number]; Request: RunDualRequest; Reply: RunDualReply | null; Failure: string | null; Ms: number; Arms: Record<ArmSide, ArmState> }
  | { Kind: "step_end"; Step: number; Outcome: string; Ok: boolean; ModelCalls: number }
  | { Kind: "done"; Summary: string };

export type DualDeps = {
  Ask(Messages: ChatMessage[], Signal: AbortSignal): Promise<string>;
  Capture(): Promise<QuickFrame | null>;
  Bridge: DualBridge;
  Signal: AbortSignal;
  Emit(Event: DualEvent): void;
  Now?: () => number;
};
export type DualStepRecord = { Index: number; Step: string; Ok: boolean; Plans: number; Recipe: string | null; ModelCalls: number; Outcome: string };
export type DualOutcome = { Ended: "done" | "stopped" | "step_limit" | "error"; Summary: string; Steps: DualStepRecord[]; Arms: Record<ArmSide, ArmState> };

type Asked<T> = { Value: T; Ms: number; Text: string };
class DualStop extends Error { constructor() { super("stopped"); } }
const CopyArms = (Arms: Record<ArmSide, ArmState>): Record<ArmSide, ArmState> => ({ right: { ...Arms.right }, left: { ...Arms.left } });

/** Runs a plan's parts in order (each one /run_dual call), updating the arms' states. Returns why it did not finish, or null. */
export async function RunDualPlan(Plan: DualPlan, Arms: Record<ArmSide, ArmState>, Deps: { Bridge: DualBridge; Signal: AbortSignal; Now?: () => number;
  OnRun?: (Part: DualPart, Number_: number, Parts: number, Reply: RunDualReply | null, Failure: string | null, Ms: number) => void }): Promise<string | null> {
  const Now = Deps.Now ?? (() => performance.now());
  const Parts = CompileDual(Plan, Arms);
  for (const [N, Part] of Parts.entries()) {
    if (Deps.Signal.aborted) return "stopped";
    // Arms that hold something as this part starts (a close in an earlier part): the bridge must know.
    for (const Side of ArmSides) { const A = Part.Request.arms[Side]; if (A && Arms[Side].Holding) A.holding = true; }
    Deps.OnRun?.(Part, N + 1, Parts.length, null, null, 0);
    const Began = Now();
    const Reply = await Deps.Bridge.RunDual(Part.Request, Deps.Signal)
      .catch((Failure: unknown): RunDualReply => {
        // The call itself failed (no answer in time, the connection dropped): whatever the arms were doing, they stop.
        if (!Deps.Signal.aborted) Deps.Bridge.StopAll?.();
        return { ok: false, arms: {}, error: Failure instanceof Error ? Failure.message : String(Failure) };
      });
    for (const Side of ArmSides) {
      const List = Part.Request.arms[Side]?.waypoints;
      if (List) Arms[Side] = ArmAfter(Arms[Side], List, Reply.arms?.[Side]);
    }
    const Failure = Deps.Signal.aborted ? "stopped" : DescribeDualRun(Plan, Part, Reply) ?? ContactProblem(Plan, Part, Reply);
    Deps.OnRun?.(Part, N + 1, Parts.length, Reply, Failure, Now() - Began);
    if (Failure) return Failure;
  }
  return null;
}

export async function RunClancyDual(Task: string, Deps: DualDeps): Promise<DualOutcome> {
  const Now = Deps.Now ?? (() => performance.now());
  const Arms = FreshArms();
  const Steps: DualStepRecord[] = [];
  const Check = () => { if (Deps.Signal.aborted) throw new DualStop(); };
  // Stop: both arms' routes end on the bridge at once (its Stop with no arm named), whatever call is in flight.
  const OnAbort = () => Deps.Bridge.StopAll?.();
  Deps.Signal.addEventListener("abort", OnAbort, { once: true });
  let ModelCalls = 0;
  const Ask = async (Messages: ChatMessage[]) => { Check(); ModelCalls += 1; const Reply = await Deps.Ask(Messages, Deps.Signal); Check(); return Reply; };
  // One call and, on an unreadable reply, MaxBadReplies more with the error appended.
  const AskParsed = async <T>(Messages: ChatMessage[], Parse: (Text: string) => Parsed<T>, Step: number, Stage: "look" | "plan"): Promise<Asked<T> | null> => {
    let Conversation = Messages;
    for (let Try = 0; Try <= DualLimits.MaxBadReplies; Try += 1) {
      const Began = Now();
      const Text = await Ask(Conversation);
      const Got = Parse(Text);
      if (Got.Ok) return { Value: Got.Value, Ms: Now() - Began, Text };
      Deps.Emit({ Kind: "bad_reply", Step, Stage, Error: Got.Error, Reply: Text });
      Conversation = [...Conversation, { role: "assistant", content: Text }, { role: "user", content: `That reply could not be used: ${Got.Error}. Reply again with the JSON only.` }];
    }
    return null;
  };
  let Previous: DualPrevious | null = null, Feedback: string | null = null, MeasureFails = 0;
  // WHICH ARMS CAN MOVE (the left arm is connected only on Aaran's call): asked once before the first look (a measure
  // with no targets) and again with every measure, so Qwen plans for the arms it has instead of finding out by refusal.
  const NoteReady = (Ready: DualMeasureReply["ready"]) => {
    if (!Ready) return;
    for (const Side of ArmSides) Arms[Side] = { ...Arms[Side], Unavailable: Side in Ready ? Ready[Side] ?? null : "the bridge has no such arm" };
  };
  try {
    try { NoteReady((await Deps.Bridge.Measure({ targets: [] }, Deps.Signal)).ready); }
    catch (Failure) {
      // A bridge without Clancy Dual's endpoints (not restarted since the update): said at once, before any model call.
      const Why = Failure instanceof Error ? Failure.message : String(Failure);
      if (/the bridge has no \//.test(Why)) return { Ended: "error", Summary: Why, Steps, Arms };
    }
    Check();
    for (let StepIndex = 1; StepIndex <= DualLimits.MaxSteps; StepIndex += 1) {
      Check();
      const CallsBefore = ModelCalls;
      const Frame = await Deps.Capture();
      Check();
      if (!Frame) return { Ended: "error", Summary: "no camera frame", Steps, Arms };
      const Look: Asked<DualLookReply> | null = await AskParsed(BuildDualLookMessages({ Task, Frame, Previous, Arms, Feedback }), ParseDualLook, StepIndex, "look");
      if (!Look) return { Ended: "error", Summary: "Qwen's look reply could not be used", Steps, Arms };
      Deps.Emit({ Kind: "look", Step: StepIndex, Reply: Look.Value, Ms: Look.Ms });
      Feedback = null;
      const L: DualLookReply = Look.Value;
      if (L.Done) { Deps.Emit({ Kind: "done", Summary: L.Summary }); return { Ended: "done", Summary: L.Summary, Steps, Arms }; }
      // Measure every target in one call (the item's shape once, the surface point, each arm's reach).
      let Targets: DualMeasuredTarget[] = [];
      if (L.Targets.length) {
        const Pixels = L.Targets.map(T => GridToPixel(T.Point, Frame));
        const Began = Now();
        let Measured: DualMeasureReply | null = null, Problem: string | null = null;
        try {
          Measured = await Deps.Bridge.Measure({ mirrored: Frame.Mirrored, image_width: Frame.Width, image_height: Frame.Height, ...(Frame.Seq != null ? { seq: Frame.Seq } : {}),
            targets: L.Targets.map((T, I) => ({ label: T.Label, u: Pixels[I][0], v: Pixels[I][1], kind: T.Kind })) }, Deps.Signal);
        } catch (Failure) { Problem = Failure instanceof Error ? Failure.message : String(Failure); }
        Check();
        if (Measured && !Measured.ok) Problem = Measured.reason ?? "the measure failed";
        const Missed = Measured?.ok ? Measured.targets.find(T => !T.ok || !WorkPoint(T)) : null;
        if (Missed) Problem = `${Missed.label}: ${Missed.item?.reason ?? Missed.point_error ?? "no depth there"}`;
        if (Measured?.ok && Measured.targets.length !== L.Targets.length) Problem = `the bridge measured ${Measured.targets.length} of ${L.Targets.length} targets`;
        Deps.Emit({ Kind: "measure", Step: StepIndex, Pixels, Reply: Measured, Error: Problem, Ms: Now() - Began });
        if (Problem || !Measured) {
          MeasureFails += 1;
          if (MeasureFails > DualLimits.MaxMeasureFails) return { Ended: "error", Summary: `could not measure ${Problem}`, Steps, Arms };
          Feedback = `Your point could not be measured (${Problem}). Point again more carefully: an item at the middle of its top face, a spot exactly on it.`;
          StepIndex -= 1;  // the same step, looked at again
          continue;
        }
        Targets = Measured.targets;
        NoteReady(Measured.ready);
      }
      MeasureFails = 0;
      // The plan: the recipe Qwen named, written here from the measurements (no model call); else, or when the recipe
      // cannot be written or did not finish, Qwen's own plan. A plan that did not finish is planned again (MaxReplans).
      let Plan: DualPlan | null = null, Source: "recipe" | "qwen" = "qwen", PlanMs = 0;
      let Hint: string | null = L.RecipeError ? `The recipe in the look reply could not be used (${L.RecipeError}): write the plan yourself.` : null;
      if (L.RecipeError) Deps.Emit({ Kind: "recipe_refused", Step: StepIndex, Recipe: "?", Error: L.RecipeError });
      if (L.Recipe) {
        const Began = Now();
        const Missing = ArmSides.find(Side => Arms[Side].Unavailable);
        const Written = Missing ? { Ok: false as const, Error: `it needs both arms and the ${Missing} arm is not available (${Arms[Missing].Unavailable})` } : ExpandRecipe(L.Recipe, Targets);
        if (Written.Ok) { Plan = Written.Plan; Source = "recipe"; PlanMs = Now() - Began; }
        else { Deps.Emit({ Kind: "recipe_refused", Step: StepIndex, Recipe: L.Recipe.Name, Error: Written.Error }); Hint = `The recipe ${L.Recipe.Name} cannot be used here (${Written.Error}): write the plan yourself.`; }
      }
      let Outcome = "", Ok = false, Plans = 0;
      for (let PlanIndex = 1; PlanIndex <= 1 + DualLimits.MaxReplans; PlanIndex += 1) {
        if (!Plan) {
          const Planned = await AskParsed(BuildDualPlanMessages(Task, L.Step, Targets, Arms, Hint), ParseDualPlan, StepIndex, "plan");
          if (!Planned) { Outcome = "Qwen's plan could not be used"; break; }
          Plan = Planned.Value; Source = "qwen"; PlanMs = Planned.Ms;
        }
        Plans = PlanIndex;
        const Running: DualPlan = Plan;
        Deps.Emit({ Kind: "plan", Step: StepIndex, Plan: PlanIndex, Source, Reply: Running, Warnings: DualWarnings(Running), Ms: PlanMs });
        const Idle = ArmSides.find(Side => Arms[Side].Unavailable && Running.Phases.some(P => PhaseList(P, Side).length));
        const Failure = Idle ? `the plan gives the ${Idle} arm work, and it is not available (${Arms[Idle].Unavailable}). Nothing moved on either arm`
          : await RunDualPlan(Running, Arms, { Bridge: Deps.Bridge, Signal: Deps.Signal, Now: Deps.Now,
          OnRun: (Part, Number_, Parts, Reply, Why, Ms) => Deps.Emit({ Kind: "run", Step: StepIndex, Plan: PlanIndex, Part: Number_, Parts, Phases: [Part.From + 1, Part.To + 1],
            Request: Part.Request, Reply, Failure: Why, Ms, Arms: CopyArms(Arms) }) });
        Check();
        if (!Failure) { Ok = true; Outcome = `plan ${PlanIndex}${Source === "recipe" ? ` (recipe ${Running.Recipe})` : ""} finished`; break; }
        Outcome = Failure;
        // The bridge did not answer at all: another plan would not either (and each try can wait minutes).
        if (Failure.startsWith(BridgeCallFailed)) break;
        Hint = `The last plan${Source === "recipe" ? ` (the recipe ${Running.Recipe})` : ""} was:\n${PlanLines(Running).join("\n")}\nIt did not finish: ${Failure}.`;
        Plan = null;
      }
      Steps.push({ Index: StepIndex, Step: L.Step, Ok, Plans, Recipe: L.Recipe?.Name ?? null, ModelCalls: ModelCalls - CallsBefore, Outcome });
      Deps.Emit({ Kind: "step_end", Step: StepIndex, Outcome, Ok, ModelCalls: ModelCalls - CallsBefore });
      if (!Ok) return { Ended: "error", Summary: `step ${StepIndex} (${L.Step}) did not finish: ${Outcome}`, Steps, Arms };
      // FINAL (few model calls): Qwen said this step completes the task and it ran to its end: no further look.
      if (L.Final) {
        const Summary = `${L.Step}: ran to its end (${Outcome}); Qwen marked it the last step, so no further look was taken.`;
        Deps.Emit({ Kind: "done", Summary });
        return { Ended: "done", Summary, Steps, Arms };
      }
      Previous = { Step: L.Step, Outcome };
    }
    return { Ended: "step_limit", Summary: `stopped after ${DualLimits.MaxSteps} steps`, Steps, Arms };
  } catch (Failure) {
    if (Failure instanceof DualStop || Deps.Signal.aborted) return { Ended: "stopped", Summary: "stopped", Steps, Arms };
    return { Ended: "error", Summary: Failure instanceof Error ? Failure.message : String(Failure), Steps, Arms };
  } finally {
    Deps.Signal.removeEventListener("abort", OnAbort);
  }
}

export { RecipeNames };
