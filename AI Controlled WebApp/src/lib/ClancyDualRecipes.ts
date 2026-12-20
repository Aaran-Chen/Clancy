import type { Cm3 } from "./ClancyQuickBridge";
import { HalfSpanAlong, QuickFacts } from "./ClancyQuick";
import { ArmSides, type ArmSide, type DualMeasuredTarget, type DualWaypoint } from "./ClancyDualBridge";

// CLANCY DUAL's RECIPES: the two-arm moves Clancy knows by heart, written by code from the measurements.
// Why (Aaran 2026-12-17 ~15:50 UTC: "It needs to be actually efficient and time-effective"): a two-arm plan written out
// by Qwen is 20 to 40 waypoints of numbers, several hundred output tokens (the slowest thing in a step) and that many
// chances for one wrong number. For the two-arm jobs the task was asked for, Qwen instead NAMES the recipe and its
// targets in its look reply (a few tokens), and the app writes both arms' waypoints from what the bridge measured: one
// model call for the step instead of two. Anything else, and any recipe the bridge refuses, goes to Qwen's own plan
// (lib/ClancyDual.ts), so a recipe is a fast path, never a limit.
//   hold_and_pull   one arm holds something down (a bag) while the other grabs a part of it (the zipper pull) and pulls
//                   it to a spot.
//   lift_together   both arms squeeze one large item between them and lift it (and carry it to a spot).
// What makes them work on the real arms is in the waypoint kinds they use (back end/RouteRunner.py):
//   press_down with hold  the stabilizer goes down until it MEETS the bag (or a little into it) and stays pressing.
//   push                  each arm goes inward until it MEETS the item's side (the item's width, the left arm's mount
//                         and the finger's own thickness are each good to about a centimetre: a squeeze written as
//                         positions misses or overloads).
//   moves by              the lift after a push starts from where the push ended, wherever that was.
//   lockstep phases       both arms' lifts and carries take the same time (back end/DualRoute.py).
//   check: "contact"      the plan stops after the squeeze; the lift is sent only if both pushes met the item.

/** Each arm's pan axis in the display frame (CollisionModel.json Mounts: the arms 26.6 cm apart; the measured reach facts
 * win where the bridge gave them). The display frame's +X is toward the left arm. */
export const DualFacts = { PanAxis: { right: { x: -13.3, y: 0 }, left: { x: 13.3, y: 0 } } as Record<ArmSide, { x: number; y: number }> };

/** A phase: both arms' lists run at the same time; the next phase starts when both are done (a sync on the bridge).
 * Lockstep: the two arms move together (two hands on one item) and take the same time. Check "contact": the plan pauses
 * after this phase and goes on only if every press or push in it met something. */
export type DualPhase = { Name: string; Left: DualWaypoint[]; Right: DualWaypoint[]; Lockstep: boolean; Check?: "contact" | null };
export type DualPlan = { Reasoning: string; Roles: Record<ArmSide, string>; Phases: DualPhase[]; Recipe?: string | null };
export const PhaseList = (Phase: DualPhase, Side: ArmSide): DualWaypoint[] => Side === "left" ? Phase.Left : Phase.Right;

export type RecipeCall =
  // hold, grab, pull_to: target numbers (1-based, the look's targets). hold_arm "auto": chosen by reach.
  | { Name: "hold_and_pull"; Hold: number; Grab: number; PullTo: number; HoldArm: ArmSide | "auto"; Grip: "pinch" | "push" }
  // place: the target it is carried to (null: lifted, then set back down); keep: it stays lifted, held by both arms.
  | { Name: "lift_together"; Item: number; Place: number | null; LiftCm: number; Keep: boolean };
export const RecipeNames = ["hold_and_pull", "lift_together"] as const;

// Every number here is a starting point to tune on the arms (none has run on them yet).
export const RecipeRules = {
  HoverCm: 4,            // above a spot before going down to it
  // The hold-down goes at most this far below the spot's measured surface (it starts HoverCm up and stops where it
  // meets something; live 2026-12-11 21:45 the soft fingers bent on the desk without the press sensing it, and a hold
  // that far into a bag or onto the desk is still a hold), so the press's max_cm is HoverCm + HoldPressCm.
  HoldPressCm: 1.2,
  ClosedJawsCm: 1.2,     // "jaws closed" on a move (the bridge's full close leaves 1.06)
  PinchJawsCm: 4,        // the jaws around a small part before closing on it
  PinchDepthCm: 0.6,     // the pads this far below the part's top when they close
  DragLiftCm: 0.3,       // the pull runs this much higher than the grab, so the fingers do not plough the bag
  BehindCm: 1.5,         // Grip "push": the fingertip comes down this far behind the part and pushes it along
  StageCm: 4,            // a pull or a carry in stages this long at most
  MaxPullCm: 25,
  LiftAfterCm: 5,        // straight up after letting go
  StandoffCm: 3,         // the two hands come down this far outside the item's sides
  SqueezeCm: 2.5,        // and push inward at most this far past where its side was measured
  SqueezeExtraCm: 0.5,   // once both met it: this much further in, for grip, as the lift starts
  LiftStageCm: 3,        // a two-hand lift in stages this high at most
  MinTwoHandCm: 6,       // narrower than this across the arms: one arm's job
  LetGoCm: 3,            // each hand backs off this far outward before leaving
  // The right arm is the one calibrated to the camera (camera_calibration.json is fitted on it); the left arm stands where
  // the CAD says its mount is (back end/Arms/left has touches but no saved fit, MountFit.json), good to about a
  // centimetre. So the precise part of a job (the pinch on a zipper pull) goes to the right arm unless the other way
  // round saves more than this much reaching; the coarse part (pressing a bag down) is the left arm's.
  PreciseArm: "right" as ArmSide,
  PreciseArmWorthCm: 8,
};

const Round = (Value: number) => Math.round(Value * 100) / 100;
const Fail = (Error: string) => ({ Ok: false as const, Error });
export type Expanded = { Ok: true; Plan: DualPlan; Notes: string[] } | { Ok: false; Error: string };

/** Where a target is worked at: the surface point under Qwen's pixel when the bridge gave one, else the item's centre at
 * its top. */
export function WorkPoint(Target: DualMeasuredTarget): Cm3 | null {
  if (Target.point_cm) return Target.point_cm;
  const Item = Target.item;
  if (Item?.ok && Item.center_cm) return { x: Item.center_cm.x, y: Item.center_cm.y, z: Item.top_z_cm ?? Item.center_cm.z };
  return null;
}

export function PanOf(Target: DualMeasuredTarget | null, Side: ArmSide): { x: number; y: number } {
  return Target?.reach?.[Side]?.pan_axis_cm ?? DualFacts.PanAxis[Side];
}

/** A point's horizontal distance from an arm's pan axis (what reach depends on). */
export function ReachCm(Point: { x: number; y: number }, Side: ArmSide, Target: DualMeasuredTarget | null = null): number {
  const Pan = PanOf(Target, Side);
  return Math.hypot(Point.x - Pan.x, Point.y - Pan.y);
}

/** Whether an arm reaches a target: within the arm's reach, and (when the bridge checked) some pitch reaches it. */
export function ArmReaches(Target: DualMeasuredTarget, Side: ArmSide): boolean {
  const Point = WorkPoint(Target);
  if (!Point) return false;
  const Facts = Target.reach?.[Side];
  const Distance = Facts?.distance_cm ?? ReachCm(Point, Side, Target);
  if (Distance > QuickFacts.MaxReachCm + QuickFacts.ReachMarginCm) return false;
  if (Facts && !Facts.error && Facts.grasp && Facts.grasp.steepest_pitch == null) return false;
  return true;
}

/** ARM ASSIGNMENT BY REACH: the arm for a target, the nearer of those that reach it (the right on a tie); null: neither. */
export function BestArm(Target: DualMeasuredTarget): ArmSide | null {
  const Point = WorkPoint(Target);
  if (!Point) return null;
  const Able = ArmSides.filter(Side => ArmReaches(Target, Side));
  if (!Able.length) return null;
  return Able.reduce((Best, Side) => ReachCm(Point, Side, Target) < ReachCm(Point, Best, Target) - 0.01 ? Side : Best);
}

/** The wrist pitch for an arm at a target: the steepest that reaches it (the bridge's), else by the reach table; the
 * recipes' moves also carry pitch_auto, so a pitch a little off is corrected by the bridge instead of refused. */
export function PitchFor(Target: DualMeasuredTarget, Side: ArmSide): number {
  const Said = Target.reach?.[Side]?.grasp?.steepest_pitch;
  if (Said != null) return Math.round(Math.max(-90, Math.min(-20, Said)) * 10) / 10;
  const Point = WorkPoint(Target);
  const Distance = Point ? ReachCm(Point, Side, Target) : 30;
  for (const [Pitch, Reach] of QuickFacts.DeskReachCm) if (Distance <= Reach - 1) return Pitch;
  return -30;
}

type MoveOptions = { jaws?: number };
const MoveTo = (Point: { x: number; y: number }, Z: number, Pitch: number, Options: MoveOptions = {}): DualWaypoint =>
  ({ x: Round(Point.x), y: Round(Point.y), z: Round(Z), pitch: Pitch, ...(Options.jaws != null ? { jaws: Options.jaws } : {}), pitch_auto: true });
const Other = (Side: ArmSide): ArmSide => Side === "left" ? "right" : "left";
const Lists = (Side: ArmSide, Mine: DualWaypoint[], Theirs: DualWaypoint[]) => Side === "left" ? { Left: Mine, Right: Theirs } : { Left: Theirs, Right: Mine };

/** hold_and_pull: which arm holds and which pulls. The one asked for when it can; else the pair whose arms each reach
 * their work with the least reaching, an arm working across the other counted as 20 cm worse, and the pull by the arm
 * that is not the camera-calibrated one as RecipeRules.PreciseArmWorthCm worse. */
export function ChooseHolder(Hold: DualMeasuredTarget, Grab: DualMeasuredTarget, End: DualMeasuredTarget, Asked: ArmSide | "auto" = "auto"): { Holder: ArmSide; Why: string } | { Holder: null; Why: string } {
  const H = WorkPoint(Hold), G = WorkPoint(Grab), E = WorkPoint(End);
  if (!H || !G || !E) return { Holder: null, Why: "a target was not measured" };
  const Score = (Holder: ArmSide): number | null => {
    const Puller = Other(Holder);
    if (!ArmReaches(Hold, Holder) || !ArmReaches(Grab, Puller) || !ArmReaches(End, Puller)) return null;
    // Crossed: the right arm working at a higher X than the left arm's hand (or the other way round).
    const WorkX = (G.x + E.x) / 2, Crossed = Holder === "left" ? WorkX > H.x + 2 : WorkX < H.x - 2;
    return ReachCm(H, Holder, Hold) + Math.max(ReachCm(G, Puller, Grab), ReachCm(E, Puller, End)) + (Crossed ? 20 : 0)
      + (Puller === RecipeRules.PreciseArm ? 0 : RecipeRules.PreciseArmWorthCm);
  };
  const Scores = { left: Score("left"), right: Score("right") };
  if (Asked !== "auto" && Scores[Asked] != null) return { Holder: Asked, Why: `the ${Asked} arm holds, as asked` };
  const Able = ArmSides.filter(Side => Scores[Side] != null);
  if (!Able.length) return { Holder: null, Why: "no way to share it: one arm must reach the hold spot and the other both ends of the pull" };
  const Holder = Able.reduce((Best, Side) => Scores[Side]! < Scores[Best]! - 0.01 ? Side : Best);
  return { Holder, Why: `the ${Holder} arm holds and the ${Other(Holder)} arm pulls (by reach${Asked !== "auto" ? `; the ${Asked} arm cannot hold there` : ""})` };
}

/** hold_and_pull: the holder comes down on the hold spot until it meets it and stays pressing; then the puller takes
 * the part and pulls it to the end spot in stages; then both let go and leave. */
export function ExpandHoldAndPull(Call: Extract<RecipeCall, { Name: "hold_and_pull" }>, Targets: DualMeasuredTarget[]): Expanded {
  const R = RecipeRules;
  const Hold = Targets[Call.Hold - 1], Grab = Targets[Call.Grab - 1], End = Targets[Call.PullTo - 1];
  if (!Hold || !Grab || !End) return Fail("hold_and_pull names a target that was not listed (hold, grab and pull_to are target numbers)");
  if (new Set([Call.Hold, Call.Grab, Call.PullTo]).size < 3) return Fail("hold_and_pull needs three different targets: where to hold, what to grab, where to pull it to");
  const H = WorkPoint(Hold), G = WorkPoint(Grab), E = WorkPoint(End);
  if (!H || !G || !E) return Fail("a hold_and_pull target was not measured");
  const Chosen = ChooseHolder(Hold, Grab, End, Call.HoldArm);
  if (!Chosen.Holder) return Fail(Chosen.Why);
  const Holder = Chosen.Holder, Puller = Other(Holder);
  const Length = Math.hypot(E.x - G.x, E.y - G.y);
  if (Length < 1) return Fail(`the pull is ${Length.toFixed(1)} cm long: grab and pull_to are the same spot`);
  if (Length > R.MaxPullCm) return Fail(`the pull is ${Length.toFixed(1)} cm long (at most ${R.MaxPullCm}): pull it in two steps`);
  if (Math.hypot(H.x - G.x, H.y - G.y) < 4) return Fail("the hold spot is within 4 cm of the part to grab: the two hands would meet; hold further from it");
  const U = { x: (E.x - G.x) / Length, y: (E.y - G.y) / Length };
  const HoldPitch = PitchFor(Hold, Holder), PullPitch = Math.max(PitchFor(Grab, Puller), PitchFor(End, Puller));  // the shallower: one pitch for the whole pull
  // The holder: jaws closed on the way, above the spot, down until it meets it, and there it stays (press_down, hold).
  const HolderReach: DualWaypoint[] = [MoveTo(H, H.z + R.HoverCm, HoldPitch, { jaws: R.ClosedJawsCm }), { action: "press_down", max_cm: Round(R.HoverCm + R.HoldPressCm), hold: true }];
  const HolderLeave: DualWaypoint[] = [{ dz: R.LiftAfterCm }, { pose: "ready" }];
  // The puller.
  const Pinch = Call.Grip === "pinch";
  const From = Pinch ? G : { x: G.x - U.x * R.BehindCm, y: G.y - U.y * R.BehindCm };
  const Travel = Pinch ? Length : Length + R.BehindCm;
  const GrabZ = G.z - (Pinch ? R.PinchDepthCm : 0.3);
  const Stages = Math.max(1, Math.ceil(Travel / R.StageCm));
  const Pull: DualWaypoint[] = Array.from({ length: Stages }, (_, K) => {
    const F = (K + 1) / Stages;
    return MoveTo({ x: From.x + U.x * Travel * F, y: From.y + U.y * Travel * F }, GrabZ + (E.z - G.z) * F + R.DragLiftCm, PullPitch);
  });
  const Last = Pull[Pull.length - 1] as { x: number; y: number; z: number };
  const PullerReach: DualWaypoint[] = [MoveTo(From, G.z + R.HoverCm + 1, PullPitch, { jaws: Pinch ? R.PinchJawsCm : R.ClosedJawsCm })];
  const PullerWork: DualWaypoint[] = [MoveTo(From, GrabZ, PullPitch), ...(Pinch ? [{ action: "close", grip: "normal" } as DualWaypoint] : []), ...Pull];
  const PullerLeave: DualWaypoint[] = [...(Pinch ? [{ action: "open", jaws: 6 } as DualWaypoint] : []), MoveTo(Last, Last.z + R.LiftAfterCm, PullPitch), { pose: "ready" }];
  const Plan: DualPlan = {
    Recipe: "hold_and_pull",
    Reasoning: `Recipe hold_and_pull: ${Chosen.Why}; the ${Grab.label} goes ${Length.toFixed(1)} cm to the ${End.label}${Pinch ? ", pinched" : ", pushed along by the fingertip"}.`,
    Roles: { [Holder]: `stabilizer: holds the ${Hold.label} down`, [Puller]: `manipulator: ${Pinch ? "pinches" : "pushes"} the ${Grab.label} and pulls it to the ${End.label}` } as Record<ArmSide, string>,
    Phases: [
      // The hold is on before the other hand touches anything (the sync after this phase). No contact check: a press
      // that went its whole way is HoldPressCm into the bag, which holds it too.
      { Name: "reach and hold", Lockstep: false, ...Lists(Holder, HolderReach, PullerReach) },
      { Name: "pull", Lockstep: false, ...Lists(Holder, [], PullerWork) },
      { Name: "let go", Lockstep: false, ...Lists(Holder, HolderLeave, PullerLeave) },
    ],
  };
  return { Ok: true, Plan, Notes: [Chosen.Why] };
}

/** lift_together: each arm comes down beside the item on its own side, both push inward until they meet it, then lift
 * it together in lockstep (and carry it to the place, and lower it), let go outward and leave. */
export function ExpandLiftTogether(Call: Extract<RecipeCall, { Name: "lift_together" }>, Targets: DualMeasuredTarget[]): Expanded {
  const R = RecipeRules;
  const Target = Targets[Call.Item - 1];
  const Item = Target?.item;
  if (!Target || !Item?.ok || !Item.center_cm || !Item.size_cm || Item.top_z_cm == null) return Fail("lift_together needs the item measured as a whole item (its size): point at the middle of its top");
  const Place = Call.Place != null ? Targets[Call.Place - 1] : null;
  if (Call.Place != null && (!Place || Call.Place === Call.Item)) return Fail("lift_together's place is not one of the other targets");
  const C = Item.center_cm, Top = Item.top_z_cm, Height = Item.size_cm.height;
  const Bottom = Item.support_z_cm ?? Top - Height;
  // The arms stand at -X (right) and +X (left): each takes the item's side facing it. Its half span along X:
  const Half = HalfSpanAlong(Item, { x: 1, y: 0 });
  if (2 * Half < R.MinTwoHandCm) return Fail(`the item is ${(2 * Half).toFixed(1)} cm across the arms: small enough for one arm's jaws`);
  const Side = { right: { x: C.x - Half - R.StandoffCm, y: C.y }, left: { x: C.x + Half + R.StandoffCm, y: C.y } } as Record<ArmSide, { x: number; y: number }>;
  for (const Arm of ArmSides) {
    const Distance = ReachCm(Side[Arm], Arm, Target);
    if (Distance > QuickFacts.MaxReachCm) return Fail(`the ${Arm} arm cannot reach the item's ${Arm === "right" ? "-X" : "+X"} side (${Distance.toFixed(1)} cm from its pan axis, at most ${QuickFacts.MaxReachCm})`);
    // Its hand must come down on its own side of the item, outside it: an item reaching past an arm's base cannot be squeezed.
    if (Arm === "right" ? Side[Arm].x < DualFacts.PanAxis.right.x - 6 : Side[Arm].x > DualFacts.PanAxis.left.x + 6) return Fail(`the item reaches past the ${Arm} arm's base: too wide to take between the arms`);
  }
  // The tool point a little over what the item stands on: the fingers hang down along its side face.
  const GripZ = Bottom + Math.max(0.8, Math.min(3, Height * 0.35));
  const HoverZ = Math.max(Top + 3, GripZ + 5);
  let LiftCm = Math.max(3, Math.min(15, Call.LiftCm));
  const PlacePoint = Place ? WorkPoint(Place) : null;
  if (Place && !PlacePoint) return Fail("lift_together's place was not measured");
  // Carried onto something: its bottom must clear that thing's top by 2 cm on the way.
  const Rise = PlacePoint ? Math.max(0, PlacePoint.z - Bottom) : 0;
  if (PlacePoint) LiftCm = Math.max(LiftCm, Math.min(15, Rise + 3));
  const LiftStages = Math.ceil(LiftCm / R.LiftStageCm);
  const Carry = PlacePoint ? { x: PlacePoint.x - C.x, y: PlacePoint.y - C.y } : null;
  const CarryLength = Carry ? Math.hypot(Carry.x, Carry.y) : 0;
  if (Carry && CarryLength > 30) return Fail(`the place is ${CarryLength.toFixed(1)} cm away: too far for a two-arm carry (at most 30)`);
  const CarryStages = Carry ? Math.max(1, Math.ceil(CarryLength / R.StageCm)) : 0;
  const Down = Math.max(0, LiftCm - Rise - 0.5);
  const DownStages = Math.max(1, Math.ceil(Down / R.LiftStageCm));
  const Inward = (Arm: ArmSide) => Arm === "right" ? 1 : -1;
  const Per = (Arm: ArmSide) => {
    const Pitch = PitchFor(Target, Arm), In = Inward(Arm);
    return {
      Reach: [MoveTo(Side[Arm], HoverZ, Pitch, { jaws: R.ClosedJawsCm }), MoveTo(Side[Arm], GripZ, Pitch)] as DualWaypoint[],
      Squeeze: [{ action: "push", dx: Round(In * (R.StandoffCm + R.SqueezeCm)), dy: 0, dz: 0, hold: true }] as DualWaypoint[],
      // The same moves on both arms (dz, and the carry's dx, dy): the item goes with them, level.
      Lift: [{ dx: Round(In * R.SqueezeExtraCm), dz: Round(LiftCm / LiftStages) }, ...Array.from({ length: LiftStages - 1 }, () => ({ dz: Round(LiftCm / LiftStages) }))] as DualWaypoint[],
      Carry: Carry ? Array.from({ length: CarryStages }, () => ({ dx: Round(Carry.x / CarryStages), dy: Round(Carry.y / CarryStages) })) as DualWaypoint[] : [],
      Lower: Array.from({ length: DownStages }, () => ({ dz: Round(-Down / DownStages) })) as DualWaypoint[],
      LetGo: [{ dx: Round(-In * (R.LetGoCm + R.SqueezeExtraCm)) }, { dz: R.LiftAfterCm + 1 }, { pose: "ready" }] as DualWaypoint[],
    };
  };
  const Right = Per("right"), Left = Per("left");
  const Phase = (Name: string, Key: keyof ReturnType<typeof Per>, Lockstep = false, Check: "contact" | null = null): DualPhase =>
    ({ Name, Lockstep, ...(Check ? { Check } : {}), Left: Left[Key], Right: Right[Key] });
  const Phases: DualPhase[] = [Phase("reach both sides", "Reach"), Phase("squeeze", "Squeeze", false, "contact"), Phase("lift together", "Lift", true)];
  if (!Call.Keep) {
    if (Carry) Phases.push(Phase("carry together", "Carry", true));
    Phases.push(Phase("lower together", "Lower", true), Phase("let go", "LetGo"));
  }
  const Plan: DualPlan = {
    Recipe: "lift_together",
    Reasoning: `Recipe lift_together: the ${Target.label} is ${(2 * Half).toFixed(1)} cm across the arms; both push in from its sides until they meet it, lift ${LiftCm.toFixed(1)} cm in lockstep`
      + (Call.Keep ? " and keep it up." : Place ? `, carry it ${CarryLength.toFixed(1)} cm to the ${Place.label} and set it down.` : " and set it back down."),
    Roles: { right: `takes the ${Target.label}'s -X side`, left: `takes the ${Target.label}'s +X side` },
    Phases,
  };
  return { Ok: true, Plan, Notes: [`grip z ${GripZ.toFixed(2)}, lift ${LiftCm.toFixed(1)} cm in ${LiftStages} stages${Carry ? `, carry ${CarryLength.toFixed(1)} cm in ${CarryStages}` : ""}`] };
}

export function ExpandRecipe(Call: RecipeCall, Targets: DualMeasuredTarget[]): Expanded {
  return Call.Name === "hold_and_pull" ? ExpandHoldAndPull(Call, Targets) : ExpandLiftTogether(Call, Targets);
}

const Obj = (Value: unknown): Record<string, unknown> | null => Value && typeof Value === "object" && !Array.isArray(Value) ? Value as Record<string, unknown> : null;
const Whole = (Value: unknown): number | null => typeof Value === "number" && Number.isInteger(Value) && Value >= 0 ? Value : null;

/** The look reply's "recipe" read: a call, null (none asked: Qwen plans the step itself), or why it cannot be used. */
export function ParseRecipe(Value: unknown, TargetCount: number): { Ok: true; Call: RecipeCall | null } | { Ok: false; Error: string } {
  if (Value == null || Value === false || Value === "none" || Value === "") return { Ok: true, Call: null };
  const R = Obj(Value);
  if (!R) return Fail("recipe must be an object or null");
  const Name = String(R.name ?? "");
  // COUNTED FROM 0 (the real Qwen, 2026-12-17 probe: three targets and "hold": 0, "grab": 1, "pull_to": 2): a recipe
  // that names target 0 counts from 0, and every number in it is read that way.
  const FromZero = ["hold", "grab", "pull_to", "item", "place"].some(Key => R[Key] === 0);
  const Number_ = (Key: string): number | null | string => {
    if (R[Key] == null) return null;
    const Raw = Whole(R[Key]), N = Raw == null ? null : Raw + (FromZero ? 1 : 0);
    return N == null || N < 1 || N > TargetCount ? `recipe ${Name}: ${Key} must be a target number (1 to ${TargetCount})` : N;
  };
  if (Name === "hold_and_pull") {
    const Hold = Number_("hold"), Grab = Number_("grab"), PullTo = Number_("pull_to");
    for (const Each of [Hold, Grab, PullTo]) if (typeof Each === "string") return Fail(Each);
    if (Hold == null || Grab == null || PullTo == null) return Fail("recipe hold_and_pull needs hold, grab and pull_to (target numbers)");
    const Arm = R.hold_arm === "left" || R.hold_arm === "right" ? R.hold_arm : "auto";
    return { Ok: true, Call: { Name, Hold: Hold as number, Grab: Grab as number, PullTo: PullTo as number, HoldArm: Arm, Grip: R.grip === "push" ? "push" : "pinch" } };
  }
  if (Name === "lift_together") {
    const Item = Number_("item"), Place = Number_("place");
    for (const Each of [Item, Place]) if (typeof Each === "string") return Fail(Each);
    if (Item == null) return Fail("recipe lift_together needs item (a target number)");
    const Lift = typeof R.lift_cm === "number" && Number.isFinite(R.lift_cm) ? R.lift_cm : 8;
    return { Ok: true, Call: { Name, Item: Item as number, Place: Place as number | null, LiftCm: Lift, Keep: R.keep === true } };
  }
  return Fail(`unknown recipe ${Name || "(no name)"} (${RecipeNames.join(", ")}, or null to plan the step yourself)`);
}
