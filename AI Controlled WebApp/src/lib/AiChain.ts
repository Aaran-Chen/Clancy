import { CloseAndLiftJson, CloseTargetFraction, GripperOpenFraction, HeldFraction } from "./AiMeasurements";
import { FootprintDistance, type Prism } from "./GraspPlan";
import type { Point3, TargetPose } from "./robotModel";

// CHAINED MOTION: one AI motion_proposal may chain ONE gripper action with ONE
// tip move, in an explicit order: "gripper_before" (the gripper moves first,
// then the tip) or "gripper_after" (the tip moves first, then the gripper).
// One approval runs both, one after the other: the second is sent only once
// the first has settled (a closing gripper stopped by an object counts: the
// bridge holds it, GRASP HOLD), and every way a task stops drops it. Sent
// alone, each of them cost a model round trip (10-25 s) and an approval.
// A chain counts as ONE motion of the task (MAX_AI_TASK_STEPS).
// What may not be chained (ChainRefusalReason) keeps apart the steps the
// GRASP PLAN and the guard rely on: the descent onto the object stays its own
// motion (the next image checks the open jaws beside it before the close;
// a THREE-LEG CHAIN, below, may lead a close and lift with the GRASP PLAN's
// descent, its close gated on the gripper's reading instead), a
// close is chained only before a straight lift (never after a move, which
// would close the jaws wherever it ends), and the jaws never open or narrow
// beside the object below its top, where the moving jaw swings toward it.
// Every leg is checked with the gripper as it will be then (App.tsx
// validateAiMotionProposal): the tip move after a gripper_before with the
// jaws at the chained fraction, the gripper after a gripper_after at the
// move's end pose. The second leg is checked again before it is sent
// (App.tsx continueChain): the first must have got where it was sent with
// nothing else moving the arm meanwhile (Coast, Hold, Home, a slider or a
// stop end the task instead), and the second is checked from the live pose.
// A held object (GraspGuard.Held) is not the object the rules keep the jaws
// away from: putting it down and releasing it is checked like any other move.
// TOGETHER: a gripper_before that OPENS the jaws runs as ONE motion with its tip
// move, when the bridge takes a gripper target with a tip move
// (gripper_with_tip_version): its route opens the gripper while the arm moves.
// Sent as two legs, the still-settling gripper crept 3 steps while the tip move
// planned and the bridge refused it (2026-10-03 14:46: only the gripper opened).
// The tip move is checked as before, with the jaws open all the way there, and
// the moving jaw also at every opening along the way (App.tsx
// validateAiMotionProposal). A close or a narrowing stays two legs: closing
// while the tip rises would lift before the jaws hold the object, and a close
// stopped by an object mid-route would trip the bridge's stall protection.
// HELD: with an object in the jaws (ChainHeld: the bridge's grasp hold, which
// outlives the task that closed them), a gripper_before that opens them is
// never chained with a tip move that goes anywhere: run first, or together as
// the move starts, it drops the object where the arm is now. 2026-10-30 22:04
// "drop it into the basket": the model said "move it over the basket and
// release it" but sent "gripper_before":0.8 with the move, and the pill bottle
// fell on the desk. The model is told to use gripper_after (release where the
// move ends) or to open the gripper alone (drop it here); it is never reordered.

export type ChainOrder = "before" | "after";
// The gripper action of a chained motion: its order and target (raw, and the 0..1 fraction, 1 open).
// Asked: the fraction the model asked for when a chained open went past GripperOpenFraction (ChainedFraction).
// Together: it opens the gripper before a tip move (ChainRunsTogether), so it may run as one motion with it.
export type ChainGripper = { Order: ChainOrder; TargetRaw: number; Fraction: number; Asked?: number | null; Together?: boolean };
// One leg of an approved chain, as it is sent (the tip's target in the model frame). "together": the
// tip move with the gripper target its route opens the jaws to on the way, one bridge motion.
export type ChainLeg = { Kind: "gripper"; TargetRaw: number; Fraction: number } | { Kind: "tip"; Target: TargetPose }
  | { Kind: "together"; Target: TargetPose; TargetRaw: number; Fraction: number };

export const ChainRules = {
  // After a close the tip only lifts: at least this far up, at most this far sideways, the wrist within this.
  LiftMinCm: 1,
  LiftSidewaysCm: 0.5,
  LiftWristDeg: 2,
  // A tip move rising less than this that ends within NearObjectCm of the task object's
  // footprint and under its top + AboveTopCm goes down beside it: the descent onto it.
  RiseCm: 0.5,
  NearObjectCm: 3,
  AboveTopCm: 1,
  // The second leg follows a tip move only once the tip stopped this close to that move's target:
  // every settled motion recorded 2026-09-29..10-01 stopped within 1.3 cm of its own (the arm sags
  // about 0.8 cm below it). Farther off, the first leg did not get there and the second is not sent.
  ArrivedCm: 1.5,
  // HELD: a tip move of at least this carries a held object somewhere else, so an opening gripper_before
  // would drop it short of there; a gripper action counts as opening the jaws on it when it goes this far
  // past both its commanded fraction and where the jaws read (a grasp hold leaves them at the object's width).
  HeldMoveCm: 1,
  HeldOpenFraction: 0.02,
};

// An object the jaws hold when a proposal is checked (App.tsx HeldObjectNow): its label, or null when
// no task named it, and how far open the gripper reads (0..1).
export type ChainHeld = { Label: string | null; Fraction: number };

/**
 * What the jaws hold when a proposal is made (HELD), or null. GraspHold: the
 * bridge's grasp hold (a close stopped by an object; it lasts until a gripper
 * command, Stop, a trip, Coast or a disconnect, so past the end of the task
 * that closed them). TaskClosed: a close was approved in this task (App.tsx
 * TaskGripperClosedRef, cleared when the next task starts), which holds only
 * while the jaws read at least HeldFraction open (closed further, they missed).
 * Fraction: how far open the gripper reads. Label: the task object the close
 * was sent on, if any.
 */
export function ReadHeldObject(GraspHold: boolean, TaskClosed: boolean, Fraction: number, Label: string | null): ChainHeld | null {
  if (!GraspHold && !(TaskClosed && Fraction >= HeldFraction)) return null;
  return { Label, Fraction };
}

/**
 * The fraction a chained gripper action runs to: an open asked past
 * GripperOpenFraction goes to it. A wider open can stop short of its target
 * (a full open stopped at 83%, 2026-09-29 22:55), and the second leg would
 * wait for it until the motion timed out; the model is told (ChainGripperText).
 */
export const ChainedFraction = (Asked: number) => Math.min(Asked, GripperOpenFraction);

const Cm = (Value: number) => (Math.abs(Value) < 0.05 ? 0 : Value).toFixed(1);
const Percent = (Fraction: number) => `${Math.round(Fraction * 100)}%`;

/**
 * Reads gripper_before / gripper_after from a motion_proposal: a 0..1
 * fraction (1 open), or an object with target_fraction. Null when neither is
 * given; an Error the model is told when both are, or the value is no fraction.
 */
export function ReadChainGripper(Source: Record<string, unknown>): { Order: ChainOrder; Fraction: number } | { Error: string } | null {
  const Read = (Value: unknown): number | null => {
    if (typeof Value === "object" && Value !== null) {
      const Item = Value as Record<string, unknown>;
      return Read(Item.target_fraction ?? Item.fraction ?? Item.open_fraction);
    }
    if (typeof Value === "string" && !Value.trim()) return null;
    const Number_ = typeof Value === "number" || typeof Value === "string" ? Number(Value) : Number.NaN;
    return Number.isFinite(Number_) ? Number_ : null;
  };
  const Before = Source.gripper_before, After = Source.gripper_after;
  const Given = (Value: unknown) => Value !== undefined && Value !== null;
  if (Given(Before) && Given(After)) {
    return { Error: "A chained motion carries ONE gripper action: give gripper_before or gripper_after, not both." };
  }
  if (!Given(Before) && !Given(After)) return null;
  const Order: ChainOrder = Given(Before) ? "before" : "after";
  const Fraction = Read(Given(Before) ? Before : After);
  if (Fraction == null || Fraction < -0.001 || Fraction > 1.001) {
    return { Error: `gripper_${Order} must be a gripper fraction from 0.0 (closed) to 1.0 (open), e.g. "gripper_${Order}":${GripperOpenFraction}.` };
  }
  return { Order, Fraction: Math.min(1, Math.max(0, Fraction)) };
}

/** How a gripper action counts: widening opens it; a move to CloseTargetFraction or less closes it; less than that narrows it. */
export function ChainGripperKind(From: number, To: number): "open" | "narrow" | "close" {
  if (To > From) return "open";
  return To <= CloseTargetFraction ? "close" : "narrow";
}

/** Whether a chained gripper action may run as one motion with its tip move: a gripper_before that opens the jaws. */
export function ChainRunsTogether(Order: ChainOrder, From: number, To: number) {
  return Order === "before" && ChainGripperKind(From, To) === "open";
}

/**
 * The gripper action in words: "open the gripper to 80%", "close the gripper", "set the gripper to 60% open".
 * Asked: the wider open the model asked for, which a chain runs to GripperOpenFraction (ChainedFraction).
 */
export function ChainGripperText(From: number, To: number, Asked: number | null = null) {
  const Kind = ChainGripperKind(From, To);
  const Capped = Asked != null && Asked > To ? ` (${Percent(Asked)} was asked for; a chained open goes to at most ${Percent(GripperOpenFraction)})` : "";
  return (Kind === "open" ? `open the gripper to ${Percent(To)}` : Kind === "close" ? "close the gripper" : `set the gripper to ${Percent(To)} open`) + Capped;
}

/**
 * The two legs in their order: "first open the gripper to 80%, then move the tip to ...";
 * run together (ChainLeg "together"): "open the gripper to 80% while moving the tip to ...".
 */
export function ChainOrderText(Order: ChainOrder, Gripper: string, Tip: string, Together = false) {
  if (Together) return `${Gripper} while ${Tip.replace(/^move /, "moving ")}`;
  return Order === "before" ? `first ${Gripper}, then ${Tip}` : `first ${Tip}, then ${Gripper}`;
}

export type ChainShape = {
  Order: ChainOrder;
  // The gripper's commanded fraction now, and the chained one.
  FromFraction: number;
  ToFraction: number;
  // The tip where the move starts and where it ends (AI display frame): the target sent, and the
  // one the model asked for when the app's snap moved it. Both must pass.
  Start: Point3;
  End: Point3;
  Requested?: Point3 | null;
  // How far the model asked the wrist to turn (the snap may turn it to reach the point, as for any lift).
  WristTurnDeg: number;
  // The task object's prism (GraspGuard.TaskPrism) and its label, when the task has one and the
  // jaws do not hold it (GraspGuard.Held): a held object is put down and released like any move.
  Task: ChainTask | null;
  // The object the jaws hold now, whichever task closed them (HELD); null or absent: nothing held.
  Held?: ChainHeld | null;
};
export type ChainTask = { Prism: Prism; Label: string };

/**
 * Why a chain would drop the object the jaws hold before its tip move gets
 * anywhere (HELD), or null: a gripper_before that opens the jaws on it, with a
 * tip move of HeldMoveCm or more (to End, or the Requested end the snap moved).
 * A gripper_after, a close or a narrowing, and an open with nothing held pass.
 */
export function ChainDropsHeldReason(Shape: ChainShape): string | null {
  const Held = Shape.Held;
  if (!Held || Shape.Order !== "before") return null;
  if (Shape.ToFraction <= Math.max(Shape.FromFraction, Held.Fraction) + ChainRules.HeldOpenFraction) return null;
  const Travel = Math.max(...[Shape.End, ...(Shape.Requested ? [Shape.Requested] : [])]
    .map(End => Math.hypot(End.x - Shape.Start.x, End.y - Shape.Start.y, End.z - Shape.Start.z)));
  if (Travel < ChainRules.HeldMoveCm) return null;
  const What = Held.Label ? `the ${Held.Label}` : "the object";
  const To = Number(Shape.ToFraction.toFixed(2));
  return `gripper_before ${To} would open the jaws holding ${What} (${Percent(Held.Fraction)} open) before the move, or as it starts, dropping it here`
    + ` (the tip is at X ${Cm(Shape.Start.x)}, Y ${Cm(Shape.Start.y)}, Z ${Cm(Shape.Start.z)}) instead of ${Cm(Travel)} cm away where the move ends.`
    + ` To release it where the move ends, send the same move with "gripper_after":${To} instead of gripper_before;`
    + ` to drop it here, open the gripper alone with no move: {"direct_servo_targets":[{"name":"gripper","target_fraction":${To}}]}.`;
}

/**
 * How far a tip position (AI display frame) is from the task object's
 * footprint when it is low beside it (within NearObjectCm, below its top +
 * AboveTopCm), where opening or narrowing the jaws swings the moving jaw
 * toward it; null when it is not.
 */
export function ChainLowBeside(Task: ChainTask, Point: Point3): number | null {
  const Near = FootprintDistance(Task.Prism.Footprint, Point);
  return Near <= ChainRules.NearObjectCm && Point.z < Task.Prism.TopZ + ChainRules.AboveTopCm ? Near : null;
}

/**
 * Why a chained gripper action may not run where the tip stopped (AI display
 * frame), the second leg's check before it is sent: opening or narrowing low
 * beside the task object. Null: it may run there.
 */
export function ChainGripperHereReason(FromFraction: number, ToFraction: number, Tip: Point3, Task: ChainTask | null): string | null {
  const Kind = ChainGripperKind(FromFraction, ToFraction);
  const Near = Kind === "close" || !Task ? null : ChainLowBeside(Task, Tip);
  if (Near == null) return null;
  return `the tip stopped beside the ${Task!.Label} below its top (${Cm(Near)} cm from it), where the moving jaw would swing toward it as the gripper ${Kind === "open" ? "opens" : "narrows"}`;
}

/**
 * Why a chained motion may not run as one, or null. The checks of each leg
 * (IK, floor, guard, the gripper's swing) are the validator's; these are the
 * rules about which two steps may follow each other without a model call.
 */
export function ChainRefusalReason(Shape: ChainShape): string | null {
  const Drops = ChainDropsHeldReason(Shape);
  if (Drops) return Drops;
  const Ends = [Shape.End, ...(Shape.Requested ? [Shape.Requested] : [])];
  for (const End of Ends) {
    const Reason = ChainShapeReason({ ...Shape, End });
    if (Reason) return Reason;
  }
  return null;
}

function ChainShapeReason(Shape: ChainShape): string | null {
  const Kind = ChainGripperKind(Shape.FromFraction, Shape.ToFraction);
  const Rise = Shape.End.z - Shape.Start.z;
  const Sideways = Math.hypot(Shape.End.x - Shape.Start.x, Shape.End.y - Shape.Start.y);
  const LiftJson = CloseAndLiftJson(6);
  // A wider open can stop short of its target (a full open stopped at 83%, 2026-09-29 22:55),
  // and the second leg would wait for it until the motion timed out.
  if (Shape.ToFraction > GripperOpenFraction + 0.005) {
    return `A chained gripper action may open the gripper to at most ${GripperOpenFraction} (gripper_${Shape.Order} ${Shape.ToFraction} was proposed): a wider open can stop short of its target, and the tip move would wait for it until the motion timed out. Use ${GripperOpenFraction}.`;
  }
  if (Kind === "close") {
    if (Shape.Order === "after") {
      return `A close is never chained after a tip move: the jaws would close wherever the move ends, before anyone has seen where that is. Propose the move alone and close the gripper at the next check-in; that close may be chained with the straight lift after it: ${LiftJson}.`;
    }
    if (Rise < ChainRules.LiftMinCm || Sideways > ChainRules.LiftSidewaysCm || Shape.WristTurnDeg > ChainRules.LiftWristDeg) {
      return `After a close the only tip move that may be chained is a straight lift (at least ${ChainRules.LiftMinCm} cm up, at most ${ChainRules.LiftSidewaysCm} cm sideways, the wrist unchanged); this one goes ${Cm(Rise)} cm up and ${Cm(Sideways)} cm sideways and turns the wrist ${Cm(Shape.WristTurnDeg)} deg. Any other move right after a close would drag the closing jaws, or what they hold, into what is around them. Close the gripper alone, or chain it with the lift: ${LiftJson}.`;
    }
    return null;
  }
  const Task = Shape.Task;
  if (!Task) return null;
  const Near = (Point: Point3) => FootprintDistance(Task.Prism.Footprint, Point);
  const Low = (Point: Point3) => ChainLowBeside(Task, Point) != null;
  if (Rise < ChainRules.RiseCm && Low(Shape.End)) {
    return `That tip move goes down beside the ${Task.Label} (it ends ${Cm(Near(Shape.End))} cm from it, below its top), which is the descent onto it: the descent is never chained with the gripper. Propose it alone, with the gripper already as the GRASP PLAN needs it, so the next image shows the open jaws beside the ${Task.Label} before they close.`;
  }
  const At = Shape.Order === "before" ? Shape.Start : Shape.End;
  if (Low(At)) {
    const Verb = Kind === "open" ? "open" : "narrow";
    return Shape.Order === "before"
      ? `The gripper would ${Verb} beside the ${Task.Label} below its top (the tip is ${Cm(Near(At))} cm from it), where the moving jaw swings toward it: a chained gripper action runs only above or away from it. Rise straight up alone first; the gripper may then be chained with the move from there.`
      : `The gripper would ${Verb} where that move ends, beside the ${Task.Label} below its top (${Cm(Near(At))} cm from it), where the moving jaw swings toward it: a chained gripper action runs only above or away from it. Propose the move alone.`;
  }
  return null;
}

// How each leg of an approved chain went: sent, skipped (it would not have moved anything), refused by
// the bridge, or not sent (a check against the arm as the first leg left it failed, or the send failed).
export type ChainLegResult = "sent" | "skipped" | "refused" | "not-sent";
// Together: it ran as one motion (one "together" leg, its result the first; the second stays null).
// First: a THREE-LEG CHAIN's first tip move in words (below), run before the gripper and tip legs; Results then has
// three entries, the first move's first.
export type ChainRun = { Order: ChainOrder; Gripper: string; Tip: string; Results: (ChainLegResult | null)[]; Why: string | null;
  Together?: boolean; First?: string };

// THREE-LEG CHAIN (2026-12-04, Aaran: chained moves approved, to cut a model round trip per pick): a motion_proposal
// may also give "first_target_cm" (an absolute X, Y, Z, with "first_wrist_pitch_degrees"): a tip move run BEFORE the
// chain's gripper action and tip move, so descend -> close -> lift (gripper_before) or lift-out/carry -> carry -> drop
// (gripper_after) is ONE motion of the task, one approval, and one check-in after it. Its move_delta_cm, if any, is
// from the first target. Every leg is still checked from the live arm before it is sent (App.tsx chainLegIssues) and
// certified by the bridge, every motion-time stop still ends it, and any leg not sent ends the chain with a check-in
// at once. What the image at a check-in between the descent and the close checked (the open jaws beside the object)
// is checked instead by the CLOSE GATE (ChainCloseGateIssue) from the gripper's reading before the close is sent, and
// the camera checks the whole chain at the check-in after it.
export const ThreeLegRules = {
  // The first move of a descend -> close -> lift ends within this of the GRASP PLAN's grasp point (a warning, as every
  // chain rule; the close gate below decides at run time).
  OnGraspCm: 1.0,
  // CLOSE GATE: the jaws read within this (fraction) of where they were sent (an object they hit on the way pushes them),
  GripperOffFraction: 0.05,
  // and the gripper's load at most this (percent of the servo's; empty jaws read about 6%), when the bridge reports it.
  MaxLoadPercent: 20,
  // A load reading older than this (s) is not used.
  LoadFreshS: 2,
};

/** The first move of a three-leg chain as the rules see it (AI display frame). */
export type FirstLegShape = { Start: Point3; End: Point3; GripperKind: "open" | "narrow" | "close"; Order: ChainOrder;
  // The GRASP PLAN's grasp point, when the task has one and the jaws do not hold its object.
  GraspPoint: Point3 | null; Task: ChainTask | null; Held: ChainHeld | null };

/**
 * Why a three-leg chain's first move may not lead its chain, or null: a close after it only where the GRASP PLAN's
 * grasp point is (the descent onto the object is the plan's, never one of the model's own), and an opening or a
 * narrowing after it never low beside the task object (the moving jaw swings toward it). A warning, as every chain rule.
 */
export function FirstLegRefusalReason(Shape: FirstLegShape): string | null {
  if (Shape.GripperKind === "close" && Shape.Order === "before") {
    if (!Shape.GraspPoint) return "A descent is chained with the close only onto a GRASP PLAN's grasp point, and this task object has none: propose the descent alone.";
    const Off = Math.hypot(Shape.End.x - Shape.GraspPoint.x, Shape.End.y - Shape.GraspPoint.y, Shape.End.z - Shape.GraspPoint.z);
    if (Off > ThreeLegRules.OnGraspCm) {
      return `first_target_cm ends ${Cm(Off)} cm from the GRASP PLAN's grasp point (X ${Cm(Shape.GraspPoint.x)}, Y ${Cm(Shape.GraspPoint.y)}, Z ${Cm(Shape.GraspPoint.z)}): a descent is chained with the close only onto the grasp point. Copy the NEXT STEP, or propose the descent alone.`;
    }
    return null;
  }
  if (Shape.GripperKind !== "close" && !Shape.Held && Shape.Task && Shape.Order === "before" && ChainLowBeside(Shape.Task, Shape.End) != null) {
    return `first_target_cm ends beside the ${Shape.Task.Label} below its top, where the gripper would then ${Shape.GripperKind}: the moving jaw swings toward it. Propose the move alone.`;
  }
  return null;
}

/** What the close gate reads before a three-leg chain's close is sent, after its descent settled. */
export type CloseGateReading = { CommandedFraction: number; PresentFraction: number; LoadPercent: number | null; LoadAgeS: number | null;
  // The bridge stopped the descent's route (a motion abort since it was sent: lib/AiTaskLoop.ts BridgeStoppedSince).
  BridgeStopped: boolean };

/**
 * CLOSE GATE: why a three-leg chain's close is not sent where its descent ended, or null. The check-in between them
 * used to show the model the open jaws beside the object before it closed them; now the gripper says it: the jaws still
 * where they were sent (an object hit on the way down pushes them), no load on them, and the bridge did not stop the
 * descent. (The tip's arrival within ChainRules.ArrivedCm is checked before this, as for every leg.) The chain then
 * ends with a check-in at once, whose image the model judges.
 */
export function ChainCloseGateIssue(Reading: CloseGateReading): string | null {
  if (Reading.BridgeStopped) return "the bridge stopped the descent before the close";
  const Off = Math.abs(Reading.PresentFraction - Reading.CommandedFraction);
  if (Off > ThreeLegRules.GripperOffFraction) {
    return `the jaws read ${Percent(Reading.PresentFraction)} open after the descent, not the ${Percent(Reading.CommandedFraction)} they were set to: something pushed them on the way down, so the close was not sent`;
  }
  const Load = Reading.LoadPercent == null ? null : Math.abs(Reading.LoadPercent);
  if (Load != null && Reading.LoadAgeS != null && Reading.LoadAgeS <= ThreeLegRules.LoadFreshS && Load > ThreeLegRules.MaxLoadPercent) {
    return `the gripper read a ${Math.round(Load)}% load after the descent (more than ${ThreeLegRules.MaxLoadPercent}%): the jaws are pressing on something, so the close was not sent`;
  }
  return null;
}

const Ordinal = (Index: number) => ["first", "second", "third", "fourth"][Index] ?? `#${Index + 1}`;
/** A chain leg's place in words: "first", "second", "third". */
export function ChainPartWord(Index: number) {
  return Ordinal(Index);
}

/** The legs of a chain run in order, in words. */
export function ChainRunLegs(Run: ChainRun): string[] {
  const Two = Run.Order === "before" ? [Run.Gripper, Run.Tip] : [Run.Tip, Run.Gripper];
  return Run.First ? [Run.First, ...Two] : Two;
}

/** Whether a split chain's Part (1 or 2) is its tip move: second when the gripper acts before it, first when after. */
export function ChainPartIsTip(Order: ChainOrder, Part: 1 | 2) {
  return (Part === 2) === (Order === "before");
}

/** The leg number (1-based) of a chain's last tip move, the one that ends at its final target: a three-leg chain
 *  (HasFirst) adds its first tip move in front. A refused leg at or before it means the final target never ran. */
export function ChainLastTipPart(Order: ChainOrder, HasFirst: boolean) {
  return (Order === "before" ? 2 : 1) + (HasFirst ? 1 : 0);
}

/** What an approved chain did, for the check-in after it: which leg ran, which did not and why. */
export function DescribeChainRun(Run: ChainRun) {
  if (Run.First) return DescribeThreeLegRun(Run);
  const Legs = Run.Order === "before" ? [Run.Gripper, Run.Tip] : [Run.Tip, Run.Gripper];
  const [First, Second] = Run.Results;
  const Why = Run.Why ? `: ${Run.Why.replace(/\.$/, "")}` : "";
  if (Run.Together) {
    const Head = `It was a chained motion, run as ONE motion: ${ChainOrderText(Run.Order, Run.Gripper, Run.Tip, true)}`;
    if (First === "refused" || First === "not-sent") return `${Head}; it did not run: it was ${First === "refused" ? "refused by the bridge" : "not sent"}${Why}.`;
    return `${Head}; the gripper opened on the way.`;
  }
  const Head = `It was a chained motion: ${ChainOrderText(Run.Order, Run.Gripper, Run.Tip)}`;
  if (First === "refused" || First === "not-sent") return `${Head}; neither part ran: the first (${Legs[0]}) was ${First === "refused" ? "refused by the bridge" : "not sent"}${Why}.`;
  if (Second === "refused" || Second === "not-sent") {
    return `${Head}; only the first part ran (${Legs[0]})${First === "skipped" ? ", and it had nothing to do" : ""}: the second (${Legs[1]}) was ${Second === "refused" ? "refused by the bridge" : "not sent"}${Why}.`;
  }
  if (First === "skipped") return `${Head}; the first part had nothing to do (${Run.Order === "before" ? "the gripper was already there" : "the tip was already there"}), and the second ran.`;
  if (Second === "skipped") return `${Head}; the first part ran, and the second had nothing to do (${Run.Order === "before" ? "the tip was already there" : "the gripper was already there"}).`;
  return `${Head}; both parts ran, in that order.`;
}

/** A three-leg chain's run for the check-in: which legs ran and which did not, and why. */
function DescribeThreeLegRun(Run: ChainRun) {
  const Legs = ChainRunLegs(Run);
  const Head = `It was a chained motion of ${Legs.length} parts: first ${Legs[0]}, then ${Legs.slice(1).join(", then ")}`;
  const Why = Run.Why ? `: ${Run.Why.replace(/\.$/, "")}` : "";
  const Stopped = Run.Results.findIndex(Result => Result === "refused" || Result === "not-sent");
  if (Stopped < 0) {
    const Skipped = Legs.filter((_, Index) => Run.Results[Index] === "skipped");
    return `${Head}; ${Skipped.length ? `every part ran or had nothing to do (${Skipped.join("; ")} had nothing to do)` : "every part ran, in that order"}.`;
  }
  const Ran = Legs.slice(0, Stopped).filter((_, Index) => Run.Results[Index] === "sent");
  const How = Run.Results[Stopped] === "refused" ? "was refused by the bridge" : "was not sent";
  return `${Head}; ${Ran.length ? `only ${Ran.join(" and ")} ran` : "no part ran"}: the ${Ordinal(Stopped)} part (${Legs[Stopped]}) ${How}${Why}, and nothing after it was sent.`;
}
