import { FootprintDistance, GraspRules, PushInAt, PushInEntered, PushInMaxMoveCm, type GraspPlan, type XY } from "./GraspPlan";
import { HeldFraction, NarrowCm, RiseUp, StepCopy, StepHead, type GraspState, type LocatedObject } from "./AiMeasurements";
import type { Point3, ServoName } from "./robotModel";

// RE-HOME AND RE-MEASURE AFTER A FAILED GRASP ATTEMPT. 2026-11-13 14:45-14:48, "grabe the tube thing" (back end/captures/
// 2026-11-13/recording): the camera put the hollow black tube 2.7 cm farther from the arm than it stood, the GRASP PLAN put
// the fixed jaw for a tube there, the tip went 3.4 cm past the tube's far edge, and the close shoved the tube 3 cm aside and
// closed on nothing (gripper raw 602 of a commanded 595, no grasp hold). The steps then rose 1 cm, opened the jaws beside
// the tube and planned again from a reading taken with the open gripper over it (the same 2.7 cm too far): the second close
// missed the same way. Aaran: "if it overshoots or just messes up on the first grab, it will go full all the way back to
// home so it can actually correctly remeasure the object." (That tube read 2.7 cm too far from Home too, its far rim taken
// for its middle: the re-home gives the camera its clear view and the grasp a new plan, and bounds the retries; it does not
// correct a reading that is wrong from Home as well.)
//
// So a failed attempt is found by the app (DetectGraspFailure: no model call), and the task then goes on in three steps
// the app proposes itself (lib/AppPlannedSteps.ts, the same approval card): rise straight up clear of the object, go all
// the way back to Home ("go_home": the bridge's Home route), and there throw away every measurement and GRASP PLAN of the
// object, wait for a camera frame taken after the arm stopped (FreshFrame), measure and plan again, and try again. At most
// GraspRetryRules.MaxRehomes times: the failure after that stops the task and says what failed each time (RetryStop).
// A side entry's plan (GraspPlan.Approach, a confined space) is left to its own steps: Home's route is not checked
// against the camera's scene.
//
// THE PUSH-IN APPROACH (GraspPlan.ts GraspRules.PushIn, 2026-11-13) pushes the object on purpose: its advance carries the
// object a little along the push-in line until it rests against the palm. That is not a failed attempt. Once the fingers
// have entered (PushInEntered), a re-measure counts as pushed only by what the intended push does not explain (PushedCm):
// the part of its move across the line, back toward the arm, or farther along it than the push can have carried it
// (PushInMaxMoveCm: the stop's push and the approach's clearance). And the advance ends wherever it met the object, so
// the tip short of its stop is no overshoot: it is one only off the line, or past the stop (PushInPastStopCm).

export const GraspRetryRules = {
  // Re-home retries per task; the attempt that fails after them stops the task.
  MaxRehomes: 2,
  // After the descent the tip this far from the GRASP POINT across the desk, or this far past it toward the object
  // (where the fixed jaw comes down on it): an overshoot. The steps' own alignment allows 1.5 cm away and 1.0 across.
  OvershootCm: 2.0,
  OvershootTowardCm: 1.0,
  // The descent: a tip move that ended within this of the GRASP POINT as it was sent.
  DescentTargetCm: 1.0,
  // A full re-measure this far from the plan's measurement once the gripper went down beside it: it was pushed.
  // With the gripper still over it a reading wanders (14:46:17: 1.8 cm with nothing touched), clear of it less.
  PushedNearCm: 3.0,
  PushedClearCm: 1.5,
  // A push-in's advance (GraspPlan.ts GraspRules.PushIn): the tip this far past its PUSH STOP along the line is an overshoot.
  PushInPastStopCm: 1.0,
  // An attempt takes 3 motions (open and hover, descend, close and lift): this many without reaching the close is no progress.
  AttemptMotions: 6,
  // Home: every arm joint and the wrist roll within this many steps of its saved Home (about 5 deg).
  HomeToleranceRaw: 60,
  // The re-measure waits for a depth frame this many frames after the one on screen when the arm stopped at Home, and at
  // least FreshSettleMs; with none after FreshWaitMs the task stops (the camera stalled).
  FreshFrames: 2,
  FreshSettleMs: 300,
  FreshWaitMs: 5000,
} as const;
const Rules = GraspRetryRules;

export type GraspFailureKind = "closed_on_nothing" | "lift_empty" | "object_moved" | "overshoot" | "no_progress";
export type GraspFailure = { Kind: GraspFailureKind; Text: string };

/** What a check-in knows of the attempt under way (every point in the AI's frame, as the GRASP PLAN's). */
export type GraspSignals = {
  Label: string;
  // The attempt's GRASP PLAN (null: none, so nothing is judged).
  Plan: GraspPlan | null;
  Tip: Point3;
  // The gripper now, whether a close was approved in this attempt, and the bridge's grasp hold (the jaws stopped on something).
  GripperFraction: number;
  Closed: boolean;
  GraspHold: boolean;
  // The jaws closed on nothing at the plan's grasp point (AiMeasurements ClosedOnNothing).
  JawsMissed: boolean;
  // Where the plan's measurement put the object, and this check-in's reading of it (Partial: only part of it, lib/ArmOcclusion.ts
  // PartlyMeasured; Near: taken with the gripper over or beside it).
  Source: XY | null;
  Measured: { x: number; y: number; Partial: boolean; Near: boolean } | null;
  // After the lift: it is still measured on its support where it stood.
  Left: XY | null;
  // The tip target of the motion this check-in follows (null: none, or a gripper move).
  LastTarget: Point3 | null;
  // The gripper went down beside it or closed in this attempt (GraspRetryState.Engaged), and the attempt's motions so far.
  Engaged: boolean;
  AttemptMotions: number;
  // The jaws held it through the lift (GraspRetryState.Succeeded): the grasp is done, and nothing after it is judged.
  Succeeded?: boolean;
};

const Cm = (Value: number) => Value.toFixed(1);

/** The tip against the GRASP POINT across the desk: along the jaws (+ toward the object), across them, and in all. */
export function TipMiss(Plan: GraspPlan, Tip: XY) {
  const Dx = Tip.x - Plan.Grasp.x, Dy = Tip.y - Plan.Grasp.y;
  return { Along: Dx * Plan.JawAxis.x + Dy * Plan.JawAxis.y, Across: -Dx * Plan.JawAxis.y + Dy * Plan.JawAxis.x, Cm: Math.hypot(Dx, Dy) };
}

/**
 * Whether the grasp attempt under way has failed, and how, or null. In this order:
 * - the jaws closed all the way on nothing (at the plan's grasp point, or wherever they closed: nearly fully closed with
 *   no grasp hold; a narrow object, which a grasp leaves that closed too, is left to the steps' look at the image);
 * - the jaws hold something and the arm lifted, but the object is still measured where it stood: the lift shows no object;
 * - the object was pushed: a full re-measure PushedNearCm (the gripper over it) or PushedClearCm from the plan's measurement
 *   after the gripper went down beside it;
 * - the descent overshot or missed: the tip stopped OvershootTowardCm past the GRASP POINT toward the object, or OvershootCm from it;
 * - no progress: AttemptMotions motions in the attempt without reaching the close.
 * A side entry's plan (Approach) is never judged here, and nothing is once the grasp succeeded (Succeeded: the task may
 * carry the object off and let it go, where it is then measured far from where the plan had it).
 */
export function DetectGraspFailure(Signals: GraspSignals): GraspFailure | null {
  const { Plan, Label } = Signals;
  if (!Plan || Plan.Approach || Signals.Succeeded) return null;
  const Moved = Signals.Source && Signals.Measured && !Signals.Measured.Partial
    ? Math.hypot(Signals.Measured.x - Signals.Source.x, Signals.Measured.y - Signals.Source.y) : null;
  // A push-in that has entered pushed it on purpose: only what that push does not explain counts (PushedCm).
  const Excess = Moved != null ? PushedCm(Plan, Signals.Tip, Signals.Source!, Signals.Measured!) : null;
  const Pushed = Excess != null && Excess > (Signals.Measured!.Near ? Rules.PushedNearCm : Rules.PushedClearCm);
  const PushedToo = Pushed ? `, and the camera now measures the ${Label} ${Cm(Moved!)} cm from where the GRASP PLAN had it (the close pushed it)` : "";
  if (Signals.JawsMissed) return { Kind: "closed_on_nothing", Text: `the jaws closed all the way on nothing at the GRASP PLAN's grasp point${PushedToo}` };
  if (Signals.Closed && !Signals.GraspHold && Signals.GripperFraction < HeldFraction && Plan.WidthAcrossCm >= NarrowCm) {
    return { Kind: "closed_on_nothing", Text: `the jaws are closed all the way (${Math.round(Signals.GripperFraction * 100)}% open) and never stopped on the ${Label}: they hold nothing${PushedToo}` };
  }
  const Holding = Signals.Closed && (Signals.GraspHold || Signals.GripperFraction >= HeldFraction);
  if (Holding) {
    return Signals.Left && Signals.Tip.z >= Plan.Grasp.z + GraspRules.LiftCm - 1
      ? { Kind: "lift_empty", Text: `the jaws stopped partway and the arm lifted, but the ${Label} is still measured where it stood (X ${Cm(Signals.Left.x)}, Y ${Cm(Signals.Left.y)}): the lift shows no object in the jaws` }
      : null;
  }
  if (Signals.Closed) return null;
  if (Signals.Engaged && Pushed) {
    return { Kind: "object_moved", Text: Plan.PushIn && Excess! < Moved! - 0.05
      ? `the ${Label} was pushed away: the camera now measures it ${Cm(Moved!)} cm from where the GRASP PLAN had it, ${Cm(Excess!)} cm of that not along the push-in (which carries it at most ${Cm(PushInMaxMoveCm())} cm toward its PUSH STOP)`
      : `the ${Label} was pushed: the camera now measures it ${Cm(Moved!)} cm from where the GRASP PLAN had it, after the gripper came ${Plan.PushIn ? "in" : "down"} beside it` };
  }
  const Target = Signals.LastTarget;
  // A push-in's advance ends where it met the object, anywhere on its line: off the line or past its stop is the overshoot.
  const Push = Plan.PushIn;
  if (Push && Target && Math.hypot(Target.x - Push.Start.x, Target.y - Push.Start.y, Target.z - Push.Start.z) <= Rules.DescentTargetCm) {
    // Its descent, to the approach point: missed across the desk as any descent is.
    const At = PushInAt(Plan, Signals.Tip)!, Off = Math.hypot(At.Across, At.Along + Push.ShortCm);
    if (Off > Rules.OvershootCm) {
      return { Kind: "overshoot", Text: `the descent missed the APPROACH POINT: the tip stopped ${Cm(Off)} cm from it (${Cm(Math.abs(At.Across))} cm across the push-in line)` };
    }
  } else if (Push && Target && Math.hypot(Target.x - Push.Stop.x, Target.y - Push.Stop.y, Target.z - Push.Stop.z) <= Rules.DescentTargetCm) {
    const At = PushInAt(Plan, Signals.Tip)!;
    if (At.Along > Push.PushCm + Rules.PushInPastStopCm) {
      return { Kind: "overshoot", Text: `the push-in overshot: the tip stopped ${Cm(At.Along - Push.PushCm)} cm past its PUSH STOP, deeper into the ${Label} than the GRASP PLAN allows` };
    }
    if (Math.hypot(At.Across, At.Up) > Rules.OvershootCm) {
      return { Kind: "overshoot", Text: `the push-in left its line: the tip stopped ${Cm(Math.abs(At.Across))} cm across it and ${Cm(Math.abs(At.Up))} cm ${At.Up > 0 ? "above" : "below"} it, where the jaws do not pass either side of the ${Label}` };
    }
  } else if (Target && Math.hypot(Target.x - Plan.Grasp.x, Target.y - Plan.Grasp.y, Target.z - Plan.Grasp.z) <= Rules.DescentTargetCm) {
    const Miss = TipMiss(Plan, Signals.Tip);
    if (Miss.Along > Rules.OvershootTowardCm) {
      return { Kind: "overshoot", Text: `the descent overshot: the tip stopped ${Cm(Miss.Along)} cm past the GRASP POINT toward the ${Label}, where the fixed jaw comes down on it` };
    }
    if (Miss.Cm > Rules.OvershootCm) {
      return { Kind: "overshoot", Text: `the descent missed the GRASP POINT: the tip stopped ${Cm(Miss.Cm)} cm from it (${Cm(Math.abs(Miss.Along))} cm ${Miss.Along > 0 ? "toward" : "away from"} the ${Label}, ${Cm(Math.abs(Miss.Across))} cm across the jaws)` };
    }
  }
  if (Signals.AttemptMotions >= Rules.AttemptMotions) {
    return { Kind: "no_progress", Text: `${Signals.AttemptMotions} motions in this attempt without reaching the close (a planned grasp takes ${Plan.PushIn
      ? "4: open and go above the approach point, descend, push in, close and lift" : "3: open and hover, descend, close and lift"})` };
  }
  return null;
}

/**
 * How far a re-measure (Measured) stands from the plan's measurement (Source) beyond what the plan's own motion explains.
 * Any plan but a push-in that has entered (GraspPlan.ts PushInEntered, with the tip at Tip): all of it. An entered push-in
 * carries the object along its line toward the stop: of the move's part along the line, anything from 0 to PushInMaxMoveCm
 * is the intended push; what is left (backward, beyond that, and all of it across the line) is the excess.
 */
export function PushedCm(Plan: GraspPlan, Tip: Point3, Source: XY, Measured: XY): number {
  const Dx = Measured.x - Source.x, Dy = Measured.y - Source.y;
  const Push = Plan.PushIn;
  if (!Push || !PushInEntered(Plan, Tip)) return Math.hypot(Dx, Dy);
  const Along = Dx * Push.Axis.x + Dy * Push.Axis.y, Across = -Dx * Push.Axis.y + Dy * Push.Axis.x;
  return Math.hypot(Across, Along - Math.max(0, Math.min(PushInMaxMoveCm(), Along)));
}

/**
 * A task's re-home retries. Phase: "grasping" (an attempt under way), "retreating" (it failed: the tip rises clear and
 * Home is offered), "homing" (Home was approved and sent: the next check-in is the re-measure).
 */
export type GraspRetryState = {
  // Re-home retries used: Home sent after a failed attempt.
  Rehomes: number;
  Phase: "grasping" | "retreating" | "homing";
  // The failure being recovered from; after the re-home, the last attempt's, for the model's note (Remeasured).
  Failure: GraspFailure | null;
  // Every failed attempt of the task, in order.
  Failures: GraspFailure[];
  // The gripper went down beside the object or closed in this attempt.
  Engaged: boolean;
  // The jaws held it through the lift, and it was not left where it stood: the grasp succeeded (no retry after that).
  Succeeded: boolean;
  // The motions approved in the task when this attempt began.
  AttemptStart: number;
  // The rise clear of the object was offered in this retreat (offered once: Home follows whatever it reached).
  RiseOffered: boolean;
  // Where the object was last read: only to tell which measured object is the task's at the re-measure, never planned from.
  Hint: LocatedObject | null;
  // This check-in is the re-measure from Home (RetryNote).
  Remeasured: boolean;
  // The retreats' motions approved so far (each rise, each Home): the app's own, bounded by MaxRehomes, so they come on top
  // of the motions a task is allowed (TaskMotionLimit) and a retry is not cut short by the count.
  RecoveryMotions: number;
};
export const NewGraspRetry = (): GraspRetryState => ({ Rehomes: 0, Phase: "grasping", Failure: null, Failures: [], Engaged: false, Succeeded: false, AttemptStart: 0,
  RiseOffered: false, Hint: null, Remeasured: false, RecoveryMotions: 0 });

// Low beside the object: under the HOVER POINT height within GraspRules.NearCm of it across the desk (the steps' Beside).
const LowBeside = (Plan: GraspPlan, Tip: Point3) => Tip.z < Plan.Hover.z - 1 && FootprintDistance(Plan.Prism.Footprint, Tip) <= GraspRules.NearCm;

/**
 * The attempt as this check-in finds it: Engaged once the tip is low beside the object or a close was approved; Succeeded
 * once the jaws hold something after a close (Holding: the bridge's grasp hold, or the gripper stopped partway), the arm
 * has lifted (GraspRules.LiftCm above the grasp point, less 1 cm), and the object is not still measured where it stood (Left).
 */
export function NoteAttempt(State: GraspRetryState, Plan: GraspPlan | null, Tip: Point3, Closed: boolean, Holding = false, Left = false): GraspRetryState {
  if (State.Phase !== "grasping" || !Plan) return State;
  const Engaged = State.Engaged || Closed || LowBeside(Plan, Tip);
  const Succeeded = State.Succeeded || (Closed && Holding && !Left && Tip.z >= Plan.Grasp.z + GraspRules.LiftCm - 1);
  return Engaged === State.Engaged && Succeeded === State.Succeeded ? State : { ...State, Engaged, Succeeded };
}
/** Whether every re-home retry is used: the next failed attempt stops the task. */
export const RetriesUsed = (State: GraspRetryState) => State.Rehomes >= Rules.MaxRehomes;
/** An attempt failed with a retry left: the retreat begins. Hint: the object's last reading (GraspRetryState.Hint). */
export function BeginRetreat(State: GraspRetryState, Failure: GraspFailure, Hint: LocatedObject | null): GraspRetryState {
  return { ...State, Phase: "retreating", Failure, Failures: [...State.Failures, Failure], RiseOffered: false, Hint: Hint ?? State.Hint, Remeasured: false };
}

export type RetreatAction = { Kind: "rise"; UpCm: number; ToZ: number } | { Kind: "home" };
/**
 * The retreat's next motion: low beside the object, one rise straight up to the HOVER POINT height (the steps' own rise
 * after a miss, AiMeasurements RiseUp), offered once; then Home, from wherever that left the tip.
 */
export function NextRetreat(State: GraspRetryState, Plan: GraspPlan | null, Tip: Point3, Grasp: GraspState): RetreatAction {
  if (Plan && !State.RiseOffered && LowBeside(Plan, Tip)) {
    const Rise = RiseUp(Grasp, Tip, Plan.Hover.z);
    if (Rise.Up > 0) return { Kind: "rise", UpCm: Rise.Up, ToZ: Tip.z + Rise.Up };
  }
  return { Kind: "home" };
}
/** A retreat's motion (its rise, or Home) was approved and sent. */
export const RecoveryApproved = (State: GraspRetryState): GraspRetryState => ({ ...State, RecoveryMotions: State.RecoveryMotions + 1 });
/**
 * The motions a task may make: Max (AiTaskLoop MAX_AI_TASK_STEPS) and the retreats' motions approved so far; Offering: one
 * more while a retreat's motion is on the card (it is never the task's last motion).
 */
export const TaskMotionLimit = (State: GraspRetryState, Max: number, Offering = false) => Max + State.RecoveryMotions + (Offering ? 1 : 0);
/** The retreat with its rise offered. */
export const RiseOffered = (State: GraspRetryState): GraspRetryState => ({ ...State, RiseOffered: true });
/** Home approved and sent: a retry is used, and the next check-in is the re-measure. */
export const HomeSent = (State: GraspRetryState): GraspRetryState => (State.Phase === "retreating" ? { ...State, Phase: "homing", Rehomes: State.Rehomes + 1 } : State);
/** The bridge refused that Home (nothing moved): the retreat goes on, the retry is not used, and Home is offered again. */
export const HomeRefused = (State: GraspRetryState): GraspRetryState => (State.Phase === "homing"
  ? { ...State, Phase: "retreating", Rehomes: State.Rehomes - 1, RecoveryMotions: Math.max(0, State.RecoveryMotions - 1) } : State);
/** The arm stands at Home: a new attempt begins (Motions: the motions approved in the task so far) with nothing kept of the last. */
export const HomeReached = (State: GraspRetryState, Motions: number): GraspRetryState => ({ ...State, Phase: "grasping", Engaged: false, Succeeded: false, AttemptStart: Motions,
  RiseOffered: false, Remeasured: true });
/** The re-measure was told to the model: the next check-ins are the new attempt's. */
export const RemeasureTold = (State: GraspRetryState): GraspRetryState => (State.Remeasured ? { ...State, Remeasured: false } : State);

/** Whether the arm stands at Home: every joint but the gripper (it may hold something, or stop on it) within HomeToleranceRaw of its saved Home. */
export function IsAtHome(PresentRaw: Record<ServoName, number>, HomeRaw: Record<ServoName, number>): boolean {
  const Off = (A: number, B: number) => { const D = (((A - B) % 4096) + 4096) % 4096; return Math.min(D, 4096 - D); };
  return (Object.keys(HomeRaw) as ServoName[]).every(Name => Name === "gripper" || Off(PresentRaw[Name], HomeRaw[Name]) <= Rules.HomeToleranceRaw);
}

/**
 * Whether the camera frame on screen was taken after the arm stopped at Home: Seq is the depth frame shown now, AfterSeq
 * the one shown when the arm stopped (null: the webcam, which has no frame numbers), ElapsedMs the wait so far.
 * "ready" FreshFrames frames later and after FreshSettleMs; "timeout" with none after FreshWaitMs.
 */
export function FreshFrame(Seq: number | null, AfterSeq: number | null, ElapsedMs: number): "ready" | "wait" | "timeout" {
  if (ElapsedMs < Rules.FreshSettleMs) return "wait";
  if (AfterSeq == null) return "ready";
  if (Seq != null && Seq >= AfterSeq + Rules.FreshFrames) return "ready";
  return ElapsedMs >= Rules.FreshWaitMs ? "timeout" : "wait";
}

// --- What the model, the card and the user are told ------------------------------------------

export const HomeJson = "{\"go_home\":true}";
/** The system prompt's rule (App.tsx AiSystemPromptBase). */
export const GraspRetryPromptRule = `GRASP RETRY: when a grasp attempt fails (the jaws close on nothing, the object is pushed or left behind by the lift, the tip overshoots the grasp point, or the attempt makes no progress), the app does not correct it beside the object: the TASK OBJECT line's NEXT STEP rises straight up and then gives "motion_proposal":${HomeJson}, which takes every joint all the way back to Home, where the camera sees the object clear of the arm. The app then measures it again with a new camera frame, discards every earlier measurement and GRASP PLAN, and gives a new GRASP PLAN to follow (at most ${Rules.MaxRehomes} such retries per task). "go_home" is accepted only when the NEXT STEP gives it: copy it exactly, alone, and never propose it yourself.`;
/** Why a go_home the NEXT STEP did not give is not sent. */
export const HomeNotOfferedIssue = "go_home is accepted only as the NEXT STEP after a failed grasp attempt (GRASP RETRY): the TASK OBJECT line does not give it now.";
export const RetryStepNote = "This is the app's recovery step after a failed grasp attempt, proposed by the app without asking the AI: the arm goes back to Home and the object is measured again from there. Check it before approving.";
export const RetryRunReason = "the grasp attempt failed, so the app takes the arm back to Home to measure the object again (lib/GraspRetry.ts)";

const Attempt = (State: GraspRetryState) => State.Failures.length;
const RetryOf = (State: GraspRetryState) => `re-home retry ${Math.min(State.Rehomes + (State.Phase === "retreating" ? 1 : 0), Rules.MaxRehomes)} of ${Rules.MaxRehomes}`;

/** The retreat's step, as a NEXT STEP sentence (no word of it asks for a look at the camera: the app runs it itself). */
function RetreatStep(Label: string, Action: RetreatAction) {
  return Action.Kind === "rise"
    ? `the grasp attempt failed, so the arm goes back to Home: first rise straight up to Z ${Cm(Action.ToZ)}, clear of the ${Label}: "motion_proposal":{"move_delta_cm":{"left":0,"farther":0,"up":${Cm(Action.UpCm)}}}.`
    : `the grasp attempt failed: go all the way back to Home (every joint to its saved Home pose), where the camera sees the ${Label} clear of the arm and the app measures it again: "motion_proposal":${HomeJson}.`;
}
/**
 * The TASK OBJECT line while the arm retreats to Home after a failed attempt: what failed, that nothing measured so far
 * is planned from again, and the NEXT STEP (the rise, then Home), in the form the steps' readers take
 * (AiMeasurements NextStepOf, PlannedStepOf).
 */
export function RetreatLine(Label: string, State: GraspRetryState, Action: RetreatAction, Tip: Point3, Grasp: GraspState): string {
  return `TASK OBJECT "${Label}": GRASP ATTEMPT ${Attempt(State)} FAILED: ${State.Failure?.Text ?? "the grasp did not hold it"}.`
    + ` The app does not plan the grasp again from here: with the arm beside the ${Label} the camera measures it poorly. It takes the arm all the way back to Home,`
    + ` measures the ${Label} again from there with a new camera frame and makes a new GRASP PLAN (${RetryOf(State)}).`
    + ` Until then there is no GRASP POINT or HOVER POINT: do not descend, do not open the gripper beside it and do not move toward it.`
    + `${StepHead(Tip, Grasp)}${RetreatStep(Label, Action)}${StepCopy}`
    + " Coordinates in your earlier replies are stale: do not reuse them.";
}
/** The chat's reply when the app proposes the retreat's step itself. */
export function RetryStepReply(Label: string, State: GraspRetryState, Action: RetreatAction) {
  const Step = Action.Kind === "rise" ? `rise straight up ${Cm(Action.UpCm)} cm, clear of the ${Label}, before going back to Home`
    : `go all the way back to Home, then measure the ${Label} again from there and plan the grasp again`;
  return `Grasp attempt ${Attempt(State)} failed: ${State.Failure?.Text ?? "the grasp did not hold it"}. The app's recovery step (${RetryOf(State)}; the AI was not asked): ${Step}.`
    + " Approve it to go on, or Block to stop the task.";
}
/** The check-in's line for the model at the re-measure from Home; null at any other check-in. */
export function RetryNote(Label: string, State: GraspRetryState): string | null {
  if (!State.Remeasured) return null;
  const Last = State.Rehomes >= Rules.MaxRehomes;
  return `GRASP RETRY ${State.Rehomes} of ${Rules.MaxRehomes}: grasp attempt ${Attempt(State)} failed (${State.Failure?.Text ?? "the grasp did not hold it"}).`
    + ` The arm went all the way back to Home and the ${Label} is measured again in this check-in, from a camera frame taken after the arm stopped there:`
    + ` every earlier measurement and GRASP PLAN of it is discarded, and the TASK OBJECT line gives the new ones. Follow its NEXT STEP from the start (open and hover, descend, close and lift).`
    + (Last ? ` This is the last retry: if this attempt fails too, the app stops the task.` : "");
}
/** Why the task stops once an attempt fails with every re-home retry used, and what the user is told to do. */
export function RetryStop(Label: string, State: GraspRetryState, Failure: GraspFailure): { Reason: string; Advice: string } {
  const All = [...State.Failures, Failure];
  return { Reason: `the grasp of the ${Label} failed ${All.length} times, the last ${State.Rehomes} after going back to Home and measuring it again (the limit is ${Rules.MaxRehomes} re-home retries): `
      + All.map((Item, Index) => `attempt ${Index + 1}: ${Item.Text}`).join("; ") + ".",
    Advice: `Check that the ${Label} stands in clear view of the camera and within the arm's reach, and that the camera measures it where it really is (the blue box in the 3D view), then send the task again.` };
}
