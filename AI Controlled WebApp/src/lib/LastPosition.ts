import { ArmOver, type ArmOcclusion } from "./ArmOcclusion";
import type { GraspPlanState } from "./GraspPlan";
import type { Point3 } from "./robotModel";
// Types only: AiMeasurements imports this file.
import type { LocatedObject, TaskObjectState, TaskReachability } from "./AiMeasurements";

// THE AI MAY KEEP THE TARGET'S LAST CLEAN POSITION. 2026-12-03, Aaran: "make it so the AI, no matter what AI, can kind of
// save the position. For example, if the arm is currently covering the target, if the AI wants, it can just use the latest
// position of the target instead of moving the arm all the way back to Home and doing all that stuff, if the AI doesn't
// think the target moved." With the gripper over the paper ball the camera read the part it could see 1.3 to 1.5 cm off
// (10:27): the step became "reply ask", the model backed the arm off 8 cm and came back three times, and an attempt that
// makes no progress goes back to Home (lib/GraspRetry.ts no_progress).
//
// So each check-in where the arm is over or beside the spot where the task object was last measured CLEANLY (with the
// gripper away from it, the jaws open, before any miss or failed attempt) tells the model that measurement, how old it is,
// and that it may add "use_last_position": true to its reply (LastPositionLine). The model's choice, whatever the model
// (the app reads the key from any reply: ReadUseLastPosition). With it the app takes that measurement, its size and the
// GRASP PLAN made from it back as the working ones (ApplyLastPosition), and keeps them while the arm stays over it
// (PinnedOcclusion): a reading taken with the arm in the way then neither replaces it nor plans the grasp again.
//
// What it never changes: the app's guard and the bridge check every move exactly as before (the measured objects, a
// twin reading, the basket, the floor, contact and stall protection). A failed attempt (the jaws closed on nothing, the
// lift shows no object, the object seen pushed, an overshoot, no progress) goes back to Home as before, and drops the
// clean measurement: so does a close (it may be in the jaws), a miss, a new task, and the re-home. Old (StaleS) or after
// a big arm move (BigMoveCm) it is still offered, marked STALE, and the model still chooses.

export const LastPositionRules = {
  // The reply's key (any model: Base Clancy, Clancy + Spatial; the Qwen + Skills runs hand back to these).
  Key: "use_last_position",
  // Older than this, the offer says it is stale (the model may still use it).
  StaleS: 60,
  // A tip move between two check-ins longer than this, after the arm first came over the object: stale too.
  BigMoveCm: 15,
} as const;
const Rules = LastPositionRules;

/** The task object's last clean measurement: taken with the gripper away from it (not ArmOver), the jaws open, no miss. */
export type CleanMeasurement = {
  At: number;
  Object: LocatedObject;
  Reachability: TaskReachability | null;
  // A copy of the GRASP PLAN made from it (later check-ins change the working plan in place).
  Plan: GraspPlanState | null;
  // The motions approved in the task when it was measured.
  Motions: number;
  // The tip at the last check-in, whether the arm has come over the object since, and the longest tip move between two
  // check-ins after that (cm).
  LastTip: Point3;
  Arrived: boolean;
  BigMoveCm: number;
};

const PlanOf = (Clean: { Plan: GraspPlanState | null }) => Clean.Plan?.Reach.Plan ?? null;

/**
 * A measurement the task just took as its working one (State.LastSeen and its GRASP PLAN), as a clean one; null when it
 * is not one: the gripper over or beside it (ArmOver: the arm may hide part of it), the jaws closed (it may be in them),
 * or a close on nothing (Missed).
 */
export function CleanMeasurementOf(Seen: { At: number; Object: LocatedObject; Reachability: TaskReachability | null; Motions?: number },
  Plan: GraspPlanState | null | undefined, Tip: Point3, Options: { Closed: boolean; Missed: boolean }): CleanMeasurement | null {
  if (Options.Closed || Options.Missed || Plan?.Missed) return null;
  if (ArmOver(Seen.Object, Tip, Plan?.Reach.Plan ?? null)) return null;
  return { At: Seen.At, Object: Seen.Object, Reachability: Seen.Reachability, Plan: Plan ? { ...Plan, Corridor: null } : null,
    Motions: Seen.Motions ?? 0, LastTip: { ...Tip }, Arrived: false, BigMoveCm: 0 };
}

/**
 * The clean measurement at a new check-in (Tip: the tip now): dropped once the jaws closed, after a close on nothing, or
 * while a failed grasp attempt goes back to Home (Failed); otherwise it notes the arm coming over it and a big move since.
 */
export function TrackClean(Clean: CleanMeasurement | null | undefined, Tip: Point3,
  Options: { Closed: boolean; Missed: boolean; Failed: boolean }): CleanMeasurement | null {
  if (!Clean || Options.Closed || Options.Missed || Options.Failed) return null;
  const Step = Math.hypot(Tip.x - Clean.LastTip.x, Tip.y - Clean.LastTip.y, Tip.z - Clean.LastTip.z);
  const Over = !!ArmOver(Clean.Object, Tip, PlanOf(Clean));
  return { ...Clean, LastTip: { ...Tip }, Arrived: Clean.Arrived || Over, BigMoveCm: Clean.Arrived ? Math.max(Clean.BigMoveCm, Step) : Clean.BigMoveCm };
}

export type LastPositionOffer = {
  Clean: CleanMeasurement;
  AgeS: number;
  MotionsAgo: number;
  // How far the tip is from its footprint (0 or less: over it).
  TipCm: number;
  // Why it may be out of date (empty: it is not); the model still chooses.
  Stale: string[];
  // The task's working measurement is that clean one already (nothing to take back, only to keep).
  Working: boolean;
  // The model chose it earlier and the app keeps it.
  InUse: boolean;
};

/**
 * Whether the model is offered the clean measurement at this check-in: there is one, and the arm is over or beside where
 * it was taken (ArmOver), so this check-in's camera sees the arm in the way (the object not measured, measured only
 * partly, or read with the gripper over it). Null otherwise, and always after a close or a miss.
 */
export function OfferLastPosition(State: Pick<TaskObjectState, "LastClean" | "LastSeen" | "Pinned"> | null | undefined, Tip: Point3,
  Options: { Now: number; Motions: number; Closed: boolean; Missed: boolean }): LastPositionOffer | null {
  const Clean = State?.LastClean;
  if (!State || !Clean || Options.Closed || Options.Missed) return null;
  const Over = ArmOver(Clean.Object, Tip, PlanOf(Clean));
  if (!Over) return null;
  const AgeS = Math.max(0, Math.round((Options.Now - Clean.At) / 1000));
  const MotionsAgo = Math.max(0, Options.Motions - Clean.Motions);
  const Stale = [
    ...(AgeS > Rules.StaleS ? [`it was measured ${AgeS} s ago, more than ${Rules.StaleS} s`] : []),
    ...(Clean.BigMoveCm > Rules.BigMoveCm ? [`the arm made a ${Clean.BigMoveCm.toFixed(0)} cm move since it first came over it`] : []),
  ];
  return { Clean, AgeS, MotionsAgo, TipCm: Over.TipCm, Stale, Working: State.LastSeen?.Object === Clean.Object, InUse: !!State.Pinned };
}

const Clock = (At: number) => new Date(At).toTimeString().slice(0, 8);
const Measurement = (Object_: LocatedObject) => `centre X ${Object_.x.toFixed(1)}, Y ${Object_.y.toFixed(1)}, base Z ${Object_.z.toFixed(1)}`
  + (Object_.topZ != null ? `, top Z ${Object_.topZ.toFixed(1)}` : "")
  + (Object_.sizeCm ? `, footprint about ${Object_.sizeCm[0].toFixed(1)} x ${Object_.sizeCm[1].toFixed(1)} cm` : "");

/** The check-in's line offering the clean measurement (or saying it is in use). */
export function LastPositionLine(Label: string, Offer: LastPositionOffer): string {
  const Clean = Offer.Clean;
  const Ago = `${Offer.AgeS} s${Offer.MotionsAgo ? ` and ${Offer.MotionsAgo} motion${Offer.MotionsAgo === 1 ? "" : "s"}` : ""} ago`;
  const Head = `LAST CLEAN POSITION of the ${Label}: measured with the gripper away from it at ${Clock(Clean.At)} (${Ago}): ${Measurement(Clean.Object)}`
    + `${Clean.Plan?.Reach.Plan ? ", with the GRASP PLAN made from it" : ""}.`;
  const Stale = Offer.Stale.length ? ` STALE: ${Offer.Stale.join("; ")}. Use it only if the image shows the ${Label} where it was.` : "";
  if (Offer.InUse) {
    return `${Head} IN USE: you chose "${Rules.Key}": true, so the app keeps this measurement and its GRASP PLAN while the arm stays over it,`
      + ` and readings taken with the arm in the way do not replace it.${Stale} If the image shows the ${Label} has moved, reply ask.`;
  }
  const Now = Offer.Working ? "It is the working measurement now." : "This check-in's camera sees the arm in the way, so the TASK OBJECT line above may rest on a reading the arm spoils.";
  return `${Head} ${Now} If you believe the ${Label} has not moved since, add "${Rules.Key}": true to your reply (beside task_status):`
    + ` the app then uses this measurement and its GRASP PLAN instead of measuring it again, with no trip back to Home, and keeps it while the arm stays over it.`
    + ` Leave the key out if the image shows it moved.${Stale}`;
}

/** The system prompt's rule (App.tsx AiSystemPromptBase). */
export const LastPositionPromptRule = `LAST POSITION: when the arm hides or part-hides the task object, the check-in may give its LAST CLEAN POSITION (where the app last measured it with the gripper away from it, when, and how old that is). If you believe the object has not moved since, add "${Rules.Key}": true to your reply beside task_status: the app then uses that measurement and the GRASP PLAN made from it instead of measuring the object again (no trip back to Home), and keeps it while the arm stays over the object. It is your choice; leave the key out when the image shows the object moved, and never add it when no LAST CLEAN POSITION is given. A STALE one may still be used if the image shows the object where it was. It changes no check: the app and the bridge check every move exactly as before, and a failed grasp attempt still goes back to Home.`;

const RecordOf = (Value: unknown): Record<string, unknown> | null => Value !== null && typeof Value === "object" && !Array.isArray(Value)
  ? Value as Record<string, unknown> : null;
/** Whether a reply (its parsed JSON) chose the last clean position: "use_last_position" true, beside task_status or in motion_proposal. */
export function ReadUseLastPosition(Parsed: unknown): boolean {
  const Reply = RecordOf(Parsed);
  if (!Reply) return false;
  const Yes = (Value: unknown) => Value === true || Value === 1 || (typeof Value === "string" && /^(true|yes)$/i.test(Value.trim()));
  return [Reply, RecordOf(Reply.motion_proposal)].some(Place => !!Place && (Yes(Place[Rules.Key]) || Yes(Place.useLastPosition)));
}

/**
 * The model chose the offered clean measurement: it becomes the working one again (State.LastSeen, its verdict and a copy
 * of its GRASP PLAN), the object counts as hidden by the arm at this check-in (Reading: this check-in's reading of it, not
 * used), and the app keeps it while the arm stays over it (State.Pinned). Changed: whether the working measurement or plan
 * was another one (then the model is given the TASK OBJECT line again).
 */
export function ApplyLastPosition(State: TaskObjectState, Offer: LastPositionOffer, Reading: LocatedObject | null,
  Options: { Now: number; Motions: number }): { Changed: boolean } {
  const Clean = Offer.Clean;
  const Changed = State.LastSeen?.Object !== Clean.Object || (State.Plan?.Reach.Plan ?? null) !== (Clean.Plan?.Reach.Plan ?? null)
    || !!State.Plan?.Corridor;
  State.Pinned = true;
  if (!Changed && State.Occluded) return { Changed };
  Restore(State, Clean, Occlusion(Clean, Reading, Offer.TipCm, Options));
  return { Changed };
}

/**
 * At a later check-in while the model's choice stands (State.Pinned): the arm still over where the clean measurement was
 * taken, the jaws open and no miss, the object counts as hidden (this check-in's reading, Reading, is not used) and the
 * clean measurement and plan stay the working ones. Null when the choice no longer holds (the caller releases it): the
 * arm left (the camera can measure it cleanly again), the jaws closed, a miss.
 */
export function PinnedOcclusion(State: Pick<TaskObjectState, "LastClean" | "Pinned">, Reading: LocatedObject | null, Tip: Point3,
  Options: { Closed: boolean; Missed: boolean; Now: number; Motions: number }): ArmOcclusion | null {
  const Clean = State.LastClean;
  if (!State.Pinned || !Clean || Options.Closed || Options.Missed) return null;
  const Over = ArmOver(Clean.Object, Tip, PlanOf(Clean));
  return Over ? Occlusion(Clean, Reading, Over.TipCm, Options) : null;
}

/** The working measurement and plan put back to the clean ones, hidden by the arm (Hidden). */
export function Restore(State: TaskObjectState, Clean: CleanMeasurement, Hidden: ArmOcclusion): void {
  const Note = `kept from the ${Clock(Clean.At)} clean measurement: you chose "${Rules.Key}"`;
  Object.assign(State, {
    Binding: null, Candidates: [], DetectedNow: false, Reachability: null, Occluded: Hidden,
    LastSeen: { At: Clean.At, Object: Clean.Object, Reachability: Clean.Reachability, Motions: Clean.Motions },
    Plan: Clean.Plan ? { ...Clean.Plan, Corridor: null, Note } : State.Plan ?? null,
  });
}

function Occlusion(Clean: CleanMeasurement, Reading: LocatedObject | null, TipCm: number, Options: { Now: number; Motions: number }): ArmOcclusion {
  return { Partial: Reading, TipCm, AgoS: Math.max(0, Math.round((Options.Now - Clean.At) / 1000)), MotionsAgo: Math.max(0, Options.Motions - Clean.Motions) };
}

/** The model's turn after the app took the clean measurement back: the TASK OBJECT line and NEXT STEP built on it. */
export function LastPositionPrompt(Label: string, TaskLine: string, Reminder: string | null): string {
  return [`LAST POSITION: you chose "${Rules.Key}": true. The app now uses the ${Label}'s last clean measurement and the GRASP PLAN made from it;`
    + " the reading of this check-in, its plan and its NEXT STEP no longer apply: do not use them.",
    TaskLine, Reminder ?? "",
    "Reply again with the same JSON shape: your motion_proposal follows this TASK OBJECT line's NEXT STEP (copied exactly when it gives one)."].filter(Boolean).join("\n");
}
