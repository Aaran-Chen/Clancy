// THE "QWEN + SPATIAL" FRAMEWORK'S POINTING STAGE (Settings > AI framework, lib/AiFramework.ts; the bridge's half is
// back end/SpatialGrounding.py). With Base Qwen nothing here runs: App.tsx calls ApplySpatialFramework only when the
// framework is "spatial", and the locator's result goes on untouched otherwise.
//
// After the bridge measured the objects (/locate), a pointing model names the task object's pixel and its grasp spot
// (POST /spatial/point), which the bridge lifts to 3D with the capture's own depth. Then (DecideSpatial):
//   verified   the locator picked a task object and the point lies on it (within AgreeCm of its footprint): it stands.
//   seeded     the locator picked none, and the point lies on one measured object (within SeedCm of its footprint):
//              that object becomes the task match (SeedLocated), read as a desk object (its measured scene left
//              out, as the app reads any reply whose scene does not bind its task object).
//   fallback   low confidence (below MinConfidence), no 3D point, a disagreement with the locator's pick, a point on
//              no measured object, or any failure: the locator's result as Base uses it, and the log says why.
// It never invents a position: the task object is always one the bridge measured, and every plan and motion after it
// (the GRASP PLAN, reach, collision routes, motor protection) is checked as in Base. The grasp spot is checked
// against the object and kept in the record (training data); it does not move the grasp plan.

import { ReadLocateResponse, type LocateResult, type LocatedObject } from "./AiMeasurements";

export const SpatialTimeoutMs = 45_000;
export const MinConfidence = 0.5;
export const AgreeCm = 3;
export const SeedCm = 4;

type Cm = { x: number; y: number; z: number };
export type SpatialPoint = { Grid: [number, number]; Confidence: number; Pixel: [number, number] | null; DepthCm: number | null;
  DisplayCm: Cm | null; LiftError: string | null };
export type SpatialReply =
  | { Ok: true; Model: string; Seq: number | null; Found: boolean; Target: SpatialPoint | null; Grasp: SpatialPoint | null; DurationMs: number | null }
  | { Ok: false; Code: string; Error: string; DurationMs?: number | null };
export type SpatialVerdict = "verified" | "seeded" | "fallback" | "skipped";
export type SpatialDecision = { Verdict: SpatialVerdict; Reason: string; ObjectLabel: string | null; ObjectIndex: number | null;
  DistanceCm: number | null; GraspOnObject: boolean | null; Confidence: number | null };
export type SpatialInputs = { Image: string; DepthSeq: number | null; Mirrored: boolean;
  TaskObject: { Phrase: string; Name: string } | null; Model: string | null };

const IsRecord = (Value: unknown): Value is Record<string, unknown> => typeof Value === "object" && Value !== null;
const Num = (Value: unknown): number | null => (typeof Value === "number" && Number.isFinite(Value) ? Value : null);
const Round = (Value: number) => Math.round(Value * 10) / 10;

function ReadPoint(Value: unknown): SpatialPoint | null {
  if (!IsRecord(Value) || !Array.isArray(Value.grid) || Value.grid.length !== 2) return null;
  const [X, Y] = Value.grid.map(Num), Confidence = Num(Value.confidence);
  if (X == null || Y == null || Confidence == null) return null;
  const Pixel = Array.isArray(Value.pixel) && Value.pixel.length === 2 && Value.pixel.every(Item => Num(Item) != null)
    ? [Number(Value.pixel[0]), Number(Value.pixel[1])] as [number, number] : null;
  const D = IsRecord(Value.display_cm) ? Value.display_cm : null;
  const DisplayCm = D && Num(D.x) != null && Num(D.y) != null && Num(D.z) != null ? { x: Number(D.x), y: Number(D.y), z: Number(D.z) } : null;
  return { Grid: [X, Y], Confidence, Pixel, DepthCm: Num(Value.depth_cm), DisplayCm,
    LiftError: typeof Value.lift_error === "string" ? Value.lift_error : null };
}

/** The bridge's /spatial/point reply. */
export function ReadSpatialReply(Data: unknown): SpatialReply {
  if (!IsRecord(Data)) return { Ok: false, Code: "unreadable", Error: "the bridge's reply was not JSON" };
  if (Data.ok !== true) return { Ok: false, Code: typeof Data.error_code === "string" ? Data.error_code : "failed",
    Error: typeof Data.error === "string" ? Data.error : "the pointing stage failed", DurationMs: Num(Data.duration_ms) };
  return { Ok: true, Model: typeof Data.model === "string" ? Data.model : "", Seq: Num(Data.seq), Found: Data.found === true,
    Target: ReadPoint(Data.target), Grasp: ReadPoint(Data.grasp), DurationMs: Num(Data.duration_ms) };
}

/** POST /spatial/point, within SpatialTimeoutMs. A timeout or a failure is a reply (the stage falls back); the
 * task's own abort (Signal) throws, as every step of the task does. */
export async function RequestSpatialPoint(ApiUrl: string, Inputs: SpatialInputs, Signal?: AbortSignal,
  TimeoutMs = SpatialTimeoutMs): Promise<SpatialReply> {
  const Controller = new AbortController();
  let TimedOut = false;
  const Timer = setTimeout(() => { TimedOut = true; Controller.abort(); }, TimeoutMs);
  const OnAbort = () => Controller.abort();
  Signal?.addEventListener("abort", OnAbort, { once: true });
  try {
    const Response_ = await fetch(`${ApiUrl}/spatial/point`, { method: "POST", signal: Controller.signal,
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ image: Inputs.Image, depth_seq: Inputs.DepthSeq, mirrored: Inputs.Mirrored,
        phrase: Inputs.TaskObject?.Phrase, label: Inputs.TaskObject?.Name, model: Inputs.Model || undefined }) });
    if (!Response_.ok) return { Ok: false, Code: `http_${Response_.status}`, Error: `the bridge answered ${Response_.status} (an older bridge has no /spatial/point)` };
    return ReadSpatialReply(await Response_.json() as unknown);
  } catch (Failure) {
    if (Signal?.aborted) throw Failure;
    return TimedOut ? { Ok: false, Code: "timeout", Error: `no answer in ${TimeoutMs / 1000} s` }
      : { Ok: false, Code: "unreachable", Error: Failure instanceof Error ? Failure.message : String(Failure) };
  } finally {
    clearTimeout(Timer);
    Signal?.removeEventListener("abort", OnAbort);
  }
}

// How far a point lies outside an object's footprint, across the desk (its centre distance less half its larger
// side; 0 inside). Objects without a size count as points.
function OffCm(Object_: LocatedObject, Point: Cm): number {
  const Half = Object_.sizeCm ? Math.max(...Object_.sizeCm) / 2 : 0;
  return Math.max(0, Math.hypot(Object_.x - Point.x, Object_.y - Point.y) - Half);
}

function Nearest(Objects: LocatedObject[], Indexes: number[], Point: Cm): { Index: number; Off: number } | null {
  let Best: { Index: number; Off: number } | null = null;
  for (const Index of Indexes) {
    const Off = OffCm(Objects[Index]!, Point);
    if (!Best || Off < Best.Off) Best = { Index, Off };
  }
  return Best;
}

/** Verified, seeded or fallback (see the header), and why. */
export function DecideSpatial(Located: LocateResult, Reply: SpatialReply): SpatialDecision {
  const Fallback = (Reason: string, Extra: Partial<SpatialDecision> = {}): SpatialDecision =>
    ({ Verdict: "fallback", Reason, ObjectLabel: null, ObjectIndex: null, DistanceCm: null, GraspOnObject: null, Confidence: null, ...Extra });
  if (!Reply.Ok) return Fallback(`the pointing stage failed: ${Reply.Error}`);
  const Target = Reply.Target;
  if (!Reply.Found || !Target) return Fallback("the pointing model did not find the object");
  const Confidence = Target.Confidence;
  if (Confidence < MinConfidence) return Fallback(`the pointing model is unsure (confidence ${Confidence.toFixed(2)}, below ${MinConfidence})`, { Confidence });
  if (!Target.DisplayCm) return Fallback(`no 3D position at the point (${Target.LiftError ?? "no depth there"})`, { Confidence });
  const Objects = Located.objects;
  const All = Objects.map((_, Index) => Index);
  const Matches = All.filter(Index => Objects[Index]!.taskMatch);
  const GraspOn = (Index: number) => (Reply.Grasp?.DisplayCm ? OffCm(Objects[Index]!, Reply.Grasp.DisplayCm) <= AgreeCm : null);
  const Picked = (Verdict: SpatialVerdict, Index: number, Off: number, Reason: string): SpatialDecision =>
    ({ Verdict, Reason, ObjectLabel: Objects[Index]!.label, ObjectIndex: Index, DistanceCm: Round(Off), GraspOnObject: GraspOn(Index), Confidence });
  if (Matches.length) {
    const Best = Nearest(Objects, Matches, Target.DisplayCm)!;
    const Label = Objects[Best.Index]!.label;
    if (Best.Off <= AgreeCm) return Picked("verified", Best.Index, Best.Off, `the point lies on the measured "${Label}" (${Round(Best.Off)} cm from its footprint)`);
    return { ...Picked("fallback", Best.Index, Best.Off, `the point is ${Round(Best.Off)} cm from the measured "${Label}" the locator picked (more than ${AgreeCm} cm): the locator's pick stands`) };
  }
  const Best = Nearest(Objects, All, Target.DisplayCm);
  if (!Best) return Fallback("nothing was measured to pick from", { Confidence });
  if (Best.Off > SeedCm) return Fallback(`the point lies on no measured object (the nearest, "${Objects[Best.Index]!.label}", is ${Round(Best.Off)} cm away)`, { Confidence });
  return Picked("seeded", Best.Index, Best.Off, `the locator picked no task object; the point lies on the measured "${Objects[Best.Index]!.label}" (${Round(Best.Off)} cm from its footprint)`);
}

// The /locate reply each parsed result came from, so a seeded result is read again by ReadLocateResponse itself.
const LocateReplies = new WeakMap<LocateResult, unknown>();
export function RememberLocateReply<T extends LocateResult | null>(Result: T, Reply: unknown): T {
  if (Result) LocateReplies.set(Result, Reply);
  return Result;
}

/** The locator's result with the measured object at Index as the task match (and no other), read the way
 * ReadLocateResponse reads a reply without a measured scene: a desk object, like any reply whose scene does not
 * bind its task object. Null when the reply is not at hand. */
export function SeedLocated(Located: LocateResult, Index: number): LocateResult | null {
  const Reply = LocateReplies.get(Located);
  const Chosen = Located.objects[Index];
  if (!IsRecord(Reply) || !Array.isArray(Reply.objects) || !Chosen) return null;
  const Same = (Item: unknown) => IsRecord(Item) && Item.label === Chosen.label && Number(Item.x) === Chosen.x
    && Number(Item.y) === Chosen.y && Number(Item.z) === Chosen.z;
  const Position = Reply.objects.findIndex(Same);
  if (Position < 0) return null;
  const { scene: _Scene, ...Rest } = Reply;
  const Seeded = { ...Rest, scene_error: "the task object was picked by the pointing stage (Clancy + Spatial)",
    objects: Reply.objects.map((Item, Number_) => (IsRecord(Item) ? { ...Item, task_match: Number_ === Position } : Item)) };
  return RememberLocateReply(ReadLocateResponse(Seeded), Seeded);
}

/** The stage on one capture's measurement: the reply, the decision and the result to go on with. */
export async function RunSpatialStage(ApiUrl: string, Located: LocateResult, Inputs: SpatialInputs, Signal?: AbortSignal) {
  const Reply = await RequestSpatialPoint(ApiUrl, Inputs, Signal);
  let Decision = DecideSpatial(Located, Reply);
  if (Decision.Verdict === "seeded") {
    const Seeded = SeedLocated(Located, Decision.ObjectIndex!);
    if (Seeded) return { Located: Seeded, Decision, Reply };
    Decision = { ...Decision, Verdict: "fallback", Reason: `${Decision.Reason}, but the locator's reply was not at hand to seed it` };
  }
  return { Located, Decision, Reply };
}

/** Why the stage does not run on this capture, or null when it does. It runs only on what Base would use: a
 * depth-camera capture, measured without error on a camera the bridge verified, for a task with an object. */
export function SpatialSkipReason(Located: LocateResult | null, Inputs: SpatialInputs): string | null {
  if (!Inputs.TaskObject) return "the task names no object";
  if (Inputs.DepthSeq == null) return "the capture is not the depth camera's";
  if (!Located || Located.error) return "the objects were not measured";
  if (Located.cameraCheck?.Ok !== true) return "the camera is not verified";
  return null;
}

export function SpatialLogLine(Decision: SpatialDecision, Reply: SpatialReply | null): { Level: "ok" | "info" | "warn"; Text: string } {
  const Took = Reply?.DurationMs != null ? `, ${(Reply.DurationMs / 1000).toFixed(1)} s` : "";
  if (Decision.Verdict === "verified") return { Level: "ok", Text: `Clancy + Spatial: verified, ${Decision.Reason}${Took}` };
  if (Decision.Verdict === "seeded") return { Level: "info", Text: `Clancy + Spatial: picked the task object from the point, ${Decision.Reason}${Took}` };
  if (Decision.Verdict === "skipped") return { Level: "info", Text: `Clancy + Spatial: no pointing on this capture (${Decision.Reason}); the measurement is used as in Base` };
  return { Level: Reply && !Reply.Ok ? "warn" : "info", Text: `Clancy + Spatial fell back to Base: ${Decision.Reason}${Took}` };
}

/** The session record's (and the training-data episode's) "spatial_grounding" event. */
export function SpatialEvent(Decision: SpatialDecision, Reply: SpatialReply | null, Inputs: SpatialInputs): Record<string, unknown> {
  const Point = (Value: SpatialPoint | null) => (Value ? { grid: Value.Grid, confidence: Value.Confidence, pixel: Value.Pixel,
    depth_cm: Value.DepthCm, display_cm: Value.DisplayCm, lift_error: Value.LiftError } : null);
  return { framework: "spatial", verdict: Decision.Verdict, reason: Decision.Reason, object_label: Decision.ObjectLabel,
    object_index: Decision.ObjectIndex, distance_cm: Decision.DistanceCm, grasp_on_object: Decision.GraspOnObject,
    confidence: Decision.Confidence, depth_seq: Inputs.DepthSeq, model: Reply?.Ok ? Reply.Model : Inputs.Model,
    task_object: Inputs.TaskObject ? { phrase: Inputs.TaskObject.Phrase, label: Inputs.TaskObject.Name } : null,
    ...(Reply?.Ok ? { target: Point(Reply.Target), grasp: Point(Reply.Grasp), duration_ms: Reply.DurationMs }
      : Reply ? { error_code: Reply.Code, error: Reply.Error } : {}) };
}

/** App.tsx's one call, in the "spatial" framework only: the result to go on with (the locator's own when the stage
 * skips or falls back), with its log line and record. Throws only when the task itself was aborted. */
export async function ApplySpatialFramework(ApiUrl: string, Located: LocateResult | null, Inputs: SpatialInputs, Signal: AbortSignal,
  Log: (Level: "ok" | "info" | "warn", Text: string) => void, Record: (Details: Record<string, unknown>) => void): Promise<LocateResult | null> {
  const Skip = SpatialSkipReason(Located, Inputs);
  if (Skip || !Located) {
    const Decision: SpatialDecision = { Verdict: "skipped", Reason: Skip ?? "nothing measured", ObjectLabel: null, ObjectIndex: null,
      DistanceCm: null, GraspOnObject: null, Confidence: null };
    const Line = SpatialLogLine(Decision, null);
    Log(Line.Level, Line.Text);
    Record(SpatialEvent(Decision, null, Inputs));
    return Located;
  }
  const Stage = await RunSpatialStage(ApiUrl, Located, Inputs, Signal);
  Signal.throwIfAborted();
  const Line = SpatialLogLine(Stage.Decision, Stage.Reply);
  Log(Line.Level, Line.Text);
  Record(SpatialEvent(Stage.Decision, Stage.Reply, Inputs));
  return Stage.Located;
}
