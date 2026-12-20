import type { ChatMessage } from "./OllamaChat";
import type { LocateResult, LocatedObject } from "./AiMeasurements";
import { RedLine, type KeepOutLine } from "./KeepOut";
import type { PointToObjectReply, QuickBridge } from "./ClancyQuickBridge";
import { BuildLookMessages, GridToPixel, LooksMerged, OutOfReach, ParseLookReply, QuickLimits, type LookReply, type QuickFrame } from "./ClancyQuick";

// BASE CLANCY LIKE CLANCY QUICK (Aaran 2026-12-16: "make the finind objects and aproval and safedy of base the same as that
// of quick"). Base keeps its own planning (the model's motion proposals, the GRASP PLAN); three things follow Quick:
//   Finding   Qwen points at the item on the head camera image with Quick's own look prompt (lib/ClancyQuick.ts
//             BuildLookMessages, the wrist image 2 as evidence only) and the bridge measures that spot (/point_to_object,
//             Quick's out-of-reach rule, merge check and point retries). No /locate, so no camera gate (as Quick).
//   AutoRun   no per-move approval: every offered move is approved at once through Approve's own checks (Stop still stops).
//   Safety    no red-line keep-out and no app-side contact refusals (basket, desk floor, jaw floor): they warn, as
//             RouteRunner.ContactRefusals False does on the bridge. Joint limits, IK reach, servo protection and Stop stay.
// Each is a flag here: set one false to restore Base's old behaviour for it.
export const BaseLikeQuick = { Finding: true, AutoRun: true, NoKeepOut: true, NoContactRefusals: true };

const IsBase = (Framework: unknown) => Framework === "base";
export const BaseFindsLikeQuick = (Framework: unknown) => IsBase(Framework) && BaseLikeQuick.Finding;
export const BaseAutoRuns = (Framework: unknown) => IsBase(Framework) && BaseLikeQuick.AutoRun;
export const BaseContactAdvisory = (Framework: unknown) => IsBase(Framework) && BaseLikeQuick.NoContactRefusals;
/** The keep-out line in force: none for Base (as Quick), the red line otherwise. */
export function KeepOutLineFor(Framework: unknown): KeepOutLine | null {
  return IsBase(Framework) && BaseLikeQuick.NoKeepOut ? null : RedLine;
}
/** The auto-approve's wait for Base's auto-run: none (Quick has no card); the checkbox's own wait otherwise. */
export const BaseAutoRunDelayMs = 0;

/** A /point_to_object measurement as a /locate object (display frame, as /locate's). */
export function LocatedFromPoint(Label: string, M: PointToObjectReply, TaskMatch: boolean): LocatedObject | null {
  const C = M.center_cm;
  if (!C) return null;
  const S = M.size_cm ?? null;
  const Yaw = M.yaw_deg ?? null;
  const Rad = (Yaw ?? 0) * Math.PI / 180;
  // The footprint's axis-aligned box (sizeCm is along X and Y), and its long side where the bridge gave a yaw.
  const Box: [number, number] | null = S ? [Math.abs(S.length * Math.cos(Rad)) + Math.abs(S.width * Math.sin(Rad)),
    Math.abs(S.length * Math.sin(Rad)) + Math.abs(S.width * Math.cos(Rad))] : null;
  return { label: Label, x: C.x, y: C.y, z: C.z, extrapolated: false, unstable: false,
    topZ: M.top_z_cm ?? null, heightCm: S?.height ?? null, sizeCm: Box,
    ...(S && Yaw != null ? { yawDeg: Yaw, orientedSizeCm: [S.length, S.width] as [number, number] } : {}),
    depthMeasured: true, supportMeasured: M.support_z_cm != null, supportZMeasured: M.support_z_cm ?? null, validFraction: null,
    supportBranch: M.in_basket ? "bin" : "desk", taskMatch: TaskMatch, taskQueryOnly: false, refined: null, outsideCalibrationCm: null };
}

export type QuickFindMeasure = { Label: string; Pixel: [number, number]; Reply: PointToObjectReply };
export type QuickFindResult = { Located: LocateResult; Look: LookReply | null; Measures: QuickFindMeasure[]; Tries: number; Seqs: (number | null)[] };

const NotChecked = (Seq: number | null) => ({ Ok: true, AngleDeg: null, OffsetCm: null, ReferenceFittedAt: null, Seq,
  Reason: "not checked: Base finds objects as Clancy Quick does (/point_to_object), with no camera gate" });

/**
 * Quick's look and measure on one frame, as a /locate result for Base: the look's targets (the item first, the task
 * match, then where it goes) measured by /point_to_object. A target that fails (not measured, out of reach, merged) is
 * pointed again with the reason, at most QuickLimits.MaxPointRetries more times; then the result carries the error
 * (CameraGateFailure stops the task with it, as Quick ends an item it cannot measure). Done: no objects, no error.
 * Recapture: each re-point looks at and measures a fresh frame, as Quick captures per look (Test Record 3, 2026-12-16:
 * the capture's depth was gone by the 2nd re-point, 8 to 10 s per look against /point_to_object's 15 s fallback, so 27
 * of 37 measures read "no depth frame for capture N"). Holding: the item the jaws hold (Quick's look line), which is
 * then no task match unless the target names it (the step's other target is where it goes).
 */
export async function QuickFindLocate(Input: { Task: string; Frame: QuickFrame; Ask(Messages: ChatMessage[], Signal: AbortSignal): Promise<string>;
  Bridge: QuickBridge; Signal: AbortSignal; Arm?: "right" | "left"; Recapture?: () => Promise<QuickFrame | null>; Holding?: string | null }): Promise<QuickFindResult> {
  const { Signal } = Input;
  let Frame = Input.Frame;
  const Seqs: (number | null)[] = [];
  const Holding = Input.Holding?.trim() || null;
  const Names = (Label: string) => !Holding || Label.toLowerCase().includes(Holding.toLowerCase()) || Holding.toLowerCase().includes(Label.toLowerCase());
  const Measures: QuickFindMeasure[] = [];
  let Feedback: string | null = null, Why = "no target", Look: LookReply | null = null;
  for (let Try = 1; Try <= QuickLimits.MaxPointRetries + 1; Try += 1) {
    Signal.throwIfAborted();
    if (Try > 1 && Input.Recapture) {
      const Fresh = await Input.Recapture();
      Signal.throwIfAborted();
      if (Fresh) Frame = Fresh;
    }
    Seqs.push(Frame.Seq);
    const Text = await Input.Ask(BuildLookMessages({ Task: Input.Task, Image: Frame.Image, Width: Frame.Width, Height: Frame.Height,
      Previous: null, Handled: [], Feedback, Holding, Wrist: Frame.Wrist ?? null }), Signal);
    Signal.throwIfAborted();
    const Parsed = ParseLookReply(Text);
    if (!Parsed.Ok) { Why = `the look's reply could not be read (${Parsed.Error})`; Feedback = `Your last reply could not be read (${Parsed.Error}). Reply with the JSON only.`; continue; }
    Look = Parsed.Value;
    if (Look.Done) return { Located: { objects: [], rmsCm: null, error: null, errorCode: null, cameraCheck: NotChecked(Frame.Seq), withheld: [] }, Look, Measures, Tries: Try, Seqs };
    const Targets = Look.Targets?.length ? Look.Targets
      : [{ Label: Look.Label, Point: Look.Point }, ...(Look.Dest.Kind !== "basket" ? [{ Label: Look.Dest.Label, Point: Look.Dest.Point }] : [])];
    const Objects: LocatedObject[] = [], Failed: string[] = [], ThisTry = Measures.length;
    for (const [Index, Each] of Targets.entries()) {
      const Pixel = GridToPixel(Each.Point, Frame);
      const M = await Input.Bridge.PointToObject({ u: Pixel[0], v: Pixel[1], arm: Input.Arm ?? "right", ...(Frame.Seq != null ? { seq: Frame.Seq } : {}),
        mirrored: Frame.Mirrored, image_width: Frame.Width, image_height: Frame.Height }, Signal);
      Signal.throwIfAborted();
      Measures.push({ Label: Each.Label, Pixel, Reply: M });
      const Far = M.ok && M.center_cm ? OutOfReach(M) : null;
      const Merged = M.ok && M.center_cm ? LooksMerged(M, Measures.slice(ThisTry).filter(O => O.Reply !== M && O.Reply.ok).map(O => O.Reply.center_cm)) : null;
      const Object_ = M.ok && !Far && !Merged ? LocatedFromPoint(Each.Label, M, Index === 0 && Names(Each.Label)) : null;
      if (Object_) Objects.push(Object_);
      else Failed.push(`the ${Each.Label}: ${Far ? `it is ${Far}` : Merged ?? M.reason ?? "the bridge could not measure it"}`);
    }
    if (!Failed.length) return { Located: { objects: Objects, rmsCm: null, error: null, errorCode: null, cameraCheck: NotChecked(Frame.Seq), withheld: [] }, Look, Measures, Tries: Try, Seqs };
    Why = Failed.join("; ");
    Feedback = `Some targets could not be used: ${Why}. Point at them again (more precisely), or choose another step.`;
  }
  return { Located: { objects: [], rmsCm: null, error: `Clancy Quick's pointing found no usable target (${Why})`, errorCode: "point_failed",
    cameraCheck: NotChecked(Frame.Seq), withheld: [] }, Look, Measures, Tries: QuickLimits.MaxPointRetries + 1, Seqs };
}
