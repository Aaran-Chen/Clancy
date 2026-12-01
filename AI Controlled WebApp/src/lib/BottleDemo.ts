// The bottle demo (Aaran 2026-11-17: "open the water bottle"): the bridge plans and runs it (back end/BottleDemoRun.py),
// every step one of the arms' own checked moves; the page only starts it, shows where it is, and stops it (Stop and
// hold ends it, as do Hold, Coast, a disconnect and the emergency stop). Two steps, since the bottle goes in by hand:
// "place" brings the right arm's open jaws to where the bottle stands on the desk (stand it in them, against the fixed,
// taped finger), "start" does the rest (and the placing too when the jaws are not there yet, for a bottle already standing
// where they go). It refuses to move until both arms are ready and the left mount is touch-calibrated (Needs).

export const BottleDemoVersion = "bottle-demo-v1";

export type BottleDemoState = {
  /** idle, planning, placing, placed, running, done, stopped, failed */
  State: string; Step: string; StepIndex: number; Steps: number; Text: string; Busy: boolean;
  /** Why it may not move now, in a few words each (none: it may). */
  Needs: string[];
  /** Each twist so far: the wrist roll's peak load, and how far the cap rose up its axis since the first (cm). */
  Twists: { PeakLoad: number; RiseCm: number }[];
  /** The plan's summary, once planned: where the bottle stands on the desk (right frame, cm), its tilt held up, and the
   * left wrist's pitch on the cap. */
  Plan: { DeskSpotCm: number[]; TiltDeg: number; LeftPitch: number; Text: string } | null;
};

const IsRecord = (Value: unknown): Value is Record<string, any> => Boolean(Value) && typeof Value === "object" && !Array.isArray(Value);
const Num = (Value: unknown, Default = 0): number => (typeof Value === "number" && Number.isFinite(Value) ? Value : Default);
const Str = (Value: unknown): string => (typeof Value === "string" ? Value : "");

/** The state message's bottle_demo, or null from a bridge that does not run it (no version of ours). */
export function ReadBottleDemo(Message: unknown): BottleDemoState | null {
  const Raw = IsRecord(Message) && IsRecord(Message.bottle_demo) ? Message.bottle_demo : null;
  if (!Raw || Raw.version !== BottleDemoVersion) return null;
  const Plan = IsRecord(Raw.plan) ? Raw.plan : null;
  return {
    State: Str(Raw.state) || "idle", Step: Str(Raw.step), StepIndex: Num(Raw.step_index), Steps: Num(Raw.steps), Text: Str(Raw.text),
    Busy: Raw.busy === true,
    Needs: (Array.isArray(Raw.needs) ? Raw.needs : []).filter((Each: unknown): Each is string => typeof Each === "string" && Each.length > 0),
    Twists: (Array.isArray(Raw.twists) ? Raw.twists : []).filter(IsRecord)
      .map((Each: Record<string, unknown>) => ({ PeakLoad: Num(Each.peak_load), RiseCm: Num(Each.tip_z) })),
    Plan: Plan ? { DeskSpotCm: (Array.isArray(Plan.desk_spot_cm) ? Plan.desk_spot_cm : []).map((Value: unknown) => Num(Value)),
      TiltDeg: Num(Plan.tilt_deg), LeftPitch: Num(Plan.left_pitch), Text: Str(Plan.text) } : null,
  };
}

/** Whether a typed prompt asks for the bottle demo: "open the water bottle", "unscrew the bottle", "open a bottle". */
export function AsksForBottleDemo(Prompt: string): boolean {
  return /^\s*(please\s+)?(open|unscrew|uncap)\s+(the\s+|a\s+|this\s+|my\s+)?(water\s+)?bottle\s*(please)?[.!]?\s*$/i.test(Prompt);
}

/** The demo's one-line status for the Motion panel. */
export function BottleDemoLine(Demo: BottleDemoState): string {
  if (Demo.Busy) return `${Demo.Text || Demo.Step || Demo.State}${Demo.Steps ? ` (step ${Demo.StepIndex} of up to ${Demo.Steps})` : ""}`;
  if (Demo.Needs.length && !["placed", "running"].includes(Demo.State)) return `Not ready: ${Demo.Needs.join("; ")}`;
  return Demo.Text || "Ready: press Show where the bottle goes, stand the bottle in the right jaws, then Open the bottle";
}
