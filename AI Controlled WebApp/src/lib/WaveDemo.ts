// The wave (2026-11-30: a friendly "wave hello" from one button): the bridge runs it (back end/WaveDemo.py), every step
// one of the arms' own checked moves; the page only starts it, shows where it is, and stops it (Stop and hold ends it, as
// do Hold, Coast, a disconnect and the emergency stop). Each ready arm waves; with the left arm not ready the right waves
// alone and says why (Solo). It refuses only when no arm is ready (Needs).

export const WaveDemoVersion = "wave-demo-v1";

export type WaveDemoState = {
  /** idle, running, done, stopped, failed */
  State: string; Step: string; StepIndex: number; Steps: number; Text: string; Busy: boolean;
  /** Why it may not start now, in a few words each (none: it may). */
  Needs: string[];
  /** The arms that would wave now, and why each other arm sits out. */
  Arms: string[]; SittingOut: string[];
};

const IsRecord = (Value: unknown): Value is Record<string, any> => Boolean(Value) && typeof Value === "object" && !Array.isArray(Value);
const Num = (Value: unknown, Default = 0): number => (typeof Value === "number" && Number.isFinite(Value) ? Value : Default);
const Str = (Value: unknown): string => (typeof Value === "string" ? Value : "");
const Strings = (Value: unknown): string[] =>
  (Array.isArray(Value) ? Value : []).filter((Each: unknown): Each is string => typeof Each === "string" && Each.length > 0);

/** The state message's wave_demo, or null from a bridge that does not run it (no version of ours). */
export function ReadWaveDemo(Message: unknown): WaveDemoState | null {
  const Raw = IsRecord(Message) && IsRecord(Message.wave_demo) ? Message.wave_demo : null;
  if (!Raw || Raw.version !== WaveDemoVersion) return null;
  return {
    State: Str(Raw.state) || "idle", Step: Str(Raw.step), StepIndex: Num(Raw.step_index), Steps: Num(Raw.steps), Text: Str(Raw.text),
    Busy: Raw.busy === true, Needs: Strings(Raw.needs), Arms: Strings(Raw.arms), SittingOut: Strings(Raw.sitting_out),
  };
}

/** Whether a typed prompt asks for the wave: "wave", "wave hello", "say hi", "say hello to Aaran", "wave at me please". */
export function AsksForWave(Prompt: string): boolean {
  return /^\s*(please\s+)?(wave(\s+(hello|hi))?|say\s+(hi|hello))(\s+(to|at)\s+[\w ]{1,30}?)?(\s+please)?[.!]*\s*$/i.test(Prompt);
}

/** The wave's one-line status for the Motion panel. */
export function WaveDemoLine(Wave: WaveDemoState): string {
  if (Wave.Busy) return `${Wave.Text || Wave.Step || Wave.State}${Wave.Steps ? ` (step ${Wave.StepIndex} of ${Wave.Steps})` : ""}`;
  if (Wave.Needs.length) return `Not ready: ${Wave.Needs.join("; ")}`;
  if (Wave.Text && Wave.State !== "idle") return Wave.Text;
  if (Wave.Arms.length === 1) return `Ready: the ${Wave.Arms[0]} waves alone${Wave.SittingOut.length ? ` (${Wave.SittingOut.join("; ")})` : ""}`;
  return "Ready: both arms wave hello, then go back where they started";
}
