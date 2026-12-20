// STEP TIMING (2026-12-04, Aaran: "make it faster"): where one task step's time goes between the prompt (or a task's
// auto check-in) and the approve that sends its motion, as one "step_timing" session event (recording/ai.jsonl).
// The session events already carry their own times; the marks in between (the arm-still wait, the camera frame, the
// /locate answer, the depth image, the model call's start) are set where they happen (MarkStep). Every mark is ms
// after the step's start, in the order they happened; phases_ms are the gaps between consecutive marks.

// Session events that mark a step; "task_check_in" and "prompt" start one, "approve" ends it (and is recorded).
const StartEvents = new Set(["task_check_in", "prompt"]);
const MarkEvents = new Set(["prompt_route", "vision", "trash_classification", "grasp_plan", "planned_step", "reply", "snap", "result",
  "auto_approve", "approve_refused", "no_op"]);

export type StepTimingRecord = { auto: boolean; total_ms: number; marks: [string, number][]; phases_ms: Record<string, number> };

export class StepTimer {
  private T0: number | null = null;
  private Auto = false;
  private Marks: [string, number][] = [];

  /** Starts a step at Now (performance.now() ms). */
  Begin(Now: number, Auto: boolean): void {
    this.T0 = Now;
    this.Auto = Auto;
    this.Marks = [];
  }

  /** A mark of the running step (none running: ignored). A repeated name gets a count ("reply#2"). */
  Mark(Name: string, Now: number): void {
    if (this.T0 == null) return;
    const Seen = this.Marks.filter(([Each]) => Each === Name || Each.startsWith(`${Name}#`)).length;
    this.Marks.push([Seen ? `${Name}#${Seen + 1}` : Name, Math.round(Now - this.T0)]);
  }

  /** Ends the step at Now with its last mark: the record, or null when no step was running. */
  End(Name: string, Now: number): StepTimingRecord | null {
    if (this.T0 == null) return null;
    this.Mark(Name, Now);
    const Phases: Record<string, number> = {};
    let Last: [string, number] = ["start", 0];
    for (const Mark of this.Marks) {
      Phases[`${Last[0]}->${Mark[0]}`] = Mark[1] - Last[1];
      Last = Mark;
    }
    const Record: StepTimingRecord = { auto: this.Auto, total_ms: Last[1], marks: this.Marks, phases_ms: Phases };
    this.T0 = null;
    this.Marks = [];
    return Record;
  }

  /**
   * A session event's part in the step: a start, a mark or the end. The end's record (to be recorded as
   * "step_timing"), else null.
   */
  NoteEvent(Type: string, Now: number): StepTimingRecord | null {
    if (StartEvents.has(Type)) { this.Begin(Now, Type === "task_check_in"); return null; }
    if (Type === "approve") return this.End("approve", Now);
    if (Type === "task_end" || Type === "task_stop") { this.T0 = null; this.Marks = []; return null; }
    if (MarkEvents.has(Type)) this.Mark(Type, Now);
    return null;
  }
}

/** The page's one step timer (App.tsx recordSessionEvent and MarkStep). */
export const PageStepTimer = new StepTimer();

/** A mark of the running step, now. */
export function MarkStep(Name: string): void {
  PageStepTimer.Mark(Name, performance.now());
}
