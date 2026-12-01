// Routes planned ahead of a send (bridge_server.py PrePlanIk, POST /ik/preplan). Once the manual target stops
// changing (a drag released, typed values settled) and the bridge's own preview is for it, the page asks the bridge
// to plan the route there; pressing Send then starts that route at once instead of planning first. The bridge keys
// what it planned by everything the route depends on and plans again on any mismatch, so a request here is only
// ever a hint: a stale or failed one costs nothing but the planning time.
//
// Home's route the same way (PrePlanHome, POST /home/preplan): while an arm holds still and a Home press would go,
// the page asks the bridge to plan Home's route from where the arm is, so the press starts it at once. Nothing on the
// page says when that plan goes stale (the arm sagging a few steps, the other arm moving, Home saved again), so it asks
// again every HomePrePlanRefreshMs: planned already, the bridge answers at once; stale, it plans again.

/** The version the bridge's state names (route_preplan_version) when it takes POST /ik/preplan. */
export const RoutePrePlanVersion = "preplan-v1";
/** How long the target must stay put before its route is planned ahead. */
export const PrePlanSettleMs = 200;
/** The version the bridge's state names (home_preplan_version) when it takes POST /home/preplan. */
export const HomePrePlanVersion = "home-preplan-v1";
/** How often the page asks for Home's route again while the arm holds still. */
export const HomePrePlanRefreshMs = 2000;

export type PrePlanStatus = "idle" | "waiting" | "planning" | "ready" | "failed";
export type PrePlanReply = { ok?: boolean; ready?: boolean; cached?: boolean; skipped?: string; error?: string; plan_s?: number };
/** What to plan ahead now, or null when nothing should be (an edit under way, the arm moving, no bridge). Key names
 * everything the page knows the route depends on; a new key cancels whatever was asked for the old one. */
export type PrePlanRequest = { Key: string; Message: Record<string, unknown> } | null;

type Options = {
  Request: (Message: Record<string, unknown>) => Promise<PrePlanReply>;
  OnStatus: (Status: PrePlanStatus, Key: string | null) => void;
  SettleMs?: number;
  /** Ask again this long after each answer, for as long as the request stays the same (Home's route); 0: ask once. */
  RefreshMs?: number;
  SetTimer?: (Run: () => void, Ms: number) => unknown;
  ClearTimer?: (Timer: unknown) => void;
};

/** Debounces pre-plan requests: one per settled key (again every RefreshMs when that is set), a reply for a key that
 * is no longer current is dropped. */
export class PrePlanScheduler {
  private Current: PrePlanRequest = null;
  private Timer: unknown = null;
  private Asked: string | null = null;
  private Status: PrePlanStatus = "idle";
  // Moves on whenever the request changes or is forgotten: an answer to an earlier turn's question is dropped.
  private Turn = 0;
  private readonly Options: Required<Options>;

  constructor(Given: Options) {
    this.Options = {
      SettleMs: PrePlanSettleMs,
      RefreshMs: 0,
      SetTimer: (Run, Ms) => setTimeout(Run, Ms),
      ClearTimer: Timer => clearTimeout(Timer as ReturnType<typeof setTimeout>),
      ...Given,
    };
  }

  /** The latest request (call it whenever any input changes; the same key again changes nothing). */
  Update(Next: PrePlanRequest): void {
    if (Next?.Key === this.Current?.Key && (Next === null) === (this.Current === null)) {
      if (Next) this.Current = Next;
      return;
    }
    this.Cancel();
    this.Current = Next;
    if (!Next) { this.SetStatus("idle"); return; }
    this.SetStatus("waiting");
    this.Timer = this.Options.SetTimer(() => this.Fire(Next.Key), this.Options.SettleMs);
  }

  /** Forget the current request and its timer (unmount, the bridge went away). */
  Cancel(): void {
    if (this.Timer !== null) this.Options.ClearTimer(this.Timer);
    this.Timer = null;
    this.Asked = null;
    this.Turn += 1;
  }

  StatusNow(): PrePlanStatus { return this.Status; }

  private Fire(Key: string, Again = false): void {
    this.Timer = null;
    const Request = this.Current;
    if (!Request || Request.Key !== Key || (this.Asked === Key && !Again)) return;
    this.Asked = Key;
    const Turn = this.Turn;
    // Asked again (RefreshMs), what the last answer said stands until this one comes.
    if (!Again) this.SetStatus("planning");
    const Answered = (Status: PrePlanStatus) => {
      if (this.Turn !== Turn || this.Current?.Key !== Key) return; // the request moved on meanwhile
      this.SetStatus(Status);
      if (this.Options.RefreshMs > 0) this.Timer = this.Options.SetTimer(() => this.Fire(Key, true), this.Options.RefreshMs);
    };
    this.Options.Request(Request.Message).then(
      Reply => Answered(Reply?.ok && Reply.ready !== false ? "ready" : Reply?.ok ? "planning" : "failed"),
      () => Answered("failed"));
  }

  private SetStatus(Status: PrePlanStatus): void {
    this.Status = Status;
    this.Options.OnStatus(Status, this.Current?.Key ?? null);
  }
}

/** The key the page plans ahead under: the target (model frame), the elbow mode, the motion epoch (a Stop, Hold or
 * any motion moves it on: the arm only moves under one while it holds) and the throttle. Not the arm's pose: its
 * reading jitters a step or two at rest, which the bridge's own start check allows for, and a key that moved with it
 * would plan again and again. */
export function PrePlanKey(Target: { x: number; y: number; z: number; wristPitch: number }, ElbowMode: string,
  MotionEpoch: number, SpeedPercent: number): string {
  return JSON.stringify([Target.x, Target.y, Target.z, Target.wristPitch, ElbowMode, MotionEpoch, SpeedPercent]);
}

/** The key Home's route is planned ahead under, per arm: the arm and the throttle (a new key asks again at once; what
 * else the route depends on the bridge keys itself, and the page's asking again every HomePrePlanRefreshMs picks up). */
export function HomePrePlanKey(Arm: string, SpeedPercent: number): string {
  return JSON.stringify(["home", Arm, SpeedPercent]);
}

/** Whether Home's route is planned ahead for an arm now: the bridge takes it (Bridge) over a live connection (Live),
 * and a Home press for that arm would go: connected, holding (Torque), at rest (not Moving), its feedback and state
 * good (Healthy), a Home saved, and nothing else owning the arm or the bridge (Blocked: a calibration, hand guiding, a
 * bridge update, a setup step still open). */
export function HomePrePlanEligible(Arm: { Bridge: boolean; Live: boolean; Connected: boolean; Torque: boolean; Moving: boolean;
  Healthy: boolean; HomeSaved: boolean; Blocked: boolean }): boolean {
  return Arm.Bridge && Arm.Live && Arm.Connected && Arm.Torque && !Arm.Moving && Arm.Healthy && Arm.HomeSaved && !Arm.Blocked;
}
