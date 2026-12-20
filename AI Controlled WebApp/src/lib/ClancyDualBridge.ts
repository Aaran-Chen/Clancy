import type { Cm3, PointToObjectReply, RouteStepResult, RunRouteReply, Waypoint } from "./ClancyQuickBridge";

// CLANCY DUAL's two bridge calls (lib/ClancyDual.ts; back end/DualRoute.py):
//   POST /dual_measure  every target Qwen pointed at in ONE call: the item's shape, the surface point under the pixel
//                       (a zipper pull, a spot on a bag) and each arm's reach facts.
//   POST /run_dual      both arms' waypoint lists as ONE request: both checked before either moves, each arm's list run
//                       at the same time with sync barriers between them, one arm's early end stopping the other.
// A mock of both (no bridge, no motion) runs the whole loop in tests and, with localStorage "SO101.ClancyQuickMock" = "1",
// in the app.

export type ArmSide = "left" | "right";
export const ArmSides: ArmSide[] = ["right", "left"];
export type Reach = NonNullable<PointToObjectReply["reach"]>;

export type DualMeasureRequest = {
  seq?: number; mirrored?: boolean; image_width?: number; image_height?: number;
  // kind "spot": a place to work at (the surface point under the pixel); "item": a whole thing (its measured shape).
  targets: { label: string; u: number; v: number; kind?: "item" | "spot" }[];
};
export type DualMeasuredTarget = {
  label: string; kind: "item" | "spot"; ok: boolean;
  item: PointToObjectReply | null;
  point_cm: Cm3 | null; point_error?: string;
  reach: Partial<Record<ArmSide, Reach>>;
};
// ready: per arm the bridge has, null when a route may start on it now, else why not ("connect the left arm", "hold the
// left arm (torque on)", "clear the left arm's fault"); an arm the bridge does not have is left out.
export type DualMeasureReply = { ok: boolean; reason?: string; targets: DualMeasuredTarget[]; arms?: ArmSide[]; ready?: Partial<Record<ArmSide, string | null>>; elapsed_ms?: number; version?: string };

// The waypoints a two-arm list may hold beyond Clancy Quick's (back end/RouteRunner.py):
/** The tool straight down until it touches (max_cm at most 6); hold: it stays there pressing (a hold-down). */
export type PressDown = { action: "press_down"; max_cm?: number; hold?: boolean; x?: number; y?: number; z?: number; pitch?: number };
/** The tool along dx, dy, dz until it meets something, at most their length (6 cm); it holds there unless hold is false. */
export type Push = { action: "push"; dx?: number; dy?: number; dz?: number; hold?: boolean };
/** A move from where the arm stands when its leg starts (after a push or a hold-down nobody knows where that is). */
export type MoveBy = { dx?: number; dy?: number; dz?: number; pitch?: number };
export type SyncPoint = { sync: string; lockstep?: boolean };
export type DualWaypoint = Exclude<Waypoint, { action: "checkpoint" }> | PressDown | Push | MoveBy;
export type DualStep = DualWaypoint | SyncPoint;

export type DualArmRequest = { waypoints: DualStep[]; holding?: boolean; released?: boolean };
export type RunDualRequest = { arms: Partial<Record<ArmSide, DualArmRequest>>; check_only?: boolean; speed_percent?: number };
export type DualStepResult = RouteStepResult & { contact?: boolean; pressed_cm?: number; contact_z_cm?: number | null; contact_cm?: Cm3 | null; holding?: boolean; reason?: string };
export type DualArmReply = Omit<RunRouteReply, "results" | "refused"> & { results?: DualStepResult[]; refused?: { index: number | null; reason: string; peer?: boolean } | null; checked?: boolean };
export type RunDualReply = {
  ok: boolean;
  arms: Partial<Record<ArmSide, DualArmReply>>;
  stopped_by?: ArmSide | null;
  stop_reason?: string | null;
  refused?: Partial<Record<ArmSide | "arm" | "reason", unknown>> | null;
  sync?: { name: string; at_s: Partial<Record<ArmSide, number>>; waited_s: Partial<Record<ArmSide, number>> }[];
  lockstep?: { name?: string | null; seconds?: Partial<Record<ArmSide, number>>; speed_percent?: Partial<Record<ArmSide, number>>; error?: string }[];
  checked?: boolean | null;
  version?: string;
  elapsed_s?: number;
  error?: string;
};

export type DualBridge = {
  Measure(Request: DualMeasureRequest, Signal?: AbortSignal): Promise<DualMeasureReply>;
  RunDual(Request: RunDualRequest, Signal?: AbortSignal): Promise<RunDualReply>;
  /** Stops every arm at once (the bridge's Stop with no arm named: each holds where it is). */
  StopAll?: () => void;
};

async function PostJson<T>(Url: string, Body: unknown, Signal: AbortSignal | undefined, TimeoutMs: number): Promise<T> {
  const Timeout = new AbortController();
  const Timer = setTimeout(() => Timeout.abort(), TimeoutMs);
  const OnAbort = () => Timeout.abort();
  Signal?.addEventListener("abort", OnAbort);
  try {
    const Response = await fetch(Url, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(Body), signal: Timeout.signal });
    const Text = await Response.text();
    let Data: unknown = null;
    try { Data = JSON.parse(Text); } catch { /* below */ }
    // A bridge without the endpoint (404) is an error, not a refusal: the bridge update is not loaded.
    if (Response.status === 404) throw new Error(`the bridge has no ${new URL(Url).pathname} (restart the bridge to load Clancy Dual)`);
    if (Data && typeof Data === "object" && "ok" in Data) return Data as T;
    throw new Error(`${Url} answered ${Response.status}: ${Text.slice(0, 200) || "no body"}`);
  } catch (Failure) {
    if (Signal?.aborted) throw new Error("stopped");
    if (Timeout.signal.aborted) throw new Error(`${Url} did not answer in ${Math.round(TimeoutMs / 1000)} s`);
    throw Failure;
  } finally {
    clearTimeout(Timer);
    Signal?.removeEventListener("abort", OnAbort);
  }
}

/** The live bridge (ApiUrl: http://host:8000). /run_dual answers when both arms have stopped. */
export function CreateDualBridge(ApiUrl: string): DualBridge {
  return {
    Measure: (Request, Signal) => PostJson<DualMeasureReply>(`${ApiUrl}/dual_measure`, Request, Signal, 20_000),
    RunDual: (Request, Signal) => PostJson<RunDualReply>(`${ApiUrl}/run_dual`, { frame: "display", ...Request }, Signal, 300_000),
  };
}

const MockPan: Record<ArmSide, Cm3> = { right: { x: -13.3, y: 0, z: 4.73 }, left: { x: 13.3, y: 0, z: 4.73 } };

/** A measured target as the mock (and the tests) make one: an item at Centre, with both arms' reach from their pan axes. */
export function MockTarget(Label: string, Centre: Cm3, Options: { Kind?: "item" | "spot"; Size?: { width: number; length: number; height: number }; Yaw?: number; Pitch?: number } = {}): DualMeasuredTarget {
  const Kind = Options.Kind ?? "item", Size = Options.Size ?? { width: 4.1, length: 6.3, height: 2.8 };
  const Top = Kind === "spot" ? Centre.z : Centre.z + Size.height / 2;
  const Reach = (Side: ArmSide): Reach => ({ pan_axis_cm: MockPan[Side], distance_cm: Math.round(Math.hypot(Centre.x - MockPan[Side].x, Centre.y - MockPan[Side].y) * 100) / 100,
    grasp: { z: Centre.z, steepest_pitch: Options.Pitch ?? -75 }, lift: { z: Top + (Kind === "spot" ? 5 : 10), steepest_pitch: Options.Pitch ?? -60 } });
  return { label: Label, kind: Kind, ok: true, point_cm: { x: Centre.x, y: Centre.y, z: Top },
    item: Kind === "spot" ? { ok: false, reason: "nothing raised near the point" }
      : { ok: true, reason: "raised", center_cm: Centre, top_z_cm: Top, support_z_cm: Top - Size.height, size_cm: Size, yaw_deg: Options.Yaw ?? 0, in_basket: false },
    reach: { right: Reach("right"), left: Reach("left") } };
}

/**
 * A scripted mock: each call takes the next scripted reply (the last one repeats), defaulting to plausible answers (every
 * target measured where its pixel maps on a 60 x 40 cm desk, every route finished). Calls are logged. Nothing moves.
 */
export function CreateMockDualBridge(Script: { Measures?: DualMeasureReply[]; Runs?: (RunDualReply | ((Request: RunDualRequest) => RunDualReply))[]; DelayMs?: number;
  Ready?: Partial<Record<ArmSide, string | null>> } = {}) {
  // "arms": a measure with no targets (the loop asking which arms can move); it takes no scripted reply.
  const Calls: { Kind: "arms" | "measure" | "run"; Request: unknown }[] = [];
  const Ready = Script.Ready ?? { right: null, left: null };
  let MeasureAt = 0, RunAt = 0;
  const Wait = (Signal?: AbortSignal) => new Promise<void>((Done, Fail) => {
    if (!Script.DelayMs) { Done(); return; }
    const Timer = setTimeout(Done, Script.DelayMs);
    Signal?.addEventListener("abort", () => { clearTimeout(Timer); Fail(new Error("stopped")); });
  });
  const Bridge: DualBridge & { Calls: typeof Calls } = {
    Calls,
    async Measure(Request, Signal) {
      if (!Request.targets.length) { Calls.push({ Kind: "arms", Request }); return { ok: true, targets: [], arms: ["right", "left"], ready: Ready }; }
      Calls.push({ Kind: "measure", Request });
      await Wait(Signal);
      const Scripted = Script.Measures?.length ? Script.Measures[Math.min(MeasureAt++, Script.Measures.length - 1)] : null;
      if (Scripted) return { ready: Ready, ...Scripted };
      const W = Request.image_width || 1280, H = Request.image_height || 720;
      return { ok: true, arms: ["right", "left"], ready: Ready, elapsed_ms: 40, targets: Request.targets.map(T =>
        MockTarget(T.label, { x: Math.round((T.u / W - 0.5) * 60 * 100) / 100, y: Math.round((45 - T.v / H * 40) * 100) / 100, z: T.kind === "spot" ? -1.5 : -0.9 }, { Kind: T.kind ?? "item" })) };
    },
    async RunDual(Request, Signal) {
      Calls.push({ Kind: "run", Request });
      await Wait(Signal);
      const Scripted = Script.Runs?.length ? Script.Runs[Math.min(RunAt++, Script.Runs.length - 1)] : null;
      if (Scripted) return typeof Scripted === "function" ? Scripted(Request) : Scripted;
      return MockFinished(Request);
    },
  };
  return Bridge;
}

/** Every arm's list finished as written (a close holds something, a press or push meets the item). */
export function MockFinished(Request: RunDualRequest): RunDualReply {
  const Arms: Partial<Record<ArmSide, DualArmReply>> = {};
  const Names: string[] = [];
  for (const Side of ArmSides) {
    const List = Request.arms[Side]?.waypoints ?? [];
    if (!List.length) continue;
    Arms[Side] = { ok: true, refused: null, stopped_at: null, stop_reason: null, warnings: [], elapsed_s: 6.2,
      results: List.map((W, Index) => ({ index: Index, reached: true, error_cm: "x" in W || "dx" in W ? 0.31 : null,
        jaws_empty: "action" in W && W.action === "close" ? false : null,
        ...("action" in W && (W.action === "press_down" || W.action === "push") ? { contact: true, pressed_cm: 1.8, holding: W.action === "push" ? W.hold !== false : W.hold === true } : {}) })) };
    List.forEach(W => { if ("sync" in W && !Names.includes(W.sync)) Names.push(W.sync); });
  }
  return { ok: true, arms: Arms, stopped_by: null, stop_reason: null, refused: null, sync: Names.map((Name, I) => ({ name: Name, at_s: { right: I + 1, left: I + 1.2 }, waited_s: { right: 0.2, left: 0 } })),
    lockstep: [], version: "mock", elapsed_s: 6.4 };
}
