// CLANCY QUICK's two bridge calls (lib/ClancyQuick.ts): POST /point_to_object measures the item Qwen pointed at, and
// POST /run_route runs the waypoints Qwen wrote, the bridge checking each move as any other. A mock of both (no bridge,
// no motion) runs the whole loop in tests and, with localStorage "SO101.ClancyQuickMock" = "1", in the app.

// u, v: pixels in the image Qwen saw (mirrored when the capture was; the bridge un-mirrors with "mirrored"). seq: the frame's
// depth_seq (X-Frame-Seq), so the bridge measures the exact frame Qwen saw. image_width/height: the image Qwen saw.
export type PointToObjectRequest = { u: number; v: number; arm?: "right" | "left"; seq?: number; mirrored?: boolean; image_width?: number; image_height?: number };
export type Cm3 = { x: number; y: number; z: number };
export type PointToObjectReply = {
  ok: boolean;
  reason?: string;
  center_cm?: Cm3 | null;
  top_z_cm?: number | null;
  // width: the footprint's shorter side, length: its longer side.
  size_cm?: { width: number; length: number; height: number } | null;
  yaw_deg?: number | null;
  snapped_px?: [number, number] | null;
  support_z_cm?: number | null;
  table_level_cm?: number | null;
  elapsed_ms?: number;
  outline?: [number, number][];
  in_basket?: boolean;
  // RouteRunner.ReachFacts (display frame): the arm's pan axis, the item's horizontal distance from it, and the steepest
  // wrist pitch that reaches the grasp (the item's mid height) and a lift 10 cm over its top. Absent on an older bridge.
  reach?: { pan_axis_cm?: Cm3; distance_cm?: number; grasp?: { z: number; steepest_pitch: number | null }; lift?: { z: number; steepest_pitch: number | null }; error?: string } | null;
};

/** One waypoint as Qwen wrote it; the app passes it on untouched. */
export type Waypoint =
  // wrist (2026-12-14, RouteRunner WRIST FLIP): "flipped" turns the wrist roll half a turn from the normal (Home's) roll,
  // the wrist camera then under the jaws; left out, the roll stays as the waypoint before left it (ready/home: normal).
  // pitch_auto (Test Record 6, 2026-12-16: the lift-away): the app's own lift after a release; when its pitch does not
  // reach the point, the bridge uses the nearest pitch that does (RouteRunner "pitch_auto").
  | { x: number; y: number; z: number; pitch: number; jaws?: number; look_after?: boolean; wrist?: "normal" | "flipped"; pitch_auto?: boolean }
  | { action: "close"; grip: "gentle" | "normal" }
  | { action: "open"; jaws: number }
  // CHECKPOINT (Aaran 2026-12-16): app only, never sent to the bridge: the route pauses there and Qwen continues or re-plans.
  | { action: "checkpoint" }
  | { pose: "basket" | "ready" | "home" | "show" };

// holding (Test Record 4, 2026-12-16): an item is already held as the route starts (the app's Held), so the bridge
// releases it in place, fully open, even though this route has no close of its own (RouteRunner "holding").
// released (stack run 2026-12-17 15:38:16: the lift-away's own route had no open, so ready kept the jaws open and Home
// closed them over the basket rim): the item was just released before this route, so its ready pose closes the jaws to
// Home's on the way (RouteRunner "released", PoseBlend).
// speed_percent (stack runs 2026-12-17 19:46-19:50 UTC): the route's speed at most (RouteRunner "speed_percent", a SpeedCap).
export type RunRouteRequest = { arm: "right" | "left"; waypoints: Waypoint[]; holding?: boolean; released?: boolean; speed_percent?: number };
export type RouteStepResult = { index: number; reached?: boolean; error_cm?: number | null; grip_load?: number | null; jaws_empty?: boolean | null; jaws_cm?: number | null; grip_load_percent?: number | null; wrist?: "normal" | "flipped" | "other" | null; joints_deg?: Record<string, number> | null };
export type RunRouteReply = {
  ok: boolean;
  refused?: { index: number; reason: string } | null;
  stopped_at?: number | null;
  stop_reason?: string | null;
  results?: RouteStepResult[];
  warnings?: string[];
  elapsed_s?: number;
  error?: string;
};

export type QuickBridge = {
  PointToObject(Request: PointToObjectRequest, Signal?: AbortSignal): Promise<PointToObjectReply>;
  RunRoute(Request: RunRouteRequest, Signal?: AbortSignal): Promise<RunRouteReply>;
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
    // A bridge without the endpoint (404 {"detail": "Not Found"}) or a server error is an error, not a refusal.
    if (Response.status === 404) throw new Error(`the bridge has no ${new URL(Url).pathname} (load the bridge update)`);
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

/** The live bridge (ApiUrl: http://host:8000). A route may take a while: the call returns when the arm has stopped. */
export function CreateQuickBridge(ApiUrl: string): QuickBridge {
  return {
    PointToObject: (Request, Signal) => PostJson<PointToObjectReply>(`${ApiUrl}/point_to_object`, Request, Signal, 20_000),
    RunRoute: (Request, Signal) => PostJson<RunRouteReply>(`${ApiUrl}/run_route`, { frame: "display", ...Request }, Signal, 180_000),  // /point_to_object answers in the display frame
  };
}

/**
 * A scripted mock: each call takes the next scripted reply (the last one repeats), defaulting to plausible answers.
 * Calls are logged in Calls for tests. Nothing moves.
 */
export function CreateMockQuickBridge(Script: { Points?: PointToObjectReply[]; Routes?: RunRouteReply[]; DelayMs?: number } = {}) {
  const Calls: { Kind: "point" | "route"; Request: unknown }[] = [];
  let PointAt = 0, RouteAt = 0;
  const Wait = (Signal?: AbortSignal) => new Promise<void>((Done, Fail) => {
    if (!Script.DelayMs) { Done(); return; }
    const Timer = setTimeout(Done, Script.DelayMs);
    Signal?.addEventListener("abort", () => { clearTimeout(Timer); Fail(new Error("stopped")); });
  });
  const Bridge: QuickBridge & { Calls: typeof Calls } = {
    Calls,
    async PointToObject(Request, Signal) {
      Calls.push({ Kind: "point", Request });
      await Wait(Signal);
      const Scripted = Script.Points?.length ? Script.Points[Math.min(PointAt++, Script.Points.length - 1)] : null;
      if (Scripted) return Scripted;
      const U = Request.u, V = Request.v;
      return { ok: true, reason: "raised", center_cm: { x: -8.42, y: 24.17, z: -0.9 }, top_z_cm: 0.5, size_cm: { width: 4.1, length: 6.3, height: 2.8 }, yaw_deg: 12.5,
        outline: [[U - 20, V - 15], [U + 20, V - 15], [U + 20, V + 15], [U - 20, V + 15]], in_basket: false };
    },
    async RunRoute(Request, Signal) {
      Calls.push({ Kind: "route", Request });
      await Wait(Signal);
      const Scripted = Script.Routes?.length ? Script.Routes[Math.min(RouteAt++, Script.Routes.length - 1)] : null;
      if (Scripted) return Scripted;
      return { ok: true, refused: null, stopped_at: null, stop_reason: null, warnings: [], elapsed_s: 6.2,
        results: Request.waypoints.map((Point, Index) => ({ index: Index, reached: true, error_cm: 0.31,
          grip_load: "action" in Point && Point.action === "close" ? 182 : null, jaws_empty: "action" in Point && Point.action === "close" ? false : null })) };
    },
  };
  return Bridge;
}
