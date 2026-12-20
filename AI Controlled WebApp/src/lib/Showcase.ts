import { ReadAiReasoning, SubscribeAiReasoning, type AiReasoningEntry } from "./AiReasoning";
import type { ArmAngles, Point3, ServoName, ServoState, TargetPose } from "./robotModel";
import type { CadAlignment } from "./CadKinematics";
import type { ObjectBox } from "../components/ArmCanvas";

// The demo booth's read-only display windows (components/ShowcaseDisplay.tsx, ?display=reasoning|camera|cad).
// Aaran's control tab is the host: it posts the AI's reasoning, Clancy Quick's narration, the session events and
// the CAD pose on a BroadcastChannel; a display tab (same browser profile) only listens. A display tab never sends
// anything to the bridge. The CAD pose is posted only while a display tab says it is open (a heartbeat), so the
// control tab pays nothing without one.
export const ShowcaseChannelName = "clancy-showcase";
export type ShowcaseKind = "reasoning" | "camera" | "cad";

export type ShowcaseSay = { Id: number; Time: number; Text: string };
export type ShowcaseEvent = { Id: number; Time: number; Type: string; Details: Record<string, unknown> };
export type ShowcaseCad = {
  Time: number; Mode: "Manual" | "Ai"; CameraMirrored: boolean;
  Angles: ArmAngles; Joints: Point3[]; Servos: Record<ServoName, ServoState>;
  ProposalTarget: TargetPose | null; TargetEstimate: Point3 | null; ObjectBox: ObjectBox | null;
  Alignment: CadAlignment | null; HomeRaw: Record<ServoName, number> | null; WorkspaceOffset: Point3 | null;
};
export type ShowcaseMessage =
  | { Kind: "hello" }
  | { Kind: "reasoning"; Entries: AiReasoningEntry[] }
  | { Kind: "say"; Say: ShowcaseSay }
  | { Kind: "event"; Event: ShowcaseEvent }
  | { Kind: "cad"; Cad: ShowcaseCad }
  | { Kind: "snapshot"; Entries: AiReasoningEntry[]; Says: ShowcaseSay[]; Events: ShowcaseEvent[]; Cad: ShowcaseCad | null };

/** The display view this page was opened as (?display=...), or null for the normal app. */
export function ShowcaseDisplayKind(): ShowcaseKind | null {
  if (typeof window === "undefined") return null;
  const Value = new URLSearchParams(window.location.search).get("display");
  return Value === "reasoning" || Value === "camera" || Value === "cad" ? Value : null;
}

const MaxSays = 80, MaxEvents = 80, MaxString = 1500;
let Channel: BroadcastChannel | null = null;
let Says: ShowcaseSay[] = [];
let Events: ShowcaseEvent[] = [];
let LastCad: ShowcaseCad | null = null;
let NextId = 1;
let DisplaySeenAt = 0;
let CadTimer: number | null = null;
let PendingCad: ShowcaseCad | null = null;
let LastCadPostAt = 0;
let LatestCadBuild: (() => ShowcaseCad) | null = null;

function Post(Message: ShowcaseMessage) {
  if (!Channel) return;
  try { Channel.postMessage(Message); } catch { /* A value that cannot be cloned: the display misses one line. */ }
}

/** A JSON-safe copy with long strings (camera frames, raw replies) cut short. */
function Trim(Value: unknown): Record<string, unknown> {
  try {
    return JSON.parse(JSON.stringify(Value ?? {}, (_Key, Item) =>
      typeof Item === "string" && Item.length > MaxString ? `${Item.slice(0, MaxString)}...` : Item)) as Record<string, unknown>;
  } catch { return {}; }
}

/** Called once by the control tab (main.tsx, never in a display tab). */
export function InstallShowcaseHost() {
  if (Channel || typeof BroadcastChannel === "undefined" || ShowcaseDisplayKind()) return;
  Channel = new BroadcastChannel(ShowcaseChannelName);
  Channel.onmessage = (Event: MessageEvent<ShowcaseMessage>) => {
    if (Event.data?.Kind !== "hello") return;
    const First = Date.now() - DisplaySeenAt > 5000;
    DisplaySeenAt = Date.now();
    // Every hello also re-posts the pose, so a still arm keeps the display on this tab's pose (it times out after 3 s).
    if (LatestCadBuild) { try { LastCad = LatestCadBuild(); } catch { /* Keep the last one. */ } }
    if (First) Post({ Kind: "snapshot", Entries: ReadAiReasoning(), Says, Events, Cad: LastCad });
    else if (LastCad) Post({ Kind: "cad", Cad: LastCad });
  };
  SubscribeAiReasoning(() => Post({ Kind: "reasoning", Entries: ReadAiReasoning() }));
}

/** A display tab asked within the last 5 s (its heartbeat is every 2 s). */
function DisplayOpen() { return Date.now() - DisplaySeenAt < 5000; }

/** One line of an AI framework's running narration (Clancy Quick's Say). */
export function ShowcaseSayLine(Text: string) {
  if (!Channel || !Text.trim()) return;
  const Say = { Id: NextId++, Time: Date.now(), Text: Text.trim().slice(0, MaxString) };
  Says = [...Says, Say].slice(-MaxSays);
  Post({ Kind: "say", Say });
}

/** A session-record event (App recordSessionEvent): the task, Qwen's look/measure/route replies, outcomes. */
export function ShowcaseSessionEvent(Type: string, Details: Record<string, unknown>) {
  if (!Channel) return;
  if (Type === "step_timing" || Type === "capture") return;
  const Event = { Id: NextId++, Time: Date.now(), Type, Details: Trim(Details) };
  Events = [...Events, Event].slice(-MaxEvents);
  Post({ Kind: "event", Event });
}

/** The arm's pose as the control tab draws it; posted at most ~15 times a second, only while a display is open. */
export function ShowcaseCadPose(Build: () => ShowcaseCad) {
  if (!Channel) return;
  LatestCadBuild = Build;
  if (!DisplayOpen()) return;
  PendingCad = Build();
  if (CadTimer !== null) return;
  const Wait = Math.max(0, 66 - (Date.now() - LastCadPostAt));
  CadTimer = window.setTimeout(() => {
    CadTimer = null; LastCadPostAt = Date.now();
    if (!PendingCad) return;
    LastCad = PendingCad; PendingCad = null;
    Post({ Kind: "cad", Cad: LastCad });
  }, Wait);
}
