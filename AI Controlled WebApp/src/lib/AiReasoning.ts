import { useSyncExternalStore } from "react";

// The AI's stated reasoning, step by step, for the AI card (components/AiReasoningLog.tsx).
// Every framework already sends its reasoning into the app's log stream: a log line
// "<Framework> reasoning: ..." (pushLog) and the session record's "reasoning" event
// (recordSessionEvent). Both taps feed this store, so any framework that uses either
// shows up here with no change of its own. Kept in memory only, newest last.
export type AiReasoningEntry = { Id: number; Time: number; Source: string; Text: string; Task: string | null; Step: number | null };

const MaxEntries = 300;
let Entries: AiReasoningEntry[] = [];
const Listeners = new Set<() => void>();
let NextId = 1;

function Emit() { for (const Listener of Listeners) Listener(); }

/** Adds one reasoning step. The same text arriving twice in a row (both taps of one step) is kept once. */
export function PushAiReasoning(Text: string, Options: { Source?: string; Task?: string | null; Step?: number | null } = {}) {
  const Clean = Text.trim();
  if (!Clean) return;
  const Last = Entries[Entries.length - 1];
  if (Last && Last.Text === Clean && Date.now() - Last.Time < 5000) {
    // Fill in what the second tap knows (the session event carries the task and step).
    if ((Options.Task !== undefined && Last.Task === null) || (Options.Step !== undefined && Last.Step === null)
      || (Options.Source && Last.Source === "AI")) {
      Entries = [...Entries.slice(0, -1), { ...Last, Task: Last.Task ?? Options.Task ?? null, Step: Last.Step ?? Options.Step ?? null,
        Source: Last.Source === "AI" && Options.Source ? Options.Source : Last.Source }];
      Emit();
    }
    return;
  }
  Entries = [...Entries, { Id: NextId++, Time: Date.now(), Source: Options.Source || "AI", Text: Clean, Task: Options.Task ?? null, Step: Options.Step ?? null }]
    .slice(-MaxEntries);
  Emit();
}

/** A log line "<Source> reasoning: <text>" (any framework's), or null. */
export function ReasoningFromLogLine(Line: string): { Source: string; Text: string } | null {
  const Match = Line.match(/^\s*([^:\n]{0,60}?)\s*reasoning\s*:\s*([\s\S]+)$/i);
  if (!Match || !Match[2].trim()) return null;
  return { Source: Match[1].trim() || "AI", Text: Match[2].trim() };
}

export function ClearAiReasoning() {
  if (!Entries.length) return;
  Entries = [];
  Emit();
}

export function ReadAiReasoning(): AiReasoningEntry[] { return Entries; }

function Subscribe(Listener: () => void) {
  Listeners.add(Listener);
  return () => { Listeners.delete(Listener); };
}

/** Every change to the list (the demo display's channel, lib/Showcase.ts). */
export const SubscribeAiReasoning = Subscribe;

export function UseAiReasoning(): AiReasoningEntry[] {
  return useSyncExternalStore(Subscribe, ReadAiReasoning, ReadAiReasoning);
}

// For tests and other frameworks that want to push directly.
if (typeof window !== "undefined") (window as unknown as { __SO101Reasoning?: unknown }).__SO101Reasoning = { Push: PushAiReasoning, Read: ReadAiReasoning, Clear: ClearAiReasoning };
