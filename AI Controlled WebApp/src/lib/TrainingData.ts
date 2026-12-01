// TRAINING DATA (back end/DatasetRecorder.py, Aaran 2026-11-17: "start logging everything as training data"). The bridge
// records every AI task, manual jog and hand-guided motion as an episode (camera, depth, both arms, every event), and
// labels each one's outcome by itself from the detection that already runs (back end/EpisodeOutcome.py). Nothing here
// asks Aaran for anything: the thumbs in Settings are an optional extra the label never reads.
//
// This page's share: the task's start, alive and end (the same signals as the session video, lib/SessionVideo.ts, with
// the AI framework that runs it), every event the session record gets (App.tsx recordSessionEvent), and Settings' view
// of it (on or off, how much is on disk). All fire and forget: recording never delays or breaks a task. Automated test
// browsers stay out, as they do of the session record.

import type { TaskVideoDetails, TaskVideoState } from "./SessionVideo";

export type DatasetEpisodeSummary = { id: string; kind: string; task: string | null; framework: string | null;
  duration_s?: number | null; outcome: string; outcome_why?: string; strength?: string | null; bytes?: number;
  feedback?: { rating: "up" | "down" | null; note: string; at: string } | null };
export type DatasetStatus = { ok: boolean; enabled: boolean; episodes: number; bytes: number; size_gb: number;
  size_counted?: boolean; recording: { id: string; kind: string; task: string | null; framework: string | null; since_s: number; frames: number } | null;
  last_episode: DatasetEpisodeSummary | null; drops: { frames: number; events: number }; writer_error: string | null;
  paused: string | null; running: boolean; disk?: { low: boolean; warning: string | null; free_gb?: number } };

const Automated = () => typeof navigator !== "undefined" && Boolean(navigator.webdriver);

function Post(Url: string, Body: unknown): void {
  if (Automated()) return;
  try {
    void fetch(Url, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(Body), keepalive: true })
      .catch(() => {});
  } catch {
    // Recording is best effort.
  }
}

// keepalive bodies are capped at 64 kB per page: a larger event (a long reply, many measured objects) goes without it.
const KeepaliveLimit = 60_000;

/** One session-record event for the episode the bridge is recording ({"type", ...details}, as recordSessionEvent has it). */
export function ForwardDatasetEvent(ApiUrl: string, Record: Record<string, unknown>): void {
  if (Automated()) return;
  try {
    const Body = JSON.stringify(Record);
    void fetch(`${ApiUrl}/dataset/event`, { method: "POST", headers: { "Content-Type": "application/json" }, body: Body,
      keepalive: Body.length < KeepaliveLimit }).catch(() => {});
  } catch {
    // Recording is best effort.
  }
}

export type DatasetTaskBody = { state: TaskVideoState; task_id: string; task?: string; reason?: string; framework: string };

export function DatasetTaskBody(State: TaskVideoState, Key: string, Details: TaskVideoDetails, Framework: string): DatasetTaskBody {
  return { state: State, task_id: Key, framework: Framework, ...(Details.Task ? { task: Details.Task.slice(0, 500) } : {}),
    ...(Details.Reason ? { reason: Details.Reason.slice(0, 300) } : {}) };
}

/** A TaskVideoSignals sender for the bridge's recorder: the same start, alive and end, with the task's AI framework. */
export function DatasetTaskSender(ApiUrl: string, Framework: () => string) {
  return (State: TaskVideoState, Key: string, Details: TaskVideoDetails = {}) =>
    Post(`${ApiUrl}/dataset/task`, DatasetTaskBody(State, Key, Details, Framework()));
}

export async function FetchDatasetStatus(ApiUrl: string, Signal?: AbortSignal): Promise<DatasetStatus | null> {
  try {
    const Response = await fetch(`${ApiUrl}/dataset/status`, { signal: Signal, cache: "no-store" });
    if (!Response.ok) return null;
    const Data = await Response.json() as DatasetStatus;
    return Data && typeof Data === "object" && typeof Data.enabled === "boolean" ? Data : null;
  } catch {
    return null;
  }
}

export async function SetDatasetEnabled(ApiUrl: string, Enabled: boolean): Promise<boolean | null> {
  try {
    const Response = await fetch(`${ApiUrl}/dataset/settings`, { method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ enabled: Enabled }) });
    const Data = await Response.json() as { ok?: boolean; enabled?: boolean };
    return typeof Data.enabled === "boolean" ? Data.enabled : null;
  } catch {
    return null;
  }
}

export async function SendDatasetFeedback(ApiUrl: string, Rating: "up" | "down" | null, Note: string, EpisodeId?: string): Promise<boolean> {
  try {
    const Response = await fetch(`${ApiUrl}/dataset/feedback`, { method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ rating: Rating, note: Note, ...(EpisodeId ? { episode_id: EpisodeId } : {}) }) });
    return Boolean((await Response.json() as { ok?: boolean }).ok);
  } catch {
    return false;
  }
}

export function FormatBytes(Bytes: number): string {
  if (!Number.isFinite(Bytes) || Bytes < 0) return "?";
  if (Bytes >= 1e9) return `${(Bytes / 1e9).toFixed(Bytes >= 1e11 ? 0 : 1)} GB`;
  if (Bytes >= 1e6) return `${(Bytes / 1e6).toFixed(0)} MB`;
  return `${Math.round(Bytes / 1e3)} kB`;
}

const OutcomeWords: Record<string, string> = { success: "succeeded", failure: "failed", interrupted: "interrupted",
  unknown: "not judged", demo: "demo (no task)" };
export function OutcomeText(Episode: DatasetEpisodeSummary): string {
  const Word = OutcomeWords[Episode.outcome] ?? Episode.outcome;
  return Episode.strength === "weak" && Episode.outcome === "success" ? `${Word} (by the AI's word)` : Word;
}
