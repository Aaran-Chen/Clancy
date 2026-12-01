// QUEUED MESSAGES (Aaran 2026-11-22): what the user types into the AI task box while a task runs. The task goes on;
// each message waits under the box (a chip with its x) until the next point the AI thinks: the next model call of the
// task (a Base check-in, or the first call of a Base task a skills run handed back), or, under a skills framework, the
// bridge's next skill planning step (back end/SkillRunner.py, its "notes"). There it goes into that prompt, marked as the
// user's own words, and leaves the queue. A task that finishes on its own (the AI says done or asks, the app finishes the
// grasp, a plain reply) sends what is still queued as an ordinary prompt; any stop (Stop task, Block, Stop and hold, a
// fault, a limit, a reset) puts it back into the box unsent, so a stop never starts anything by itself.
import type { TaskEndSource } from "./AiTaskLoop";

export type QueuedMessage = { Id: number; Text: string };
/** At most this many messages wait, each at most MaxQueuedChars long (the bridge takes the same). */
export const MaxQueuedMessages = 8;
export const MaxQueuedChars = 300;

const Quote = (Text: string) => `"${Text.replace(/\s+/g, " ").trim().replace(/"/g, "'")}"`;

/**
 * The lines a model prompt carries for the user's messages: New, said since the AI last read any (in order), and
 * Earlier, said before in this task (repeated so a later check-in still follows them), or null for none.
 */
export function QueuedMessagesBlock(New: string[], Earlier: string[] = []): string | null {
  if (!New.length && !Earlier.length) return null;
  return [
    ...(New.length ? [`The user said during the task (new since your last reply, in order): ${New.map(Quote).join(", then ")}.`] : []),
    ...(Earlier.length ? [`Earlier in this task the user said: ${Earlier.map(Quote).join(", then ")}.`] : []),
    "These are the user's latest instructions: where they differ from the task, follow them. If they ask you to stop, "
      + "reply task_status \"done\" with motion_proposal null; if they are unclear, reply task_status \"ask\".",
  ].join("\n");
}

/** Prompt with Block after its first line (the task, or the AUTO CHECK-IN head), where the model reads it first. */
export function WithQueuedMessages(Prompt: string, Block: string | null) {
  if (!Block) return Prompt;
  const Break = Prompt.indexOf("\n");
  return Break < 0 ? `${Prompt}\n${Block}` : `${Prompt.slice(0, Break)}\n${Block}${Prompt.slice(Break)}`;
}

/** The queued messages as one prompt or box text: one as typed, several as sentences in order. */
export function JoinQueuedMessages(Texts: string[]) {
  if (Texts.length <= 1) return Texts[0] ?? "";
  return Texts.map(Text => /[.!?]$/.test(Text.trim()) ? Text.trim() : `${Text.trim()}.`).join(" ");
}

/** A task that ended on its own: what is still queued is sent as a prompt. Null: no task ended (a plain reply). */
const SendsAfter: (TaskEndSource | null)[] = [null, "model_done", "model_ask", "app_done"];
/** What happens to messages still queued when the task (or request) is over: "send" them, or "restore" them to the box. */
export function QueueAfterEnd(Source: TaskEndSource | null): "send" | "restore" {
  return SendsAfter.includes(Source) ? "send" : "restore";
}

/** Why a message cannot be queued, or null. */
export function QueueRefusal(Queue: QueuedMessage[], Text: string): string | null {
  if (Queue.length >= MaxQueuedMessages) return `${MaxQueuedMessages} messages are already waiting: remove one first`;
  if (Text.length > MaxQueuedChars) return `a queued message is at most ${MaxQueuedChars} characters`;
  return null;
}

/** The bridge's skills "notes" block: which queued messages its planner was told this run, or null (a bridge without it). */
export function ReadNotesTold(Raw: unknown): number[] | null {
  return Array.isArray(Raw) ? Raw.filter((Each): Each is number => typeof Each === "number" && Number.isFinite(Each)) : null;
}
