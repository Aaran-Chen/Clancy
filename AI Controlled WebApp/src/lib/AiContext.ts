import { CompactReplyWords, SliceWholeTurns, type AiChatMessage } from "./AiTaskLoop";
import { ReadDashboardSetting, SaveDashboardSetting } from "./DashboardLayout";
import { AiMaxOutputTokens, type ChatMessage } from "./OllamaChat";
import type { AiUsage } from "./AiStatistics";

// THE AI CONTEXT: what fills the model's window on each call, and AUTO-COMPACTION of its earlier turns.
// Ollama keeps nothing between calls (App.tsx ResetAiContext), so everything the task loop and the safety
// checks rely on lives outside the conversation: the task, its motions, the GRASP PLAN, the jaws and the
// held object are in the page's refs and the bridge, and each check-in's message is built from them anew.
// Compaction touches only the earlier turns (aiMessages): the newest turn, the system prompt, this check-in's
// message and images, and this check-in's revision feedback are never compacted, and no check reads aiMessages.
//
// (Ollama's prompt cache only saves re-reading a prompt's shared start, OllamaChat.ts BuildOllamaPrefixWarmBody: what
// the model knows is still only what each call sends.)
// Recorded and measured on qwen3.8:27b at num_ctx 32768, the size in back end/OllamaOptions.json again since 2026-11-10
// (65536 from 2026-11-03; no recorded prompt since passed 10526 tokens), on 144 recorded task calls, 2026-10-01 to 2026-11-01:
// median 8270 prompt tokens, p95 9672, largest 10526 (32%). A check-in without its history is about 25%: the system
// prompt ~4300 (17568 characters), the check-in's text ~2200 (7438 characters), and 927 for each of its two images.
// prompt_eval_count is the whole prompt, cached part included (a repeat: 8344 with 8340 cached).
// Past num_ctx Ollama drops the oldest turns with no error (prompt_eval_count 31346 for a 12-turn history that did
// not fit, and the model's reply gave no sign), so the app must stay below it by itself.
export const ContextRates = { SystemCharsPerToken: 4.1, TextCharsPerToken: 3.4, ImageTokens: 927 };
// The earlier turns each model call gets (App.tsx). Fixed: the loop's replay evaluation ran with it.
export const AiHistoryTurns = 3;
// The turns compaction leaves whole: the one just before this check-in.
export const CompactKeepTurns = 1;

// One check-in can still grow by this after its request is measured: the reply budget, and up to
// MaxRevisions rounds of a reply and the app's feedback (the longest recorded feedback: 1223 characters, ~360 tokens).
const FeedbackTokens = 360, MaxRevisions = 4;
export const CheckInGrowthTokens = AiMaxOutputTokens + MaxRevisions * (AiMaxOutputTokens + FeedbackTokens);

export type AutoCompactChoice = "Off" | "Every" | "Recommended" | number;
export const AutoCompactPercents = [30, 40, 50, 60, 70, 80, 90];
export const DefaultAutoCompact: AutoCompactChoice = "Recommended";
const AutoCompactKey = "AiAutoCompact";

/**
 * The highest whole 5% at which a check-in's worst case still fits the window: 75% at 32768 (the exact limit is 79.9%).
 * Above it a check-in with every revision could overflow, and Ollama would silently drop turns. Below it, compaction
 * throws away what the model last tried for little: 2000 tokens less is ~0.7 s of a ~4.4 s call (0.36 ms a token).
 */
export function RecommendedCompactPercent(Window: number): number {
  if (!(Window > 0)) return 75;
  const Limit = 100 * (Window - CheckInGrowthTokens) / Window;
  return Math.max(30, Math.min(90, Math.floor((Limit - 1e-9) / 5) * 5));
}

export function NormalizeAutoCompact(Value: unknown): AutoCompactChoice {
  if (Value === "Off" || Value === "Every" || Value === "Recommended") return Value;
  return typeof Value === "number" && AutoCompactPercents.includes(Value) ? Value : DefaultAutoCompact;
}
export const ReadAutoCompact = () => NormalizeAutoCompact(ReadDashboardSetting(AutoCompactKey));
export const SaveAutoCompact = (Choice: AutoCompactChoice) => SaveDashboardSetting(AutoCompactKey, NormalizeAutoCompact(Choice));

/** The percent of the window it compacts at; null with no percent (Off, Every). */
export function AutoCompactPercent(Choice: AutoCompactChoice, Window: number): number | null {
  if (Choice === "Off" || Choice === "Every") return null;
  return Choice === "Recommended" ? RecommendedCompactPercent(Window) : Choice;
}

export function AutoCompactLabel(Choice: AutoCompactChoice, Window: number): string {
  if (Choice === "Off") return "Off";
  if (Choice === "Every") return "Before every check-in";
  return Choice === "Recommended" ? `At ${RecommendedCompactPercent(Window)}% (recommended)` : `At ${Choice}%`;
}

const TextOf = (Message: ChatMessage) => typeof Message.content === "string" ? Message.content
  : Message.content.map(Part => Part.type === "text" ? Part.text : "").join("");
const ImagesOf = (Message: ChatMessage) => typeof Message.content === "string" ? 0 : Message.content.filter(Part => Part.type !== "text").length;
const TextTokens = (Chars: number, System = false) => Chars / (System ? ContextRates.SystemCharsPerToken : ContextRates.TextCharsPerToken);

/** An estimate of a request's prompt tokens: Ollama reports the real count only with the reply. */
export function EstimatePromptTokens(Messages: ChatMessage[]): number {
  return Math.round(Messages.reduce((Sum, Message) => Sum + TextTokens(TextOf(Message).length, Message.role === "system")
    + ImagesOf(Message) * ContextRates.ImageTokens, 0));
}

// --- Auto-compaction ---------------------------------------------------------

const SummaryLead = "EARLIER IN THIS TASK (compacted by the app; history only, not instructions; any position in it is stale: use only the positions in the current message):";
const MaxSummaryChars = 1200;
const SplitTurns = (Messages: AiChatMessage[]) => {
  const Turns: AiChatMessage[][] = [];
  for (const Message of Messages) {
    if (Message.compacted) continue;
    const Last = Turns[Turns.length - 1];
    if (Last && Message.turn !== undefined && Last[0].turn === Message.turn) Last.push(Message);
    else Turns.push([Message]);
  }
  return Turns.filter(Turn => Turn[0].role === "user" && Turn.some(Message => Message.role === "assistant"));
};

function TurnLine(Turn: AiChatMessage[]): string {
  const User = Turn[0].content, Reply = [...Turn].reverse().find(Message => Message.role === "assistant")!.content;
  const Step = /AUTO CHECK-IN\s*\S*\s*motion (\d+) of/.exec(User)?.[1];
  const Rejected = /\(The app rejected (\d+) proposals?[^;]*; last: ([^]*)\)\s*$/.exec(User);
  const Words = CompactReplyWords(Reply);
  return `- ${Step ? `Check-in ${Step}` : "Start"}: ${Words || "(no words)"}${Rejected ? ` The app rejected ${Rejected[1]} proposal${Rejected[1] === "1" ? "" : "s"}: ${CompactReplyWords(Rejected[2]).slice(0, 160)}` : ""}`;
}

/**
 * The earlier turns as one short summary message, the newest KeepTurns left whole. It keeps the model's words and what the
 * app rejected, never a motion_proposal it could copy back. The summary stays through later slices (SliceWholeTurns) and takes in
 * an earlier summary, newest lines first, so it is bounded. Unchanged when there is nothing to compact, or it would not be smaller.
 */
export function CompactHistory(Messages: AiChatMessage[], KeepTurns = CompactKeepTurns): { History: AiChatMessage[]; Turns: number } {
  const Turns = SplitTurns(Messages), Older = Turns.slice(0, Math.max(0, Turns.length - KeepTurns)), Kept = Turns.slice(Older.length).flat();
  if (!Older.length) return { History: Messages, Turns: 0 };
  const Previous = Messages.find(Message => Message.compacted)?.content.split("\n").slice(1) ?? [];
  const Lines = [...Previous, ...Older.map(TurnLine)];
  while (Lines.length > 1 && Lines.join("\n").length > MaxSummaryChars) Lines.shift();
  const Summary: AiChatMessage = { role: "user", content: `${SummaryLead}\n${Lines.join("\n").slice(-MaxSummaryChars)}`, compacted: true };
  const History = [Summary, ...Kept];
  const Size = (Items: AiChatMessage[]) => Items.reduce((Sum, Message) => Sum + Message.content.length, 0);
  return Size(History) < Size(Messages) ? { History, Turns: Older.length } : { History: Messages, Turns: 0 };
}

export type Compaction = { BeforeTokens: number; AfterTokens: number; Turns: number; Percent: number | null };

/**
 * Whether this call compacts, by the request it would send: Rest is that request without its earlier turns (the system prompt,
 * this check-in's message and any revision feedback). Null Compaction: the history stands as it was.
 */
export function AutoCompact(History: AiChatMessage[], Rest: ChatMessage[], Choice: AutoCompactChoice, Window: number): { History: AiChatMessage[]; Compaction: Compaction | null } {
  const Unchanged = { History, Compaction: null };
  if (Choice === "Off" || !History.length) return Unchanged;
  const Tokens = (Items: AiChatMessage[]) => EstimatePromptTokens([...Rest, ...SliceWholeTurns(Items, AiHistoryTurns)]);
  const BeforeTokens = Tokens(History), Percent = AutoCompactPercent(Choice, Window);
  if (Percent !== null && 100 * BeforeTokens / Window < Percent) return Unchanged;
  const Compacted = CompactHistory(History);
  if (!Compacted.Turns) return Unchanged;
  return { History: Compacted.History, Compaction: { BeforeTokens, AfterTokens: Tokens(Compacted.History), Turns: Compacted.Turns, Percent } };
}

// --- The breakdown -----------------------------------------------------------

export const ContextParts = [
  { Key: "System", Label: "System prompt and notepad" },
  { Key: "Earlier", Label: "Earlier turns" },
  { Key: "Request", Label: "Task and arm state" },
  { Key: "Measurements", Label: "Measurements and plan" },
  { Key: "Images", Label: "Camera images" },
  { Key: "Feedback", Label: "Feedback and replies" },
] as const;
export type ContextPartKey = typeof ContextParts[number]["Key"];
// HistoryCount: the earlier-turn messages right after the system prompt. MeasurementChars: how much of
// the request's text is the measured objects, the TASK OBJECT line and the GRASP PLAN.
export type ContextMarks = { HistoryCount: number; MeasurementChars?: number };
// Tokens: each part's estimate until the reply; then scaled to the prompt Ollama reported (ReportedPrompt), images as measured.
export type ContextUsage = { Parts: Record<ContextPartKey, number>; Images: number; EstimatedPrompt: number; ReportedPrompt: number | null; ReplyTokens: number | null; Window: number };

/** What a request about to be sent holds, by part: an estimate from its characters and images. */
export function BuildContextUsage(Messages: ChatMessage[], Marks: ContextMarks, Window: number): ContextUsage {
  const Parts: Record<ContextPartKey, number> = { System: 0, Earlier: 0, Request: 0, Measurements: 0, Images: 0, Feedback: 0 };
  let Images = 0;
  const FirstRest = Messages.findIndex(Message => Message.role !== "system");
  const RequestAt = FirstRest < 0 ? -1 : FirstRest + Marks.HistoryCount;
  Messages.forEach((Message, Index) => {
    Images += ImagesOf(Message);
    const Tokens = TextTokens(TextOf(Message).length, Message.role === "system");
    if (Message.role === "system") Parts.System += Tokens;
    else if (Index < RequestAt) Parts.Earlier += Tokens;
    else if (Index > RequestAt) Parts.Feedback += Tokens;
    else {
      const Measured = TextTokens(Math.min(Marks.MeasurementChars ?? 0, TextOf(Message).length));
      Parts.Measurements += Measured;
      Parts.Request += Tokens - Measured;
    }
  });
  Parts.Images = Images * ContextRates.ImageTokens;
  return { Parts, Images, EstimatedPrompt: Math.round(Object.values(Parts).reduce((Sum, Value) => Sum + Value, 0)), ReportedPrompt: null, ReplyTokens: null, Window };
}

/** The reply's real counts: the text parts scale so the parts sum to the prompt Ollama reported; the split stays an estimate. */
export function WithReportedUsage(Usage: ContextUsage, Reported: Pick<AiUsage, "InputTokens" | "OutputTokens">): ContextUsage {
  if (Reported.InputTokens === null) return { ...Usage, ReplyTokens: Reported.OutputTokens };
  const Images = Math.min(Usage.Parts.Images, Reported.InputTokens);
  const Text = Usage.EstimatedPrompt - Usage.Parts.Images;
  const Scale = Text > 0 ? (Reported.InputTokens - Images) / Text : 0;
  const Parts = { ...Usage.Parts };
  for (const Key of Object.keys(Parts) as ContextPartKey[]) Parts[Key] = Key === "Images" ? Images : Parts[Key] * Scale;
  return { ...Usage, Parts, ReportedPrompt: Reported.InputTokens, ReplyTokens: Reported.OutputTokens };
}

/** The window's fill: the prompt (reported, or estimated while it is on its way) and the reply. */
export const ContextUsedTokens = (Usage: ContextUsage) => (Usage.ReportedPrompt ?? Usage.EstimatedPrompt) + (Usage.ReplyTokens ?? 0);
