import { AiFrameworkLabel, NormalizeAiFramework, SkillPolicyOf, type AiFramework, type SkillPolicyName } from "./AiFramework";

// WHICH AI IS IN USE (Aaran 2026-12-04: "make the UI actually tell you what AI is being used"). The AI panel's model name
// was the one the app picked at load (OllamaOptions.json "model", else the largest vision model), never what answered, and
// the framework, the pointing model, the /locate grounding model and the Ollama host were each in a different place or
// nowhere. This puts them in two short lines under the task box. Pure, so TestAiInUse.mjs checks it without a page.

export type AiInUseInput = {
  /** The model the app sends every call to (App.tsx aiModel): OllamaOptions.json "model" when installed, else the largest vision model. */
  Configured: string | null;
  /** The "model" field of the last /api/chat reply (Ollama names the model that answered); null before any reply. */
  Replied: string | null;
  Framework: AiFramework | string | null;
  /** Settings > Pointing model (SO101.SpatialModel); empty means the spatial stage uses the controller's model. */
  SpatialModel: string;
  /** The model the app sends to the bridge's /locate; the bridge grounds with it (null: the bridge's own default). */
  LocateModel: string | null;
  /** Ollama's host:port as the dev server proxies it (vite.config.ts OLLAMA_BASE_URL); null when the page cannot know it. */
  OllamaHost: string | null;
};

export const SkillPolicyNames: Record<SkillPolicyName, string> = { smolvla: "SmolVLA", pi05: "π0.5" };

/** The host:port of an Ollama base URL ("http://127.0.0.1:11435" -> "127.0.0.1:11435"); null for anything unreadable. */
export function OllamaHostOf(BaseUrl: unknown): string | null {
  if (typeof BaseUrl !== "string" || !BaseUrl.trim()) return null;
  try { return new URL(BaseUrl.trim()).host || null; } catch { return null; }
}

/** The two lines and a hover text. Line one: the controller model (what answered, or the configured one marked "(set)"
 *  before any reply), the framework, and the pointing model or skill policy when the framework has one. Line two: the
 *  /locate grounding model and the Ollama host. */
export function AiInUseLines(Input: AiInUseInput): { Lines: [string, string]; Tip: string } {
  const Configured = Input.Configured?.trim() || null, Replied = Input.Replied?.trim() || null;
  const Framework = NormalizeAiFramework(Input.Framework);
  // The reply's own name is the truth about what ran. A model picked since that reply (another one installed, Ollama
  // restarted) is what the next call gets, so it is shown beside it rather than hidden.
  const Controller = Replied
    ? Replied + (Configured && Configured !== Replied ? ` (next: ${Configured})` : "")
    : Configured ? `${Configured} (set)` : "none found";
  const Parts = [`Model: ${Controller}`, AiFrameworkLabel(Framework)];
  if (Framework === "spatial") Parts.push(`pointing: ${Input.SpatialModel.trim() || "same as controller"}`);
  const Policy = SkillPolicyOf(Framework);
  if (Policy) Parts.push(`skills: ${SkillPolicyNames[Policy]}`);
  const Locate = Input.LocateModel?.trim() || "bridge default";
  const Host = Input.OllamaHost?.trim() || "host unknown";
  const Lines: [string, string] = [Parts.join(" · "), `Locate: ${Locate} · Ollama ${Host}`];
  const Tip = (Replied ? "Model: the model named in the last reply." : "Model: the model the app will call; \"(set)\" until a reply names it.")
    + " Locate: the model the bridge's /locate grounds objects with. Ollama: the host the dev server sends model calls to.";
  return { Lines, Tip };
}
