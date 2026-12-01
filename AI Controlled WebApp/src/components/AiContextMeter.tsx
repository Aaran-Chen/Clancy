import { useId, type ToggleEvent } from "react";
import { AutoCompactLabel, AutoCompactPercent, ContextParts, ContextUsedTokens, type AutoCompactChoice, type Compaction, type ContextUsage } from "../lib/AiContext";
import "./AiContextMeter.css";

type AiContextMeterProps = { Usage: ContextUsage | null; Window: number; Choice: AutoCompactChoice; Compactions: number; LastCompaction: Compaction | null };
const Count = (Value: number) => Math.round(Value).toLocaleString();
const Short = (Value: number) => Value >= 1000 ? `${(Value / 1000).toFixed(1)}k` : String(Math.round(Value));
const Percent = (Value: number, Of: number) => `${Of > 0 ? Math.round(100 * Value / Of) : 0}%`;

// The small meter at the foot of the Clancy card (the panel's own foot is under the floating camera window): how full the model's window was on its last call, opening to what filled it.
// The total comes from Ollama once the reply is in; which part used how much is always an estimate (lib/AiContext.ts).
export default function AiContextMeter({ Usage, Window, Choice, Compactions, LastCompaction }: AiContextMeterProps) {
  const PanelId = useId();
  const Trigger = AutoCompactPercent(Choice, Window);
  const Used = Usage ? ContextUsedTokens(Usage) : 0;
  const Reported = Usage?.ReportedPrompt != null;
  const Over = Used > Window;
  // The breakdown opens under the meter, in the top layer.
  const PlacePanel = (Event: ToggleEvent<HTMLDivElement>) => {
    if (Event.newState !== "open") return;
    const Panel = Event.currentTarget, Button = Panel.parentElement?.querySelector("button")?.getBoundingClientRect();
    if (Button) Object.assign(Panel.style, { left: `${Button.left}px`, top: `${Button.bottom + 6}px` });
  };
  const Rows = Usage ? ContextParts.map(Part => ({ ...Part, Tokens: Usage.Parts[Part.Key] })).filter(Row => Row.Tokens >= 0.5) : [];
  return (
    <div className="ai-context-usage" data-over={Over}>
      <button type="button" className="ai-context-usage-button" popoverTarget={PanelId}
        aria-label={Usage ? `Context used: ${Percent(Used, Window)}. Show the breakdown` : "Context used: no request yet. Show the breakdown"} data-tip="Shows what fills the AI's context window, part by part, and when earlier turns are summarized to make room.">
        <span className="ai-context-usage-label">Context</span>
        <span className="ai-context-bar" aria-hidden="true">
          {Rows.map(Row => <i key={Row.Key} data-part={Row.Key} style={{ width: `${Math.min(100, 100 * Row.Tokens / Window)}%` }} />)}
          {Trigger !== null ? <b style={{ left: `${Trigger}%` }} /> : null}
        </span>
        <span className="ai-context-usage-value">{Usage ? `${Reported ? "" : "~"}${Percent(Used, Window)} · ${Short(Used)} / ${Short(Window)}` : `-- / ${Short(Window)}`}</span>
      </button>
      <div className="ai-context-usage-panel" id={PanelId} popover="auto" onToggle={PlacePanel} role="dialog" aria-label="AI context breakdown">
        <header>{Usage ? `${Count(Used)} of ${Count(Window)} tokens (${Percent(Used, Window)})` : `No request yet: the window is ${Count(Window)} tokens`}</header>
        {Usage ? (
          <table>
            <tbody>
              {Rows.map(Row => (
                <tr key={Row.Key} data-row={Row.Key}>
                  <th scope="row"><i data-part={Row.Key} aria-hidden="true" />{Row.Label}{Row.Key === "Images" ? ` (${Usage.Images})` : ""}</th>
                  <td>~{Count(Row.Tokens)}</td>
                </tr>
              ))}
              {Usage.ReplyTokens != null ? <tr data-row="Reply"><th scope="row"><i aria-hidden="true" />Last reply</th><td>{Count(Usage.ReplyTokens)}</td></tr> : null}
            </tbody>
          </table>
        ) : null}
        <p>{Usage ? (Reported ? "The total is what Ollama reported for the last call; ~ marks the split, an estimate from text length and a measured image size."
          : Usage.ReplyTokens != null ? "This reply reported no prompt count: the prompt is an estimate." : "An estimate: Ollama reports the real count with the reply.") : "Fills in with the first request to the AI."}</p>
        {Over ? <p className="ai-context-usage-warning">Over the window: Ollama drops the oldest turns without saying so.</p> : null}
        <p data-row="auto-compact">Auto-compact: {AutoCompactLabel(Choice, Window)} (Settings). {Compactions
          ? `This task: ${Compactions} time${Compactions === 1 ? "" : "s"}${LastCompaction ? `, last ~${Count(LastCompaction.BeforeTokens)} to ~${Count(LastCompaction.AfterTokens)} tokens` : ""}.`
          : "Not run yet this task."} The task, motions, grasp plan and held object are rebuilt each check-in, so compacting never loses them.</p>
      </div>
    </div>
  );
}
