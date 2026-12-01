import { useEffect, useRef, useState, type CSSProperties } from "react";
import { Check, ChevronDown } from "lucide-react";
import { AiFrameworks, AiFrameworkLabel, IsSkillsFramework, SetAiFramework, SkillPolicyOf, type AiFramework } from "../lib/AiFramework";
import { UseAiFramework, UseSpatialModel } from "../lib/UseAiFramework";
import { NoPi05OnBridge, PolicyServerNeed, SkillsFor, SkillsLine, type SkillsState } from "../lib/Skills";
import "./AiFrameworkPicker.css";

// The AI tab's framework picker, under the task box the way a chatbot's model picker sits by its message box. It is
// Settings > AI framework's own choice (lib/UseAiFramework.ts: one stored value, so the two always agree), and like
// Settings it switches at any time, applying from the next task sent. It never arms anything: the two skills frameworks
// (Clancy + SmolVLA, Clancy + π0.5) still run dry until the sign-off typed in Settings, each its own, and it shows here,
// briefly, what Settings shows of each (not on this bridge, not ready, not trained, dry run, signed off).

/** A skills framework's gate in a word or two, as Settings says it at length ("signed off": skill runs move the arm),
 * from the state as that framework's policy sees it (lib/Skills.ts SkillsFor). */
export function SkillsGateTag(Skills: SkillsState | null): { Text: string; Level: "warn" | "info" | "ok" } {
  if (!Skills || Skills.Needs.includes(NoPi05OnBridge)) return { Text: "not on this bridge", Level: "warn" };
  if (PolicyServerNeed(Skills)) return { Text: "policy not ready", Level: "warn" };
  if (Skills.Needs.length) return { Text: "not ready", Level: "warn" };
  if (Skills.Trained === false) return { Text: "not trained: dry run", Level: "info" };
  if (!Skills.SignedOff) return { Text: "dry run", Level: "info" };
  return { Text: "signed off", Level: "ok" };
}

export default function AiFrameworkPicker({ Skills = null, OnOpenSettings }: { Skills?: SkillsState | null; OnOpenSettings?: () => void }) {
  const Framework = UseAiFramework();
  const SpatialModel = UseSpatialModel();
  // Where the menu opens: fixed to the pill (the dashboard's sections clip what overflows them), below it, or above
  // when there is no room below.
  const [Place, SetPlace] = useState<CSSProperties | null>(null);
  const Open = Place != null;
  const Root = useRef<HTMLDivElement>(null);
  const Pill = useRef<HTMLButtonElement>(null);
  const Toggle = () => {
    if (Open || !Pill.current) { SetPlace(null); return; }
    const Box = Pill.current.getBoundingClientRect();
    const Width = Math.min(320, window.innerWidth - 16), Left = Math.max(8, Math.min(Box.left, window.innerWidth - Width - 8));
    // Four choices, two of them with a status line that wraps: about 360 px tall.
    SetPlace(Box.bottom + 360 > window.innerHeight && Box.top > Math.min(360, window.innerHeight - Box.bottom)
      ? { left: Left, width: Width, bottom: window.innerHeight - Box.top + 4 } : { left: Left, width: Width, top: Box.bottom + 4 });
  };
  useEffect(() => {
    if (!Open) return;
    const Close = () => SetPlace(null);
    const Outside = (Event: PointerEvent) => { if (!Root.current?.contains(Event.target as Node)) Close(); };
    const Escape = (Event: KeyboardEvent) => { if (Event.key === "Escape") { Close(); Pill.current?.focus(); } };
    document.addEventListener("pointerdown", Outside);
    document.addEventListener("keydown", Escape);
    window.addEventListener("resize", Close);
    window.addEventListener("scroll", Close, true);
    return () => { document.removeEventListener("pointerdown", Outside); document.removeEventListener("keydown", Escape); window.removeEventListener("resize", Close); window.removeEventListener("scroll", Close, true); };
  }, [Open]);
  // Each skills framework's own view of the bridge's state: its policy's server, training state and sign-off.
  const Seen = (Value: AiFramework): SkillsState | null => {
    const Policy = SkillPolicyOf(Value);
    return Skills && Policy ? SkillsFor(Skills, Policy) : null;
  };
  const GateOf = (Value: AiFramework) => SkillsGateTag(Seen(Value));
  const Gate = GateOf(Framework);
  const Secondary = (Value: AiFramework): string => {
    if (Value === "spatial") return `Pointing model: ${SpatialModel || "the task's model"}`;
    if (IsSkillsFramework(Value)) { const Own = Seen(Value); return !Own ? "This bridge does not run skills: tasks run on Base." : SkillsLine(Own); }
    return "The task loop as it always was.";
  };
  const Choose = (Value: AiFramework) => { SetAiFramework(Value); SetPlace(null); };
  return (
    <div className="ai-framework-picker" ref={Root} data-framework={Framework}>
      <button type="button" ref={Pill} className="ai-framework-pill" aria-haspopup="menu" aria-expanded={Open} aria-label={`AI framework: ${AiFrameworkLabel(Framework)}`}
        data-tip="The AI framework the next task runs on, the same choice as Settings > AI framework. Every bridge safety check runs either way."
        onClick={Toggle}>
        <span className="ai-framework-name">{AiFrameworkLabel(Framework)}</span>
        {Framework === "spatial" && SpatialModel && <span className="ai-framework-sub">{SpatialModel}</span>}
        {IsSkillsFramework(Framework) && <span className={`ai-framework-tag ${Gate.Level}`} data-skills-gate title={`${AiFrameworkLabel(Framework)}: ${Gate.Text}`}>{Gate.Text}</span>}
        <ChevronDown size={13} aria-hidden />
      </button>
      {Open && <div className="ai-framework-menu" role="menu" aria-label="AI framework" style={Place}>
        {AiFrameworks.map(Item => (
          <button type="button" key={Item.Value} role="menuitemradio" aria-checked={Framework === Item.Value}
            className="ai-framework-option" onClick={() => Choose(Item.Value)}>
            <span className="ai-framework-check">{Framework === Item.Value ? <Check size={13} /> : null}</span>
            <span className="ai-framework-copy">
              <b>{Item.Label}{IsSkillsFramework(Item.Value) && <span className={`ai-framework-tag ${GateOf(Item.Value).Level}`}>{GateOf(Item.Value).Text}</span>}</b>
              <small>{Secondary(Item.Value)}</small>
            </span>
          </button>
        ))}
        <p className="ai-framework-foot">Applies from the next task you send.{" "}
          {OnOpenSettings ? <button type="button" className="ai-framework-link" onClick={() => { SetPlace(null); OnOpenSettings(); }}>
            Pointing model and skill sign-off: Settings</button> : "Pointing model and skill sign-off: Settings."}</p>
      </div>}
    </div>
  );
}
