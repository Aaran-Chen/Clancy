import { useEffect, useState } from "react";
import { AiFrameworkLabel, AiFrameworks, GetSpatialModel, IsSkillsFramework, NormalizeAiFramework, SetAiFramework, SetSkillStandoffCm, SetSpatialModel, SetSplitReach,
  SkillPolicyOf, SkillStandoffRange, type AiFramework } from "../lib/AiFramework";
import { UseAiFramework, UseSkillStandoffCm, UseSplitReach } from "../lib/UseAiFramework";
import { NoSplitReachOnBridge, PolicyServerNeed, SignOffMatches, SkillPolicyLabels, SkillSignOffPhrase, SkillsFor, SkillsLine, type SkillsState } from "../lib/Skills";
import { FetchDatasetStatus, FormatBytes, OutcomeText, SendDatasetFeedback, SetDatasetEnabled, type DatasetStatus } from "../lib/TrainingData";

// Settings' AI framework choice (lib/AiFramework.ts) and the training-data recorder (lib/TrainingData.ts,
// back end/DatasetRecorder.py): on or off, what is on disk, the episode being recorded and how the last one ended,
// as the bridge labelled it by itself. The thumbs are optional: nothing asks for them and the label never reads them.
const PollMs = 5000;

// The skills frameworks (Clancy + SmolVLA, Clancy + π0.5; lib/Skills.ts): the bridge's skill state (null: a bridge that
// does not run skills) as the chosen one's policy sees it, and that policy's sign-off. The sign-off is Aaran's typed
// phrase, taken by the bridge from this PC only, for that policy alone (SmolVLA's never covers π0.5); without it every
// skill run is dry, and a checkpoint that is not trained yet (the π0.5 base) cannot be signed off at all.
export function AiFrameworkSettings({ Skills = null, OnSkillCommand }: { Skills?: SkillsState | null;
  OnSkillCommand?: (Message: Record<string, unknown>) => boolean }) {
  const Framework = UseAiFramework();
  // Split reach (lib/AiFramework.ts): one choice for both skills frameworks, kept in this browser and sent with each start.
  const SplitReach = UseSplitReach(), StandoffCm = UseSkillStandoffCm();
  const [Model, SetModel] = useState(GetSpatialModel);
  const [Phrase, SetPhrase] = useState("");
  const Choose = (Value: AiFramework) => SetAiFramework(Value);
  const Policy = SkillPolicyOf(Framework);
  const Own = Skills && Policy ? SkillsFor(Skills, Policy) : null;
  const PolicyNeed = Own ? PolicyServerNeed(Own) : null;
  const CanSignOff = Boolean(Own && OnSkillCommand) && SignOffMatches(Phrase);
  // A phrase typed for one policy is never left in the box for the other.
  useEffect(() => SetPhrase(""), [Policy]);
  return (
    <fieldset className="settings-ai-framework"><legend>AI framework</legend>
      <label className="settings-select"><span>Framework</span>
        <select aria-label="AI framework" value={Framework} onChange={Event => Choose(Event.currentTarget.value as AiFramework)}>
          {AiFrameworks.map(Item => <option key={Item.Value} value={Item.Value}>{Item.Label}</option>)}
        </select>
      </label>
      <p className="settings-note">{AiFrameworks.find(Item => Item.Value === Framework)?.Detail} Every bridge safety check runs either way.
        The task log and each training-data episode say which one ran. Applies from the next task you send.</p>
      {Framework === "spatial" && <label className="settings-select"><span>Pointing model</span>
        <input type="text" aria-label="Pointing model" placeholder="the task's model" value={Model} spellCheck={false}
          onChange={Event => SetModel(Event.currentTarget.value)} onBlur={() => SetSpatialModel(Model)} />
      </label>}
      {IsSkillsFramework(Framework) && Policy && <div className="settings-skills" role="group" aria-label={AiFrameworkLabel(Framework)} data-skills-policy-name={Policy}>
        {!Own ? <p className="settings-note" role="status">This bridge does not run skills: load the bridge update. Tasks run on Base until then.</p> : <>
          <p className="settings-note" role="status" data-skills-status>{SkillsLine(Own)}</p>
          <p className="settings-note" data-skills-policy>Skill policy server ({SkillPolicyLabels[Policy]}): {PolicyNeed ? `not ready (${PolicyNeed})` : "ready"}.</p>
          {/* A checkpoint that is not trained (the status line above says so and why) cannot be signed off: said once here,
              in place of the usual line, and no sign-off is offered below. */}
          <p className="settings-note" data-skills-signoff={Own.SignedOff ? "yes" : "no"} data-skills-trained={Own.Trained === false ? "no" : undefined}>
            {Own.SignedOff ? `Signed off: ${SkillPolicyLabels[Policy]} skill runs move the arm.`
              : Own.Trained === false ? "Not signed off: a checkpoint that is not trained cannot be."
              : `Not signed off${Own.SignOffWhy ? ` (${Own.SignOffWhy})` : ""}.`}
            {" "}{Own.Trained === false
              ? `It can be tried dry (Qwen plans, the policy proposes, every check runs, and nothing moves); the sign-off opens once a fine-tuned ${SkillPolicyLabels[Policy]} checkpoint is running.`
              : "Without the sign-off skill runs are dry: Qwen plans, the policy proposes, every check runs, and nothing moves."}
            {" "}The sign-off is for {SkillPolicyLabels[Policy]} alone: it never covers the other skill policy.</p>
          {!Own.SignedOff && Own.Trained !== false && <>
            <label className="settings-select"><span>Type "{SkillSignOffPhrase}" to sign off {SkillPolicyLabels[Policy]}</span>
              <input type="text" aria-label="Skill sign-off phrase" placeholder={SkillSignOffPhrase} value={Phrase} spellCheck={false} autoComplete="off"
                onChange={Event => SetPhrase(Event.currentTarget.value)} />
            </label>
            <div className="button-grid">
              <button type="button" className="action-button" disabled={!CanSignOff}
                data-tip={`Lets ${SkillPolicyLabels[Policy]} skill runs move the arm, for the ${SkillPolicyLabels[Policy]} checkpoint running now (a new checkpoint needs a new sign-off, and so does the other skill policy). Only from this PC. Keep a hand on Stop.`}
                onClick={() => { if (OnSkillCommand?.({ type: "skill", action: "sign_off", policy: Policy, phrase: Phrase.trim() })) SetPhrase(""); }}>Sign off</button>
            </div>
          </>}
          {Own.SignedOff && <div className="button-grid">
            <button type="button" className="action-button" disabled={!OnSkillCommand}
              data-tip={`Takes the ${SkillPolicyLabels[Policy]} sign-off back: its skill runs go back to dry runs (nothing moves). Only from this PC.`}
              onClick={() => OnSkillCommand?.({ type: "skill", action: "withdraw_sign_off", policy: Policy })}>Withdraw sign-off</button>
          </div>}
        </>}
        {/* Split reach, for both skills frameworks: the toggle and the standoff, as stored here and sent with each start. */}
        <label className="settings-toggle"><span>Split reach<small>The arm's own IK does the reach; the policy only the last few cm</small></span>
          <input type="checkbox" aria-label="Split reach" checked={SplitReach} onChange={Event => SetSplitReach(Event.currentTarget.checked)} />
        </label>
        <label className="settings-range"><span>Standoff<output>{StandoffCm.toFixed(1)} cm</output></span>
          <input type="range" min={SkillStandoffRange.MinCm} max={SkillStandoffRange.MaxCm} step={SkillStandoffRange.StepCm} value={StandoffCm}
            aria-label="Split reach standoff" disabled={!SplitReach} onChange={Event => SetSkillStandoffCm(Number(Event.currentTarget.value))} />
        </label>
        <p className="settings-note" data-skills-split-reach={SplitReach ? "on" : "off"}>
          {Own && Own.SplitReach === null ? `${NoSplitReachOnBridge[0].toUpperCase()}${NoSplitReachOnBridge.slice(1)}. ` : ""}
          {SplitReach
            ? `Before a pick, place or push the arm's own IK takes the hand, as an ordinary checked move at the throttle's speed, to a pre-pose ${StandoffCm.toFixed(1)} cm from where contact begins (default ${SkillStandoffRange.DefaultCm} cm); the policy starts there. Out of reach or refused, the task goes back to Base. A dry run plans and shows it; nothing moves.`
            : "Off: the policy does the whole motion, as before split reach."}
          {" "}For both skills frameworks, from the next task you send.</p>
      </div>}
    </fieldset>
  );
}

export default function TrainingDataSettings({ ApiUrl }: { ApiUrl: string }) {
  const [Status, SetStatus] = useState<DatasetStatus | null>(null);
  const [Reachable, SetReachable] = useState(true);
  const [Note, SetNote] = useState("");
  const [Sent, SetSent] = useState<string | null>(null);
  useEffect(() => {
    let Live = true;
    const Controller = new AbortController();
    const Poll = async () => {
      const Next = await FetchDatasetStatus(ApiUrl, Controller.signal);
      if (!Live) return;
      SetReachable(Next != null);
      if (Next) SetStatus(Next);
    };
    void Poll();
    const Timer = window.setInterval(() => void Poll(), PollMs);
    return () => { Live = false; Controller.abort(); window.clearInterval(Timer); };
  }, [ApiUrl]);
  const Toggle = async (Enabled: boolean) => {
    // Shown at once; the bridge's answer (or, with none, the old value) settles it.
    SetStatus(Previous => Previous ? { ...Previous, enabled: Enabled } : Previous);
    const Result = await SetDatasetEnabled(ApiUrl, Enabled);
    SetStatus(Previous => Previous ? { ...Previous, enabled: Result ?? !Enabled } : Previous);
  };
  const Last = Status?.last_episode ?? null;
  const Rate = async (Rating: "up" | "down") => {
    if (!Last) return;
    if (await SendDatasetFeedback(ApiUrl, Rating, Note, Last.id)) SetSent(`${Rating === "up" ? "Good" : "Bad"}, kept with the episode.`);
  };
  return (
    <fieldset className="settings-training-data"><legend>Training data</legend>
      <label className="settings-toggle"><span>Record sessions as training data<small>Every AI task, jog and hand-guided move, labelled automatically</small></span>
        <input type="checkbox" aria-label="Record sessions as training data" checked={Status?.enabled ?? true} disabled={!Status}
          onChange={Event => void Toggle(Event.currentTarget.checked)} />
      </label>
      <p className="settings-note" role="status" data-testid="dataset-size">
        {!Reachable && !Status ? "The bridge is not answering: no training-data status." : Status
          ? `${Status.episodes} episode${Status.episodes === 1 ? "" : "s"}, ${FormatBytes(Status.bytes)} on disk${Status.size_counted === false ? " (still counting)" : ""}.`
            + (Status.recording ? ` Recording: ${Status.recording.kind.replace("_", " ")}${Status.recording.task ? ` "${Status.recording.task}"` : ""}, ${Math.round(Status.recording.since_s)} s.` : "")
          : "Reading the training-data status..."}
      </p>
      {Status && (Status.drops.frames > 0 || Status.writer_error || Status.paused || Status.disk?.low) && <p className="settings-note" role="alert">
        {[Status.disk?.low ? Status.disk.warning : null, Status.paused, Status.writer_error ? `Writer: ${Status.writer_error}` : null,
          Status.drops.frames ? `${Status.drops.frames} frames dropped to keep the arm's timing.` : null].filter(Boolean).join(" ")}
      </p>}
      {Last && <>
        <p className="settings-note">Last episode: {Last.task ? `"${Last.task}"` : Last.kind.replace("_", " ")}{Last.framework ? ` (${AiFrameworkLabel(NormalizeAiFramework(Last.framework))})` : ""},
          {" "}{OutcomeText(Last)}.{Last.outcome_why ? ` ${Last.outcome_why}.` : ""}</p>
        <div className="button-grid">
          <button type="button" className="action-button" aria-label="Mark the last episode good" data-tip="Optional: keeps a thumbs up beside the automatic label. Nothing needs it."
            onClick={() => void Rate("up")}>Good</button>
          <button type="button" className="action-button" aria-label="Mark the last episode bad" data-tip="Optional: keeps a thumbs down beside the automatic label. Nothing needs it."
            onClick={() => void Rate("down")}>Bad</button>
        </div>
        <label className="settings-select"><span>Note (optional)</span>
          <input type="text" aria-label="Episode note" value={Note} maxLength={500} onChange={Event => { SetNote(Event.currentTarget.value); SetSent(null); }} />
        </label>
        {Sent && <p className="settings-note" role="status">{Sent}</p>}
      </>}
      <p className="settings-note">Kept for good in back end/datasets (nothing is deleted by itself; Prune.py removes old episodes by hand).</p>
    </fieldset>
  );
}
