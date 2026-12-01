// The skill run card's detail (lib/Skills.ts, back end/SkillRunner.py; Aaran 2026-11-22: "more detail", dense, live).
// Inline, under the two phases: the clock (the stage now, the skill and the run, ticking while it runs), the arm now (its
// tool point to the target and the pre-pose, its jaws), the newest policy chunk (confidence, spread, unseen input, times,
// waypoints, what became of it), System 2's step (the skill, the object, where Qwen pointed and how sure it was) and the
// steps so far. Under "Details", the rest: the policy and its checkpoint, the plan's points, the pre-pose in full, every
// chunk, every ended skill's times, the history, the queued messages and a hand-back's whole reason. A bridge from before
// the detail (no plan, chunk log or live) still shows what it carries: the plan's model and time and the chunks from its
// timings, and the clock from when this page first saw the stage. Each line's whole text is its title.
import { useEffect, useRef, useState, type ReactNode } from "react";
import { BridgeNowS, ElapsedText, SkillChunkLine, SkillLiveLine, SkillPlanLine, SkillPointLine, SkillPolicyLine, SkillPrePoseDetail,
  SkillStageLabel, SkillStepsLine, SkillTimesLine, type SkillsState } from "../lib/Skills";

const OpenKey = "SO101.SkillDetailsOpen";
const ReadOpen = () => { try { return localStorage.getItem(OpenKey) === "1"; } catch { return false; } };

/** When this page first saw each stage of the run (its state, phase and skill), for a bridge that does not say. */
function useFirstSeen(Key: string): number {
  const Seen = useRef<{ Key: string; At: number } | null>(null);
  if (Seen.current?.Key !== Key) Seen.current = { Key, At: Date.now() / 1000 };
  return Seen.current.At;
}

function Clock({ Skills }: { Skills: SkillsState }) {
  const [, SetTick] = useState(0);
  useEffect(() => {
    if (!Skills.Busy) return;
    const Timer = window.setInterval(() => SetTick(Each => Each + 1), 250);
    return () => window.clearInterval(Timer);
  }, [Skills.Busy]);
  const StageSeen = useFirstSeen(`${Skills.Task}|${Skills.State}|${Skills.Phase}|${Skills.Skill}`);
  const SkillSeen = useFirstSeen(`${Skills.Task}|${Skills.Skill}|${Skills.Phases.length}`);
  const Now = Skills.Busy ? BridgeNowS() : Skills.EndedAt;
  // A bridge time more than a day off this page's is not this page's clock: fall back to when the page saw it.
  const Since = (At: number | null, Fallback: number | null) => {
    const From = At !== null && Now !== null && Now - At >= 0 && Now - At < 86400 ? At : Fallback;
    return From === null || Now === null ? null : Now - From;
  };
  const Local = Date.now() / 1000;
  const Stage = Skills.Busy ? Since(Skills.PhaseAt, null) ?? Local - StageSeen : null;
  const Step = Skills.Busy && Skills.Skill ? Since(Skills.StepAt, null) ?? Local - SkillSeen : null;
  const Run = Since(Skills.StartedAt, null);
  const Parts = [Stage !== null && <span key="stage" data-clock="stage">{SkillStageLabel(Skills)} <b>{ElapsedText(Stage)}</b></span>,
    Step !== null && <span key="skill" data-clock="skill">skill <b>{ElapsedText(Step)}</b></span>,
    Run !== null && <span key="run" data-clock="run">run <b>{ElapsedText(Run)}</b>{Skills.Busy ? "" : " (ended)"}</span>].filter(Boolean);
  if (!Parts.length) return null;
  return <small className="skills-fact" data-skill-fact="clock">{Parts}</small>;
}

const Fact = ({ Name, Text, Tone }: { Name: string; Text: string; Tone?: string }) =>
  Text ? <small className="skills-fact" data-skill-fact={Name} data-tone={Tone} title={Text}>{Text}</small> : null;
const Row = ({ Name, Label, children }: { Name: string; Label: string; children: ReactNode }) =>
  <div data-skill-detail={Name}><dt>{Label}</dt><dd>{children}</dd></div>;
const ToneOf = (Outcome: string) => (Outcome === "sent" || Outcome === "certified" ? "go" : Outcome === "dropped" || Outcome === "refused" ? "warn" : undefined);

export default function SkillDetail({ Skills }: { Skills: SkillsState }) {
  const [Open, SetOpen] = useState(ReadOpen);
  const Latest = Skills.ChunkLog[Skills.ChunkLog.length - 1] ?? null;
  const Sent = Skills.ChunkLog.filter(Each => Each.Outcome === "sent").length;
  const ChunkCount = Skills.ChunkLogFull && Skills.ChunkLog.length
    ? ` · ${Skills.ChunkLog.length} proposed${Sent ? `, ${Sent} sent` : ""}` : "";
  const HandBack = Skills.State === "handed_back" || Skills.State === "failed" ? Skills.HandBack || Skills.Text : "";
  const Steps = SkillStepsLine(Skills);
  const Told = Skills.NotesTold ?? [];
  return <div className="skills-detail" data-chunk-log={Skills.ChunkLogFull ? "full" : "timings"}>
    <div className="skills-facts">
      <Clock Skills={Skills} />
      {Skills.Live && <Fact Name="live" Text={SkillLiveLine(Skills.Live)} />}
      {Latest && <Fact Name="chunk" Text={`${SkillChunkLine(Latest)}${ChunkCount}`} Tone={ToneOf(Latest.Outcome)} />}
      {Skills.Plan && <Fact Name="plan" Text={SkillPlanLine(Skills.Plan)} />}
      {Steps && <Fact Name="steps" Text={`Steps: ${Steps}`} />}
    </div>
    <details className="skills-details" open={Open} onToggle={Event => {
      const Now = (Event.currentTarget as HTMLDetailsElement).open;
      SetOpen(Now);
      try { localStorage.setItem(OpenKey, Now ? "1" : "0"); } catch { /* Storage optional. */ }
    }}>
      <summary>Details</summary>
      <dl>
        <Row Name="policy" Label="Policy">{SkillPolicyLine(Skills)}</Row>
        {Skills.Task && <Row Name="task" Label="Task">{Skills.Task}{Skills.Subtask ? ` · subtask: ${Skills.Subtask}` : ""}</Row>}
        {HandBack && <Row Name="hand-back" Label={Skills.State === "failed" ? "Failed" : "Handed back"}>{HandBack}</Row>}
        {Skills.Plan && <Row Name="plan" Label="Plan">
          {SkillPlanLine(Skills.Plan)}
          {Skills.Plan.Subtask && ` · subtask: ${Skills.Plan.Subtask}`}
          {Skills.Plan.Ms !== null && Skills.Plan.PointerMs !== null && ` · step ${ElapsedText(Skills.Plan.Ms / 1000)}`}
          {Skills.Plan.Place && <><br />place: {SkillPointLine(Skills.Plan.Place)}</>}
          {Skills.Plan.HandBack && <><br />Qwen handed back: {Skills.Plan.HandBack}</>}
        </Row>}
        {Skills.Reach && <Row Name="pre-pose" Label="Pre-pose">{SkillPrePoseDetail(Skills.Reach, Skills.WristPreset)}</Row>}
        {Skills.ChunkLog.length > 0 && <Row Name="chunks" Label={Skills.ChunkLogFull ? "Chunks" : "Chunks (timings)"}>
          <ol>{Skills.ChunkLog.map((Each, Index) => <li key={Index} data-outcome={Each.Outcome || "unknown"} data-tone={ToneOf(Each.Outcome)}>{SkillChunkLine(Each)}</li>)}</ol>
        </Row>}
        {Skills.Phases.length > 0 && <Row Name="times" Label="Times">
          <ol>{Skills.Phases.map((Each, Index) => <li key={Index}>{Each.Skill.replace(/_/g, " ")} ({Each.Ended.replace(/_/g, " ")}): {SkillTimesLine(Each) || `${ElapsedText(Each.TotalMs / 1000)} in all`}</li>)}</ol>
        </Row>}
        {Skills.History.length > 0 && <Row Name="history" Label="History">
          <ol>{Skills.History.map((Each, Index) => <li key={Index}>{Each}</li>)}</ol>
        </Row>}
        {(Told.length > 0 || (Skills.NotesWaiting ?? 0) > 0) && <Row Name="notes" Label="Your notes">
          {Told.length > 0 && `${Told.length} told to Qwen`}{Told.length > 0 && (Skills.NotesWaiting ?? 0) > 0 && " · "}
          {(Skills.NotesWaiting ?? 0) > 0 && `${Skills.NotesWaiting} waiting for the next step`}
        </Row>}
      </dl>
    </details>
  </div>;
}
