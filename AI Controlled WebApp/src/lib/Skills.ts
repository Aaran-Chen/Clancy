// THE "QWEN + SKILLS" FRAMEWORK'S PAGE SIDE (Settings > AI framework, lib/AiFramework.ts; Aaran 2026-11-18: "another
// architecture with Qwen that has much better spatial reasoning and a VLA model that can do simple tasks and interface
// faster with the AI while still drawing on qwen intelligence"). The bridge runs it all (back end/SkillRunner.py): Qwen
// picks each skill and points at its target, the policy proposes short action chunks, the gate and the arms' own checks
// decide, and only the bridge sends motion. The page starts a run with the task's words ({type: "skill", action: "start"}),
// shows where it is, stops it, and, when the bridge hands the task back (or it fails), runs the Base loop on it. Without
// Aaran's sign-off (the typed phrase, from this PC only) every run is dry: it plans, proposes and checks, and moves nothing.
// Two frameworks run it (lib/AiFramework.ts IsSkillsFramework): "Clancy + SmolVLA" and "Clancy + π0.5". They differ only
// in the skill policy the bridge asks (the start's "policy": "smolvla" or "pi05"); each policy has its own server, its own
// readiness and its own sign-off in the bridge's state (skills.policies), which SkillsFor reads for the one in question.

import type { SkillPolicyName } from "./AiFramework";
import { ReadNotesTold } from "./QueuedMessages";

export const SkillsVersion = "skills-v1";
/** What Aaran types to sign off on the running policy checkpoint (back end/SkillPolicy.py SignOffPhrase). */
export const SkillSignOffPhrase = "I have a hand on Stop";
/** How long the page waits for a run it asked for to show up (else the bridge refused it: Base runs the task), and how long
 * without a state message it waits on a run before giving up on it (the bridge is gone). */
export const SkillStartWaitMs = 5000;
export const SkillStateLostMs = 5000;

/** What the policy (SmolVLA or π0.5) was last sent (back end/SkillTargetView.py): its words, and whether the frame has the target
 * drawn in (its 3D box and a crosshair; else Why the raw frame went). The frame itself is the bridge's GET /skills/view.jpg;
 * Seq and Time change with every call. */
export type SkillView = { Seq: number; Time: number; Task: string; Annotated: boolean; Why: string; Skill: string; Chunk: number | null };

/** SPLIT REACH (back end/SkillReach.py, SkillRunner.Reach; Settings > AI framework > Split reach): where the running skill
 * is. "reach": the bridge's own IK plans and makes the reach to the pre-pose; "settle": the short wait after it; "policy":
 * the policy's chunks; "": none (no skill running, or a scripted one). */
export type SkillPhase = "" | "reach" | "settle" | "policy";
/** The run's newest pre-pose (skills.reach): for which skill, where (PointCm: the tool point in the display frame, the frame
 * the policy's words give the target in), how (Words, the wrist pitch), whether the bridge planned it (Ok; else Why it was
 * refused) and whether it was sent (never in a dry run), and its times in ms. */
export type SkillReach = { Skill: string; Arm: string; Ok: boolean; Why: string; Words: string; StandoffCm: number; WristPitch: number | null;
  PointCm: { x: number; y: number; z: number } | null; Planned: boolean; Sent: boolean; DryRun: boolean; Stages: number | null;
  PlanMs: number | null; ReachMs: number | null; SettleMs: number | null; Blended: boolean | null;
  /** System 2's target (display frame), each wrist pitch tried (and why it was refused), the jaws the reach set ("open",
   * "shut" or none), how far a held object hangs, and why the policy's first look waited for a settle ("": blended). */
  TargetCm: Point3Cm | null; Tried: { WristPitch: number; Ok: boolean; Why: string; PlanMs: number | null }[]; Jaws: string; HangCm: number | null; SettleWhy: string };
export type Point3Cm = { x: number; y: number; z: number };
/** One of System 2's points (skills.plan.target or .place): where Qwen pointed (its 0-1000 grid point and the pixel), how
 * sure it was, the depth there and the point in 3D (display frame), or why it could not be lifted. */
export type SkillPoint = { Grid: [number, number] | null; Pixel: [number, number] | null; Confidence: number | null; DepthCm: number | null;
  DisplayCm: Point3Cm | null; LiftError: string };
/** System 2's newest decision (skills.plan): the step, the pointer model and its time (PointerMs: the model's own; Ms:
 * the whole planning step). From a bridge from before it, only the model, skill and Ms (from skills.timings). */
export type SkillPlan = { Skill: string; Arm: string; Object: string; Subtask: string; Model: string; Ms: number | null; PointerMs: number | null;
  HandBack: string; Target: SkillPoint | null; Place: SkillPoint | null };
/** One policy chunk (skills.chunk_log): its number in the skill, the policy's confidence and spread (how far its samples
 * disagree), the unseen-input signs (StateZ: the arm's state in standard deviations from training; ImageOod: why the
 * frame looks unlike it), its times, its goals and the waypoints sent, the checkpoint, and what became of it (Outcome:
 * "certified" in a dry run, "sent", "held" (too small to send), "skipped", "dropped" by the gate, "refused" by the
 * bridge, "proposed" while it is decided; "" from a bridge from before the log, read from skills.timings) and why. */
export type SkillChunk = { Skill: string; N: number; Confidence: number | null; Spread: number | null; StateZ: number | null; ImageOod: string;
  InferMs: number | null; ProposeMs: number | null; GateMs: number | null; Goals: number | null; Waypoints: number | null; CheckpointSha: string;
  Outcome: string; Why: string; Jaws: string; CutAt: number | null };
/** The running arm now (skills.live): its tool point's distance to the target and to the pre-pose (cm), its jaws'
 * opening (0 shut to 1 open) and whether they hold something. */
export type SkillLive = { ToTargetCm: number | null; ToPrePoseCm: number | null; Gripper: number | null; GraspHold: boolean };
/** One ended skill's phases (skills.phases, back end/SkillRunner.py Timed), times in ms: the bridge planning the pre-pose, the
 * reach, the settle after it (0 when the first look followed the reach at once: Blended), the hand-off (the reach's end to
 * the first chunk's route), and the policy's looks and chunks. */
export type SkillPhaseTimes = { Skill: string; SplitReach: boolean; PlanMs: number; ReachMs: number | null; SettleMs: number; HandoffMs: number | null;
  Blended: boolean | null; Looks: number; LookMs: number; Chunks: number; ChunkMs: number; PolicyMs: number | null; TotalMs: number; Ended: string };

/** One skill policy's own state on the bridge (skills.policies[name]): why its server is not ready (none: it is), its
 * sign-off, and whether its running checkpoint is a fine-tuned one (false: not trained yet, the π0.5 base checkpoint or a
 * smoke test's, which cannot be signed off and only runs dry; null: not known, its server is down). Note says why. */
export type SkillPolicyState = { Needs: string[]; SignedOff: boolean; SignOffWhy: string; Trained: boolean | null; Note: string;
  /** The server's model name and its running checkpoint's hash ("" when not known). */
  Model: string; CheckpointSha: string };

export type SkillsState = {
  /** idle, planning, running, dry_run, done, handed_back, stopped, failed */
  State: string; Task: string; Skill: string; Arm: string; Subtask: string; Text: string;
  /** The skill policy of the run this describes ("smolvla" or "pi05"); empty before any run and from a bridge from before π0.5. */
  Policy: string;
  /** Why control went back to the Base loop (handed_back), else empty. */
  HandBack: string;
  Chunks: number; Moved: boolean; DryRun: boolean; Busy: boolean; History: string[];
  /** Why skills may not run now, in a few words each (none: they may). As the bridge sends it this is SmolVLA's (the
   * policy "skills" always meant); SkillsFor gives another policy's. */
  Needs: string[];
  SignedOff: boolean; SignOffWhy: string;
  /** Whether the policy's running checkpoint is fine-tuned (see SkillPolicyState), and the bridge's note when it is not. */
  Trained: boolean | null; Note: string;
  /** What no policy changes (arms, camera, the bottle demo), and each policy's own state by name; Policies is null from a
   * bridge from before π0.5, which runs SmolVLA only. */
  CommonNeeds: string[]; Policies: Record<string, SkillPolicyState> | null;
  /** What the policy was last sent, or null (none yet, AnnotateTarget off, or a bridge from before it). */
  View: SkillView | null;
  /** Split reach: the running skill's phase, the run's setting (null: a bridge from before split reach, which runs skills
   * without it whatever a start asks) and standoff, its newest pre-pose, and each ended skill's phases (the last few). */
  Phase: SkillPhase; SplitReach: boolean | null; StandoffCm: number; Reach: SkillReach | null; Phases: SkillPhaseTimes[];
  /** The ids of the user's queued messages (lib/QueuedMessages.ts) this run's planner was told; null from a bridge without them. */
  NotesTold: number[] | null;
  /** THE CARD'S DETAIL (components/SkillDetail.tsx). When the run began and ended, when its current stage (its state and
   * phase) and running skill began (bridge clock, s; null: not known, a bridge from before them), the pick's wrist
   * preset, how many queued messages still wait (null: not known), System 2's newest decision, the run's policy chunks
   * (ChunkLogFull: from skills.chunk_log, with each one's outcome; else from skills.timings, without), and the running
   * arm now (null: not running, or a bridge from before it). */
  StartedAt: number | null; EndedAt: number | null; PhaseAt: number | null; StepAt: number | null; WristPreset: string; NotesWaiting: number | null;
  Plan: SkillPlan | null; ChunkLog: SkillChunk[]; ChunkLogFull: boolean; Live: SkillLive | null;
};
/** What a run that is no longer busy means for the task: "fallback" runs Base on it, "finished" ends it here. */
export type SkillOutcomeKind = "fallback" | "finished" | "busy";

const IsRecord = (Value: unknown): Value is Record<string, any> => Boolean(Value) && typeof Value === "object" && !Array.isArray(Value);
const Num = (Value: unknown): number => (typeof Value === "number" && Number.isFinite(Value) ? Value : 0);
const Str = (Value: unknown): string => (typeof Value === "string" ? Value : "");
const Strings = (Value: unknown): string[] => (Array.isArray(Value) ? Value : []).filter((Each: unknown): Each is string => typeof Each === "string" && Each.length > 0);
const NumOrNull = (Value: unknown): number | null => (typeof Value === "number" && Number.isFinite(Value) ? Value : null);
const BoolOrNull = (Value: unknown): boolean | null => (typeof Value === "boolean" ? Value : null);

const ReadPoint3 = (Raw: unknown): Point3Cm | null => IsRecord(Raw) && ["x", "y", "z"].every(Axis => NumOrNull(Raw[Axis]) !== null)
  ? { x: Num(Raw.x), y: Num(Raw.y), z: Num(Raw.z) } : null;
const ReadPair = (Raw: unknown): [number, number] | null => Array.isArray(Raw) && Raw.length === 2 && Raw.every(Each => NumOrNull(Each) !== null)
  ? [Num(Raw[0]), Num(Raw[1])] : null;

function ReadReach(Raw: unknown): SkillReach | null {
  if (!IsRecord(Raw) || !Str(Raw.skill)) return null;
  return { Skill: Str(Raw.skill), Arm: Str(Raw.arm), Ok: Raw.ok === true, Why: Str(Raw.why), Words: Str(Raw.words), StandoffCm: Num(Raw.standoff_cm),
    WristPitch: NumOrNull(Raw.wrist_pitch), PointCm: ReadPoint3(Raw.point_cm), Planned: Raw.planned === true, Sent: Raw.sent === true, DryRun: Raw.dry_run === true,
    Stages: NumOrNull(Raw.stages), PlanMs: NumOrNull(Raw.plan_ms), ReachMs: NumOrNull(Raw.reach_ms), SettleMs: NumOrNull(Raw.settle_ms),
    Blended: BoolOrNull(Raw.blended), TargetCm: ReadPoint3(Raw.target_cm),
    Tried: (Array.isArray(Raw.tried) ? Raw.tried : []).filter(IsRecord).filter(Each => NumOrNull(Each.wrist_pitch) !== null)
      .map(Each => ({ WristPitch: Num(Each.wrist_pitch), Ok: Each.ok === true, Why: Str(Each.why), PlanMs: NumOrNull(Each.plan_ms) })),
    Jaws: Str(Raw.jaws), HangCm: NumOrNull(Raw.hang_cm), SettleWhy: Str(Raw.settle_why) };
}
function ReadSkillPoint(Raw: unknown): SkillPoint | null {
  if (!IsRecord(Raw)) return null;
  return { Grid: ReadPair(Raw.grid), Pixel: ReadPair(Raw.pixel), Confidence: NumOrNull(Raw.confidence), DepthCm: NumOrNull(Raw.depth_cm),
    DisplayCm: ReadPoint3(Raw.display_cm), LiftError: Str(Raw.lift_error) };
}
/** System 2's newest decision: skills.plan, or (a bridge from before it) the newest system2 timing's model, skill and time. */
function ReadPlan(Raw: unknown, Timings: Record<string, any>[]): SkillPlan | null {
  if (IsRecord(Raw)) return { Skill: Str(Raw.skill), Arm: Str(Raw.arm), Object: Str(Raw.object), Subtask: Str(Raw.subtask), Model: Str(Raw.model),
    Ms: NumOrNull(Raw.ms), PointerMs: NumOrNull(Raw.pointer_ms), HandBack: Str(Raw.hand_back), Target: ReadSkillPoint(Raw.target), Place: ReadSkillPoint(Raw.place) };
  const Last = [...Timings].reverse().find(Each => Each.stage === "system2");
  return Last ? { Skill: Str(Last.skill), Arm: "", Object: "", Subtask: "", Model: Str(Last.model), Ms: NumOrNull(Last.ms), PointerMs: null, HandBack: "",
    Target: null, Place: null } : null;
}
/** The run's policy chunks: skills.chunk_log, or (a bridge from before it) the system1 timings, which say no outcome. */
function ReadChunks(Raw: unknown, Timings: Record<string, any>[], Skill: string): { Chunks: SkillChunk[]; Full: boolean } {
  if (Array.isArray(Raw)) return { Full: true, Chunks: Raw.filter(IsRecord).map(Each => ({ Skill: Str(Each.skill), N: Num(Each.n),
    Confidence: NumOrNull(Each.confidence), Spread: NumOrNull(Each.spread), StateZ: IsRecord(Each.ood) ? NumOrNull(Each.ood.state_z) : null,
    ImageOod: IsRecord(Each.ood) ? Str(Each.ood.image) : "", InferMs: NumOrNull(Each.infer_ms), ProposeMs: NumOrNull(Each.propose_ms),
    GateMs: NumOrNull(Each.gate_ms), Goals: NumOrNull(Each.goals), Waypoints: NumOrNull(Each.waypoints), CheckpointSha: Str(Each.checkpoint_sha),
    Outcome: Str(Each.outcome), Why: Str(Each.why), Jaws: Str(Each.jaws), CutAt: NumOrNull(Each.cut_at) })) };
  // The timings since the newest planning step: the running (or last) skill's chunks.
  const Since = Timings.length - [...Timings].reverse().findIndex(Each => Each.stage === "system2");
  const Recent = Since > Timings.length ? Timings : Timings.slice(Since);
  return { Full: false, Chunks: Recent.filter(Each => Each.stage === "system1").map(Each => ({ Skill, N: Num(Each.chunk) + 1,
    Confidence: NumOrNull(Each.confidence), Spread: null, StateZ: null, ImageOod: "", InferMs: NumOrNull(Each.infer_ms), ProposeMs: NumOrNull(Each.propose_ms),
    GateMs: NumOrNull(Each.gate_ms), Goals: NumOrNull(Each.goals), Waypoints: null, CheckpointSha: "", Outcome: "", Why: "", Jaws: "", CutAt: null })) };
}
function ReadLive(Raw: unknown): SkillLive | null {
  if (!IsRecord(Raw)) return null;
  // Rounded here (0.1 cm, 1%), so the page re-renders only for a change it shows.
  const Round = (Value: number | null, Step: number) => Value === null ? null : Math.round(Value / Step) * Step;
  return { ToTargetCm: Round(NumOrNull(Raw.to_target_cm), 0.1), ToPrePoseCm: Round(NumOrNull(Raw.to_pre_pose_cm), 0.1),
    Gripper: Round(NumOrNull(Raw.gripper), 0.01), GraspHold: Raw.grasp_hold === true };
}

/** The bridge's clock against this page's (skills.now, s): this page's time minus the bridge's, as last seen (0: not known,
 * the same PC's clock). Kept here, not in the state, so the state does not change with every message. */
export const SkillClock = { SkewS: 0 };
/** Now on the bridge's clock (s). */
export const BridgeNowS = (): number => Date.now() / 1000 - SkillClock.SkewS;
function ReadPhases(Raw: unknown): SkillPhaseTimes[] {
  return (Array.isArray(Raw) ? Raw : []).filter(IsRecord).map(Each => ({ Skill: Str(Each.skill), SplitReach: Each.split_reach === true,
    PlanMs: Num(Each.plan_ms), ReachMs: NumOrNull(Each.reach_ms), SettleMs: Num(Each.settle_ms), HandoffMs: NumOrNull(Each.handoff_ms),
    Blended: BoolOrNull(Each.blended), Looks: Num(Each.looks), LookMs: Num(Each.look_ms), Chunks: Num(Each.chunks), ChunkMs: Num(Each.chunk_ms),
    PolicyMs: NumOrNull(Each.policy_ms), TotalMs: Num(Each.total_ms), Ended: Str(Each.ended) }));
}

/** The state message's skills, or null from a bridge that does not run them (no version of ours). */
export function ReadSkills(Message: unknown): SkillsState | null {
  const Raw = IsRecord(Message) && IsRecord(Message.skills) ? Message.skills : null;
  if (!Raw || Raw.version !== SkillsVersion) return null;
  if (NumOrNull(Raw.now) !== null) SkillClock.SkewS = Date.now() / 1000 - Num(Raw.now);
  const Policies: Record<string, SkillPolicyState> | null = IsRecord(Raw.policies) && Object.keys(Raw.policies).length > 0
    ? Object.fromEntries(Object.entries(Raw.policies).filter(([, Each]) => IsRecord(Each)).map(([Name, Each]: [string, any]) => [Name, {
      Needs: Strings(Each.needs), SignedOff: Each.signed_off === true, SignOffWhy: Str(Each.sign_off_why),
      Trained: typeof Each.trained === "boolean" ? Each.trained : null, Note: Str(Each.note), Model: Str(Each.model), CheckpointSha: Str(Each.checkpoint_sha) }]))
    : null;
  const Timings = (Array.isArray(Raw.timings) ? Raw.timings : []).filter(IsRecord);
  const Chunks = ReadChunks(Raw.chunk_log, Timings, Str(Raw.skill));
  return {
    State: Str(Raw.state) || "idle", Task: Str(Raw.task), Skill: Str(Raw.skill), Arm: Str(Raw.arm), Subtask: Str(Raw.subtask),
    Policy: Str(Raw.policy),
    Text: Str(Raw.text), HandBack: Str(Raw.hand_back), Chunks: Num(Raw.chunks), Moved: Raw.moved === true, DryRun: Raw.dry_run !== false,
    Busy: Raw.busy === true, History: Strings(Raw.history), Needs: Strings(Raw.needs),
    SignedOff: Raw.signed_off === true, SignOffWhy: Str(Raw.sign_off_why),
    Trained: Policies?.smolvla?.Trained ?? null, Note: Policies?.smolvla?.Note ?? "",
    CommonNeeds: Strings(Raw.common_needs), Policies,
    View: IsRecord(Raw.view) && Num(Raw.view.seq) > 0 ? { Seq: Num(Raw.view.seq), Time: Num(Raw.view.time), Task: Str(Raw.view.task),
      Annotated: Raw.view.annotated === true, Why: Str(Raw.view.why), Skill: Str(Raw.view.skill),
      Chunk: typeof Raw.view.chunk === "number" ? Raw.view.chunk : null } : null,
    Phase: Raw.phase === "reach" || Raw.phase === "settle" || Raw.phase === "policy" ? Raw.phase : "",
    SplitReach: BoolOrNull(Raw.split_reach), StandoffCm: Num(Raw.standoff_cm), Reach: ReadReach(Raw.reach), Phases: ReadPhases(Raw.phases),
    NotesTold: ReadNotesTold(Raw.notes_told),
    StartedAt: NumOrNull(Raw.started_at), EndedAt: NumOrNull(Raw.ended_at), PhaseAt: NumOrNull(Raw.phase_at), StepAt: NumOrNull(Raw.step_at),
    WristPreset: Str(Raw.wrist_preset), NotesWaiting: NumOrNull(Raw.notes_waiting), Plan: ReadPlan(Raw.plan, Timings),
    ChunkLog: Chunks.Chunks, ChunkLogFull: Chunks.Full, Live: Raw.busy === true ? ReadLive(Raw.live) : null,
  };
}

/** The skill policies' names as people read them (back end/SkillPolicy.py PolicyLabels). */
export const SkillPolicyLabels: Record<SkillPolicyName, string> = { smolvla: "SmolVLA", pi05: "π0.5" };

/** Why a bridge from before π0.5 cannot run it (its skills block names no policies: it would run SmolVLA whatever is asked). */
export const NoPi05OnBridge = "this bridge does not run π0.5 (load the bridge update)";

/** The skills state as one policy's framework sees it: that policy's needs (with what no policy changes), sign-off and
 * training state, and the bridge's run only when it is that policy's (or under way: one run at a time, whoever's it is).
 * A bridge from before π0.5 runs SmolVLA only: its state is SmolVLA's as it stands, and π0.5 is not on it. */
export function SkillsFor(Skills: SkillsState, Policy: SkillPolicyName): SkillsState {
  const Ours = Skills.Busy || (Skills.Policy || "smolvla") === Policy;
  const Run = Ours ? Skills : { ...Skills, State: "idle", Task: "", Skill: "", Arm: "", Subtask: "", Text: "", HandBack: "", Chunks: 0,
    Moved: false, History: [], View: null, Phase: "" as SkillPhase, Reach: null, Phases: [], StartedAt: null, EndedAt: null, PhaseAt: null, StepAt: null,
    Plan: null, ChunkLog: [], Live: null };
  const Own = Skills.Policies?.[Policy];
  if (Own) return { ...Run, Needs: [...Skills.CommonNeeds, ...Own.Needs], SignedOff: Own.SignedOff, SignOffWhy: Own.SignOffWhy, Trained: Own.Trained, Note: Own.Note };
  if (Policy === "smolvla" && !Skills.Policies) return Run;
  const Why = Policy === "pi05" ? NoPi05OnBridge : `this bridge does not run the ${Policy} policy`;
  return { ...Run, Needs: [Why], SignedOff: false, SignOffWhy: Why, Trained: null, Note: "" };
}

/** What a run's state means for the task: busy while it runs; then Base takes over (handed back, failed) or it is over. */
export function SkillOutcome(Skills: SkillsState): SkillOutcomeKind {
  if (Skills.Busy) return "busy";
  if (Skills.State === "handed_back" || Skills.State === "failed") return "fallback";
  if (Skills.State === "done" || Skills.State === "dry_run" || Skills.State === "stopped") return "finished";
  return "busy";
}

/** Whether the typed sign-off is the phrase (the bridge trims it too). */
export function SignOffMatches(Typed: string): boolean {
  return Typed.trim() === SkillSignOffPhrase;
}

/** The run's one-line status for the AI Control card's skill run card and Settings. */
export function SkillsLine(Skills: SkillsState): string {
  const Dry = Skills.DryRun ? " (dry run: nothing moves)" : "";
  if (Skills.Busy) {
    const Doing = [Skills.Skill, Skills.Arm && `${Skills.Arm} arm`].filter(Boolean).join(", ");
    return `${Skills.Text || Skills.Subtask || Skills.State}${Doing ? ` [${Doing}]` : ""}${Skills.Chunks ? `, ${Skills.Chunks} chunk${Skills.Chunks === 1 ? "" : "s"}` : ""}${Dry}`;
  }
  if (Skills.State === "handed_back") return `Handed back to Base: ${Skills.HandBack || Skills.Text || "no reason given"}`;
  if (Skills.State !== "idle" && Skills.Text) return `${Skills.Text}${Skills.State === "dry_run" ? " (dry run: nothing moved)" : ""}`;
  if (Skills.Needs.length) return `Not ready: ${Skills.Needs.join("; ")}`;
  if (Skills.Trained === false) return `Ready for dry runs only, not trained yet (${Skills.Note || "the checkpoint is not fine-tuned"})`;
  return Skills.SignedOff ? "Ready" : "Ready (dry runs only until you sign off)";
}

/** Why split reach cannot be had on this bridge (its skills block says nothing of it: it runs skills without it). */
export const NoSplitReachOnBridge = "this bridge does not do split reach yet (load the bridge update): skills run as before";

/** The two phases the skills strip shows, and where each stands for the run the state describes: "active" (now), "done"
 * (over in the skill running or last ended), "idle" (not yet), "off" (the reach: split reach off, or no 3D target to reach
 * for) and "refused" (the reach: the pre-pose was out of reach or refused, so the task went back to Base). */
export type SkillPhaseMark = "active" | "done" | "idle" | "off" | "refused";
export const SkillPhaseLabels = { reach: "Reaching (IK)", policy: "Policy" } as const;
export function SkillPhaseMarks(Skills: SkillsState): { Reach: SkillPhaseMark; Policy: SkillPhaseMark } {
  const Last = Skills.Phases[Skills.Phases.length - 1] ?? null;
  if (Skills.Busy && Skills.Phase !== "") {
    // A skill is running: the reach is now, or over before the policy took over (off, or with no 3D target, it never ran:
    // the bridge clears the pre-pose when a skill starts, so one here is this skill's).
    if (Skills.Phase !== "policy") return { Reach: "active", Policy: "idle" };
    return { Reach: Skills.Reach?.Ok ? "done" : "off", Policy: "active" };
  }
  if (Skills.Reach && !Skills.Reach.Ok) return { Reach: "refused", Policy: "idle" };
  if (!Last) return { Reach: Skills.SplitReach ? "idle" : "off", Policy: "idle" };
  return { Reach: Last.SplitReach ? "done" : "off", Policy: Last.Looks > 0 ? "done" : "idle" };
}
/** What the strip says under the two phases. Reach: the pre-pose, or why there is none (split reach off, no 3D target).
 * Times: the last ended skill's times, once no skill is running. Either may be empty. */
export function SkillPhaseDetail(Skills: SkillsState): { Reach: string; Times: string } {
  const Last = Skills.Phases[Skills.Phases.length - 1] ?? null;
  const Running = Skills.Busy && Skills.Phase !== "";
  const NoReach = Skills.SplitReach === false ? "Split reach is off: the policy does the whole motion"
    : (Running ? Skills.Phase === "policy" : Last !== null && !Last.SplitReach && Last.Looks > 0) ? "No 3D target to reach for: the policy does the whole motion" : "";
  return { Reach: Skills.Reach ? SkillReachLine(Skills.Reach) : NoReach, Times: !Running && Last ? SkillTimesLine(Last) : "" };
}

const Seconds = (Ms: number): string => `${(Ms / 1000).toFixed(1)} s`;
/** The run's pre-pose in a line: where (the display frame, as the policy's words give the target), and whether it was
 * planned only (a dry run), reached, or refused and why. */
export function SkillReachLine(Reach: SkillReach): string {
  if (!Reach.Ok) return `Pre-pose refused (${Reach.Skill}): ${Reach.Why || "no reason given"}`;
  const Point = Reach.PointCm ? `, X ${Reach.PointCm.x.toFixed(1)} Y ${Reach.PointCm.y.toFixed(1)} Z ${Reach.PointCm.z.toFixed(1)} cm` : "";
  const Wrist = Reach.WristPitch === null ? "" : `, wrist ${Reach.WristPitch.toFixed(0)}°`;
  const State = Reach.Sent ? (Reach.ReachMs === null ? "reaching" : `reached in ${Seconds(Reach.ReachMs)}`)
    : Reach.DryRun ? "planned, not sent (dry run)" : "planned";
  return `Pre-pose (${Reach.Skill}): ${Reach.Words}${Point}${Wrist}; ${State}`;
}
/** One ended skill's times in a line: planning, the reach, the settle (or blended: none) and the policy's part. */
export function SkillTimesLine(Times: SkillPhaseTimes): string {
  const Reach = !Times.SplitReach ? [] : [`plan ${Seconds(Times.PlanMs)}`, ...(Times.ReachMs === null ? [] : [`reach ${Seconds(Times.ReachMs)}`,
    Times.Blended ? "blended (no settle)" : `settle ${Seconds(Times.SettleMs)}`])];
  const Policy = Times.PolicyMs === null ? [] : [`policy ${Seconds(Times.PolicyMs)} (${Times.Chunks} chunk${Times.Chunks === 1 ? "" : "s"})`];
  return [...Reach, ...Policy].join(" · ");
}

/** A run's split reach for the session record, in the bridge's own names: the last pre-pose and each skill's phase times. */
export function SkillPhasesRecord(Skills: SkillsState): { reach: Record<string, unknown> | null; phases: Record<string, unknown>[] } {
  const Reach = Skills.Reach;
  return {
    reach: Reach && { skill: Reach.Skill, arm: Reach.Arm, ok: Reach.Ok, why: Reach.Why, words: Reach.Words, standoff_cm: Reach.StandoffCm, wrist_pitch: Reach.WristPitch,
      point_cm: Reach.PointCm, planned: Reach.Planned, sent: Reach.Sent, dry_run: Reach.DryRun, plan_ms: Reach.PlanMs, reach_ms: Reach.ReachMs,
      settle_ms: Reach.SettleMs, blended: Reach.Blended },
    phases: Skills.Phases.map(Each => ({ skill: Each.Skill, split_reach: Each.SplitReach, plan_ms: Each.PlanMs, reach_ms: Each.ReachMs, settle_ms: Each.SettleMs,
      handoff_ms: Each.HandoffMs, blended: Each.Blended, looks: Each.Looks, look_ms: Each.LookMs, chunks: Each.Chunks, chunk_ms: Each.ChunkMs,
      policy_ms: Each.PolicyMs, total_ms: Each.TotalMs, ended: Each.Ended })),
  };
}

// ---- The card's detail (components/SkillDetail.tsx): each line built here, so the tests read the same words.

const Fixed = (Value: number, Digits = 1) => Value.toFixed(Digits);
const Duration = (Ms: number): string => (Ms >= 1000 ? Seconds(Ms) : `${Math.round(Ms)} ms`);
const Xyz = (Point: Point3Cm) => `X ${Fixed(Point.x)} Y ${Fixed(Point.y)} Z ${Fixed(Point.z)} cm`;
const SkillWords = (Skill: string) => Skill.replace(/_/g, " ");
/** An elapsed time in seconds: "4.2 s", or "2 m 05 s" past a minute. */
export function ElapsedText(Seconds_: number): string {
  const S = Math.max(0, Seconds_);
  if (S < 60) return `${S.toFixed(1)} s`;
  return `${Math.floor(S / 60)} m ${String(Math.floor(S % 60)).padStart(2, "0")} s`;
}
/** What the run is doing now, in two or three words (the clock's label). */
export function SkillStageLabel(Skills: SkillsState): string {
  if (!Skills.Busy) return "";
  if (Skills.Phase === "reach") return SkillPhaseLabels.reach;
  if (Skills.Phase === "settle") return "Settling";
  if (Skills.Phase === "policy") return SkillPhaseLabels.policy;
  if (Skills.State === "planning") return "Qwen planning";
  return Skills.Skill ? SkillWords(Skills.Skill) : Skills.State;
}
/** A short checkpoint hash (the first 7). */
export const ShortSha = (Sha: string): string => Sha.slice(0, 7);
/** One of System 2's points: where Qwen pointed, the depth there, its 3D point and how sure it was. */
export function SkillPointLine(Point: SkillPoint): string {
  const Where = [Point.Grid && `grid (${Point.Grid.map(Each => Math.round(Each)).join(", ")})`, Point.Pixel && `px (${Point.Pixel.map(Each => Math.round(Each)).join(", ")})`]
    .filter(Boolean).join(" → ");
  const Lifted = Point.DisplayCm ? Xyz(Point.DisplayCm) : Point.LiftError ? `not in 3D: ${Point.LiftError}` : "";
  return [Where, Point.DepthCm !== null && `depth ${Fixed(Point.DepthCm)} cm`, Lifted, Point.Confidence !== null && `conf ${Fixed(Point.Confidence, 2)}`]
    .filter(Boolean).join(" · ");
}
/** System 2's step in a line: the skill and object, the arm, the pointer model and its time, and the target's point. */
export function SkillPlanLine(Plan: SkillPlan): string {
  const Step = [Plan.Skill && SkillWords(Plan.Skill), Plan.Object && `"${Plan.Object}"`, Plan.Arm && `(${Plan.Arm} arm)`].filter(Boolean).join(" ");
  const Time = Plan.PointerMs !== null ? Duration(Plan.PointerMs) : Plan.Ms !== null ? Duration(Plan.Ms) : "";
  const Model = [Plan.Model, Time].filter(Boolean).join(", ");
  return [`Qwen${Model ? ` (${Model})` : ""}: ${Step || "no step yet"}`, Plan.Target && SkillPointLine(Plan.Target)].filter(Boolean).join(" · ");
}
/** The running arm now: its tool point's distances and its jaws. */
export function SkillLiveLine(Live: SkillLive): string {
  return [Live.ToTargetCm !== null && `tip → target ${Fixed(Live.ToTargetCm)} cm`, Live.ToPrePoseCm !== null && `→ pre-pose ${Fixed(Live.ToPrePoseCm)} cm`,
    Live.Gripper !== null && `jaws ${Math.round(Live.Gripper * 100)}% open${Live.GraspHold ? " (holding)" : ""}`].filter(Boolean).join(" · ");
}
/** What became of a chunk, as a word (the log's Outcome). */
export const ChunkOutcomeWords: Record<string, string> = { certified: "certified (dry run)", sent: "sent", held: "held (too small to send)",
  skipped: "skipped", dropped: "dropped by the gate", refused: "refused by the bridge", proposed: "checking" };
/** One policy chunk in a line: its number, the policy's confidence and spread, unseen-input signs, its times and
 * waypoints, and what became of it (and why). */
export function SkillChunkLine(Chunk: SkillChunk): string {
  const Facts = [`chunk ${Chunk.N}${Chunk.Skill ? ` (${SkillWords(Chunk.Skill)})` : ""}`,
    Chunk.Confidence !== null && `conf ${Fixed(Chunk.Confidence, 2)}`, Chunk.Spread !== null && `spread ${Fixed(Chunk.Spread, 2)}`,
    Chunk.StateZ !== null && `state ${Fixed(Chunk.StateZ)}σ`, Chunk.ImageOod && `unseen frame: ${Chunk.ImageOod}`,
    Chunk.InferMs !== null ? `infer ${Duration(Chunk.InferMs)}` : Chunk.ProposeMs !== null && `propose ${Duration(Chunk.ProposeMs)}`,
    Chunk.GateMs !== null && `gate ${Duration(Chunk.GateMs)}`,
    Chunk.Waypoints !== null ? `${Chunk.Waypoints} wp${Chunk.Goals !== null && Chunk.Goals !== Chunk.Waypoints ? ` of ${Chunk.Goals} goals` : ""}`
      : Chunk.Goals !== null && `${Chunk.Goals} goals`,
    Chunk.Jaws && `jaws ${Chunk.Jaws}`];
  const Outcome = Chunk.Outcome ? `${ChunkOutcomeWords[Chunk.Outcome] ?? Chunk.Outcome}${Chunk.Why ? `: ${Chunk.Why}` : ""}` : "";
  return [...Facts.filter(Boolean), Outcome].filter(Boolean).join(" · ");
}
/** The run's steps so far: each ended skill with how it ended (✓ ended, ↩ handed back, ■ stopped, ✕ failed), then the
 * running one (…). From a bridge from before split reach (no phases): its history's count. */
export function SkillStepsLine(Skills: SkillsState): string {
  const Mark: Record<string, string> = { ended: "✓", handed_back: "↩", stopped: "■", failed: "✕" };
  const Ended = Skills.Phases.map(Each => `${SkillWords(Each.Skill)} ${Mark[Each.Ended] ?? "✓"}`);
  const Now = Skills.Busy && Skills.Skill && (Skills.Phase !== "" || Skills.State === "running") ? [`${SkillWords(Skills.Skill)} …`]
    : Skills.Busy && Skills.State === "planning" ? ["planning …"] : [];
  if (!Ended.length && Skills.History.length) return [`${Skills.History.length} step${Skills.History.length === 1 ? "" : "s"} done`, ...Now].join(" → ");
  return [...Ended, ...Now].join(" → ");
}
/** The run's policy: its name, model, checkpoint and whether it may move the arm. */
export function SkillPolicyLine(Skills: SkillsState): string {
  const Name = (Skills.Policy || "smolvla") as SkillPolicyName;
  const Own = Skills.Policies?.[Name];
  const Sha = Own?.CheckpointSha || [...Skills.ChunkLog].reverse().find(Each => Each.CheckpointSha)?.CheckpointSha || "";
  const Gate = Skills.DryRun ? `dry run${Own?.SignOffWhy || Skills.SignOffWhy ? ` (${Own?.SignOffWhy || Skills.SignOffWhy})` : ""}` : "signed off: moves the arm";
  return [SkillPolicyLabels[Name] ?? Name, Own?.Model && `model ${Own.Model}`, Sha && `ckpt ${ShortSha(Sha)}`,
    Own?.Trained === false ? "not trained" : "", Gate].filter(Boolean).join(" · ");
}
/** The pre-pose in full: the standoff and wrist preset, each wrist pitch tried, the route, its times, the settle, the jaws. */
export function SkillPrePoseDetail(Reach: SkillReach, WristPreset: string): string {
  const Tried = Reach.Tried.map(Each => `${Fixed(Each.WristPitch, 0)}° ${Each.Ok ? "✓" : `✕${Each.Why ? ` (${Each.Why})` : ""}`}`).join(", ");
  const Settle = Reach.Blended === true ? "blended (no settle)" : Reach.SettleMs !== null && Reach.Sent ? `settle ${Seconds(Reach.SettleMs)}${Reach.SettleWhy ? ` (${Reach.SettleWhy})` : ""}` : "";
  return [`standoff ${Fixed(Reach.StandoffCm)} cm`, `wrist preset ${WristPreset || "auto"}${Reach.WristPitch !== null ? ` → ${Fixed(Reach.WristPitch, 0)}°` : ""}`,
    Tried && `tried ${Tried}`, Reach.Stages !== null && `${Reach.Stages} route stage${Reach.Stages === 1 ? "" : "s"}`,
    Reach.PlanMs !== null && `IK plan ${Duration(Reach.PlanMs)}`, Reach.ReachMs !== null && `reach ${Seconds(Reach.ReachMs)}`, Settle,
    Reach.Jaws && `jaws ${Reach.Jaws} first`, Reach.HangCm ? `held object hangs ${Fixed(Reach.HangCm)} cm` : "",
    Reach.TargetCm && `target ${Xyz(Reach.TargetCm)}`, Reach.PointCm && `pre-pose ${Xyz(Reach.PointCm)}`,
    Reach.DryRun ? "dry run: not sent" : Reach.Sent ? "sent" : ""].filter(Boolean).join(" · ");
}

/** Whether the policy server is up, from the needs (the bridge says so there when it is not; so does a bridge without the policy). */
export function PolicyServerNeed(Skills: SkillsState): string | null {
  return Skills.Needs.find(Need => /polic|vla|smolvla|server|does not run/i.test(Need)) ?? null;
}
