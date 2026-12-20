// The Qwen + Skills framework's page side (src/lib/Skills.ts, src/lib/AiFramework.ts), against the state the bridge really
// sends (bridge_server's StateMessage, no arm, no camera, no policy server): the version gate, what a run's end means for
// the task (Base takes over when handed back or failed), the sign-off phrase, and that Base stays the default framework.
import { build as Build } from "esbuild";
import { test as Test } from "node:test";
import Assert from "node:assert/strict";
import { execFileSync as Execute } from "node:child_process";
import Path from "node:path";
import { fileURLToPath as FilePath } from "node:url";
import { BackendPython } from "./UiTestLib.mjs";

const Load = async Entry => {
  const Bundle = await Build({ entryPoints: [Entry], bundle: true, write: false, platform: "node", format: "esm" });
  return import(`data:text/javascript;base64,${Buffer.from(Bundle.outputFiles[0].text).toString("base64")}`);
};
const Skills = await Load("src/lib/Skills.ts");
const Framework = await Load("src/lib/AiFramework.ts");
const Backend = Path.resolve(Path.dirname(FilePath(import.meta.url)), "../back end");
const Bridge = JSON.parse(Execute(BackendPython(), ["-c",
  "import json, bridge_server as B, SkillRunner as R, SkillPolicy as P, SkillReach as S; print(json.dumps({'state': B.StateMessage(), 'version': R.Version, 'phrase': P.SignOffPhrase, "
  + "'split_reach': R.SplitReachDefault, 'standoff': [S.StandoffDefaultCm, S.StandoffMinCm, S.StandoffMaxCm], 'presets': list(S.PresetNames)}, default=str))"],
  { cwd: Backend, encoding: "utf8", env: { ...process.env, SO101_DEPTH_CAMERA: "0", SO101_RECORDER: "0" } }));
const Run = Changes => ({ version: "skills-v1", state: "idle", task: "", skill: "", arm: "", subtask: "", text: "", hand_back: "", chunks: 0,
  moved: false, dry_run: true, busy: false, history: [], timings: [], needs: [], signed_off: false, sign_off_why: "no sign-off", ...Changes });

Test("the page reads the bridge's own skills state, and its version and sign-off phrase are the bridge's", () => {
  Assert.equal(Skills.SkillsVersion, Bridge.version);
  Assert.equal(Skills.SkillSignOffPhrase, Bridge.phrase);
  const State = Skills.ReadSkills(Bridge.state);
  Assert.ok(State, "the bridge sends skills");
  Assert.equal(State.State, "idle");
  Assert.equal(State.Busy, false);
  Assert.equal(State.SignedOff, false);
  Assert.ok(State.Needs.length > 0, "no arm, no camera: skills may not run");
  Assert.match(Skills.SkillsLine(State), /^Not ready: /);
  Assert.equal(Skills.SkillOutcome(State), "busy", "idle is no outcome");
  Assert.ok("view" in Bridge.state.skills, "the bridge says what the policy was last sent");
  Assert.equal(State.View, null, "nothing sent yet");
});

Test("what the policy was last sent: the bridge's view, or null without one", () => {
  const View = { seq: 7, time: 1795155317.6, task: "Pick up the cup (outlined in green) at X 10.6, Y 33.2, Z -2.0 cm.", annotated: true, why: "",
    skill: "pick", arm: "right", chunk: 3 };
  Assert.deepEqual(Skills.ReadSkills({ skills: Run({ view: View }) }).View,
    { Seq: 7, Time: 1795155317.6, Task: View.task, Annotated: true, Why: "", Skill: "pick", Chunk: 3 });
  const Raw = Skills.ReadSkills({ skills: Run({ view: { ...View, annotated: false, why: "no camera calibration", chunk: null } }) }).View;
  Assert.deepEqual([Raw.Annotated, Raw.Why, Raw.Chunk], [false, "no camera calibration", null]);
  for (const Junk of [null, undefined, "frame", [1], {}, { seq: 0, task: "x" }, { seq: "7" }]) Assert.equal(Skills.ReadSkills({ skills: Run({ view: Junk }) }).View, null);
  Assert.equal(Skills.ReadSkills({ skills: Run({}) }).View, null, "a bridge from before it");
});

Test("split reach: on by default with a 2 cm standoff kept within 1 to 6, stored in the browser, the bridge's own bounds", () => {
  // The page's defaults and bounds are the bridge's (back end/SkillRunner.py SplitReachDefault, SkillReach.py).
  Assert.equal(Bridge.split_reach, true);
  Assert.deepEqual([Framework.SkillStandoffRange.DefaultCm, Framework.SkillStandoffRange.MinCm, Framework.SkillStandoffRange.MaxCm], Bridge.standoff);
  Assert.deepEqual(Bridge.presets, ["auto", "horizontal", "angled", "above"], "the wrist presets a start may name are the app's (lib/GraspPlan.ts WristPresetNames)");
  for (const [Said, Kept] of [[2, 2], [4, 4], [9, 6], [6, 6], [0.2, 1], [-3, 1], [3.5, 3.5], [2.26, 2.3], [NaN, 2], [Infinity, 2], ["3", 2], [null, 2], [undefined, 2], [true, 2]]) {
    Assert.equal(Framework.ClampSkillStandoff(Said), Kept, String(Said));
  }
  // Nothing stored (and no storage at all, as here): on, 2 cm.
  Assert.deepEqual([Framework.GetSplitReach(), Framework.GetSkillStandoffCm()], [true, 2]);
  const Store = new Map();
  globalThis.localStorage = { getItem: Key => (Store.has(Key) ? Store.get(Key) : null), setItem: (Key, Value) => void Store.set(Key, String(Value)), removeItem: Key => void Store.delete(Key) };
  try {
    Assert.deepEqual([Framework.GetSplitReach(), Framework.GetSkillStandoffCm()], [true, 2]);
    Framework.SetSplitReach(false);
    Assert.deepEqual([Store.get("SO101.SkillSplitReach"), Framework.GetSplitReach()], ["off", false]);
    Framework.SetSplitReach(true);
    Assert.deepEqual([Store.has("SO101.SkillSplitReach"), Framework.GetSplitReach()], [false, true], "on stores nothing: it is the default");
    for (const [Said, Kept, Stored] of [[4, 4, "4"], [9, 6, "6"], [0.2, 1, "1"], [3.5, 3.5, "3.5"], [2, 2, undefined], [NaN, 2, undefined]]) {
      Framework.SetSkillStandoffCm(Said);
      Assert.deepEqual([Framework.GetSkillStandoffCm(), Store.get("SO101.SkillStandoffCm")], [Kept, Stored], String(Said));
    }
    // A stored value from elsewhere is read through the same bounds.
    for (const [Stored, Read] of [["12", 6], ["0", 1], ["junk", 2], ["", 2], ["4.5", 4.5]]) {
      Store.set("SO101.SkillStandoffCm", Stored);
      Assert.equal(Framework.GetSkillStandoffCm(), Read, Stored);
    }
    Store.set("SO101.SkillSplitReach", "on");
    Assert.equal(Framework.GetSplitReach(), true, "only \"off\" is off");
    // The framework choice is its own key: split reach changes neither it nor the pointing model.
    Assert.equal(Framework.GetAiFramework(), "base");
  } finally {
    delete globalThis.localStorage;
  }
});

Test("split reach: the bridge's state says the setting, the phase and the pre-pose, and the strip's two phases follow", () => {
  const Own = Skills.ReadSkills(Bridge.state);
  Assert.deepEqual([Own.SplitReach, Own.StandoffCm, Own.Phase, Own.Reach, Own.Phases], [true, 2, "", null, []], "the bridge's own idle state");
  const Old = Skills.ReadSkills({ skills: Run({}) });
  Assert.deepEqual([Old.SplitReach, Old.Phase, Old.Reach, Old.Phases], [null, "", null, []], "a bridge from before split reach says nothing of it");
  Assert.match(Skills.NoSplitReachOnBridge, /does not do split reach yet \(load the bridge update\)/);
  const Pose = { skill: "pick", arm: "right", ok: true, why: "", words: "2 cm above the grasp spot", standoff_cm: 2, wrist_pitch: -45, point_cm: { x: -11.1, y: 28.2, z: 5.32 },
    planned: true, sent: true, dry_run: false, stages: 4, plan_ms: 390, reach_ms: null, settle_ms: null, blended: null, tried: [{ wrist_pitch: -45, ok: true }] };
  const Times = { skill: "pick", split_reach: true, plan_ms: 390, reach_ms: 1840, settle_ms: 0, handoff_ms: 760, blended: true, looks: 3, look_ms: 2100, chunks: 3, chunk_ms: 2400,
    policy_ms: 4130, total_ms: 6400, ended: "ended", outcome: "holding it, lifted 3.2 cm" };
  const On = Changes => Skills.ReadSkills({ skills: Run({ split_reach: true, standoff_cm: 2, phase: "", reach: null, phases: [], ...Changes }) });
  const Marks = State => { const Each = Skills.SkillPhaseMarks(State); return `${Each.Reach},${Each.Policy}`; };
  Assert.deepEqual(Skills.SkillPhaseLabels, { reach: "Reaching (IK)", policy: "Policy" });

  // Read as sent: the phase (anything else is none), the pre-pose and the times.
  const Reaching = On({ state: "running", busy: true, phase: "reach", reach: Pose });
  Assert.deepEqual(Reaching.Reach, { Skill: "pick", Arm: "right", Ok: true, Why: "", Words: "2 cm above the grasp spot", StandoffCm: 2, WristPitch: -45,
    PointCm: { x: -11.1, y: 28.2, z: 5.32 }, Planned: true, Sent: true, DryRun: false, Stages: 4, PlanMs: 390, ReachMs: null, SettleMs: null, Blended: null });
  Assert.deepEqual(On({ phases: [Times] }).Phases, [{ Skill: "pick", SplitReach: true, PlanMs: 390, ReachMs: 1840, SettleMs: 0, HandoffMs: 760, Blended: true, Looks: 3, LookMs: 2100,
    Chunks: 3, ChunkMs: 2400, PolicyMs: 4130, TotalMs: 6400, Ended: "ended" }]);
  for (const Junk of ["planning", "REACH", 3, null]) Assert.equal(On({ phase: Junk }).Phase, "");
  for (const Junk of [null, "pose", [], {}, { ok: true }]) Assert.equal(On({ reach: Junk }).Reach, null);
  Assert.equal(On({ reach: { ...Pose, point_cm: { x: 1, y: "2", z: 3 } } }).Reach.PointCm, null);
  Assert.deepEqual(On({ phases: "none" }).Phases, []);

  // While a skill runs: the reach is now (its settle too), then done once the policy has taken over.
  Assert.equal(Marks(Reaching), "active,idle");
  Assert.equal(Marks(On({ state: "running", busy: true, phase: "settle", reach: Pose })), "active,idle");
  const Policy = On({ state: "running", busy: true, phase: "policy", reach: { ...Pose, reach_ms: 1840, settle_ms: 0, blended: true } });
  Assert.equal(Marks(Policy), "done,active");
  Assert.deepEqual(Skills.SkillPhaseDetail(Reaching), { Reach: "Pre-pose (pick): 2 cm above the grasp spot, X -11.1 Y 28.2 Z 5.3 cm, wrist -45°; reaching", Times: "" });
  Assert.deepEqual(Skills.SkillPhaseDetail(Policy), { Reach: "Pre-pose (pick): 2 cm above the grasp spot, X -11.1 Y 28.2 Z 5.3 cm, wrist -45°; reached in 1.8 s", Times: "" });
  // Off for the run, or no 3D target: the reach never ran, and the line says which.
  const Off = Skills.ReadSkills({ skills: Run({ split_reach: false, standoff_cm: 2, state: "running", busy: true, phase: "policy", reach: null, phases: [] }) });
  Assert.equal(Marks(Off), "off,active");
  Assert.equal(Skills.SkillPhaseDetail(Off).Reach, "Split reach is off: the policy does the whole motion");
  const NoTarget = On({ state: "running", busy: true, phase: "policy" });
  Assert.equal(Marks(NoTarget), "off,active");
  Assert.equal(Skills.SkillPhaseDetail(NoTarget).Reach, "No 3D target to reach for: the policy does the whole motion");
  // Between skills (Qwen choosing the next one) and before the first: nothing is active.
  Assert.equal(Marks(On({ state: "planning", busy: true })), "idle,idle");
  Assert.equal(Marks(Skills.ReadSkills({ skills: Run({ split_reach: false, state: "planning", busy: true, phases: [] }) })), "off,idle");
  Assert.deepEqual(Skills.SkillPhaseDetail(On({ state: "planning", busy: true })), { Reach: "", Times: "" });

  // Ended: a dry run planned the pre-pose and sent nothing; a signed-off skill's times; a settle says how long.
  const Dry = On({ state: "dry_run", reach: { ...Pose, sent: false, dry_run: true }, phases: [{ ...Times, reach_ms: null, blended: null, handoff_ms: null, looks: 1, chunks: 0, policy_ms: 730 }] });
  Assert.equal(Marks(Dry), "done,done");
  Assert.deepEqual(Skills.SkillPhaseDetail(Dry), { Reach: "Pre-pose (pick): 2 cm above the grasp spot, X -11.1 Y 28.2 Z 5.3 cm, wrist -45°; planned, not sent (dry run)",
    Times: "plan 0.4 s · policy 0.7 s (0 chunks)" });
  const Done = On({ state: "done", dry_run: false, reach: { ...Pose, reach_ms: 1840, settle_ms: 0, blended: true }, phases: [Times] });
  Assert.equal(Skills.SkillPhaseDetail(Done).Times, "plan 0.4 s · reach 1.8 s · blended (no settle) · policy 4.1 s (3 chunks)");
  Assert.equal(Skills.SkillTimesLine({ ...Done.Phases[0], Blended: false, SettleMs: 340, Chunks: 1 }), "plan 0.4 s · reach 1.8 s · settle 0.3 s · policy 4.1 s (1 chunk)");
  // A refused pre-pose (the task went back to Base): the reach is marked refused, with the bridge's reason.
  const Why = "IK target is unreachable at this wrist angle: the tip gets no closer than 23.81 cm to it";
  const Refused = On({ state: "handed_back", hand_back: `the pick's pre-pose was refused: ${Why}`, reach: { ...Pose, ok: false, planned: false, sent: false, why: Why },
    phases: [{ ...Times, plan_ms: 190, reach_ms: null, blended: null, looks: 0, chunks: 0, policy_ms: null, ended: "handed_back" }] });
  Assert.equal(Marks(Refused), "refused,idle");
  Assert.deepEqual(Skills.SkillPhaseDetail(Refused), { Reach: `Pre-pose refused (pick): ${Why}`, Times: "plan 0.2 s" });
  // A skill that ran with no reach (off, or no 3D target), ended: the policy's part alone.
  const Plain = On({ state: "done", phases: [{ ...Times, split_reach: false, plan_ms: 0, reach_ms: null, blended: null, handoff_ms: null }] });
  Assert.equal(Marks(Plain), "off,done");
  Assert.deepEqual(Skills.SkillPhaseDetail(Plain), { Reach: "No 3D target to reach for: the policy does the whole motion", Times: "policy 4.1 s (3 chunks)" });
  // A run that is another policy's is not shown as this framework's: its phases and pre-pose go with it.
  const Other = Skills.SkillsFor(Skills.ReadSkills({ skills: Run({ split_reach: true, standoff_cm: 2, state: "done", policy: "pi05", reach: Pose, phases: [Times], common_needs: [],
    policies: { smolvla: { needs: [], signed_off: true, sign_off_why: "" }, pi05: { needs: [], signed_off: false, sign_off_why: "" } } }) }), "smolvla");
  Assert.deepEqual([Other.State, Other.Phase, Other.Reach, Other.Phases, Other.SplitReach], ["idle", "", null, [], true]);
  // What the page keeps in its own session record at a run's end, in the bridge's names.
  const Kept = Skills.SkillPhasesRecord(Done);
  Assert.deepEqual([Kept.reach.words, Kept.reach.sent, Kept.reach.reach_ms, Kept.reach.point_cm, Kept.phases.length, Kept.phases[0].plan_ms, Kept.phases[0].handoff_ms, Kept.phases[0].blended],
    ["2 cm above the grasp spot", true, 1840, { x: -11.1, y: 28.2, z: 5.32 }, 1, 390, 760, true]);
  Assert.deepEqual(Skills.SkillPhasesRecord(Old), { reach: null, phases: [] });
});

Test("the version gate: another version, no skills block or junk is null", () => {
  Assert.equal(Skills.ReadSkills({ skills: Run({ version: "skills-v0" }) }), null);
  Assert.equal(Skills.ReadSkills({ skills: Run({ version: undefined }) }), null);
  Assert.equal(Skills.ReadSkills({}), null);
  Assert.equal(Skills.ReadSkills(null), null);
  Assert.equal(Skills.ReadSkills({ skills: [1, 2] }), null);
  const Read = Skills.ReadSkills({ skills: Run({ needs: ["the depth camera", "", 3], history: ["pick the cup", null], busy: "yes" }) });
  Assert.deepEqual(Read.Needs, ["the depth camera"]);
  Assert.deepEqual(Read.History, ["pick the cup"]);
  Assert.equal(Read.Busy, false, "only true is busy");
  Assert.equal(Read.DryRun, true);
});

Test("a run's outcome: busy while it runs, Base after handed_back or failed, finished after done, dry_run or stopped", () => {
  const Outcome = Changes => Skills.SkillOutcome(Skills.ReadSkills({ skills: Run(Changes) }));
  for (const State of ["planning", "running", "dry_run", "done", "handed_back", "failed", "stopped"]) Assert.equal(Outcome({ state: State, busy: true }), "busy", State);
  Assert.equal(Outcome({ state: "handed_back", hand_back: "the policy stalled" }), "fallback");
  Assert.equal(Outcome({ state: "failed", text: "planner error" }), "fallback");
  for (const State of ["done", "dry_run", "stopped"]) Assert.equal(Outcome({ state: State }), "finished", State);
  for (const State of ["idle", "planning", "running"]) Assert.equal(Outcome({ state: State }), "busy", State);
});

Test("the status line and the sign-off phrase", () => {
  const Line = Changes => Skills.SkillsLine(Skills.ReadSkills({ skills: Run(Changes) }));
  Assert.equal(Line({ state: "running", busy: true, text: "picking the cup", skill: "pick", arm: "right", chunks: 3 }),
    "picking the cup [pick, right arm], 3 chunks (dry run: nothing moves)");
  Assert.equal(Line({ state: "running", busy: true, text: "placing", dry_run: false }), "placing");
  Assert.equal(Line({ state: "handed_back", hand_back: "the target is not a skill" }), "Handed back to Base: the target is not a skill");
  Assert.equal(Line({ state: "dry_run", text: "Dry run finished" }), "Dry run finished (dry run: nothing moved)");
  Assert.equal(Line({}), "Ready (dry runs only until you sign off)");
  Assert.equal(Line({ signed_off: true }), "Ready");
  Assert.equal(Skills.PolicyServerNeed(Skills.ReadSkills({ skills: Run({ needs: ["the depth camera", "start the skill policy server (SkillPolicyServer.py)"] }) })),
    "start the skill policy server (SkillPolicyServer.py)");
  Assert.equal(Skills.PolicyServerNeed(Skills.ReadSkills({ skills: Run({ needs: ["the depth camera"] }) })), null);
  Assert.equal(Skills.SignOffMatches("I have a hand on Stop"), true);
  Assert.equal(Skills.SignOffMatches("  I have a hand on Stop "), true, "the bridge trims it too");
  for (const Typed of ["", "I have a hand on stop", "I have a hand on Stop.", "I have a hand"]) Assert.equal(Skills.SignOffMatches(Typed), false, Typed);
});

Test("AiFramework: four choices under Clancy's name, Base stays the default, and the stored skills value still means SmolVLA", () => {
  Assert.deepEqual(Framework.AiFrameworks.map(Each => Each.Value), ["base", "spatial", "skills", "pi05", "quick", "dual"]);
  Assert.deepEqual(Framework.AiFrameworks.map(Each => Each.Label), ["Base Clancy", "Clancy + Spatial", "Clancy + SmolVLA", "Clancy + π0.5", "Clancy Quick", "Clancy Dual"]);
  Assert.equal(Framework.AiFrameworkLabel("skills"), "Clancy + SmolVLA");
  Assert.equal(Framework.AiFrameworkLabel("pi05"), "Clancy + π0.5");
  Assert.equal(Framework.AiFrameworkLabel("nothing we know"), "Base Clancy");
  for (const Value of ["skills", "pi05"]) Assert.match(Framework.AiFrameworks.find(Each => Each.Value === Value).Detail, /sign-off/);
  Assert.match(Framework.AiFrameworks.find(Each => Each.Value === "pi05").Detail, /SmolVLA's does not count/);
  for (const Value of ["base", "spatial", "skills", "pi05"]) Assert.equal(Framework.NormalizeAiFramework(Value), Value);
  for (const Value of [null, undefined, "", "Skills", "vla", "pi0.5", "Pi05", "smolvla", 3]) Assert.equal(Framework.NormalizeAiFramework(Value), "base", String(Value));
  Assert.equal(Framework.GetAiFramework(), "base", "nothing stored (no localStorage in node): Base");
  // Both skills frameworks run the skills pipeline; they differ in the policy the bridge is asked for.
  Assert.deepEqual(["base", "spatial", "skills", "pi05", "vla", null].map(Value => Framework.IsSkillsFramework(Value)), [false, false, true, true, false, false]);
  Assert.deepEqual(["base", "spatial", "skills", "pi05", "vla", null].map(Value => Framework.SkillPolicyOf(Value)), [null, null, "smolvla", "pi05", null, null]);
  Assert.deepEqual(["smolvla", "pi05", "", undefined].map(Policy => Framework.FrameworkOfSkillPolicy(Policy)), ["skills", "pi05", "skills", "skills"]);
});

Test("each skill policy has its own readiness and sign-off: the bridge's state, read for the framework in question", () => {
  // The real bridge names both policies; neither server runs here, so neither is ready and neither is signed off.
  const State = Skills.ReadSkills(Bridge.state);
  Assert.deepEqual(Object.keys(State.Policies).sort(), ["pi05", "smolvla"]);
  Assert.equal(State.Policy, "", "no run yet");
  for (const Policy of ["smolvla", "pi05"]) {
    const Own = Skills.SkillsFor(State, Policy);
    Assert.equal(Own.SignedOff, false, Policy);
    Assert.ok(Skills.PolicyServerNeed(Own), `${Policy}: its server is not running`);
  }
  // What the bridge says of a server that is down (back end/TestSkills.py checks the bridge's side of these words).
  Assert.equal(Skills.PolicyServerNeed(Skills.ReadSkills({ skills: Run({ needs: ["start the π0.5 skill policy server (SkillPolicyServer.py --policy pi05; http://127.0.0.1:8767: refused)"] }) })),
    "start the π0.5 skill policy server (SkillPolicyServer.py --policy pi05; http://127.0.0.1:8767: refused)");
  Assert.deepEqual(Skills.SkillsFor(State, "smolvla").Needs, State.Needs, "the top-level needs are SmolVLA's, as before π0.5");

  // SmolVLA signed off and ready, π0.5 up on its base checkpoint: signing off one never shows on the other.
  const Both = Skills.ReadSkills({ skills: Run({ signed_off: true, sign_off_why: "", common_needs: [], policies: {
    smolvla: { needs: [], signed_off: true, sign_off_why: "", trained: true, note: "" },
    pi05: { needs: [], signed_off: false, sign_off_why: "the π0.5 base checkpoint is not fine-tuned yet: dry runs only", trained: false,
      note: "the π0.5 base checkpoint is not fine-tuned yet" } } }) });
  const Smol = Skills.SkillsFor(Both, "smolvla"), Pi = Skills.SkillsFor(Both, "pi05");
  Assert.deepEqual([Smol.SignedOff, Smol.Trained, Skills.SkillsLine(Smol)], [true, true, "Ready"]);
  Assert.deepEqual([Pi.SignedOff, Pi.Trained], [false, false]);
  Assert.equal(Skills.SkillsLine(Pi), "Ready for dry runs only, not trained yet (the π0.5 base checkpoint is not fine-tuned yet)");
  // What no policy changes blocks both; a policy's own need blocks only it.
  const Camera = Skills.ReadSkills({ skills: Run({ needs: ["the depth camera"], common_needs: ["the depth camera"], policies: {
    smolvla: { needs: [], signed_off: false, sign_off_why: "no sign-off" }, pi05: { needs: ["start the π0.5 skill policy server"], signed_off: false, sign_off_why: "" } } }) });
  Assert.deepEqual(Skills.SkillsFor(Camera, "smolvla").Needs, ["the depth camera"]);
  Assert.deepEqual(Skills.SkillsFor(Camera, "pi05").Needs, ["the depth camera", "start the π0.5 skill policy server"]);
  Assert.equal(Skills.SkillsFor(Camera, "pi05").Trained, null, "not known while its server is down");

  // A run belongs to the policy that ran it: the other framework sees an idle state, unless the run is under way.
  const Ran = Skills.ReadSkills({ skills: Run({ state: "dry_run", policy: "pi05", text: "Dry run (nothing sent): pick", history: ["pick: dry run"], chunks: 1,
    common_needs: [], policies: { smolvla: { needs: [], signed_off: true, sign_off_why: "" }, pi05: { needs: [], signed_off: false, sign_off_why: "no sign-off" } } }) });
  Assert.equal(Ran.Policy, "pi05");
  Assert.equal(Skills.SkillsFor(Ran, "pi05").State, "dry_run");
  Assert.deepEqual([Skills.SkillsFor(Ran, "smolvla").State, Skills.SkillsFor(Ran, "smolvla").Text, Skills.SkillsFor(Ran, "smolvla").History], ["idle", "", []]);
  Assert.equal(Skills.SkillsLine(Skills.SkillsFor(Ran, "smolvla")), "Ready");
  const Running = Skills.ReadSkills({ skills: Run({ state: "running", busy: true, policy: "pi05", text: "Pick: the cup", common_needs: [], policies: {
    smolvla: { needs: [], signed_off: true, sign_off_why: "" }, pi05: { needs: [], signed_off: false, sign_off_why: "" } } }) });
  Assert.equal(Skills.SkillsFor(Running, "smolvla").Busy, true, "one run at a time, whoever's it is");
  Assert.equal(Skills.SkillsFor(Running, "smolvla").State, "running");

  // A bridge from before π0.5 names no policies: its state is SmolVLA's as it stands, and π0.5 is not on it (it would
  // run SmolVLA whatever policy the start named, so the page must not start π0.5 there).
  const Old = Skills.ReadSkills({ skills: Run({ needs: [], signed_off: true, sign_off_why: "", state: "done", text: "Done: pick up the cup" }) });
  Assert.equal(Old.Policies, null);
  Assert.deepEqual([Skills.SkillsFor(Old, "smolvla").SignedOff, Skills.SkillsFor(Old, "smolvla").Needs, Skills.SkillsFor(Old, "smolvla").State], [true, [], "done"]);
  const OldPi = Skills.SkillsFor(Old, "pi05");
  Assert.deepEqual([OldPi.SignedOff, OldPi.Needs, OldPi.State], [false, [Skills.NoPi05OnBridge], "idle"]);
  Assert.ok(Skills.PolicyServerNeed(OldPi));
  Assert.deepEqual(Skills.SkillPolicyLabels, { smolvla: "SmolVLA", pi05: "π0.5" });
});
