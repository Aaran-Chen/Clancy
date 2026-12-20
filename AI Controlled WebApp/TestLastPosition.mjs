import { build as Build } from 'esbuild';
import { readFileSync as ReadFile } from 'node:fs';
import { createRequire as CreateRequire } from 'node:module';
import { test as Test } from 'node:test';
import Assert from 'node:assert/strict';
import Path from 'node:path';
import { fileURLToPath as FilePath } from 'node:url';
// Bundled on the geometry TestArmOcclusion.mjs replays (UiTestLib.mjs: the stock jaws, the recorded CAD alignment, a pinned Home).
import { PinnedHome, RecordedAlignment, StockGripper } from './UiTestLib.mjs';

// THE AI MAY KEEP THE TARGET'S LAST CLEAN POSITION (src/lib/LastPosition.ts, Aaran 2026-12-03: "if the arm is currently
// covering the target, if the AI wants, it can just use the latest position of the target instead of moving the arm all
// the way back to Home"). With the arm over where the task object was last measured cleanly, the check-in offers that
// measurement; a reply with "use_last_position": true makes it and its GRASP PLAN the working ones again, kept while the
// arm stays over it. Guards: a clean measurement is one taken with the gripper away, the jaws open, no miss; a close, a
// miss or a failed attempt drops it (the retry goes back to Home as before); old or after a big move it is only STALE.
// Fixtures: the 2026-10-03 16:41 pill bottle of TestArmOcclusion.mjs. No bridge, no hardware.
const Root = Path.dirname(FilePath(import.meta.url));
const Bundle = await Build({ stdin: { contents: ReadFile(Path.join(Root, 'src/App.tsx'), 'utf8')
  + '\nexport { buildAiSystemPrompt as AiPrompt, parseAiResponse as ParseResponse, validateAiMotionProposal as Validate, applyAiSnap as ApplySnap, aiSnapInput as SnapInput };'
  + '\nexport { SnapAiTarget } from "./lib/AiTargetSnap";'
  + '\nexport * from "./lib/LastPosition";'
  + '\nexport { ArmOver, JudgeArmOcclusion } from "./lib/ArmOcclusion";'
  + '\nexport { GraspPlanKey, GraspRules, KeepOrReplan, NeighbourObjects } from "./lib/GraspPlan";'
  + '\nexport { BeginRetreat, DetectGraspFailure, NewGraspRetry, NextRetreat, RetreatLine } from "./lib/GraspRetry";'
  + '\nexport { BuildGraspGuard, NextStepReminder, ParseTaskObject, PlannedStepOf, TaskObjectLine, TaskObjectReachability, UnreliableMeasurements } from "./lib/AiMeasurements";'
  + '\nexport { INITIAL_SERVOS, currentAngles, forwardKinematics, mirrorDisplayPoint, rawFromAngle, rawToFraction, wristPitchFromAngles } from "./lib/robotModel";',
  resolveDir: Path.join(Root, 'src'), loader: 'tsx' }, bundle: true, platform: 'node', format: 'cjs', write: false, loader: { '.css': 'empty' }, plugins: [PinnedHome, RecordedAlignment, StockGripper], logLevel: 'error' });
globalThis.window ??= { location: { hostname: 'localhost' } };
const Module = { exports: {} };
new Function('require', 'module', 'exports', Bundle.outputFiles[0].text)(CreateRequire(import.meta.url), Module, Module.exports);
const Api = Module.exports;

// --- The pill bottle (TestArmOcclusion.mjs) ------------------------------------------------------

const Snapshot = Raw => {
  const Servos = structuredClone(Api.INITIAL_SERVOS);
  for (const [Name, Value] of Object.entries(Raw)) Object.assign(Servos[Name], { presentRaw: Value, targetRaw: Value, guiAngleRaw: null });
  return Servos;
};
const Raw = (Pan, Lift, Elbow, Wrist, Gripper) => ({ shoulder_pan: Pan, shoulder_lift: Lift, elbow_flex: Elbow, wrist_flex: Wrist, wrist_roll: 1570, gripper: Gripper });
const Home = Snapshot(Raw(3475, 3172, 2688, 855, 702));
const Servos1642 = Snapshot(Raw(3132, 463, 1598, 858, 1599)), Tip1642 = { x: 4.2725, y: 31.1203, z: 8.829 };
const HomeTip = { x: -13.2082, y: 20.1789, z: 11.9369 };
const Obj = (label, x, y, z, topZ, sizeCm, supportZMeasured, validFraction, Extra = {}) => ({ label, x, y, z, topZ, heightCm: Number((topZ - z).toFixed(2)), sizeCm,
  depthMeasured: true, extrapolated: false, unstable: false, supportMeasured: true, supportZMeasured, validFraction, supportBranch: 'desk',
  taskMatch: false, taskQueryOnly: false, refined: false, outsideCalibrationCm: 0, ...Extra });
const Far = Cm => ({ extrapolated: true, outsideCalibrationCm: Cm });
const Bottle = { ...Obj('pill bottle', -1.56, 32.68, -2.68, 5.87, [3.3, 3], -2.45, 0.851, { taskMatch: true, refined: true }), heightCm: 8.55 };
const Frame1612 = [Obj('can', 18.72, 58.72, -1.52, 10.15, [6.2, 5], -1.4, 0.97, Far(29.5)), Obj('keyboard', 14.52, 85.46, -0.06, 1.14, [10, 23], -0.28, 0.993, Far(52.7)),
  Obj('mouse', 16.75, 109.95, 1.39, 3.84, [8.2, 9.2], 1.44, 1, Far(76.7)), Obj('phone', -1.65, 33.71, -2.28, 6.64, [13.3, 16], -2.2, 0.958),
  Bottle, Obj('tape', -0.01, 31.91, -2.96, 5.16, [5.5, 5.4], -2.65, 0.907), Obj('black box', 0.11, 28.13, -3.39, -0.77, [4.4, 3.1], -3.11, 0.999),
  Obj('soda can', 18.72, 58.73, -1.58, 10.09, [6.2, 4.1], -1.36, 0.967, Far(29.5)), Obj('tape roll', -0.01, 31.91, -2.96, 5.16, [5.5, 5.4], -2.64, 0.903),
  Obj('black cube', 0.12, 28.11, -3.37, -0.77, [4.1, 3.1], -3.07, 0.999)];
const Frame1642 = [Obj('can', 18.5, 58.67, -1.45, 10.22, [6.2, 4.1], -1.41, 0.966, Far(29.4)), Obj('keyboard', 14.46, 85.57, 0.09, 1.25, [9.9, 22.7], -0.06, 0.992, Far(52.8)),
  Obj('phone', 4.35, 47.11, -2.12, -0.8, [13.3, 6.6], -1.9, 0.758, Far(13.1))];
const At1612 = Date.parse('2026-10-03T16:41:12.237Z'), At1642 = Date.parse('2026-10-03T16:42:03.567Z');

const Query = Api.ParseTaskObject('grab the pill bottle');
const Shallow = Make => {
  const Saved = [Api.GraspRules.DeepGrasp, Api.GraspRules.FixedJawExtraStandoffCm, Api.GraspRules.WristPreset];
  Object.assign(Api.GraspRules, { DeepGrasp: false, FixedJawExtraStandoffCm: 0, WristPreset: null });
  try { return Make(); } finally { [Api.GraspRules.DeepGrasp, Api.GraspRules.FixedJawExtraStandoffCm, Api.GraspRules.WristPreset] = Saved; }
};
const Reach = Shallow(() => Api.TaskObjectReachability(Bottle, { Servos: Home, ElbowMode: 'up', ClearanceCm: 1 }, { Others: Api.NeighbourObjects(Frame1612, Bottle), Kind: Query.Name }));
const Plan = Reach.Plan;
const IkJoints = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll'];
const ServosHover = Snapshot({ ...Object.fromEntries(IkJoints.map(Name => [Name, Math.round(Api.rawFromAngle(Api.INITIAL_SERVOS[Name], Plan.Poses.Hover[Name]))])), gripper: 1599 });
const TipHover = Api.mirrorDisplayPoint(Api.forwardKinematics(Api.currentAngles(ServosHover)).at(-1));
const Seen = { At: At1612, Object: Bottle, Reachability: Reach, Motions: 0 };
const PlanState = () => ({ Reach, Source: Bottle, At: At1612, Key: Api.GraspPlanKey(Home, 'up'), Note: null, Confirmed: false, Corridor: null });
const GraspAt = Servos => ({ GripperFraction: Api.rawToFraction(Servos.gripper, Servos.gripper.presentRaw), Closed: false, Held: null });
const Open = { Closed: false, Missed: false };
// The bottle measured at 16:41:12 with the arm at Home: the task's clean measurement (App.tsx BindTaskObject).
const CleanAtHome = () => Api.CleanMeasurementOf(Seen, PlanState(), HomeTip, Open);
// The task object as the app keeps it, with that clean measurement.
const TaskState = (Extra = {}) => ({ Label: Query.Name, Query, Intent: 'grasp', DetectedNow: false, Binding: null, Candidates: [], LastSeen: Seen,
  Reachability: null, Plan: PlanState(), Occluded: null, LastClean: CleanAtHome(), Pinned: false, ...Extra });
const Offer = (State, Tip, Now = At1642, Motions = 2, Options = Open) => Api.OfferLastPosition(State, Tip, { Now, Motions, ...Options });
const Debug = process.env.ShowLines ? (...Args) => console.log(...Args) : () => {};

// A reading taken with the arm over it at the hover point: its centre pulled 2.6 cm toward the fixed jaw (what the camera
// sees past the jaws), the same size: the plan lock keeps the plan and flags a corridor (the step becomes "reply ask").
const Toward = (() => {
  const Dx = Plan.Grasp.x - Bottle.x, Dy = Plan.Grasp.y - Bottle.y, Length = Math.hypot(Dx, Dy);
  return { ...Bottle, x: Number((Bottle.x + 2.6 * Dx / Length).toFixed(2)), y: Number((Bottle.y + 2.6 * Dy / Length).toFixed(2)), validFraction: 0.84 };
})();

Test('a clean measurement is one taken with the gripper away from it, the jaws open and no miss', () => {
  const Clean = CleanAtHome();
  Assert.ok(Clean, 'measured from Home: clean');
  Assert.equal(Clean.Object, Bottle);
  Assert.equal(Clean.Plan.Reach.Plan, Plan, 'the GRASP PLAN made from it goes with it');
  Assert.equal(Clean.Plan.Corridor, null);
  // With the arm at its hover point (over it), the jaws closed, or a close on nothing: not clean.
  Assert.equal(Api.CleanMeasurementOf(Seen, PlanState(), TipHover, Open), null);
  Assert.equal(Api.CleanMeasurementOf(Seen, PlanState(), HomeTip, { Closed: true, Missed: false }), null);
  Assert.equal(Api.CleanMeasurementOf(Seen, PlanState(), HomeTip, { Closed: false, Missed: true }), null);
  Assert.equal(Api.CleanMeasurementOf(Seen, { ...PlanState(), Missed: true }, HomeTip, Open), null);
  // A copy of the plan: later check-ins change the working plan in place, not this one.
  const State = PlanState(), Kept = Api.CleanMeasurementOf(Seen, State, HomeTip, Open);
  State.Note = 'changed'; State.Missed = true;
  Assert.equal(Kept.Plan.Note, null);
  Assert.equal(Kept.Plan.Missed, undefined);
});

Test('the field is offered when the arm hides it: where and when it was measured cleanly, how old, and the key to reply with', () => {
  // Hidden under the open jaws at 16:42:03 (not measured), and at the hover point: offered.
  for (const Tip of [Tip1642, TipHover]) {
    const Hidden = Api.JudgeArmOcclusion(Seen, null, Tip, { Plan, Closed: false, Missed: false, Now: At1642, Motions: 2 });
    Assert.ok(Hidden, 'the arm hides it');
    const Made = Offer(TaskState({ Occluded: Hidden }), Tip);
    Assert.ok(Made, 'offered');
    Assert.equal(Made.AgeS, 51);
    Assert.equal(Made.MotionsAgo, 2);
    Assert.deepEqual(Made.Stale, []);
    Assert.equal(Made.Working, true);
    const Line = Api.LastPositionLine('pill bottle', Made);
    Debug(`--- offer\n${Line}`);
    Assert.match(Line, /^LAST CLEAN POSITION of the pill bottle: measured with the gripper away from it at \d\d:\d\d:\d\d \(51 s and 2 motions ago\): centre X -1\.6, Y 32\.7, base Z -2\.7, top Z 5\.9, footprint about 3\.3 x 3\.0 cm, with the GRASP PLAN made from it\./);
    Assert.match(Line, /If you believe the pill bottle has not moved since, add "use_last_position": true to your reply \(beside task_status\): the app then uses this measurement and its GRASP PLAN instead of measuring it again, with no trip back to Home/);
    Assert.doesNotMatch(Line, /STALE/);
  }
  // Part-hidden: a reading taken with the arm over it replaced the working one; the offer says the line may rest on it.
  const Made = Offer(TaskState({ LastSeen: { ...Seen, Object: Toward, At: At1642 }, DetectedNow: true }), TipHover);
  Assert.equal(Made.Working, false);
  Assert.match(Api.LastPositionLine('pill bottle', Made), /This check-in's camera sees the arm in the way/);
  // The system prompt's rule, the same for any model.
  const Prompt = Api.AiPrompt('', true, true, 'Behind');
  Assert.ok(Prompt.includes(Api.LastPositionPromptRule));
  Assert.match(Prompt, /LAST POSITION: when the arm hides or part-hides the task object, the check-in may give its LAST CLEAN POSITION/);
  Assert.match(Api.LastPositionPromptRule, /never add it when no LAST CLEAN POSITION is given/);
  Assert.match(Api.LastPositionPromptRule, /It changes no check: the app and the bridge check every move exactly as before, and a failed grasp attempt still goes back to Home\./);
});

Test('the reply key is read from any model\'s reply: beside task_status, in motion_proposal, never when false or missing', () => {
  const Anchor = { ...Api.forwardKinematics(Api.currentAngles(Servos1642)).at(-1), wristPitch: Api.wristPitchFromAngles(Api.currentAngles(Servos1642)) };
  const Read = Text => Api.ParseResponse(Text, Anchor, Servos1642).useLastPosition;
  Assert.equal(Read('{"response_to_user":"keeping it","task_status":"continue","use_last_position":true,"motion_proposal":{"move_delta_cm":{"left":0,"farther":0,"up":-4}}}'), true);
  Assert.equal(Read('Sure.\n```json\n{"task_status":"continue","motion_proposal":{"move_delta_cm":{"left":0,"farther":0,"up":-4},"use_last_position":"true"}}\n```'), true);
  Assert.equal(Read('{"task_status":"continue","use_last_position":false,"motion_proposal":null}'), false);
  Assert.equal(Read('{"task_status":"continue","motion_proposal":null}'), false);
  Assert.equal(Read('no json at all'), false);
  Assert.equal(Api.ReadUseLastPosition({ use_last_position: 'no' }), false);
});

Test('using it keeps the clean measurement and its GRASP PLAN: no "reply ask", no Home, and the NEXT STEP goes on from it', () => {
  // The reading with the arm over it at the hover point: the plan lock keeps the plan but flags a corridor, "reply ask".
  const Verdict = Api.KeepOrReplan(PlanState(), Toward, TipHover, false, Api.GraspPlanKey(Home, 'up'), false);
  Assert.equal(Verdict.Keep, true);
  Assert.ok(Verdict.Corridor, `a corridor (${JSON.stringify(Verdict)})`);
  const State = TaskState({ DetectedNow: true, Binding: { Object: Toward, Source: 'query', DistanceCm: 2.6 }, Reachability: Reach,
    LastSeen: { At: At1642, Object: Toward, Reachability: Reach, Motions: 2 }, Plan: { ...PlanState(), Corridor: Verdict.Corridor, Note: Verdict.Note } });
  const Before = Api.TaskObjectLine(State, TipHover, GraspAt(ServosHover));
  Debug(`--- before\n${Before}`);
  Assert.match(Before, /NEXT STEP of the grasp: reply ask: the pill bottle may have moved into the gripper's way/);
  // Offered (the arm over where it was measured cleanly); the model replies "use_last_position": true.
  const Made = Offer(State, TipHover);
  Assert.ok(Made);
  const { Changed } = Api.ApplyLastPosition(State, Made, Toward, { Now: At1642, Motions: 2 });
  Assert.equal(Changed, true);
  Assert.equal(State.Pinned, true);
  Assert.equal(State.LastSeen.Object, Bottle, 'the clean measurement is the working one again');
  Assert.equal(State.Plan.Reach.Plan, Plan, 'with the GRASP PLAN made from it');
  Assert.equal(State.Plan.Corridor, null);
  Assert.match(State.Plan.Note, /you chose "use_last_position"/);
  Assert.equal(State.Occluded.Partial, Toward, 'this check-in\'s reading is not used');
  Assert.equal(State.DetectedNow, false);
  const After = Api.TaskObjectLine(State, TipHover, GraspAt(ServosHover));
  Debug(`--- after\n${After}`);
  Assert.match(After, /^TASK OBJECT "pill bottle": HIDDEN BY THE GRIPPER, not lost: measured only partly this check-in/);
  Assert.match(After, /Its last full measurement stands as its working measurement: centre X -1\.6, Y 32\.7/);
  Assert.match(After, new RegExp(`descend straight down to the GRASP POINT Z ${Plan.Grasp.z.toFixed(1)}, then close the gripper`));
  Assert.doesNotMatch(After, /reply ask: the pill bottle may have moved|go_home|back to Home/);
  // The prompt for the model's extra turn carries that line and its NEXT STEP.
  const Step = Api.PlannedStepOf(After, TipHover, Api.wristPitchFromAngles(Api.currentAngles(ServosHover)));
  const Guard = Api.BuildGraspGuard(Frame1642, State, false, Step);
  Assert.equal(Guard.Step, Step, 'the guard holds the moves near it to the clean plan\'s step');
  Assert.equal(Guard.Plan, Plan);
  const Prompt = Api.LastPositionPrompt('pill bottle', After, Api.NextStepReminder(Guard.Step, 'pill bottle'));
  Assert.match(Prompt, /^LAST POSITION: you chose "use_last_position": true\. The app now uses the pill bottle's last clean measurement and the GRASP PLAN made from it/);
  Assert.match(Prompt, /NEXT STEP TO COPY/);
  // That step, copied exactly, is checked as any reply is (snapped, validated against the guard) and passes.
  const Angles = Api.currentAngles(ServosHover);
  const Anchor = { ...Api.forwardKinematics(Angles).at(-1), wristPitch: Api.wristPitchFromAngles(Angles) };
  const Unreliable = Api.UnreliableMeasurements(Frame1642, State);
  const Parsed = Api.ParseResponse(`{"response_to_user":"","task_status":"continue","use_last_position":true,"motion_proposal":${Step.Json}}`, Anchor, ServosHover).motion;
  const Guarded = { ...Parsed, guard: Guard };
  const Snapped = Api.ApplySnap(Guarded, Api.SnapAiTarget(Api.SnapInput(Guarded, ServosHover, 'up', undefined, Unreliable)));
  const Check = Api.Validate(Snapped, 'up', ServosHover, Unreliable, undefined, { Object: Bottle, State: GraspAt(ServosHover), Plan }, Guard);
  Assert.equal(Check.possible, true, Check.issues.join(' | '));
  // Already the working one (hidden, not measured): nothing to take back, only kept.
  const Hidden = TaskState({ Occluded: Api.JudgeArmOcclusion(Seen, null, Tip1642, { Plan, Closed: false, Missed: false, Now: At1642, Motions: 2 }) });
  Assert.equal(Api.ApplyLastPosition(Hidden, Offer(Hidden, Tip1642), null, { Now: At1642, Motions: 2 }).Changed, false);
  Assert.equal(Hidden.Pinned, true);
  // Once chosen, the offer says it is in use.
  Assert.match(Api.LastPositionLine('pill bottle', Offer(Hidden, Tip1642)), /IN USE: you chose "use_last_position": true, so the app keeps this measurement/);
});

Test('kept while the arm stays over it: a later reading taken with the arm in the way is not used; released once the arm leaves', () => {
  const State = TaskState({ Pinned: true });
  // At the grasp point (as the descent left it), a reading 2.6 cm off: the clean one stands.
  const Grasp = { ...Plan.Grasp };
  const Hidden = Api.PinnedOcclusion(State, Toward, Grasp, { Closed: false, Missed: false, Now: At1642 + 9000, Motions: 3 });
  Assert.ok(Hidden);
  Assert.equal(Hidden.Partial, Toward);
  Assert.equal(Hidden.AgoS, 60);
  Assert.equal(Hidden.MotionsAgo, 3);
  Api.Restore(State, State.LastClean, Hidden);
  Assert.equal(State.LastSeen.Object, Bottle);
  Assert.equal(State.Plan.Reach.Plan, Plan);
  // The arm back at Home (the camera sees it cleanly again), the jaws closed on it, or a miss: no longer held.
  Assert.equal(Api.PinnedOcclusion(State, Toward, HomeTip, { Closed: false, Missed: false, Now: At1642, Motions: 3 }), null);
  Assert.equal(Api.PinnedOcclusion(State, Toward, Grasp, { Closed: true, Missed: false, Now: At1642, Motions: 3 }), null);
  Assert.equal(Api.PinnedOcclusion(State, Toward, Grasp, { Closed: false, Missed: true, Now: At1642, Motions: 3 }), null);
  Assert.equal(Api.PinnedOcclusion({ ...State, Pinned: false }, Toward, Grasp, { Closed: false, Missed: false, Now: At1642, Motions: 3 }), null, 'never chosen: never kept');
});

Test('guards: only with the arm over it, never after a close or a miss, only within the task that measured it; old or after a big move it is STALE but still offered', () => {
  // The arm away from it (the camera can measure it): not offered.
  Assert.equal(Offer(TaskState(), HomeTip), null);
  // The jaws closed (it may be in them), or closed on nothing.
  Assert.equal(Offer(TaskState(), Tip1642, At1642, 2, { Closed: true, Missed: false }), null);
  Assert.equal(Offer(TaskState(), Tip1642, At1642, 2, { Closed: false, Missed: true }), null);
  // A new task, or the re-home and the let-go, start with no clean measurement (App.tsx): nothing to offer.
  Assert.equal(Offer(TaskState({ LastClean: null }), Tip1642), null);
  Assert.equal(Offer(TaskState({ LastClean: undefined }), Tip1642), null);
  // TrackClean drops it once the jaws closed, after a miss, or while a failed attempt goes back to Home.
  Assert.equal(Api.TrackClean(CleanAtHome(), Tip1642, { Closed: true, Missed: false, Failed: false }), null);
  Assert.equal(Api.TrackClean(CleanAtHome(), Tip1642, { Closed: false, Missed: true, Failed: false }), null);
  Assert.equal(Api.TrackClean(CleanAtHome(), Tip1642, { Closed: false, Missed: false, Failed: true }), null);
  // The way from Home to over it is no big move; leaving and coming back after it got there is.
  let Clean = Api.TrackClean(CleanAtHome(), TipHover, { Closed: false, Missed: false, Failed: false });
  Assert.equal(Clean.Arrived, true);
  Assert.equal(Clean.BigMoveCm, 0);
  Assert.deepEqual(Offer(TaskState({ LastClean: Clean }), TipHover).Stale, []);
  Clean = Api.TrackClean(Clean, HomeTip, { Closed: false, Missed: false, Failed: false });
  Clean = Api.TrackClean(Clean, TipHover, { Closed: false, Missed: false, Failed: false });
  Assert.ok(Clean.BigMoveCm > Api.LastPositionRules.BigMoveCm, `${Clean.BigMoveCm}`);
  const Moved = Offer(TaskState({ LastClean: Clean }), TipHover);
  Assert.ok(Moved, 'still offered');
  Assert.match(Moved.Stale.join('; '), /the arm made a \d+ cm move since it first came over it/);
  Assert.match(Api.LastPositionLine('pill bottle', Moved), /STALE: the arm made a \d+ cm move since it first came over it\. Use it only if the image shows the pill bottle where it was\./);
  // Older than 60 s: stale, still offered.
  const Old = Offer(TaskState(), Tip1642, At1612 + 75000);
  Assert.ok(Old);
  Assert.deepEqual(Old.Stale, ['it was measured 75 s ago, more than 60 s']);
  Assert.match(Api.LastPositionLine('pill bottle', Old), /STALE: it was measured 75 s ago, more than 60 s\./);
});

Test('a miss still falls back to the retry: the jaws closed on nothing go back to Home, and the clean measurement is gone', () => {
  // The model chose the clean position; the arm descended and the jaws closed on nothing at the grasp point.
  const State = TaskState({ Pinned: true });
  const Tip = { x: Plan.Grasp.x, y: Plan.Grasp.y, z: Plan.Grasp.z + 0.2 };
  const Failure = Api.DetectGraspFailure({ Label: 'pill bottle', Plan, Tip, GripperFraction: 0.01, Closed: true, GraspHold: false, JawsMissed: true,
    Source: Bottle, Measured: null, Left: null, LastTarget: Tip, Engaged: true, AttemptMotions: 3 });
  Assert.equal(Failure?.Kind, 'closed_on_nothing');
  const Retry = Api.BeginRetreat({ ...Api.NewGraspRetry(), Engaged: true }, Failure, Bottle);
  Assert.equal(Retry.Phase, 'retreating');
  // App.tsx at that check-in: the clean measurement goes (a miss, a failed attempt), the pin with it, nothing is offered.
  Assert.equal(Api.TrackClean(State.LastClean, Tip, { Closed: true, Missed: true, Failed: Retry.Phase !== 'grasping' }), null);
  Assert.equal(Api.PinnedOcclusion(State, null, Tip, { Closed: true, Missed: true, Now: At1642, Motions: 4 }), null);
  Assert.equal(Offer(State, Tip, At1642, 4, { Closed: true, Missed: true }), null);
  // The retreat goes all the way back to Home as before.
  const Home_ = Api.NextRetreat({ ...Retry, RiseOffered: true }, Plan, { ...Tip, z: Plan.Hover.z }, { GripperFraction: 0.01, Closed: true });
  Assert.equal(Home_.Kind, 'home');
  Assert.match(Api.RetreatLine('pill bottle', Retry, Home_, Tip, { GripperFraction: 0.01, Closed: true }), /"motion_proposal":\{"go_home":true\}/);
});
