import { build as Build } from 'esbuild';
import { readFileSync as ReadFile } from 'node:fs';
import { createRequire as CreateRequire } from 'node:module';
import { test as Test } from 'node:test';
import Assert from 'node:assert/strict';
import Path from 'node:path';
import { fileURLToPath as FilePath } from 'node:url';

// RE-HOME AND RE-MEASURE AFTER A FAILED GRASP ATTEMPT (src/lib/GraspRetry.ts, and App.tsx's "go_home" proposal).
// 2026-11-13 14:45-14:48 "grabe the tube thing" (back end/captures/2026-11-13/recording/ai.jsonl, route_timing.jsonl and the
// depth camera's video): the camera put the hollow black tube at X -2.1, Y 36.4 (its far rim; it stood at X -2.2, Y 33.6 by
// its rim in the same depth frame), the GRASP PLAN put the fixed jaw at X -6.5, Y 40.8, the tip stopped 0.3 cm from it, and
// the close shoved the tube 3 cm aside and closed on nothing (gripper raw 602 of a commanded 595, no grasp hold). The steps
// rose 1 cm, opened the jaws there and planned again from a reading taken with the open gripper over the tube: the second
// close missed the same way. Aaran: "if it overshoots or just messes up on the first grab, it will go full all the way back
// to home so it can actually correctly remeasure the object." Replayed from the logged measurement, tips and gripper raws,
// on the planner's own plan for that measurement with the logged plan's points. No bridge, no hardware, no capture files.
const Root = Path.dirname(FilePath(import.meta.url));
const Bundle = await Build({ stdin: { contents: ReadFile(Path.join(Root, 'src/App.tsx'), 'utf8')
  + '\nexport { parseAiResponse as ParseResponse, validateAiMotionProposal as Validate, HOME_MODEL_TARGET_CM as HomeTarget };'
  + '\nexport * from "./lib/GraspRetry";'
  + '\nexport { GraspRules, NeighbourObjects } from "./lib/GraspPlan";'
  + '\nexport { ClosedOnNothing, HeldFraction, NextStepOf, NoteGripperMove, PlannedStepOf, TaskObjectReachability } from "./lib/AiMeasurements";'
  + '\nexport { StepNeedsModel } from "./lib/AppPlannedSteps";'
  + '\nexport { PartlyMeasured } from "./lib/ArmOcclusion";'
  + '\nexport { INITIAL_SERVOS, HOME_RAW } from "./lib/robotModel";',
  resolveDir: Path.join(Root, 'src'), loader: 'tsx' }, bundle: true, platform: 'node', format: 'cjs', write: false, loader: { '.css': 'empty' }, logLevel: 'error' });
globalThis.window ??= { location: { hostname: 'localhost' } };
const Module = { exports: {} };
new Function('require', 'module', 'exports', Bundle.outputFiles[0].text)(CreateRequire(import.meta.url), Module, Module.exports);
const Api = Module.exports, Rules = Api.GraspRetryRules;

const Snapshot = Raw => { const Servos = structuredClone(Api.INITIAL_SERVOS);
  for (const [Name, Value] of Object.entries(Raw)) Object.assign(Servos[Name], { presentRaw: Value, targetRaw: Value, guiAngleRaw: null }); return Servos; };
const Obj = (label, x, y, z, topZ, sizeCm, supportZMeasured, validFraction, Extra = {}) => ({ label, x, y, z, topZ, heightCm: topZ - z, sizeCm,
  depthMeasured: true, extrapolated: false, unstable: false, supportMeasured: true, supportZMeasured, validFraction, supportBranch: 'desk',
  taskMatch: false, taskQueryOnly: false, refined: false, outsideCalibrationCm: 0, armFraction: 0, ...Extra });
// The 14:45:45 /locate frame from Home (the objects near the arm) and the servos at Home (route_timing 14:46:12 start_raw).
const Tube = Obj('black cup', -2.13, 36.35, -3.45, 2.89, [6.4, 3.2], -3.45, 0.736, { taskMatch: true, outsideCalibrationCm: 0.8 });
const Frame = [Tube, Obj('orange cloth', 13.64, 12.85, -9.35, -4.71, [12.8, 7.8], -9.64, 0.896, { supportBranch: 'bin', outsideCalibrationCm: 6.8 }),
  Obj('white controller', -8.03, 18.69, -9.07, -3.1, [12.8, 7.4], -8.93, 0.778, { supportBranch: 'bin', outsideCalibrationCm: 9.7 })];
const HomeRaw = { shoulder_pan: 3474, shoulder_lift: 3200, elbow_flex: 2687, wrist_flex: 854, wrist_roll: 1529, gripper: 704 };
const Home = Snapshot(HomeRaw);
// The arm after the close and the lift (route_timing 14:46:45 end).
const Lifted = Snapshot({ shoulder_pan: 3313, shoulder_lift: 815, elbow_flex: 1019, wrist_flex: 1057, wrist_roll: 1525, gripper: 602 });
const Reach = Api.TaskObjectReachability(Tube, { Servos: Home, ElbowMode: 'up', ClearanceCm: 0.7 },
  { Others: Api.NeighbourObjects(Frame, Tube), Kind: 'tube thing', Label: 'tube thing' });
// The planner's plan for that measurement (its prism, width and closing) with the logged plan's points (grasp_plan 14:45:55:
// grasp X -6.5, Y 40.8, Z -0.8, hover Z 5.9, wrist -37.9). Its jaw axis is not logged: the one that puts the fixed finger the
// logged 4.97 cm beside the measured centre and 3.73 cm past it (straddle_cm), jaws closing toward +X.
const PlanAt = (Grasp, HoverZ, Pitch) => ({ ...Reach.Plan, Grasp, Hover: { ...Grasp, z: HoverZ }, Pitch, HoverPitch: Pitch, JawAxis: { x: 0.989, y: -0.15 } });
const TubePlan = PlanAt({ x: -6.5, y: 40.8, z: -0.8 }, 5.9, -37.9);
const Signals = (Extra = {}) => ({ Label: 'tube thing', Plan: TubePlan, Tip: { x: -6.8, y: 40.9, z: 6.3 }, GripperFraction: 0.8, Closed: false, GraspHold: false,
  JawsMissed: false, Source: { x: Tube.x, y: Tube.y }, Measured: null, Left: null, LastTarget: null, Engaged: false, AttemptMotions: 1, ...Extra });
const Kind = Extra => Api.DetectGraspFailure(Signals(Extra))?.Kind ?? null;
const Grasp = (GripperFraction, Closed) => ({ GripperFraction, Closed, Held: null, RollRaw: 1529 });
const HomeReply = '{"response_to_user":"","task_status":"continue","motion_proposal":{"go_home":true}}';

Test('the planner plans the logged measurement as a round object the open jaws take, with no side entry', () => {
  Assert.equal(Reach.Kind, 'graspable', Reach.Text);
  Assert.equal(Reach.Plan.Approach, undefined);
  Assert.ok(Reach.Plan.WidthAcrossCm >= 6 && Reach.Plan.Prism.TopZ === 2.89, `${Reach.Plan.WidthAcrossCm} ${Reach.Plan.Prism.TopZ}`);
});

Test('closed on nothing: the jaws closed all the way at the grasp point, or anywhere with no grasp hold; a hold, a narrow object and a side entry are not judged', () => {
  const Closed = { Closed: true, GripperFraction: 0.005, Tip: { x: -6.6, y: 40.6, z: 4.1 } };
  Assert.equal(Kind({ ...Closed, JawsMissed: true }), 'closed_on_nothing');
  Assert.match(Api.DetectGraspFailure(Signals({ ...Closed, JawsMissed: true })).Text, /closed all the way on nothing at the GRASP PLAN's grasp point/);
  // Closed somewhere else (not where the plan's close is offered): the gripper reading alone says they hold nothing.
  Assert.equal(Kind(Closed), 'closed_on_nothing');
  Assert.match(Api.DetectGraspFailure(Signals(Closed)).Text, /never stopped on the tube thing: they hold nothing/);
  // The jaws stopped on something: the bridge's grasp hold, or the reading (HeldFraction and up).
  Assert.equal(Kind({ ...Closed, GraspHold: true }), null);
  Assert.equal(Kind({ ...Closed, GripperFraction: Api.HeldFraction + 0.05 }), null);
  // A narrow object leaves the jaws that closed too: the steps lift 3 cm and look.
  Assert.equal(Kind({ ...Closed, Plan: { ...TubePlan, WidthAcrossCm: 1.0 } }), null);
  // A side entry (a confined space) keeps its own steps, and without a plan nothing is judged.
  Assert.equal(Kind({ ...Closed, JawsMissed: true, Plan: { ...TubePlan, Approach: { Kind: 'side', Pregrasp: TubePlan.Hover, Release: TubePlan.Hover, Retreat: TubePlan.Hover, Pitch: 0 } } }), null);
  Assert.equal(Kind({ ...Closed, JawsMissed: true, Plan: null }), null);
  // A miss that pushed it says so: a full reading 3 cm or more from the plan's measurement.
  Assert.match(Api.DetectGraspFailure(Signals({ ...Closed, JawsMissed: true, Measured: { x: 1.4, y: 36.0, Partial: false, Near: true } })).Text, /3\.5 cm from where the GRASP PLAN had it \(the close pushed it\)/);
});

Test('the lift shows no object: the jaws hold something and the arm lifted, but the object is still measured where it stood', () => {
  const Held = { Closed: true, GripperFraction: 0.3, GraspHold: true, Left: { x: -2.0, y: 36.2 } };
  Assert.equal(Kind({ ...Held, Tip: { x: -6.5, y: 40.8, z: -0.8 + Api.GraspRules.LiftCm - 0.8 } }), 'lift_empty');
  // Not lifted yet, or not measured where it stood (it is in the jaws): the grasp goes on.
  Assert.equal(Kind({ ...Held, Tip: { x: -6.5, y: 40.8, z: 1.5 } }), null);
  Assert.equal(Kind({ ...Held, Left: null, Tip: { x: -6.5, y: 40.8, z: 4.6 } }), null);
});

Test('the object moved: pushed once the gripper went down beside it; not the wander of a reading under the gripper, a partial one, or a move before the approach', () => {
  const Low = { Engaged: true, Tip: { x: -6.3, y: 40.9, z: -0.6 } };
  Assert.equal(Kind({ ...Low, Measured: { x: 1.4, y: 36.0, Partial: false, Near: true } }), 'object_moved');
  // 14:46:17: read 1.83 cm off with the gripper over it and nothing touched.
  Assert.equal(Kind({ ...Low, Measured: { x: -0.32, y: 36.08, Partial: false, Near: true } }), null);
  // The same 1.83 cm read clear of the gripper is a move.
  Assert.equal(Kind({ ...Low, Measured: { x: -0.32, y: 36.08, Partial: false, Near: false } }), 'object_moved');
  Assert.equal(Kind({ ...Low, Measured: { x: 1.4, y: 36.0, Partial: true, Near: true } }), null);
  Assert.equal(Kind({ ...Low, Engaged: false, Measured: { x: 1.4, y: 36.0, Partial: false, Near: false } }), null);
});

Test('overshoot: after the descent the tip stopped past the GRASP POINT toward the object, or 2 cm from it; the recorded descent (0.3 cm) did not', () => {
  const Down = { LastTarget: { x: -6.47, y: 40.8, z: -0.78 }, Engaged: true };
  // 14:46:24: the tip stopped at X -6.3, Y 40.9, Z -0.6, 0.3 cm from the descent's target.
  Assert.equal(Kind({ ...Down, Tip: { x: -6.3, y: 40.9, z: -0.6 } }), null);
  const Toward = Api.DetectGraspFailure(Signals({ ...Down, Tip: { x: -6.5 + 1.2 * 0.989, y: 40.8 - 1.2 * 0.15, z: -0.6 } }));
  Assert.equal(Toward?.Kind, 'overshoot');
  Assert.match(Toward.Text, /1\.2 cm past the GRASP POINT toward the tube thing/);
  // 2.4 cm along the fingers (across the jaws), past where the plan put the tip.
  const Past = Api.DetectGraspFailure(Signals({ ...Down, Tip: { x: -6.5 + 2.4 * 0.15, y: 40.8 + 2.4 * 0.989, z: -0.6 } }));
  Assert.equal(Past?.Kind, 'overshoot');
  Assert.match(Past.Text, /the descent missed the GRASP POINT: the tip stopped 2\.4 cm from it \(0\.0 cm (toward|away from) the tube thing, 2\.4 cm across the jaws\)/);
  // Within the steps' own alignment (1.5 cm away from it): no overshoot.
  Assert.equal(Kind({ ...Down, Tip: { x: -6.5 - 1.4 * 0.989, y: 40.8 + 1.4 * 0.15, z: -0.6 } }), null);
  // Off the grasp point by as much at the hover point, before any descent: the steps' own hover correction, not a failed attempt.
  Assert.equal(Kind({ LastTarget: TubePlan.Hover, Tip: { x: -6.5 + 2.4 * 0.15, y: 40.8 + 2.4 * 0.989, z: 5.5 } }), null);
});

Test('no progress: six motions in an attempt without reaching the close', () => {
  Assert.equal(Kind({ AttemptMotions: Rules.AttemptMotions - 1 }), null);
  Assert.equal(Kind({ AttemptMotions: Rules.AttemptMotions }), 'no_progress');
  // After the close the attempt is judged by what the jaws hold.
  Assert.equal(Kind({ AttemptMotions: 9, Closed: true, GripperFraction: 0.3, GraspHold: true }), null);
});

Test('the retreat: rise straight up clear of it (offered once), then Home; each a NEXT STEP the app runs without the model', () => {
  const Failure = Api.DetectGraspFailure(Signals({ Closed: true, GripperFraction: 0.005, JawsMissed: true, Tip: { x: -6.6, y: 40.6, z: 4.1 } }));
  let Retry = Api.BeginRetreat(Api.NewGraspRetry(), Failure, Tube);
  Assert.deepEqual([Retry.Phase, Retry.Rehomes, Retry.Failures.length, Retry.Hint], ['retreating', 0, 1, Tube]);
  const Tip = { x: -6.6, y: 40.6, z: 4.1 }, Jaws = Grasp(0.005, true);
  const Rise = Api.NextRetreat(Retry, TubePlan, Tip, Jaws);
  Assert.equal(Rise.Kind, 'rise');
  Assert.ok(Math.abs(Rise.UpCm - 1.8) < 1e-9 && Math.abs(Rise.ToZ - 5.9) < 1e-9, JSON.stringify(Rise));
  const Line = Api.RetreatLine('tube thing', Retry, Rise, Tip, Jaws);
  Assert.match(Line, /^TASK OBJECT "tube thing": GRASP ATTEMPT 1 FAILED: the jaws closed all the way on nothing/);
  Assert.match(Line, /all the way back to Home,\s+measures the tube thing again from there with a new camera frame and makes a new GRASP PLAN \(re-home retry 1 of 2\)/);
  const Step = Api.PlannedStepOf(Line, Tip, -39.7);
  Assert.equal(Step.Json, '{"move_delta_cm":{"left":0,"farther":0,"up":1.8}}');
  Assert.ok(Math.abs(Step.Target.z - 5.9) < 1e-9 && Step.Target.x === Tip.x && Step.Target.y === Tip.y);
  Assert.equal(Api.StepNeedsModel(Step.Text, Step.Json), null);
  // The rise is offered once: Home follows from wherever it left the tip (it stopped 1 cm short at 14:46:58), and from above the hover height at once.
  Retry = Api.RiseOffered(Retry);
  Assert.deepEqual(Api.NextRetreat(Retry, TubePlan, Tip, Jaws), { Kind: 'home' });
  Assert.deepEqual(Api.NextRetreat(Api.BeginRetreat(Api.NewGraspRetry(), Failure, Tube), TubePlan, { x: -6.7, y: 40.4, z: 5.0 }, Jaws), { Kind: 'home' });
  // Far from it (beyond 6 cm across the desk) there is nothing to rise clear of.
  Assert.deepEqual(Api.NextRetreat(Api.BeginRetreat(Api.NewGraspRetry(), Failure, Tube), TubePlan, { x: -15.1, y: 22.4, z: 3.0 }, Jaws), { Kind: 'home' });
  const HomeLine = Api.RetreatLine('tube thing', Retry, { Kind: 'home' }, { x: -6.7, y: 40.4, z: 5.0 }, Jaws);
  const HomeStep = Api.PlannedStepOf(HomeLine, { x: -6.7, y: 40.4, z: 5.0 }, -41.4);
  Assert.equal(HomeStep.Json, Api.HomeJson);
  Assert.equal(HomeStep.Target, null);
  Assert.equal(Api.StepNeedsModel(HomeStep.Text, HomeStep.Json), null);
  Assert.match(Api.RetryStepReply('tube thing', Retry, { Kind: 'home' }), /Grasp attempt 1 failed: .* The app's recovery step \(re-home retry 1 of 2; the AI was not asked\): go all the way back to Home/);
});

Test('"go_home" is read as a Home proposal (every joint to its saved Home), sent only when the NEXT STEP gave it', () => {
  const Motion = Api.ParseResponse(HomeReply, Api.HomeTarget, Lifted).motion;
  Assert.equal(Motion.home, true);
  Assert.equal(Motion.hasTargetMotion, false);
  Assert.deepEqual(Motion.servoTargets, Object.keys(Api.HOME_RAW).map(name => ({ name, targetRaw: Api.HOME_RAW[name] })));
  // The model's own go_home is refused; the retreat's step is sent (the bridge certifies Home's route, as for the Home button).
  const Own = Api.Validate(Motion, 'up', Lifted);
  Assert.deepEqual([Own.possible, Own.issues], [false, [Api.HomeNotOfferedIssue]]);
  const Offered = Api.Validate({ ...Motion, homeStep: true }, 'up', Lifted);
  Assert.deepEqual([Offered.possible, Offered.issues, Offered.warnings], [true, [], []]);
  // With the arm standing at Home there is nothing to send.
  Assert.equal(Api.ParseResponse(HomeReply, Api.HomeTarget, Snapshot(Api.HOME_RAW)).motion, null);
});

Test('at Home: the arm is there within 60 steps a joint (the gripper aside), and only a frame taken after it stopped is measured', () => {
  Assert.equal(Api.IsAtHome(Api.HOME_RAW, Api.HOME_RAW), true);
  Assert.equal(Api.IsAtHome({ ...Api.HOME_RAW, shoulder_pan: Api.HOME_RAW.shoulder_pan + 40, gripper: 1715 }, Api.HOME_RAW), true);
  Assert.equal(Api.IsAtHome({ ...Api.HOME_RAW, elbow_flex: Api.HOME_RAW.elbow_flex - 100 }, Api.HOME_RAW), false);
  Assert.equal(Api.IsAtHome(Object.fromEntries(Object.keys(Api.HOME_RAW).map(Name => [Name, Lifted[Name].presentRaw])), Api.HOME_RAW), false);
  // The depth frame on screen when the arm stopped was 3546400: that one and the next are not used.
  Assert.equal(Api.FreshFrame(3546400, 3546400, 0), 'wait');
  Assert.equal(Api.FreshFrame(3546400, 3546400, 400), 'wait');
  Assert.equal(Api.FreshFrame(3546401, 3546400, 400), 'wait');
  Assert.equal(Api.FreshFrame(3546402, 3546400, 100), 'wait');
  Assert.equal(Api.FreshFrame(3546402, 3546400, 400), 'ready');
  // A stalled camera stops the task instead of measuring the old frame.
  Assert.equal(Api.FreshFrame(3546400, 3546400, Rules.FreshWaitMs), 'timeout');
  Assert.equal(Api.FreshFrame(null, 3546400, Rules.FreshWaitMs), 'timeout');
  // The webcam has no frame numbers: it waits out the settle time.
  Assert.equal(Api.FreshFrame(null, null, 100), 'wait');
  Assert.equal(Api.FreshFrame(null, null, 400), 'ready');
});

Test('two re-home retries, then the task stops and says what failed each time', () => {
  const Fail = Text => ({ Kind: 'closed_on_nothing', Text });
  let Retry = Api.NewGraspRetry();
  for (const [Index, Text] of ['first miss', 'second miss'].entries()) {
    Assert.equal(Api.RetriesUsed(Retry), false);
    Retry = Api.BeginRetreat(Retry, Fail(Text), Tube);
    // Home counts as a retry only once it is sent, and only from the retreat.
    Retry = Api.HomeSent(Retry);
    Assert.deepEqual([Retry.Phase, Retry.Rehomes], ['homing', Index + 1]);
    Assert.equal(Api.HomeSent(Retry), Retry);
    Retry = Api.HomeReached(Retry, 5 * (Index + 1));
    Assert.deepEqual([Retry.Phase, Retry.Engaged, Retry.AttemptStart, Retry.RiseOffered, Retry.Remeasured], ['grasping', false, 5 * (Index + 1), false, true]);
    const Note = Api.RetryNote('tube thing', Retry);
    Assert.match(Note, new RegExp(`^GRASP RETRY ${Index + 1} of 2: grasp attempt ${Index + 1} failed \\(${Text}\\)\\. The arm went all the way back to Home`));
    Assert.match(Note, /every earlier measurement and GRASP PLAN of it is discarded/);
    Assert.equal(/This is the last retry/.test(Note), Index === 1);
    // Said once.
    Retry = Api.RemeasureTold(Retry);
    Assert.equal(Api.RetryNote('tube thing', Retry), null);
  }
  Assert.equal(Api.RetriesUsed(Retry), true);
  const Stop = Api.RetryStop('tube thing', Retry, Fail('third miss'));
  Assert.match(Stop.Reason, /^the grasp of the tube thing failed 3 times, the last 2 after going back to Home and measuring it again \(the limit is 2 re-home retries\): attempt 1: first miss; attempt 2: second miss; attempt 3: third miss\.$/);
  Assert.match(Stop.Advice, /send the task again/);
});

Test('the retreats\' own motions come on top of the task\'s motion limit, and a Home the bridge refused uses no retry', () => {
  let Retry = Api.BeginRetreat(Api.NewGraspRetry(), { Kind: 'closed_on_nothing', Text: 'miss' }, Tube);
  Assert.equal(Api.TaskMotionLimit(Retry, 14), 14);
  // The rise on the card is never the task's last motion, and once approved it is not counted.
  Assert.equal(Api.TaskMotionLimit(Retry, 14, true), 15);
  Retry = Api.RecoveryApproved(Api.RiseOffered(Retry));
  Retry = Api.HomeSent(Api.RecoveryApproved(Retry));
  Assert.deepEqual([Retry.Phase, Retry.Rehomes, Retry.RecoveryMotions, Api.TaskMotionLimit(Retry, 14)], ['homing', 1, 2, 16]);
  // The bridge refused Home: nothing moved, so the retry is not used and Home is offered again.
  const Refused = Api.HomeRefused(Retry);
  Assert.deepEqual([Refused.Phase, Refused.Rehomes, Refused.RecoveryMotions], ['retreating', 0, 1]);
  Assert.deepEqual(Api.NextRetreat(Refused, TubePlan, { x: -6.7, y: 40.4, z: 5.0 }, Grasp(0.005, true)), { Kind: 'home' });
  Assert.equal(Api.HomeRefused(Api.NewGraspRetry()).Phase, 'grasping');
  // A new attempt keeps the count: three attempts of 3 motions and two retreats of 2 fit in 14 + 4.
  Assert.equal(Api.TaskMotionLimit(Api.HomeReached(Retry, 5), 14), 16);
});

Test('an attempt is engaged once the tip is low beside the object or a close was approved', () => {
  const New = Api.NewGraspRetry();
  Assert.equal(Api.NoteAttempt(New, TubePlan, { x: -6.8, y: 40.9, z: 6.3 }, false).Engaged, false);
  Assert.equal(Api.NoteAttempt(New, TubePlan, { x: -15.1, y: 22.4, z: 3.0 }, false).Engaged, false);
  Assert.equal(Api.NoteAttempt(New, TubePlan, { x: -6.3, y: 40.9, z: -0.6 }, false).Engaged, true);
  Assert.equal(Api.NoteAttempt(New, TubePlan, { x: -6.6, y: 40.6, z: 4.1 }, true).Engaged, true);
  Assert.equal(Api.NoteAttempt(New, null, { x: -6.3, y: 40.9, z: -0.6 }, true).Engaged, false);
});

Test('once the jaws held it through the lift the grasp succeeded: carrying it off and letting it go is no failed attempt', () => {
  const New = Api.NewGraspRetry(), Up = { x: -6.5, y: 40.8, z: -0.8 + Api.GraspRules.LiftCm - 0.8 };
  // Closed and holding, but not lifted yet, or still measured where it stood: not yet.
  Assert.equal(Api.NoteAttempt(New, TubePlan, { x: -6.5, y: 40.8, z: -0.6 }, true, true, false).Succeeded, false);
  Assert.equal(Api.NoteAttempt(New, TubePlan, Up, true, true, true).Succeeded, false);
  Assert.equal(Api.NoteAttempt(New, TubePlan, Up, true, false, false).Succeeded, false);
  const Held = Api.NoteAttempt(New, TubePlan, Up, true, true, false);
  Assert.deepEqual([Held.Engaged, Held.Succeeded], [true, true]);
  // Later in the task it is let go in the basket: open jaws, the object measured 25 cm from where the plan had it, ten motions in.
  const Released = { Succeeded: true, Engaged: true, AttemptMotions: 10, Tip: { x: 10, y: 16, z: 8 }, Measured: { x: 12, y: 14, Partial: false, Near: false } };
  Assert.equal(Kind(Released), null);
  Assert.equal(Kind({ ...Released, Succeeded: false }), 'object_moved');
  // It stays succeeded for the rest of the attempt, and a new attempt after a re-home starts over.
  Assert.equal(Api.NoteAttempt(Held, TubePlan, { x: 10, y: 16, z: 8 }, false).Succeeded, true);
  Assert.equal(Api.HomeReached(Api.HomeSent(Api.BeginRetreat(Held, { Kind: 'lift_empty', Text: 'x' }, null)), 4).Succeeded, false);
});

Test('2026-11-13 14:45 the tube: the first close on nothing goes back to Home and is measured again (it opened the jaws beside it and planned again from there)', () => {
  let Retry = Api.NewGraspRetry();
  const Motions = { Hover: 1, Descent: 2, Close: 3 };
  // 14:46:17, after the hover: gripper 80% open over it, read at X -0.3, Y 36.1 (5.6 x 2.9): nothing failed.
  let Tip = { x: -6.8, y: 40.9, z: 6.3 };
  Retry = Api.NoteAttempt(Retry, TubePlan, Tip, false);
  const Over = Obj('black cup', -0.32, 36.08, -3.33, 2.62, [5.6, 2.9], -3.44, 0.621);
  Assert.equal(Api.DetectGraspFailure(Signals({ Tip, Engaged: Retry.Engaged, AttemptMotions: Motions.Hover, LastTarget: TubePlan.Hover,
    Measured: { x: Over.x, y: Over.y, Partial: Api.PartlyMeasured(Over, Tube), Near: true } })), null);
  // 14:46:29, after the descent: the tip 0.3 cm from the GRASP POINT, the tube not measured (the arm hides it): nothing failed yet.
  Tip = { x: -6.3, y: 40.9, z: -0.6 };
  Retry = Api.NoteAttempt(Retry, TubePlan, Tip, false);
  Assert.equal(Retry.Engaged, true);
  Assert.equal(Api.DetectGraspFailure(Signals({ Tip, Engaged: true, AttemptMotions: Motions.Descent, LastTarget: { x: -6.4711, y: 40.8038, z: -0.7754 } })), null);
  // 14:46:37 the close was approved with the tip at the grasp point; 14:46:45 the jaws read raw 602 of a commanded 595 (0.5% open
  // of the 595 to 1995 range), with no grasp hold from the bridge, and the lift left the tip at Z 4.1.
  const Closed = Api.NoteGripperMove(0.8, 0, false, null, { x: -6.3, y: 40.8, z: -0.8 }, TubePlan);
  Tip = { x: -6.6, y: 40.6, z: 4.1 };
  const Fraction = (602 - 595) / (1995 - 595), Jaws = Grasp(Fraction, Closed.Closed);
  const JawsMissed = Api.ClosedOnNothing(Jaws, TubePlan, Tip, Closed.Close);
  Assert.equal(JawsMissed, true);
  // 14:46:50: read at X 1.7, Y 34.9 (5.6 x 6.5), 4.1 cm from the plan's measurement, with the closed gripper beside it.
  const After = Obj('black cup', 1.73, 34.92, -3.78, 2.29, [5.6, 6.5], -3.58, 0.674);
  const Failure = Api.DetectGraspFailure(Signals({ Tip, GripperFraction: Fraction, Closed: true, GraspHold: false, JawsMissed, Engaged: true, AttemptMotions: Motions.Close,
    LastTarget: { x: -6.336, y: 40.8304, z: 5.2124 }, Measured: { x: After.x, y: After.y, Partial: Api.PartlyMeasured(After, Tube), Near: true } }));
  Assert.equal(Failure?.Kind, 'closed_on_nothing');
  Assert.equal(Api.RetriesUsed(Retry), false);
  // The retreat: the rise the recording made too (1.9 cm then, to the hover height), and then Home, where it opened the gripper instead.
  Retry = Api.BeginRetreat(Retry, Failure, After);
  const Rise = Api.NextRetreat(Retry, TubePlan, Tip, Jaws);
  Assert.deepEqual([Rise.Kind, Number(Rise.UpCm.toFixed(1))], ['rise', 1.8]);
  Retry = Api.RiseOffered(Retry);
  // 14:46:58: the rise stopped at Z 5.0, 1 cm short.
  Tip = { x: -6.7, y: 40.4, z: 5.0 };
  const Next = Api.NextRetreat(Retry, TubePlan, Tip, Jaws);
  Assert.deepEqual(Next, { Kind: 'home' });
  const Step = Api.PlannedStepOf(Api.RetreatLine('tube thing', Retry, Next, Tip, Jaws), Tip, -41.4);
  const Motion = Api.ParseResponse(`{"response_to_user":"","task_status":"continue","motion_proposal":${Step.Json}}`, Api.HomeTarget, Lifted).motion;
  Assert.equal(Api.Validate({ ...Motion, homeStep: true }, 'up', Lifted).possible, true);
  Retry = Api.HomeReached(Api.HomeSent(Retry), 5);
  Assert.deepEqual([Retry.Phase, Retry.Rehomes, Retry.Engaged, Retry.Remeasured, Retry.Hint], ['grasping', 1, false, true, After]);
  Assert.match(Api.RetryNote('tube thing', Retry), /^GRASP RETRY 1 of 2: grasp attempt 1 failed \(the jaws closed all the way on nothing at the GRASP PLAN's grasp point\)/);
  // 14:48:26, the recording's second close (its plan made at 14:47:21 from the reading under the open gripper: grasp X -3.0,
  // Y 39.8, Z -1.2) missed the same way (raw 603): with the retry it is attempt 2, and goes back to Home once more.
  const Second = PlanAt({ x: -3.0, y: 39.8, z: -1.2 }, 5.4, -36.9);
  const Close2 = Api.NoteGripperMove(0.8, 0, false, null, { x: -3.0, y: 39.9, z: -1.0 }, Second);
  const Jaws2 = Grasp((603 - 595) / 1400, true), Tip2 = { x: -3.4, y: 39.7, z: 3.8 };
  const Failure2 = Api.DetectGraspFailure(Signals({ Plan: Second, Source: { x: 0.97, y: 34.91 }, Tip: Tip2, GripperFraction: Jaws2.GripperFraction, Closed: true,
    JawsMissed: Api.ClosedOnNothing(Jaws2, Second, Tip2, Close2.Close), Engaged: true, AttemptMotions: 3 }));
  Assert.equal(Failure2?.Kind, 'closed_on_nothing');
  Retry = Api.HomeReached(Api.HomeSent(Api.BeginRetreat(Api.RemeasureTold(Retry), Failure2, null)), 10);
  Assert.deepEqual([Retry.Rehomes, Retry.Failures.length, Api.RetriesUsed(Retry)], [2, 2, true]);
  // A third miss stops the task.
  Assert.match(Api.RetryStop('tube thing', Retry, Failure2).Reason, /failed 3 times/);
});
