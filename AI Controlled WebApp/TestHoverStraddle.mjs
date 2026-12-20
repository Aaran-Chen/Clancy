import { build as Build } from 'esbuild';
import { readFileSync as ReadFile } from 'node:fs';
import { createRequire as CreateRequire } from 'node:module';
import { test as Test } from 'node:test';
import Assert from 'node:assert/strict';
import Path from 'node:path';
import { fileURLToPath as FilePath } from 'node:url';
import { Fixture } from './UiTestLib.mjs';

// 2026-12-03 09:05, "Pick up the crumpled paper and drop it into your own basket": the 6 cm paper ball near the desk's
// front edge (back end/TestFixtures/PaperBall-2026-12-03/Locate.json, that morning's /locate reply). Its GRASP PLAN was
// best effort, the jaws reaching 1.2 and 1.0 cm past the ball's centre (the app wants 1.5: "the jaws may not reach around
// it"). The arm stopped at the HOVER POINT 0.6 cm away from the ball, inside the steps' own tolerance (AlignAwayCm), but
// there the jaws reached under StraddleCloseCm around it, so the step was "reply ask": five asks in a row, each answered
// "go ahead" by Auto-approve, before the model descended by itself. A plan made with a short reach is not held to a
// longer one at the hover point.
const Root = Path.dirname(FilePath(import.meta.url));
const Output = await Build({ stdin: { contents: `export * from './AiMeasurements'; export * from './GraspPlan'; export { INITIAL_SERVOS } from './robotModel';`,
  resolveDir: Path.join(Root, 'src', 'lib'), loader: 'ts' }, bundle: true, platform: 'node', format: 'cjs', write: false, loader: { '.json': 'json' }, logLevel: 'silent' });
const Module = { exports: {} };
new Function('require', 'module', 'exports', Output.outputFiles[0].text)(CreateRequire(import.meta.url), Module, Module.exports);
const Api = Module.exports, Rules = Api.GraspRules;

const Now = Api.ReadLocateResponse(JSON.parse(ReadFile(Fixture('PaperBall-2026-12-03', 'Locate.json'), 'utf8')));
const Ball = Now.objects.find(Object_ => Object_.label === 'crumpled paper');
const Support = Api.TaskSupport(Ball, 'crumpled paper');
const Context = { Servos: structuredClone(Api.INITIAL_SERVOS), ElbowMode: 'up', ClearanceCm: 0.7, PushIn: true, WristPreset: 'auto', WristPresetBy: 'auto',
  ...(Support.Floor.Surface || Support.Floor.Solids?.length ? { Floor: Support.Floor } : {}) };
const Reach = Api.TaskObjectReachability(Ball, Context, { Others: Api.NeighbourObjects(Now.objects, Ball), Kind: 'crumpled paper', Label: 'crumpled paper' });
const Plan = Reach.Plan;
// The tip where the arm stopped: Away cm from the ball along the jaws' closing axis, a little under the hover height.
const Stopped = Away => ({ x: Plan.Hover.x - Away * Plan.JawAxis.x, y: Plan.Hover.y - Away * Plan.JawAxis.y, z: Plan.Hover.z - 0.8 });
const Step = (Made, Tip) => Api.NextPlannedGraspStep(Made, Tip, { GripperFraction: Made.OpenFraction, Closed: false, Held: { Point: Made.Hover, Pitch: Made.HoverPitch },
  RollRaw: Context.Servos.wrist_roll.presentRaw }, 'crumpled paper');

Test('the recorded ball plans best effort, its jaws short of the reach the app wants', () => {
  Assert.equal(Reach.Kind, 'graspable', Reach.Text);
  Assert.ok(Plan.Straddle, 'a straddled plan');
  Assert.ok(Math.min(Plan.Straddle.FixedCm, Plan.Straddle.MovingCm) < Rules.StraddleCm - 0.1, JSON.stringify(Plan.Straddle));
  Assert.ok(Plan.Warnings.some(Warning => /^the jaws may not reach around it/.test(Warning)), Plan.Warnings.join('; '));
});

Test('stopped 0.6 cm short at the hover point, the step is the descent, not a question', () => {
  const Tip = Stopped(0.6);
  Assert.ok(Api.StraddleAtTip(Plan, Tip) < Rules.StraddleCloseCm, 'the jaws reach under StraddleCloseCm around it there: what made the step "reply ask"');
  const Next = Step(Plan, Tip);
  Assert.doesNotMatch(Next, /reply ask/);
  Assert.match(Next, /descend straight down to the GRASP POINT/);
  // At the hover point itself: the descent, as before.
  Assert.match(Step(Plan, { ...Plan.Hover }), /descend straight down to the GRASP POINT/);
  // Farther off than the steps' own tolerance: still not a descent from there.
  Assert.doesNotMatch(Step(Plan, Stopped(Rules.AlignAwayCm + 0.5)), /descend straight down to the GRASP POINT/);
});

Test('a plan made with the full reach is still held to it at the hover point', () => {
  const Full = { ...Plan, Straddle: { ...Plan.Straddle, FixedCm: Rules.StraddleCm + 0.5, MovingCm: Rules.StraddleCm + 0.5 } };
  const Next = Step(Full, Stopped(0.6));
  Assert.doesNotMatch(Next, /descend straight down to the GRASP POINT/);
  Assert.match(Next, /reply ask|go to the hover point aimed/);
});
