import { build as Build } from 'esbuild';
import { readFileSync as ReadFile } from 'node:fs';
import { createRequire as CreateRequire } from 'node:module';
import { test as Test } from 'node:test';
import Assert from 'node:assert/strict';
import Path from 'node:path';
import { fileURLToPath as FilePath } from 'node:url';
import { Fixture } from './UiTestLib.mjs';

// THE SOFT CLOSE (Aaran 2026-12-03, variable grasp tightness): a soft or crushable object is closed on partway (about
// 30% open, further where the jaws would be wider there than the object), a rigid one fully as before; and the jaws
// holding something they stopped on (the bridge's grasp hold) are not read as "closed on nothing" however far they closed
// (09:14 that day: the paper ball, squeezed to 3% open and held, was called a miss and carried back to Home).
const Root = Path.dirname(FilePath(import.meta.url));
const Output = await Build({ stdin: { contents: `export * from './AiMeasurements'; export * from './GraspPlan'; export * from './SoftClose'; export * from './GraspChoice'; export { INITIAL_SERVOS } from './robotModel';`,
  resolveDir: Path.join(Root, 'src', 'lib'), loader: 'ts' }, bundle: true, platform: 'node', format: 'cjs', write: false, loader: { '.json': 'json' }, logLevel: 'silent' });
const Module = { exports: {} };
new Function('require', 'module', 'exports', Output.outputFiles[0].text)(CreateRequire(import.meta.url), Module, Module.exports);
const Api = Module.exports, Rules = Api.SoftCloseRules, Servos = structuredClone(Api.INITIAL_SERVOS);

const Now = Api.ReadLocateResponse(JSON.parse(ReadFile(Fixture('PaperBall-2026-12-03', 'Locate.json'), 'utf8')));
const Ball = Now.objects.find(Object_ => Object_.label === 'crumpled paper');
const Support = Api.TaskSupport(Ball, 'crumpled paper');
const Context = { Servos, ElbowMode: 'up', ClearanceCm: 0.7, PushIn: true, WristPreset: 'auto', WristPresetBy: 'auto',
  ...(Support.Floor.Surface || Support.Floor.Solids?.length ? { Floor: Support.Floor } : {}) };
const Plan = Api.TaskObjectReachability(Ball, Context, { Others: Api.NeighbourObjects(Now.objects, Ball), Kind: 'crumpled paper', Label: 'crumpled paper' }).Plan;

Test('which objects are soft: a gentle grasp, or a name that says it crushes; never a firm one', () => {
  for (const Name of ['crumpled paper', 'paper ball', 'empty wrapper', 'candy wrapper', 'red packet', 'chip bag', 'tissue', 'sponge']) Assert.ok(Api.IsSoftObject([Name], null), Name);
  for (const Name of ['can', 'bottle', 'tape measure', 'marker', 'paper cup', 'tissue box', 'notebook', 'money']) Assert.ok(!Api.IsSoftObject([Name], null), Name);
  Assert.ok(Api.IsSoftObject(['can'], 'gentle'), 'the grip strength chosen for it says so');
  Assert.ok(Api.IsSoftObject(['thing', null, 'crumpled paper'], 'normal'), 'any of its names');
  Assert.ok(!Api.IsSoftObject(['crumpled paper'], 'firm'));
});

Test('the jaws open wider with the fraction, and the soft close stays under the object\'s width at their tips', () => {
  const Gaps = [0, 0.1, 0.2, 0.3, 0.5, 0.8].map(Fraction => Api.JawTipGapCm(Servos, Fraction));
  for (let Index = 1; Index < Gaps.length; Index++) Assert.ok(Gaps[Index] > Gaps[Index - 1], Gaps.join(', '));
  // Wide enough for the default: 30% open.
  const Wide = Api.SoftCloseFraction(Gaps[3] / Rules.UnderWidth + 0.5, Servos);
  Assert.equal(Wide.Fraction, Rules.Fraction);
  // The recorded ball: closed further, to the first step whose tip gap is under 0.8 of its measured width across the jaws.
  const Made = Api.SoftCloseFraction(Plan.WidthAcrossCm, Servos);
  console.log(`paper ball: ${Plan.WidthAcrossCm.toFixed(1)} cm across the jaws; tip gap ${Gaps[3].toFixed(1)} cm at 30%, ${Gaps[2].toFixed(1)} at 20%, ${Gaps[1].toFixed(1)} at 10%, ${Gaps[0].toFixed(1)} closed; soft close ${Math.round(Made.Fraction * 100)}% (gap ${Made.GapCm.toFixed(1)} cm)`);
  Assert.ok(Made.Fraction <= Rules.Fraction && Made.Fraction >= 0);
  Assert.ok(Made.GapCm <= Plan.WidthAcrossCm * Rules.UnderWidth + 1e-9 || Made.Fraction === 0, JSON.stringify(Made));
  if (Made.Fraction < Rules.Fraction) Assert.ok(Api.JawTipGapCm(Servos, Made.Fraction + Rules.StepFraction) > Plan.WidthAcrossCm * Rules.UnderWidth, 'the widest step that is under it');
  // Caught by its near part only (the jaws reach under StraddleCm around it): tighter, here a full close; reaching round it: as above.
  Assert.equal(Api.SoftCloseFraction(Plan.WidthAcrossCm, Servos, 0.7).Fraction, 0);
  Assert.equal(Api.SoftCloseFraction(Plan.WidthAcrossCm, Servos, Api.GraspRules.StraddleCm + 0.5).Fraction, Made.Fraction);
  // Something narrower than the jaws' gap fully closed: a full close.
  Assert.equal(Api.SoftCloseFraction(0.5, Servos).Fraction, 0);
});

Test('the close step: partway for a soft object, a full close as before otherwise', () => {
  const Grasp = Fraction => ({ GripperFraction: Plan.OpenFraction, Closed: false, Held: { Point: Plan.Grasp, Pitch: Plan.Pitch }, RollRaw: Servos.wrist_roll.presentRaw, CloseFraction: Fraction });
  const Tip = { ...Plan.Grasp, z: Plan.Grasp.z - (Plan.SagCm ?? 0) };
  const Rigid = Api.NextPlannedGraspStep(Plan, Tip, Grasp(null), 'crumpled paper');
  Assert.ok(Rigid.includes('"gripper_before":0.0}'), Rigid);
  Assert.doesNotMatch(Rigid, /partway/);
  const Soft = Api.NextPlannedGraspStep(Plan, Tip, Grasp(0.2), 'crumpled paper');
  Assert.ok(Soft.includes('"gripper_before":0.2}'), Soft);
  Assert.match(Soft, /close the gripper partway, to 20% open/);
  // A partial close at or under CloseTargetFraction counts as the close (the object may be in the jaws from then on).
  Assert.ok(Rules.Fraction <= Api.CloseTargetFraction);
  Assert.equal(Api.GripperClosedAfter(0.8, 0.2, false), true);
});

Test('held or missed: the grasp hold, not the jaw position alone', () => {
  const At = { ...Plan.Grasp };
  // Squeezed to 3% with the bridge's grasp hold: held. The same reading with no grasp hold: closed on nothing.
  Assert.equal(Api.ClosedOnNothing({ GripperFraction: 0.03, Closed: true, GraspHold: true }, Plan, At), false);
  Assert.equal(Api.ClosedOnNothing({ GripperFraction: 0.03, Closed: true, GraspHold: false }, Plan, At), true);
  Assert.equal(Api.ClosedOnNothing({ GripperFraction: 0.03, Closed: true }, Plan, At), true);
  // A partial close that reached its target (20% open, no grasp hold): not a miss by position; the lift's camera check decides.
  Assert.equal(Api.ClosedOnNothing({ GripperFraction: 0.2, Closed: true, GraspHold: false }, Plan, At), false);
  const Lifted = { ...Plan.Grasp, z: Plan.Grasp.z + Api.GraspRules.LiftCm };
  const Held = Api.NextPlannedGraspStep(Plan, Lifted, { GripperFraction: 0.03, Closed: true, GraspHold: true }, 'crumpled paper');
  Assert.doesNotMatch(Held, /missed/);
  Assert.match(Api.NextPlannedGraspStep(Plan, Lifted, { GripperFraction: 0.03, Closed: true }, 'crumpled paper'), /missed/);
});

Test('the model is told: soft or crushable things get a lighter, partial close', () => {
  Assert.match(Api.GraspChoiceRule, /Soft or crushable things .* PARTIAL close/);
});

// 2026-12-03 15:17: the jaws closed past the flat red wrapper to their 0.10 target with no grasp hold, it stayed on the
// desk, and the model reported it in the basket. A "done" on a close like that is looked at again, then ended not done.
Test('a close that held nothing (near shut, no grasp hold) cannot end a task done', () => {
  Assert.equal(Api.EmptyCloseNote(null), null, 'no close in the task');
  Assert.match(Api.EmptyCloseNote({ HoldSeen: false, MinFraction: 0.1 }), /closed to 10% open with nothing stopping them/);
  Assert.equal(Api.EmptyCloseNote({ HoldSeen: true, MinFraction: 0.03 }), null, 'the grasp hold came on: something was held');
  Assert.equal(Api.EmptyCloseNote({ HoldSeen: false, MinFraction: 0.3 }), null, 'a partial close left open: the camera decides');
  const Prompt = Api.EmptyCloseDonePrompt(Api.EmptyCloseNote({ HoldSeen: false, MinFraction: 0.1 }), 'red wrapper');
  Assert.match(Prompt, /^NOT DONE: .*The red wrapper was never in the jaws/);
  Assert.match(Prompt, /only if the image clearly shows the red wrapper already in the basket/);
});
