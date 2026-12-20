// "Pick up the crushed can and drop it into your own basket. Grip it firmly.", 2026-12-03 20:04:31 UTC (attempt 21): the
// /locate reply (back end/TestFixtures/Can-2026-12-03/Locate.json, from that day's grounding.jsonl). The can stands on the
// blue "230" box, and the box's measurement took the can (and the bar beside it) for its top: Z -2.4 to 7.8, its footprint
// around the can. The grasp search ran 144-165 s to "no grasp is physically possible: the fixed finger would come within
// -5.0 cm of the blue box". The box is held to the can's base now (GraspPlan.ts UnderTask), and the can plans, clear of
// every neighbour and with the neighbours as warnings (NeighboursWarn), each within the page's 20 s (App.tsx GRASP_PLAN_CLEAR_MS).
import { build as Build } from 'esbuild';
import { readFileSync as ReadFile } from 'node:fs';
import { createRequire as CreateRequire } from 'node:module';
import { test as Test } from 'node:test';
import Assert from 'node:assert/strict';
import Path from 'node:path';
import { fileURLToPath as FilePath } from 'node:url';
import { Fixture } from './UiTestLib.mjs';

const Root = Path.dirname(FilePath(import.meta.url));
const Output = await Build({ stdin: { contents: `export * from './AiMeasurements'; export * from './GraspPlan'; export { INITIAL_SERVOS } from './robotModel';`,
  resolveDir: Path.join(Root, 'src', 'lib'), loader: 'ts' }, bundle: true, platform: 'node', format: 'cjs', write: false, loader: { '.json': 'json' },
  nodePaths: [Path.join(Root, 'node_modules')] });
const Module = { exports: {} };
new Function('require', 'module', 'exports', Output.outputFiles[0].text)(CreateRequire(import.meta.url), Module, Module.exports);
const Api = Module.exports;
const [Record] = JSON.parse(ReadFile(Fixture('Can-2026-12-03', 'Locate.json'), 'utf8'));
const { kind, labels, task_object, diagnostics, depth_seq, depth_file, depth_bytes, t, time, ...Reply } = Record;
const Now = Api.ReadLocateResponse(Reply);
const Can = Api.ResolveTaskObject(Api.ParseTaskObject('Pick up the crushed can and drop it into your own basket. Grip it firmly.'), Now.objects).Binding.Object;
const Support = Api.TaskSupport(Can, 'crushed can');
const Others = Api.NeighbourObjects(Now.objects, Can);
const Obj = (label, x, y, z, top, size) => ({ label, x, y, z, topZ: top, heightCm: top - z, sizeCm: size, depthMeasured: true, extrapolated: false,
  unstable: false, supportMeasured: true, supportZMeasured: z, validFraction: 0.9, supportBranch: 'desk', taskMatch: true, taskQueryOnly: false, refined: true,
  outsideCalibrationCm: 0 });
// As App.tsx BindTaskObject plans it (the task's grasp gap 0.7, the push-in asked for, the wrist preset auto).
const Plan = (Extra = {}, More = []) => {
  const Context = { Servos: structuredClone(Api.INITIAL_SERVOS), ElbowMode: 'up', ClearanceCm: 0.7, PushIn: true, WristPreset: 'auto',
    ...(Support.Floor.Surface || Support.Floor.Solids?.length ? { Floor: Support.Floor } : {}), ...Extra };
  const Started = Date.now();
  const Reach = Api.TaskObjectReachability(Can, Context, { Others: [...Others, ...More], Kind: 'crushed can', Label: 'crushed can' });
  return { Reach, Ms: Date.now() - Started };
};

Test('the box the can stands on is held to the can\'s base', () => {
  const Box = Now.objects.find(Object_ => Object_.label === 'blue box');
  Assert.ok(Box.topZ > 7, 'as measured, the box reads up to the can\'s top');
  const Held = Others.find(Object_ => Object_.label === 'blue box');
  Assert.equal(Held.topZ, Can.z);
  Assert.equal(Others.find(Object_ => Object_.label === 'tissue box').topZ, Now.objects.find(Object_ => Object_.label === 'tissue box').topZ, 'others as measured');
});
for (const [Name, Extra] of [['clear of every neighbour', {}], ['with the neighbours as warnings', { NeighboursWarn: true }]]) {
  Test(`the can plans ${Name}, within the page's 20 s`, () => {
    const { Reach, Ms } = Plan(Extra);
    Assert.ok(Reach.Plan, Reach.Text);
    Assert.ok(Ms < 20000, `${Ms} ms`);
    console.log(Name, Ms, 'ms', JSON.stringify({ Grasp: Reach.Plan.Grasp, Pitch: Reach.Plan.Pitch, Warnings: Reach.Plan.Warnings }));
  });
}

// NEIGHBOURS AS WARNINGS: a 2 x 3 cm bar lying beside the can where its preferred plan's gripper passes. Clear of every
// neighbour the plan moves to wrist -4 deg; with the neighbours as warnings it keeps the preferred plan and says the
// gripper may brush the bar.
Test('a neighbour the plan passes is a warning with NeighboursWarn, and the preferred plan stands', () => {
  const Bar = Obj('bar', -3.5, 41, -0.25, 1.75, [2, 3]);
  const Clear = Plan({}, [Bar]).Reach, Brushing = Plan({ NeighboursWarn: true }, [Bar]).Reach, Alone = Plan({ NeighboursWarn: true }).Reach;
  Assert.ok(Clear.Plan && Brushing.Plan && Alone.Plan);
  Assert.notEqual(Clear.Plan.Pitch, Brushing.Plan.Pitch, 'clear of the bar, another plan');
  Assert.deepEqual([Brushing.Plan.Grasp, Brushing.Plan.Pitch], [Alone.Plan.Grasp, Alone.Plan.Pitch]);
  Assert.ok(Brushing.Plan.Warnings.some(Why => /may brush the bar/.test(Why)), JSON.stringify(Brushing.Plan.Warnings));
  Assert.ok(!(Alone.Plan.Warnings ?? []).some(Why => /may brush/.test(Why)), 'the box under the can is no neighbour to brush');
});
