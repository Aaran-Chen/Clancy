import { build as Build } from 'esbuild';
import { readFileSync as ReadFile } from 'node:fs';
import { createRequire as CreateRequire } from 'node:module';
import { test as Test } from 'node:test';
import Assert from 'node:assert/strict';
import Path from 'node:path';
import { fileURLToPath as FilePath } from 'node:url';

// THE SEARCH CAP (src/lib/GraspPlan.ts GraspRules.SearchCapMs, WithSearchCap; AiMeasurements.ts CappedReachability): a grasp
// search past the cap is refused "timeout" and the task tries anyway beside the object, instead of the app waiting out its
// 180 s and stopping the task (the crushed can of 2026-12-03 19:46: 144 s). The fixture: TestWristPreset's can of
// 2026-11-10 21:12, replayed from the logged measurement and servo raws. No bridge, no hardware.
const Root = Path.dirname(FilePath(import.meta.url));
const Bundle = await Build({ stdin: { contents: ReadFile(Path.join(Root, 'src/App.tsx'), 'utf8')
  + '\nexport * from "./lib/GraspPlan";'
  + '\nexport { TaskObjectReachability } from "./lib/AiMeasurements";'
  + '\nexport { INITIAL_SERVOS } from "./lib/robotModel";',
  resolveDir: Path.join(Root, 'src'), loader: 'tsx' }, bundle: true, platform: 'node', format: 'cjs', write: false, loader: { '.css': 'empty' }, logLevel: 'error' });
globalThis.window ??= { location: { hostname: 'localhost' } };
const Module = { exports: {} };
new Function('require', 'module', 'exports', Bundle.outputFiles[0].text)(CreateRequire(import.meta.url), Module, Module.exports);
const Api = Module.exports, Rules = Api.GraspRules;

const Snapshot = Raw => { const Servos = structuredClone(Api.INITIAL_SERVOS);
  for (const [Name, Value] of Object.entries(Raw)) Object.assign(Servos[Name], { presentRaw: Value, targetRaw: Value, guiAngleRaw: null }); return Servos; };
const Obj = (label, x, y, z, topZ, sizeCm, supportZMeasured, validFraction, Extra = {}) => ({ label, x, y, z, topZ, heightCm: topZ - z, sizeCm,
  depthMeasured: true, extrapolated: false, unstable: false, supportMeasured: true, supportZMeasured, validFraction, supportBranch: 'desk',
  taskMatch: label === 'can', taskQueryOnly: false, refined: label === 'can', outsideCalibrationCm: 0, ...Extra });
const Frame2112 = [Obj('can', 0.39, 29.66, -3.99, 8.34, [4.2, 4.7], -3.55, 0.649),
  Obj('cloth', 12.82, 12.11, -9.22, -4.26, [11.4, 7.8], -9.32, 0.806, { supportBranch: 'bin', outsideCalibrationCm: 7.8 }),
  Obj('controller', -3.89, 18.89, -9.01, -2.66, [12.7, 8], -9.01, 0.705, { supportBranch: 'bin', outsideCalibrationCm: 7.9 })];
const Home = Snapshot({ shoulder_pan: 3470, shoulder_lift: 3203, elbow_flex: 2688, wrist_flex: 855, wrist_roll: 1526, gripper: 1708 });
const Can = Frame2112[0];
const Reach = () => Api.TaskObjectReachability(Can, { Servos: Home, ElbowMode: 'up', ClearanceCm: 0.7 },
  { Others: Api.NeighbourObjects(Frame2112, Can), Kind: 'can', Label: 'can' });
const Plain = Value => JSON.parse(JSON.stringify(Value, (Key, Item) => Key === 'Ms' ? undefined : Item));

Test('the cap is a backstop: 150 s (under the app\'s 180 s), and a search within it plans exactly as with no cap', () => {
  Assert.equal(Rules.SearchCapMs, 150000);
  const Capped = Reach();
  Assert.equal(Capped.Kind, 'graspable', Capped.Text);
  const Saved = Rules.SearchCapMs;
  Rules.SearchCapMs = null;
  try { Assert.deepEqual(Plain(Reach()), Plain(Capped)); } finally { Rules.SearchCapMs = Saved; }
});

Test('past the cap: refused "timeout", the task tries anyway beside it, and the next search plans as before', () => {
  const Before = Reach();
  const Saved = Rules.SearchCapMs;
  Rules.SearchCapMs = -1;
  let Late;
  try { Late = Reach(); } finally { Rules.SearchCapMs = Saved; }
  Assert.equal(Late.Plan, null);
  Assert.equal(Late.Refusal?.Code, 'timeout', JSON.stringify(Late.Refusal));
  Assert.ok(Late.Try, 'a pose beside it to try');
  Assert.match(Late.Text, /^NO CHECKED GRASP PLAN \(the grasp search ran past -0\.001 s without a checked plan\)\. TRY ANYWAY/);
  // The planner's module state (strictness, the preset window, the placement cache) came back as the throw unwound.
  Assert.deepEqual(Plain(Reach()), Plain(Before));
});

Test('WithSearchCap: nested caps keep the earlier deadline and restore on the way out', () => {
  Assert.throws(() => Api.WithSearchCap(-1, () => Api.WithSearchCap(60000, () => Api.PlaceAtPitch(
    Api.GraspPrism(Can, 'can'), -30, { Servos: Home, ElbowMode: 'up', Others: [] }))), Api.GraspSearchCapped);
  Assert.doesNotThrow(() => Api.WithSearchCap(null, () => Api.PlaceAtPitch(Api.GraspPrism(Can, 'can'), -30, { Servos: Home, ElbowMode: 'up', Others: [] })));
});
