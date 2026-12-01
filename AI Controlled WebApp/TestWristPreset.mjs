import { build as Build } from 'esbuild';
import { readFileSync as ReadFile } from 'node:fs';
import { createRequire as CreateRequire } from 'node:module';
import { test as Test } from 'node:test';
import Assert from 'node:assert/strict';
import Path from 'node:path';
import { fileURLToPath as FilePath } from 'node:url';

// WRIST PRESETS (src/lib/GraspPlan.ts GraspRules.WristPresets, src/lib/WristPreset.ts): a grasp tries horizontal, 45 deg or
// from above first (Auto: by the object's shape; Settings or the task's words: that one), then the full search.
// 2026-11-10 21:12 "grab the can" (back end/captures/2026-11-10/recording/ai.jsonl): the can was planned at wrist -29.5
// (the best-effort pass's grip ranking, the preferred -60 only breaking ties); Aaran: "it's supposed to use the wrist angle
// that's best, and that means horizontal to the ground". Replayed with the soft gripper the arm wore, from the logged
// measurement and servo raws. No bridge, no hardware.
const Root = Path.dirname(FilePath(import.meta.url));
const Bundle = await Build({ stdin: { contents: ReadFile(Path.join(Root, 'src/App.tsx'), 'utf8')
  + '\nexport * from "./lib/GraspPlan";'
  + '\nexport { TaskObjectReachability, TaskObjectLine } from "./lib/AiMeasurements";'
  + '\nexport { TaskWristPreset, NormalizeWristPreset, AiWristPreset, ResolveWristPreset, WristPresetChoices } from "./lib/WristPreset";'
  + '\nexport { PlannedWithPreset, WristChoiceVerdict, WristReplanPrompt } from "./lib/GraspChoice";'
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
// The 21:12:11 /locate frame (every measured object) and the servos at home with the jaws open (motion 1).
const Frame2112 = [Obj('can', 0.39, 29.66, -3.99, 8.34, [4.2, 4.7], -3.55, 0.649),
  Obj('cloth', 12.82, 12.11, -9.22, -4.26, [11.4, 7.8], -9.32, 0.806, { supportBranch: 'bin', outsideCalibrationCm: 7.8 }),
  Obj('controller', -3.89, 18.89, -9.01, -2.66, [12.7, 8], -9.01, 0.705, { supportBranch: 'bin', outsideCalibrationCm: 7.9 })];
const Home = Snapshot({ shoulder_pan: 3470, shoulder_lift: 3203, elbow_flex: 2688, wrist_flex: 855, wrist_roll: 1526, gripper: 1708 });
const Can = Frame2112[0];
const ReachWith = WristPreset => Api.TaskObjectReachability(Can, { Servos: Home, ElbowMode: 'up', ClearanceCm: 0.7, ...(WristPreset !== undefined ? { WristPreset } : {}) },
  { Others: Api.NeighbourObjects(Frame2112, Can), Kind: 'can', Label: 'can' });
const Box = (W, D, H) => ({ Label: 'box', BaseZ: 0, TopZ: H, Footprint: [{ x: 0, y: 0 }, { x: W, y: 0 }, { x: W, y: D }, { x: 0, y: D }] });

Test('the task\'s words pick a preset; anything else leaves the setting', () => {
  const Cases = { 'grab the can': null, 'grab the can from above': 'above', 'pick it up from the top': 'above', 'top-down grab the box': 'above',
    'grab the bottle horizontally': 'horizontal', 'grab it from the side': 'horizontal', 'grab the can at 45 degrees': 'angled',
    'grab it at an angle': 'angled', 'put the can in the basket': null, 'grab the 450 ml bottle': null };
  for (const [Text, Want] of Object.entries(Cases)) Assert.equal(Api.TaskWristPreset(Text), Want, Text);
  Assert.equal(Api.NormalizeWristPreset('bogus'), 'auto');
  Assert.equal(Api.NormalizeWristPreset('above'), 'above');
});

Test('Auto orders the presets by shape: upright level first, low from above first, the rest at 45; a chosen one alone', () => {
  Assert.deepEqual(Api.WristPresetOrder(Box(6.6, 6.6, 12.3), 'auto').Order, ['horizontal', 'angled']);
  Assert.deepEqual(Api.WristPresetOrder(Box(4, 2, 2), 'auto').Order, ['above', 'angled']);
  Assert.deepEqual(Api.WristPresetOrder(Box(10, 10, 6), 'auto').Order, ['angled']);
  Assert.deepEqual(Api.WristPresetOrder(Box(10, 10, 6), 'above'), { Order: ['above'], Auto: false, Why: 'the task asked for it' });
});

Test('2026-11-10 21:12 the can: Auto plans it level (it was -29.5), checked as every plan, and the GRASP PLAN says so', () => {
  const Reach = ReachWith(undefined), Plan = Reach.Plan;
  Assert.equal(Reach.Kind, 'graspable', Reach.Text);
  Assert.equal(Plan.WristPreset.Name, 'horizontal');
  Assert.ok(Plan.WristPreset.Auto && /stands upright/.test(Plan.WristPreset.Why), JSON.stringify(Plan.WristPreset));
  Assert.ok(Plan.Pitch >= -Rules.WristPresetBandDeg - 1e-6 && Plan.Pitch <= 0, `${Plan.Pitch}`);
  Assert.equal(Plan.HoverPitch, Plan.Pitch);
  const Line = Api.TaskObjectLine({ Label: 'can', Intent: 'grasp', DetectedNow: true, Binding: { Object: Can, Source: 'query', DistanceCm: null }, Candidates: [],
    LastSeen: { At: 0, Object: Can, Reachability: Reach }, Reachability: Reach,
    Plan: { Reach, Source: Can, At: 0, Key: Api.GraspPlanKey(Home, 'up'), Note: null, Confirmed: true, Corridor: null } }, { x: -15, y: 22.4, z: 7.4 }, { GripperFraction: 0.08, Closed: false });
  Assert.match(Line, /WRIST PRESET: horizontal \(level with the ground\), wrist -?\d+(\.\d)? deg \(Auto: it stands upright/);
  // Without presets (the setting null): the full search as before, well below level (live -29.5 with the 2.54 cm extra
  // standoff; -32.1 with 1.27, de4c85a).
  const Before = ReachWith(null).Plan;
  Assert.ok(Before && Before.Pitch < -Rules.WristPresetBandDeg - 10, `${Before?.Pitch}`);
  Assert.equal(Before.WristPreset ?? null, null);
});

Test('2026-11-10 21:12 the can, from above asked for: the arm does not reach it near -90, so the full search plans it nearest that and says so', () => {
  const Plan = ReachWith('above').Plan;
  Assert.ok(Plan, 'planned');
  Assert.equal(Plan.WristPreset.Name, null);
  Assert.deepEqual(Plan.WristPreset.Missed.map(Miss => Miss.Name), ['above']);
  Assert.equal(Plan.WristPreset.Auto, false);
});

// THE AI'S WRIST PRESET (src/lib/WristPreset.ts ResolveWristPreset, src/lib/GraspChoice.ts). 2026-11-13, Aaran: "for stuff
// like the popcorn bag, make it so it will intelligently figure out what wrist angle, because for the popcorn bag it's
// probably not the best idea to use a horizontal wrist angle to the table". Auto picks by the measured shape alone, so a
// bag standing up plans level like a can. The model's reply names a preset for the object (wrist_preset), taken where
// neither the task's words nor Settings chose one.
Test('the AI names a preset: its word, a plain synonym or the angle; anything else is none', () => {
  const Cases = [['above', 'above'], [' Above ', 'above'], ['HORIZONTAL', 'horizontal'], ['angled', 'angled'], ['from above', 'above'], ['from the top', 'above'],
    ['top-down', 'above'], ['straight down', 'above'], ['level', 'horizontal'], ['from the side', 'horizontal'], ['45', 'angled'], ['45 deg', 'angled'],
    ['45 degrees', 'angled'], [45, 'angled'], [-45, 'angled'], [-90, 'above'], [0, 'horizontal'], ['auto', null], ['', null], ['not horizontal', null],
    ['whatever works', null], [30, null], [null, null], [undefined, null], [{ preset: 'above' }, null]];
  for (const [Value, Want] of Cases) Assert.equal(Api.AiWristPreset(Value), Want, JSON.stringify(Value));
});

Test('precedence: the task\'s words, then a Settings choice other than Auto, then the AI\'s for the object, then Auto by shape', () => {
  const Resolve = Api.ResolveWristPreset;
  Assert.deepEqual(Resolve({}), { Preset: 'auto', By: 'auto' });
  Assert.deepEqual(Resolve({ Words: null, Setting: 'auto', Ai: null }), { Preset: 'auto', By: 'auto' });
  Assert.deepEqual(Resolve({ Setting: 'auto', Ai: 'above' }), { Preset: 'above', By: 'ai' });
  Assert.deepEqual(Resolve({ Setting: 'horizontal', Ai: 'above' }), { Preset: 'horizontal', By: 'setting' });
  Assert.deepEqual(Resolve({ Words: 'angled', Setting: 'horizontal', Ai: 'above' }), { Preset: 'angled', By: 'task' });
  Assert.deepEqual(Resolve({ Words: 'horizontal', Setting: 'auto', Ai: 'above' }), { Preset: 'horizontal', By: 'task' });
  Assert.deepEqual(Resolve({ Setting: 'above' }), { Preset: 'above', By: 'setting' });
  // What a reply's wrist_preset then does to a task (GraspChoice.ts WristChoiceVerdict).
  const Auto = { Preset: 'auto', By: 'auto' }, Verdict = Api.WristChoiceVerdict;
  Assert.equal(Verdict(Auto, Resolve({ Setting: 'auto', Ai: 'above' }), 'above', false), 'take');
  Assert.equal(Verdict(Auto, Resolve({ Setting: 'auto', Ai: 'above' }), 'above', true), 'closed', 'the jaws are closed on it: too late to plan it another way');
  Assert.equal(Verdict({ Preset: 'above', By: 'ai' }, Resolve({ Setting: 'auto', Ai: 'above' }), 'above', false), 'same');
  Assert.equal(Verdict({ Preset: 'horizontal', By: 'setting' }, Resolve({ Setting: 'horizontal', Ai: 'above' }), 'above', false), 'overruled');
  Assert.equal(Verdict({ Preset: 'horizontal', By: 'task' }, Resolve({ Words: 'horizontal', Setting: 'auto', Ai: 'above' }), 'above', false), 'overruled');
  // The Settings label says who picks under Auto now.
  Assert.equal(Api.WristPresetChoices[0].Label, 'Auto (the AI picks by the object, else by its shape)');
});

Test('a preset the AI chose is tried alone, as one the task asked for, and the plan says who chose it', () => {
  Assert.deepEqual(Api.WristPresetOrder(Box(6.6, 6.6, 12.3), 'above', 'ai'), { Order: ['above'], Auto: false, Why: 'you chose it for this object (your wrist_preset)' });
  Assert.deepEqual(Api.WristPresetOrder(Box(6.6, 6.6, 12.3), 'above', 'task'), { Order: ['above'], Auto: false, Why: 'the task asked for it' });
  Assert.deepEqual(Api.WristPresetOrder(Box(6.6, 6.6, 12.3), 'above', 'setting'), { Order: ['above'], Auto: false, Why: 'the task asked for it' });
  // Auto is by shape whoever is named.
  Assert.deepEqual(Api.WristPresetOrder(Box(6.6, 6.6, 12.3), 'auto', 'ai').Order, ['horizontal', 'angled']);
});

// A popcorn bag standing on the desk: 10 cm tall, 6 by 4.5 cm across, so by its shape it is "upright", like the can.
const Bag = Obj('popcorn bag', 0.4, 26, -3.99, 6, [6, 4.5], -3.55, 0.7, { taskMatch: true, refined: true });
const BagReach = (WristPreset, WristPresetBy) => Api.TaskObjectReachability(Bag, { Servos: Home, ElbowMode: 'up', ClearanceCm: 0.7,
  ...(WristPreset !== undefined ? { WristPreset, WristPresetBy } : {}) }, { Others: [], Kind: 'popcorn bag', Label: 'popcorn bag' });
const BagLine = Reach => Api.TaskObjectLine({ Label: 'popcorn bag', Intent: 'grasp', DetectedNow: true, Binding: { Object: Bag, Source: 'query', DistanceCm: null }, Candidates: [],
  LastSeen: { At: 0, Object: Bag, Reachability: Reach }, Reachability: Reach,
  Plan: { Reach, Source: Bag, At: 0, Key: Api.GraspPlanKey(Home, 'up'), Note: null, Confirmed: true, Corridor: null } }, { x: -15, y: 22.4, z: 7.4 }, { GripperFraction: 0.08, Closed: false });

Test('the popcorn bag standing up: by its shape Auto plans it level like a can; with the AI\'s preset it is planned at 45 or steep from above instead', () => {
  // Auto, as before: upright by its measurements, so level with the ground.
  const Shape = BagReach(undefined).Plan;
  Assert.ok(Shape, 'planned');
  Assert.equal(Shape.WristPreset.Name, 'horizontal');
  Assert.ok(Shape.WristPreset.Auto && /stands upright/.test(Shape.WristPreset.Why), JSON.stringify(Shape.WristPreset));
  Assert.ok(Shape.Pitch >= -Rules.WristPresetBandDeg - 1e-6, `${Shape.Pitch}`);
  // The AI says "angled" (a soft bag is not gripped level): planned within the band of 45 deg down, checked as every plan.
  const Angled = BagReach('angled', 'ai');
  Assert.equal(Angled.Kind, 'graspable', Angled.Text);
  Assert.equal(Angled.Plan.WristPreset.Name, 'angled');
  Assert.equal(Angled.Plan.WristPreset.Auto, false);
  Assert.equal(Angled.Plan.WristPreset.Why, 'you chose it for this object (your wrist_preset)');
  Assert.ok(Math.abs(Angled.Plan.Pitch + 45) <= Rules.WristPresetBandDeg + 1e-6, `${Angled.Plan.Pitch}`);
  Assert.ok(Angled.Plan.Pitch < Shape.Pitch - 20, `${Angled.Plan.Pitch} against the shape's ${Shape.Pitch}`);
  Assert.match(BagLine(Angled), /WRIST PRESET: 45 deg down, wrist -?\d+(\.\d)? deg \(you chose it for this object \(your wrist_preset\)\)/);
  Assert.equal(Api.PlannedWithPreset(Angled.Plan, 'angled'), true);
  Assert.equal(Api.PlannedWithPreset(Shape, 'angled'), false, 'the plan the model was shown is not the one it chose: planned again');
  Assert.equal(Api.PlannedWithPreset(Shape, 'horizontal'), true, 'naming the preset the plan already has plans nothing again');
  // The AI says "above": the arm does not hold the bag within the band of straight down there, so the planner falls back
  // as it always does (the full search, nearest that preset) and says so: steep, not level.
  const Above = BagReach('above', 'ai');
  Assert.equal(Above.Kind, 'graspable', Above.Text);
  Assert.equal(Above.Plan.WristPreset.Name, null);
  Assert.deepEqual(Above.Plan.WristPreset.Missed.map(Miss => Miss.Name), ['above']);
  Assert.ok(Above.Plan.Pitch <= -55, `${Above.Plan.Pitch}`);
  Assert.match(BagLine(Above), /WRIST PRESET: none of the presets planned, so wrist -?\d+(\.\d)? deg \(you chose it for this object \(your wrist_preset\); tried first and not planned: from above \(straight down\): /);
  // The same choice made by the task's words reads as before.
  Assert.equal(BagReach('angled', 'task').Plan.WristPreset.Why, 'the task asked for it');
  Assert.match(BagLine(BagReach('angled', undefined)), /WRIST PRESET: 45 deg down, wrist -?\d+(\.\d)? deg \(the task asked for it\)/);
});

Test('the model\'s turn after the grasp is planned again names its preset and carries the new plan\'s line and step', () => {
  const Line = BagLine(BagReach('angled', 'ai'));
  const Prompt = Api.WristReplanPrompt('angled', 'popcorn bag', Line, 'NEXT STEP TO COPY: {"motion_proposal":{}}');
  Assert.match(Prompt, /^WRIST PRESET: you chose "angled" \(45 deg down\) for the popcorn bag/);
  Assert.ok(Prompt.includes(Line));
  Assert.ok(Prompt.includes('The earlier GRASP PLAN, its points and its NEXT STEP no longer apply'));
  Assert.ok(Prompt.trimEnd().endsWith('keep your wrist_preset and grip_strength.'));
  Assert.ok(Prompt.includes('NEXT STEP TO COPY: {"motion_proposal":{}}'));
});
