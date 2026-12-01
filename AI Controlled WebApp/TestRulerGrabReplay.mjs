import { build as Build } from 'esbuild';
import { readFileSync as ReadFile } from 'node:fs';
import { createRequire as CreateRequire } from 'node:module';
import { test as Test } from 'node:test';
import Assert from 'node:assert/strict';
import Path from 'node:path';
import { fileURLToPath as FilePath } from 'node:url';
import { Fixture } from './UiTestLib.mjs';

// "grab the tape measure" (Aaran's "ruler"), 2026-11-18 20:20 local, right arm, Qwen + Spatial (.claude/RulerGrab-2026-11-18.md):
// the /locate reply of 20:20:03 (back end/TestFixtures/RulerGrab-2026-11-18/Capture.json, from that day's grounding.jsonl) and
// the arm's servo steps when the app planned it (the 20:20:10 route's start). The tape measure stood on its edge, turned so
// its narrow side ran 41-49 deg off the direction the jaws close in. The bridge then measured only its axis-aligned box
// (3.1 x 5.4), and the plan (wrist -9.9, level, its fixed jaw beside it) closed on its corners at the pads' middle with
// "the grip may slip ... friction for 56 deg": the close squeezed it out toward the finger tips. Now the bridge measures its
// long side (DepthGeometry yaw_deg, oriented_size_cm: the same frame re-measured, -74.7 deg, 5.7 x 2.4), and the planner
// grasps it as that turned rectangle: straddled deep in the jaws (both jaws past its centre, the palm close), its turn said.
// The arm wears the soft gripper (since 2026-11-07) and the live CAD alignment (v6): this suite bundles the live lib.
const Root = Path.dirname(FilePath(import.meta.url));
const Capture = JSON.parse(ReadFile(Fixture('RulerGrab-2026-11-18', 'Capture.json'), 'utf8'));
// What the bridge measures now on the 20:20:03 frame (TestTurnedFootprint.py checks DepthGeometry gives this).
const Turned = { yaw_deg: -74.7, oriented_size_cm: [5.7, 2.4] };

async function Load() {
  const Output = await Build({ stdin: { contents: `export * from './AiMeasurements'; export * from './GraspPlan'; export { INITIAL_SERVOS } from './robotModel';`,
    resolveDir: Path.join(Root, 'src', 'lib'), loader: 'ts' }, bundle: true, platform: 'node', format: 'cjs', write: false, loader: { '.json': 'json' },
    nodePaths: [Path.join(Root, 'node_modules')] });
  const Module = { exports: {} };
  new Function('require', 'module', 'exports', Output.outputFiles[0].text)(CreateRequire(import.meta.url), Module, Module.exports);
  return Module.exports;
}
const Api = await Load();

function Servos() {
  const Out = structuredClone(Api.INITIAL_SERVOS);
  for (const [Name, Raw] of Object.entries(Capture.servos_raw)) Out[Name] = { ...Out[Name], presentRaw: Raw, targetRaw: Raw, guiAngleRaw: null };
  return Out;
}
// As the app planned it: the tape measure bound, the frame's other objects its neighbours, the grasp gap 0.7 cm, the push-in
// asked, the wrist preset as the AI then chose it (horizontal; the automatic order said the same: it stands upright).
function Plan(Reply, Preset = 'horizontal') {
  const Now = Api.ReadLocateResponse(Reply);
  const Tape = Now.objects.find(Each => Each.label === 'tape measure');
  const Context = { Servos: Servos(), ElbowMode: 'up', ClearanceCm: 0.7, PushIn: true, WristPreset: Preset, WristPresetBy: Preset === 'auto' ? 'auto' : 'ai' };
  const Reach = Api.TaskObjectReachability(Tape, Context, { Others: Api.NeighbourObjects(Now.objects, Tape), Kind: 'tape measure', Label: 'tape measure' });
  return { Tape, Reach, Context };
}
const WithTurn = () => {
  const Reply = structuredClone(Capture.reply);
  Object.assign(Reply.objects.find(Each => Each.label === 'tape measure'), Turned);
  return Reply;
};
// The TASK OBJECT line the model reads for it (its GRASP PLAN), as the app builds it for a bound, planned object.
const Line = (Label, Object_, Reach, Context) => Api.TaskObjectLine({ Label, Query: Api.ParseTaskObject(`grab the ${Label}`), DetectedNow: true, Binding: { Object: Object_, Source: 'query' },
  LastSeen: { At: Date.now(), Object: Object_, Reachability: Reach, Motions: 0 }, Reachability: Reach,
  Plan: { Reach, Source: Object_, At: Date.now(), Key: Api.GraspPlanKey(Context.Servos, 'up', null), Note: null }, Intent: 'grasp' });

Test('as recorded (no long side measured): the level plan beside it, its jaws square to the arm, the grip may slip', () => {
  const { Tape, Reach } = Plan(Capture.reply);
  Assert.equal(Tape.yawDeg ?? null, null);
  Assert.ok(Reach.Plan, Reach.Text);
  const Plan_ = Reach.Plan;
  Assert.equal(Plan_.Prism.Oriented ?? null, null);
  Assert.equal(Plan_.JawTurnDeg, undefined);
  Assert.ok(Math.abs(Plan_.Pitch - Capture.plan.pitch) <= 5, `wrist ${Plan_.Pitch}, recorded ${Capture.plan.pitch}`);
  Assert.ok(Math.hypot(Plan_.Grasp.x - Capture.plan.grasp.x, Plan_.Grasp.y - Capture.plan.grasp.y) < 1.5, JSON.stringify(Plan_.Grasp));
  Assert.ok(!Plan_.Straddle, 'a box keeps the drift\'s head start');
  console.log(`  as recorded: wrist ${Plan_.Pitch}, grasp ${JSON.stringify(Plan_.Grasp)}, across ${Plan_.WidthAcrossCm.toFixed(1)} cm, warnings ${JSON.stringify(Plan_.Warnings ?? [])}`);
});

Test('now: its long side read, the jaws close 41-49 deg turned off its narrow side, and it is grasped deep, straddled', () => {
  const { Tape, Reach, Context } = Plan(WithTurn());
  Assert.deepEqual([Tape.yawDeg, Tape.orientedSizeCm], [-74.7, [5.7, 2.4]]);
  Assert.ok(Reach.Plan, Reach.Text);
  const Plan_ = Reach.Plan;
  Assert.deepEqual(Plan_.Prism.Oriented, { YawDeg: -74.7, SizeCm: [5.7, 2.4] });
  Assert.ok(Plan_.JawTurnDeg >= 35 && Plan_.JawTurnDeg <= 55, `turned ${Plan_.JawTurnDeg}`);
  // Across the jaws: its turned rectangle's span (5.7 cos + 2.4 sin), not the axis-aligned box's.
  Assert.ok(Plan_.WidthAcrossCm > 4.5 && Plan_.WidthAcrossCm < 6.5, `across ${Plan_.WidthAcrossCm}`);
  console.log(`  now: wrist ${Plan_.Pitch}, grasp ${JSON.stringify(Plan_.Grasp)}, turned ${Plan_.JawTurnDeg} deg, across ${Plan_.WidthAcrossCm.toFixed(1)} cm, `
    + `straddle ${JSON.stringify(Plan_.Straddle)}, deep ${Plan_.Deep}, palm gap ${Plan_.PalmGapCm}, warnings ${JSON.stringify(Plan_.Warnings ?? [])}`);
  Assert.ok(Plan_.Straddle, 'straddled');
  Assert.ok(Plan_.Deep, 'deep in the jaws');
  // Both jaws reach well past its centre (the straddle), and the grasp point went farther along the fingers than recorded.
  Assert.ok(Math.min(Plan_.Straddle.FixedCm, Plan_.Straddle.MovingCm) >= Api.GraspRules.StraddleCm, JSON.stringify(Plan_.Straddle));
  const Along = (Plan_.Grasp.x - Capture.plan.grasp.x) * Plan_.Straddle.FingerAxis.x + (Plan_.Grasp.y - Capture.plan.grasp.y) * Plan_.Straddle.FingerAxis.y;
  Assert.ok(Along > 1, `${Along.toFixed(2)} cm farther along the fingers`);
  // The friction the close needs: 56 deg as recorded, far less now.
  const Friction = Warnings => Math.max(0, ...(Warnings ?? []).map(Why => Number(/friction for (\d+) deg/.exec(Why)?.[1] ?? 0)));
  Assert.equal(Friction(Capture.plan.warnings), 56);
  Assert.ok(Friction(Plan_.Warnings) < 30, JSON.stringify(Plan_.Warnings));
  Assert.ok((Plan_.Warnings ?? []).length < Capture.plan.warnings.length, JSON.stringify(Plan_.Warnings));
  // The model is told.
  Assert.match(Line('tape measure', Tape, Reach, Context), /long side was measured turned: the jaws close 44 deg off its narrow side, so the GRASP PLAN puts it deep between them/);
});

// A ruler lying flat and turned on the desk within reach of a steep wrist (the case Aaran described): only a wrist roll turns
// the jaws across the desk, so the plan made at the roll the arm holds is planned again at the rolls that make it narrowest
// across the jaws (AlignRoll), and the rolled plan's jaws close across its narrow side.
function Ruler(YawDeg, { X = 2, Y = 27, Long = 15, Short = 2.6, Height = 0.8, Label = 'ruler' } = {}) {
  const Reply = structuredClone(Capture.reply);
  const Yaw = YawDeg * Math.PI / 180;
  const Box = [Math.abs(Math.cos(Yaw)) * Long + Math.abs(Math.sin(Yaw)) * Short, Math.abs(Math.sin(Yaw)) * Long + Math.abs(Math.cos(Yaw)) * Short];
  const Base = Reply.objects.find(Each => Each.label === 'tape measure');
  Reply.objects = [{ ...Base, label: Label, x: X, y: Y, z: -2.3, top_z: -2.3 + Height, height_cm: Height, size_cm: Box.map(Value => Number(Value.toFixed(1))),
    yaw_deg: YawDeg, oriented_size_cm: [Long, Short], support_z_measured: -2.3, bounds_cm: undefined, outside_calibration_cm: 0, extrapolated: false }];
  return Reply;
}
function PlanRuler(Reply) {
  const Now = Api.ReadLocateResponse(Reply);
  const Object_ = Now.objects[0];
  const Context = { Servos: Servos(), ElbowMode: 'up', ClearanceCm: 0.7, PushIn: true, WristPreset: 'auto', WristPresetBy: 'auto' };
  const Reach = Api.TaskObjectReachability(Object_, Context, { Others: [], Kind: Object_.label, Label: Object_.label });
  return { Object_, Reach: { ...Reach, Object_, Context } };
}

Test('a ruler lying flat, turned 45 deg, within a steep wrist\'s reach: the wrist roll turns the jaws across its narrow side', () => {
  const { Object_, Reach } = PlanRuler(Ruler(45));
  Assert.ok(Object_.orientedSizeCm, 'its long side read');
  Assert.ok(Reach.Plan, Reach.Text);
  const Plan_ = Reach.Plan;
  console.log(`  ruler at 45 deg: wrist ${Plan_.Pitch}, roll ${Plan_.RollRaw ?? 'held'} (from ${Plan_.RollFromRaw ?? '-'}), turned ${Plan_.JawTurnDeg} deg, across ${Plan_.WidthAcrossCm.toFixed(1)} cm, `
    + `preset ${JSON.stringify(Plan_.WristPreset)}, warnings ${JSON.stringify(Plan_.Warnings ?? [])}`);
  Assert.ok(Plan_.JawTurnDeg < Api.GraspRules.TurnedStraddleDeg, `the jaws close ${Plan_.JawTurnDeg} deg off its narrow side`);
  Assert.ok(Plan_.WidthAcrossCm < 5, `across ${Plan_.WidthAcrossCm}`);
});

Test('the same ruler as an axis-aligned box (an older bridge, no long side): its 12.4 x 12.4 cm box is too wide for the jaws, refused as before', () => {
  const Reply = Ruler(45);
  delete Reply.objects[0].yaw_deg;
  delete Reply.objects[0].oriented_size_cm;
  const { Object_, Reach } = PlanRuler(Reply);
  Assert.equal(Object_.yawDeg ?? null, null);
  const Plan_ = Reach.Plan;
  console.log(`  as a box: ${Plan_ ? `wrist ${Plan_.Pitch}, roll ${Plan_.RollRaw ?? 'held'}, across ${Plan_.WidthAcrossCm.toFixed(1)} cm, warnings ${JSON.stringify(Plan_.Warnings ?? [])}` : Reach.Text}`);
  Assert.equal(Plan_ ?? null, null, 'read as its axis-aligned 12.4 x 12.4 cm box it is too wide for the jaws');
});

Test('switched off (GraspRules.TurnedObjects false): the long side is ignored and the tape measure plans as recorded', () => {
  Api.GraspRules.TurnedObjects = false;
  try {
    const { Reach } = Plan(WithTurn());
    Assert.equal(Reach.Plan.Prism.Oriented ?? null, null);
    Assert.deepEqual([Reach.Plan.Pitch, Reach.Plan.Grasp], [Capture.plan.pitch, Capture.plan.grasp]);
  } finally {
    Api.GraspRules.TurnedObjects = true;
  }
});

// (At -45 deg the same block keeps the held roll: every roll that squares the jaws to it meets the basket or misses the
// hover point there, and the plan says how turned its jaws close, JawTurnDeg.)
Test('a block lying along X that also plans at the roll the arm holds, 65 deg turned: AlignRoll turns the jaws across its narrow side', () => {
  const Block = () => PlanRuler(Ruler(0, { Long: 6, Short: 2.5, Height: 2.5, Label: 'eraser' })).Reach;
  const Saved = Api.GraspRules.AlignRoll;
  Api.GraspRules.AlignRoll = false;
  let Held;
  try { Held = Block().Plan; } finally { Api.GraspRules.AlignRoll = Saved; }
  const Reach = Block(), Plan_ = Reach.Plan;
  console.log(`  eraser along X, roll held: ${Held ? `wrist ${Held.Pitch}, turned ${Held.JawTurnDeg} deg, across ${Held.WidthAcrossCm.toFixed(1)}, roll ${Held.RollRaw ?? 'held'}, warnings ${JSON.stringify(Held.Warnings ?? [])}` : 'none'}`);
  console.log(`  eraser along X, aligned: wrist ${Plan_.Pitch}, roll ${Plan_.RollRaw ?? 'held'}, turned ${Plan_.JawTurnDeg} deg, across ${Plan_.WidthAcrossCm.toFixed(1)}, why ${Plan_.WristPreset?.Why}, warnings ${JSON.stringify(Plan_.Warnings ?? [])}`);
  Assert.ok(Held && Held.RollRaw == null && Held.JawTurnDeg >= Api.GraspRules.TurnedStraddleDeg, 'without AlignRoll: planned turned at the held roll');
  Assert.ok(Plan_.RollRaw != null && Plan_.JawTurnDeg < Held.JawTurnDeg - Api.GraspRules.AlignRollGainDeg, `turned ${Plan_.JawTurnDeg}`);
  Assert.match(Plan_.WristPreset.Why, /off its narrow side at the wrist roll the arm held; turned/);
  Assert.equal(Plan_.RollTurnFromDeg, Held.JawTurnDeg);
  Assert.match(Line('eraser', Reach.Object_, Reach, Reach.Context), /at that roll the jaws would close \d+ deg off the object's narrow side\): the NEXT STEP turns it there/);
});

// 2026-11-18 22:11, "grab the tape measure" again (.claude/NoRotation-2026-11-18.md): Aaran saw the grasps "not rotate the
// primitive". The bridge read the tape measure's long side (65.8 deg, 3.6 x 1.9) and the page planned with it; its long side
// ran almost along the line from the right pan axis through the grasp point, so the jaws, square to that line at a level
// wrist, already closed across its narrow side and the held roll was kept. The box the 3D view drew was the one thing left
// axis-aligned (2.4 x 3.4): it is now turned to the measured long side.
const Tonight = JSON.parse(ReadFile(Fixture('RulerGrab-2026-11-18', 'Locate-2211.json'), 'utf8'));
function PlanTonight(Preset = 'auto') {
  const Now = Api.ReadLocateResponse(Tonight.reply);
  const Tape = Now.objects.find(Each => Each.label === 'tape measure');
  const Servos_ = structuredClone(Api.INITIAL_SERVOS);
  for (const [Name, Raw] of Object.entries(Tonight.servos_raw)) Servos_[Name] = { ...Servos_[Name], presentRaw: Raw, targetRaw: Raw, guiAngleRaw: null };
  const Context = { Servos: Servos_, ElbowMode: 'up', ClearanceCm: 0.7, PushIn: true, WristPreset: Preset, WristPresetBy: Preset === 'auto' ? 'auto' : 'ai' };
  return { Tape, Reach: Api.TaskObjectReachability(Tape, Context, { Others: Api.NeighbourObjects(Now.objects, Tape), Kind: 'tape measure', Label: 'tape measure' }) };
}

Test('22:11 replay: the plan the page logged, its jaws already across the tape measure\'s narrow side, the held roll kept', () => {
  const { Tape, Reach } = PlanTonight();
  Assert.deepEqual([Tape.yawDeg, Tape.orientedSizeCm], [65.8, [3.6, 1.9]]);
  const Plan_ = Reach.Plan;
  Assert.ok(Plan_, Reach.Text);
  // As logged (ai.jsonl grasp_plan 22:11:13.97): this is the planner with TURNED OBJECTS (without it: wrist -7.8, 5.7 cm).
  Assert.equal(Plan_.Pitch, Tonight.plan.pitch);
  Assert.deepEqual(Plan_.Grasp, Tonight.plan.grasp);
  Assert.equal(Number(Plan_.WidthEffCm.toFixed(2)), Tonight.plan.width_eff_cm);
  Assert.deepEqual(Plan_.Prism.Oriented, { YawDeg: 65.8, SizeCm: [3.6, 1.9] });
  console.log(`  22:11: wrist ${Plan_.Pitch}, jaw axis ${(Math.atan2(Plan_.JawAxis.y, Plan_.JawAxis.x) * 180 / Math.PI).toFixed(1)} deg, turned ${Plan_.JawTurnDeg} deg, `
    + `across ${Plan_.WidthAcrossCm.toFixed(2)} cm, roll ${Plan_.RollRaw ?? 'held'}, why ${Plan_.WristPreset?.Why}`);
  Assert.ok(Plan_.JawTurnDeg < 5, `the jaws close ${Plan_.JawTurnDeg} deg off its narrow side`);
  Assert.ok(Plan_.WidthAcrossCm < 2.2, `across ${Plan_.WidthAcrossCm}: its 1.9 cm side`);
  Assert.equal(Plan_.RollRaw ?? null, null, 'nothing to square: the roll the arm held');
  Assert.ok(!Plan_.Straddle, 'square to it: the drift\'s head start, not the deep straddle');
  // The automatic order measures it by its own long side (4.6 padded), not its turned box's 5.4 cm X-Y extent.
  Assert.equal(Plan_.WristPreset.Why, 'it stands upright (6.5 cm tall, 4.6 cm across)');
  Api.GraspRules.TurnedObjects = false;
  try {
    const Old = PlanTonight().Reach.Plan;
    Assert.ok(Old.Pitch !== Tonight.plan.pitch && Math.abs(Old.WidthEffCm - Tonight.plan.width_eff_cm) > 1, `${Old.Pitch}, ${Old.WidthEffCm}`);
  } finally {
    Api.GraspRules.TurnedObjects = true;
  }
});

Test('22:11: the 3D view\'s measured-object box is turned to the long side the bridge read; an object with none stays axis-aligned', () => {
  const { Tape } = PlanTonight();
  const Box = Api.MeasuredObjectBox(Tape);
  Assert.deepEqual(Box.SizeCm, [3.6, 1.9, Tape.heightCm]);
  Assert.equal(Box.YawDeg, 65.8);
  Assert.deepEqual([Box.Center.x, Box.Center.y], [Tape.x, Tape.y]);
  Assert.ok(Math.abs(Box.Center.z - (Tape.topZ - Tape.heightCm / 2)) < 1e-9);
  const Plain = Api.MeasuredObjectBox({ ...Tape, yawDeg: null, orientedSizeCm: null });
  Assert.deepEqual([Plain.SizeCm, Plain.YawDeg], [[2.4, 3.4, Tape.heightCm], 0]);
  Assert.equal(Api.MeasuredObjectBox({ ...Tape, heightCm: null }), null);
});
