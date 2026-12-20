import { build as Build } from 'esbuild';
import { readFileSync as ReadFile } from 'node:fs';
import { createRequire as CreateRequire } from 'node:module';
import { test as Test } from 'node:test';
import Assert from 'node:assert/strict';
import Path from 'node:path';
import { fileURLToPath as FilePath } from 'node:url';
import { PinnedHome } from './UiTestLib.mjs';

// THE RIM GRASP (src/lib/GraspPlan.ts GraspRules.RimGrasp). 2026-12-04 07:49-07:59 (15:49-15:59 UTC), "pick up and drop
// the paper cup into your basket": the crumpled paper cup stood in a cup holder at the desk's edge, and every GRASP PLAN
// closed the jaws around its body from the side, on air. Its rim, from above, is what the gripper can hold. The cup and
// its neighbours below are the depth camera's readings at 15:49:30 (back end/captures/2026-12-04/recording/ai.jsonl).
// The libraries are bundled (App.tsx not loaded); no bridge, no model, no hardware.
const Root = Path.dirname(FilePath(import.meta.url));
const Bundle = await Build({ stdin: { contents: 'export * from "./lib/GraspPlan";'
  + '\nexport { TaskObjectReachability, TaskObjectLine, BuildGraspGuard, NextStepOf } from "./lib/AiMeasurements";'
  + '\nexport { INITIAL_SERVOS, IK_JOINTS, currentAngles, forwardKinematics, mirrorDisplayPoint, modelPointFromDisplayPoint, rawFromAngle, solveIkPreview } from "./lib/robotModel";',
  resolveDir: Path.join(Root, 'src'), loader: 'ts' }, bundle: true, platform: 'node', format: 'cjs', write: false, loader: { '.css': 'empty' },
  plugins: [PinnedHome], logLevel: 'error' });
globalThis.window ??= { location: { hostname: 'localhost' } };
const AppModule = { exports: {} };
new Function('require', 'module', 'exports', Bundle.outputFiles[0].text)(CreateRequire(import.meta.url), AppModule, AppModule.exports);
const Api = AppModule.exports;
const Rules = Api.GraspRules;

// --- Fixtures (as TestGraspPlan.mjs) ----------------------------------------------------------
const Snapshot = (Raw, Base = Api.INITIAL_SERVOS) => {
  const Servos = structuredClone(Base);
  for (const [Name, Value] of Object.entries(Raw)) Object.assign(Servos[Name], { presentRaw: Value, targetRaw: Value, guiAngleRaw: null });
  return Servos;
};
const Home = Snapshot({ gripper: 1694 });
const At = (Servos, Angles) => {
  const Copy = structuredClone(Servos);
  for (const Joint of Api.IK_JOINTS) Object.assign(Copy[Joint], { presentRaw: Api.rawFromAngle(Copy[Joint], Angles[Joint]), targetRaw: Api.rawFromAngle(Copy[Joint], Angles[Joint]) });
  return Copy;
};
const Model = (Point, Pitch) => ({ ...Api.modelPointFromDisplayPoint(Point), wristPitch: Pitch });
const Solve = (Point, Pitch, Servos) => Api.solveIkPreview(Model(Point, Pitch), 'up', Servos);
const TipOf = Servos => Api.mirrorDisplayPoint(Api.forwardKinematics(Api.currentAngles(Servos)).at(-1));
const Obj = (label, x, y, z, top, size, Extra = {}) => ({ label, x, y, z, topZ: top, heightCm: top - z, sizeCm: size, depthMeasured: true, extrapolated: false,
  unstable: false, supportMeasured: true, supportZMeasured: z, validFraction: 0.9, supportBranch: 'desk', taskMatch: true, taskQueryOnly: false, refined: true,
  outsideCalibrationCm: 0, ...Extra });
// 15:49:30: the cup (its base 1.4 cm under the desk: it stands in a holder at the desk's edge) and the two objects beside it.
const Cup = Obj('paper cup', -17.27, 27.8, -3.69, 5.12, [8.6, 5.4], { yawDeg: -3.5, orientedSizeCm: [8.6, 5.3], supportZMeasured: -3.55, validFraction: 0.771 });
const Snack = Obj('snack bar', -4.89, 32.19, -2.75, 1.81, [4.5, 14.2], { yawDeg: 86.2, orientedSizeCm: [14.2, 4.4], taskMatch: false });
const Tissue = Obj('tissue box', -7.81, 31.32, -3.15, 4.73, [6.9, 4], { yawDeg: 1.8, orientedSizeCm: [6.9, 4], taskMatch: false });
const Others = [Snack, Tissue];
const Reach = (Object_, Context = { Servos: Home, ElbowMode: 'up' }) =>
  Api.TaskObjectReachability(Object_, Context, { Others, Kind: Object_.label, Label: Object_.label });
const State = (Object_, Reachability) => ({ Label: Object_.label, DetectedNow: true, Binding: { Object: Object_, Source: 'name', DistanceCm: null },
  LastSeen: { At: 0, Object: Object_, Reachability }, Reachability, Intent: 'grasp',
  Plan: Reachability.Plan ? { Reach: Reachability, Source: Object_, At: 0, Key: Api.GraspPlanKey(Home, 'up'), Note: null } : null });
const MotionIn = Line => {
  const Start = Line.indexOf('"motion_proposal":') + '"motion_proposal":'.length;
  Assert.ok(Start > 17, `no motion_proposal in ${Line}`);
  let Depth = 0;
  for (let Index = Start; Index < Line.length; Index++) {
    if (Line[Index] === '{') Depth++;
    if (Line[Index] === '}' && --Depth === 0) return JSON.parse(Line.slice(Start, Index + 1));
  }
  throw new Error(`unbalanced motion_proposal in ${Line}`);
};
// Run without the rim grasp: the planner as before this change.
const WithoutRim = Run => { Rules.RimGrasp = false; try { return Run(); } finally { Rules.RimGrasp = true; } };

const CupReach = Reach(Cup), CupPlan = CupReach.Plan;
console.log(`15:49:30 cup: ${CupReach.Kind}; rim plan ${CupPlan?.Rim ? JSON.stringify({ Grasp: CupPlan.Grasp, Hover: CupPlan.Hover, Pitch: CupPlan.Pitch,
  Open: CupPlan.OpenFraction, Roll: CupPlan.RollRaw, From: CupPlan.RollFromRaw, Lift: CupPlan.Rim.LiftCm, Step: CupPlan.LiftStepCm, Variant: CupPlan.Rim.Variant,
  Room: CupPlan.Rim.ToleranceCm }) : 'none'}`);

// --- 1. The plan --------------------------------------------------------------------------------

Test('the logged paper cup in its holder gets a rim grasp from above: straight down onto its rim, a full close, a straight lift', () => {
  Assert.equal(CupReach.Kind, 'graspable', CupReach.Text);
  const Plan = CupPlan;
  Assert.ok(Plan.Rim, `no rim plan: ${Plan.RimMissed ?? JSON.stringify(Plan.Grasp)}`);
  Assert.equal(Plan.HeightBy, 'rim');
  // From above: steep, the hover straight over the grasp point and over the rim.
  Assert.ok(Plan.Pitch <= -60, `wrist ${Plan.Pitch}`);
  Assert.equal(Plan.HoverPitch, Plan.Pitch);
  Assert.ok(Math.hypot(Plan.Hover.x - Plan.Grasp.x, Plan.Hover.y - Plan.Grasp.y) < 0.05, 'the descent is straight down');
  Assert.ok(Plan.Hover.z > Cup.topZ, `hover Z ${Plan.Hover.z} over the rim top ${Cup.topZ}`);
  // The tool point 1.5 to 2.5 cm under the rim top, on the rim (within 2.5 cm of the wall's circle), not at the centre.
  const Below = Cup.topZ - Plan.Grasp.z;
  Assert.ok(Below >= 1.5 && Below <= 2.5, `${Below.toFixed(2)} cm under the rim`);
  const FromCentre = Math.hypot(Plan.Grasp.x - Plan.Prism.Centre.x, Plan.Grasp.y - Plan.Prism.Centre.y);
  Assert.ok(Math.abs(FromCentre - Plan.Rim.DiameterCm / 2) <= 2.5, `${FromCentre.toFixed(2)} cm from the centre of a ${Plan.Rim.DiameterCm} cm rim`);
  // Lifted straight up at least 8 cm, in the plan's steps.
  Assert.ok(Plan.Rim.LiftCm >= Rules.RimMinLiftCm, `lift ${Plan.Rim.LiftCm}`);
  Assert.ok(Plan.Rim.WantedLiftCm >= Cup.heightCm + 5 - 0.05, `wanted ${Plan.Rim.WantedLiftCm}`);
  Assert.ok(Plan.LiftStepCm > 0 && Plan.LiftStepCm <= Plan.Rim.LiftCm);
  // Still checked like every plan: its poses, and the room it keeps from the wall.
  Assert.ok(Plan.Poses?.Grasp && Plan.Poses?.Hover);
  Assert.ok(Plan.Rim.ToleranceCm >= Rules.PlanMarginCm, `room ${Plan.Rim.ToleranceCm}`);
  // What the model is told: the rim grasp, its full close and its straight lift.
  const Told = Api.TaskObjectLine(State(Cup, CupReach), { x: -13.3, y: 20.1, z: 12.4 }, { GripperFraction: 0.8, Closed: false, RollRaw: Plan.RollRaw });
  Assert.match(Told, /GRASP PLAN \(RIM GRASP/);
  Assert.match(Told, /closes FULLY on the wall \(a thin wall: never partway/);
  Assert.match(Told, /lifts it straight up 8\.\d cm/);
});

Test('the step after step: hover, straight down, a full close even for a soft object, then the lift straight up', () => {
  const Task = State(Cup, CupReach), Plan = CupPlan, Roll = Plan.RollRaw ?? undefined;
  const Line = (Tip, Grasp) => Api.TaskObjectLine(Task, Tip, { RollRaw: Roll, ...Grasp });
  // From Home: to the hover point at the plan's wrist and opening.
  const ToHover = MotionIn(Api.NextStepOf(Line({ x: -13.3, y: 20.1, z: 12.4 }, { GripperFraction: 0.8, Closed: false })));
  Assert.deepEqual(ToHover.target_cm, { x: Number(Plan.Hover.x.toFixed(1)), y: Number(Plan.Hover.y.toFixed(1)), z: Number(Plan.Hover.z.toFixed(1)) });
  Assert.equal(ToHover.wrist_pitch_degrees, Math.round(Plan.HoverPitch * 10) / 10);
  // At the hover point: straight down, nothing sideways; since 2026-12-04 the descent, a full close and the lift are one
  // three-part chained motion (AiMeasurements.ts ThreeLegGraspStep): first_target_cm the grasp point under the hover point.
  const Down = MotionIn(Api.NextStepOf(Line(Plan.Hover, { GripperFraction: Plan.OpenFraction, Closed: false })));
  Assert.ok(Math.abs(Down.first_target_cm.x - Plan.Hover.x) < 0.06 && Math.abs(Down.first_target_cm.y - Plan.Hover.y) < 0.06, JSON.stringify(Down));
  Assert.ok(Math.abs(Down.first_target_cm.z - Plan.Grasp.z) < 0.06, JSON.stringify(Down));
  Assert.equal(Down.gripper_before, 0, 'a full close even for a soft object');
  Assert.deepEqual(Down.move_delta_cm, { left: 0, farther: 0, up: Number(Plan.LiftStepCm.toFixed(1)) });
  // At the grasp point, a soft object's partial close asked for (0.4): the close is still a full one.
  const CloseLine = Api.NextStepOf(Line(Plan.Grasp, { GripperFraction: Plan.OpenFraction, Closed: false, CloseFraction: 0.4 }));
  const Close = MotionIn(CloseLine);
  Assert.equal(Close.gripper_before, 0, CloseLine);
  Assert.deepEqual(Close.move_delta_cm, { left: 0, farther: 0, up: Number(Plan.LiftStepCm.toFixed(1)) });
  Assert.match(CloseLine, /FULLY/);
  // Closed (nearly shut on the thin wall): lift on straight up until the planned lift, then look.
  const Lift = MotionIn(Api.NextStepOf(Line(Plan.Grasp, { GripperFraction: 0.02, Closed: true })));
  Assert.deepEqual(Lift.move_delta_cm, { left: 0, farther: 0, up: Number(Plan.LiftStepCm.toFixed(1)) });
  const Up = { ...Plan.Grasp, z: Plan.Grasp.z + Plan.Rim.LiftCm };
  Assert.match(Api.NextStepOf(Line(Up, { GripperFraction: 0.02, Closed: true })), /it is lifted .* straight up, out of its holder.*task_status "done"/);
});

Test('the guard lets the rim plan descend into the cup\'s footprint and still holds its wall and the cup\'s centre', () => {
  const Task = State(Cup, CupReach), Plan = CupPlan;
  const Guard = Api.BuildGraspGuard([Cup, ...Others], Task, false);
  const Rolled = Snapshot({ wrist_roll: Plan.RollRaw ?? Home.wrist_roll.presentRaw }, Home);
  const Check = (From, Point, Pitch) => {
    const Target = Model(Point, Pitch), Preview = Api.solveIkPreview(Target, 'up', From);
    return Api.GraspGuardReason(Target, Preview.angles, Api.currentAngles(From), Point.z - TipOf(From).z, Guard);
  };
  Assert.equal(Check(Rolled, Plan.Hover, Plan.HoverPitch), null, 'Home to the hover point');
  const AtHover = At(Rolled, Solve(Plan.Hover, Plan.HoverPitch, Rolled).angles);
  Assert.equal(Check(AtHover, Plan.Grasp, Plan.Pitch), null, 'the hover point straight down to the grasp point');
  // Down at the cup's centre instead: refused (off the plan's descent the cup is solid).
  Assert.ok(Check(AtHover, { x: Cup.x, y: Cup.y, z: Plan.Grasp.z }, Plan.Pitch), 'down onto the cup\'s centre');
});

// --- 2. What keeps the old plan ---------------------------------------------------------------------

Test('a short wide cup and a tall box keep the planner as before', () => {
  // Short and wide on the desk (3.5 cm tall, 8 x 8): no rim grasp; the same plan as without it.
  const Short = Obj('cup', 6, 28, -2.3, 1.2, [8, 8]);
  const Low = Reach(Short), Before = WithoutRim(() => Reach(Short));
  Assert.ok(!Low.Plan?.Rim, 'no rim plan for a short wide cup');
  Assert.equal(Low.Kind, Before.Kind);
  Assert.deepEqual(Low.Plan?.Grasp ?? null, Before.Plan?.Grasp ?? null);
  // A wide shallow cup 5.5 cm tall on the desk (not tall for its 8 cm, no holder): the old plan too.
  const Wide = Obj('cup', 6, 28, -2.3, 3.2, [8, 8]);
  Assert.equal(Api.RimContainer(Api.ObjectPrism(Wide), []), null);
  // A tall box (not a cup): the old plan.
  const Box = Obj('tissue box', 6, 28, -2.3, 9.7, [6, 5]);
  const Tall = Reach(Box), TallBefore = WithoutRim(() => Reach(Box));
  Assert.ok(!Tall.Plan?.Rim, 'no rim plan for a box');
  Assert.deepEqual(Tall.Plan?.Grasp ?? null, TallBefore.Plan?.Grasp ?? null);
});

Test('which objects are rim containers: a tall cup, a cup in a holder, never a holder or a lid', () => {
  const Prism = Object_ => Api.ObjectPrism(Object_);
  Assert.ok(Api.RimContainer(Prism(Cup), []), 'the logged cup (base under the desk)');
  const TallCup = Obj('cup', 6, 28, -2.3, 7.7, [7, 7]);
  Assert.ok(Api.RimContainer(Prism(TallCup), []), 'a 10 cm cup 7 cm across');
  const LowCup = Obj('paper cup', 6, 28, -2.3, 3.7, [8, 8]);
  const Holder = Obj('cup holder', 6, 28, -2.3, 1.7, [10, 10]);
  Assert.equal(Api.RimContainer(Prism(LowCup), []), null, 'a wide 6 cm cup alone on the desk');
  const InHolder = Api.RimContainer(Prism(LowCup), [Prism(Holder)]);
  Assert.ok(InHolder?.Holder, 'the same cup standing in a holder');
  Assert.equal(InHolder.WantedLiftCm, Math.max(Rules.RimMinLiftCm, Number((Holder.topZ - LowCup.z + Rules.RimLiftClearCm).toFixed(1))));
  // A short object merely beside it is no holder (the 18:53 coffee cup's tape roll).
  const Tape = Obj('tape roll', 13, 28, -2.3, 1.7, [4, 4]);
  Assert.equal(Api.RimContainer(Prism(LowCup), [Prism(Tape)]), null, 'beside a tape roll');
  Assert.equal(Api.RimContainer(Prism(Obj('cup holder', 6, 28, -2.3, 7.7, [7, 7])), []), null, 'a holder');
  Assert.equal(Api.RimContainer(Prism(Obj('cup lid', 6, 28, -2.3, 7.7, [7, 7])), []), null, 'a lid');
  // The task's word counts too: "grab the can" bound to a "coffee cup" (18:53, TestGraspReplay.mjs) is a can, no rim.
  Assert.equal(Api.RimNamed('coffee cup', 'can'), false);
  Assert.equal(Api.RimNamed('paper cup', 'paper cup'), true);
  Assert.equal(Api.RimNamed('cylinder', 'cup'), true);
  Assert.equal(Api.RimNamed('cup', null), true);
  Assert.equal(Api.RimNamed('water bottle', null), false);
  Assert.equal(Api.RimContainer(Prism(TallCup), [], 'can'), null, 'a tall "cup" the task calls a can');
});

Test('a rim plan keeps the re-measure from stopping it for its own descent (no solid-box corridor)', () => {
  const Previous = { Source: Cup, At: 0, Key: Api.GraspPlanKey(Home, 'up'), Reach: CupReach };
  // Re-measured with the gripper over its rim, 1.5 cm off (the part the camera sees past the gripper).
  const Over = { ...Cup, x: Cup.x + 1.5, sizeCm: [5, 4], validFraction: 0.4 };
  const Verdict = Api.KeepOrReplan(Previous, Over, CupPlan.Grasp, false, Api.GraspPlanKey(Home, 'up'));
  Assert.equal(Verdict.Keep, true);
  Assert.equal(Verdict.Corridor ?? null, null);
});

Test('the rim search stops at RimSearchMs and the old planner takes the cup (Q22: 14.5 s on a partial reading)', () => {
  Assert.equal(Rules.RimSearchMs, 4000);
  const Kept = Rules.RimSearchMs;
  Rules.RimSearchMs = -1;
  try {
    const Started = performance.now();
    const Plan = Reach(Cup).Plan;
    Assert.ok(Plan, 'the old planner still plans it');
    Assert.ok(!Plan.Rim, 'no rim plan');
    Assert.match(Plan.RimMissed ?? '', /no rim pose planned within/);
    Assert.ok(performance.now() - Started < 15000);
  } finally { Rules.RimSearchMs = Kept; }
});
