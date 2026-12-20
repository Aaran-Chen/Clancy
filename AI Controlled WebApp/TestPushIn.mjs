import { build as Build } from 'esbuild';
import { readFileSync as ReadFile } from 'node:fs';
import { createRequire as CreateRequire } from 'node:module';
import { test as Test } from 'node:test';
import Assert from 'node:assert/strict';
import Path from 'node:path';
import { fileURLToPath as FilePath } from 'node:url';

// THE PUSH-IN APPROACH (src/lib/GraspPlan.ts GraspRules.PushIn, AiMeasurements.ts NextPlannedGraspStep, GraspRetry.ts).
// 2026-11-13, Aaran: "I think you overdid whatever build thing that makes the gripper go farther into the object. Maybe what
// you can do is you can start by getting to the object's Y level and then pushing into the object to the point where you
// actually move the object a little. So you can actually guarantee that the object is resting closest to the gripper,
// instead of going above and then down."
// That day (back end/captures/2026-11-13/recording, 14:45-14:48 "grabe the tube thing") the camera put the hollow black tube at
// X -2.1, Y 36.4 (its far rim; it stood at X -2.2, Y 33.6), the plan put the jaws for a tube there, the tip came down 3.4 cm
// past the tube's far edge and the close shoved it aside. Replayed here from that logged measurement on the planner's own
// plans: no bridge, no hardware, no capture files.
const Root = Path.dirname(FilePath(import.meta.url));
const Bundle = await Build({ stdin: { contents: ReadFile(Path.join(Root, 'src/App.tsx'), 'utf8')
  + '\nexport { parseAiResponse as ParseResponse, validateAiMotionProposal as Validate, buildAiSystemPrompt as AiPrompt, ikCommand as IkCommand, motionRecord as MotionRecord };'
  + '\nexport * from "./lib/ContactAdvance";'
  + '\nexport { MotionAnomaly } from "./lib/AppPlannedSteps";'
  + '\nexport { DescribeMotionFact } from "./lib/AiTaskLoop";'
  + '\nexport * from "./lib/GraspRetry";'
  + '\nexport { GraspRules, NeighbourObjects, PushInAt, PushInEntered, OnPushInLine, IsPushInAdvance, PushInMaxMoveCm, GripperSamples, DeepestContact, KeepOrReplan, GraspPlanKey,'
  + ' OnPlannedDescent, GraspGuardReason, PlanMotionContact, TapeCorrection, PlanPointsText, GraspPrism } from "./lib/GraspPlan";'
  + '\nexport { TaskObjectReachability, NextPlannedGraspStep, PlannedStepOf, BuildGraspGuard, PushInAboveJson, PushInAdvanceJson } from "./lib/AiMeasurements";'
  + '\nexport { StepNeedsModel } from "./lib/AppPlannedSteps";'
  + '\nexport { CadForward, CadPitch } from "./lib/CadKinematics";'  + '\nexport { INITIAL_SERVOS, mirrorDisplayPoint, modelPointFromDisplayPoint, currentAngles, rawFromAngle, fractionToRaw, rawToFraction } from "./lib/robotModel";',
  resolveDir: Path.join(Root, 'src'), loader: 'tsx' }, bundle: true, platform: 'node', format: 'cjs', write: false, loader: { '.css': 'empty' }, logLevel: 'error' });
globalThis.window ??= { location: { hostname: 'localhost' } };
const Module = { exports: {} };
new Function('require', 'module', 'exports', Bundle.outputFiles[0].text)(CreateRequire(import.meta.url), Module, Module.exports);
const Api = Module.exports, Rules = Api.GraspRules;

const Snapshot = Raw => { const Servos = structuredClone(Api.INITIAL_SERVOS);
  for (const [Name, Value] of Object.entries(Raw)) Object.assign(Servos[Name], { presentRaw: Value, targetRaw: Value, guiAngleRaw: null }); return Servos; };
const Obj = (label, x, y, z, topZ, sizeCm, supportZMeasured, validFraction, Extra = {}) => ({ label, x, y, z, topZ, heightCm: topZ - z, sizeCm,
  depthMeasured: true, extrapolated: false, unstable: false, supportMeasured: true, supportZMeasured, validFraction, supportBranch: 'desk',
  taskMatch: false, taskQueryOnly: false, refined: false, outsideCalibrationCm: 0, armFraction: 0, ...Extra });
// The 14:45:45 /locate frame from Home and the servos at Home (TestGraspRetry.mjs has the same).
const Tube = Obj('black cup', -2.13, 36.35, -3.45, 2.89, [6.4, 3.2], -3.45, 0.736, { taskMatch: true, outsideCalibrationCm: 0.8 });
const Frame = [Tube, Obj('orange cloth', 13.64, 12.85, -9.35, -4.71, [12.8, 7.8], -9.64, 0.896, { supportBranch: 'bin', outsideCalibrationCm: 6.8 }),
  Obj('white controller', -8.03, 18.69, -9.07, -3.1, [12.8, 7.4], -8.93, 0.778, { supportBranch: 'bin', outsideCalibrationCm: 9.7 })];
const Home = Snapshot({ shoulder_pan: 3474, shoulder_lift: 3200, elbow_flex: 2687, wrist_flex: 854, wrist_roll: 1529, gripper: 704 });
const Planned = (Context = {}, Object_ = Tube, Kind = 'tube thing') => Api.TaskObjectReachability(Object_, { Servos: Home, ElbowMode: 'up', ClearanceCm: 0.7, ...Context },
  { Others: Api.NeighbourObjects(Frame, Object_), Kind, Label: Kind });
const Before = Planned();                       // as every plan before 2026-11-13: no push-in asked for
const Reach = Planned({ PushIn: true });        // the page's context once the bridge reports its contact advance
const Plan = Reach.Plan, Push = Plan?.PushIn;
const Gap = (A, B) => Math.hypot(A.x - B.x, A.y - B.y, A.z - B.z);
const TipOf = Angles => { const Joints = Api.CadForward(Angles).Joints; return Api.mirrorDisplayPoint(Joints[Joints.length - 1]); };
const Lerp = (From, To, S) => { const Angles = { ...From };
  for (const Name of ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex']) Angles[Name] = From[Name] + S * (To[Name] - From[Name]); return Angles; };
const AlongLine = Cm => ({ x: Plan.Grasp.x + Cm * Push.Axis.x, y: Plan.Grasp.y + Cm * Push.Axis.y, z: Plan.Grasp.z });
const Jaws = (Fraction, Extra = {}) => ({ GripperFraction: Fraction, Closed: false, Held: null, RollRaw: 1529, ...Extra });
const Step = (Tip, Grasp, Of = Plan) => Api.NextPlannedGraspStep(Of, Tip, Grasp, 'tube thing');
const JsonOf = Text => JSON.parse(Text.slice(Text.indexOf('"motion_proposal":') + 18, Text.indexOf('}.', Text.lastIndexOf('"motion_proposal":')) + 1).replace(/\}\.$/, '}'));
// A standing round object's disc (a 48-gon, as the planner's), where it really stood.
const Disc = (Centre, Diameter, Extra) => ({ Label: 'the real tube', Centre, SizeCm: [Diameter, Diameter], BaseZ: Tube.z, TopZ: Tube.topZ, SupportZ: Tube.z,
  Footprint: Array.from({ length: 48 }, (_, I) => ({ x: Centre.x + Diameter / 2 * Math.cos(2 * Math.PI * I / 48), y: Centre.y + Diameter / 2 * Math.sin(2 * Math.PI * I / 48) })), ...Extra });
// It stood 2.7 cm nearer the arm than measured (TestGraspRetry.mjs: X -2.2, Y 33.6 by its rim in the same depth frame); 6.4 cm across as measured.
const RealTube = Disc({ x: -2.2, y: 33.6 }, 6.4);

Test('asked for, the tube is planned with a level wrist and a push-in: an approach point drawn back along the fingers, a point above it, and a bounded stop', () => {
  Assert.equal(Reach.Kind, 'graspable', Reach.Text);
  Assert.ok(Push, `a push-in: ${Plan.PushInMissed}`);
  Assert.equal(Plan.WristPreset.Name, 'horizontal');
  Assert.ok(Math.abs(Plan.Pitch) <= Rules.PushInMaxPitchDeg, `wrist ${Plan.Pitch}`);
  // The advance's direction: level, a unit vector, away from the arm (the model frame's origin is the pan axis).
  Assert.ok(Math.abs(Math.hypot(Push.Axis.x, Push.Axis.y) - 1) < 1e-9);
  const Base = Api.mirrorDisplayPoint({ x: 0, y: 0, z: 0 }), Out = { x: Plan.Grasp.x - Base.x, y: Plan.Grasp.y - Base.y };
  Assert.ok((Out.x * Push.Axis.x + Out.y * Push.Axis.y) / Math.hypot(Out.x, Out.y) > 0.95, 'the advance runs outward from the arm, along its reach');
  // The approach point: the grasp point drawn back PushInClearCm along it, at the grasp height; the point above it at the hover height.
  Assert.equal(Push.ShortCm, Rules.PushInClearCm);
  Assert.ok(Gap(Push.Start, AlongLine(-Rules.PushInClearCm)) <= 0.08, 'the approach point is the grasp point drawn back (rounded to 0.1 cm)');
  Assert.equal(Push.Start.z, Plan.Grasp.z);
  Assert.deepEqual(Push.Above, { ...Push.Start, z: Plan.Hover.z });
  // The stop: PushInPushCm past the grasp point and no farther, at the grasp height.
  Assert.equal(Push.PushCm, Rules.PushInPushCm);
  Assert.ok(Gap(Push.Stop, AlongLine(Rules.PushInPushCm)) <= 0.08);
  Assert.equal(Push.Stop.z, Plan.Grasp.z);
  // The checked poses stand at those points, and the joint-linear way in (the bridge's) is straight.
  for (const [Name, Point] of [['Above', Push.Above], ['Start', Push.Start], ['Stop', Push.Stop]]) Assert.ok(Gap(TipOf(Push.Poses[Name]), Point) <= 0.15, `${Name}: ${Gap(TipOf(Push.Poses[Name]), Point)}`);
  for (let Index = 0; Index <= 20; Index++) {
    const At = Api.PushInAt(Plan, TipOf(Lerp(Push.Poses.Start, Push.Poses.Stop, Index / 20)));
    Assert.ok(Math.hypot(At.Across, At.Up) <= Rules.PushInBowCm, `the way in bows ${Math.hypot(At.Across, At.Up)} cm`);
  }
  // The plan keeps its hover and grasp points (the height the jaws rise to after a miss), and says the push-in in its points.
  Assert.equal(Plan.Hover.x, Plan.Grasp.x);
  Assert.match(Api.PlanPointsText(Plan), /approach point .* push in level until contact, at most to/);
  Assert.match(Reach.Text, /PUSH-IN: APPROACH POINT .* PUSH STOP .* until contact/);
});

Test('not asked for, or switched off, the plan is the hover and descent as before; a wrist that is not level gets no push-in and says why', () => {
  Assert.equal(Before.Plan.PushIn, undefined);
  Assert.equal(Before.Plan.PushInMissed, undefined);
  Assert.doesNotMatch(Before.Text, /PUSH-IN/);
  Rules.PushIn = false;
  try {
    const Off = Planned({ PushIn: true });
    Assert.equal(Off.Plan.PushIn, undefined);
    Assert.deepEqual([Off.Plan.Grasp, Off.Plan.Pitch], [Before.Plan.Grasp, Before.Plan.Pitch], 'the plan before the push-in');
  } finally { Rules.PushIn = true; }
  // The task's or the AI's own preset stands (WristPreset.ts): at 45 deg down the jaws come down as before.
  const Angled = Planned({ PushIn: true, WristPreset: 'angled', WristPresetBy: 'ai' });
  Assert.equal(Angled.Plan.WristPreset.Name, 'angled');
  Assert.equal(Angled.Plan.PushIn, undefined);
  Assert.match(Angled.Plan.PushInMissed, /is not level/);
  Assert.match(Step({ x: 5, y: 15, z: 7 }, Jaws(0.05), Angled.Plan), /go to the HOVER POINT, straight above the grasp point/);
  // A low object stays from above (Auto's own order), with no level attempt before it.
  const Lid = Obj('lid', 2, 33, -2.3, -0.8, [6, 6], -2.3, 0.9, { taskMatch: true });
  const Low = Api.TaskObjectReachability(Lid, { Servos: Home, ElbowMode: 'up', ClearanceCm: 0.7, PushIn: true }, { Others: [], Kind: 'lid', Label: 'lid' });
  if (Low.Plan) { Assert.equal(Low.Plan.PushIn, undefined); Assert.notEqual(Low.Plan.WristPreset?.Name, 'horizontal'); }
});

Test('the steps: open and go above the approach point, straight down to it, push in until contact, close and lift', () => {
  const Open = Plan.OpenFraction;
  // From Home, the jaws closed: one chained motion to the point above the approach point, the gripper opening on the way.
  const First = Step({ x: 5, y: 15, z: 7 }, Jaws(0.05));
  Assert.match(First, /open the gripper to \d+% and go to the point above the APPROACH POINT .* as ONE chained motion/);
  Assert.deepEqual(JsonOf(First), { target_cm: Push.Above, wrist_pitch_degrees: Plan.Pitch, gripper_before: Open });
  Assert.equal(Api.StepNeedsModel(First, JSON.stringify(JsonOf(First))), null, 'the app runs it itself');
  // Above it, the jaws open: straight down to the approach point, its own motion, the wrist held.
  const Down = Step({ ...Push.Above, x: Push.Above.x + 0.2 }, Jaws(Open));
  Assert.match(Down, /the tip is above the APPROACH POINT: descend straight down to it/);
  const DownJson = JsonOf(Down);
  Assert.equal(DownJson.wrist_pitch_degrees, Plan.Pitch);
  Assert.ok(Math.abs(DownJson.move_delta_cm.up - (Push.Start.z - Push.Above.z)) < 0.05 && Math.abs(DownJson.move_delta_cm.left + 0.2) < 0.05, JSON.stringify(DownJson));
  Assert.equal(DownJson.until_contact, undefined);
  // At the approach point (the arm stops a few mm off it): the contact advance, to the PUSH STOP and no farther.
  const In = Step({ x: Push.Start.x + 0.3, y: Push.Start.y - 0.4, z: Push.Start.z - 0.5 }, Jaws(Open));
  Assert.match(In, /the open jaws are at the APPROACH POINT: push in level along the fingers until the gripper meets the tube thing/);
  Assert.deepEqual(JsonOf(In), { target_cm: Push.Stop, wrist_pitch_degrees: Plan.Pitch, until_contact: true });
  Assert.equal(Api.StepNeedsModel(In, JSON.stringify(JsonOf(In))), null);
  // The bridge stopped it on contact 1.2 cm before the grasp point: the close, where the arm stopped, chained with the lift.
  const Ran = Contact => ({ Advance: { Target: Push.Stop, Contact } });
  const Stopped = Step(AlongLine(-1.2), Jaws(Open, Ran(true)));
  Assert.match(Stopped, /the push-in stopped on contact 1\.2 cm before the GRASP POINT, so the tube thing rests against the gripper between the open jaws: close the gripper and lift as ONE chained motion/);
  Assert.deepEqual(JsonOf(Stopped), { move_delta_cm: { left: 0, farther: 0, up: Rules.LiftCm }, gripper_before: 0 });
  // ... even where it met it in the first centimetre of the advance (an object much nearer than measured).
  Assert.match(Step(AlongLine(-Push.ShortCm + 0.6), Jaws(Open, Ran(true))), /the push-in stopped on contact 2\.9 cm before the GRASP POINT/);
  // No contact, and the tip at the stop: the close too.
  Assert.match(Step(AlongLine(Push.PushCm - 0.4), Jaws(Open, Ran(false))), /the push-in reached the PUSH STOP with the open jaws either side of the tube thing: close the gripper and lift/);
  // Stopped partway with no contact (a Stop, a hold): the rest of the way, the same bounded move.
  const Rest = Step(AlongLine(-0.8), Jaws(Open));
  Assert.match(Rest, /short of the PUSH STOP and the bridge reported no contact: push in the rest of the way/);
  Assert.deepEqual(JsonOf(Rest).target_cm, Push.Stop);
  // The jaws are never opened low beside it: at the approach point with them closed, the tip rises first.
  Assert.match(Step(Push.Start, Jaws(0.05)), /less open than the GRASP PLAN's \d+% with the tip low beside the tube thing: rise straight up to the HOVER POINT height/);
  // Low beside it off the line: up first. Holding the point above the approach point but off it: ask, the same move would not move the arm.
  Assert.match(Step({ x: Push.Start.x + 2.5, y: Push.Start.y, z: Push.Start.z }, Jaws(Open)), /not on the push-in line: rise straight up first/);
  Assert.match(Step({ x: Push.Above.x + 1.6, y: Push.Above.y, z: Push.Above.z }, Jaws(Open, { Held: { Point: Push.Above, Pitch: Plan.Pitch } })), /reply ask: the arm holds the point above the APPROACH POINT/);
  // After the close the steps are every plan's: the jaws stopped partway and lifted; closed on nothing, up to the hover height.
  Assert.match(Step({ ...AlongLine(-1.2), z: Plan.Grasp.z + Rules.LiftCm }, { ...Jaws(0.35), Closed: true }), /it is lifted/);
  Assert.match(Step(AlongLine(-1.2), { ...Jaws(0.02), Closed: true }), /the jaws closed all the way, so they missed it\. Rise straight up/);
});

Test('the bound: no step sends the tip past the PUSH STOP, and the way in is the clearance and the push, 5 cm in all', () => {
  const Open = Plan.OpenFraction, Stops = [];
  for (let Cm = -Push.ShortCm - 1; Cm <= Push.PushCm + 0.9; Cm += 0.25) {
    for (const Extra of [{}, { Advance: { Target: Push.Stop, Contact: false } }, { Advance: { Target: Push.Stop, Contact: true } }]) {
      const Text = Step(AlongLine(Cm), Jaws(Open, Extra));
      if (!Text.includes('"target_cm"')) continue;
      const At = Api.PushInAt(Plan, JsonOf(Text).target_cm);
      Stops.push(At.Along);
      Assert.ok(At.Along <= Push.PushCm + 0.08, `a step from ${Cm} cm aims ${At.Along} cm past the grasp point`);
    }
  }
  Assert.ok(Stops.length > 5);
  Assert.ok(Math.abs(Gap(Push.Start, Push.Stop) - (Rules.PushInClearCm + Rules.PushInPushCm)) <= 0.15);
  Assert.equal(Api.PushInMaxMoveCm(), Rules.PushInClearCm + Rules.PushInPushCm);
  Assert.ok(Rules.PushInPushCm <= 2 && Rules.PushInClearCm >= 2.7 + 0.5, 'a small push, and a clearance over the 2.7 cm the tube read too far');
});

Test('2026-11-13 replayed: the old descent put the jaws past the tube where it really stood; the push-in comes down around it and stops on it on the way in', () => {
  // The plan as it was (hover and descent at the grasp point, the depth from the measurement): its fixed pad comes down
  // more than 3 cm past the real tube (logged: "the tip went 3.4 cm past the tube's far edge", and the close shoved it aside).
  const Old = Before.Plan, Radius = RealTube.SizeCm[0] / 2;
  Assert.ok(Math.hypot(Old.Grasp.x - RealTube.Centre.x, Old.Grasp.y - RealTube.Centre.y) - Radius > 3, 'the old grasp point is past the real tube');
  // The push-in's approach point: the pad past the real tube's middle along the fingers (the jaws reach around it), the
  // fixed jaw beside it, and every gripper part clear of it all the way down from above (it comes down either side of it).
  const FromCentre = { x: Push.Start.x - RealTube.Centre.x, y: Push.Start.y - RealTube.Centre.y };
  Assert.ok(FromCentre.x * Push.Axis.x + FromCentre.y * Push.Axis.y >= Rules.StraddleCm, 'the jaws reach around the real tube at the approach point');
  Assert.ok(Math.abs(-FromCentre.x * Push.Axis.y + FromCentre.y * Push.Axis.x) > Radius + 0.5, 'the fixed jaw stands beside it, not on it');
  const JawDegs = Plan.Poses.JawDegs;
  for (const S of [0, 0.25, 0.5, 0.75, 1]) {
    Assert.equal(Api.DeepestContact(Api.GripperSamples(Lerp(Push.Poses.Above, Push.Poses.Start, S), JawDegs), [RealTube], 0), null, `the descent to the approach point at ${S}`);
  }
  // The advance: the first pose that touches the real tube is where the contact advance stops (or, unfelt, where the push begins).
  let Contact = null;
  for (let Index = 0; Index <= 200 && !Contact; Index++) {
    const Angles = Lerp(Push.Poses.Start, Push.Poses.Stop, Index / 200);
    const Hit = Api.DeepestContact(Api.GripperSamples(Angles, JawDegs), [RealTube], 0);
    if (Hit) Contact = { Hit, At: Api.PushInAt(Plan, TipOf(Angles)) };
  }
  Assert.ok(Contact, 'the gripper meets the real tube before the PUSH STOP');
  // Before the grasp point: the plan's depth came from a reading 2.7 cm too far, the contact's from the tube itself.
  Assert.ok(Contact.At.Along < 0, `contact ${Contact.At.Along} cm from the grasp point (${Contact.Hit.Part})`);
  Assert.ok(Contact.At.Along > -Push.ShortCm + 0.2, `and after the approach point: the jaws came down short of it (${Contact.At.Along}, ${Contact.Hit.Part})`);
  // About the 2.7 cm before the grasp point that the reading was off by (less the room the plan keeps around the widest it may be).
  Assert.ok(Math.abs(Contact.At.Along + 2.7) <= 1.6, `contact ${Contact.At.Along} cm from the grasp point`);
  // Stopped there, the gripper has not gone into it at all; pushed on unfelt (a light tube), it is carried at most to the stop.
  const Carried = Push.PushCm - Contact.At.Along;
  Assert.ok(Carried <= Api.PushInMaxMoveCm(), `carried ${Carried} cm at most`);
  // The step at that stop: the close, with no word of a miss; the old plan's tip had gone 2.7 cm farther than that.
  const Stopped = Step(AlongLine(Contact.At.Along), Jaws(Plan.OpenFraction, { Advance: { Target: Push.Stop, Contact: true } }));
  Assert.match(Stopped, /stopped on contact .* before the GRASP POINT, so the tube thing rests against the gripper between the open jaws: close the gripper and lift/);
});

Test('the retry: the intended push is not a failed attempt; a big push, a sideways shove and a miss still are', () => {
  const Source = { x: Tube.x, y: Tube.y }, Open = Plan.OpenFraction;
  const Moved = (Along, Across = 0) => ({ x: Source.x + Along * Push.Axis.x - Across * Push.Axis.y, y: Source.y + Along * Push.Axis.y + Across * Push.Axis.x });
  const Signals = (Extra = {}) => ({ Label: 'tube thing', Plan, Tip: AlongLine(Push.PushCm - 0.3), GripperFraction: Open, Closed: false, GraspHold: false, JawsMissed: false,
    Source, Measured: null, Left: null, LastTarget: Push.Stop, Engaged: true, AttemptMotions: 3, ...Extra });
  const Kind = Extra => Api.DetectGraspFailure(Signals(Extra))?.Kind ?? null;
  const Read = (Along, Across = 0, Near = true) => ({ Measured: { ...Moved(Along, Across), Partial: false, Near } });
  // Entered, the object read 1 to 5 cm farther along the push (and the reading's own wander beside the gripper): as planned.
  for (const Along of [0.5, 1.5, 3.2, 4.0, Api.PushInMaxMoveCm()]) Assert.equal(Kind(Read(Along, 0.8)), null, `pushed ${Along} cm along the line`);
  Assert.equal(Api.PushedCm(Plan, AlongLine(0), Source, Moved(3.2, 0.8)).toFixed(2), '0.80');
  // The 14:46 push itself (3 cm aside, as the old close shoved it): still a failed attempt, and one read clear of the gripper at 1.5 cm.
  Assert.equal(Kind(Read(0.5, 3.4)), 'object_moved');
  Assert.equal(Kind(Read(0.2, 1.8, false)), 'object_moved');
  // Farther than the push can have carried it, or back toward the arm: not the push's doing.
  Assert.equal(Kind(Read(Api.PushInMaxMoveCm() + 3.5)), 'object_moved');
  Assert.match(Api.DetectGraspFailure(Signals(Read(Api.PushInMaxMoveCm() + 3.5))).Text, /pushed away: .* not along the push-in \(which carries it at most 5\.0 cm toward its PUSH STOP\)/);
  Assert.equal(Kind(Read(-3.5)), 'object_moved');
  // Before the fingers entered (above the approach point), nothing has pushed it: any such move counts in full, as on any plan.
  Assert.equal(Kind({ ...Read(3.5), Tip: Push.Above, LastTarget: Push.Above }), 'object_moved');
  Assert.equal(Api.PushedCm(Before.Plan, AlongLine(0), Source, Moved(3.5)).toFixed(2), '3.50');
  // The advance ends where it met the object: the tip short of the stop is no overshoot; off the line or past the stop is.
  Assert.equal(Kind({ Tip: AlongLine(-2.6) }), null);
  Assert.equal(Kind({ Tip: { ...AlongLine(-1), x: AlongLine(-1).x + 2.4 } }), 'overshoot');
  Assert.equal(Kind({ Tip: AlongLine(Push.PushCm + 1.4) }), 'overshoot');
  // The descent to the approach point missed across the desk: an overshoot, as any descent.
  Assert.equal(Kind({ Tip: { ...Push.Start, x: Push.Start.x + 2.3 }, LastTarget: Push.Start }), 'overshoot');
  Assert.equal(Kind({ Tip: { ...Push.Start, x: Push.Start.x + 0.6 }, LastTarget: Push.Start }), null);
  // A miss is a miss: closed all the way on nothing, pushed or not.
  Assert.equal(Kind({ JawsMissed: true, Closed: true, GripperFraction: 0.02 }), 'closed_on_nothing');
  Assert.equal(Kind({ Closed: true, GripperFraction: 0.02, ...Read(2) }), 'closed_on_nothing');
  // And the jaws holding it after the lift: nothing failed.
  Assert.equal(Kind({ Closed: true, GraspHold: true, GripperFraction: 0.4, Tip: { ...AlongLine(0), z: Plan.Grasp.z + Rules.LiftCm } }), null);
  // The retreat after a failed push-in rises to the hover height before Home, as from any plan.
  const Retreat = Api.NextRetreat(Api.BeginRetreat(Api.NewGraspRetry(), { Kind: 'closed_on_nothing', Text: '' }, null), Plan, AlongLine(0), { ...Jaws(0.02), Closed: true });
  Assert.equal(Retreat.Kind, 'rise');
  Assert.ok(Math.abs(Retreat.ToZ - Plan.Hover.z) < 0.6);
});

Test('the plan lock and the guard: a pushed re-measure keeps the plan with no corridor, and the advance into the object is the plan\'s own move', () => {
  const Key = Api.GraspPlanKey(Home, 'up'), State = { Source: Tube, At: 0, Key, Reach };
  const Pushed = { ...Tube, x: Tube.x + 2 * Push.Axis.x, y: Tube.y + 2 * Push.Axis.y };
  // Entered: the reading 2 cm along the push is the pushed tube, not one that moved into the gripper's way.
  const After = Api.KeepOrReplan(State, Pushed, AlongLine(0.5), false, Key);
  Assert.equal(After.Keep, true);
  Assert.equal(After.Corridor, null);
  // At the approach point, before the push: a reading that came into the jaws' way in is still held against the plan's
  // own way in (its fingers; the palm is meant to meet it). (A best-effort plan has no corridor: its warnings say it may touch.)
  const Sure = { ...Plan, Warnings: undefined }, SureState = { ...State, Reach: { ...Reach, Plan: Sure } };
  const Read = () => [1, -1].map(Sign => Api.KeepOrReplan(SureState, { ...Tube, x: Tube.x - Sign * 3.4 * Push.Axis.y, y: Tube.y + Sign * 3.4 * Push.Axis.x }, Push.Start, false, Key));
  // (As a warning only since 2026-12-03, GraspRules.CorridorStops false: said in the plan's note, no corridor, the steps go on.)
  const Warned = Read();
  Assert.ok(Warned.every(Verdict => Verdict.Keep && !Verdict.Corridor), 'kept, and nothing stops the steps');
  Assert.ok(Warned.some(Verdict => /WARNING only/.test(Verdict.Note ?? '')), 'the reading in the way of a finger is said as a warning');
  // (The rule turned back on: the corridor as before.)
  Api.GraspRules.CorridorStops = true;
  const Hits = Read();
  Api.GraspRules.CorridorStops = false;
  Assert.ok(Hits.every(Verdict => Verdict.Keep), 'the gripper beside it: the plan is kept');
  Assert.ok(Hits.some(Verdict => Verdict.Corridor), 'a tube read 3.4 cm across the jaws is in a finger\'s way in');
  // The way in is judged without the palm (it is meant to meet the object): what stands in a finger's way is a finger's.
  for (const Verdict of Hits) if (Verdict.Corridor) Assert.doesNotMatch(Verdict.Corridor.Why, /palm/);
  // The guard: the advance from the approach point to the stop runs along the plan's own line, so the object it pushes is not held against it.
  const Guard = { Prisms: [{ ...Plan.Prism, Role: 'task' }], TaskPrism: Plan.Prism, Plan, Refusal: null, Held: false, Intent: 'grasp', TaskLabel: 'tube thing', Step: null };
  Assert.equal(Api.OnPlannedDescent(Guard, Push.Start, Push.Stop, Plan.Pitch), true);
  Assert.equal(Api.OnPlannedDescent(Guard, AlongLine(-1), Push.Stop, Plan.Pitch), true, 'and the rest of the way after a stop');
  Assert.equal(Api.OnPlannedDescent(Guard, Push.Start, { ...Push.Stop, x: Push.Stop.x + 1.5 }, Plan.Pitch), false, 'not a move off the line');
  Assert.equal(Api.OnPlannedDescent(Guard, Push.Start, AlongLine(Push.PushCm + 2), Plan.Pitch), false, 'nor one past the stop');
  Assert.equal(Api.OnPlannedDescent({ ...Guard, Plan: Before.Plan }, Push.Start, Push.Stop, Plan.Pitch), false, 'nor on a plan without a push-in');
  const Target = { ...Api.modelPointFromDisplayPoint(Push.Stop), wristPitch: Plan.Pitch };
  Assert.equal(Api.GraspGuardReason(Target, Push.Poses.Stop, Push.Poses.Start, 0, Guard), null, 'the advance passes the guard');
  // The same move 1.5 cm aside is checked against the tube like any move.
  const Aside = { ...Api.modelPointFromDisplayPoint({ ...Push.Stop, x: Push.Stop.x + 1.5 }), wristPitch: Plan.Pitch };
  const AsideAngles = { ...Push.Poses.Stop, shoulder_pan: Push.Poses.Stop.shoulder_pan + 2 };
  Assert.match(Api.GraspGuardReason(Aside, AsideAngles, Push.Poses.Start, 0, Guard) ?? '', /would .* the tube thing|below the tube thing's top/);
});

Test('the tape check moves the push-in with the plan', () => {
  const Moved = Api.TapeCorrection(Plan, { x: 0.6 * Plan.JawAxis.x, y: 0.6 * Plan.JawAxis.y, z: 0 }, null).Plan;
  const Shift = { x: Moved.Grasp.x - Plan.Grasp.x, y: Moved.Grasp.y - Plan.Grasp.y };
  Assert.ok(Math.hypot(Shift.x, Shift.y) > 0.3, 'the plan moved');
  for (const Name of ['Start', 'Stop', 'Above']) {
    Assert.ok(Math.abs(Moved.PushIn[Name].x - Plan.PushIn[Name].x - Shift.x) <= 0.11 && Math.abs(Moved.PushIn[Name].y - Plan.PushIn[Name].y - Shift.y) <= 0.11, Name);
  }
  Assert.equal(Moved.PushIn.Poses, null);
});

// --- The page and the bridge's contact advance (src/lib/ContactAdvance.ts, App.tsx) ---------------------------

const Reply = Motion => `{"response_to_user":"","task_status":"continue","motion_proposal":${Motion}}`;
const ModelTip = Point => ({ ...Api.modelPointFromDisplayPoint(Point), wristPitch: Plan.Pitch });
const BridgeRecord = (Contact, Extra = {}) => ({ contact: Contact, target_cm: Api.modelPointFromDisplayPoint(Push.Stop), wrist_pitch: Plan.Pitch,
  tip_cm: Api.modelPointFromDisplayPoint(AlongLine(-1.2)), short_cm: 2.7, at_s: 1, speed_percent: 10, load_peak: { elbow_flex: 240 }, ...Extra });

Test('the advance step reads as a contact advance, on its own, and is sent as one only to a bridge that has it', () => {
  const AtStart = ModelTip(Push.Start);
  const Parsed = Api.ParseResponse(Reply(Api.PushInAdvanceJson(Plan)), AtStart, Home).motion;
  Assert.equal(Parsed.untilContact, true);
  Assert.equal(Parsed.hasTargetMotion, true);
  Assert.equal(Parsed.chain ?? null, null);
  Assert.ok(Gap(Api.mirrorDisplayPoint(Parsed.target), Push.Stop) < 0.01);
  Assert.equal(Api.MotionRecord(Parsed).until_contact, true);
  // Every other step of the plan carries no flag: the move above the approach point, the descent, the close and lift.
  for (const Json of [Api.PushInAboveJson(Plan), '{"move_delta_cm":{"left":0,"farther":0,"up":-5.6},"wrist_pitch_degrees":-5.4}', '{"move_delta_cm":{"left":0,"farther":0,"up":6},"gripper_before":0.0}']) {
    const Motion = Api.ParseResponse(Reply(Json), AtStart, Home).motion;
    Assert.equal(Motion.untilContact, undefined, Json);
    Assert.equal(Api.MotionRecord(Motion).until_contact, undefined);
  }
  // Only the JSON's own true counts, and never chained with the gripper (a contact advance is a tip move on its own).
  const With = Extra => Api.ParseResponse(Reply(Api.PushInAdvanceJson(Plan).replace('"until_contact":true', Extra)), AtStart, Home).motion;
  for (const Extra of ['"until_contact":false', '"until_contact":"true"', '"until_contact":1']) Assert.equal(With(Extra).untilContact, undefined, Extra);
  Assert.equal(With('"until_contact":true,"gripper_before":0.3').untilContact, undefined);
  // The command: the flag beside the target, only when asked (the page asks only of a bridge that reports the contact advance).
  const Command = Api.IkCommand(Parsed.target, null, null, false, true);
  Assert.equal(Command.type, 'send_ik');
  Assert.equal(Command.until_contact, true);
  Assert.equal(Command.gripper_raw, undefined);
  Assert.equal('until_contact' in Api.IkCommand(Parsed.target, null, null, false, false), false);
  Assert.equal('until_contact' in Api.IkCommand(Parsed.target), false, 'every other tip move is as before');
  Assert.equal(Api.ContactStopVersion, 'contact-advance-v1');
  // A tip move along the push-in line toward the stop is the way in whatever its proposal says (a model that dropped the
  // flag, or aimed a little short): the page sends it as a contact advance. Nothing else is one.
  Assert.equal(Api.IsPushInAdvance(Plan, Push.Start, Push.Stop), true);
  Assert.equal(Api.IsPushInAdvance(Plan, AlongLine(-2), AlongLine(0)), true, 'the rest of the way, or to the grasp point');
  Assert.equal(Api.IsPushInAdvance(Plan, { ...Push.Start, x: Push.Start.x + 0.6, z: Push.Start.z - 0.5 }, Push.Stop), true, 'from where the arm stopped off the approach point');
  Assert.equal(Api.IsPushInAdvance(Plan, Push.Above, Push.Start), false, 'the descent');
  Assert.equal(Api.IsPushInAdvance(Plan, AlongLine(0), Push.Start), false, 'backing out');
  Assert.equal(Api.IsPushInAdvance(Plan, AlongLine(-1), { ...AlongLine(-1), z: Plan.Grasp.z + 6 }), false, 'the lift');
  Assert.equal(Api.IsPushInAdvance(Plan, Push.Start, { ...Push.Stop, x: Push.Stop.x + 2 }), false, 'a move off the line');
  Assert.equal(Api.IsPushInAdvance(Before.Plan, Push.Start, Push.Stop), false, 'a plan without a push-in');
  Assert.equal(Api.IsPushInAdvance(null, Push.Start, Push.Stop), false);
});

Test('every step of the push-in passes the app\'s own checks from where the step before it leaves the arm, with nothing to warn about', () => {
  // The arm at a pose of the plan, the jaws at Fraction (the IK joints from the pose's angles, as the bridge reports them).
  const ArmAt = (Angles, Fraction) => { const Servos = structuredClone(Home);
    for (const Name of ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex']) { const Raw = Api.rawFromAngle(Servos[Name], Angles[Name]); Object.assign(Servos[Name], { presentRaw: Raw, targetRaw: Raw }); }
    const Jaw = Api.fractionToRaw(Servos.gripper, Fraction); Object.assign(Servos.gripper, { presentRaw: Jaw, targetRaw: Jaw });
    return Servos; };
  const Check = (Servos, Extra = {}) => {
    const Angles = Api.currentAngles(Servos), Tip = TipOf(Angles);
    const Grasp = Jaws(Api.rawToFraction(Servos.gripper, Servos.gripper.presentRaw), Extra);
    const Text = Step(Tip, Grasp);
    const Read = Api.PlannedStepOf(`TASK OBJECT "tube thing": x.${Text} Coordinates in your earlier replies are stale: use only this measurement.`, Tip, Api.CadPitch(Angles));
    const Current = { ...Api.modelPointFromDisplayPoint(Tip), wristPitch: Api.CadPitch(Angles) };
    const Motion = Api.ParseResponse(Reply(Read.Json), Current, Servos).motion;
    const Guard = { Prisms: [{ ...Plan.Prism, Role: 'task' }], TaskPrism: Plan.Prism, Plan, Refusal: null, Held: false, Intent: 'grasp', TaskLabel: 'tube thing', Step: Read };
    return { Text, Motion, Verdict: Api.Validate(Motion, 'up', Servos, [], undefined, { Object: Tube, State: Grasp, Plan }, Guard) };
  };
  const Passes = (Name, Got, Words) => {
    Assert.match(Got.Text, Words, Name);
    Assert.equal(Got.Verdict.possible, true, `${Name}: ${Got.Verdict.issues.join(' ')}`);
    Assert.deepEqual(Got.Verdict.warnings, [], Name);
  };
  // 1. From Home, the jaws closed: open and go above the approach point.
  const First = Check(Home);
  Passes('above the approach point', First, /go to the point above the APPROACH POINT/);
  Assert.equal(First.Motion.chain.Order, 'before');
  // 2. Above it, the jaws open: straight down.
  Passes('the descent', Check(ArmAt(Push.Poses.Above, Plan.OpenFraction)), /descend straight down to it/);
  // 3. At the approach point: the contact advance, into the object it is meant to meet.
  const In = Check(ArmAt(Push.Poses.Start, Plan.OpenFraction));
  Passes('the push-in', In, /push in level along the fingers/);
  Assert.equal(In.Motion.untilContact, true);
  // 4. Where the bridge stopped it on contact, a third of the way in: the close and the lift.
  const Stopped = Check(ArmAt(Lerp(Push.Poses.Start, Push.Poses.Stop, 0.35), Plan.OpenFraction), { Advance: { Target: Push.Stop, Contact: true } });
  Passes('the close and lift', Stopped, /stopped on contact .* close the gripper and lift as ONE chained motion/);
  Assert.equal(Stopped.Motion.chain.Order, 'before');
  // ... and at the stop, having met nothing.
  Passes('the close and lift at the stop', Check(ArmAt(Push.Poses.Stop, Plan.OpenFraction), { Advance: { Target: Push.Stop, Contact: false } }), /reached the PUSH STOP .* close the gripper and lift/);
});

Test('the bridge\'s record of the advance: a stop on contact short of the target is a motion that went as planned; anything else short is not', () => {
  const Stop = Api.modelPointFromDisplayPoint(Push.Stop);
  const Advance = Api.ReadContactAdvance(BridgeRecord(true, { cause: 'stall', joint: 'elbow_flex' }));
  Assert.deepEqual([Advance.Contact, Advance.Cause, Advance.Joint, Advance.ShortCm], [true, 'stall', 'elbow_flex', 2.7]);
  Assert.ok(Gap(Advance.Target, Stop) < 1e-9);
  for (const Bad of [null, undefined, {}, { contact: true }, { contact: 'yes', target_cm: Stop }, { contact: true, target_cm: { x: 1, y: 'a', z: 2 } }]) Assert.equal(Api.ReadContactAdvance(Bad), null);
  const Sent = { UntilContact: true, Target: Stop };
  Assert.equal(Api.StoppedOnContact(Sent, Advance), true);
  Assert.equal(Api.StoppedOnContact(Sent, Api.ReadContactAdvance(BridgeRecord(false))), false, 'it arrived: nothing to excuse');
  Assert.equal(Api.StoppedOnContact({ ...Sent, UntilContact: false }, Advance), false, 'a plain move that stopped short');
  Assert.equal(Api.StoppedOnContact({ ...Sent, Target: { ...Stop, y: Stop.y + 1 } }, Advance), false, 'the record is another move\'s');
  Assert.equal(Api.StoppedOnContact(Sent, null), false, 'no record: stopped some other way');
  // The app's own next step runs after it: stopped 2.7 cm short on contact is no anomaly; without the contact it is one.
  const Motion = { MovedCm: 2.3, OffTargetCm: 2.7, Servos: [], Chain: null, Snapped: false, Tolerance: 12 };
  Assert.equal(Api.MotionAnomaly({ ...Motion, ContactStop: true }), null);
  Assert.match(Api.MotionAnomaly(Motion), /stopped 2\.7 cm from its target/);
  // ... even when the object stood at the approach point and stopped it at once.
  Assert.equal(Api.MotionAnomaly({ ...Motion, MovedCm: 0.1, OffTargetCm: 4.9, ContactStop: true }), null);
  // The model, when it is asked, is told what happened in plain words.
  Assert.match(Api.ContactAdvanceFact(Advance), /contact advance .* the bridge stopped it on contact 2\.7 cm short of its target \(the elbow flex stopped making progress\).* not a fault and not a miss/);
  Assert.match(Api.ContactAdvanceFact(Api.ReadContactAdvance(BridgeRecord(true, { cause: 'load', joint: 'shoulder_lift' }))), /the shoulder lift's load rose/);
  Assert.match(Api.ContactAdvanceFact(Api.ReadContactAdvance(BridgeRecord(false))), /reached its target without the bridge feeling contact/);
  Assert.equal(Api.ContactAdvanceFact(null), null);
  const Fact = Api.DescribeMotionFact({ Step: 3, StartTip: Push.Start, EndTip: AlongLine(-1.2), Target: Push.Stop, Servos: null, Contact: Api.ContactAdvanceFact(Advance) });
  Assert.match(Fact, /is now 2\.7 cm from that motion's target\. That motion was a contact advance/);
});

Test('the system prompt teaches the push-in and no longer asks for the nearer point', () => {
  const Prompt = Api.AiPrompt('', true, true, 'Behind'), Lines = Prompt.split('\n');
  const Rule = Lines.find(Line => Line.startsWith('PUSH-IN APPROACH:'));
  Assert.ok(Rule, 'the PUSH-IN APPROACH rule');
  for (const Words of ['above the APPROACH POINT', 'descend straight down to the APPROACH POINT', '"until_contact":true', 'stops by itself where the arm meets the object', 'at the latest at the PUSH STOP',
    'close and lift', 'is the plan working, not a failure', 'never add it to any other move']) Assert.ok(Rule.includes(Words), Words);
  // After the GRASP SEQUENCE, before GRASP CLOSE (which the grasp choices follow).
  const At = Lines.indexOf(Rule);
  Assert.ok(Lines[At - 1].startsWith('GRASP SEQUENCE:') && Lines[At + 1].startsWith('GRASP CLOSE:'));
  const Close = Lines[At + 1];
  Assert.match(Close, /^GRASP CLOSE: grab objects close\. Use the GRASP PLAN's grasp point exactly as given: never add standoff/);
  Assert.match(Close, /Never go deeper into the object than the plan either/);
  Assert.doesNotMatch(Prompt, /take the one nearer the object/);
});

Test('the model\'s line for a push-in plan says where the steps go, and each step reads back as the app reads any NEXT STEP', () => {
  const Line = Api.NextPlannedGraspStep(Plan, { x: 5, y: 15, z: 7 }, Jaws(0.05), 'tube thing');
  Assert.match(Reach.Text, /PUSH-IN: APPROACH POINT X -?\d+\.\d, Y \d+\.\d, Z -?\d+\.\d, then level to the PUSH STOP/);
  Assert.match(Line, /^ NEXT STEP of the grasp \(tip now X 5\.0, Y 15\.0, Z 7\.0; gripper 5% open\): open the gripper to 80% and go to the point above the APPROACH POINT \(3\.5 cm short of the GRASP POINT toward the arm, not above the tube thing's centre\), as ONE chained motion/);
  const Read = (Text, Anchor, Pitch) => Api.PlannedStepOf(`TASK OBJECT "tube thing": x.${Text} Coordinates in your earlier replies are stale: use only this measurement.`, Anchor, Pitch);
  const First = Read(Line, { x: 5, y: 15, z: 7 }, -40);
  Assert.deepEqual([First.Target, First.Pitch], [Push.Above, Plan.Pitch]);
  const In = Read(Step(Push.Start, Jaws(Plan.OpenFraction)), Push.Start, Plan.Pitch);
  Assert.deepEqual([In.Target, In.Pitch], [Push.Stop, Plan.Pitch]);
  Assert.match(In.Json, /"until_contact":true\}$/);
});

// 2026-11-14 07:01 "Grab the tube thing" (back end/captures/2026-11-14/recording/ai.jsonl, the /locate frame of depth
// sequence 501586 from Home): the push-in was asked for and refused, "with the wrist level, the open moving jaw would
// run into the tube thing on the way in instead of passing beside it", and the grasp went by the 45 deg wrist's hover
// and descent (grasp X -8.5, Y 39.5, Z -0.2, wrist -39.8). The level plan had been judged for a push-in at one opening
// only, the narrowest that cleared (50%: the open jaw 0.5-1.0 cm inside the 6.6 cm disc the camera measured); at 80%
// the same level plan passes every push-in check. Replayed from that logged measurement.
const Frame1114 = [Obj('box', 36.64, 44.98, -2.98, 4.63, [5.4, 14.1], -2.94, 0.388, { extrapolated: true, outsideCalibrationCm: 28 }),
  Obj('keyboard', 13.76, 74.96, -0.17, 4.17, [10.6, 18.8], -0.12, 0.99, { extrapolated: true, outsideCalibrationCm: 42.4 }),
  Obj('mouse', 10.27, 87.6, 6.52, 7.94, [5, 3.3], 6.94, 0.982, { extrapolated: true, supportBranch: 'object', outsideCalibrationCm: 53.4 }),
  Obj('phone', -0.56, 71.25, 0.58, 6.55, [13.6, 18.9], 1.06, 0.972, { extrapolated: true, outsideCalibrationCm: 34.8 }),
  Obj('black cylinder', -2.82, 32.83, -3.87, 2.49, [6.6, 3.4], -3.75, 0.862, { taskMatch: true }),
  Obj('orange cloth', 14.07, 12.9, -9.38, -4.72, [13.2, 7.5], -9.72, 0.891, { supportBranch: 'bin', outsideCalibrationCm: 6.6 }),
  Obj('white controller', -8.14, 18.49, -9.21, -3.11, [13.1, 7.5], -9.37, 0.794, { supportBranch: 'bin', outsideCalibrationCm: 9.9 })];
const Home1114 = Snapshot({ shoulder_pan: 3477, shoulder_lift: 3199, elbow_flex: 2689, wrist_flex: 855, wrist_roll: 1524, gripper: 704 });
const Planned1114 = (Context = {}, Change = {}) => { const Objects = Frame1114.map(Object_ => Object_.taskMatch ? { ...Object_, ...Change } : Object_), Task = Objects.find(Object_ => Object_.taskMatch);
  return Api.TaskObjectReachability(Task, { Servos: Home1114, ElbowMode: 'up', ClearanceCm: 0.7, ...Context }, { Others: Api.NeighbourObjects(Objects, Task), Kind: 'tube thing', Label: 'tube thing' }); };
// A plan without what differs run to run or by whether a push-in was asked for.
const Bare = Plan => { const { Ms, PushIn, PushInMissed, ...Rest } = Plan; return JSON.parse(JSON.stringify(Rest)); };

Test('2026-11-14 replayed: a push-in refused at the narrowest opening that clears is tried at the wider ones, and the tube is pushed into at 80% open', () => {
  const Today = Planned1114({ PushIn: true }), Made = Today.Plan;
  Assert.equal(Today.Kind, 'graspable', Today.Text);
  Assert.ok(Made.PushIn, `a push-in: ${Made.PushInMissed}`);
  Assert.equal(Made.PushInMissed, undefined);
  Assert.equal(Made.OpenFraction, 0.8);
  Assert.equal(Made.WristPreset.Name, 'horizontal');
  Assert.ok(Math.abs(Made.Pitch) <= Rules.PushInMaxPitchDeg, `wrist ${Made.Pitch}`);
  Assert.deepEqual([Made.PushIn.Start, Made.PushIn.Stop], [{ x: -7.8, y: 34.7, z: 2.5 }, { x: -7, y: 39.7, z: 2.5 }]);
  Assert.equal(Made.Poses.Grasp.gripper, Made.PushIn.Poses.Start.gripper, 'the push-in was checked at the opening the plan is made with');
  Assert.match(Step({ x: 5, y: 15, z: 7 }, Jaws(0.05), Made), /open the gripper to 80% and go to the point above the APPROACH POINT/);
  // The same level plan as the hover and descent takes it (no push-in asked for). A best-effort plan takes the widest
  // opening that clears since 2026-12-02 (50% before, the narrowest, the one opening the push-in was first judged at):
  // the push-in's opening.
  const Level = Planned1114({ WristPreset: 'horizontal', WristPresetBy: 'setting' }).Plan;
  Assert.deepEqual([Level.Grasp, Level.Hover, Level.Pitch, Level.OpenFraction], [Made.Grasp, Made.Hover, Made.Pitch, 0.8]);
});

Test('2026-11-14 replayed: with no push-in at any opening the plan is the one before, and a context that asks for none is planned as it was', () => {
  // Not asked for: the plan the task ran, to the figure (the grasp_plan record of 07:01:28).
  const Old = Planned1114().Plan;
  Assert.deepEqual([Old.Grasp, Old.Hover, Old.Pitch, Old.OpenFraction, Old.WristPreset.Name], [{ x: -8.5, y: 39.5, z: -0.2 }, { x: -8.5, y: 39.5, z: 5.5 }, -39.8, 0.8, 'angled']);
  Assert.equal(Old.PushIn, undefined);
  Assert.equal(Old.PushInMissed, undefined);
  // Asked for where the fingers cannot pass beside it at any opening (the room they must keep raised past what the
  // widest leaves): every opening is tried, none gets a push-in, and the level plan is the first opening's (the widest
  // that clears, for a best-effort plan), the plan a context that asks for no push-in gets.
  const Level = Planned1114({ WristPreset: 'horizontal', WristPresetBy: 'setting' }).Plan;
  const Side = Rules.PushInSideCm;
  Rules.PushInSideCm = 3;
  try {
    const Refused = Planned1114({ PushIn: true, WristPreset: 'horizontal', WristPresetBy: 'setting' }).Plan;
    Assert.equal(Refused.PushIn, undefined);
    Assert.match(Refused.PushInMissed, /would run into the tube thing on the way in instead of passing beside it/);
    Assert.equal(Refused.OpenFraction, 0.8);
    Assert.deepEqual(Bare(Refused), Bare(Level));
    // And with the wrist left to Auto the grasp goes on to the 45 deg wrist as on the day, saying why the level one was not pushed into.
    const Auto = Planned1114({ PushIn: true }).Plan;
    Assert.deepEqual(Bare({ ...Auto, PushInMissed: undefined }), Bare(Old));
    Assert.match(Auto.PushInMissed, /^with the wrist level, the .* would run into the tube thing on the way in instead of passing beside it$/);
  } finally { Rules.PushInSideCm = Side; }
});

Test('2026-11-14, the tube measured where it stood (X -2.1, Y 29.8, 6.8 cm across): a push-in plans, and the jaws come down well clear of it', () => {
  // (The measurement of 07:01 read its centre 3 cm too far, at the far rim of the hollow tube: X -2.8, Y 32.8, 6.6 x 3.4.)
  const Centred = Planned1114({ PushIn: true }, { x: -2.1, y: 29.8, sizeCm: [6.8, 6.8] }), Made = Centred.Plan;
  Assert.equal(Centred.Kind, 'graspable', Centred.Text);
  Assert.ok(Made.PushIn, `a push-in: ${Made.PushInMissed}`);
  Assert.equal(Made.WristPreset.Name, 'horizontal');
  const Real = Disc({ x: -2.1, y: 29.8 }, 6.8, { BaseZ: -3.87, TopZ: 2.49, SupportZ: -3.87 });
  // The approach point: the fixed jaw beside the tube, the tip past its middle along the fingers (the jaws reach around it).
  const FromCentre = { x: Made.PushIn.Start.x - Real.Centre.x, y: Made.PushIn.Start.y - Real.Centre.y }, Axis = Made.PushIn.Axis;
  Assert.ok(Math.abs(-FromCentre.x * Axis.y + FromCentre.y * Axis.x) > 3.4 + 1, 'the fixed jaw stands beside it');
  Assert.ok(FromCentre.x * Axis.x + FromCentre.y * Axis.y > 0, 'the tip is past its middle');
  // Every part of the gripper stays 1.5 cm from it all the way down to the approach point.
  for (let Index = 0; Index <= 20; Index++) {
    const Hit = Api.DeepestContact(Api.GripperSamples(Lerp(Made.PushIn.Poses.Above, Made.PushIn.Poses.Start, Index / 20), Made.Poses.JawDegs), [Real], 1.5);
    Assert.equal(Hit, null, `${Index * 5}% of the way down the ${Hit?.Part} comes within ${1.5 - (Hit?.DepthCm ?? 0)} cm of it`);
  }
});
