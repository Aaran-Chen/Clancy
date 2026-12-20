import { build as Build } from 'esbuild';
import { createRequire as CreateRequire } from 'node:module';
import { test as Test } from 'node:test';
import Assert from 'node:assert/strict';
import Path from 'node:path';
import { fileURLToPath as FilePath } from 'node:url';

// CLANCY DUAL (src/lib/ClancyDual.ts, ClancyDualRecipes.ts, ClancyDualBridge.ts): the two-arm plan's schema and parsing,
// the prompts, the recipes written from measurements, the plan compiled into /run_dual requests (sync points, lockstep,
// the contact check), and the whole loop against a fake two-arm bridge and a scripted fake Qwen, counting model and bridge
// calls. No page, no bridge, no model, no hardware.
const Root = Path.dirname(FilePath(import.meta.url));
async function Load(Entry) {
  const Bundle = await Build({ entryPoints: [Path.join(Root, Entry)], bundle: true, platform: 'node', format: 'cjs', write: false, logLevel: 'error' });
  const Module = { exports: {} };
  new Function('module', 'exports', 'require', Bundle.outputFiles[0].text)(Module, Module.exports, CreateRequire(import.meta.url));
  return Module.exports;
}
const D = await Load('src/lib/ClancyDual.ts');
const R = await Load('src/lib/ClancyDualRecipes.ts');
const B = await Load('src/lib/ClancyDualBridge.ts');
const { NormalizeAiFramework, AiFrameworkLabel } = await Load('src/lib/AiFramework.ts');

const Move = (X, Y, Z, Pitch = -90, Extra = {}) => ({ x: X, y: Y, z: Z, pitch: Pitch, ...Extra });
const Ready = { pose: 'ready' };
const Close = { action: 'close', grip: 'normal' };
const Open = (Jaws = 6) => ({ action: 'open', jaws: Jaws });
const Hold = { action: 'press_down', max_cm: 5.2, hold: true };
const PlanText = (Phases, Roles = { left: 'stabilizer: holds the bag down', right: 'manipulator: pulls the zipper' }) => JSON.stringify({ reasoning: 'two-arm plan', roles: Roles, phases: Phases });
const BagPhases = [
  { name: 'approach', left: [Move(8, 28, 6, -70, { jaws: 1.2 }), Hold], right: [Move(-6, 30, 8, -90, { jaws: 4 })] },
  { name: 'pull the zipper', left: [], right: [Move(-6, 30, 1), Close, Move(-12, 30, 1)] },
  { name: 'let go', left: [{ dz: 5 }, Ready], right: [Open(6), Move(-12, 30, 8), Ready] },
];
const BagPlan = PlanText(BagPhases);
const Frame = { Image: 'data:image/jpeg;base64,HEAD', Width: 1280, Height: 720, Mirrored: false, Seq: 41 };
// A bag on the desk in front of the robot, its zipper running along X; the hold spot beside the zipper's start.
const Bag = () => B.MockTarget('bag', { x: 2, y: 30, z: 0.2 }, { Size: { width: 18, length: 28, height: 5 } });
const HoldSpot = () => B.MockTarget('bag by the zipper start', { x: 10, y: 27, z: 2.6 }, { Kind: 'spot' });
const PullSpot = () => B.MockTarget('zipper pull', { x: 6, y: 32, z: 2.8 }, { Kind: 'spot' });
const EndSpot = () => B.MockTarget('zipper end', { x: -6, y: 32, z: 2.8 }, { Kind: 'spot' });
const Box = (Options = {}) => B.MockTarget('big box', { x: 0, y: 26, z: 3.7 }, { Size: { width: 14, length: 20, height: 12 }, ...Options });
const Measured = Targets => ({ ok: true, arms: ['right', 'left'], targets: Targets, elapsed_ms: 60 });

/** A scripted Qwen: each call takes the next reply; every call's messages are kept. */
function FakeQwen(Replies) {
  const Calls = [];
  let At = 0;
  return { Calls, Ask: async Messages => { Calls.push(Messages); return Replies[Math.min(At++, Replies.length - 1)]; } };
}
const LookText = Fields => JSON.stringify({ reasoning: 'I see it', previous_done: null, done: false, final: false, targets: [], recipe: null, ...Fields });
const ZipLook = (Extra = {}) => LookText({ step: 'hold the bag down and pull the zipper open', final: true,
  targets: [{ label: 'bag by the zipper start', point: [600, 500], kind: 'spot' }, { label: 'zipper pull', point: [560, 400], kind: 'spot' }, { label: 'zipper end', point: [440, 400], kind: 'spot' }],
  recipe: { name: 'hold_and_pull', hold: 1, grab: 2, pull_to: 3, grip: 'pinch', hold_arm: 'auto' }, ...Extra });
const BoxLook = (Extra = {}) => LookText({ step: 'lift the big box with both arms', final: true, targets: [{ label: 'big box', point: [500, 500], kind: 'item' }],
  recipe: { name: 'lift_together', item: 1, place: null, lift_cm: 8, keep: false }, ...Extra });
/** A mock bridge's calls but the loop's "which arms can move" probe (a measure with no targets, once before the first look). */
const Work = Bridge => Bridge.Calls.filter(C => C.Kind !== 'arms');
const Deps = (Qwen, Bridge, Extra = {}) => {
  const Events = [];
  return { Events, Ask: Qwen.Ask, Capture: async () => Frame, Bridge, Signal: new AbortController().signal, Emit: E => Events.push(E), ...Extra };
};

Test('Clancy Dual is a framework of its own', () => {
  Assert.equal(NormalizeAiFramework('dual'), 'dual');
  Assert.equal(AiFrameworkLabel('dual'), 'Clancy Dual');
  Assert.equal(D.DualLoopVersion, 'dual-v2-2026-12-17');
});

// ---------- the plan ----------

Test('a two-arm plan parses: roles, phases, empty lists hold, lockstep, the contact check, pushes and moves by', () => {
  const Got = D.ParseDualPlan(BagPlan);
  Assert.ok(Got.Ok, Got.Error);
  Assert.equal(Got.Value.Roles.left, 'stabilizer: holds the bag down');
  Assert.equal(Got.Value.Phases.length, 3);
  Assert.deepEqual(Got.Value.Phases[1].Left, []);
  Assert.equal(Got.Value.Phases[0].Lockstep, false);
  Assert.deepEqual(Got.Value.Phases[2].Left[0], { dz: 5 });
  const Lift = D.ParseDualPlan(PlanText([
    { name: 'squeeze', check: 'contact', left: [{ action: 'push', dx: -5.5 }], right: [{ action: 'push', dx: 5.5 }] },
    { name: 'lift', lockstep: true, lead: 'left', left: [{ dz: 3 }, { dz: 3 }], right: [{ dz: 3 }, { dz: 3 }] }]));
  Assert.ok(Lift.Ok, Lift.Error);
  Assert.equal(Lift.Value.Phases[0].Check, 'contact');
  Assert.equal(Lift.Value.Phases[1].Lockstep, true);
  Assert.equal('Lead' in Lift.Value.Phases[1], false, 'no lead: the bridge starts both arms a dispatch apart');
  // Missing sides are empty lists; roles default to unassigned.
  const One = D.ParseDualPlan(JSON.stringify({ phases: [{ right: [Ready] }] }));
  Assert.ok(One.Ok);
  Assert.deepEqual(One.Value.Phases[0].Left, []);
  Assert.equal(One.Value.Roles.left, 'unassigned');
});

Test('bad two-arm plans are refused with the reason', () => {
  const Bad = (Phases, Pattern) => { const Got = D.ParseDualPlan(PlanText(Phases)); Assert.equal(Got.Ok, false); Assert.match(Got.Error, Pattern); };
  Assert.match(D.ParseDualPlan('{"reasoning": "x"}').Error, /no phases/);
  Bad([{ name: 'nothing', left: [], right: [] }], /no waypoints for either arm/);
  Bad([{ left: [{ pose: 'basket' }] }], /basket pose is the right arm's only/);
  Bad([{ right: [{ pose: 'show' }] }], /no show pose/);
  Bad([{ right: [{ action: 'checkpoint' }] }], /no checkpoint in a two-arm plan/);
  Bad([{ right: [Move(1, 30, 3, -90, { look_after: true })] }], /no look_after/);
  Bad([{ lockstep: true, left: [Move(1, 30, 3)], right: [Move(-1, 30, 3), Move(-1, 30, 6)] }], /same number of waypoints/);
  Bad([{ lockstep: true, left: [Close], right: [Close] }], /moves only/);
  Bad([{ right: [{ x: 1, y: 2, z: 3 }] }], /pitch must be a number/);
  Bad([{ right: [{ action: 'push', dx: 9 }] }], /a push goes 0.2 to 6 cm/);
  Bad([{ right: [{ action: 'push' }] }], /a push goes 0.2 to 6 cm/);
  Bad([{ right: [{ dz: 'up' }] }], /dz must be a number/);
  Bad([{ check: 'contact', right: [Move(1, 30, 3)] }], /no press_down or push to check/);
  Bad([{ right: 'ready' }], /must be a list/);
  Bad(Array.from({ length: D.DualLimits.MaxPhases + 1 }, () => ({ right: [Ready] })), /at most/);
  Assert.ok(D.ParseDualPlan(PlanText([{ right: [{ pose: 'basket' }] }])).Ok, 'the right arm may use the basket');
});

Test('the look reply: a step with items and spots, final, a recipe, or done', () => {
  const Step = D.ParseDualLook(ZipLook());
  Assert.ok(Step.Ok, Step.Error);
  Assert.deepEqual(Step.Value.Targets.map(T => T.Kind), ['spot', 'spot', 'spot']);
  Assert.equal(Step.Value.Final, true);
  Assert.deepEqual(Step.Value.Recipe, { Name: 'hold_and_pull', Hold: 1, Grab: 2, PullTo: 3, HoldArm: 'auto', Grip: 'pinch' });
  const Lift = D.ParseDualLook(BoxLook({ recipe: { name: 'lift_together', item: 1, lift_cm: 10, keep: true } }));
  Assert.deepEqual(Lift.Value.Recipe, { Name: 'lift_together', Item: 1, Place: null, LiftCm: 10, Keep: true });
  Assert.equal(Lift.Value.Targets[0].Kind, 'item');
  // Counted from 0 (as the real Qwen did, 2026-12-17): a recipe naming target 0 is read from 0 throughout.
  Assert.deepEqual(D.ParseDualLook(ZipLook({ recipe: { name: 'hold_and_pull', hold: 0, grab: 1, pull_to: 2 } })).Value.Recipe, { Name: 'hold_and_pull', Hold: 1, Grab: 2, PullTo: 3, HoldArm: 'auto', Grip: 'pinch' });
  Assert.deepEqual(D.ParseDualLook(BoxLook({ recipe: { name: 'lift_together', item: 0 } })).Value.Recipe, { Name: 'lift_together', Item: 1, Place: null, LiftCm: 8, Keep: false });
  Assert.match(D.ParseDualLook(ZipLook({ recipe: { name: 'hold_and_pull', hold: 0, grab: 1, pull_to: 3 } })).Value.RecipeError, /pull_to must be a target number/);
  // No recipe: Qwen plans the step itself. A recipe that cannot be read is said, and the step still stands.
  Assert.equal(D.ParseDualLook(LookText({ step: 'wave with both arms' })).Value.Recipe, null);
  const Odd = D.ParseDualLook(LookText({ step: 'x', targets: [{ label: 'a', point: [1, 1] }], recipe: { name: 'hold_and_pull', hold: 1, grab: 4, pull_to: 2 } }));
  Assert.ok(Odd.Ok);
  Assert.equal(Odd.Value.Recipe, null);
  Assert.match(Odd.Value.RecipeError, /grab must be a target number \(1 to 1\)/);
  Assert.match(D.ParseDualLook(LookText({ step: 'x', recipe: { name: 'juggle' } })).Value.RecipeError, /unknown recipe juggle/);
  Assert.equal(D.ParseDualLook(LookText({ step: 'x' })).Value.Final, false);
  const Done = D.ParseDualLook(JSON.stringify({ reasoning: 'open', previous_done: true, done: true, summary: 'the zipper is open' }));
  Assert.ok(Done.Ok && Done.Value.Done);
  Assert.equal(Done.Value.Summary, 'the zipper is open');
  Assert.match(D.ParseDualLook(JSON.stringify({ step: 'x', targets: Array.from({ length: 5 }, () => ({ point: [1, 1] })) })).Error, /at most 4/);
  Assert.match(D.ParseDualLook(JSON.stringify({ step: 'x', targets: [{ point: [1, 2000] }] })).Error, /0-1000/);
  Assert.match(D.ParseDualLook(JSON.stringify({ reasoning: 'x' })).Error, /no step/);
});

Test('the prompts: phases as sync points, holds, lockstep, push and moves by, both pan axes, the recipes, final', () => {
  const System = D.DualPlanSystemPrompt();
  for (const Pattern of [/BOTH arms have finished/, /AT THE SAME TIME/, /empty list \(\[\]\) holds that arm still/, /lockstep: true/, /"action": "press_down", "max_cm": 5\.2, "hold": true/,
    /"action": "push"/, /a move BY that much/, /"check": "contact"/, /X -13\.3/, /X 13\.3/, /RIGHT arm only/, /stabilizer/, /two hands on one large item/, /same for both arms/i, /best arm/, /The jaws close sideways/])
    Assert.match(System, Pattern);
  Assert.doesNotMatch(System, /"lead"/);
  const Look = D.DualLookSystemPrompt;
  for (const Pattern of [/TWO arms/, /"kind": "item" \| "spot"/, /hold_and_pull/, /lift_together/, /final: true when this step is the last one/, /zipper/, /never plan a scan/])
    Assert.match(Look, Pattern);
  const Messages = D.BuildDualLookMessages({ Task: 'open the bag', Frame, Previous: { Step: 'hold and pull', Outcome: 'plan 1 finished' }, Arms: D.FreshArms(), Feedback: 'Point again.' });
  Assert.equal(Messages[0].content, Look);
  const [TextPart, ImagePart] = Messages[1].content;
  Assert.match(TextPart.text, /Task: open the bag/);
  Assert.match(TextPart.text, /The right arm: /);
  Assert.match(TextPart.text, /Previous step: hold and pull \(plan 1 finished\)/);
  Assert.match(TextPart.text, /Point again\./);
  Assert.equal(ImagePart.image_url.url, Frame.Image);
});

Test('a target is described with each arm\'s reach and the arm it suits', () => {
  const Left = D.DescribeDualTarget(HoldSpot());
  Assert.match(Left, /Spot: bag by the zipper start\. Surface point: X 10\.00 Y 27\.00 Z 2\.60 cm\./);
  Assert.match(Left, /Right arm: 35\.\d\d cm from its pan axis/);
  Assert.match(Left, /Left arm: 27\.\d\d cm from its pan axis/);
  Assert.match(Left, /Best arm: left\./);
  Assert.match(D.DescribeDualTarget(Box()), /Item: big box\. Centre: X 0\.00 Y 26\.00.*Best arm: right\./, 'a tie goes to the right arm');
  const Far = B.MockTarget('far cup', { x: 30, y: 30, z: 0 });
  Assert.equal(R.BestArm(Far), 'left');
  Assert.match(D.DescribeDualTarget(Far), /Right arm: 52\.\d\d cm from its pan axis.*\(OUT OF ITS REACH\)/);
  Assert.equal(R.BestArm(B.MockTarget('across the room', { x: 0, y: 80, z: 0 })), null);
  Assert.match(D.DescribeDualTarget({ label: 'ghost', kind: 'item', ok: false, item: { ok: false, reason: 'nothing raised near the point' }, point_cm: null, reach: {} }), /Not measured \(nothing raised/);
  const Messages = D.BuildDualPlanMessages('open the bag', 'hold and pull', [HoldSpot(), PullSpot()], D.FreshArms(), 'The last plan did not finish: x.');
  Assert.match(Messages[1].content, /Target 1: Spot: bag by the zipper start/);
  Assert.match(Messages[1].content, /Target 2: Spot: zipper pull/);
  Assert.match(Messages[1].content, /The last plan did not finish: x\.\nWrite a new two-arm plan for the rest of the step/);
});

Test('app-side notes only: close tool points, an arm across the other, a waypoint beyond its arm\'s reach', () => {
  const Plan = Phases => D.ParseDualPlan(PlanText(Phases)).Value;
  Assert.deepEqual(D.DualWarnings(Plan(BagPhases)), []);
  const Close_ = D.DualWarnings(Plan([{ name: 'meet', left: [Move(1, 30, 3)], right: [Move(-1, 30, 3)] }]));
  Assert.match(Close_[0], /phase 1 \(meet\): the tool points end 2\.0 cm apart/);
  Assert.deepEqual(D.DualWarnings(Plan([{ name: 'lift', lockstep: true, left: [Move(1, 30, 3)], right: [Move(-1, 30, 3)] }])), [], 'lockstep is meant to be close');
  const Across = D.DualWarnings(Plan([{ name: 'cross', right: [Move(15, 30, 3)] }]));
  Assert.match(Across[0], /the right arm reaches past the other arm's pan axis \(X 15\)/);
  const Far = D.DualWarnings(Plan([{ name: 'far', left: [Move(-12, 44, 3)] }]));
  Assert.match(Far.join('\n'), /the left arm's waypoint \(-12, 44\) is 50\.\d cm from its pan axis \(it reaches 45\)/);
});

// ---------- a plan as bridge requests ----------

Test('a plan is ONE /run_dual request: each arm\'s phases joined by syncs, an arm with nothing to do left out', () => {
  const Plan = D.ParseDualPlan(BagPlan).Value;
  const Parts = D.CompileDual(Plan, D.FreshArms());
  Assert.equal(Parts.length, 1);
  const [Part] = Parts;
  Assert.deepEqual([Part.From, Part.To, Part.Checked], [0, 2, false]);
  const Left = Part.Request.arms.left.waypoints, Right = Part.Request.arms.right.waypoints;
  Assert.deepEqual(Left.map(D.DualStepLine), ['(8, 28, 6) p-70 j1.2', 'press_down 5.2 hold', '[sync 2 pull the zipper]', '[sync 3 let go]', 'by (+0, +0, +5)', 'ready']);
  Assert.deepEqual(Right.filter(W => 'sync' in W), Left.filter(W => 'sync' in W), 'both lists name the same syncs in the same order');
  Assert.equal(Right.length, 1 + 1 + 3 + 1 + 3);
  Assert.deepEqual(Part.Origins.left, [{ Phase: 0, Index: 0 }, { Phase: 0, Index: 1 }, { Sync: 1 }, { Sync: 2 }, { Phase: 2, Index: 0 }, { Phase: 2, Index: 1 }]);
  Assert.equal('holding' in Part.Request.arms.left, false);
  // One arm only: the other is left out of the request (it holds where it is), and the syncs are the working arm's own.
  const Solo = D.CompileDual(D.ParseDualPlan(PlanText([{ name: 'a', right: [Move(-8, 28, 6)] }, { name: 'b', right: [Ready] }])).Value, D.FreshArms());
  Assert.deepEqual(Object.keys(Solo[0].Request.arms), ['right']);
  // An arm that holds an item as the plan starts says so (the bridge then releases it in place).
  const Arms = D.FreshArms();
  Arms.right.Holding = true;
  Assert.equal(D.CompileDual(Plan, Arms)[0].Request.arms.right.holding, true);
  // Only the phases still to run.
  Assert.deepEqual(D.CompileDual(Plan, D.FreshArms(), 2).map(P => [P.From, P.To]), [[2, 2]]);
});

Test('lockstep phases open with a lockstep sync; a contact check splits the plan there', () => {
  const Written = R.ExpandLiftTogether({ Name: 'lift_together', Item: 1, Place: null, LiftCm: 8, Keep: false }, [Box()]);
  Assert.ok(Written.Ok, Written.Error);
  const Parts = D.CompileDual(Written.Plan, D.FreshArms());
  Assert.deepEqual(Parts.map(P => [P.From, P.To, P.Checked]), [[0, 1, true], [2, 4, false]], 'reach + squeeze, then lift + lower + let go');
  const Second = Parts[1].Request.arms.right.waypoints;
  Assert.deepEqual(Second[0], { sync: '3 lift together', lockstep: true }, 'a part that opens with a lockstep phase starts both arms at its sync');
  Assert.deepEqual(Second.filter(W => 'sync' in W), [{ sync: '3 lift together', lockstep: true }, { sync: '4 lower together', lockstep: true }, { sync: '5 let go' }]);
  Assert.deepEqual(Parts[1].Request.arms.left.waypoints.filter(W => 'sync' in W), Second.filter(W => 'sync' in W));
});

Test('an arm\'s state follows what it completed', () => {
  const Reply = (List, Extra = {}) => ({ ok: true, refused: null, stopped_at: null, stop_reason: null, results: List.map((W, Index) => ({ index: Index, reached: true, jaws_empty: W.action === 'close' ? false : null, contact: W.action === 'push' ? true : undefined })), ...Extra });
  const Was = D.FreshArms().right;
  const Picked = [Move(-6, 30, 8, -90, { jaws: 4 }), { sync: '2 grab' }, Move(-6, 30, 1), Close];
  Assert.equal(D.ArmAfter(Was, Picked, Reply(Picked)).Holding, true);
  Assert.equal(D.ArmAfter(Was, Picked, { ...Reply(Picked), results: [{ index: 3, jaws_empty: true }] }).Holding, false, 'jaws that closed on nothing hold nothing');
  Assert.equal(D.ArmAfter({ ...Was, Holding: true }, [Open(6), Ready], Reply([Open(6), Ready])).Holding, false);
  const Pressed = D.ArmAfter(Was, [Move(8, 28, 6), Hold], Reply([Move(8, 28, 6), Hold]));
  Assert.equal(Pressed.Pressing, true);
  Assert.match(Pressed.Last, /pressing down where the press stopped/);
  Assert.equal(D.ArmAfter(Pressed, [{ dz: 5 }], Reply([{ dz: 5 }])).Pressing, false);
  const Pushed = D.ArmAfter(Was, [{ action: 'push', dx: 5.5 }], Reply([{ action: 'push', dx: 5.5 }]));
  Assert.equal(Pushed.Together, true);
  Assert.match(Pushed.Last, /where its push met the item/);
  Assert.equal(D.ArmAfter(Pushed, [{ dz: 3 }], Reply([{ dz: 3 }])).Together, true, 'a lift by keeps the squeeze');
  Assert.equal(D.ArmAfter(Pushed, [Ready], Reply([Ready])).Together, false);
  Assert.match(D.DescribeArms({ right: Pushed, left: Pressed }), /The right arm: where its push met the item; jaws holding nothing; pressing on an item's side.*\nThe left arm: pressing down.*pressing down \(a press_down with hold/);
  // Refused: nothing ran. Stopped at waypoint 2: only the first two count.
  Assert.deepEqual(D.ArmAfter(Was, Picked, { ok: false, refused: { index: 2, reason: 'out of reach' } }), Was);
  Assert.equal(D.ArmAfter(Was, Picked, { ok: false, stopped_at: 3, stop_reason: 'fault: x', results: [] }).Holding, false);
  Assert.equal(D.Completed(Picked, { ok: false, stopped_at: 3, stop_reason: 'fault: x' }), 3);
  Assert.equal(D.Completed(Picked, undefined), 0);
});

Test('a run that did not finish says which arm, where in the plan, and whether anything moved', () => {
  const Plan = D.ParseDualPlan(BagPlan).Value;
  const [Part] = D.CompileDual(Plan, D.FreshArms());
  Assert.equal(D.DescribeDualRun(Plan, Part, B.MockFinished(Part.Request)), null);
  const Refused = D.DescribeDualRun(Plan, Part, { ok: false, stopped_by: 'right', arms: {
    right: { ok: false, refused: { index: 4, reason: 'waypoint 4 (x -12, y 30, z 1, pitch -90): out of reach' } },
    left: { ok: false, refused: { index: null, reason: "the right arm's route was refused at waypoint 4: ...; nothing moved on either arm", peer: true } } } });
  Assert.equal(Refused, 'the right arm\'s list was refused (phase 2 "pull the zipper", waypoint 2: (-12, 30, 1) p-90): waypoint 4 (x -12, y 30, z 1, pitch -90): out of reach. Nothing moved on either arm.');
  const Stopped = D.DescribeDualRun(Plan, Part, { ok: false, stopped_by: 'right', stop_reason: 'fault: protection tripped', arms: {
    right: { ok: false, stopped_at: 3, stop_reason: 'fault: protection tripped (overload)' },
    left: { ok: false, stopped_at: 2, stop_reason: "stopped: the right arm's route ended early (fault: protection tripped (overload))" } } });
  Assert.match(Stopped, /^the right arm stopped \(phase 2 "pull the zipper", waypoint 1: close normal\): fault: protection tripped \(overload\); the left arm stopped \(waiting at the start of phase 2 "pull the zipper"\): stopped: the right arm's route ended early/);
  Assert.equal(D.DescribeDualRun(Plan, Part, { ok: false, arms: {}, error: 'the bridge has no /run_dual (restart the bridge to load Clancy Dual)' }), 'the bridge call failed: the bridge has no /run_dual (restart the bridge to load Clancy Dual)');
});

Test('the contact check: a push that met nothing stops the plan before the lift', () => {
  const Plan = R.ExpandLiftTogether({ Name: 'lift_together', Item: 1, Place: null, LiftCm: 8, Keep: false }, [Box()]).Plan;
  const [Squeeze, Lift] = D.CompileDual(Plan, D.FreshArms());
  Assert.equal(D.ContactProblem(Plan, Squeeze, B.MockFinished(Squeeze.Request)), null);
  Assert.equal(D.ContactProblem(Plan, Lift, B.MockFinished(Lift.Request)), null, 'no check on the lift');
  const Missed = B.MockFinished(Squeeze.Request);
  const Push = Squeeze.Request.arms.left.waypoints.findIndex(W => W.action === 'push');
  Missed.arms.left.results[Push] = { index: Push, reached: true, contact: false, pressed_cm: 5.5 };
  Assert.equal(D.ContactProblem(Plan, Squeeze, Missed), "phase 2 (squeeze): the left arm's push met nothing (it went 5.5 cm); the plan stopped there, both arms holding where they are");
});

// ---------- the recipes ----------

Test('hold_and_pull: the arms are chosen by reach', () => {
  // The hold spot is on the left of the desk and the pull runs across the middle: the left arm holds, the right pulls.
  Assert.deepEqual(R.ChooseHolder(HoldSpot(), PullSpot(), EndSpot()).Holder, 'left');
  // Mirrored: the right arm holds.
  const Mirror = T => B.MockTarget(T.label, { ...T.point_cm, x: -T.point_cm.x }, { Kind: 'spot' });
  Assert.equal(R.ChooseHolder(Mirror(HoldSpot()), Mirror(PullSpot()), Mirror(EndSpot())).Holder, 'right');
  // Asked for an arm that can: as asked. One that cannot reach the spot: the other, and it says so.
  Assert.match(R.ChooseHolder(HoldSpot(), PullSpot(), EndSpot(), 'right').Why, /the right arm holds, as asked/);
  const FarLeft = B.MockTarget('far left', { x: 31, y: 30, z: 1 }, { Kind: 'spot' });
  const Forced = R.ChooseHolder(FarLeft, PullSpot(), EndSpot(), 'right');
  Assert.equal(Forced.Holder, 'left');
  Assert.match(Forced.Why, /the right arm cannot hold there/);
  // Nobody can share it.
  const Nowhere = B.MockTarget('nowhere', { x: 0, y: 70, z: 1 }, { Kind: 'spot' });
  Assert.equal(R.ChooseHolder(Nowhere, PullSpot(), EndSpot()).Holder, null);
  // On the midline either pair reaches as well: the right arm (the one calibrated to the camera) does the precise part.
  const Mid = (Label, X, Y) => B.MockTarget(Label, { x: X, y: Y, z: 1 }, { Kind: 'spot' });
  Assert.equal(R.ChooseHolder(Mid('h', 0, 24), Mid('g', 0, 30), Mid('e', 0, 36)).Holder, 'left');
  // But not at any price: a pull well into the left arm's side is the left arm's (the right holds).
  Assert.equal(R.ChooseHolder(Mid('h', -2, 24), Mid('g', 12, 30), Mid('e', 18, 30)).Holder, 'right');
  // An arm working across the other's hand is 20 cm worse: with the hold on the right and the pull on the far left...
  const Crossed = R.ChooseHolder(B.MockTarget('h', { x: -4, y: 26, z: 1 }, { Kind: 'spot' }), B.MockTarget('g', { x: 4, y: 30, z: 1 }, { Kind: 'spot' }), B.MockTarget('e', { x: 10, y: 30, z: 1 }, { Kind: 'spot' }));
  Assert.equal(Crossed.Holder, 'right', 'the left arm pulls on its own side');
});

Test('hold_and_pull writes both arms: the hold comes down and stays, the pull runs in stages to the end spot', () => {
  const Written = R.ExpandHoldAndPull({ Name: 'hold_and_pull', Hold: 1, Grab: 2, PullTo: 3, HoldArm: 'auto', Grip: 'pinch' }, [HoldSpot(), PullSpot(), EndSpot()]);
  Assert.ok(Written.Ok, Written.Error);
  const Plan = Written.Plan;
  Assert.equal(Plan.Recipe, 'hold_and_pull');
  Assert.match(Plan.Roles.left, /stabilizer: holds the bag by the zipper start down/);
  Assert.match(Plan.Roles.right, /manipulator: pinches the zipper pull and pulls it to the zipper end/);
  Assert.deepEqual(Plan.Phases.map(P => P.Name), ['reach and hold', 'pull', 'let go']);
  // The holder: jaws closed on the way, 4 cm over the spot, then down until it meets it (1.2 cm into it at most) and stays.
  Assert.deepEqual(Plan.Phases[0].Left, [{ x: 10, y: 27, z: 6.6, pitch: -75, jaws: 1.2, pitch_auto: true }, { action: 'press_down', max_cm: 5.2, hold: true }]);
  Assert.deepEqual(Plan.Phases[1].Left, [], 'it keeps pressing while the other arm works');
  Assert.deepEqual(Plan.Phases[2].Left, [{ dz: 5 }, { pose: 'ready' }], 'it leaves by a move by: where the press stopped is not known');
  // The puller: over the pull with the jaws around it, then (after the sync) down, close, 12 cm to the end in 3 stages.
  Assert.deepEqual(Plan.Phases[0].Right, [{ x: 6, y: 32, z: 7.8, pitch: -75, jaws: 4, pitch_auto: true }]);
  const Work = Plan.Phases[1].Right;
  Assert.deepEqual(Work.slice(0, 2), [{ x: 6, y: 32, z: 2.2, pitch: -75, pitch_auto: true }, { action: 'close', grip: 'normal' }]);
  Assert.deepEqual(Work.slice(2).map(W => [W.x, W.y, W.z]), [[2, 32, 2.5], [-2, 32, 2.5], [-6, 32, 2.5]]);
  Assert.deepEqual(Plan.Phases[2].Right, [{ action: 'open', jaws: 6 }, { x: -6, y: 32, z: 7.5, pitch: -75, pitch_auto: true }, { pose: 'ready' }]);
  Assert.ok(D.ParseDualPlan(JSON.stringify({ phases: Plan.Phases.map(P => ({ name: P.Name, left: P.Left, right: P.Right })) })).Ok, 'a recipe writes a plan Qwen could have written');
  // "push": the fingertip comes down 1.5 cm behind the part, jaws closed, and pushes it along; nothing to open.
  const Pushed = R.ExpandHoldAndPull({ Name: 'hold_and_pull', Hold: 1, Grab: 2, PullTo: 3, HoldArm: 'auto', Grip: 'push' }, [HoldSpot(), PullSpot(), EndSpot()]).Plan;
  Assert.deepEqual(Pushed.Phases[0].Right, [{ x: 7.5, y: 32, z: 7.8, pitch: -75, jaws: 1.2, pitch_auto: true }]);
  Assert.equal(Pushed.Phases[1].Right.some(W => W.action === 'close'), false);
  Assert.equal(Pushed.Phases[1].Right.at(-1).x, -6);
  Assert.equal(Pushed.Phases[2].Right.some(W => W.action === 'open'), false);
  // What it refuses, with the reason Qwen gets.
  const Bad = (Call, Targets, Pattern) => Assert.match(R.ExpandHoldAndPull({ Name: 'hold_and_pull', HoldArm: 'auto', Grip: 'pinch', ...Call }, Targets).Error, Pattern);
  Bad({ Hold: 1, Grab: 2, PullTo: 2 }, [HoldSpot(), PullSpot()], /three different targets/);
  Bad({ Hold: 1, Grab: 2, PullTo: 3 }, [HoldSpot(), PullSpot(), B.MockTarget('same', { x: 6.3, y: 32, z: 2.8 }, { Kind: 'spot' })], /the same spot/);
  Bad({ Hold: 1, Grab: 2, PullTo: 3 }, [B.MockTarget('too near', { x: 7, y: 30, z: 2.6 }, { Kind: 'spot' }), PullSpot(), EndSpot()], /within 4 cm of the part to grab/);
  Bad({ Hold: 1, Grab: 2, PullTo: 3 }, [HoldSpot(), B.MockTarget('a', { x: 14, y: 30, z: 1 }, { Kind: 'spot' }), B.MockTarget('b', { x: -14, y: 30, z: 1 }, { Kind: 'spot' })], /pull it in two steps/);
});

Test('lift_together writes both arms: down beside the item, push in until they meet it, lift in lockstep, lower, let go', () => {
  const Written = R.ExpandLiftTogether({ Name: 'lift_together', Item: 1, Place: null, LiftCm: 8, Keep: false }, [Box()]);
  Assert.ok(Written.Ok, Written.Error);
  const Plan = Written.Plan;
  Assert.deepEqual(Plan.Phases.map(P => [P.Name, P.Lockstep, P.Check ?? null]), [['reach both sides', false, null], ['squeeze', false, 'contact'], ['lift together', true, null], ['lower together', true, null], ['let go', false, null]]);
  // The box is 20 cm along X (its long side, yaw 0), 12 tall, standing on Z -2.3: each hand comes down 3 cm outside its side.
  Assert.deepEqual(Plan.Phases[0].Right, [{ x: -13, y: 26, z: 12.7, pitch: -75, jaws: 1.2, pitch_auto: true }, { x: -13, y: 26, z: 0.7, pitch: -75, pitch_auto: true }]);
  Assert.deepEqual(Plan.Phases[0].Left.map(W => W.x), [13, 13]);
  // Then each pushes inward until it meets the side (5.5 cm at most), and holds.
  Assert.deepEqual(Plan.Phases[1].Right, [{ action: 'push', dx: 5.5, dy: 0, dz: 0, hold: true }]);
  Assert.deepEqual(Plan.Phases[1].Left, [{ action: 'push', dx: -5.5, dy: 0, dz: 0, hold: true }]);
  // The lift: moves by, the same dz on both arms, 8 cm in 3 stages; the first also 0.5 cm further in for grip.
  const Sum = (List, Key) => Math.round(List.reduce((Total, W) => Total + (W[Key] ?? 0), 0) * 100) / 100;
  Assert.deepEqual(Plan.Phases[2].Right.map(W => W.dz), Plan.Phases[2].Left.map(W => W.dz));
  Assert.equal(Plan.Phases[2].Right.length, 3);
  Assert.ok(Math.abs(Sum(Plan.Phases[2].Right, 'dz') - 8) < 0.02);
  Assert.deepEqual([Plan.Phases[2].Right[0].dx, Plan.Phases[2].Left[0].dx], [0.5, -0.5]);
  Assert.ok(Math.abs(Sum(Plan.Phases[3].Right, 'dz') + 7.5) < 0.02, 'lowered to 0.5 cm over where it stood');
  Assert.deepEqual(Plan.Phases[4].Right, [{ dx: -3.5 }, { dz: 6 }, { pose: 'ready' }]);
  Assert.deepEqual(Plan.Phases[4].Left, [{ dx: 3.5 }, { dz: 6 }, { pose: 'ready' }]);
  Assert.ok(D.ParseDualPlan(JSON.stringify({ phases: Plan.Phases.map(P => ({ name: P.Name, left: P.Left, right: P.Right, lockstep: P.Lockstep, check: P.Check })) })).Ok);
  // Carried to a spot: the same dx, dy on both arms, in stages of 4 cm at most.
  const Carried = R.ExpandLiftTogether({ Name: 'lift_together', Item: 1, Place: 2, LiftCm: 8, Keep: false }, [Box(), B.MockTarget('tray', { x: 3, y: 34, z: -2.3 }, { Kind: 'spot' })]).Plan;
  Assert.deepEqual(Carried.Phases.map(P => P.Name), ['reach both sides', 'squeeze', 'lift together', 'carry together', 'lower together', 'let go']);
  const Carry = Carried.Phases[3];
  Assert.equal(Carry.Lockstep, true);
  Assert.deepEqual(Carry.Right, Carry.Left);
  Assert.ok(Math.abs(Sum(Carry.Right, 'dx') - 3) < 0.03 && Math.abs(Sum(Carry.Right, 'dy') - 8) < 0.03);
  Assert.equal(Carry.Right.length, 3);
  // Kept up: it ends after the lift, both arms still holding it.
  Assert.deepEqual(R.ExpandLiftTogether({ Name: 'lift_together', Item: 1, Place: null, LiftCm: 8, Keep: true }, [Box()]).Plan.Phases.map(P => P.Name), ['reach both sides', 'squeeze', 'lift together']);
  // Turned a quarter: its short side (14 cm) is across the arms.
  Assert.deepEqual(R.ExpandLiftTogether({ Name: 'lift_together', Item: 1, Place: null, LiftCm: 8, Keep: false }, [Box({ Yaw: 90 })]).Plan.Phases[0].Right.map(W => W.x), [-10, -10]);
  // What it refuses.
  const Bad = (Targets, Pattern, Call = {}) => Assert.match(R.ExpandLiftTogether({ Name: 'lift_together', Item: 1, Place: null, LiftCm: 8, Keep: false, ...Call }, Targets).Error, Pattern);
  Bad([B.MockTarget('cube', { x: 0, y: 26, z: 0 }, { Size: { width: 4, length: 5, height: 4 } })], /small enough for one arm's jaws/);
  Bad([HoldSpot()], /needs the item measured as a whole item/);
  Bad([B.MockTarget('table', { x: 0, y: 26, z: 0 }, { Size: { width: 30, length: 46, height: 5 } })], /reaches past the right arm's base/);
  Bad([Box(), B.MockTarget('far', { x: 0, y: 60, z: 0 }, { Kind: 'spot' })], /too far for a two-arm carry/, { Place: 2 });
});

// ---------- the loop ----------

Test('a recipe step is ONE model call, ONE measure call and ONE run call: look, measure, both arms run, done', async () => {
  const Qwen = FakeQwen([ZipLook()]);
  const Bridge = B.CreateMockDualBridge({ Measures: [Measured([HoldSpot(), PullSpot(), EndSpot()])] });
  const Run = Deps(Qwen, Bridge);
  const Out = await D.RunClancyDual('open the bag\'s zipper', Run);
  Assert.equal(Out.Ended, 'done', Out.Summary);
  Assert.equal(Qwen.Calls.length, 1, 'the look names the recipe: no plan call, and final: no closing look');
  Assert.equal(Out.Summary, 'hold the bag down and pull the zipper open: ran to its end (plan 1 (recipe hold_and_pull) finished); Qwen marked it the last step, so no further look was taken.');
  Assert.deepEqual(Work(Bridge).map(C => C.Kind), ['measure', 'run']);
  const Measure = Work(Bridge)[0].Request;
  Assert.deepEqual(Measure.targets, [{ label: 'bag by the zipper start', u: 768, v: 360, kind: 'spot' }, { label: 'zipper pull', u: 716.8, v: 288, kind: 'spot' }, { label: 'zipper end', u: 563.2, v: 288, kind: 'spot' }]);
  Assert.deepEqual([Measure.seq, Measure.mirrored, Measure.image_width, Measure.image_height], [41, false, 1280, 720]);
  const Sent = Work(Bridge)[1].Request;
  Assert.deepEqual(Object.keys(Sent.arms).sort(), ['left', 'right'], 'both arms in one request');
  Assert.equal(Sent.arms.left.waypoints.filter(W => 'sync' in W).length, 2);
  Assert.deepEqual(Out.Steps, [{ Index: 1, Step: 'hold the bag down and pull the zipper open', Ok: true, Plans: 1, Recipe: 'hold_and_pull', ModelCalls: 1, Outcome: 'plan 1 (recipe hold_and_pull) finished' }]);
  Assert.deepEqual(Run.Events.map(E => E.Kind), ['look', 'measure', 'plan', 'run', 'run', 'step_end', 'done']);
  const Plan = Run.Events.find(E => E.Kind === 'plan');
  Assert.equal(Plan.Source, 'recipe');
  Assert.equal(Out.Arms.left.Last, 'at ready');
  Assert.equal(Out.Arms.right.Holding, false);
});

Test('a two-hand lift is two run calls: the lift is sent only once both pushes met the item', async () => {
  const Qwen = FakeQwen([BoxLook()]);
  const Bridge = B.CreateMockDualBridge({ Measures: [Measured([Box()])] });
  const Out = await D.RunClancyDual('lift the big box', Deps(Qwen, Bridge));
  Assert.equal(Out.Ended, 'done', Out.Summary);
  Assert.equal(Qwen.Calls.length, 1);
  Assert.deepEqual(Work(Bridge).map(C => C.Kind), ['measure', 'run', 'run']);
  const [, Squeeze, Lift] = Work(Bridge).map(C => C.Request);
  Assert.equal(Squeeze.arms.right.waypoints.at(-1).action, 'push');
  Assert.deepEqual(Lift.arms.right.waypoints[0], { sync: '3 lift together', lockstep: true });
  Assert.equal(Out.Arms.right.Together, false, 'let go at the end');
});

Test('a push that met nothing: the lift is never sent, and Qwen re-plans with the reason and where the arms are', async () => {
  const Miss = Request => {
    const Reply = B.MockFinished(Request);
    const At = Request.arms.left.waypoints.findIndex(W => W.action === 'push');
    Reply.arms.left.results[At] = { index: At, reached: true, contact: false, pressed_cm: 5.5 };
    return Reply;
  };
  const LetGo = PlanText([{ name: 'let go', left: [{ dx: 3 }, { dz: 6 }, Ready], right: [{ dx: -3 }, { dz: 6 }, Ready] }], { left: 'lets go', right: 'lets go' });
  const Qwen = FakeQwen([BoxLook(), LetGo]);
  const Bridge = B.CreateMockDualBridge({ Measures: [Measured([Box()])], Runs: [Miss, B.MockFinished] });
  const Run = Deps(Qwen, Bridge);
  const Out = await D.RunClancyDual('lift the big box', Run);
  Assert.equal(Out.Ended, 'done', Out.Summary);
  Assert.deepEqual(Work(Bridge).map(C => C.Kind), ['measure', 'run', 'run'], 'the squeeze, then the re-plan: never the lift');
  Assert.equal(Work(Bridge)[2].Request.arms.right.waypoints.length, 3);
  Assert.equal(Qwen.Calls.length, 2);
  const Asked = Qwen.Calls[1][1].content;
  Assert.match(Asked, /The last plan \(the recipe lift_together\) was:\n1 reach both sides: /);
  Assert.match(Asked, /It did not finish: phase 2 \(squeeze\): the left arm's push met nothing \(it went 5\.5 cm\)/);
  Assert.match(Asked, /The right arm: where its push met the item; jaws holding nothing; pressing on an item's side/);
  Assert.match(Asked, /Write a new two-arm plan for the rest of the step, from where the arms are now\./);
  Assert.equal(Out.Steps[0].Plans, 2);
  Assert.deepEqual(Run.Events.filter(E => E.Kind === 'plan').map(E => E.Source), ['recipe', 'qwen']);
});

Test('a step with no recipe: look, Qwen\'s plan, one run, look again, done', async () => {
  const Qwen = FakeQwen([LookText({ step: 'hold the bag and pull the zipper', targets: [{ label: 'bag', point: [500, 500], kind: 'item' }] }), BagPlan,
    JSON.stringify({ reasoning: 'the zipper is open', previous_done: true, done: true, summary: 'the zipper is open' })]);
  const Bridge = B.CreateMockDualBridge({ Measures: [Measured([Bag()])] });
  const Run = Deps(Qwen, Bridge);
  const Out = await D.RunClancyDual('open the bag', Run);
  Assert.equal(Out.Ended, 'done');
  Assert.equal(Out.Summary, 'the zipper is open');
  Assert.equal(Qwen.Calls.length, 3);
  Assert.deepEqual(Work(Bridge).map(C => C.Kind), ['measure', 'run']);
  Assert.match(Qwen.Calls[1][1].content, /Target 1: Item: bag\. Centre: X 2\.00 Y 30\.00/);
  Assert.match(Qwen.Calls[1][1].content, /Write the two-arm plan for this step\./);
  Assert.match(Qwen.Calls[2][1].content[0].text, /Previous step: hold the bag and pull the zipper \(plan 1 finished\)/);
  Assert.equal(Out.Steps[0].ModelCalls, 2);
  Assert.equal(Out.Steps[0].Recipe, null);
});

Test('a recipe that cannot be written here goes to Qwen with the reason', async () => {
  const Small = B.MockTarget('cube', { x: 0, y: 26, z: 0 }, { Size: { width: 4, length: 5, height: 4 } });
  const Qwen = FakeQwen([BoxLook(), PlanText([{ name: 'pick', right: [Move(0, 26, 6, -80, { jaws: 7 }), Move(0, 26, 0, -80), Close, Move(0, 26, 8, -80), Ready] }])]);
  const Bridge = B.CreateMockDualBridge({ Measures: [Measured([Small])] });
  const Run = Deps(Qwen, Bridge);
  const Out = await D.RunClancyDual('lift the box', Run);
  Assert.equal(Out.Ended, 'done', Out.Summary);
  Assert.match(Run.Events.find(E => E.Kind === 'recipe_refused').Error, /small enough for one arm's jaws/);
  Assert.match(Qwen.Calls[1][1].content, /The recipe lift_together cannot be used here \(the item is 5\.0 cm across the arms: small enough for one arm's jaws\): write the plan yourself\./);
  Assert.deepEqual(Object.keys(Work(Bridge)[1].Request.arms), ['right'], 'one arm does it; the left is left out and holds');
});

Test('a refused plan moved nothing and is planned again; re-plans are bounded', async () => {
  const Refuse = Request => ({ ok: false, stopped_by: 'right', stop_reason: 'refused at waypoint 0: out of reach', arms: {
    right: { ok: false, refused: { index: 0, reason: 'waypoint 0 (x -6, y 30, z 8, pitch -90): out of reach' } },
    ...(Request.arms.left ? { left: { ok: false, refused: { index: null, reason: "the right arm's route was refused; nothing moved on either arm", peer: true } } } : {}) } });
  const Look = LookText({ step: 'hold and pull', targets: [{ label: 'bag', point: [500, 500], kind: 'item' }] });
  const Qwen = FakeQwen([Look, BagPlan, BagPlan, BagPlan]);
  const Bridge = B.CreateMockDualBridge({ Measures: [Measured([Bag()])], Runs: [Refuse] });
  const Out = await D.RunClancyDual('open the bag', Deps(Qwen, Bridge));
  Assert.equal(Out.Ended, 'error');
  Assert.match(Out.Summary, /step 1 \(hold and pull\) did not finish: the right arm's list was refused \(phase 1 "approach", waypoint 0: \(-6, 30, 8\) p-90 j4\): waypoint 0 .* out of reach\. Nothing moved on either arm\./);
  Assert.equal(Work(Bridge).filter(C => C.Kind === 'run').length, 1 + D.DualLimits.MaxReplans);
  Assert.equal(Qwen.Calls.length, 1 + 1 + D.DualLimits.MaxReplans);
  Assert.match(Qwen.Calls[2][1].content, /It did not finish: the right arm's list was refused/);
  Assert.deepEqual(Out.Arms, D.FreshArms(), 'nothing moved: the arms are where they were');
  // The second plan finishing ends the step well.
  const Again = FakeQwen([Look, BagPlan, BagPlan, JSON.stringify({ done: true, summary: 'open' })]);
  const Recovered = await D.RunClancyDual('open the bag', Deps(Again, B.CreateMockDualBridge({ Measures: [Measured([Bag()])], Runs: [Refuse, B.MockFinished] })));
  Assert.equal(Recovered.Ended, 'done');
  Assert.equal(Recovered.Steps[0].Plans, 2);
});

Test('an arm that stopped mid-plan: Qwen gets which arm, where, and the arms\' states', async () => {
  const Trip = Request => {
    const Reply = B.MockFinished(Request);
    const Right = Request.arms.right.waypoints, At = Right.findIndex(W => W.action === 'close');
    Reply.ok = false; Reply.stopped_by = 'right';
    Reply.arms.right = { ok: false, stopped_at: At + 1, stop_reason: 'fault: protection tripped (overload)', results: Right.slice(0, At + 1).map((W, I) => ({ index: I, reached: true, jaws_empty: W.action === 'close' ? false : null })) };
    Reply.arms.left = { ok: false, stopped_at: 3, stop_reason: "stopped: the right arm's route ended early (fault: protection tripped (overload))", results: [] };
    return Reply;
  };
  const Qwen = FakeQwen([ZipLook({ final: false }), PlanText([{ name: 'let go', left: [{ dz: 5 }, Ready], right: [Open(6), Ready] }]), JSON.stringify({ done: true, summary: 'stopped early' })]);
  const Bridge = B.CreateMockDualBridge({ Measures: [Measured([HoldSpot(), PullSpot(), EndSpot()])], Runs: [Trip, B.MockFinished] });
  const Out = await D.RunClancyDual('open the bag', Deps(Qwen, Bridge));
  Assert.equal(Out.Ended, 'done');
  const Asked = Qwen.Calls[1][1].content;
  Assert.match(Asked, /It did not finish: the right arm stopped \(phase 2 "pull", waypoint 2: .*\): fault: protection tripped \(overload\); the left arm stopped \(waiting at the start of phase 3 "let go"\)/);
  Assert.match(Asked, /The right arm: at X 6 Y 32 Z 2\.2 pitch -75; HOLDING something in its jaws/);
  Assert.match(Asked, /The left arm: pressing down where the press stopped; jaws holding nothing; pressing down \(a press_down with hold/);
  Assert.equal(Work(Bridge)[2].Request.arms.right.holding, true, 'the re-plan tells the bridge the right arm holds something');
});

Test('an arm that cannot move is known before the first look: no two-arm recipe, nothing sent to it, the other arm works alone', async () => {
  const Ready_ = { right: null, left: 'connect the left arm' };
  const RightOnly = PlanText([{ name: 'pull alone', right: [Move(6, 32, 7.8, -60, { jaws: 4 }), Move(6, 32, 2.2, -60), Close, Move(-6, 32, 2.5, -60), Open(6), Ready] }], { left: 'not available', right: 'pulls the zipper alone' });
  // Qwen names the recipe anyway, then writes a plan that still uses the left arm, then a right-arm plan.
  const Qwen = FakeQwen([ZipLook(), BagPlan, RightOnly]);
  const Bridge = B.CreateMockDualBridge({ Measures: [Measured([HoldSpot(), PullSpot(), EndSpot()])], Ready: Ready_ });
  const Run = Deps(Qwen, Bridge);
  const Out = await D.RunClancyDual('open the bag', Run);
  Assert.equal(Out.Ended, 'done', Out.Summary);
  Assert.deepEqual(Bridge.Calls.map(C => C.Kind), ['arms', 'measure', 'run'], 'asked once before the look; only the right-arm plan was sent');
  Assert.match(Qwen.Calls[0][1].content[0].text, /The left arm: NOT AVAILABLE \(connect the left arm\): give it nothing to do/);
  Assert.match(Run.Events.find(E => E.Kind === 'recipe_refused').Error, /it needs both arms and the left arm is not available \(connect the left arm\)/);
  Assert.match(Qwen.Calls[1][1].content, /The recipe hold_and_pull cannot be used here \(it needs both arms and the left arm is not available/);
  Assert.match(Qwen.Calls[2][1].content, /It did not finish: the plan gives the left arm work, and it is not available \(connect the left arm\)\. Nothing moved on either arm\./);
  Assert.deepEqual(Object.keys(Work(Bridge)[1].Request.arms), ['right']);
  Assert.equal(Out.Arms.left.Unavailable, 'connect the left arm');
  Assert.equal(Out.Steps[0].Plans, 2);
});

Test('an unreadable plan is asked for again once with the reason', async () => {
  const Qwen = FakeQwen([LookText({ step: 'wave with both arms' }), 'not json at all', PlanText([{ name: 'wave', left: [Move(10, 25, 20, -10), Ready], right: [Move(-10, 25, 20, -10), Ready] }]), JSON.stringify({ done: true, summary: 'waved' })]);
  const Bridge = B.CreateMockDualBridge();
  const Run = Deps(Qwen, Bridge);
  const Out = await D.RunClancyDual('wave', Run);
  Assert.equal(Out.Ended, 'done');
  Assert.deepEqual(Work(Bridge).map(C => C.Kind), ['run'], 'no targets: nothing to measure');
  Assert.match(Qwen.Calls[2].at(-1).content, /That reply could not be used: no JSON object in the reply/);
  Assert.equal(Run.Events.filter(E => E.Kind === 'bad_reply').length, 1);
});

Test('a target that could not be measured is pointed at again, then the task ends', async () => {
  const Lost = { ok: true, targets: [{ label: 'bag', kind: 'item', ok: false, item: { ok: false, reason: 'nothing raised near the point' }, point_cm: null, reach: {} }] };
  const Look = LookText({ step: 'hold the bag', targets: [{ label: 'bag', point: [500, 500], kind: 'item' }] });
  const Qwen = FakeQwen([Look]);
  const Bridge = B.CreateMockDualBridge({ Measures: [Lost] });
  const Out = await D.RunClancyDual('hold the bag', Deps(Qwen, Bridge));
  Assert.equal(Out.Ended, 'error');
  Assert.match(Out.Summary, /could not measure bag: nothing raised near the point/);
  Assert.equal(Qwen.Calls.length, 1 + D.DualLimits.MaxMeasureFails);
  Assert.match(Qwen.Calls[1][1].content[0].text, /Your point could not be measured \(bag: nothing raised near the point\)\. Point again more carefully/);
  Assert.equal(Work(Bridge).filter(C => C.Kind === 'run').length, 0);
});

Test('Stop mid-run ends the task stopped and stops both arms on the bridge', async () => {
  const Abort = new AbortController();
  let Stops = 0;
  const Slow = B.CreateMockDualBridge({ Measures: [Measured([HoldSpot(), PullSpot(), EndSpot()])], DelayMs: 40 });
  const Bridge = { Measure: Slow.Measure, RunDual: Slow.RunDual, StopAll: () => { Stops += 1; } };
  const Qwen = FakeQwen([ZipLook()]);
  const Run = Deps(Qwen, Bridge, { Signal: Abort.signal });
  const Going = D.RunClancyDual('open the bag', Run);
  await new Promise(Done => setTimeout(Done, 60));  // the measure is back, the run is in flight
  Abort.abort();
  const Out = await Going;
  Assert.equal(Out.Ended, 'stopped');
  Assert.equal(Stops, 1, 'one Stop for both arms');
  Assert.equal(Work(Slow).filter(C => C.Kind === 'run').length, 1);
});

Test('a run call that fails (no answer, the connection dropped) stops both arms and ends the step with the reason', async () => {
  let Stops = 0;
  const Mock = B.CreateMockDualBridge({ Measures: [Measured([HoldSpot(), PullSpot(), EndSpot()])] });
  const Bridge = { Measure: Mock.Measure, RunDual: async () => { throw new Error('http://127.0.0.1:8000/run_dual did not answer in 300 s'); }, StopAll: () => { Stops += 1; } };
  const Qwen = FakeQwen([ZipLook(), BagPlan]);
  const Out = await D.RunClancyDual('open the bag', Deps(Qwen, Bridge));
  Assert.equal(Out.Ended, 'error');
  Assert.match(Out.Summary, /the bridge call failed: http:\/\/127\.0\.0\.1:8000\/run_dual did not answer in 300 s/);
  Assert.equal(Stops, 1, 'the failed call stopped the arms');
  Assert.equal(Qwen.Calls.length, 1, 'no re-plan: the bridge is not answering');
});

Test('a done look ends at once with nothing moved; no camera frame ends with the reason', async () => {
  const Bridge = B.CreateMockDualBridge();
  const Out = await D.RunClancyDual('open the bag', Deps(FakeQwen([JSON.stringify({ reasoning: 'already open', previous_done: null, done: true, summary: 'the bag is already open' })]), Bridge));
  Assert.equal(Out.Ended, 'done');
  Assert.equal(Work(Bridge).length, 0);
  const Blind = await D.RunClancyDual('open the bag', { ...Deps(FakeQwen([]), Bridge), Capture: async () => null });
  Assert.deepEqual([Blind.Ended, Blind.Summary], ['error', 'no camera frame']);
});

Test('a bridge that has not loaded Clancy Dual ends the task at once, before any model call', async () => {
  const Qwen = FakeQwen([ZipLook()]);
  const Old = { Measure: async () => { throw new Error('the bridge has no /dual_measure (restart the bridge to load Clancy Dual)'); }, RunDual: async () => { throw new Error('unused'); } };
  const Out = await D.RunClancyDual('open the bag', Deps(Qwen, Old));
  Assert.deepEqual([Out.Ended, Out.Summary], ['error', 'the bridge has no /dual_measure (restart the bridge to load Clancy Dual)']);
  Assert.equal(Qwen.Calls.length, 0);
});

Test('the step limit ends a task that never says done or final', async () => {
  const Qwen = FakeQwen([LookText({ step: 'wave' }), PlanText([{ name: 'wave', right: [Move(-10, 25, 20, -10), Ready] }])]);
  // The fake repeats its last reply (a plan) for every later look: each is an unreadable look.
  const Out = await D.RunClancyDual('wave forever', Deps(Qwen, B.CreateMockDualBridge()));
  Assert.equal(Out.Ended, 'error');
  Assert.match(Out.Summary, /look reply could not be used/);
  const Looping = { Calls: 0, Ask: async Messages => { Looping.Calls += 1; return typeof Messages[1].content === 'string' ? PlanText([{ name: 'wave', right: [Ready] }]) : LookText({ step: 'wave' }); } };
  const Limit = await D.RunClancyDual('wave forever', Deps(Looping, B.CreateMockDualBridge()));
  Assert.deepEqual([Limit.Ended, Limit.Steps.length], ['step_limit', D.DualLimits.MaxSteps]);
});

Test('plan lines show each arm, holds, pushes, moves by, lockstep and the contact check', () => {
  Assert.deepEqual(D.PlanLines(D.ParseDualPlan(BagPlan).Value), [
    '1 approach: L (8, 28, 6) p-70 j1.2 → press_down 5.2 hold | R (-6, 30, 8) p-90 j4',
    '2 pull the zipper: L hold | R (-6, 30, 1) p-90 → close normal → (-12, 30, 1) p-90',
    '3 let go: L by (+0, +0, +5) → ready | R open 6 → (-12, 30, 8) p-90 → ready']);
  const Lift = R.ExpandLiftTogether({ Name: 'lift_together', Item: 1, Place: null, LiftCm: 6, Keep: true }, [Box()]).Plan;
  Assert.deepEqual(D.PlanLines(Lift).slice(1), ['2 squeeze [check contact]: L push (-5.5, +0, +0) hold | R push (+5.5, +0, +0) hold',
    '3 lift together [lockstep]: L by (-0.5, +0, +3) → by (+0, +0, +3) | R by (+0.5, +0, +3) → by (+0, +0, +3)']);
});

Test('the mock bridge runs the whole loop with its own plausible answers', async () => {
  const Bridge = B.CreateMockDualBridge();
  const Out = await D.RunClancyDual('open the bag', Deps(FakeQwen([ZipLook()]), Bridge));
  Assert.equal(Out.Ended, 'done', Out.Summary);
  Assert.equal(Work(Bridge)[0].Request.targets.length, 3);
  const Reply = B.MockFinished(Work(Bridge)[1].Request);
  Assert.deepEqual(Reply.sync.map(S => S.name), ['2 pull', '3 let go']);
});

// ---------- the recipes' requests, as the bridge's own tests run them ----------

Test('the recipes\' /run_dual requests are the ones the bridge tests run on its fake arms (back end/TestFixtures/DualRecipes.json)', async () => {
  const Fs = await import('node:fs');
  const File = Path.join(Root, '..', 'back end', 'TestFixtures', 'DualRecipes.json');
  const Requests = Plan => D.CompileDual(Plan, D.FreshArms()).map(Part => Part.Request);
  const Now = {
    Note: 'Written by AI Controlled WebApp/TestClancyDual.mjs (UPDATE_FIXTURES=1 node --test TestClancyDual.mjs): the /run_dual requests lib/ClancyDualRecipes.ts writes for these measured targets. back end/TestDualRoute.py runs them on the fake arms.',
    hold_and_pull: { targets: [HoldSpot(), PullSpot(), EndSpot()].map(T => ({ label: T.label, point_cm: T.point_cm })),
      requests: Requests(R.ExpandHoldAndPull({ Name: 'hold_and_pull', Hold: 1, Grab: 2, PullTo: 3, HoldArm: 'auto', Grip: 'pinch' }, [HoldSpot(), PullSpot(), EndSpot()]).Plan) },
    lift_together: { item: Box().item, requests: Requests(R.ExpandLiftTogether({ Name: 'lift_together', Item: 1, Place: null, LiftCm: 8, Keep: false }, [Box()]).Plan) },
    lift_and_carry: { item: Box().item, requests: Requests(R.ExpandLiftTogether({ Name: 'lift_together', Item: 1, Place: 2, LiftCm: 8, Keep: false }, [Box(), B.MockTarget('tray', { x: 3, y: 32, z: -2.3 }, { Kind: 'spot' })]).Plan) },
  };
  const Text = JSON.stringify(Now, null, 1) + '\n';
  if (process.env.UPDATE_FIXTURES === '1') Fs.writeFileSync(File, Text);
  Assert.equal(Fs.readFileSync(File, 'utf8').replace(/\r\n/g, '\n'), Text, 'the fixture is stale: run UPDATE_FIXTURES=1 node --test TestClancyDual.mjs, then python "back end/TestDualRoute.py"');
});
