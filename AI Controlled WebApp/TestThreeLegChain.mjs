import { build as Build } from 'esbuild';
import { readFileSync as ReadFile } from 'node:fs';
import { createRequire as CreateRequire } from 'node:module';
import { test as Test } from 'node:test';
import Assert from 'node:assert/strict';
import Path from 'node:path';
import { fileURLToPath as FilePath } from 'node:url';
import { PinnedHome } from './UiTestLib.mjs';

// THREE-LEG CHAIN (src/lib/AiChain.ts, 2026-12-04, Aaran: chained moves approved): descend -> close -> lift as ONE motion.
// The rules about its first move, the CLOSE GATE that replaces the image between the descent and the close, how the
// check-in describes the run, and the NEXT STEP that offers it (src/lib/AiMeasurements.ts). No bridge, no model, no hardware.
const Root = Path.dirname(FilePath(import.meta.url));
const Load = async Entry => {
  const Bundle = await Build({ entryPoints: [Path.join(Root, Entry)], bundle: true, platform: 'node', format: 'cjs', write: false, logLevel: 'error' });
  const Module = { exports: {} };
  new Function('module', 'exports', 'require', Bundle.outputFiles[0].text)(Module, Module.exports, CreateRequire(import.meta.url));
  return Module.exports;
};
const { FirstLegRefusalReason, ChainCloseGateIssue, DescribeChainRun, ChainRunLegs, ChainPartWord, ThreeLegRules, ChainLastTipPart, ChainPartIsTip } = await Load('src/lib/AiChain.ts');

Test('the final tip move of a chain: two legs as ChainPartIsTip, three legs one later', () => {
  for (const Order of ['before', 'after']) {
    const Two = ChainLastTipPart(Order, false);
    Assert.equal(ChainPartIsTip(Order, Two), true, Order);
    Assert.equal(2 <= Two, ChainPartIsTip(Order, 2), `${Order}: a refused second part clears the mark exactly when it was the tip move`);
  }
  Assert.equal(ChainLastTipPart('before', true), 3, 'descend, close, lift: the lift');
  Assert.equal(ChainLastTipPart('after', true), 2, 'first move, move, gripper: the second move');
});

const Grasp = { x: 7.1, y: 32.0, z: -0.8 };
const Hover = { x: 7.1, y: 32.0, z: 5.2 };
const Prism = { Label: 'usb drive', Footprint: [{ x: 8, y: 31 }, { x: 10, y: 31 }, { x: 10, y: 33 }, { x: 8, y: 33 }], BaseZ: -2.5, TopZ: -0.4,
  SupportZ: -2.5, Centre: { x: 9, y: 32 }, SizeCm: [2, 2] };
const Task = { Prism, Label: 'usb drive' };

Test('a descent chained with the close goes only onto the GRASP PLAN grasp point', () => {
  const Shape = { Start: Hover, End: Grasp, GripperKind: 'close', Order: 'before', GraspPoint: Grasp, Task, Held: null };
  Assert.equal(FirstLegRefusalReason(Shape), null);
  // Within the 1 cm allowed for rounding and the snap.
  Assert.equal(FirstLegRefusalReason({ ...Shape, End: { ...Grasp, z: Grasp.z + 0.9 } }), null);
  Assert.match(FirstLegRefusalReason({ ...Shape, End: { ...Grasp, x: Grasp.x + 2 } }), /ends 2\.0 cm from the GRASP PLAN's grasp point/);
  // No plan: the descent is never chained with the close.
  Assert.match(FirstLegRefusalReason({ ...Shape, GraspPoint: null }), /only onto a GRASP PLAN's grasp point/);
});

Test('an open or narrow after a first move low beside the task object is warned', () => {
  const Beside = { x: 7.5, y: 32.0, z: -1.5 };
  Assert.match(FirstLegRefusalReason({ Start: Hover, End: Beside, GripperKind: 'open', Order: 'before', GraspPoint: Grasp, Task, Held: null }),
    /ends beside the usb drive below its top, where the gripper would then open/);
  // Above it, or holding it, it passes.
  Assert.equal(FirstLegRefusalReason({ Start: Hover, End: Hover, GripperKind: 'open', Order: 'before', GraspPoint: Grasp, Task, Held: null }), null);
  Assert.equal(FirstLegRefusalReason({ Start: Hover, End: Beside, GripperKind: 'open', Order: 'before', GraspPoint: Grasp, Task,
    Held: { Label: 'usb drive', Fraction: 0.3 } }), null);
});

Test('the CLOSE GATE passes untouched, unloaded jaws and stops on a push, a load or a bridge stop', () => {
  const Clear = { CommandedFraction: 0.5, PresentFraction: 0.49, LoadPercent: 3, LoadAgeS: 0.2, BridgeStopped: false };
  Assert.equal(ChainCloseGateIssue(Clear), null);
  // No load reading, or a stale one, does not block.
  Assert.equal(ChainCloseGateIssue({ ...Clear, LoadPercent: null, LoadAgeS: null }), null);
  Assert.equal(ChainCloseGateIssue({ ...Clear, LoadPercent: 60, LoadAgeS: ThreeLegRules.LoadFreshS + 1 }), null);
  Assert.match(ChainCloseGateIssue({ ...Clear, PresentFraction: 0.4 }), /the jaws read 40% open after the descent, not the 50% they were set to/);
  Assert.match(ChainCloseGateIssue({ ...Clear, LoadPercent: 35 }), /35% load after the descent \(more than 20%\)/);
  // A signed load reading counts by its size.
  Assert.match(ChainCloseGateIssue({ ...Clear, LoadPercent: -35 }), /35% load/);
  Assert.match(ChainCloseGateIssue({ ...Clear, BridgeStopped: true }), /the bridge stopped the descent before the close/);
});

Test('a three-leg run is described leg by leg for the check-in', () => {
  const Run = { Order: 'before', First: 'move the tip to X 7.1, Y 32, Z -0.8 cm, wrist -53.6 deg', Gripper: 'close the gripper',
    Tip: 'move the tip to X 7.1, Y 32, Z 5.2 cm, wrist -53.6 deg', Results: ['sent', 'sent', 'sent'], Why: null };
  Assert.deepEqual(ChainRunLegs(Run), [Run.First, Run.Gripper, Run.Tip]);
  Assert.match(DescribeChainRun(Run), /^It was a chained motion of 3 parts: first move the tip to X 7\.1, Y 32, Z -0\.8 cm.*, then close the gripper, then move the tip to X 7\.1, Y 32, Z 5\.2 cm.*; every part ran, in that order\.$/);
  const Gated = { ...Run, Results: ['sent', 'not-sent', 'not-sent'], Why: 'the jaws read 40% open after the descent, not the 50% they were set to.' };
  Assert.match(DescribeChainRun(Gated), /only move the tip to X 7\.1, Y 32, Z -0\.8 cm, wrist -53\.6 deg ran: the second part \(close the gripper\) was not sent: the jaws read 40% open after the descent, not the 50% they were set to, and nothing after it was sent\.$/);
  const Refused = { ...Run, Results: ['refused', 'not-sent', 'not-sent'], Why: 'the bridge refused it' };
  Assert.match(DescribeChainRun(Refused), /no part ran: the first part \(move the tip .*\) was refused by the bridge: the bridge refused it, and nothing after it was sent\.$/);
  Assert.match(DescribeChainRun({ ...Run, Results: ['skipped', 'sent', 'sent'] }), /every part ran or had nothing to do \(move the tip to X 7\.1, Y 32, Z -0\.8 cm, wrist -53\.6 deg had nothing to do\)/);
  // The two-leg description is unchanged.
  Assert.match(DescribeChainRun({ ...Run, First: undefined, Results: ['sent', 'sent'] }), /both parts ran, in that order\.$/);
  Assert.deepEqual([0, 1, 2].map(ChainPartWord), ['first', 'second', 'third']);
});

// --- App.tsx: the parser, the checks and the legs of a three-leg chain ---------------------------------------------
const LibBundle = await Build({ stdin: { contents: `export * from './robotModel';`, resolveDir: Path.join(Root, 'src/lib'), loader: 'ts' },
  bundle: true, platform: 'node', format: 'cjs', write: false, plugins: [PinnedHome] });
const Lib = { exports: {} };
new Function('require', 'module', 'exports', LibBundle.outputFiles[0].text)(CreateRequire(import.meta.url), Lib, Lib.exports);
const Api = Lib.exports;
const AppBundle = await Build({ stdin: { contents: ReadFile(Path.join(Root, 'src/App.tsx'), 'utf8')
  + '\nexport { parseAiResponse as ParseResponse, validateAiMotionProposal as Validate, INITIAL_SERVOS as Servos, aiSnapInput as SnapInput,'
  + ' chainLegs as ChainLegs, chainCardSteps as ChainCardSteps, buildAiSystemPrompt as AiPrompt };',
  resolveDir: Path.join(Root, 'src'), loader: 'tsx' }, bundle: true, platform: 'node', format: 'cjs', write: false, loader: { '.css': 'empty' }, plugins: [PinnedHome] });
globalThis.window ??= { location: { hostname: 'localhost' } };
const AppModule = { exports: {} };
new Function('require', 'module', 'exports', AppBundle.outputFiles[0].text)(CreateRequire(import.meta.url), AppModule, AppModule.exports);
const App = AppModule.exports;

const GripperAt = Fraction => {
  const Servos = structuredClone(App.Servos);
  const Raw = Api.fractionToRaw(Servos.gripper, Fraction);
  Object.assign(Servos.gripper, { presentRaw: Raw, targetRaw: Raw });
  return Servos;
};
const TipOf = Servos => { const Angles = Api.currentAngles(Servos); return { ...Api.forwardKinematics(Angles).at(-1), wristPitch: Api.wristPitchFromAngles(Angles) }; };
const Parse = (Servos, Motion) => App.ParseResponse(JSON.stringify({ response_to_user: 'x', task_status: 'continue', motion_proposal: Motion }), TipOf(Servos), Servos).motion;
const Open = GripperAt(0.8);
const Tip = TipOf(Open), TipShown = Api.mirrorDisplayPoint(Tip);
// A first move 2 cm straight up from where the tip is (the folded Home reaches no lower at its wrist), the close, and a 4 cm lift.
const Down = { x: Number(TipShown.x.toFixed(1)), y: Number(TipShown.y.toFixed(1)), z: Number((TipShown.z + 2).toFixed(1)) };
const Three = { first_target_cm: Down, first_wrist_pitch_degrees: Number(Tip.wristPitch.toFixed(1)), move_delta_cm: { left: 0, farther: 0, up: 4 }, gripper_before: 0 };
const Near = (A, B, Cm = 0.06) => Math.hypot(A.x - B.x, A.y - B.y, A.z - B.z) <= Cm;

Test('first_target_cm makes a three-leg chain: the descent, the close, then the lift read from the descent', () => {
  const Motion = Parse(Open, Three);
  Assert.ok(Motion.chainFirst, 'a first move');
  Assert.ok(Near(Api.mirrorDisplayPoint(Motion.chainFirst.target), Down), 'the first move goes to first_target_cm');
  Assert.equal(Motion.chain.Order, 'before');
  Assert.equal(Motion.chain.Fraction, 0);
  Assert.equal(Motion.chain.Together, undefined, 'never run together');
  // The lift is 4 cm up from the first target, not from the tip.
  Assert.ok(Near(Api.mirrorDisplayPoint(Motion.target), { ...Down, z: Down.z + 4 }), JSON.stringify(Api.mirrorDisplayPoint(Motion.target)));
  Assert.equal(Motion.relative, false);
  Assert.ok(Near(Motion.anchor, Tip, 0.001), 'planned from the tip as it is');
  const Legs = App.ChainLegs(Motion, true);
  Assert.deepEqual(Legs.map(Leg => Leg.Kind), ['tip', 'gripper', 'tip']);
  Assert.equal(App.ChainCardSteps(Motion, Open, true).length, 3);
  Assert.match(App.ChainCardSteps(Motion, Open, true)[1], /^Close the gripper/);
  // The snap of the lift starts where the descent ends.
  Assert.ok(Near(App.SnapInput(Motion, Open, 'up', undefined, []).Anchor, Motion.chainFirst.target, 0.001));
});

Test('a three-leg chain is checked leg by leg: the descent from the arm as it is, the rest from where it ends', () => {
  const Checked = App.Validate(Parse(Open, Three), 'up', Open);
  Assert.deepEqual(Checked.issues, [], Checked.issues.join(' '));
  // No GRASP PLAN here: the descent chained with a close is warned about (the rules warn, never refuse).
  Assert.match(Checked.warnings.join(' '), /A descent is chained with the close only onto a GRASP PLAN's grasp point/);
  // A first target the arm cannot reach refuses the whole chain, said as the first part's.
  const Far = App.Validate(Parse(Open, { ...Three, first_target_cm: { x: 0, y: 90, z: 0 } }), 'up', Open);
  Assert.equal(Far.possible, false);
  Assert.match(Far.issues.join(' '), /^First part \(first_target_cm\): /);
  // The lift after the close is still held to a straight lift.
  const Sideways = App.Validate(Parse(Open, { ...Three, move_delta_cm: { left: 3, farther: 0, up: 4 } }), 'up', Open);
  Assert.match(Sideways.warnings.join(' '), /After a close the only tip move that may be chained is a straight lift/);
});

Test('first_target_cm alone, without a gripper action that changes the jaws, or without x, y and z is refused', () => {
  for (const Motion of [{ first_target_cm: Down, move_delta_cm: { left: 0, farther: 0, up: 4 } },
    { ...Three, gripper_before: 0.8 }, { first_target_cm: Down, gripper_before: 0 }]) {
    const Parsed = Parse(Open, Motion);
    Assert.ok(Parsed, JSON.stringify(Motion));
    Assert.match(App.Validate(Parsed, 'up', Open).issues.join(' '), /first_target_cm runs only as the first part of a chained motion/, JSON.stringify(Motion));
  }
  const NoZ = Parse(Open, { ...Three, first_target_cm: { x: Down.x, y: Down.y } });
  Assert.match(App.Validate(NoZ, 'up', Open).issues.join(' '), /first_target_cm must give x, y and z/);
  // A plain chain is unchanged: two legs.
  const Two = Parse(Open, { move_delta_cm: { left: 0, farther: 0, up: 4 }, gripper_before: 0 });
  Assert.equal(Two.chainFirst, undefined);
  Assert.deepEqual(App.ChainLegs(Two, true).map(Leg => Leg.Kind), ['gripper', 'tip']);
});

Test('the system prompt teaches the three-part chain for the GRASP PLAN only', () => {
  const Prompt = App.AiPrompt('', true, true, 'Behind');
  Assert.match(Prompt, /THREE PARTS: "first_target_cm":\{"x":\.\.,"y":\.\.,"z":\.\.\} with "first_wrist_pitch_degrees" adds a tip move run BEFORE the gripper action and the tip move/);
  Assert.match(Prompt, /it is only for the GRASP PLAN's descent, close and lift, exactly as the NEXT STEP gives it/);
});
