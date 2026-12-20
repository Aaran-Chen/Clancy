import { build as Build } from 'esbuild';
import { createRequire as CreateRequire } from 'node:module';
import { test as Test } from 'node:test';
import Assert from 'node:assert/strict';
import Fs from 'node:fs';
import Path from 'node:path';
import { fileURLToPath as FilePath } from 'node:url';

// THE CRUSHED CUP (2026-12-04 Q10 00:06:30, Q12 00:10:00, Q13 00:12:36, back end/captures/2026-12-04/recording): the
// chained close-and-lift's close met the cup, the squeeze pushed shoulder_pan about 20 steps off its hold, the bridge
// stopped holding ("left the checked basket route", a motion_abort), and the task ended "chain interrupted" with the cup
// in the jaws. The bridge's stop stays; the close now counts as done where the jaws met the cup, and the lift follows.
const Root = Path.dirname(FilePath(import.meta.url));
const Load = async (File) => {
  const Bundle = await Build({ entryPoints: [Path.join(Root, File)], bundle: true, platform: 'node', format: 'cjs', write: false, logLevel: 'error' });
  const Module = { exports: {} };
  new Function('module', 'exports', 'require', Bundle.outputFiles[0].text)(Module, Module.exports, CreateRequire(import.meta.url));
  return Module.exports;
};
const { ChainCloseHeldOnContact } = await Load('src/lib/AiTaskLoop.ts');
const { CrushableTrashGrip } = await Load('src/lib/TrashSort.ts');

// Q13: open 80% -> sent to 30% (raw 1015), stopped at about 37% (raw 1091) on the cup.
const Wait = { approvedAt: 0, epoch: 5, startedAt: 1, StartedEpoch: 6,
  Chain: { Part: 1, Next: { Kind: 'tip', Target: { x: 0, y: 0, z: 6, wristPitch: 0 } }, CheckIn: true, EndsTask: false,
    First: { Kind: 'gripper', TargetRaw: 1015, Fraction: 0.3 }, StartRaw: { gripper: 1711 } } };
const Sent = { Kind: 'grip_strength', T: 100 }, Abort = { Kind: 'motion_abort', T: 101 };
const Arm = { Torque: true, Fault: false, StartFraction: 0.8, PresentFraction: 0.37 };

Test('a close the bridge stopped holding on the cup counts as done', () => {
  Assert.equal(ChainCloseHeldOnContact(Wait, Sent, Abort, Arm), true);
});

Test('anything else still ends the task', () => {
  Assert.equal(ChainCloseHeldOnContact(Wait, Sent, Sent, Arm), false, 'no new bridge stop (Hold, Home, a slider)');
  Assert.equal(ChainCloseHeldOnContact(Wait, Abort, Abort, Arm), false, 'the stop was there before the motion');
  Assert.equal(ChainCloseHeldOnContact(Wait, Sent, Abort, { ...Arm, Torque: false }), false, 'Coast');
  Assert.equal(ChainCloseHeldOnContact(Wait, Sent, Abort, { ...Arm, Fault: true }), false, 'a latched fault');
  Assert.equal(ChainCloseHeldOnContact(Wait, Sent, Abort, { ...Arm, PresentFraction: 0.31 }), false, 'the jaws reached their goal: nothing held');
  Assert.equal(ChainCloseHeldOnContact(Wait, Sent, Abort, { ...Arm, StartFraction: 0.3 }), false, 'not a close');
  const Tip = { ...Wait, Chain: { ...Wait.Chain, First: { Kind: 'tip', Target: { x: 0, y: 0, z: 0, wristPitch: 0 } } } };
  Assert.equal(ChainCloseHeldOnContact(Tip, Sent, Abort, Arm), false, 'a tip leg');
  Assert.equal(ChainCloseHeldOnContact({ ...Wait, Chain: { ...Wait.Chain, Next: null } }, Sent, Abort, Arm), false, 'no lift to follow');
});

Test('crushable trash closes gently unless a grip was chosen', () => {
  const Item = (Label, Measured, X, Y, Trash) => ({ Id: 0, Label, Measured, X, Y, Z: -4, TopZ: 8, Trash, Reason: '' });
  const List = { Task: 't', At: 0, Seconds: 1, Retried: false, Items: [Item('crushed green cup', 'cup', -20.3, 26.5, true),
    Item('sponge', 'sponge', -6.2, 34.6, false), Item('crumpled paper ball', 'crumpled paper', 0.5, 33.8, true), Item('metal block', 'block', 10, 30, true)] };
  const None = { Level: null, By: null };
  Assert.deepEqual(CrushableTrashGrip(None, List, { x: -20.3, y: 26.5, label: 'cup' }), { Level: 'normal', By: 'task' });
  Assert.deepEqual(CrushableTrashGrip(None, List, { x: 0.5, y: 33.8 }), { Level: 'normal', By: 'task' });
  Assert.deepEqual(CrushableTrashGrip(None, List, { x: 10, y: 30 }), None, 'not crushable');
  Assert.deepEqual(CrushableTrashGrip(None, List, { x: -6.2, y: 34.6 }), None, 'kept, not trash');
  const Firm = { Level: 'firm', By: 'task' };
  Assert.equal(CrushableTrashGrip(Firm, List, { x: -20.3, y: 26.5 }), Firm, 'a chosen grip stands');
  Assert.equal(CrushableTrashGrip(None, null, { x: -20.3, y: 26.5 }), None, 'no trash sort, no name');
  // A direct pick (Q24 2026-12-04): the object's name decides it; a grip the task or Settings chose still stands.
  Assert.deepEqual(CrushableTrashGrip(None, null, { x: -15.9, y: 30.4, label: 'green paper cup' }), { Level: 'normal', By: 'task' });
  Assert.deepEqual(CrushableTrashGrip({ Level: 'gentle', By: 'ai' }, null, { x: -15.9, y: 30.4, label: 'cup' }), { Level: 'normal', By: 'task' });
  Assert.equal(CrushableTrashGrip({ Level: 'gentle', By: 'task' }, null, { x: -15.9, y: 30.4, label: 'cup' }).Level, 'gentle', 'the task asked for gentle');
  Assert.deepEqual(CrushableTrashGrip(None, null, { x: 0, y: 30, label: 'sponge' }), None, 'not crushable');
  // Q16 00:48:10: the model chose gentle; the GRASP PLAN's soft close stopped at 30% on nothing.
  Assert.deepEqual(CrushableTrashGrip({ Level: 'gentle', By: 'ai' }, List, { x: -20.3, y: 26.5 }), { Level: 'normal', By: 'task' });
  const Setting = { Level: 'gentle', By: 'setting' };
  Assert.equal(CrushableTrashGrip(Setting, List, { x: -20.3, y: 26.5 }), Setting, 'the grip chosen in Settings stands');
  const App = Fs.readFileSync(Path.join(Root, 'src/App.tsx'), 'utf8');
  Assert.match(App, /IsSoftObject\(\[[^\]]*\],\s*CrushableTrashGrip\(TaskGripRef\.current, TrashListRef\.current, Seen\)\.Level/);
});

Test('the app continues a contact-held close and uses the crushable grip', () => {
  const App = Fs.readFileSync(Path.join(Root, 'src/App.tsx'), 'utf8');
  const Branch = App.slice(App.indexOf('if (ChainLegInterrupted(aiSettleWait'), App.indexOf('if (ChainLegInterrupted(aiSettleWait') + 1800);
  Assert.ok(Branch.indexOf('ChainCloseHeldOnContact(') < Branch.indexOf('EndAiTask('));
  Assert.match(Branch, /StartedEpoch: LastMotionEpochRef\.current/);
  Assert.match(App, /aiTaskRef\.current \? CrushableTrashGrip\(TaskGripRef\.current, TrashListRef\.current/);
  Assert.match(App, /!\(Closing && \(GripperGraspHoldRef\.current \|\| OnContact\)\)/);
});
