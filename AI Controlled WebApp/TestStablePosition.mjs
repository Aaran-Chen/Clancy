import { build as Build } from 'esbuild';
import { createRequire as CreateRequire } from 'node:module';
import { test as Test } from 'node:test';
import Assert from 'node:assert/strict';
import Path from 'node:path';
import { fileURLToPath as FilePath } from 'node:url';

// THE TASK OBJECT'S STABLE POSITION (src/lib/StablePosition.ts). 2026-12-04 07:49-07:59, "pick up and drop the paper cup
// into your basket": the paper cup stood still in its holder while the camera read it at Y 29.5, 22.8, 28.9 and 25.0, and
// each GRASP PLAN followed the reading of its moment. The readings below are that session's
// (back end/captures/2026-12-04/recording/ai.jsonl). No bridge, no model, no hardware.
const Root = Path.dirname(FilePath(import.meta.url));
const Bundle = await Build({ entryPoints: [Path.join(Root, 'src/lib/StablePosition.ts')], bundle: true, platform: 'node', format: 'cjs', write: false, logLevel: 'error' });
const Module = { exports: {} };
new Function('module', 'exports', 'require', Bundle.outputFiles[0].text)(Module, Module.exports, CreateRequire(import.meta.url));
const { StablePosition, StableRules, LabelFamily } = Module.exports;

const Reading = (label, x, y, Extra = {}) => ({ label, x, y, z: -3.7, topZ: 5.1, heightCm: 8.8, sizeCm: [8.6, 5.4], extrapolated: false, unstable: false,
  depthMeasured: true, supportMeasured: true, supportZMeasured: -3.6, validFraction: 0.8, supportBranch: 'desk', taskMatch: true, taskQueryOnly: false, ...Extra });
const Clean = { Clean: true, Held: false };
// Runs readings through StablePosition, each with the history the last one left; the last result.
const Run = (Readings, Options = Clean) => {
  let History = [], Result = null;
  for (const Item of Readings) {
    Result = StablePosition(History, Item, Options);
    History = Result.History;
  }
  return Result;
};

Test('the median of the last clean readings leaves out the reading that jumped 6 cm', () => {
  // 15:49 to 15:55: four clean readings within 2.5 cm, then the cup read 6 cm nearer (Y 22.8) though it never moved.
  const Logged = [Reading('paper cup', -17.27, 27.8), Reading('paper cup', -17.76, 29.21), Reading('paper cup', -19.4, 28.89),
    Reading('paper cup', -17.33, 28.66)];
  const Jumped = Reading('cup', -18.8, 22.76);
  const Result = Run([...Logged, Jumped]);
  Assert.equal(Result.Used, 5);
  // The median of Y 27.8, 29.21, 28.89, 28.66, 22.76 is 28.66: the jump is left out.
  Assert.equal(Result.Object.y, 28.66);
  Assert.equal(Result.Object.x, -17.76);
  Assert.ok(Result.ShiftCm > 5.5, `moved the jumped reading ${Result.ShiftCm} cm back`);
  // Only X and Y: its size and top stay this reading's.
  Assert.equal(Result.Object.label, 'cup');
  Assert.deepEqual(Result.Object.sizeCm, Jumped.sizeCm);
  Assert.equal(Result.Object.topZ, Jumped.topZ);
  // The reading itself is not changed, and the history holds copies of it.
  Assert.equal(Jumped.y, 22.76);
  Assert.notEqual(Result.History.at(-1), Jumped);
});

Test('fewer than three clean readings: the reading as measured', () => {
  const First = StablePosition([], Reading('paper cup', -17.27, 27.8), Clean);
  Assert.equal(First.Used, 0);
  Assert.equal(First.Object.y, 27.8);
  const Second = StablePosition(First.History, Reading('paper cup', -18.8, 22.76), Clean);
  Assert.equal(Second.Used, 0);
  Assert.equal(Second.Object.y, 22.76);
  Assert.equal(Second.History.length, 2);
});

Test('the window keeps the last five', () => {
  const Many = Array.from({ length: 8 }, (_, Index) => Reading('paper cup', -17 - Index * 0.1, 28 + Index * 0.1));
  const Result = Run(Many);
  Assert.equal(Result.History.length, StableRules.Window);
  Assert.equal(Result.History[0].y, Many[3].y);
  Assert.equal(Result.Object.y, Number(Many[5].y.toFixed(2)));
});

Test('a real move, another object, a reading with the arm over it and the jaws closing', () => {
  const Still = [Reading('paper cup', -17.27, 27.8), Reading('paper cup', -17.76, 29.21), Reading('paper cup', -17.33, 28.66)];
  const Settled = Run(Still);
  // Moved 10 cm (JumpCm or more): the history starts again from it.
  const Moved = StablePosition(Settled.History, Reading('paper cup', -7, 27), Clean);
  Assert.equal(Moved.History.length, 1);
  Assert.equal(Moved.Used, 0);
  Assert.equal(Moved.Object.x, -7);
  // Another kind of object read there: starts again too.
  const Other = StablePosition(Settled.History, Reading('tissue box', -17.5, 28.5), Clean);
  Assert.equal(Other.History.length, 1);
  // Not clean (the arm over it): as measured, the history kept as it was.
  const Hidden = StablePosition(Settled.History, Reading('paper cup', -18.8, 22.76), { Clean: false, Held: false });
  Assert.equal(Hidden.Object.y, 22.76);
  Assert.equal(Hidden.History, Settled.History);
  // The jaws closed on it: the history is cleared.
  const Held = StablePosition(Settled.History, Reading('paper cup', -17.3, 28), { Clean: false, Held: true });
  Assert.deepEqual(Held.History, []);
  Assert.equal(Held.Used, 0);
});

Test('label families: a paper cup and a cup are one kind, a cup and a box are not', () => {
  Assert.equal(LabelFamily('paper cup'), 'cup');
  Assert.equal(LabelFamily('Cups'), 'cup');
  Assert.equal(LabelFamily('cup'), 'cup');
  Assert.equal(LabelFamily('glass'), 'glass');
  Assert.notEqual(LabelFamily('tissue box'), LabelFamily('paper cup'));
});

Test('a partial reading (Q22: 2.8 x 3.4 cm of a 6.3 x 9.7 cm cup) takes the shape and place of the clean readings before it', () => {
  const Whole = [Reading('paper cup', -18.34, 25.02, { sizeCm: [6.3, 9.7], topZ: 4.44, heightCm: 7.85 }),
    Reading('paper cup', -16.3, 26.1, { sizeCm: [6.0, 9.3], topZ: 4.6, heightCm: 8.0 })];
  let History = [];
  for (const Item of Whole) History = StablePosition(History, Item, Clean).History;
  const Partial = Reading('paper cup', -19.03, 28.02, { sizeCm: [2.8, 3.4], topZ: 3.21, heightCm: 6.47, yawDeg: 58.3, orientedSizeCm: [3.4, 2.8] });
  for (const Options of [Clean, { Clean: false, Held: false }]) {
    const Result = StablePosition(History, Partial, Options);
    Assert.ok(Result.Partial, 'flagged partial');
    Assert.deepEqual(Result.Object.sizeCm, [6.15, 9.5]);
    Assert.equal(Result.Object.orientedSizeCm, null);
    Assert.equal(Result.Object.topZ, 4.52);
    Assert.equal(Result.Object.x, -17.32);
    Assert.equal(Result.Object.y, 25.56);
    Assert.equal(Result.History, History, 'the partial reading does not join the history');
  }
});

Test('a whole reading of about the same size is not partial, and with no history nothing is', () => {
  const First = StablePosition([], Reading('paper cup', -18.34, 25.02, { sizeCm: [2.8, 3.4] }), Clean);
  Assert.equal(First.Partial, undefined);
  const Next = StablePosition(First.History, Reading('paper cup', -18.0, 25.3, { sizeCm: [2.6, 3.2] }), Clean);
  Assert.equal(Next.Partial, undefined);
  const Whole = StablePosition([Reading('paper cup', -18, 25, { sizeCm: [6.3, 9.7] })], Reading('paper cup', -18, 25.5, { sizeCm: [5.4, 8.6] }), Clean);
  Assert.equal(Whole.Partial, undefined);
});
