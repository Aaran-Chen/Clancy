import { build as Build } from 'esbuild';
import { createRequire as CreateRequire } from 'node:module';
import { test as Test } from 'node:test';
import Assert from 'node:assert/strict';
import Path from 'node:path';
import { fileURLToPath as FilePath } from 'node:url';

// BASE CLANCY LIKE CLANCY QUICK (src/lib/BaseLikeQuick.ts, Aaran 2026-12-16): Base finds objects with Quick's look and
// /point_to_object, runs moves without approval, and has no red line or contact refusals. Mock bridge, fake Qwen.
const Root = Path.dirname(FilePath(import.meta.url));
async function Load(Entry) {
  const Bundle = await Build({ entryPoints: [Path.join(Root, Entry)], bundle: true, platform: 'node', format: 'cjs', write: false, logLevel: 'error' });
  const Module = { exports: {} };
  new Function('module', 'exports', 'require', Bundle.outputFiles[0].text)(Module, Module.exports, CreateRequire(import.meta.url));
  return Module.exports;
}
const B = await Load('src/lib/BaseLikeQuick.ts');
const { CreateMockQuickBridge } = await Load('src/lib/ClancyQuickBridge.ts');
const { RedLine } = await Load('src/lib/KeepOut.ts');

const Frame = { Image: 'data:image/jpeg;base64,AA', Width: 640, Height: 480, Mirrored: true, Seq: 77, Wrist: null };
const Step = (Targets) => JSON.stringify({ reasoning: 'r', previous_gone: null, done: false, step: 'pick up the ball and put it on the cube', targets: Targets });
const Asker = (Replies) => { const Seen = []; let At = 0; return { Seen, Ask: async (Messages) => { Seen.push(Messages); return Replies[Math.min(At++, Replies.length - 1)]; } }; };
const Ok = (X, Y, Extra = {}) => ({ ok: true, reason: 'raised', center_cm: { x: X, y: Y, z: 1 }, top_z_cm: 3, size_cm: { width: 4, length: 6, height: 4 }, yaw_deg: 90,
  support_z_cm: -1, reach: { distance_cm: 30, grasp: { z: 1, steepest_pitch: -90 }, lift: { z: 13, steepest_pitch: -90 } }, ...Extra });

Test('the flags apply to Base only', () => {
  Assert.equal(B.BaseFindsLikeQuick('base'), true);
  Assert.equal(B.BaseAutoRuns('base'), true);
  Assert.equal(B.BaseContactAdvisory('base'), true);
  Assert.equal(B.KeepOutLineFor('base'), null);
  for (const Other of ['spatial', 'skills', 'pi05', 'quick']) {
    Assert.equal(B.BaseFindsLikeQuick(Other), false);
    Assert.equal(B.BaseAutoRuns(Other), false);
    Assert.equal(B.BaseContactAdvisory(Other), false);
    Assert.deepEqual(B.KeepOutLineFor(Other), RedLine);
  }
  Assert.equal(B.BaseAutoRunDelayMs, 0);
});

Test('Quick look + /point_to_object become a /locate result, the item first as the task match', async () => {
  const Bridge = CreateMockQuickBridge({ Points: [Ok(-8, 24), Ok(5, 28)] });
  const { Ask, Seen } = Asker([Step([{ label: 'paper ball', point: [400, 500] }, { label: 'cube', point: [600, 520] }])]);
  const R = await B.QuickFindLocate({ Task: 'put the ball on the cube', Frame, Ask, Bridge, Signal: new AbortController().signal });
  Assert.equal(R.Located.error, null);
  Assert.equal(R.Located.cameraCheck.Ok, true);
  Assert.deepEqual(R.Located.objects.map(O => [O.label, O.taskMatch, O.x, O.y]), [['paper ball', true, -8, 24], ['cube', false, 5, 28]]);
  const Ball = R.Located.objects[0];
  Assert.equal(Ball.topZ, 3); Assert.equal(Ball.heightCm, 4); Assert.equal(Ball.depthMeasured, true); Assert.equal(Ball.supportZMeasured, -1);
  Assert.deepEqual(Ball.orientedSizeCm, [6, 4]); Assert.equal(Ball.yawDeg, 90);
  Assert.ok(Math.abs(Ball.sizeCm[0] - 4) < 1e-9 && Math.abs(Ball.sizeCm[1] - 6) < 1e-9, `axis-aligned box ${Ball.sizeCm}`);
  // Quick's pointing conventions: the 0-1000 grid to pixels, the frame's seq and mirroring sent on.
  Assert.deepEqual(Bridge.Calls.map(C => [C.Request.u, C.Request.v, C.Request.seq, C.Request.mirrored]), [[256, 240, 77, true], [384, 249.6, 77, true]]);
  // Quick's own look prompt.
  Assert.match(Seen[0][0].content, /You are Clancy, a robot arm/);
});

Test('an out-of-reach point is pointed again with the reason, then the cap ends it with an error', async () => {
  const Far = Ok(40, 60, { reach: { distance_cm: 55, grasp: { z: 1, steepest_pitch: null }, lift: { z: 13, steepest_pitch: null } } });
  const Bridge = CreateMockQuickBridge({ Points: [Far] });
  const { Ask, Seen } = Asker([Step([{ label: 'ball', point: [900, 100] }])]);
  const R = await B.QuickFindLocate({ Task: 'pick up the ball', Frame, Ask, Bridge, Signal: new AbortController().signal });
  Assert.equal(Seen.length, 3);
  Assert.match(JSON.stringify(Seen[1][1].content), /could not be used: the ball: it is 55 cm/);
  Assert.equal(R.Located.objects.length, 0);
  Assert.equal(R.Located.errorCode, 'point_failed');
  Assert.match(R.Located.error, /no usable target/);
});

Test('a failed measure, then a good one on the re-point', async () => {
  const Bridge = CreateMockQuickBridge({ Points: [{ ok: false, reason: 'no depth there' }, Ok(-3, 25)] });
  const { Ask } = Asker([Step([{ label: 'cup', point: [500, 500] }])]);
  const R = await B.QuickFindLocate({ Task: 'pick up the cup', Frame, Ask, Bridge, Signal: new AbortController().signal });
  Assert.equal(R.Tries, 2);
  Assert.deepEqual(R.Located.objects.map(O => O.label), ['cup']);
});

Test('done: no objects and no error', async () => {
  const { Ask } = Asker([JSON.stringify({ reasoning: 'nothing', previous_gone: null, done: true, summary: 'all done' })]);
  const R = await B.QuickFindLocate({ Task: 'tidy up', Frame, Ask, Bridge: CreateMockQuickBridge(), Signal: new AbortController().signal });
  Assert.equal(R.Located.error, null);
  Assert.equal(R.Located.objects.length, 0);
});

Test('each re-point looks at and measures a fresh frame; a held item is named in the look and is no task match', async () => {
  // Test Record 3 (2026-12-16): every re-point measured the first capture's seq, gone from the bridge by then.
  const Bridge = CreateMockQuickBridge({ Points: [{ ok: false, reason: 'no depth frame for capture 77' }, Ok(5, 28)] });
  const { Ask, Seen } = Asker([Step([{ label: 'rubik\'s cube', point: [600, 520] }])]);
  let Next = 100;
  const Recapture = async () => ({ ...Frame, Image: `data:image/jpeg;base64,F${Next}`, Seq: Next++ });
  const R = await B.QuickFindLocate({ Task: 'drop the paper ball on the cube', Frame, Ask, Bridge, Signal: new AbortController().signal, Recapture, Holding: 'paper ball' });
  Assert.equal(R.Tries, 2);
  Assert.deepEqual(R.Seqs, [77, 100]);
  Assert.deepEqual(Bridge.Calls.map(C => C.Request.seq), [77, 100]);
  Assert.match(JSON.stringify(Seen[1][1].content), /F100/);
  Assert.match(JSON.stringify(Seen[0][1].content), /HOLDING the paper ball/);
  Assert.deepEqual(R.Located.objects.map(O => [O.label, O.taskMatch]), [["rubik's cube", false]]);
  // No Recapture (or a failed one): the first frame stays.
  const Same = await B.QuickFindLocate({ Task: 'pick up the cup', Frame, Ask: Asker([Step([{ label: 'cup', point: [500, 500] }])]).Ask,
    Bridge: CreateMockQuickBridge({ Points: [{ ok: false, reason: 'x' }, Ok(-3, 25)] }), Signal: new AbortController().signal, Recapture: async () => null });
  Assert.deepEqual(Same.Seqs, [77, 77]);
  Assert.equal(Same.Located.objects[0].taskMatch, true);
});
