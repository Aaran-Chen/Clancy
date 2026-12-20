import { build as Build } from 'esbuild';
import { readFileSync as ReadFile } from 'node:fs';
import { createRequire as CreateRequire } from 'node:module';
import { test as Test } from 'node:test';
import Assert from 'node:assert/strict';
import Path from 'node:path';
import { fileURLToPath as FilePath } from 'node:url';

// Wrist and gripper fields nested in the target (src/lib/NestedMotionFields.ts): Q24 2026-12-04 09:17:31, the drop pose's
// -4.13 wrist pitch inside target_cm was lost and the pitch snapped to -42.6. No bridge, no model, no hardware.
const Root = Path.dirname(FilePath(import.meta.url));
const Bundle = await Build({ entryPoints: [Path.join(Root, 'src/lib/NestedMotionFields.ts')], bundle: true, platform: 'node', format: 'cjs', write: false, logLevel: 'error' });
const Module = { exports: {} };
new Function('module', 'exports', 'require', Bundle.outputFiles[0].text)(Module, Module.exports, CreateRequire(import.meta.url));
const { LiftNestedMotionFields } = Module.exports;

Test('the Q24 drop pose: the wrist pitch inside target_cm becomes the proposal\'s', () => {
  const Logged = { target_cm: { x: 2.07, y: 9.4, z: 19.53, wrist_pitch_degrees: -4.13 }, gripper_after: 0.65 };
  const { Source, Lifted } = LiftNestedMotionFields(Logged);
  Assert.equal(Source.wrist_pitch_degrees, -4.13);
  Assert.equal(Source.gripper_after, 0.65);
  Assert.deepEqual(Lifted, ['wrist_pitch_degrees']);
  Assert.equal(Logged.wrist_pitch_degrees, undefined, 'the model\'s object is not changed');
});
Test('the proposal\'s own field wins, and other target names and fields are read too', () => {
  Assert.equal(LiftNestedMotionFields({ target_cm: { x: 1, y: 2, z: 3, wrist_pitch_degrees: -10 }, wrist_pitch_degrees: -60 }).Source.wrist_pitch_degrees, -60);
  const Other = LiftNestedMotionFields({ target: { x: 1, y: 2, z: 3, wrist_pitch: -20, gripper_before: 0.8 } }).Source;
  Assert.equal(Other.wrist_pitch, -20);
  Assert.equal(Other.gripper_before, 0.8);
});
Test('nothing nested: the same object back', () => {
  const Plain = { target_cm: { x: 1, y: 2, z: 3 }, wrist_pitch_degrees: -60 };
  Assert.equal(LiftNestedMotionFields(Plain).Source, Plain);
  const Delta = { move_delta_cm: { left: 0, farther: 0, up: 4 } };
  Assert.equal(LiftNestedMotionFields(Delta).Source, Delta);
});
Test('App.tsx parses the proposal after lifting the nested fields', () => {
  const App = ReadFile(Path.join(Root, 'src/App.tsx'), 'utf8');
  Assert.match(App, /const motionSource = LiftNestedMotionFields\(firstRecord\(/);
});
