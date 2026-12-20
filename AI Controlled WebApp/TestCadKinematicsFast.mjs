import { build as Build } from 'esbuild';
import { createRequire as CreateRequire } from 'node:module';
import { test as Test } from 'node:test';
import Assert from 'node:assert/strict';
import Path from 'node:path';
import { fileURLToPath as FilePath } from 'node:url';

// The IK's own forward pass (src/lib/CadKinematics.ts CadToolPose, 2026-12-04 grasp-plan speedup): the same three.js products
// in the same order as CadForwardUrdf and PitchUrdf, on matrices allocated once, so every number is bit for bit the same.
const Root = Path.dirname(FilePath(import.meta.url));
const Bundle = await Build({ entryPoints: [Path.join(Root, 'src/lib/CadKinematics.ts')], bundle: true, platform: 'node', format: 'cjs', write: false, logLevel: 'error' });
const Module = { exports: {} };
new Function('module', 'exports', 'require', Bundle.outputFiles[0].text)(Module, Module.exports, CreateRequire(import.meta.url));
const { CadForwardUrdf, CadToolPose, CadModel } = Module.exports;

// A seeded generator, so a failure repeats.
let Seed = 20261204;
const Random = () => (Seed = (Seed * 1664525 + 1013904223) >>> 0) / 2 ** 32;

Test('CadToolPose equals CadForwardUrdf and its pitch exactly, over random poses and the joints\' ends', () => {
  const Names = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex'];
  const Poses = Array.from({ length: 5000 }, () => Names.map(() => (Random() * 2 - 1) * Math.PI * 1.2));
  Poses.push([0, 0, 0, 0], [Math.PI, -Math.PI, Math.PI, -Math.PI], [1e-9, -1e-9, 3, -3]);
  for (const Values of Poses) {
    const Fixed = { wrist_roll: (Random() * 2 - 1) * Math.PI, gripper: Random() };
    const Radians = { ...Fixed, ...Object.fromEntries(Names.map((Name, Index) => [Name, Values[Index]])) };
    const State = CadForwardUrdf(Radians);
    const E = State.Links[CadModel.ToolLink].elements, Pan = Radians.shoulder_pan;
    const Pitch = Math.atan2(E[10], E[8] * Math.sin(Pan) + E[9] * Math.cos(Pan));
    const Fast = CadToolPose(Values, Fixed);
    Assert.ok(Object.is(Fast.x, State.Tool.x) && Object.is(Fast.y, State.Tool.y) && Object.is(Fast.z, State.Tool.z) && Object.is(Fast.Pitch, Pitch),
      `${JSON.stringify(Values)}: ${JSON.stringify(Fast)} vs ${JSON.stringify({ ...State.Tool, Pitch })}`);
  }
});

Test('CadToolPose refuses a joint angle that is not finite, as CadForwardUrdf does', () => {
  Assert.throws(() => CadToolPose([0, Number.NaN, 0, 0], { wrist_roll: 0, gripper: 0 }), /finite/);
});
