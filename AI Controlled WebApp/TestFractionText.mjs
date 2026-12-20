import { build as Build } from 'esbuild';
import { createRequire as CreateRequire } from 'node:module';
import { test as Test } from 'node:test';
import Assert from 'node:assert/strict';
import Path from 'node:path';
import { fileURLToPath as FilePath } from 'node:url';

// The gripper fraction a NEXT STEP writes (src/lib/AiMeasurements.ts FractionText): Q21 2026-12-04 08:56, the rim plan's
// 0.35 was written 0.3 and the same open step looped until the no-motion stop. No bridge, no model, no hardware.
const Root = Path.dirname(FilePath(import.meta.url));
const Load = async File => {
  const Bundle = await Build({ entryPoints: [Path.join(Root, File)], bundle: true, platform: 'node', format: 'cjs', write: false, logLevel: 'error' });
  const Module = { exports: {} };
  new Function('module', 'exports', 'require', Bundle.outputFiles[0].text)(Module, Module.exports, CreateRequire(import.meta.url));
  return Module.exports;
};
const { FractionText, CloseAndLiftJson } = await Load('src/lib/AiMeasurements.ts');

Test('a hundredth fraction keeps its hundredth (0.35 is not 0.3)', () => {
  Assert.equal(FractionText(0.35), '0.35');
  Assert.equal(FractionText(0.349999), '0.35');
  Assert.equal(FractionText(0.65), '0.65');
});
Test('tenths and the close print as before', () => {
  Assert.equal(FractionText(0.6), '0.6');
  Assert.equal(FractionText(0.3), '0.3');
  Assert.equal(FractionText(0), '0.0');
  Assert.equal(FractionText(1), '1.0');
});
Test('the close-and-lift chain still writes gripper_before 0', () => {
  Assert.equal(JSON.parse(CloseAndLiftJson(4.4)).gripper_before, 0);
});
