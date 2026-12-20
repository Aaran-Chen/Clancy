import { build as Build } from 'esbuild';
import { createRequire as CreateRequire } from 'node:module';
import { test as Test } from 'node:test';
import Assert from 'node:assert/strict';
import Fs from 'node:fs';
import Path from 'node:path';
import { fileURLToPath as FilePath } from 'node:url';

// KEEP-OUT LINE (src/lib/KeepOut.ts): Aaran's red tape line on the desk (2026-12-03). Q4 (23:40:44,
// back end/captures/2026-12-03/recording/ai.jsonl): after a re-home the grasp plan put the tool point at
// (-11.0, 44.5, 2.4), on the tape, 15 cm from the paper ball. Positions below were read from the depth camera
// at 23:44. No bridge, no model, no hardware.
const Root = Path.dirname(FilePath(import.meta.url));
const Bundle = await Build({ entryPoints: [Path.join(Root, 'src/lib/KeepOut.ts')], bundle: true, platform: 'node', format: 'cjs', write: false, logLevel: 'error' });
const Module = { exports: {} };
new Function('module', 'exports', 'require', Bundle.outputFiles[0].text)(Module, Module.exports, CreateRequire(import.meta.url));
const { RedLine, BeyondCm, KeepOutAllows, KeepOutViolation, KeepOutPromptLine } = Module.exports;

// Depth readings along the tape (u from 465 to 695 px).
const Tape = [[11.69, 50.57], [9.61, 49.69], [7.66, 49.42], [5.64, 48.8], [3.64, 48.18], [1.65, 47.4], [0.7, 46.9],
  [-1.27, 46.27], [-3.25, 45.96], [-5.22, 45.57], [-7.14, 44.92], [-9.1, 44.49], [-10.96, 43.67]];

Test('the line runs along every measured point of the tape', () => {
  for (const [x, y] of Tape) Assert.ok(Math.abs(BeyondCm(RedLine, { x, y })) < 1.2, `${x}, ${y}: ${BeyondCm(RedLine, { x, y })}`);
});

Test('the robot is on the near side', () => {
  Assert.ok(BeyondCm(RedLine, RedLine.Robot) < -30);
  Assert.ok(BeyondCm(RedLine, { x: 13.3, y: 0 }) < -30);
});

Test('objects past the line are never the arm\'s; objects on its side are', () => {
  const Beyond = { 'foam puzzle piece': [16.37, 60.3], 'paper sheets': [-10.01, 65.09], laptop: [10.85, 83.97], 'monitor stand': [8.36, 76.57] };
  const Near = { 'paper ball': [-3.73, 30.84], 'tissue cube': [-3.04, 28.25], 'earbud case': [6.34, 38.86], money: [11.05, 33.79], 'Barebells bar': [28.15, 27.51] };
  for (const [Name, [x, y]] of Object.entries(Beyond)) Assert.equal(KeepOutAllows(RedLine, { x, y }), false, Name);
  for (const [Name, [x, y]] of Object.entries(Near)) Assert.equal(KeepOutAllows(RedLine, { x, y }), true, Name);
  Assert.equal(KeepOutAllows(null, { x: -10, y: 65 }), true);
});

Test('Q4\'s re-home grasp on the tape is refused; its first hover and the ball are not', () => {
  Assert.match(KeepOutViolation(RedLine, { x: -11.0, y: 44.5 }), /past the red line/);
  Assert.match(KeepOutViolation(RedLine, { x: -11.14, y: 44.2 }), /past the red line/);
  Assert.equal(KeepOutViolation(RedLine, { x: -10.4, y: 35.9 }), null);
  Assert.equal(KeepOutViolation(RedLine, { x: -3.73, y: 30.84 }), null);
});

Test('the margin keeps the tool point short of the line; an estimate checks the line itself', () => {
  const Near = { x: -3.25, y: 45.96 - 2 };
  Assert.match(KeepOutViolation(RedLine, Near), /from the red line/);
  Assert.equal(KeepOutViolation(RedLine, Near, 0), null);
  Assert.equal(KeepOutViolation(RedLine, null), null);
  Assert.equal(KeepOutViolation(RedLine, { x: NaN, y: 1 }), null);
});

Test('the prompt names the line; the app checks binds, the trash list, replies and every approved move', () => {
  Assert.match(KeepOutPromptLine(RedLine), /never move the gripper past the red line/);
  const App = Fs.readFileSync(Path.join(Root, 'src/App.tsx'), 'utf8');
  // The two binds' filters, and the trash sort's first bind (TestTrashFirstBind.mjs).
  // Base Clancy has no red line (lib/BaseLikeQuick.ts KeepOutLineFor, as Clancy Quick); every other framework keeps it.
  Assert.equal((App.match(/KeepOutAllows\(KeepOutLineFor\(GetAiFramework\(\)\), Object_\)/g) ?? []).length, 3);
  Assert.match(App, /KeepOutAllows\(KeepOutLineFor\(GetAiFramework\(\)\), \{ x: Item\.X, y: Item\.Y \}\) \? Item : \{ \.\.\.Item, Trash: false/);
  Assert.match(App, /recordSessionEvent\("keep_out_stop"/);
  const Approve = App.slice(App.indexOf('const approveAiMotion = async'), App.indexOf('const approveAiMotion = async') + 4000);
  Assert.match(Approve, /KeepOutViolation\(KeepOutLineFor\(GetAiFramework\(\)\), mirrorDisplayPoint/);
});
