import { build as Build } from 'esbuild';
import { readFileSync as ReadFile } from 'node:fs';
import { createRequire as CreateRequire } from 'node:module';
import { test as Test } from 'node:test';
import Assert from 'node:assert/strict';
import Path from 'node:path';
import { fileURLToPath as FilePath } from 'node:url';

// A chain leg the bridge refused as busy (src/lib/AiTaskLoop.ts ChainBusyRetryDelay): Q22 2026-12-04 09:05:15, the lift
// after a close was refused while the gripper's hold re-armed. No bridge, no model, no hardware.
const Root = Path.dirname(FilePath(import.meta.url));
const Bundle = await Build({ entryPoints: [Path.join(Root, 'src/lib/AiTaskLoop.ts')], bundle: true, platform: 'node', format: 'cjs', write: false, logLevel: 'error' });
const Module = { exports: {} };
new Function('module', 'exports', 'require', Bundle.outputFiles[0].text)(Module, Module.exports, CreateRequire(import.meta.url));
const { ChainBusyRetryDelay, ChainBusyRetries, ChainBusyRetryMs } = Module.exports;
const Busy = 'Wait for this motion to finish, or press Stop before another move';

Test('a later leg refused as busy goes again, up to ChainBusyRetries times', () => {
  for (let Tries = 0; Tries < ChainBusyRetries; Tries++) Assert.equal(ChainBusyRetryDelay(Busy, 2, Tries), ChainBusyRetryMs);
  Assert.equal(ChainBusyRetryDelay(Busy, 3, 0), ChainBusyRetryMs, 'a third leg too');
  Assert.equal(ChainBusyRetryDelay(Busy, 2, ChainBusyRetries), null);
});
Test('the first leg, and every other refusal, is refused as before', () => {
  Assert.equal(ChainBusyRetryDelay(Busy, 1, 0), null);
  Assert.equal(ChainBusyRetryDelay('moving jaw so101 v1 link could contact the robot body or camera head', 2, 0), null);
  Assert.equal(ChainBusyRetryDelay('Target is outside the joint limits', 2, 0), null);
});
Test('App.tsx sends a busy-refused leg again from the wait it was sent from, only while that wait still stands', () => {
  const App = ReadFile(Path.join(Root, 'src/App.tsx'), 'utf8');
  Assert.match(App, /ChainBusyRetryDelay\(Text, Chain\.Part, Retry\.Tries\)/);
  Assert.match(App, /if \(AiSettleWaitRef\.current !== SentWait \|\| aiTaskRef\.current !== Task\) return;\s*SetSettleWait\(Retry\.Wait\);\s*continueChain\(Retry\.Wait\);/);
});
