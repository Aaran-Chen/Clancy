import { build as Build } from 'esbuild';
import { createRequire as CreateRequire } from 'node:module';
import { test as Test } from 'node:test';
import Assert from 'node:assert/strict';
import Path from 'node:path';
import { fileURLToPath as FilePath } from 'node:url';

// STEP TIMING (src/lib/StepTiming.ts) and the check-in auto-approve pause (src/lib/AiTaskLoop.ts AutoApproveDelayMs):
// the 2026-12-04 speed pass. No bridge, no model, no hardware.
const Root = Path.dirname(FilePath(import.meta.url));
const Load = async File => {
  const Bundle = await Build({ entryPoints: [Path.join(Root, File)], bundle: true, platform: 'node', format: 'cjs', write: false, logLevel: 'error' });
  const Module = { exports: {} };
  new Function('module', 'exports', 'require', Bundle.outputFiles[0].text)(Module, Module.exports, CreateRequire(import.meta.url));
  return Module.exports;
};
const { StepTimer } = await Load('src/lib/StepTiming.ts');
const { AutoApproveDelayMs, AutoApproveCheckInMs, AutoApproveTypedMs } = await Load('src/lib/AiTaskLoop.ts');

Test('a check-in step is timed from the check-in to its approve, with the marks between', () => {
  const Timer = new StepTimer();
  Assert.equal(Timer.NoteEvent('vision', 5), null); // no step running: ignored
  Timer.NoteEvent('task_check_in', 1000);
  Timer.NoteEvent('prompt_route', 1030);
  Timer.Mark('arm_still', 1350);
  Timer.Mark('frame', 1420);
  Timer.Mark('locate_done', 5200);
  Timer.NoteEvent('vision', 5210);
  Timer.Mark('model_start', 5300);
  Timer.Mark('model_done', 7100);
  Timer.NoteEvent('reply', 7110);
  Timer.NoteEvent('reply', 8000); // a revision's reply
  Timer.NoteEvent('result', 8010);
  Timer.NoteEvent('auto_approve', 8210);
  const Record = Timer.NoteEvent('approve', 8215);
  Assert.equal(Record.auto, true);
  Assert.equal(Record.total_ms, 7215);
  Assert.deepEqual(Record.marks.map(([Name]) => Name), ['prompt_route', 'arm_still', 'frame', 'locate_done', 'vision', 'model_start', 'model_done',
    'reply', 'reply#2', 'result', 'auto_approve', 'approve']);
  Assert.equal(Record.phases_ms['frame->locate_done'], 3780);
  Assert.equal(Record.phases_ms['model_start->model_done'], 1800);
  Assert.equal(Record.phases_ms['auto_approve->approve'], 5);
  Assert.equal(Object.values(Record.phases_ms).reduce((A, B) => A + B, 0), Record.total_ms);
  // Ended: the next approve without a start records nothing.
  Assert.equal(Timer.NoteEvent('approve', 9000), null);
});

Test('a typed prompt starts a step too; a task end drops it unrecorded', () => {
  const Timer = new StepTimer();
  Timer.NoteEvent('prompt', 0);
  Assert.equal(Timer.NoteEvent('approve', 100).auto, false);
  Timer.NoteEvent('task_check_in', 200);
  Timer.NoteEvent('task_end', 300);
  Assert.equal(Timer.NoteEvent('approve', 400), null);
});

Test('auto-approve waits 200 ms after a check-in and the full 800 ms after a typed prompt', () => {
  Assert.equal(AutoApproveCheckInMs, 200);
  Assert.equal(AutoApproveTypedMs, 800);
  Assert.equal(AutoApproveDelayMs(true), 200);
  Assert.equal(AutoApproveDelayMs(false), 800);
});
