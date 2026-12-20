import { build as Build } from 'esbuild';
import { createRequire as CreateRequire } from 'node:module';
import { test as Test } from 'node:test';
import Assert from 'node:assert/strict';
import Fs from 'node:fs';
import Path from 'node:path';
import { fileURLToPath as FilePath } from 'node:url';

// TRASH SORT FIRST BIND (src/App.tsx, the task object's resolution): a task named by its trash ("pick up each piece of
// trash") binds the first trash item of the locked list before the first prompt, so that prompt has its GRASP PLAN.
// Q5 (2026-12-03 23:48:47, back end/captures/2026-12-03/recording/ai.jsonl): nothing was bound, the bridge's task query
// matched the foam "blue plastic piece" (kept), and the model's first move put the fixed finger 2.1 cm into the paper ball.
const Root = Path.dirname(FilePath(import.meta.url));
const Load = async (File) => {
  const Bundle = await Build({ entryPoints: [Path.join(Root, File)], bundle: true, platform: 'node', format: 'cjs', write: false, logLevel: 'error' });
  const Module = { exports: {} };
  new Function('module', 'exports', 'require', Bundle.outputFiles[0].text)(Module, Module.exports, CreateRequire(import.meta.url));
  return Module.exports;
};
const { ParseTaskObject, ResolveTaskObject } = await Load('src/lib/TaskObject.ts');
const { TrashLockAllows, TrashLockCm } = await Load('src/lib/TrashSort.ts');
const { KeepOutAllows, RedLine } = await Load('src/lib/KeepOut.ts');

const Task = 'Look at everything on the desk and say which items are trash and which are not. Then pick up each piece of trash, one at a time, and drop it into your own basket. Leave everything that is not trash on the desk. Say done when no trash is left.';
const Objects = [{"label": "laptop", "x": 21.07, "y": 86.96, "z": 3.32, "topZ": 13.57, "heightCm": 10.25, "sizeCm": [24, 31.6], "yawDeg": -70.7, "supportBranch": "desk", "taskMatch": false}, {"label": "paper", "x": -23.76, "y": 69.78, "z": 10.97, "topZ": 15.47, "heightCm": 4.49, "sizeCm": [4.3, 4.1], "yawDeg": 43.8, "supportBranch": "object", "taskMatch": false}, {"label": "blue plastic piece", "x": 15.51, "y": 56.71, "z": 0.32, "topZ": 2.28, "heightCm": 1.96, "sizeCm": [6.6, 7.4], "supportBranch": "desk", "taskMatch": true}, {"label": "red paper strip", "x": 5.96, "y": 40.23, "z": -2.22, "topZ": 3.6, "heightCm": 5.81, "sizeCm": [4.3, 1.5], "yawDeg": -24.4, "supportBranch": "desk", "taskMatch": false}, {"label": "paper bill", "x": 11.67, "y": 35.2, "z": -3.06, "topZ": 0.11, "heightCm": 3.17, "sizeCm": [5, 4.3], "yawDeg": 36.1, "supportBranch": "desk", "taskMatch": false}, {"label": "white glasses case", "x": 6.13, "y": 40.19, "z": -2.56, "topZ": 2.89, "heightCm": 5.44, "sizeCm": [5.5, 3.8], "yawDeg": -19.6, "supportBranch": "desk", "taskMatch": false}, {"label": "tissue", "x": -3.68, "y": 30.65, "z": -3.67, "topZ": 7.37, "heightCm": 11.04, "sizeCm": [6.3, 3.4], "yawDeg": 8.1, "supportBranch": "desk", "taskMatch": false}, {"label": "dark box", "x": -3.49, "y": 28.62, "z": -3.77, "topZ": 5.27, "heightCm": 9.03, "sizeCm": [6.9, 4.1], "yawDeg": 14.7, "supportBranch": "desk", "taskMatch": false}, {"label": "green cup", "x": -16.83, "y": 29.48, "z": -4.17, "topZ": 0.52, "heightCm": 4.69, "sizeCm": [7.9, 7.4], "yawDeg": 42.3, "supportBranch": "object", "taskMatch": false}, {"label": "orange cloth", "x": -1.17, "y": 15.24, "z": -8.44, "topZ": -4.96, "heightCm": 3.48, "sizeCm": [12.8, 11.9], "yawDeg": -44.2, "supportBranch": "bin", "taskMatch": false}];
// Q5's locked list (trash_classification 23:48:54): only the crumpled tissue is trash.
const Item = (Label, O, Trash) => ({ Id: Label, Label, Measured: O.label, X: O.x, Y: O.y, Z: O.z, TopZ: O.topZ, Trash, Reason: Trash ? 'crumpled' : 'kept' });
const By = Label => Objects.find(O => O.label === Label);
const List = { Task, At: 0, Seconds: 6.6, Retried: false, Items: [
  Item('laptop', By('laptop'), false), Item('paper sheet', By('paper'), false), Item('foam puzzle piece', By('blue plastic piece'), false),
  Item('red paper strip', By('red paper strip'), false), Item('banknote', By('paper bill'), false), Item('glasses case', By('white glasses case'), false),
  Item('crumpled tissue', By('tissue'), true), Item('box', By('dark box'), false), Item('cup', By('green cup'), false), Item('orange cloth', By('orange cloth'), false)] };

// As the app filters and seeds (App.tsx: Resolve's filter, then the TRASH SORT first bind).
const Filtered = Objects.filter(O => TrashLockAllows(List, O) && KeepOutAllows(RedLine, O));
const Resolve = LastSeen => ResolveTaskObject(Query, Filtered, { LastSeen, Track: true, Tip: null });
const Query = ParseTaskObject(Task);

Test('the task query alone binds nothing it may touch (the foam "piece" is kept and past the line)', () => {
  Assert.ok(Query);
  Assert.equal(Filtered.some(O => O.label === 'blue plastic piece'), false);
  Assert.equal(Filtered.some(O => O.label === 'dark box'), false);
  Assert.equal(Resolve(null).Binding, null);
});

Test('the first trash item, still measured, binds the paper ball', () => {
  const First = List.Items.filter(I => I.Trash).map(I => Objects.find(O => Math.hypot(O.x - I.X, O.y - I.Y) <= TrashLockCm && KeepOutAllows(RedLine, O))).find(Boolean);
  Assert.equal(First.label, 'tissue');
  const Seeded = Resolve(First);
  Assert.equal(Seeded.Binding?.Object.label, 'tissue');
  Assert.ok(Math.hypot(Seeded.Binding.Object.x + 3.68, Seeded.Binding.Object.y - 30.65) < 0.01);
});

Test('the app classifies before the task object is resolved and seeds the bind from the list', () => {
  const App = Fs.readFileSync(Path.join(Root, 'src/App.tsx'), 'utf8');
  const Classify = App.indexOf('const List = await ClassifyTrashWith('), Resolution = App.indexOf('let Resolution = Measured && TaskObject.Query');
  Assert.ok(Classify > 0 && Resolution > 0 && Classify < Resolution);
  Assert.match(App, /recordSessionEvent\("trash_first_bind"/);
});

// Q7 (23:54:12): the same prompt sent again kept Q6's empty list and said done at once. Q6 (23:53:54): done on an empty
// list, the ball and the tilted cube measured as one "tissue box".
Test('every task start classifies a fresh frame; a done on an empty list is re-checked once', () => {
  const App = Fs.readFileSync(Path.join(Root, 'src/App.tsx'), 'utf8');
  const Start = App.slice(App.indexOf('// A fresh user prompt starts (or replaces) the autonomous task'), App.indexOf('if (!Answered) LastTypedTaskRef.current = prompt;'));
  const Reset = Start.indexOf('TrashListRef.current = null;');
  Assert.ok(Reset > 0, 'the list resets at a task start');
  Assert.ok(Start.lastIndexOf('if (!Answered) {', Reset) > Start.lastIndexOf('prompt !== LastTypedTaskRef.current', Reset), 'not only for a new prompt text');
  Assert.match(Start, /TrashRecheckedRef\.current = TrashRecheckPendingRef\.current;/);
  const Done = App.slice(App.indexOf('const TrashRecheck = '), App.indexOf('const TrashRecheck = ') + 1600);
  Assert.match(Done, /!TrashRecheckedRef\.current && IsTrashSortTask\(taskState\.task\)/);
  Assert.match(Done, /!TrashListRef\.current!\.Items\.some\(Item => Item\.Trash\)/);
  Assert.match(Done, /TrashRecheckPendingRef\.current = true;[\s\S]*RunAiRequestLatestRef\.current\(taskState\.task\)/);
  Assert.ok(Done.indexOf('else if (TrashRecheck)') < Done.indexOf('else if (aiResponse.taskStatus === "done")'), 'checked before the done is taken');
});
