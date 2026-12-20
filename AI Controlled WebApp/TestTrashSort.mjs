import { build as Build } from 'esbuild';
import { createRequire as CreateRequire } from 'node:module';
import { test as Test } from 'node:test';
import Assert from 'node:assert/strict';
import Path from 'node:path';
import { fileURLToPath as FilePath } from 'node:url';

// TRASH SORT (src/lib/TrashSort.ts): the trash list classified at a trash-sorting task's start and locked for it.
// Q1 (2026-12-03 23:17, back end/captures/2026-12-03/recording/ai.jsonl): "each piece" bound the tissue box under the
// crumpled tissue (0.87 cm apart) and the grasp closed on nothing 6 cm from the ball. Q3 (23:23): the task's reply
// called the banknote trash and went for the "paper bill". No bridge, no model, no hardware.
const Root = Path.dirname(FilePath(import.meta.url));
const Bundle = await Build({ entryPoints: [Path.join(Root, 'src/lib/TrashSort.ts')], bundle: true, platform: 'node', format: 'cjs', write: false, logLevel: 'error' });
const Module = { exports: {} };
new Function('module', 'exports', 'require', Bundle.outputFiles[0].text)(Module, Module.exports, CreateRequire(import.meta.url));
const { IsTrashSortTask, ParseTrashClassification, ClassifiedItemOf, TrashLockAllows, TrashLockViolation, TrashListLines, ExtractReasoning,
  ClassifyTrash, TrashObjectLines, TrashLocateLabel } = Module.exports;

const Obj = (label, x, y, z, extra = {}) => ({ label, x, y, z, topZ: z + 5, sizeCm: [5, 5], supportBranch: 'desk', ...extra });
// Q1's first frame (vision 23:17:14), as measured.
const Q1 = [Obj('water bottle', 16.75, 47.07, -1.14), Obj('tissue box', 4.95, 39.28, -2.52), Obj('crumpled tissue', 4.11, 39.04, -0.35),
  Obj('snack bar', -2.55, 46.31, -1.12), Obj('small box', -19.21, 43.03, -2.25), Obj('blue wrapper', -39.96, 59.04, -0.21)];
const Q1Reply = JSON.stringify({ objects: [
  { id: 0, label: 'water bottle', trash: false, reason: 'whole bottle' }, { id: 1, label: 'tissue box', trash: false, reason: 'box' },
  { id: 2, label: 'crumpled tissue ball', trash: true, reason: 'balled-up tissue' }, { id: 3, label: 'sealed snack bar', trash: false, reason: 'unopened' },
  { id: 4, label: 'small box', trash: false, reason: 'box' }, { id: 5, label: 'foam puzzle piece', trash: false, reason: 'toy' }] });
const List = Items => ({ Task: 'clear the trash', At: 0, Items, Seconds: 1, Retried: false });

Test('a trash-sorting task is told by its words', () => {
  for (const Task of ['Look at everything on the desk and say which items are trash and which are not.', 'grab all trash of the desk',
    'Clear the desk', 'clean up my desk', 'put the rubbish in the basket']) Assert.equal(IsTrashSortTask(Task), true, Task);
  for (const Task of ['Pick up the crumpled paper and drop it into your own basket.', 'wave', null, 'Pick up the crushed can'])
    Assert.equal(IsTrashSortTask(Task), false, String(Task));
});

Test('the classification reply is read against the objects asked about; ids it skipped are kept', () => {
  const Items = ParseTrashClassification('Here: ' + Q1Reply + ' done', Q1);
  Assert.equal(Items.length, 6);
  Assert.deepEqual(Items.filter(Item => Item.Trash).map(Item => Item.Measured), ['crumpled tissue']);
  const Partial = ParseTrashClassification(JSON.stringify({ objects: [{ id: 2, trash: true, reason: 'ball' }, { id: 99, trash: true }] }), Q1);
  Assert.deepEqual(Partial.filter(Item => Item.Trash).map(Item => Item.Id), [2]);
  Assert.equal(Partial[0].Reason, 'not classified: kept');
  Assert.equal(ParseTrashClassification('thinking ran out', Q1), null);
  Assert.equal(ParseTrashClassification('{"objects": []}', Q1), null);
});

Test('Q1: the tissue box under the crumpled tissue is not the trash item; the ball is', () => {
  const L = List(ParseTrashClassification(Q1Reply, Q1));
  Assert.equal(TrashLockAllows(L, Q1[1]), false, 'tissue box');
  Assert.equal(TrashLockAllows(L, Q1[2]), true, 'crumpled tissue');
  // Measured again a check-in later, 1 cm over, under a new label: still the ball by position.
  Assert.equal(TrashLockAllows(L, { label: 'paper ball', x: 4.6, y: 39.9, z: -0.3 }), true);
  Assert.equal(TrashLockAllows(L, Q1[3]), false, 'snack bar');
  Assert.equal(TrashLockAllows(L, { label: 'new thing', x: 30, y: 30 }), false, 'nothing classified there');
  Assert.equal(TrashLockAllows(null, Q1[1]), true, 'no list: no lock');
  Assert.equal(ClassifiedItemOf(L.Items, Q1[1]).Measured, 'tissue box');
});

Test('a reply pointing at a kept object pauses the task; at a trash item on a kept one it does not', () => {
  const L = List(ParseTrashClassification(Q1Reply, Q1));
  Assert.match(TrashLockViolation(L, { x: -2.0, y: 46.0, z: 3 }), /sealed snack bar/);
  Assert.equal(TrashLockViolation(L, { x: 4.97, y: 39.3, z: 0 }), null, 'the ball on the box');
  Assert.equal(TrashLockViolation(L, { x: 60, y: 60, z: 0 }), null, 'nothing near');
  Assert.equal(TrashLockViolation(null, { x: -2.0, y: 46.0, z: 3 }), null);
});

Test('the prompt lines list the trash, what stays, and a trash item no longer measured at its spot', () => {
  const L = List(ParseTrashClassification(Q1Reply, Q1));
  const Text = TrashListLines(L, Q1.filter(Object_ => Object_.label !== 'crumpled tissue' && Object_.label !== 'tissue box'));
  Assert.match(Text, /ONLY these[\s\S]*crumpled tissue ball .*it may already be in the basket/);
  Assert.match(Text, /NOT TRASH[\s\S]*sealed snack bar/);
  Assert.doesNotMatch(TrashListLines(L, Q1), /already in the basket/);
});

Test('object lines give the box in pixels', () => {
  Assert.match(TrashObjectLines([{ ...Q1[2], box: [0.5, 0.25, 0.75, 0.5] }]), /id 0: "crumpled tissue", box \(640,180,960,360\), at X=4\.1 Y=39\.0/);
  Assert.match(TrashObjectLines([Q1[2]]), /box unknown/);
});

Test('the reasoning field is read, also from a reply whose JSON does not parse', () => {
  Assert.equal(ExtractReasoning('{"reasoning":"I see the ball on the cube.","task_status":"continue"}'), 'I see the ball on the cube.');
  Assert.equal(ExtractReasoning('{"reasoning":"Ball \\"left\\" of tip", "x": }'), 'Ball \\"left\\" of tip');
  Assert.equal(ExtractReasoning('{"task_status":"done"}'), null);
});

Test('the classification thinks medium, and once more low when no JSON came back', async () => {
  const Bodies = [];
  const Fetch = async (_Url, Init) => {
    const Body = JSON.parse(Init.body); Bodies.push(Body);
    return { ok: true, json: async () => ({ message: { content: Body.think === 'medium' ? 'ran out of tokens' : Q1Reply } }) };
  };
  const Result = await ClassifyTrash(Q1, 'data:image/jpeg;base64,QUJD', 'qwen4', 'clear the trash', new AbortController().signal,
    { Url: '/ollama/api/chat', NumCtx: 32768, NumBatch: 1024, KeepAlive: '2h', Fetch });
  Assert.deepEqual(Bodies.map(Body => Body.think), ['medium', 'low']);
  Assert.equal(Bodies[0].options.num_ctx, 32768);
  Assert.equal(Bodies[0].messages[2].images[0], 'QUJD');
  Assert.equal(Result.Retried, true);
  Assert.deepEqual(Result.Items.filter(Item => Item.Trash).map(Item => Item.Measured), ['crumpled tissue']);
  const None = await ClassifyTrash(Q1, 'data:,', 'qwen4', 't', new AbortController().signal,
    { Url: 'u', NumCtx: 1, NumBatch: 1, KeepAlive: '1m', Fetch: async () => ({ ok: false }) });
  Assert.equal(None, null);
});

// SPEED (2026-12-04): "each piece" named nothing, so /locate's single call flagged no row and its strict task query ran on
// 85% of the day's captures (1.6 s each). The measuring is asked for the bound trash item by its name instead.
Test('the measuring looks for the bound trash item by its name, else the next one not yet carried away', () => {
  const Items = ParseTrashClassification(Q1Reply, Q1).map(Item => Item.Measured === 'blue wrapper' ? { ...Item, Trash: true, Label: 'torn wrapper' } : Item);
  Assert.equal(TrashLocateLabel(null, null), null);
  // Nothing bound yet: the first trash item (the one the first bind takes).
  Assert.equal(TrashLocateLabel(List(Items), null), 'crumpled tissue ball');
  // Bound to the wrapper (last measured within 3 cm of it): its name.
  Assert.equal(TrashLocateLabel(List(Items), { x: -39.5, y: 58.5, z: -0.2, label: 'blue wrapper' }), 'torn wrapper');
  // Bound to a kept object (the lock never lets that happen; and a stale binding): the next trash item, not the kept one's name.
  Assert.equal(TrashLocateLabel(List(Items), { x: 16.75, y: 47.07, z: -1.14, label: 'water bottle' }), 'crumpled tissue ball');
  // The tissue carried to the basket: the next one.
  const Picked = Items.map(Item => Item.Measured === 'crumpled tissue' ? { ...Item, Picked: true } : Item);
  Assert.equal(TrashLocateLabel(List(Picked), { x: 4.11, y: 39.04, z: -0.35, label: 'crumpled tissue' }), 'torn wrapper');
  // Every trash item done: the task's own phrase.
  Assert.equal(TrashLocateLabel(List(Picked.map(Item => ({ ...Item, Picked: Item.Trash ? true : Item.Picked }))), null), null);
  // An empty classified label falls back to the detector's.
  Assert.equal(TrashLocateLabel(List(Items.map(Item => ({ ...Item, Label: Item.Trash ? '  ' : Item.Label }))), null), 'crumpled tissue');
});