import { build as Build } from 'esbuild';
import { createRequire as CreateRequire } from 'node:module';
import { test as Test } from 'node:test';
import Assert from 'node:assert/strict';
import Fs from 'node:fs';
import Path from 'node:path';
import { fileURLToPath as FilePath } from 'node:url';

// THE BASKET DROP (src/lib/BasketDrop.ts) and the trash sort's picked items (src/lib/TrashSort.ts), 2026-12-04.
// Aaran: "now go for the crumpled and empty bottle, for that the drop spot must be from higher". Q9 (00:00): after the
// paper ball went in, the tissue cube 2.6 cm from the ball's spot ("sponge") inherited its trash slot and was closed on.
const Root = Path.dirname(FilePath(import.meta.url));
const Load = async (File) => {
  const Bundle = await Build({ entryPoints: [Path.join(Root, File)], bundle: true, platform: 'node', format: 'cjs', write: false, logLevel: 'error' });
  const Module = { exports: {} };
  new Function('module', 'exports', 'require', Bundle.outputFiles[0].text)(Module, Module.exports, CreateRequire(import.meta.url));
  return Module.exports;
};
const { BasketDropPoint, HeldHeightCm, BasketRimZCm, DropClearCm, DropMaxZCm } = await Load('src/lib/BasketDrop.ts');
const { TrashLockAllows, TrashListLines, TrashRubric } = await Load('src/lib/TrashSort.ts');

Test('the drop is the saved pose for a large object and lower for a small one, never above it', () => {
  // The crumpled bottle ("green cup", 23:59:43): base -3.77, top 7.83, 11.59 cm tall: the saved pose.
  const Bottle = { z: -3.77, topZ: 7.83, heightCm: 11.59 };
  Assert.deepEqual(BasketDropPoint(Bottle), { x: 2.07, y: 9.4, z: DropMaxZCm, wristPitch: -4.13 });
  // Q9's paper ball: base -3.26, top 6.39 (no box height): 9.65 cm by top minus base, large too.
  Assert.equal(HeldHeightCm({ z: -3.26, topZ: 6.39 }), 6.39 + 3.26);
  Assert.equal(BasketDropPoint({ z: -3.26, topZ: 6.39 }).z, DropMaxZCm);
  // A 3 cm object: 3 cm lower; its bottom still clears the rim by far more than 5 cm.
  Assert.equal(BasketDropPoint({ z: 0, heightCm: 3 }).z, 16.53);
  Assert.ok(BasketDropPoint({ z: 0, heightCm: 3 }).z >= BasketRimZCm + 3 + DropClearCm);
  Assert.equal(BasketDropPoint(null).z, DropMaxZCm);
  Assert.equal(BasketDropPoint({ z: 0, heightCm: 40 }).z, DropMaxZCm);
  Assert.equal(HeldHeightCm({ z: 1, topZ: 0 }), null);
});

Test('the app\'s carry uses the held object\'s drop point at the saved wrist, never a fixed Z 0', () => {
  const App = Fs.readFileSync(Path.join(Root, 'src/App.tsx'), 'utf8');
  Assert.equal(App.includes('BasketDropCm'), false);
  Assert.match(App, /const Drop = BasketDropPoint\(Held\);/);
  Assert.match(App, /"target_cm":\{"x":\$\{Drop\.x\},"y":\$\{Drop\.y\},"z":\$\{Drop\.z\}\},"wrist_pitch_degrees":\$\{Drop\.wristPitch\},"gripper_after":\$\{BasketDropOpenFraction\}/);
  Assert.match(App, /Carried\.Picked = true;/);
  // Q20 07:53-07:58: never on empty jaws (shut under HeldFraction).
  Assert.match(App, /IsLiftedStep\(LineStep\.Text\) && HeldNow\s+&& rawToFraction\(requestServos\.gripper, requestServos\.gripper\.presentRaw\) >= HeldFraction/);
});

// Q9's locked list (trash_classification 23:58:03) and the cube as measured after the drop (23:59:43).
const Items = [
  { Id: 5, Label: 'ruler', Measured: 'ruler', X: -2.17, Y: 31.76, Z: -3.33, TopZ: 8.53, Trash: false, Reason: 'kept' },
  { Id: 8, Label: 'crumpled paper ball', Measured: 'crumpled paper', X: 0.53, Y: 33.75, Z: -3.26, TopZ: 6.39, Trash: true, Reason: 'crumpled' },
  { Id: 7, Label: 'folded banknote', Measured: 'brown packet', X: 11.48, Y: 34.85, Z: -3, TopZ: 0.18, Trash: false, Reason: 'money' }];
const Cube = { label: 'sponge', x: -1.95, y: 34.59, z: -3.28 };

Test('a trash item carried to the basket is retired: the cube near its spot does not inherit it', () => {
  const List = { Task: 't', At: 0, Seconds: 1, Retried: false, Items: Items.map(Item => ({ ...Item })) };
  Assert.equal(TrashLockAllows(List, Cube), true, 'the bug as it was: the cube read as the ball');
  List.Items[1].Picked = true;
  Assert.equal(TrashLockAllows(List, Cube), false);
  Assert.equal(TrashLockAllows(List, { label: 'crumpled paper', x: 0.53, y: 33.75, z: -3.26 }), false);
  Assert.match(TrashListLines(List), /crumpled paper ball .*\[DONE: carried to the basket in this task/);
});

Test('the rubric calls a crumpled or empty bottle trash and still keeps the bar, sheets, money and foam piece', () => {
  Assert.match(TrashRubric, /TRASH[\s\S]*crumpled, crushed, dented or empty plastic bottle or cup/);
  const Keep = TrashRubric.slice(TrashRubric.indexOf('NOT TRASH'));
  for (const Kept of [/sealed snack or protein bar/, /paper that is flat: a sheet/, /money \(banknotes/, /foam puzzle piece/]) Assert.match(Keep, Kept);
  Assert.equal(/cups, mugs, bottles with a cap/.test(TrashRubric), false);
});

// Q11 (00:07:00): the trash list held the paper ball already in the basket (-15.1, 12.0) and the arm went for it.
Test('an item already in the basket is not trash to pick', async () => {
  const { InBasketNow } = await Load('src/lib/BasketDrop.ts');
  const Objects = [{ label: 'crumpled paper', x: -15.12, y: 12.04, supportBranch: 'bin' }, { label: 'green cup', x: -16.89, y: 29.04, supportBranch: 'desk' },
    { label: 'crumpled paper', x: 0.53, y: 33.75, supportBranch: 'desk' }];
  Assert.equal(InBasketNow({ X: -15.12, Y: 12.04 }, Objects), true);
  Assert.equal(InBasketNow({ X: -15.12, Y: 12.04 }, []), true, 'over the tray even unmeasured');
  Assert.equal(InBasketNow({ X: -16.89, Y: 29.04 }, Objects), false);
  Assert.equal(InBasketNow({ X: 0.53, Y: 33.75 }, Objects), false);
  const App = Fs.readFileSync(Path.join(Root, 'src/App.tsx'), 'utf8');
  Assert.match(App, /!Item\.Trash \|\| !InBasketNow\(Item, Located\.objects\) \? Item : \{ \.\.\.Item, Trash: false, Reason: "already in the basket" \}/);
});
