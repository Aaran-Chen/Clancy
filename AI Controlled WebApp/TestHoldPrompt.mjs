import { build as Build } from 'esbuild';
import { createRequire as CreateRequire } from 'node:module';
import { test as Test } from 'node:test';
import Assert from 'node:assert/strict';
import Fs from 'node:fs';
import Path from 'node:path';
import { fileURLToPath as FilePath } from 'node:url';

// HOLDING, LIFTING OUT AND THE DROP POSE in the check-in prompt (src/lib/HoldPrompt.ts), 2026-12-04. Prompt only: the
// model stays in control (Aaran: "no the app does not take over simple edit the embedded prompt and for load sensing it
// should be a strong suggestion to the AI"). Q14 08:20:57: the model read the image as "the cup is still on the desk" while
// the jaws held it at 21% and put it back down. No bridge, no model, no hardware.
const Root = Path.dirname(FilePath(import.meta.url));
const Bundle = await Build({ entryPoints: [Path.join(Root, 'src/lib/HoldPrompt.ts')], bundle: true, platform: 'node', format: 'cjs', write: false, logLevel: 'error' });
const Module = { exports: {} };
new Function('module', 'exports', 'require', Bundle.outputFiles[0].text)(Module, Module.exports, CreateRequire(import.meta.url));
const { StagedLiftRule, HeldPromptLine, GripperLoadLine, ReadGripperLoad, EmptyLoadPercent } = Module.exports;

Test('the lift-out rule: straight up first, carry at a safe height, then the saved drop pose, never higher', () => {
  Assert.match(StagedLiftRule, /first move straight up \(same X and Y\)/);
  Assert.match(StagedLiftRule, /never move sideways while it's still inside/);
  Assert.match(StagedLiftRule, /carry it at that safe height, then go to the basket drop pose/);
  Assert.match(StagedLiftRule, /X 2\.07, Y 9\.40, Z 19\.53, wrist pitch -4\.13 degrees/);
  Assert.match(StagedLiftRule, /small items may be let go lower at the same X and Y, never higher/);
  // Q16 00:49:43: the 0.8 release at the drop pose was refused (the moving jaw reaches the camera head); 0.65 is clear.
  Assert.match(StagedLiftRule, /"gripper_after": 0\.65 on the move that arrives there/);
  // Q24 2026-12-04: the hooked cup, the wrist_flex flip, the "did it land?" question, the pitch nested in target_cm.
  Assert.match(StagedLiftRule, /IF IT IS STILL IN THE JAWS AFTER THE RELEASE/);
  Assert.match(StagedLiftRule, /tip the wrist down to -40 degrees/);
  Assert.match(StagedLiftRule, /wiggle sideways over the basket, 2 cm left and back/);
  Assert.match(StagedLiftRule, /Never shake it off by sending one joint/);
  Assert.match(StagedLiftRule, /do not ask the human\. Once the jaws look empty, go back to Home/);
  Assert.match(StagedLiftRule, /Put wrist_pitch_degrees beside target_cm in the motion_proposal, never inside it/);
});

Test('Q14: holding at 21%, the model is told to trust the gripper over the image and not put it down outside the basket', () => {
  const Line = HeldPromptLine('crumpled cup', 21);
  Assert.match(Line, /^THE GRIPPER IS HOLDING THE CRUMPLED CUP: the jaws stopped at 21% open on it/);
  Assert.match(Line, /Trust this over the camera image, which may be stale/);
  Assert.match(Line, /Do not put it back down or open the jaws anywhere outside the basket/);
});

Test('the load line is a suggestion beside the empty reading, only with the jaws closed and a fresh reading', () => {
  const Now = 1000;
  Assert.equal(GripperLoadLine({ percent: 38, at_s: 999 }, 0.21, Now, 6),
    "GRIPPER LOAD: 38% (empty about 6%), so you are very likely HOLDING the object; don't conclude the grasp failed from the image alone.");
  // Q16 00:49:40: the cup held at 30% open read 0% (the bridge holds the jaws where they stopped); the line said "likely
  // holding nothing" and the model then took the cup for released. Low load with the jaws part open is no sign of empty.
  const Low = GripperLoadLine({ percent: 0, at_s: 999 }, 0.3, Now, 6);
  Assert.match(Low, /GRIPPER LOAD: 0% \(empty about 6%\)\. A low load does not mean empty/);
  Assert.match(Low, /jaws stopped at 30% open after a close most likely still hold the object/);
  Assert.equal(/holding nothing/.test(Low), false);
  // Shut on nothing, the jaws push on each other: a high load is not a hold.
  Assert.match(GripperLoadLine({ percent: 40, at_s: 999 }, 0.05, Now, 6), /but the jaws are fully shut \(5% open\), so they are likely holding nothing/);
  Assert.equal(GripperLoadLine({ percent: 38, at_s: 999 }, 0.8, Now), null, 'open jaws: no line');
  Assert.equal(GripperLoadLine({ percent: 38, at_s: 990 }, 0.2, Now), null, 'stale reading: no line');
  Assert.equal(GripperLoadLine(null, 0.2, Now), null);
  Assert.equal(typeof EmptyLoadPercent, 'number');
  Assert.deepEqual(ReadGripperLoad({ percent: 12, raw: 120, at_s: 5, present_raw: 700, grasp_hold: true }), { percent: 12, at_s: 5, present_raw: 700, grasp_hold: true });
  Assert.equal(ReadGripperLoad(null), null);
  Assert.equal(ReadGripperLoad({ percent: 'x', at_s: 1 }), null);
});

Test('the check-in carries the held line, the load line and the rule; nothing refuses or takes over the model\'s moves', () => {
  const App = Fs.readFileSync(Path.join(Root, 'src/App.tsx'), 'utf8');
  Assert.match(App, /const MeasurementText = \[HeldLine, LoadLine \?\? "", StagedLiftRule, KeepOutPromptLine\(RedLine\)/);
  Assert.match(App, /GripperLoadRef\.current = ReadGripperLoad\(message\.gripper_load\);/);
  Assert.equal(App.includes('HeldCarry'), false);
  Assert.equal(Fs.existsSync(Path.join(Root, 'src/lib/HeldCarry.ts')), false);
});
