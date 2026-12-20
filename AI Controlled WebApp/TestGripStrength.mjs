import { build as Build } from 'esbuild';
import { readFileSync as ReadFile } from 'node:fs';
import { createRequire as CreateRequire } from 'node:module';
import { test as Test } from 'node:test';
import Assert from 'node:assert/strict';
import Path from 'node:path';
import { fileURLToPath as FilePath } from 'node:url';

// GRIP STRENGTH (src/lib/GripStrength.ts, src/lib/GraspChoice.ts; the bridge's side is back end/GripStrength.py and
// TestGripStrength.py). 2026-11-13, Aaran: "when grasping something, it can determine how hard the gripper should press.
// Like for the bag of chips, maybe it doesn't need to press at its max servo strength in order to grip it."
// The AI's reply names a grip_strength for the object; the task's words, then a Settings choice, come before it; none of
// them: no level is sent and the close runs at full strength as before. Pure rules: no bridge, no browser, no hardware.
const Root = Path.dirname(FilePath(import.meta.url));
const Bundle = await Build({ stdin: { contents: ReadFile(Path.join(Root, 'src/App.tsx'), 'utf8')
  + '\nexport * from "./lib/GripStrength";\nexport * from "./lib/GraspChoice";'
  + '\nexport { parseAiResponse as ParseResponse, buildAiSystemPrompt as AiPrompt, HOME_MODEL_TARGET_CM as HomeTarget, INITIAL_SERVOS as Servos };',
  resolveDir: Path.join(Root, 'src'), loader: 'tsx' }, bundle: true, platform: 'node', format: 'cjs', write: false, loader: { '.css': 'empty' }, logLevel: 'error' });
globalThis.window ??= { location: { hostname: 'localhost' } };
const Module = { exports: {} };
new Function('require', 'module', 'exports', Bundle.outputFiles[0].text)(CreateRequire(import.meta.url), Module, Module.exports);
const Api = Module.exports;
const Backend = Name => ReadFile(Path.join(Root, '../back end', Name), 'utf8');
const Reply = Fields => JSON.stringify({ response_to_user: 'x', task_status: 'continue', motion_proposal: { move_delta_cm: { left: 0, farther: 0, up: 3 } }, ...Fields });
const Parse = Fields => Api.ParseResponse(Reply(Fields), { ...Api.HomeTarget, wristPitch: -45 }, Api.Servos);

Test('the page and the bridge agree on the levels and the version; firm is the full strength and nothing is above it', () => {
  const Python = Backend('GripStrength.py');
  const Full = Number(Backend('feetech_simple.py').match(/^_FULL_TORQUE = (\d+)/m)[1]);
  Assert.equal(Full, 1000);
  Assert.match(Backend('feetech_simple.py'), /^NORMAL_TORQUE_LIMIT = _FULL_TORQUE$/m);
  Assert.match(Python, /^Full = NORMAL_TORQUE_LIMIT$/m);
  const Table = Python.match(/^Levels: dict\[str, int\] = \{(.+)\}$/m)[1];
  const Levels = Object.fromEntries([...Table.matchAll(/"(\w+)": (\w+)/g)].map(([, Name, Value]) => [Name, Value === 'Full' ? Full : Number(Value)]));
  Assert.deepEqual(Levels, Api.GripStrengthLimits);
  Assert.deepEqual(Object.keys(Levels), Api.GripStrengthNames);
  Assert.equal(Python.match(/^Version = "([^"]+)"$/m)[1], Api.GripStrengthVersion);
  Assert.equal(Python.match(/^Default = "([^"]+)"$/m)[1], 'firm');
  Assert.equal(Api.GripStrengthLimits.firm, Full);
  for (const Name of Api.GripStrengthNames) Assert.ok(Api.GripStrengthLimits[Name] > 0 && Api.GripStrengthLimits[Name] <= Full, Name);
  Assert.ok(Api.GripStrengthLimits.gentle < Api.GripStrengthLimits.normal && Api.GripStrengthLimits.normal < Api.GripStrengthLimits.firm);
});

Test('the Settings choice: Auto unless it names a level', () => {
  for (const [Value, Want] of [['gentle', 'gentle'], ['normal', 'normal'], ['firm', 'firm'], ['auto', 'auto'], ['bogus', 'auto'], [null, 'auto'], [300, 'auto']]) {
    Assert.equal(Api.NormalizeGripStrength(Value), Want, String(Value));
  }
  Assert.deepEqual(Api.GripStrengthChoices.map(Choice => Choice.Value), ['auto', 'gentle', 'normal', 'firm']);
});

Test('the task\'s words pick a level; anything else leaves the choice to Settings and the AI', () => {
  const Cases = { 'grab the bag of chips': null, 'gently pick up the bag of chips': 'gentle', 'pick up the cup carefully': 'gentle', 'grab the egg softly': 'gentle',
    'grab the bag without crushing it': 'gentle', "pick up the chips, don't squeeze them": 'gentle', 'grip the wrench firmly': 'firm', 'hold the bottle tight': 'firm',
    'grab the can as hard as you can': 'firm', 'put the can in the basket': null, 'grab the hardware box': null, 'grab the lighter': null, 'grab the software manual': null,
    // Q24 2026-12-04: a fallback sentence's or a push's words are not about the grasp.
    'pick up the green paper cup and drop it into your basket. It is lying on its side across the cup holder, right next to your open gripper. If the grasp is refused or misses, gently push the cup toward the basket so it falls in': null,
    'pick up the cup; otherwise gently nudge it into the basket': null, 'gently push the cup into the basket': null,
    'pick up the cup gently, and if it slips push it in': 'gentle', 'grab the egg softly, then push the door shut': 'gentle' };
  for (const [Text, Want] of Object.entries(Cases)) Assert.equal(Api.TaskGripStrength(Text), Want, Text);
});

Test('the AI names a level: its word or a plain synonym; anything else is none', () => {
  const Cases = [['gentle', 'gentle'], [' Gentle ', 'gentle'], ['NORMAL', 'normal'], ['firm', 'firm'], ['soft', 'gentle'], ['light', 'gentle'], ['medium', 'normal'],
    ['hard', 'firm'], ['strong', 'firm'], ['max', 'firm'], ['', null], ['crush it', null], ['auto', null], [null, null], [undefined, null], [0.3, null], [300, null], [{ level: 'gentle' }, null]];
  for (const [Value, Want] of Cases) Assert.equal(Api.AiGripStrength(Value), Want, JSON.stringify(Value));
});

Test('precedence: the task\'s words, then a Settings choice, then the AI\'s; none of them: no level (full strength as before)', () => {
  const Resolve = Api.ResolveGripStrength;
  Assert.deepEqual(Resolve({}), { Level: null, By: null });
  Assert.deepEqual(Resolve({ Words: null, Setting: 'auto', Ai: null }), { Level: null, By: null });
  Assert.deepEqual(Resolve({ Setting: 'auto', Ai: 'gentle' }), { Level: 'gentle', By: 'ai' });
  Assert.deepEqual(Resolve({ Setting: 'firm', Ai: 'gentle' }), { Level: 'firm', By: 'setting' });
  Assert.deepEqual(Resolve({ Words: 'gentle', Setting: 'firm', Ai: 'normal' }), { Level: 'gentle', By: 'task' });
  Assert.deepEqual(Resolve({ Words: 'firm', Setting: 'auto', Ai: 'gentle' }), { Level: 'firm', By: 'task' });
  Assert.deepEqual(Resolve({ Setting: 'normal' }), { Level: 'normal', By: 'setting' });
});

Test('only a close carries the level, and only to a bridge that reports the version', () => {
  const Gentle = { Level: 'gentle', By: 'ai' }, Version = Api.GripStrengthVersion;
  Assert.equal(Api.CloseGrip(Gentle, 0.8, 0.0, Version), 'gentle');
  Assert.equal(Api.CloseGrip(Gentle, 0.8, 0.5, Version), 'gentle', 'narrowing is a close too');
  Assert.equal(Api.CloseGrip(Gentle, 0.1, 0.8, Version), null, 'an opening carries none: the bridge runs it at full strength');
  Assert.equal(Api.CloseGrip(Gentle, 0.5, 0.5, Version), null);
  Assert.equal(Api.CloseGrip(Gentle, 0.8, 0.0, null), null, 'an older bridge: nothing sent');
  Assert.equal(Api.CloseGrip(Gentle, 0.8, 0.0, 'torque-limit-v0'), null);
  Assert.equal(Api.CloseGrip({ Level: null, By: null }, 0.8, 0.0, Version), null, 'no choice: nothing sent, full strength as before');
  Assert.equal(Api.CloseGrip(null, 0.8, 0.0, Version), null);
  Assert.equal(Api.CloseGrip({ Level: 'firm', By: 'task' }, 0.8, 0.0, Version), 'firm');
  Assert.equal(Api.GripChoiceText(Gentle), "Grip strength: gentle (30% of the gripper's strength), the AI's choice for this object");
  Assert.equal(Api.GripChoiceText({ Level: 'firm', By: 'setting' }), "Grip strength: firm (the gripper's full strength), Settings");
  Assert.equal(Api.GripChoiceText({ Level: null, By: null }), null);
});

Test('a reply\'s grip_strength and wrist_preset are read beside task_status; missing, null or unknown: none, and the motion is read as ever', () => {
  const Plain = Parse({});
  Assert.deepEqual(Plain.graspChoice, { Wrist: null, Grip: null });
  Assert.ok(Plain.motion?.hasTargetMotion);
  const Both = Parse({ wrist_preset: 'above', grip_strength: 'gentle' });
  Assert.deepEqual(Both.graspChoice, { Wrist: 'above', Grip: 'gentle' });
  // The keys change nothing in the motion: the NEXT STEP's JSON is still what moves the arm.
  Assert.deepEqual({ ...Both.motion, rawResponse: '' }, { ...Plain.motion, rawResponse: '' });
  Assert.equal(Both.taskStatus, 'continue');
  Assert.deepEqual(Parse({ grip_strength: 'Firm' }).graspChoice, { Wrist: null, Grip: 'firm' });
  Assert.deepEqual(Parse({ wrist_preset: 'angled' }).graspChoice, { Wrist: 'angled', Grip: null });
  Assert.deepEqual(Parse({ wrist_preset: null, grip_strength: null }).graspChoice, { Wrist: null, Grip: null });
  Assert.deepEqual(Parse({ wrist_preset: 'not horizontal', grip_strength: 'crush' }).graspChoice, { Wrist: null, Grip: null });
  Assert.deepEqual(Parse({ wrist_preset: 12, grip_strength: 0.3 }).graspChoice, { Wrist: null, Grip: null });
  // Where a model may put them instead: a grasp_choice object, or inside motion_proposal (the motion ignores them there).
  Assert.deepEqual(Parse({ grasp_choice: { wrist_preset: 'above', grip_strength: 'gentle' } }).graspChoice, { Wrist: 'above', Grip: 'gentle' });
  const Inside = Api.ParseResponse(JSON.stringify({ response_to_user: 'x', task_status: 'continue',
    motion_proposal: { move_delta_cm: { left: 0, farther: 0, up: 3 }, grip_strength: 'normal', wrist_preset: 'horizontal' } }), { ...Api.HomeTarget, wristPitch: -45 }, Api.Servos);
  Assert.deepEqual(Inside.graspChoice, { Wrist: 'horizontal', Grip: 'normal' });
  Assert.deepEqual({ ...Inside.motion, rawResponse: '' }, { ...Plain.motion, rawResponse: '' });
  // Not JSON, or a reply that ends the task: no choice, and no motion made of it.
  Assert.deepEqual(Api.ParseResponse('I will grab it gently.', { ...Api.HomeTarget, wristPitch: -45 }, Api.Servos).graspChoice, { Wrist: null, Grip: null });
  const Done = Api.ParseResponse(JSON.stringify({ response_to_user: 'x', task_status: 'done', motion_proposal: null, grip_strength: 'gentle' }), { ...Api.HomeTarget, wristPitch: -45 }, Api.Servos);
  Assert.equal(Done.motion, null);
  Assert.deepEqual(Done.graspChoice, { Wrist: null, Grip: 'gentle' });
  Assert.deepEqual(Api.ReadGraspChoice(null), { Wrist: null, Grip: null });
  Assert.deepEqual(Api.ReadGraspChoice([{ grip_strength: 'gentle' }]), { Wrist: null, Grip: null });
});

Test('the system prompt teaches both choices, with what each is for, and keeps them out of the reply\'s JSON shape', () => {
  const Prompt = Api.AiPrompt('', true, true, 'Behind');
  const Rule = Prompt.split('\n').find(Line => Line.startsWith('GRASP CHOICES:'));
  Assert.ok(Rule, 'the GRASP CHOICES rule is in the system prompt');
  Assert.equal(Rule, Api.GraspChoiceRule);
  for (const Word of ['"wrist_preset"', '"grip_strength"', '"horizontal"', '"angled"', '"above"', '"gentle"', '"normal"', '"firm"', 'bag of chips or popcorn',
    'not from its measured size', 'not part of motion_proposal', 'closes at full strength']) Assert.ok(Rule.includes(Word), Word);
  // One line, between GRASP CLOSE and LEAVE AN OBJECT UPWARD, as the other grasp rules are.
  const Lines = Prompt.split('\n'), At = Lines.indexOf(Rule);
  Assert.ok(Lines[At - 1].startsWith('GRASP CLOSE:') && Lines[At + 1].startsWith('LEAVE AN OBJECT UPWARD:'));
  // The shape line carries no example value the model could copy into every reply.
  const Shape = Lines.find(Line => Line.startsWith('Reply with only JSON in this shape:'));
  Assert.ok(Shape && !Shape.includes('grip_strength') && !Shape.includes('wrist_preset'));
  // Two contrasting examples, so neither is the one to copy.
  Assert.match(Rule, /"wrist_preset":"above","grip_strength":"gentle" for a bag of chips/);
  Assert.match(Rule, /"wrist_preset":"horizontal","grip_strength":"normal" for a can/);
});
