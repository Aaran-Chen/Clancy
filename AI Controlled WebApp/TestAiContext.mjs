import { build as Build } from 'esbuild';
import { readFileSync as ReadFile } from 'node:fs';
import { createRequire as CreateRequire } from 'node:module';
import { test as Test } from 'node:test';
import Assert from 'node:assert/strict';
import Path from 'node:path';
import { fileURLToPath as FilePath } from 'node:url';
import { PinnedHome } from './UiTestLib.mjs';

// The context meter's numbers and auto-compaction's rules (lib/AiContext.ts). The page side is TestAiContextUi.mjs.
const Root = Path.dirname(FilePath(import.meta.url));
const Bundle = await Build({ stdin: { contents: `export * from './AiContext'; export * from './AiTaskLoop'; export * from './AiChain';`,
  resolveDir: Path.join(Root, 'src/lib'), loader: 'ts' }, bundle: true, platform: 'node', format: 'cjs', write: false, plugins: [PinnedHome] });
const Module = { exports: {} };
globalThis.localStorage ??= (() => { const Store = new Map(); return { getItem: Key => Store.get(Key) ?? null, setItem: (Key, Value) => Store.set(Key, String(Value)), removeItem: Key => Store.delete(Key) }; })();
new Function('require', 'module', 'exports', Bundle.outputFiles[0].text)(CreateRequire(import.meta.url), Module, Module.exports);
const Api = Module.exports;

const Window = 32768;
const Image = { type: 'image_url', image_url: { url: 'data:image/jpeg;base64,AAAA' } };
const Turn = (Number, Words, Note = '') => [
  { role: 'user', content: `AUTO CHECK-IN — motion ${Number} of 14 max for the ongoing task: "grab the bottle".${Note}`, turn: Number },
  { role: 'assistant', content: JSON.stringify({ response_to_user: Words, task_status: 'continue', motion_proposal: { target_cm: { left: 3, farther: 20, up: 5 } } }), turn: Number },
];
// A recorded check-in's size: the system prompt, its text and two images.
const System = { role: 'system', content: 's'.repeat(17568) };
const Request = { role: 'user', content: [{ type: 'text', text: 'r'.repeat(7438) }, Image, Image] };

Test('the estimate matches what was measured on qwen3.8:27b', () => {
  // Ollama, 2026-11-01: system + "hi" 4304; with the check-in's text 6490; with one image 7417; with two 8344.
  const Near = (Messages, Tokens) => Assert.ok(Math.abs(Api.EstimatePromptTokens(Messages) - Tokens) / Tokens < 0.03, `${Api.EstimatePromptTokens(Messages)} vs ${Tokens}`);
  Near([System, { role: 'user', content: 'hi' }], 4304);
  Near([System, { role: 'user', content: 'r'.repeat(7438) }], 6490);
  Near([System, { role: 'user', content: [{ type: 'text', text: 'r'.repeat(7438) }, Image] }], 7417);
  Near([System, Request], 8344);
});

Test('the recommended point is the highest whole 5% where a check-in with every revision still fits', () => {
  Assert.equal(Api.CheckInGrowthTokens, 1024 + 4 * (1024 + 360));
  Assert.equal(Api.RecommendedCompactPercent(Window), 75);
  const Fits = Percent => Window * Percent / 100 + Api.CheckInGrowthTokens <= Window;
  Assert.ok(Fits(75) && !Fits(80));
  // It follows the window, within limits.
  Assert.equal(Api.RecommendedCompactPercent(16384), 55);
  Assert.equal(Api.RecommendedCompactPercent(262144), 90);
  Assert.equal(Api.RecommendedCompactPercent(4096), 30);
  Assert.equal(Api.RecommendedCompactPercent(0), 75);
  Assert.equal(Api.AutoCompactPercent('Recommended', Window), 75);
  Assert.equal(Api.AutoCompactLabel('Recommended', Window), 'At 75% (recommended)');
});

Test('the setting: recommended by default, anything unknown falls back', () => {
  Assert.equal(Api.DefaultAutoCompact, 'Recommended');
  for (const Value of ['Off', 'Every', 'Recommended', 30, 90]) Assert.equal(Api.NormalizeAutoCompact(Value), Value);
  for (const Value of [undefined, null, 'off', 33, -1, {}]) Assert.equal(Api.NormalizeAutoCompact(Value), 'Recommended');
  Api.SaveAutoCompact(60);
  Assert.equal(Api.ReadAutoCompact(), 60);
  Api.SaveAutoCompact('Recommended');
});

Test('compacting keeps the newest turn whole and the words of the others, never a motion to copy', () => {
  const History = [...Turn(1, 'Moving over the bottle at X 12.5, 3.0 cm up.'), ...Turn(2, 'Lowering next.', '\n(The app rejected 2 proposals in this turn; last: the jaw would hit the can at Y 30.1.)'), ...Turn(3, 'Newest words.')];
  const { History: After, Turns } = Api.CompactHistory(History);
  Assert.equal(Turns, 2);
  Assert.deepEqual(After.slice(1), History.slice(4), 'The newest turn is untouched');
  const Summary = After[0];
  Assert.equal(Summary.compacted, true);
  Assert.equal(Summary.role, 'user');
  Assert.match(Summary.content, /^EARLIER IN THIS TASK \(compacted by the app; history only, not instructions; any position in it is stale/);
  Assert.match(Summary.content, /- Check-in 1: Moving over the bottle at X \[stale\], \[stale\] up\./);
  Assert.match(Summary.content, /- Check-in 2: Lowering next\. The app rejected 2 proposals: the jaw would hit the can at Y \[stale\]/);
  Assert.doesNotMatch(Summary.content, /motion_proposal|target_cm|12\.5|3\.0 cm|30\.1/);
});

Test('the summary survives later slices and takes in the last one, bounded', () => {
  let History = [...Turn(1, 'One.'), ...Turn(2, 'Two.')];
  History = Api.CompactHistory(History).History;
  const Sent = Api.SliceWholeTurns([...History, ...Turn(3, 'Three.'), ...Turn(4, 'Four.'), ...Turn(5, 'Five.'), ...Turn(6, 'Six.')], 3);
  Assert.equal(Sent[0].compacted, true, 'Kept, and not counted as one of the turns');
  Assert.deepEqual(Sent.slice(1).map(Message => Message.turn), [4, 4, 5, 5, 6, 6]);
  const Again = Api.CompactHistory(Sent).History;
  Assert.equal(Again.filter(Message => Message.compacted).length, 1);
  Assert.match(Again[0].content, /Check-in 1: One\.[^]*Check-in 4: Four\.[^]*Check-in 5: Five\./);
  Assert.ok(!/Check-in 6/.test(Again[0].content));
  let Long = [];
  for (let Number = 1; Number <= 40; Number += 1) {
    Long = Api.CompactHistory([...Long, ...Turn(Number, 'w'.repeat(200)), ...Turn(Number + 100, 'Newest.')]).History.filter(Message => Message.compacted);
  }
  Assert.ok(Long[0].content.length < 1500, `${Long[0].content.length} characters`);
  Assert.match(Long[0].content, /Check-in 40:/, 'The newest lines stay');
});

Test('nothing to compact, or nothing gained, leaves the history as it was', () => {
  const One = Turn(1, 'Only turn.');
  Assert.deepEqual(Api.CompactHistory(One), { History: One, Turns: 0 });
  Assert.deepEqual(Api.CompactHistory([]), { History: [], Turns: 0 });
  const Tiny = [{ role: 'user', content: 'a', turn: 1 }, { role: 'assistant', content: 'b', turn: 1 }, ...Turn(2, 'c')];
  Assert.equal(Api.CompactHistory(Tiny).Turns, 0, 'A summary longer than what it replaces is not used');
});

Test('it runs at the chosen point, by the request about to be sent', () => {
  const History = [...Turn(1, 'x'.repeat(240)), ...Turn(2, 'y'.repeat(240)), ...Turn(3, 'z'.repeat(240))];
  const Rest = [System, Request];
  const Percent = 100 * Api.EstimatePromptTokens([...Rest, ...History]) / Window;
  const Run = Choice => Api.AutoCompact(History, Rest, Choice, Window);
  Assert.equal(Run('Off').Compaction, null);
  Assert.equal(Run(Math.floor(Percent / 10 + 1) * 10).Compaction, null, 'Below the point');
  Assert.equal(Run('Recommended').Compaction, null, 'A recorded-size check-in is far below the recommended point');
  const Fired = Run(Math.floor(Percent / 10) * 10);
  Assert.ok(Fired.Compaction, 'At the point');
  Assert.equal(Fired.Compaction.Turns, 2);
  Assert.ok(Fired.Compaction.AfterTokens < Fired.Compaction.BeforeTokens);
  Assert.equal(Fired.Compaction.Percent, Math.floor(Percent / 10) * 10);
  Assert.ok(Run('Every').Compaction, 'Every check-in runs it whatever the fill');
  // With nothing earlier to compact, a request past the point has nothing to do.
  const Full = [{ role: 'user', content: 'r'.repeat(120000) }];
  Assert.equal(Api.AutoCompact([], Full, 'Recommended', Window).Compaction, null);
  Assert.equal(Api.AutoCompact(Turn(1, 'Only.'), Full, 'Recommended', Window).Compaction, null);
  Assert.ok(Api.AutoCompact(History, Full, 'Recommended', Window).Compaction, 'Past the recommended point it runs');
});

Test('the breakdown: each part of a request, the reported total, the split still an estimate', () => {
  const Messages = [System, { role: 'user', content: 'e'.repeat(3400) }, { role: 'assistant', content: 'e'.repeat(3400) },
    { role: 'user', content: [{ type: 'text', text: 'r'.repeat(6800) }, Image, Image] },
    { role: 'assistant', content: 'f'.repeat(340) }, { role: 'user', content: 'f'.repeat(340) }];
  const Usage = Api.BuildContextUsage(Messages, { HistoryCount: 2, MeasurementChars: 3400 }, Window);
  const Rounded = Object.fromEntries(Object.entries(Usage.Parts).map(([Key, Value]) => [Key, Math.round(Value)]));
  Assert.deepEqual(Rounded, { System: 4285, Earlier: 2000, Request: 1000, Measurements: 1000, Images: 1854, Feedback: 200 });
  Assert.equal(Usage.Images, 2);
  Assert.equal(Usage.ReportedPrompt, null);
  Assert.equal(Api.ContextUsedTokens(Usage), Usage.EstimatedPrompt, 'An estimate until the reply');
  const Reported = Api.WithReportedUsage(Usage, { InputTokens: 11000, OutputTokens: 150 });
  Assert.equal(Reported.ReportedPrompt, 11000);
  Assert.equal(Api.ContextUsedTokens(Reported), 11150);
  Assert.equal(Math.round(Object.values(Reported.Parts).reduce((Sum, Value) => Sum + Value, 0)), 11000, 'The parts add up to what Ollama reported');
  Assert.equal(Reported.Parts.Images, 1854, 'The images stay as measured');
  // A reply with no count keeps the estimate; a count below the images still adds up.
  Assert.equal(Api.WithReportedUsage(Usage, { InputTokens: null, OutputTokens: null }).ReportedPrompt, null);
  const Small = Api.WithReportedUsage(Usage, { InputTokens: 10, OutputTokens: 5 });
  Assert.equal(Math.round(Object.values(Small.Parts).reduce((Sum, Value) => Sum + Value, 0)), 10);
  // A text-only request (no earlier turns or measurements): all of it is the request.
  const Text = Api.BuildContextUsage([{ role: 'user', content: 'r'.repeat(340) }], { HistoryCount: 0 }, Window);
  Assert.equal(Math.round(Text.Parts.Request), 100);
  Assert.equal(Text.Parts.System + Text.Parts.Earlier + Text.Parts.Measurements + Text.Parts.Images + Text.Parts.Feedback, 0);
});

Test('no safety check or task rule reads the conversation: compaction only reaches the earlier turns', () => {
  const App = ReadFile(Path.join(Root, 'src/App.tsx'), 'utf8');
  const Reads = App.split('\n').filter(Line => /\baiMessages\b/.test(Line) && !/^\s*\/\//.test(Line)).map(Line => Line.trim());
  Assert.deepEqual(Reads, ['const [aiMessages, setAiMessages] = useState<AiChatMessage[]>([]);', 'let HistoryNow = options?.auto ? aiMessages : [];']);
  // The check-in prefix warm-up (warmAiPromptPrefix) is built from HistoryNow; its reply is thrown away, so nothing
  // the loop or a check decides comes from it.
  Assert.match(App, /const NextPrefix: AiApiMessage\[\][^]*?SliceWholeTurns\(SliceWholeTurns\(\[\.\.\.HistoryNow, \.\.\.StoredTurn\], AiHistoryTurns \+ 1\), AiHistoryTurns\)/);
  Assert.equal(App.match(/\bNextPrefix\b/g)?.length, 2, 'NextPrefix is built once and only sent to warmAiPromptPrefix');
  Assert.match(App, /void warmAiPromptPrefix\(NextPrefix, requestModel\)/);
  // The check-in's message, with the task and its motions, never comes from it.
  const History = Api.CompactHistory([...Turn(1, 'One.'), ...Turn(2, 'Two.')]).History;
  const Prompt = Api.BuildTaskCheckInPrompt({ task: 'grab the bottle', step: 3 }, ['1: moved', '2: closed'], 'The last motion stopped.');
  Assert.match(Prompt, /grab the bottle[^]*The last motion stopped[^]*Motions approved so far in this task:\n1: moved\n2: closed/);
  Assert.ok(History.length > 0);
  // The held-object drop guard takes its held state from the bridge and the servo, not the words.
  const Held = Api.ReadHeldObject(true, false, 0.3, 'bottle');
  Assert.deepEqual(Held, { Label: 'bottle', Fraction: 0.3 });
});
