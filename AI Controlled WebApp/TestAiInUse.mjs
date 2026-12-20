import { build as Build } from 'esbuild';
import { createRequire as CreateRequire } from 'node:module';
import { test as Test } from 'node:test';
import Assert from 'node:assert/strict';
import Fs from 'node:fs';
import Path from 'node:path';
import { fileURLToPath as FilePath } from 'node:url';

// WHICH AI IS IN USE (src/lib/AiInUse.ts): Aaran 2026-12-04, "make the UI actually tell you what AI is being used". The
// AI panel says the model that answered (or the configured one, "(set)"), the framework, its pointing model or skill
// policy, the /locate grounding model and the Ollama host. No page, no bridge, no model, no hardware.
const Root = Path.dirname(FilePath(import.meta.url));
async function Load(Entry) {
  const Bundle = await Build({ entryPoints: [Path.join(Root, Entry)], bundle: true, platform: 'node', format: 'cjs', write: false, logLevel: 'error' });
  const Module = { exports: {} };
  new Function('module', 'exports', 'require', Bundle.outputFiles[0].text)(Module, Module.exports, CreateRequire(import.meta.url));
  return Module.exports;
}
const { AiInUseLines, OllamaHostOf } = await Load('src/lib/AiInUse.ts');
const { ReadAiUsage } = await Load('src/lib/AiStatistics.ts');

const Base = { Configured: 'qwen4:35b-a3b-q4_K_M', Replied: null, Framework: 'base', SpatialModel: '', LocateModel: 'qwen4:35b-a3b-q4_K_M', OllamaHost: '127.0.0.1:11435' };

Test('before any reply: the configured model, marked (set)', () => {
  const { Lines, Tip } = AiInUseLines(Base);
  Assert.deepEqual(Lines, ['Model: qwen4:35b-a3b-q4_K_M (set) · Base Clancy', 'Locate: qwen4:35b-a3b-q4_K_M · Ollama 127.0.0.1:11435']);
  Assert.match(Tip, /\(set\)/);
});

Test('after a reply: the model the reply names, and the next one when the app has picked another since', () => {
  Assert.equal(AiInUseLines({ ...Base, Replied: 'qwen4:35b-a3b-q4_K_M' }).Lines[0], 'Model: qwen4:35b-a3b-q4_K_M · Base Clancy');
  Assert.equal(AiInUseLines({ ...Base, Replied: 'clancy-qwen4-r1:latest' }).Lines[0],
    'Model: clancy-qwen4-r1:latest (next: qwen4:35b-a3b-q4_K_M) · Base Clancy');
  Assert.equal(AiInUseLines({ ...Base, Configured: null, Replied: null }).Lines[0], 'Model: none found · Base Clancy');
});

Test('Clancy + Spatial names its pointing model, or says it is the controller\'s', () => {
  Assert.equal(AiInUseLines({ ...Base, Framework: 'spatial' }).Lines[0], 'Model: qwen4:35b-a3b-q4_K_M (set) · Clancy + Spatial · pointing: same as controller');
  Assert.equal(AiInUseLines({ ...Base, Framework: 'spatial', SpatialModel: ' molmo:7b ' }).Lines[0], 'Model: qwen4:35b-a3b-q4_K_M (set) · Clancy + Spatial · pointing: molmo:7b');
  // Base never shows a pointing model, even with one saved.
  Assert.doesNotMatch(AiInUseLines({ ...Base, SpatialModel: 'molmo:7b' }).Lines[0], /pointing/);
});

Test('the skills frameworks name their policy', () => {
  Assert.equal(AiInUseLines({ ...Base, Framework: 'skills' }).Lines[0], 'Model: qwen4:35b-a3b-q4_K_M (set) · Clancy + SmolVLA · skills: SmolVLA');
  Assert.equal(AiInUseLines({ ...Base, Framework: 'pi05' }).Lines[0], 'Model: qwen4:35b-a3b-q4_K_M (set) · Clancy + π0.5 · skills: π0.5');
  Assert.match(AiInUseLines({ ...Base, Framework: 'nonsense' }).Lines[0], /· Base Clancy$/);
});

Test('locate and host fall back to what is known', () => {
  Assert.equal(AiInUseLines({ ...Base, LocateModel: null, OllamaHost: null }).Lines[1], 'Locate: bridge default · Ollama host unknown');
  Assert.equal(OllamaHostOf('http://127.0.0.1:11435'), '127.0.0.1:11435');
  Assert.equal(OllamaHostOf('http://localhost:11434/'), 'localhost:11434');
  for (const Bad of ['', 'not a url', null, 5]) Assert.equal(OllamaHostOf(Bad), null);
});

Test('a native /api/chat reply\'s model field is read back', () => {
  Assert.equal(ReadAiUsage({ model: 'qwen4:35b-a3b-q4_K_M', message: { content: '{}' }, eval_count: 3 }, 10, 'asked').ReplyModel, 'qwen4:35b-a3b-q4_K_M');
  Assert.equal(ReadAiUsage({}, 10, 'asked').ReplyModel, null);
  Assert.equal(ReadAiUsage({}, 10, 'asked').Model, 'asked');
});

Test('the AI panel renders the lines from the reply\'s model, and the dev server provides the host', () => {
  const App = Fs.readFileSync(Path.join(Root, 'src/App.tsx'), 'utf8');
  Assert.match(App, /import \{ AiInUseLines \} from "\.\/lib\/AiInUse"/);
  Assert.match(App, /AiInUseLines\(\{ Configured: aiModel, Replied: AiStats\.Last\?\.ReplyModel \?\? null, Framework: InUseFramework,/);
  Assert.match(App, /className="ai-in-use"/);
  // /locate gets the same aiModel the line names as the grounding model.
  Assert.match(App, /locateObjects\(originalImageUrl, depthSeq, aiModel,/);
  // The line sits in the AI Control section, after the task box (and its framework picker), before the queued messages.
  const Section = App.indexOf('SectionId="AiControl"'), Picker = App.indexOf('<AiFrameworkPicker Skills='), Line = App.indexOf('className="ai-in-use"'), Queue = App.indexOf('{/* QUEUED MESSAGES (lib/QueuedMessages.ts)');
  Assert.ok(Section > 0 && Section < Picker && Picker < Line && Line < Queue, `${Section} ${Picker} ${Line} ${Queue}`);
  Assert.match(Fs.readFileSync(Path.join(Root, 'vite.config.ts'), 'utf8'), /__SO101_OLLAMA_HOST__: JSON\.stringify\(OllamaHostOf\(ollamaBaseUrl\)\)/);
  // The existing small muted line's own rule, not a new style.
  Assert.match(Fs.readFileSync(Path.join(Root, 'src/components/ArcadeHud.css'), 'utf8'), /\.dashboard-app \.ai-capture-line, \.dashboard-app \.ai-in-use > div \{/);
});
