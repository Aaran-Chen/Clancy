// Training data, the page's half (src/lib/TrainingData.ts) and the AI framework setting (src/lib/AiFramework.ts): what
// the page sends the bridge's recorder (back end/DatasetRecorder.py), that test browsers send nothing, the framework
// kept in this browser with Base the default, and how Settings words sizes and outcomes. Then App.tsx's hooks: every
// session-record event goes to the episode too, the task's signals carry the framework, and the task log says it.
// Node only: fetch and localStorage are stubs, no bridge runs.
import { build as Build } from "esbuild";
import { test as Test } from "node:test";
import Assert from "node:assert/strict";
import Fs from "node:fs";
import Path from "node:path";

const App = import.meta.dirname;
const Load = async File => {
  const Bundle = await Build({ entryPoints: [File], bundle: true, write: false, platform: "node", format: "esm" });
  return import(`data:text/javascript;base64,${Buffer.from(Bundle.outputFiles[0].text).toString("base64")}`);
};
const Sent = [];
globalThis.fetch = async (Url, Options = {}) => {
  Sent.push({ Url: String(Url), Method: Options.method ?? "GET", Body: Options.body ? JSON.parse(Options.body) : null, Keepalive: Options.keepalive });
  return { ok: true, json: async () => ({ ok: true, enabled: false }) };
};
const Store = new Map();
globalThis.localStorage = { getItem: Key => Store.get(Key) ?? null, setItem: (Key, Value) => Store.set(Key, String(Value)), removeItem: Key => Store.delete(Key) };
Object.defineProperty(globalThis, "navigator", { value: { webdriver: false }, configurable: true });
const Data = await Load("src/lib/TrainingData.ts");
const Framework = await Load("src/lib/AiFramework.ts");
const Video = await Load("src/lib/SessionVideo.ts");
const Api = "http://127.0.0.1:59999";

Test("an event goes to the bridge's /dataset/event as the session record has it", async () => {
  Sent.length = 0;
  Data.ForwardDatasetEvent(Api, { type: "grasp_retry", phase: "failed", kind: "lift_empty" });
  await new Promise(Resolve => setTimeout(Resolve, 0));
  Assert.equal(Sent.length, 1);
  Assert.equal(Sent[0].Url, `${Api}/dataset/event`);
  Assert.deepEqual(Sent[0].Body, { type: "grasp_retry", phase: "failed", kind: "lift_empty" });
  Assert.equal(Sent[0].Keepalive, true);
  Data.ForwardDatasetEvent(Api, { type: "reply", text: "x".repeat(70_000) });
  await new Promise(Resolve => setTimeout(Resolve, 0));
  Assert.equal(Sent[1].Keepalive, false, "past keepalive's 64 kB a big event still goes, without it");
});

Test("the task's signals carry the framework, through the session video's own TaskVideoSignals", async () => {
  Sent.length = 0;
  let Now = "base";
  const Signals = new Video.TaskVideoSignals(Data.DatasetTaskSender(Api, () => Now), () => "key1", 1_000_000);
  Now = "spatial";
  Signals.Update(7, "grab the tin", null);
  Signals.Update(7, "grab the tin", null);  // a step of the same task: nothing
  Signals.Update(null, "", "the AI reported the task done.");
  await new Promise(Resolve => setTimeout(Resolve, 0));
  Assert.deepEqual(Sent.map(Item => [Item.Url, Item.Body]), [
    [`${Api}/dataset/task`, { state: "start", task_id: "key1", framework: "spatial", task: "grab the tin" }],
    [`${Api}/dataset/task`, { state: "end", task_id: "key1", framework: "spatial", reason: "the AI reported the task done." }],
  ]);
});

Test("test browsers send nothing", async () => {
  Sent.length = 0;
  navigator.webdriver = true;
  Data.ForwardDatasetEvent(Api, { type: "reply" });
  Data.DatasetTaskSender(Api, () => "base")("start", "k", { Task: "x" });
  await new Promise(Resolve => setTimeout(Resolve, 0));
  navigator.webdriver = false;
  Assert.equal(Sent.length, 0);
});

Test("status, settings and the optional thumbs", async () => {
  Sent.length = 0;
  Assert.equal(await Data.SetDatasetEnabled(Api, false), false);
  Assert.deepEqual(Sent[0].Body, { enabled: false });
  Assert.equal(await Data.SendDatasetFeedback(Api, "down", "dropped it", "e1"), true);
  Assert.deepEqual(Sent[1].Body, { rating: "down", note: "dropped it", episode_id: "e1" });
  Assert.deepEqual(await Data.FetchDatasetStatus(Api), { ok: true, enabled: false });
  Assert.equal(Data.FormatBytes(0), "0 kB");
  Assert.equal(Data.FormatBytes(12_345_678), "12 MB");
  Assert.equal(Data.FormatBytes(3.2e9), "3.2 GB");
  Assert.equal(Data.FormatBytes(250e9), "250 GB");
  Assert.equal(Data.OutcomeText({ outcome: "success", strength: "strong" }), "succeeded");
  Assert.equal(Data.OutcomeText({ outcome: "success", strength: "weak" }), "succeeded (by the AI's word)");
  Assert.equal(Data.OutcomeText({ outcome: "demo" }), "demo (no task)");
});

Test("the framework: Base by default, kept in this browser, anything else reads as Base", () => {
  Store.clear();
  Assert.equal(Framework.GetAiFramework(), "base");
  Framework.SetAiFramework("spatial");
  Assert.equal(Framework.GetAiFramework(), "spatial");
  Assert.equal(Framework.AiFrameworkLabel("spatial"), "Clancy + Spatial");
  Store.set("SO101.AiFramework", "something");
  Assert.equal(Framework.GetAiFramework(), "base");
  Assert.equal(Framework.GetSpatialModel(), "");
  Framework.SetSpatialModel("  clancy-pointer:7b ");
  Assert.equal(Framework.GetSpatialModel(), "clancy-pointer:7b");
  Framework.SetSpatialModel("");
  Assert.equal(Store.has("SO101.SpatialModel"), false);
});

Test("App.tsx: every session event goes to the episode, the signals carry the framework, the log says it", () => {
  const Source = Fs.readFileSync(Path.join(App, "src/App.tsx"), "utf8");
  const Record = Source.slice(Source.indexOf("function recordSessionEvent("), Source.indexOf("function motionRecord("));
  Assert.match(Record, /if \(navigator\.webdriver\) return;\s*\/\/[^\n]*\n\s*ForwardDatasetEvent\(API_URL, \{ type,/);
  Assert.match(Source, /new TaskVideoSignals\(DatasetTaskSender\(API_URL, GetAiFramework\)\)/);
  Assert.match(Source, /pushLog\("info", `AI framework: \$\{AiFrameworkLabel\(GetAiFramework\(\)\)\}`\)/);
  Assert.match(Source, /TrainingDataApiUrl=\{API_URL\}/);
});
