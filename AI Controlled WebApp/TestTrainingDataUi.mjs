import { chromium as Chromium } from "playwright";
import { CadReadyMs, LaunchOptions, StartUiServer, BackendPython } from "./UiTestLib.mjs";
import { execFileSync as Execute } from "node:child_process";
import { fileURLToPath as FilePath } from "node:url";
import Path from "node:path";
import Assert from "node:assert/strict";

// Settings > AI framework and Settings > Training data (src/components/TrainingDataSettings.tsx): the framework choice is
// kept in this browser with Base the default; the recorder's status shows how many episodes are on disk and how big,
// the one being recorded, and how the last one ended as the bridge labelled it; the switch turns recording off and on;
// the optional thumbs go to /dataset/feedback. Everything is mocked (bridge, camera); nothing reaches the real bridge.
// It serves this checkout on 5191-5199 (UiTestLib.mjs).
const Root = Path.dirname(FilePath(import.meta.url)), Backend = Path.resolve(Root, "../back end");
const Python = BackendPython();
const State = JSON.parse(Execute(Python, ["-c", "import json, bridge_server; print(json.dumps(bridge_server.BridgeController().state_snapshot()))"], { cwd: Backend, encoding: "utf8" }));
const Server = await StartUiServer();
const Browser = await Chromium.launch(LaunchOptions());
const Page = await Browser.newPage({ viewport: { width: 1600, height: 1000 } });
const Errors = [], Posts = [], Timers = new Set();
let Enabled = true;
const Status = () => ({ ok: true, enabled: Enabled, episodes: 42, bytes: 3_456_000_000, size_gb: 3.456, size_counted: true,
  recording: { id: "e43", kind: "ai_task", task: "grab the tin", framework: "spatial", since_s: 12.4, frames: 120 },
  last_episode: { id: "e42", kind: "ai_task", task: "grab the cup", framework: "base", outcome: "success", strength: "strong",
    outcome_why: "the app finished the grasp: the lift is done with the jaws holding it", bytes: 12_000_000, feedback: null },
  drops: { frames: 0, events: 0 }, writer_error: null, paused: null, running: true, deletes: false,
  disk: { low: false, warning: null, free_gb: 1400 } });
Page.on("pageerror", Error => Errors.push(Error.message));
await Page.route("**/LocalDisplayPreferences.json", Route => Route.fulfill({ json: {} }));
await Page.route("**/session-log/**", Route => Route.fulfill({ json: { ok: true } }));
await Page.route("**/bridge-launch/**", Route => Route.fulfill({ json: { ok: true } }));
await Page.route("**/ollama/**", Route => Route.fulfill({ json: { models: [] } }));
await Page.route("**/depth-server/**", Route => Route.fulfill({ json: {} }));
await Page.route("**:8000/**", Route => {
  const Url = new URL(Route.request().url());
  if (Url.pathname === "/ports") return Route.fulfill({ json: [] });
  if (Url.pathname === "/ik/preview") return Route.fulfill({ json: { ok: false } });
  if (Url.pathname === "/dataset/status") return Route.fulfill({ json: Status() });
  if (Url.pathname.startsWith("/dataset/")) {
    const Body = JSON.parse(Route.request().postData() || "{}");
    Posts.push({ Path: Url.pathname, Body });
    if (Url.pathname === "/dataset/settings") { Enabled = Body.enabled; return Route.fulfill({ json: { ok: true, enabled: Enabled } }); }
    return Route.fulfill({ json: { ok: true } });
  }
  return Route.fulfill({ json: { ok: true, calibrated: false, points: [] } });
});
await Page.routeWebSocket("**/ws", Socket => {
  Socket.send(JSON.stringify(State));
  const Timer = setInterval(() => Socket.send(JSON.stringify(State)), 100); Timers.add(Timer);
  Socket.onClose(() => { clearInterval(Timer); Timers.delete(Timer); });
});
try {
  await Page.goto(Server.Url, { waitUntil: "domcontentloaded" });
  await Page.locator("canvas[data-cad-ready=true]").first().waitFor({ timeout: CadReadyMs });
  await Page.getByRole("button", { name: "Settings", exact: true }).click();
  const Panel = Page.getByRole("dialog", { name: "Settings", exact: true });
  await Panel.waitFor();
  // The AI framework: Base by default; Qwen + Spatial kept in this browser, with its pointing model.
  const Choice = Panel.getByLabel("AI framework", { exact: true });
  Assert.equal(await Choice.inputValue(), "base");
  Assert.equal(await Panel.getByLabel("Pointing model", { exact: true }).count(), 0, "only for Clancy + Spatial");
  await Choice.selectOption("spatial");
  Assert.equal(await Page.evaluate(() => localStorage.getItem("SO101.AiFramework")), "spatial");
  const Model = Panel.getByLabel("Pointing model", { exact: true });
  await Model.fill("clancy-pointer:7b"); await Model.blur();
  Assert.equal(await Page.evaluate(() => localStorage.getItem("SO101.SpatialModel")), "clancy-pointer:7b");
  Assert.match(await Choice.locator("xpath=ancestor::fieldset").innerText(), /Every bridge safety check runs either way/);
  // Training data: the size on disk, the episode being recorded, the last one's automatic label.
  const Size = Panel.getByTestId("dataset-size");
  await Page.waitForFunction(() => /42 episodes, 3\.5 GB on disk/.test(document.querySelector("[data-testid=dataset-size]")?.textContent ?? ""));
  Assert.match(await Size.innerText(), /Recording: ai task "grab the tin", 12 s\./);
  const Fieldset = Size.locator("xpath=ancestor::fieldset");
  Assert.match(await Fieldset.innerText(), /Last episode: "grab the cup" \(Base Clancy\),\s+succeeded\. the app finished the grasp/);
  // The switch: on by default, off and on again through /dataset/settings.
  const Switch = Panel.getByRole("checkbox", { name: "Record sessions as training data", exact: true });
  Assert.equal(await Switch.isChecked(), true);
  await Switch.uncheck();
  await Page.waitForFunction(() => !document.querySelector("[aria-label='Record sessions as training data']").checked);
  Assert.deepEqual(Posts.at(-1), { Path: "/dataset/settings", Body: { enabled: false } });
  await Switch.check();
  Assert.deepEqual(Posts.at(-1), { Path: "/dataset/settings", Body: { enabled: true } });
  // The optional thumbs: nothing asks for them.
  await Panel.getByLabel("Episode note", { exact: true }).fill("put it down too hard");
  await Panel.getByRole("button", { name: "Mark the last episode bad", exact: true }).click();
  await Panel.getByText("Bad, kept with the episode.").waitFor();
  Assert.deepEqual(Posts.at(-1), { Path: "/dataset/feedback", Body: { rating: "down", note: "put it down too hard", episode_id: "e42" } });
  Assert.deepEqual(Errors, []);
  console.log("PASS TestTrainingDataUi: framework choice, dataset size and recording, switch, optional thumbs");
} finally {
  for (const Timer of Timers) clearInterval(Timer);
  await Browser.close();
  await Server.Close();
}
