import { chromium as Chromium } from "playwright";
import { CadReadyMs, LaunchOptions, StartUiServer, BackendPython } from "./UiTestLib.mjs";
import { execFileSync as Execute } from "node:child_process";
import { mkdirSync as MakeDirectory } from "node:fs";
import { fileURLToPath as FilePath } from "node:url";
import Path from "node:path";
import Assert from "node:assert/strict";

// The AI tab's framework picker (src/components/AiFrameworkPicker.tsx), under the task box: it shows the framework and
// switches it, and it is Settings > AI framework's own choice (one stored value: a change in either shows in the other).
// Qwen + Skills keeps every gate: the picker only chooses it (no skill command is sent), shows the bridge's state
// briefly (policy not ready, dry run, signed off, not on this bridge) and leaves the sign-off to Settings. The bridge
// and the model are mocked; nothing moves. It serves this checkout on 5191-5199 (UiTestLib.mjs).
const Root = Path.dirname(FilePath(import.meta.url)), Backend = Path.resolve(Root, "../back end");
const Output = Path.join(Backend, "TestArtifacts"); MakeDirectory(Output, { recursive: true });
const Python = BackendPython();
const State = JSON.parse(Execute(Python, ["-c", "import json, bridge_server; print(json.dumps(bridge_server.BridgeController().state_snapshot()))"], { cwd: Backend, encoding: "utf8" }));
Object.assign(State, { arm_connected: true, torque: true, port: "FAKE", motion_epoch: 5, motion_route: null, motion_fault: null });
delete State.contact_stop_version;
for (const Servo of Object.values(State.servos)) Servo.moving = false;

const Idle = { version: "skills-v1", state: "idle", task: "", skill: "", arm: "", subtask: "", text: "", hand_back: "", chunks: 0, moved: false,
  dry_run: true, busy: false, history: [], timings: [], needs: ["start the skill policy server (SkillPolicyServer.py; http://127.0.0.1:8010: refused)"],
  signed_off: false, sign_off_why: "no sign-off" };
let Skill = { ...Idle };

const Server = await StartUiServer();
const Browser = await Chromium.launch(LaunchOptions());
const Page = await Browser.newPage({ viewport: { width: 1600, height: 1000 } });
const Errors = [], Sent = [], Timers = new Set();
const Pause = Milliseconds => new Promise(Resolve => setTimeout(Resolve, Milliseconds));
Page.on("pageerror", Error => Errors.push(Error.message));
await Page.route("**/session-log/**", Route => Route.fulfill({ json: { ok: true } }));
await Page.route("**/bridge-launch/**", Route => Route.fulfill({ json: { ok: true } }));
await Page.route("**/depth-server/**", Route => Route.fulfill({ json: {} }));
await Page.route("**/ollama/**", async Route => {
  const Url = new URL(Route.request().url());
  if (Url.pathname.endsWith("/tags")) return Route.fulfill({ json: { models: [{ name: "PickerTest", size: 1000 }] } });
  if (Url.pathname.endsWith("/show")) return Route.fulfill({ json: { capabilities: ["vision"] } });
  if (Url.pathname.endsWith("/ps")) return Route.fulfill({ json: { models: [{ name: "PickerTest", context_length: 32768 }] } });
  if (!Url.pathname.endsWith("/api/chat")) return Route.fulfill({ json: { data: [{ id: "PickerTest" }] } });
  const Body = Route.request().postDataJSON();
  return Route.fulfill({ json: { model: Body.model, message: { role: "assistant", content: "" }, done: true, done_reason: "load" } });
});
await Page.route("**:8000/**", async Route => {
  const Url = new URL(Route.request().url());
  if (Url.pathname === "/ports") return Route.fulfill({ json: [] });
  if (Url.pathname === "/ik/preview") return Route.fulfill({ json: { ok: false } });
  return Route.fulfill({ json: { ok: true, calibrated: false, points: [], point_count: 0 } });
});
await Page.routeWebSocket("**/ws", Connected => {
  const Push = () => Connected.send(JSON.stringify({ ...State, skills: Skill }));
  Push();
  const Timer = setInterval(Push, 100); Timers.add(Timer);
  Connected.onClose(() => { clearInterval(Timer); Timers.delete(Timer); });
  Connected.onMessage(Text => {
    Sent.push(JSON.parse(String(Text)));
    Connected.send(JSON.stringify({ type: "status", ok: true, text: "OK" }));
  });
});

const WaitFor = async (Condition, Message, TimeoutMs = 10000) => {
  const Started = Date.now();
  while (!(await Condition())) {
    if (Date.now() - Started > TimeoutMs) throw new Error(`Timed out: ${Message}`);
    await Pause(50);
  }
};
const Pill = () => Page.locator(".ai-framework-pill");
const Menu = () => Page.getByRole("menu", { name: "AI framework" });
const Stored = () => Page.evaluate(() => localStorage.getItem("SO101.AiFramework"));
const SkillCommands = () => Sent.filter(Message => Message.type === "skill");
try {
  await Page.goto(Server.Url, { waitUntil: "domcontentloaded" });
  await Page.locator("canvas[data-cad-ready=true][data-assembly-ready=true]").waitFor({ timeout: CadReadyMs });
  await Page.getByRole("button", { name: "AI control mode", exact: true }).click();
  await Page.locator('.ai-companion[data-state="ready"]').waitFor({ timeout: 30000 });

  // Under the task box, Base Clancy by default; the menu lists the four, Base checked.
  const Input = await Page.getByLabel("AI task", { exact: true }).boundingBox(), PillBox = await Pill().boundingBox();
  Assert.ok(PillBox.y >= Input.y + Input.height && PillBox.y - (Input.y + Input.height) < 16, `the pill sits right under the task box: ${JSON.stringify({ Input, PillBox })}`);
  Assert.equal(await Stored(), null);
  Assert.equal(await Pill().getAttribute("aria-label"), "AI framework: Base Clancy");
  await Pill().click();
  await Menu().waitFor();
  const Options = Menu().getByRole("menuitemradio");
  const Listed = () => Options.evaluateAll(Items => Items.map(Item => [Item.querySelector("b").firstChild.textContent, Item.querySelector(".ai-framework-tag")?.textContent ?? null]));
  // This bridge's skills block is from before π0.5 (no skills.policies): SmolVLA is its one policy, π0.5 is not on it.
  Assert.deepEqual(await Listed(), [["Base Clancy", null], ["Clancy + Spatial", null], ["Clancy + SmolVLA", "policy not ready"], ["Clancy + π0.5", "not on this bridge"]]);
  Assert.equal(await Options.nth(0).getAttribute("aria-checked"), "true");
  Assert.match(await Options.nth(2).innerText(), /policy not ready/);
  Assert.match(await Options.nth(2).innerText(), /Not ready: start the skill policy server/);
  Assert.match(await Options.nth(3).innerText(), /Not ready: this bridge does not run π0\.5 \(load the bridge update\)/);
  // Escape closes it, choosing nothing.
  await Page.keyboard.press("Escape");
  await WaitFor(async () => (await Menu().count()) === 0, "Escape closes the menu");
  Assert.equal(await Stored(), null);

  // Clancy + SmolVLA from the picker: stored as Settings stores it ("skills", as it always was), its gate on the pill, no
  // skill command sent.
  await Pill().click();
  await Menu().getByRole("menuitemradio", { name: /Clancy \+ SmolVLA/ }).click();
  await WaitFor(async () => (await Menu().count()) === 0, "a choice closes the menu");
  Assert.equal(await Stored(), "skills");
  Assert.equal(await Pill().getAttribute("aria-label"), "AI framework: Clancy + SmolVLA");
  Assert.equal(await Pill().locator("[data-skills-gate]").innerText(), "policy not ready");
  Assert.deepEqual(SkillCommands(), [], "the picker never sends a skill command");

  // Settings shows the picker's choice, and its own change shows on the pill at once.
  await Page.getByRole("button", { name: "Settings", exact: true }).click();
  const Choice = Page.getByLabel("AI framework", { exact: true });
  Assert.equal(await Choice.inputValue(), "skills");
  await Page.getByRole("group", { name: "Clancy + SmolVLA" }).waitFor();
  await Choice.selectOption("spatial");
  await WaitFor(async () => (await Pill().getAttribute("aria-label")) === "AI framework: Clancy + Spatial", "Settings' change on the pill");
  await Page.getByLabel("Pointing model", { exact: true }).fill("clancy-pointer:27b");
  await Page.getByLabel("Pointing model", { exact: true }).blur();
  await WaitFor(async () => (await Pill().locator(".ai-framework-sub").count()) === 1, "the pointing model on the pill");
  Assert.equal(await Pill().locator(".ai-framework-sub").innerText(), "clancy-pointer:27b");
  await Choice.selectOption("skills");
  await WaitFor(async () => (await Pill().getAttribute("aria-label")) === "AI framework: Clancy + SmolVLA", "back to skills");

  // The gate follows the bridge: ready but not signed off is a dry run; signed off says so; a bridge without skills says that.
  Skill = { ...Idle, needs: [] };
  await WaitFor(async () => (await Pill().locator("[data-skills-gate]").innerText()) === "dry run", "dry run without the sign-off");
  Skill = { ...Idle, needs: [], signed_off: true, sign_off_why: "" };
  await WaitFor(async () => (await Pill().locator("[data-skills-gate]").innerText()) === "signed off", "signed off");
  Skill = { ...Idle, needs: [] };
  await WaitFor(async () => (await Pill().locator("[data-skills-gate]").innerText()) === "dry run", "dry run again");

  // Clancy + π0.5 from the picker: stored "pi05", no skill command sent, and its gate is π0.5's own, never SmolVLA's.
  await Page.getByRole("button", { name: "Settings", exact: true }).click();
  const Gate = () => Pill().locator("[data-skills-gate]").innerText();
  await Pill().click();
  await Menu().getByRole("menuitemradio", { name: /Clancy \+ π0\.5/ }).click();
  Assert.equal(await Stored(), "pi05");
  Assert.equal(await Pill().getAttribute("aria-label"), "AI framework: Clancy + π0.5");
  Assert.equal(await Gate(), "not on this bridge", "a bridge from before π0.5");
  // A bridge that runs both policies: SmolVLA signed off, π0.5's server down.
  const Policy = (Own, Smol = {}) => ({ ...Idle, needs: [], common_needs: [], signed_off: true, sign_off_why: "", policies: {
    smolvla: { needs: [], signed_off: true, sign_off_why: "", trained: true, note: "", ...Smol },
    pi05: { needs: [], signed_off: false, sign_off_why: "no sign-off", trained: null, note: "", ...Own } } });
  Skill = Policy({ needs: ["start the π0.5 skill policy server (SkillPolicyServer.py --policy pi05; http://127.0.0.1:8767: refused)"] });
  await WaitFor(async () => (await Gate()) === "policy not ready", "π0.5's server is down, whatever SmolVLA's state");
  // Up on its base checkpoint: not trained, so dry runs only.
  Skill = Policy({ trained: false, note: "the π0.5 base checkpoint is not fine-tuned yet: dry runs only", sign_off_why: "the π0.5 base checkpoint is not fine-tuned yet: dry runs only" });
  await WaitFor(async () => (await Gate()) === "not trained: dry run", "the base checkpoint");
  await Pill().click();
  await Menu().waitFor();
  Assert.deepEqual(await Listed(), [["Base Clancy", null], ["Clancy + Spatial", null], ["Clancy + SmolVLA", "signed off"], ["Clancy + π0.5", "not trained: dry run"]]);
  Assert.equal(await Options.nth(3).getAttribute("aria-checked"), "true");
  Assert.match(await Options.nth(3).innerText(), /Ready for dry runs only, not trained yet/);
  await Page.mouse.move(0, 0);
  await Pause(300);
  await Page.screenshot({ path: Path.join(Output, "AiFrameworkPickerPi05.png") });
  await Page.keyboard.press("Escape");
  // A fine-tuned checkpoint: a dry run until π0.5 itself is signed off; then signed off, also with SmolVLA's withdrawn.
  Skill = Policy({ trained: true });
  await WaitFor(async () => (await Gate()) === "dry run", "trained, not signed off: SmolVLA's sign-off does not count");
  Skill = Policy({ trained: true, signed_off: true, sign_off_why: "" }, { signed_off: false, sign_off_why: "no sign-off" });
  await WaitFor(async () => (await Gate()) === "signed off", "π0.5 signed off");
  // What no policy changes (the camera) holds both back.
  Skill = { ...Policy({ trained: true, signed_off: true, sign_off_why: "" }), common_needs: ["the depth camera"], needs: ["the depth camera"] };
  await WaitFor(async () => (await Gate()) === "not ready", "the camera is needed by both");
  Assert.deepEqual(SkillCommands(), [], "the picker never sends a skill command");
  Skill = { ...Idle, needs: [] };
  await Page.getByRole("button", { name: "Settings", exact: true }).click();

  // Settings covers the AI panel: closed, Base from the picker, and Settings shows Base when opened again.
  await Page.getByRole("button", { name: "Settings", exact: true }).click();
  await Pill().click();
  await Menu().getByRole("menuitemradio", { name: /Base Clancy/ }).click();
  Assert.equal(await Stored(), "base");
  await Page.getByRole("button", { name: "Settings", exact: true }).click();
  Assert.equal(await Page.getByLabel("AI framework", { exact: true }).inputValue(), "base");
  Assert.equal(await Page.locator(".settings-skills").count(), 0);
  await Page.getByRole("button", { name: "Settings", exact: true }).click();

  // Open, with Clancy + SmolVLA chosen (dry run), for the screenshot.
  await Pill().click();
  await Menu().getByRole("menuitemradio", { name: /Clancy \+ SmolVLA/ }).click();
  await Pill().click();
  await Menu().waitFor();
  await Page.mouse.move(0, 0);
  await Pause(300);
  await Page.screenshot({ path: Path.join(Output, "AiFrameworkPicker.png") });
  await Page.locator(".ai-panel").screenshot({ path: Path.join(Output, "AiFrameworkPickerPanel.png") });
  Assert.deepEqual(SkillCommands(), [], "the picker never sends a skill command");

  // Narrow: the input row and the pill stay inside the AI panel, the menu inside the window.
  await Page.keyboard.press("Escape");
  await Page.setViewportSize({ width: 900, height: 800 });
  await Pause(500);
  const Panel = await Page.locator(".ai-panel").boundingBox(), Row = await Page.locator(".ai-input-row").boundingBox(), Narrow = await Pill().boundingBox();
  Assert.ok(Row.x >= Panel.x - 1 && Row.x + Row.width <= Panel.x + Panel.width + 1, `the input row fits: ${JSON.stringify({ Panel, Row })}`);
  Assert.ok(Narrow.x + Narrow.width <= Panel.x + Panel.width + 1, `the pill fits: ${JSON.stringify({ Panel, Narrow })}`);
  await Pill().click();
  const MenuBox = await Menu().boundingBox();
  Assert.ok(MenuBox.x >= 0 && MenuBox.x + MenuBox.width <= 900 && MenuBox.y >= 0 && MenuBox.y + MenuBox.height <= 800, `the menu fits: ${JSON.stringify(MenuBox)}`);
  await Page.screenshot({ path: Path.join(Output, "AiFrameworkPickerNarrow.png") });

  Assert.deepEqual(Errors, []);
  console.log("PASS TestAiFrameworkPickerUi: under the task box, Base Clancy by default; the four choices; it and Settings share one choice both ways (with the pointing model); Clancy + SmolVLA shows its gate (policy not ready, dry run, signed off); Clancy + π0.5 shows its own (not on this bridge, policy not ready, not trained: dry run, dry run, signed off), never SmolVLA's; the picker sends no skill command; fits at 900 px");
} finally {
  for (const Timer of Timers) clearInterval(Timer);
  await Browser.close();
  await Server.Close();
}
