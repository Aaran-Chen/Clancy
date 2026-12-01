import { chromium as Chromium } from "playwright";
import { CadReadyMs, LaunchOptions, StartUiServer, BackendPython } from "./UiTestLib.mjs";
import { execFileSync as Execute } from "node:child_process";
import { fileURLToPath as FilePath } from "node:url";
import Path from "node:path";
import Assert from "node:assert/strict";

// 2026-11-08 23:26-23:44: the wrist roll was physically blocked at raw ~2590; Hold cleared each trip and the same move
// was sent into the block four times. The bridge now keeps a confirmed stall or overload in protection.acknowledge until
// clear_fault (TestTripAcknowledgement.py) and refuses every move meanwhile. The page shows it on the protection card,
// after Hold too, names the joint, cause and where it stopped, and sends clear_fault from its Clear fault button; the
// FAULT lamp reads ACK. Everything is mocked (bridge, camera); no request reaches the real bridge or arm. It serves this
// checkout on 5191-5199 (UiTestLib.mjs).
const Root = Path.dirname(FilePath(import.meta.url)), Backend = Path.resolve(Root, "../back end");
const Python = BackendPython();
const State = JSON.parse(Execute(Python, ["-c", "import json, bridge_server; print(json.dumps(bridge_server.BridgeController().state_snapshot()))"], { cwd: Backend, encoding: "utf8" }));
Assert.deepEqual(State.protection.acknowledge, [], "the bridge's state lists what waits for Clear fault");
const Pending = [{ joint: "wrist_roll", cause: "overload", reason: "wrist_roll overload: its servo's overload protection tripped",
  where: "wrist roll stopped at raw 2590, short of its target 2128", present_raw: 2590, target_raw: 2128, at_s: 1794180360.65 }];
// After the trip and Hold: torque on, no latched fault, the acknowledgement still pending.
Object.assign(State, { arm_connected: true, torque: true, port: "FAKE", motion_fault: null });
State.protection = { ...State.protection, trip: null, acknowledge: Pending };
const Server = await StartUiServer();
const Browser = await Chromium.launch(LaunchOptions({ args: ["--use-fake-device-for-media-stream", "--use-fake-ui-for-media-stream"] }));
const Page = await Browser.newPage({ viewport: { width: 1600, height: 1000 } });
const Errors = [], Sent = [], Timers = new Set();
const Pause = Milliseconds => new Promise(Resolve => setTimeout(Resolve, Milliseconds));
Page.on("pageerror", Error => Errors.push(Error.message));
await Page.route("**/session-log/**", Route => Route.fulfill({ json: { ok: true } }));
await Page.route("**/bridge-launch/**", Route => Route.fulfill({ json: { ok: true } }));
await Page.route("**/ollama/**", Route => Route.fulfill({ json: { models: [] } }));
await Page.route("**/depth-server/**", Route => Route.fulfill({ json: {} }));
await Page.route("**:8000/**", Route => {
  const Url = new URL(Route.request().url());
  if (Url.pathname === "/ports") return Route.fulfill({ json: ["FAKE"] });
  if (Url.pathname === "/ik/preview") return Route.fulfill({ json: { ok: false } });
  return Route.fulfill({ json: { ok: true, calibrated: false, points: [] } });
});
await Page.routeWebSocket("**/ws", Connected => {
  Connected.send(JSON.stringify(State));
  const Timer = setInterval(() => Connected.send(JSON.stringify(State)), 100); Timers.add(Timer);
  Connected.onClose(() => { clearInterval(Timer); Timers.delete(Timer); });
  Connected.onMessage(Message => {
    const Command = JSON.parse(String(Message));
    Sent.push(Command);
    if (Command.type === "clear_fault") {
      State.protection = { ...State.protection, acknowledge: [] };
      Connected.send(JSON.stringify({ type: "status", ok: true, text: "Acknowledged wrist roll overload" }));
    }
  });
});
const Card = () => Page.locator(".protection-status").filter({ hasText: /Clear fault to move again|Motor guard ready|Protection tripped/ }).first();
try {
  await Page.goto(Server.Url, { waitUntil: "domcontentloaded" });
  await Page.locator("canvas[data-cad-ready=true][data-assembly-ready=true]").waitFor({ timeout: CadReadyMs });
  await Page.getByRole("button", { name: "Manual control mode", exact: true }).click().catch(() => {});
  await Page.locator(".protection-status.tripped", { hasText: "Clear fault to move again" }).first().waitFor();
  const Text = await Card().textContent();
  Assert.match(Text, /wrist roll overload \(stopped at raw 2590, short of 2128\)/, Text);
  Assert.match(Text, /until then no move is sent/, Text);
  const Lamp = await Page.locator("[title^='Clear fault to move again']").first().textContent();
  Assert.match(Lamp, /ACK/, `the FAULT lamp reads ACK: ${Lamp}`);
  // A latched trip shows its reason first, the acknowledgement and the button with it.
  State.protection = { ...State.protection, trip: { reason: "wrist_roll stalled: no progress toward its target for 3 seconds", coast_confirmed: true, at_s: 12 } };
  await Page.locator(".protection-status.tripped", { hasText: "Protection tripped · coasting" }).first().waitFor();
  Assert.match(await Card().textContent(), /wrist_roll stalled.*wrist roll overload \(stopped at raw 2590/s);
  State.protection = { ...State.protection, trip: null };
  await Page.locator(".protection-status.tripped", { hasText: "Clear fault to move again" }).first().waitFor();

  await Card().getByRole("button", { name: "Clear fault", exact: true }).click();
  await Page.locator(".protection-status", { hasText: "Motor guard ready" }).first().waitFor();
  Assert.deepEqual(Sent.filter(Command => Command.type === "clear_fault"), [{ type: "clear_fault" }]);
  Assert.equal(await Page.locator(".protection-clear").count(), 0, "Clear fault is gone once acknowledged");
  Assert.equal(await Page.locator(".protection-status.tripped").count(), 0);
  Assert.deepEqual(Errors, []);
  console.log("PASS: a pending stall/overload shows on the protection card after Hold, names the joint, cause and where it stopped, the FAULT lamp reads ACK, and Clear fault sends clear_fault.");
} finally { Timers.forEach(Timer => clearInterval(Timer)); await Browser.close(); await Server.Close(); }
