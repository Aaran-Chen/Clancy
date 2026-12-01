// The button tooltips (src/components/ButtonTooltips.tsx): every button says what it does in a themed popup on hover and
// on keyboard focus, never the browser's own title tooltip. Fake bridge, no arm: no command may be sent.
import { chromium as Chromium } from "playwright";
import { CadReadyMs, LaunchOptions, StartUiServer, BackendPython } from "./UiTestLib.mjs";
import { mkdirSync as MakeDirectory } from "node:fs";
import { execFileSync as Execute } from "node:child_process";
import { fileURLToPath as FilePath } from "node:url";
import Path from "node:path";
import Assert from "node:assert/strict";

const Root = Path.dirname(FilePath(import.meta.url)), Backend = Path.resolve(Root, "../back end");
const State = JSON.parse(Execute(BackendPython(), ["-c", "import json, bridge_server; print(json.dumps(bridge_server.BridgeController().state_snapshot()))"], { cwd: Backend, encoding: "utf8" }));
const Output = process.env.TooltipShots || Path.join(Backend, "TestArtifacts"); MakeDirectory(Output, { recursive: true });
const Server = await StartUiServer();
const Browser = await Chromium.launch(LaunchOptions());
const Page = await Browser.newPage({ viewport: { width: 1920, height: 1080 } });
const Errors = [], Commands = [], Timers = new Set();
await Page.addInitScript(() => { try { localStorage.setItem("SO101.ManualDisconnect", "true"); } catch { /* Storage optional. */ } });
Page.on("pageerror", Error => Errors.push(Error.message));
await Page.route("**/LocalDisplayPreferences.json", Route => Route.fulfill({ json: {} }));
await Page.route("**/bridge-launch/**", Route => Route.fulfill({ json: { ok: true } }));
await Page.route("**/ollama/**", Route => Route.fulfill({ json: { models: [] } }));
await Page.route("**/depth-server/**", Route => Route.fulfill({ json: {} }));
await Page.route("**:8000/**", Route => {
  const Url = new URL(Route.request().url());
  if (Url.pathname === "/ports") return Route.fulfill({ json: [] });
  if (Url.pathname === "/ik/preview") return Route.fulfill({ json: { ok: false } });
  if (Route.request().method() !== "GET") Commands.push({ Path: Url.pathname, Payload: Route.request().postData() });
  return Route.fulfill({ json: { ok: true, calibrated: false, points: [], point_count: 0 } });
});
await Page.routeWebSocket("**/ws", Socket => {
  Socket.send(JSON.stringify(State));
  const Timer = setInterval(() => Socket.send(JSON.stringify(State)), 150); Timers.add(Timer);
  Socket.onClose(() => { clearInterval(Timer); Timers.delete(Timer); });
  Socket.onMessage(Message => Commands.push(JSON.parse(String(Message))));
});
const Tip = Page.locator(".button-tip");
const TipShown = () => Tip.evaluate(Element => Element.matches(":popover-open"));
const TipBox = () => Tip.boundingBox();
try {
  await Page.goto(Server.Url, { waitUntil: "domcontentloaded" });
  await Page.locator("canvas[data-cad-ready=true]").waitFor({ timeout: CadReadyMs });

  // No button keeps a native title, and every one has a tip.
  const Audit = await Page.evaluate(() => [...document.querySelectorAll("button, [role='button']")].map(Button => ({
    Name: Button.getAttribute("aria-label") ?? Button.textContent.trim(), Title: Button.getAttribute("title"),
    Tip: (Button.getAttribute("data-tip") ?? Button.getAttribute("aria-label") ?? "").trim() })));
  Assert.ok(Audit.length > 30, `only ${Audit.length} buttons`);
  Assert.deepEqual(Audit.filter(Button => Button.Title !== null), []);
  Assert.deepEqual(Audit.filter(Button => !Button.Tip), []);

  // Hover: nothing at once, then the button's own description after the delay, inside the window and beside it.
  const Home = Page.getByRole("button", { name: "Home", exact: true });
  await Home.hover();
  await Page.waitForTimeout(150);
  Assert.equal(await TipShown(), false, "the tip waits before showing");
  await Page.waitForFunction(() => document.querySelector(".button-tip")?.matches(":popover-open"));
  Assert.match(await Tip.textContent(), /saved Home pose/);
  const HomeBox = await Home.boundingBox(), Box = await TipBox();
  Assert.ok(Box.y + Box.height <= HomeBox.y + 1 || Box.y >= HomeBox.y + HomeBox.height - 1, "the tip does not cover its button");
  Assert.ok(Box.x >= 0 && Box.x + Box.width <= 1920 && Box.y >= 0 && Box.y + Box.height <= 1080);
  const Style = await Tip.evaluate(Element => { const S = getComputedStyle(Element); return { Background: S.backgroundColor, Font: S.fontFamily, Events: S.pointerEvents }; });
  Assert.notEqual(Style.Background, "rgb(255, 255, 255)"); Assert.match(Style.Font, /Play/); Assert.equal(Style.Events, "none");
  await Page.screenshot({ path: Path.join(Output, "ButtonTooltipHome.png"), clip: { x: Math.max(0, Box.x - 120), y: Math.max(0, Box.y - 40), width: 520, height: 220 } });

  // Warm: the next button's tip shows at once, with its own text.
  await Page.getByRole("button", { name: "Stop and hold", exact: true }).hover();
  await Page.waitForTimeout(60);
  Assert.equal(await TipShown(), true);
  Assert.match(await Tip.textContent(), /holds the arm where it is/);

  // Pressing hides it, and it stays hidden while the pointer rests on the button.
  await Page.getByRole("button", { name: "Set Current", exact: true }).hover();
  await Page.waitForFunction(() => /tip is now/.test(document.querySelector(".button-tip")?.textContent ?? ""));
  await Page.mouse.down(); await Page.mouse.up();
  Assert.equal(await TipShown(), false);
  await Page.waitForTimeout(700);
  Assert.equal(await TipShown(), false, "no tip comes back after a click");
  Assert.equal(await Tip.textContent(), "", "a hidden tip holds no text");

  // Leaving hides it; the edge of the window keeps it on screen (the top bar's Restart bridge, far right).
  await Page.mouse.move(900, 600);
  await Page.waitForTimeout(300);
  const Restart = Page.getByRole("button", { name: "Restart bridge", exact: true });
  await Restart.hover();
  await Page.waitForFunction(() => document.querySelector(".button-tip")?.matches(":popover-open"));
  const Edge = await TipBox();
  Assert.ok(Edge.x + Edge.width <= 1920 - 7 && Edge.y >= 7, "the tip stays inside the window");
  Assert.equal(await Tip.getAttribute("data-side"), "bottom", "no room above the top bar: it goes below");
  await Page.screenshot({ path: Path.join(Output, "ButtonTooltipEdge.png"), clip: { x: 1400, y: 0, width: 520, height: 200 } });

  // Escape hides it.
  await Page.keyboard.press("Escape");
  Assert.equal(await TipShown(), false);

  // Keyboard focus shows it too.
  await Page.mouse.move(900, 600);
  await Page.getByRole("button", { name: "Settings", exact: true }).focus();
  await Page.keyboard.press("Shift+Tab"); await Page.keyboard.press("Tab");
  await Page.waitForFunction(() => /Opens settings/.test(document.querySelector(".button-tip")?.textContent ?? ""));
  Assert.equal(await TipShown(), true);
  await Page.keyboard.press("Tab");
  await Page.waitForFunction(() => /column back to its default width/.test(document.querySelector(".button-tip")?.textContent ?? ""));

  // A disabled button still explains itself (Send: no reachable target / not holding).
  await Page.mouse.move(900, 600); await Page.keyboard.press("Escape");
  await Page.getByRole("button", { name: "AI control mode", exact: true }).click();
  await Page.mouse.move(900, 600);
  const Disabled = Page.getByRole("button", { name: "Send to AI", exact: true });
  Assert.equal(await Disabled.isDisabled(), true, "Send to AI is disabled with an empty task");
  const DisabledTip = await Disabled.evaluate(Button => Button.getAttribute("data-tip") ?? Button.getAttribute("aria-label"));
  await Disabled.hover({ force: true });
  await Page.waitForFunction(() => document.querySelector(".button-tip")?.matches(":popover-open"), null, { timeout: 3000 });
  Assert.equal(await Tip.textContent(), DisabledTip);

  Assert.deepEqual(Errors, []);
  Assert.deepEqual(Commands, []);
  console.log(`Button tooltips: ${Audit.length} buttons, none with a native title, every one with a tip; hover, warm, press, edge, Escape, focus and disabled work.`);
} finally { Timers.forEach(clearInterval); await Browser.close(); await Server.Close(); }
