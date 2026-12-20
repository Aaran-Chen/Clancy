// Free panel resizing and the AI card's live reasoning list (components/ResizeHandle.tsx,
// components/AiReasoningLog.tsx). Serves this checkout on 5191-5199 with the bridge faked;
// screenshots go to $ShotDir when set.
import { chromium as Chromium } from "playwright";
import { CadReadyMs, LaunchOptions, StartUiServer } from "./UiTestLib.mjs";
import { mkdirSync as MakeDirectory } from "node:fs";
import Path from "node:path";
import Assert from "node:assert/strict";
const ShotDir = process.env.ShotDir || null;
if (ShotDir) MakeDirectory(ShotDir, { recursive: true });
const Shot = async (Page, Name, Options = {}) => { if (ShotDir) await Page.screenshot({ path: Path.join(ShotDir, `${Name}.png`), ...Options }); };
const Server = await StartUiServer();
const Browser = await Chromium.launch(LaunchOptions());
const Page = await Browser.newPage({ viewport: { width: 1600, height: 1000 } });
const Errors = [];
Page.on("pageerror", Error => Errors.push(Error.message));
await Page.route("**/bridge-launch/**", Route => Route.fulfill({ json: { ok: true } }));
await Page.route("**/depth-server/**", Route => Route.fulfill({ json: {} }));
await Page.route("**/session-log/**", Route => Route.fulfill({ json: { ok: true } }));
await Page.route("**/ollama/**", Route => {
  const Url = new URL(Route.request().url());
  if (Url.pathname.endsWith("/tags")) return Route.fulfill({ json: { models: [{ name: "PanelTest", size: 1000 }] } });
  if (Url.pathname.endsWith("/show")) return Route.fulfill({ json: { capabilities: ["vision"] } });
  if (Url.pathname.endsWith("/ps")) return Route.fulfill({ json: { models: [] } });
  return Route.fulfill({ json: { model: "PanelTest", message: { role: "assistant", content: "" }, done: true } });
});
await Page.route("**:8000/**", Route => {
  const Url = new URL(Route.request().url());
  if (Url.pathname === "/ports") return Route.fulfill({ json: [] });
  return Route.fulfill({ json: { ok: false } });
});
await Page.routeWebSocket("**/ws", () => {});
try {
  await Page.addInitScript(() => {
    try {
      localStorage.setItem("SO101.ManualDisconnect", "true");
      localStorage.setItem("SO101.Dashboard.v1.Mode", JSON.stringify("Ai"));
    } catch {}
  });
  await Page.goto(Server.Url, { waitUntil: "domcontentloaded" });
  await Page.locator("canvas[data-cad-ready=true]").waitFor({ timeout: CadReadyMs });
  const Ai = Page.getByRole("button", { name: "AI control mode", exact: true });
  if (await Ai.getAttribute("aria-pressed") !== "true") await Ai.click();
  const Log = Page.getByRole("log", { name: "AI reasoning" });
  await Log.waitFor();
  // Reasoning from both taps: a framework's log-style push and session-event-style push, deduped.
  await Page.evaluate(() => {
    const Api = window.__SO101Reasoning;
    for (let Step = 1; Step <= 14; Step++) Api.Push(`Step ${Step}: the can is ${20 - Step} cm ahead; moving the tip ${Step % 2 ? "left" : "closer"} so the jaws straddle it before closing.`,
      { Source: Step < 8 ? "Qwen" : "Clancy Quick", Task: Step < 8 ? "pick up the can" : "put the can in the basket", Step });
    Api.Push("Step 14: the can is 6 cm ahead; moving the tip closer so the jaws straddle it before closing.", { Source: "Clancy Quick" });
  });
  Assert.equal(await Log.locator(".ai-reasoning-entry").count(), 14, "the repeated step is kept once");
  // Follows the newest.
  const AtBottom = () => Log.evaluate(Element => Element.scrollHeight - Element.scrollTop - Element.clientHeight < 24);
  Assert.ok(await AtBottom(), "the list follows the newest step");
  // Scrolled up: a new step does not pull it down; Latest does.
  await Log.evaluate(Element => { Element.scrollTop = 0; Element.dispatchEvent(new Event("scroll")); });
  await Page.evaluate(() => window.__SO101Reasoning.Push("Step 15: released above the basket.", { Source: "Clancy Quick", Step: 15 }));
  await Page.waitForTimeout(100);
  Assert.equal(await Log.evaluate(Element => Element.scrollTop), 0, "reading earlier steps is not interrupted");
  await Page.getByRole("button", { name: "Latest" }).click();
  Assert.ok(await AtBottom());
  await Shot(Page, "ai-reasoning-left", { clip: { x: 0, y: 0, width: 820, height: 1000 } });

  // Drag the AI Control panel's bottom edge up 200 px: it keeps that height, saved for reload.
  const Section = Page.locator('[data-section="AiControl"]');
  const Handle = Section.locator(":scope > .panel-resize-handle");
  const Before = await Section.boundingBox();
  const Box = await Handle.boundingBox();
  await Page.mouse.move(Box.x + Box.width / 2, Box.y + Box.height / 2);
  await Page.mouse.down();
  await Page.mouse.move(Box.x + Box.width / 2, Box.y + Box.height / 2 - 100, { steps: 4 });
  await Page.mouse.move(Box.x + Box.width / 2, Box.y + Box.height / 2 - 200, { steps: 4 });
  await Page.mouse.up();
  const After = await Section.boundingBox();
  Assert.ok(Math.abs(After.height - (Before.height - 200)) < 12, `AI Control shrank by the drag (${Before.height} -> ${After.height})`);
  Assert.equal(await Section.getAttribute("data-user-height"), "true");
  Assert.ok(await AtBottom(), "a resize keeps the list on the newest step");
  Assert.equal(await Page.getByRole("button", { name: "Latest" }).count(), 0);
  // The side column's width.
  const Side = Page.locator(".ai-side-track > .panel-resize-handle");
  const SideBox = await Side.boundingBox();
  const PositionBefore = await Page.locator('[data-section="CurrentPosition"]').boundingBox();
  await Page.mouse.move(SideBox.x + SideBox.width / 2, SideBox.y + 200);
  await Page.mouse.down();
  await Page.mouse.move(SideBox.x + SideBox.width / 2 - 60, SideBox.y + 200, { steps: 5 });
  await Page.mouse.up();
  const PositionAfter = await Page.locator('[data-section="CurrentPosition"]').boundingBox();
  Assert.ok(PositionAfter.width - PositionBefore.width > 40, `Current Position widened (${PositionBefore.width} -> ${PositionAfter.width})`);
  // Current Position taller by 120.
  const Position = Page.locator('[data-section="CurrentPosition"]');
  const PHandle = await Position.locator(":scope > .panel-resize-handle").boundingBox();
  await Page.mouse.move(PHandle.x + PHandle.width / 2, PHandle.y + 3);
  await Page.mouse.down();
  await Page.mouse.move(PHandle.x + PHandle.width / 2, PHandle.y + 123, { steps: 5 });
  await Page.mouse.up();
  const PositionTall = await Position.boundingBox();
  Assert.ok(PositionTall.height - PositionAfter.height > 100, `Current Position grew (${PositionAfter.height} -> ${PositionTall.height})`);
  await Shot(Page, "resized-panels", { clip: { x: 0, y: 0, width: 900, height: 1000 } });
  // Kept across a reload.
  await Page.reload({ waitUntil: "domcontentloaded" });
  await Page.locator("canvas[data-cad-ready=true]").waitFor({ timeout: CadReadyMs });
  const Reloaded = await Page.locator('[data-section="AiControl"]').boundingBox();
  Assert.ok(Math.abs(Reloaded.height - After.height) < 12, `the height is kept (${After.height} -> ${Reloaded.height})`);
  // Double-click the edge: the fitted height again.
  await Page.locator('[data-section="AiControl"] > .panel-resize-handle').dblclick();
  Assert.equal(await Page.locator('[data-section="AiControl"]').getAttribute("data-user-height"), null);
  // Manual mode: the Joints panel's edge drags too.
  await Page.getByRole("button", { name: "Manual control mode", exact: true }).click();
  const Joints = Page.locator('[data-section="Joints"]');
  const JBefore = await Joints.boundingBox();
  const JHandle = await Joints.locator(":scope > .panel-resize-handle").boundingBox();
  await Page.mouse.move(JHandle.x + JHandle.width / 2, JHandle.y + 3);
  await Page.mouse.down();
  await Page.mouse.move(JHandle.x + JHandle.width / 2, JHandle.y - 150, { steps: 5 });
  await Page.mouse.up();
  const JAfter = await Joints.boundingBox();
  Assert.ok(JBefore.height - JAfter.height > 120, `Joints shrank (${JBefore.height} -> ${JAfter.height})`);
  await Shot(Page, "manual-joints-resized");
  Assert.deepEqual(Errors, []);
  console.log("PASS TestPanelResizeUi");
} finally {
  await Browser.close();
  await Server.Close();
}
