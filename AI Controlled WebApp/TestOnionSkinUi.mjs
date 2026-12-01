// Onion skin: the Live view's ghost button draws the reference frame (public/onion/kitkat-drop.jpg) over the live
// picture in the same box with the same fit, at 40% by default; the slider sets its opacity, Diff switches it to a
// difference blend, and all three survive a reload. Bridge and camera are faked; it serves this checkout on
// 5191-5199 (UiTestLib.mjs).
import { chromium as Chromium } from "playwright";
import { LaunchOptions, StartUiServer, BackendPython } from "./UiTestLib.mjs";
import { execFileSync as Execute } from "node:child_process";
import { fileURLToPath as FilePath } from "node:url";
import Path from "node:path";
import Assert from "node:assert/strict";
const Root = Path.dirname(FilePath(import.meta.url)), Backend = Path.resolve(Root, "../back end");
const Python = BackendPython();
const State = JSON.parse(Execute(Python, ["-c", "import json, bridge_server; print(json.dumps(bridge_server.BridgeController().state_snapshot()))"], { cwd: Backend, encoding: "utf8" }));
State.arm_connected = true; State.torque = true; State.port = "FAKE";
const Jpeg = Buffer.from(Execute(Python, ["-c", `import base64, cv2, numpy as np
print(base64.b64encode(cv2.imencode('.jpg', np.full((720, 1280, 3), 255, np.uint8))[1]).decode())`], { encoding: "utf8" }).trim(), "base64");

const Server = await StartUiServer();
const Browser = await Chromium.launch(LaunchOptions());
const Page = await Browser.newPage({ viewport: { width: 1600, height: 1000 } });
const Errors = [];
Page.on("pageerror", Error => Errors.push(Error.message));
await Page.addInitScript(() => {
  if (sessionStorage.getItem("Placed")) return;
  localStorage.setItem("SO101.ViewSettings.v1", JSON.stringify({ CameraSource: "Depth", DepthOverlay: false }));
  localStorage.setItem("SO101.CameraWindow.v1", JSON.stringify({ X: 600, Y: 300, Width: 480, Height: 360 }));
  localStorage.removeItem("SO101.OnionSkin.v1"); sessionStorage.setItem("Placed", "1");
});
await Page.route("**/bridge-launch/**", Route => Route.fulfill({ json: { ok: true } }));
await Page.route("**/ollama/**", Route => Route.fulfill({ json: { models: [] } }));
await Page.route("**/depth-server/**", Route => Route.fulfill({ json: {} }));
await Page.route("**:8000/**", Route => {
  const Url = new URL(Route.request().url()), After = Number(Url.searchParams.get("after") ?? 0);
  if (Url.pathname === "/ports") return Route.fulfill({ json: [] });
  if (Url.pathname === "/depthcam/status") return Route.fulfill({ json: { ok: true, available: true, running: true, seq: 1, fps: 30, calibrated: false, version: "orbbec-v2" } });
  if (Url.pathname === "/depthcam/frame.jpg") return After >= 1 ? Route.fulfill({ status: 204 })
    : Route.fulfill({ body: Jpeg, contentType: "image/jpeg", headers: { "X-Frame-Seq": "1" } });
  return Route.fulfill({ json: { ok: true, calibrated: false, points: [] } });
});
const Timers = new Set();
await Page.routeWebSocket("**/ws", Connected => {
  Connected.send(JSON.stringify(State));
  const Timer = setInterval(() => Connected.send(JSON.stringify(State)), 100); Timers.add(Timer);
  Connected.onClose(() => { clearInterval(Timer); Timers.delete(Timer); });
});

const Read = () => Page.evaluate(() => {
  const Frame = document.querySelector(".camera-window .video-frame"), Video = Frame.querySelector("video"), Image = Frame.querySelector("img.onion-skin");
  if (!Image) return null;
  const Box = Element => { const Rect = Element.getBoundingClientRect(); return [Rect.x, Rect.y, Rect.width, Rect.height].map(Value => Math.round(Value)); };
  const Style = getComputedStyle(Image);
  return { Opacity: Number(Style.opacity), Blend: Style.mixBlendMode, Fit: Style.objectFit, VideoFit: getComputedStyle(Video).objectFit,
    Box: Box(Image), VideoBox: Box(Video), Natural: [Image.naturalWidth, Image.naturalHeight], Complete: Image.complete };
});
const Toggle = Page.locator(".camera-window").getByRole("button", { name: "Onion skin", exact: true });

try {
  await Page.goto(Server.Url, { waitUntil: "domcontentloaded" });
  await Page.waitForFunction(() => document.querySelector(".camera-window video")?.videoWidth === 1280, null, { timeout: 15000 });
  Assert.equal(await Toggle.getAttribute("aria-pressed"), "false");
  Assert.equal(await Read(), null, "the onion skin starts off");

  await Toggle.click();
  await Page.waitForFunction(() => document.querySelector("img.onion-skin")?.naturalWidth > 0, null, { timeout: 10000 });
  let Seen = await Read();
  Assert.equal(await Toggle.getAttribute("aria-pressed"), "true");
  Assert.deepEqual(Seen.Natural, [1280, 720], JSON.stringify(Seen));
  Assert.equal(Seen.Opacity, 0.4); Assert.equal(Seen.Blend, "normal");
  Assert.equal(Seen.Fit, Seen.VideoFit, JSON.stringify(Seen)); Assert.deepEqual(Seen.Box, Seen.VideoBox, JSON.stringify(Seen));

  await Page.getByRole("slider", { name: "Onion skin opacity" }).fill("75");
  Seen = await Read(); Assert.equal(Seen.Opacity, 0.75);
  await Page.getByRole("button", { name: "Onion skin difference" }).click();
  Seen = await Read(); Assert.equal(Seen.Blend, "difference");

  // The choices survive a reload.
  await Page.reload({ waitUntil: "domcontentloaded" });
  await Page.waitForFunction(() => document.querySelector("img.onion-skin")?.naturalWidth > 0, null, { timeout: 15000 });
  Seen = await Read(); Assert.equal(Seen.Opacity, 0.75); Assert.equal(Seen.Blend, "difference");
  Assert.equal(await Page.getByRole("button", { name: "Onion skin difference" }).getAttribute("aria-pressed"), "true");

  // Full screen keeps it on the video's box.
  await Page.getByRole("button", { name: "Full screen live view", exact: true }).click(); await Page.waitForTimeout(400);
  Seen = await Read(); Assert.deepEqual(Seen.Box, Seen.VideoBox, JSON.stringify(Seen));
  await Page.getByRole("button", { name: "Exit full screen live view", exact: true }).click(); await Page.waitForTimeout(300);

  await Toggle.click();
  Assert.equal(await Read(), null, "off hides it");
  Assert.equal(await Page.evaluate(() => JSON.parse(localStorage.getItem("SO101.OnionSkin.v1")).On), false);
  Assert.deepEqual(Errors, []);
  console.log("PASS: the onion skin overlays the reference frame on the live view's box at 40%, follows the slider and Diff, survives a reload and full screen, and turns off.");
} finally {
  Timers.forEach(clearInterval);
  await Browser.close(); await Server.Close();
}
