// The 2026-11-21 UX pass: overlays never cover the Emergency stop, Space is Stop and hold (never while typing, never a
// repeated button press), offline and tripped states disable the move buttons (never the stops), stable key labels,
// unclipped readouts, tooltips that hide on click and never stick, the tab order and the AI card's action line.
// Safe: this checkout's own Vite on 5191-5199 (UiTestLib), every live port closed, the bridge socket and Ollama faked,
// SO101.ManualDisconnect set before the first navigation. Nothing reaches an arm or a camera.
import { chromium as Chromium } from "playwright";
import { CadReadyMs, LaunchOptions, StartUiServer, BackendPython } from "./UiTestLib.mjs";
import { execFileSync as Execute } from "node:child_process";
import { fileURLToPath as FilePath } from "node:url";
import Path from "node:path";
import Assert from "node:assert/strict";

const Root = Path.dirname(FilePath(import.meta.url)), Backend = Path.resolve(Root, "../back end");
const BaseState = () => JSON.parse(Execute(BackendPython(), ["-c", "import json, bridge_server; print(json.dumps(bridge_server.BridgeController().state_snapshot()))"],
  { cwd: Backend, encoding: "utf8", env: { ...process.env, SO101_DEPTH_CAMERA: "0", SO101_RECORDER: "0" } }));
const Snapshot = BaseState();
const Connected = () => {
  const State = structuredClone(Snapshot);
  Object.assign(State, { arm_connected: true, torque: true, port: "FAKE", motion_fault: null, motion_epoch: 5, motion_route: null });
  for (const Joint of Object.values(State.servos)) Joint.moving = false;
  return State;
};

const Server = await StartUiServer();
const Browser = await Chromium.launch(LaunchOptions({ args: ["--use-fake-ui-for-media-stream", "--use-fake-device-for-media-stream"] }));
let Passed = 0, Failed = 0;
async function Test(Name, Body) {
  try { await Body(); Passed += 1; console.log(`ok - ${Name}`); }
  catch (Error) { Failed += 1; console.log(`not ok - ${Name}\n  ${String(Error?.stack ?? Error).split("\n").slice(0, 6).join("\n  ")}`); }
}

/** The app at a size, with a fake bridge (Ctl.State sent every 150 ms; Ctl.Sent collects what the page sent) and a fake
 *  Ollama (Ctl.Reply(body) answers chat). */
async function Open({ Width = 1600, Height = 1000, Ctl = { State: Connected() }, Socket = true } = {}) {
  const Context = await Browser.newContext({ viewport: { width: Width, height: Height }, permissions: ["camera"] });
  const Page = await Context.newPage();
  Ctl.Errors = []; Ctl.Sent = []; Ctl.Posts = [];
  Page.on("pageerror", Error => Ctl.Errors.push(Error.message));
  await Page.addInitScript(() => { localStorage.setItem("SO101.ManualDisconnect", "true"); });
  await Page.route("**/session-log/**", Route => Route.fulfill({ json: { ok: true } }));
  await Page.route("**/bridge-launch/**", Route => Route.fulfill({ json: { ok: true } }));
  await Page.route("**/depth-server/**", Route => Route.fulfill({ json: {} }));
  await Page.route("**/LocalDisplayPreferences.json", Route => Route.fulfill({ json: {} }));
  await Page.route("**/ollama/**", async Route => {
    const Url = new URL(Route.request().url());
    if (Url.pathname.endsWith("/tags")) return Route.fulfill({ json: { models: [{ name: "qwen2.5vl:7b", size: 6000000000 }] } });
    if (Url.pathname.endsWith("/show")) return Route.fulfill({ json: { capabilities: ["vision"] } });
    if (Url.pathname.endsWith("/ps")) return Route.fulfill({ json: { models: [{ name: "qwen2.5vl:7b", context_length: 32768 }] } });
    if (!Url.pathname.endsWith("/api/chat")) return Route.fulfill({ json: { data: [{ id: "qwen2.5vl:7b" }] } });
    const Body = Route.request().postDataJSON();
    if (!Body.messages?.length) return Route.fulfill({ json: { model: Body.model, message: { role: "assistant", content: "" }, done: true, done_reason: "load" } });
    const Out = Ctl.Reply ? await Ctl.Reply(Body) : { response_to_user: "Nothing to do.", task_status: "done", motion_proposal: null };
    return Route.fulfill({ json: { model: Body.model, message: { role: "assistant", content: JSON.stringify(Out) }, done: true, done_reason: "stop",
      prompt_eval_count: 1200, eval_count: 340 } }).catch(() => {});
  });
  await Page.route("**:8000/**", Route => {
    const Url = new URL(Route.request().url());
    if (Route.request().method() !== "GET") Ctl.Posts.push({ Path: Url.pathname, Body: Route.request().postData() });
    if (Url.pathname === "/ports") return Route.fulfill({ json: ["FAKE"] });
    if (Url.pathname === "/ik/preview") return Route.fulfill({ json: { ok: false } });
    return Route.fulfill({ json: { ok: true, calibrated: true, points: [], point_count: 8, min_points: 4, rms_cm: 0.42, mode: "auto", has_intrinsics: true, recommended_points: 6 } });
  });
  const Timers = new Set();
  if (Socket) await Page.routeWebSocket("**/ws", Ws => {
    Ws.send(JSON.stringify(Ctl.State));
    const Timer = setInterval(() => Ws.send(JSON.stringify(Ctl.State)), 150); Timers.add(Timer);
    Ws.onClose(() => { clearInterval(Timer); Timers.delete(Timer); });
    Ws.onMessage(Message => { try { Ctl.Sent.push(JSON.parse(String(Message))); } catch { Ctl.Sent.push(String(Message)); }
      Ws.send(JSON.stringify({ type: "status", ok: true, text: "OK" })); });
  });
  else await Page.routeWebSocket("**/ws", Ws => Ws.close());
  await Page.goto(Server.Url, { waitUntil: "domcontentloaded" });
  await Page.locator("canvas[data-cad-ready=true]").waitFor({ timeout: CadReadyMs });
  await Page.evaluate(() => document.fonts.ready);
  await Page.waitForTimeout(900);
  return { Page, Ctl, Close: async () => { Timers.forEach(clearInterval); await Context.close(); } };
}
const Stops = Ctl => Ctl.Sent.filter(Message => Message?.type === "stop_motion").length + Ctl.Posts.filter(Post => /stop_motion/.test(Post.Body ?? "")).length;
const WaitFor = async (Check, What, Ms = 8000) => { const End = Date.now() + Ms; while (Date.now() < End) { if (await Check()) return; await new Promise(R => setTimeout(R, 100)); } throw new Error(`timed out: ${What}`); };
/** The top-bar Emergency stop is the element under its own centre and Playwright could click it (trial: no click). */
async function EStopReachable(Page, What) {
  const EStop = Page.locator(".topbar-emergency");
  const Hit = await EStop.evaluate(Element => { const Box = Element.getBoundingClientRect(); const Top = document.elementFromPoint(Box.left + Box.width / 2, Box.top + Box.height / 2);
    return Boolean(Top && Element.contains(Top)); });
  Assert.ok(Hit, `${What}: the Emergency stop is covered`);
  await EStop.click({ trial: true, timeout: 3000 });
  Assert.equal(await EStop.isEnabled(), true, `${What}: the Emergency stop is enabled`);
}

try {
  await Test("no routine notices at load; overlays never cover the Emergency stop; the Live view stays under Settings and calibration", async () => {
    const { Page, Ctl, Close } = await Open();
    try {
      const Notices = await Page.locator(".hud-notice p").allInnerTexts();
      Assert.deepEqual(Notices.filter(Text => /connected|ready|Standalone|FastAPI/i.test(Text)), [], Notices.join(" | "));
      await EStopReachable(Page, "idle");
      await Page.getByRole("button", { name: "Settings", exact: true }).click();
      await Page.locator(".settings-panel").waitFor();
      await EStopReachable(Page, "Settings open");
      const Z = await Page.evaluate(() => ({ Camera: Number(getComputedStyle(document.querySelector(".camera-window-layer")).zIndex),
        Settings: Number(getComputedStyle(document.querySelector(".settings-panel")).zIndex) }));
      Assert.ok(Z.Camera < Z.Settings, `the Live view (${Z.Camera}) is under Settings (${Z.Settings})`);
      await Page.getByRole("button", { name: "Calibrate camera", exact: true }).click();
      await Page.locator(".cal-panel").waitFor();
      await EStopReachable(Page, "calibration open");
      const Cal = await Page.evaluate(() => ({ Camera: Number(getComputedStyle(document.querySelector(".camera-window-layer")).zIndex),
        Overlay: Number(getComputedStyle(document.querySelector(".cal-overlay")).zIndex), Top: document.querySelector(".cal-overlay").getBoundingClientRect().top }));
      Assert.ok(Cal.Camera < Cal.Overlay, "the Live view is under the calibration panel");
      Assert.ok(Cal.Top >= 56, "the calibration overlay starts under the top bar");
      // The calibration panel fits 1280 x 720, one method at a time, each with an Emergency stop.
      await Page.setViewportSize({ width: 1280, height: 720 }); await Page.waitForTimeout(400);
      for (const Method of ["Automatic", "Semi-automatic", "Manual"]) {
        await Page.getByRole("tab", { name: Method, exact: true }).click(); await Page.waitForTimeout(250);
        const Fit = await Page.evaluate(() => { const Panel = document.querySelector(".cal-panel"); const Box = Panel.getBoundingClientRect();
          return { Scroll: Panel.scrollHeight - Panel.clientHeight, Bottom: Box.bottom, Height: innerHeight }; });
        Assert.ok(Fit.Scroll <= 1 && Fit.Bottom <= Fit.Height, `${Method}: the calibration panel fits 1280x720 (${JSON.stringify(Fit)})`);
        Assert.equal(await Page.locator(".cal-panel .emergency-button").count(), 1, `${Method}: one in-panel Emergency stop`);
        await EStopReachable(Page, `calibration ${Method} at 1280x720`);
      }
      await Page.getByRole("tab", { name: "Automatic", exact: true }).click();
      await Page.setViewportSize({ width: 1600, height: 1000 });
      await Page.locator(".cal-header button").click();
      await Page.getByRole("button", { name: "Full screen live view", exact: true }).click(); await Page.waitForTimeout(400);
      await EStopReachable(Page, "Live view expanded");
      await Page.getByRole("button", { name: "Exit full screen live view", exact: true }).click();
      // The semi-automatic stage (opened only by a run) starts under the top bar too.
      const Stage = await Page.evaluate(() => [...document.styleSheets].flatMap(Sheet => { try { return [...Sheet.cssRules]; } catch { return []; } })
        .find(Rule => Rule.selectorText === ".semical-stage")?.style.top);
      Assert.equal(Stage, "56px");
      Assert.equal(Stops(Ctl), 0, "nothing was stopped by the checks");
      Assert.deepEqual(Ctl.Errors, []);
    } finally { await Close(); }
  });

  await Test("Space is Stop and hold: idle, over a mouse-clicked button, a keyboard-focused button, Settings and calibration; never while typing", async () => {
    const { Page, Ctl, Close } = await Open();
    try {
      await Page.mouse.click(5, 990); // the mode rail's empty foot: nothing focused
      let Before = Stops(Ctl);
      await Page.keyboard.press("Space");
      await WaitFor(() => Stops(Ctl) === Before + 1, "Space with nothing focused");

      // A button clicked with the mouse keeps focus; Space stops instead of pressing it again.
      const Toggle = Page.getByRole("button", { name: "Minimize Current Position", exact: true });
      await Toggle.click();
      const Restore = Page.getByRole("button", { name: "Restore Current Position", exact: true });
      Assert.equal(await Restore.getAttribute("aria-expanded"), "false");
      Before = Stops(Ctl);
      await Page.keyboard.press("Space");
      await WaitFor(() => Stops(Ctl) === Before + 1, "Space over a mouse-focused button");
      await Page.waitForTimeout(300);
      Assert.equal(await Restore.getAttribute("aria-expanded"), "false", "Space did not press the focused button again");
      await Restore.click();

      // A move button clicked with the mouse lets go of focus, and Space never presses it again. Home, against the fake
      // bridge (its go_home goes to this test's socket only: every live port is closed).
      const Homes = () => Ctl.Sent.filter(Message => Message?.type === "go_home").length;
      const Home = Page.getByRole("button", { name: "Home", exact: true });
      Assert.equal(await Home.isEnabled(), true);
      await Home.click();
      await WaitFor(() => Homes() === 1, "the one go_home of the click");
      await Page.waitForTimeout(200);
      Assert.equal(await Page.evaluate(() => document.activeElement?.closest("[data-move-button]") ? "move button" : "elsewhere"), "elsewhere", "Home let go of focus");
      Before = Stops(Ctl);
      await Page.keyboard.press("Space");
      await WaitFor(() => Stops(Ctl) === Before + 1, "Space after clicking Home");
      // Even with focus put back on it (a keyboard user's Tab), Space stops and never presses Home.
      await Home.focus();
      await Page.keyboard.press("Space");
      await WaitFor(() => Stops(Ctl) === Before + 2, "Space with Home focused");
      await Page.waitForTimeout(400);
      Assert.equal(Homes(), 1, "Space never sends Home again");
      for (const Name of ["Send", "Home", "Set Home", "Stop and hold"]) Assert.equal(await Page.getByRole("button", { name: Name, exact: true }).evaluate(Element => Element.hasAttribute("data-move-button")), Name !== "Stop and hold", `${Name}: move button mark`);

      // A keyboard-focused button: Space stops; the button is not activated (keyup swallowed too).
      await Page.mouse.click(5, 990);
      await Page.keyboard.press("Tab");
      const Focused = await Page.evaluate(() => document.activeElement?.getAttribute("aria-label") ?? document.activeElement?.textContent?.trim());
      Before = Stops(Ctl);
      await Page.keyboard.press("Space");
      await WaitFor(() => Stops(Ctl) === Before + 1, `Space on keyboard-focused ${Focused}`);

      // Settings open, and the calibration panel open.
      await Page.getByRole("button", { name: "Settings", exact: true }).click();
      await Page.locator(".settings-panel").waitFor();
      Before = Stops(Ctl);
      await Page.keyboard.press("Space");
      await WaitFor(() => Stops(Ctl) === Before + 1, "Space with Settings open");
      Assert.equal(await Page.locator(".settings-panel").count(), 1, "Settings stays open");
      await Page.getByRole("button", { name: "Calibrate camera", exact: true }).click();
      await Page.locator(".cal-panel").waitFor();
      Before = Stops(Ctl);
      await Page.keyboard.press("Space");
      await WaitFor(() => Stops(Ctl) === Before + 1, "Space with the calibration panel open");
      await Page.locator(".cal-header button").click();

      // Typing: an input, a textarea and a contenteditable each get their space; nothing stops.
      await Page.getByRole("button", { name: "AI control mode", exact: true }).click();
      const Task = Page.getByPlaceholder("Describe a task or movement");
      await Task.click();
      Before = Stops(Ctl);
      await Page.keyboard.type("pick up");
      Assert.equal(await Task.inputValue(), "pick up");
      await Page.evaluate(() => {
        const Area = document.createElement("textarea"); Area.id = "ux-test-area"; document.body.append(Area);
        const Editable = document.createElement("div"); Editable.id = "ux-test-edit"; Editable.contentEditable = "true"; document.body.append(Editable);
      });
      await Page.locator("#ux-test-area").focus(); await Page.keyboard.type("a b");
      Assert.equal(await Page.locator("#ux-test-area").inputValue(), "a b");
      await Page.locator("#ux-test-edit").focus(); await Page.keyboard.type("c d");
      Assert.equal((await Page.locator("#ux-test-edit").innerText()).replace(/ /g, " "), "c d");
      const Target = Page.getByRole("button", { name: "Manual control mode", exact: true });
      await Target.click();
      await Page.getByLabel("Target X").focus(); await Page.keyboard.press("Space");
      await Page.waitForTimeout(400);
      Assert.equal(Stops(Ctl), Before, "typing never stops the arm");
      Assert.deepEqual(Ctl.Errors, []);
    } finally { await Close(); }
  });

  await Test("offline and tripped: move buttons disabled with the reason in a tooltip, readouts dimmed, both stops always enabled", async () => {
    const State = Connected(); Object.assign(State, { arm_connected: false, torque: false, port: "" });
    const { Page, Ctl, Close } = await Open({ Ctl: { State } });
    try {
      for (const Name of ["Send", "Home", "Set Home"]) Assert.equal(await Page.getByRole("button", { name: Name, exact: true }).isDisabled(), true, `${Name} disabled offline`);
      const Guide = Page.locator(".hand-guide-button");
      if (await Guide.count()) Assert.equal(await Guide.isDisabled(), true, "Hand guide disabled offline");
      Assert.equal(await Page.locator(".stop-hold").isEnabled(), true);
      Assert.equal(await Page.locator(".topbar-emergency").isEnabled(), true);
      Assert.equal(await Page.evaluate(() => getComputedStyle(document.querySelector(".stop-hold")).opacity), "1");
      for (const Section of ["Joints", "CurrentPosition"]) Assert.equal(await Page.locator(`[data-section=${Section}]`).getAttribute("data-stale"), "true", `${Section} dimmed`);
      // The reason shows on hover, though the button is disabled.
      await Page.getByRole("button", { name: "Home", exact: true }).hover();
      await WaitFor(() => Page.locator(".button-tip").evaluate(Element => Element.matches(":popover-open")), "Home's tooltip while disabled");
      Assert.match(await Page.locator(".button-tip").textContent(), /^Connect the arm to move it\./);
      // Tripped: connected, but motor protection stopped the arm.
      Object.assign(Ctl.State, Connected());
      Ctl.State.protection = { ...(Ctl.State.protection ?? {}), trip: { reason: "elbow_flex stalled for 2.0 s at 58 C while holding; torque released so the arm can coast", coast_confirmed: true, at_s: 12 } };
      await WaitFor(async () => (await Page.locator("[data-section=Joints]").getAttribute("data-stale")) === null, "back online");
      await WaitFor(() => Page.getByRole("button", { name: "Home", exact: true }).isDisabled(), "Home disabled by the trip");
      Assert.equal(await Page.getByRole("button", { name: "Send", exact: true }).isDisabled(), true, "Send disabled by the trip");
      Assert.match(await Page.getByRole("button", { name: "Set Home", exact: true }).getAttribute("data-tip"), /^Motor protection stopped the arm/);
      Assert.equal(await Page.locator(".stop-hold").isEnabled(), true);
      Assert.equal(await Page.locator(".topbar-emergency").isEnabled(), true);
      Assert.equal(Stops(Ctl), 0);
      Assert.deepEqual(Ctl.Errors, []);
    } finally { await Close(); }
  });

  await Test("same key labels at every width; Target fields and the Wrist tile never clip", async () => {
    const { Page, Ctl, Close } = await Open();
    try {
      const Keys = () => Page.evaluate(() => [...document.querySelectorAll(".dashboard-layout .button-grid .action-button")].filter(Button => Button.getClientRects().length).map(Button => {
        const Code = Button.querySelector(".hud-code");
        return { Text: `${Code && getComputedStyle(Code).display !== "none" ? getComputedStyle(Code, "::before").content.replace(/"/g, "") + " " : ""}${Button.querySelector("span")?.textContent}`,
          Upper: getComputedStyle(Button).textTransform, Clipped: Button.scrollWidth > Button.clientWidth + 1 };
      }));
      const Clipped = () => Page.evaluate(() => [...document.querySelectorAll(".target-grid input, .wide-field input[type=number], .current-position-panel .position-tile strong")]
        .filter(Element => Element.getClientRects().length && Element.scrollWidth > Element.clientWidth + 1).map(Element => Element.getAttribute("aria-label") ?? Element.textContent));
      let First = null;
      for (const [Width, Height] of [[1600, 1000], [1280, 720], [960, 800]]) {
        await Page.setViewportSize({ width: Width, height: Height }); await Page.waitForTimeout(500);
        const Now = await Keys();
        Assert.ok(Now.length >= 5, `${Width}: ${Now.length} keys`);
        Assert.deepEqual(Now.filter(Key => Key.Clipped), [], `${Width}: no key is clipped`);
        if (First) Assert.deepEqual(Now.map(Key => [Key.Text, Key.Upper]), First, `${Width}x${Height}: the same labels as at 1600x1000`);
        else { First = Now.map(Key => [Key.Text, Key.Upper]); Assert.ok(First.some(([Text]) => Text === "EXEC Send"), JSON.stringify(First)); }
        Assert.deepEqual(await Clipped(), [], `${Width}x${Height}: no clipped Target field or position tile`);
      }
      await Page.setViewportSize({ width: 1600, height: 1000 });
      await Page.getByRole("button", { name: "AI control mode", exact: true }).click(); await Page.waitForTimeout(800);
      Assert.deepEqual(await Clipped(), [], "AI mode at 1600x1000: the Wrist tile shows its whole value");
      Assert.deepEqual(Ctl.Errors, []);
    } finally { await Close(); }
  });

  await Test("tooltips: a short delay, hidden by a click, never stuck; Stop and hold shows its key; the tab order starts in the top bar", async () => {
    const { Page, Ctl, Close } = await Open();
    try {
      const Tip = Page.locator(".button-tip"), Shown = () => Tip.evaluate(Element => Element.matches(":popover-open"));
      const Toggle = Page.getByRole("button", { name: "Minimize Motion", exact: true });
      await Toggle.hover(); await Page.waitForTimeout(150);
      Assert.equal(await Shown(), false, "not at once");
      await WaitFor(Shown, "the tip after the delay", 2000);
      await Page.mouse.down(); await Page.mouse.up();
      await Page.waitForTimeout(100);
      Assert.equal(await Shown(), false, "a click hides it");
      await Page.waitForTimeout(900);
      Assert.equal(await Shown(), false, "and it does not come back while the pointer stays");
      // A clicked button disabled and enabled again under the resting pointer (Send to AI while the AI works): still quiet.
      const Restored = Page.getByRole("button", { name: "Restore Motion", exact: true });
      await Restored.evaluate(Element => { Element.disabled = true; });
      await Page.waitForTimeout(300);
      await Restored.evaluate(Element => { Element.disabled = false; });
      await Page.waitForTimeout(1000);
      Assert.equal(await Shown(), false, "no tip comes up on its own after a click");
      await Page.getByRole("button", { name: "Restore Motion", exact: true }).click();
      // Not stuck: the button moves away from under a still pointer; the tip goes.
      const Home = Page.getByRole("button", { name: "Home", exact: true });
      await Page.mouse.move(5, 500); await Home.hover();
      await WaitFor(Shown, "Home's tip");
      await Home.evaluate(Element => { Element.style.transform = "translateY(-400px)"; });
      await WaitFor(async () => !(await Shown()), "the tip leaves with its button", 1500);
      await Home.evaluate(Element => { Element.style.transform = ""; });
      // Stop and hold's keycap: only on hover or keyboard focus.
      const Key = () => Page.locator(".stop-hold").evaluate(Element => { const Style = getComputedStyle(Element, "::after"); return Style.display === "none" ? null : Style.content; });
      await Page.mouse.move(5, 500);
      Assert.equal(await Key(), null);
      await Page.locator(".stop-hold").hover();
      Assert.match(await Key(), /^"Space"/, "the keycap reads Space (with empty alt text, so the name stays Stop and hold)");
      Assert.equal(await Page.getByRole("button", { name: "Stop and hold", exact: true }).count(), 1, "the keycap is not part of the button's name");
      Assert.equal(await Page.locator(".stop-hold").getAttribute("aria-keyshortcuts"), "Space");
      await Page.mouse.move(5, 500);
      // Tab order from a fresh page: the top bar, the mode rail, then the panels, then the 3D view; the ring is visible.
      await Page.reload({ waitUntil: "domcontentloaded" });
      await Page.locator("canvas[data-cad-ready=true]").waitFor({ timeout: CadReadyMs });
      const Areas = [];
      for (let Index = 0; Index < 40; Index += 1) {
        await Page.keyboard.press("Tab");
        Areas.push(await Page.evaluate(() => { const Element = document.activeElement; const Style = getComputedStyle(Element);
          return { Area: Element.closest(".topbar") ? "top" : Element.closest(".mode-rail") ? "rail" : Element.closest(".slider-column") ? "joints"
            : Element.closest(".control-column") ? "controls" : Element.closest(".scene-column") ? "scene" : "other",
            Name: Element.getAttribute("aria-label") ?? Element.className, Range: Element.matches("input[type=range]"),
            Ring: Style.outlineStyle !== "none" && parseFloat(Style.outlineWidth) > 0 || Style.boxShadow !== "none" }; }));
      }
      Assert.equal(Areas[0].Area, "top", JSON.stringify(Areas.map(Item => Item.Area)));
      const Order = Areas.map(Item => Item.Area).filter((Area, Index, All) => Area !== "other" && All.indexOf(Area) === Index);
      Assert.deepEqual(Order.slice(0, 4), ["top", "rail", "joints", "controls"], JSON.stringify(Areas.map(Item => Item.Area)));
      // A slider's ring is on its thumb (the theme's :focus-visible::-webkit-slider-thumb glow), not the element.
      Assert.deepEqual(Areas.filter(Item => !Item.Ring && !Item.Range), [], "every focus stop shows a ring");
      Assert.equal(Stops(Ctl), 0);
      Assert.deepEqual(Ctl.Errors, []);
    } finally { await Close(); }
  });

  await Test("AI card: the action line with Clancy, said once; no raw JSON; one message for a block; the Live view off the AI column", async () => {
    const Ctl = { State: Connected() };
    const Queue = []; let Hold = null;
    Ctl.Reply = async () => { if (Hold) await Hold; return Queue.shift() ?? { response_to_user: "Nothing to do.", task_status: "done", motion_proposal: null }; };
    const { Page, Close } = await Open({ Ctl });
    try {
      await Page.getByRole("button", { name: "AI control mode", exact: true }).click(); await Page.waitForTimeout(1200);
      const Camera = await Page.locator(".camera-window").boundingBox(), Column = await Page.locator(".control-column").boundingBox();
      Assert.ok(Camera.x >= Column.x + Column.width - 1, `the Live view (${JSON.stringify(Camera)}) stays off the AI column (${JSON.stringify(Column)})`);
      const Submit = async Text => { await Page.getByPlaceholder("Describe a task or movement").fill(Text); await Page.getByRole("button", { name: "Send to AI", exact: true }).click(); };
      // A plain answer comes back as JSON (as Qwen can): the reply shows its words only, and no notice repeats it.
      Queue.push({ action_line: "Looking at the table", response_to_user: "I can see a red wrapper on the left of the table and a blue cup behind it.", task_status: "done", motion_proposal: null });
      await Submit("what do you see?");
      await WaitFor(async () => /red wrapper/.test(await Page.locator(".ai-panel").innerText()), "the answer");
      const Panel = await Page.locator(".ai-panel").innerText();
      Assert.doesNotMatch(Panel, /\{"|response_to_user/, "no raw JSON in the AI card");
      Assert.doesNotMatch(Panel, /\braw \d+/, "no raw servo steps in the AI card");
      const Notices = await Page.locator(".hud-notice p").allInnerTexts();
      Assert.deepEqual(Notices.filter(Text => /^AI:|red wrapper|\{"/.test(Text)), [], Notices.join(" | "));
      // The whole reply, opened over the workspace: its dimming never covers the Emergency stop.
      await Page.locator(".ai-reply-full").evaluate(Element => Element.showPopover());
      await EStopReachable(Page, "the full AI reply open");
      await Page.locator(".ai-reply-full").evaluate(Element => Element.hidePopover());
      // A move: Clancy says what it is doing in one line, and the reply box does not say it again.
      Queue.push({ action_line: "Lifting the gripper clear of the cup", response_to_user: "Raising the tip 3 cm so the jaws clear the cup.", task_status: "continue",
        motion_proposal: { move_delta_cm: { left: 0, farther: 0, up: 3 } } });
      await Submit("move up 3 cm");
      await Page.getByRole("button", { name: "Block", exact: true }).waitFor({ timeout: 30000 });
      const Line = Page.locator(".ai-companion p[data-action]");
      Assert.equal(await Line.textContent(), "Lifting the gripper clear of the cup");
      Assert.equal(await Page.locator(".ai-companion strong").textContent(), "A move to review");
      const Said = (await Page.locator(".ai-panel").innerText()).split("Lifting the gripper clear of the cup").length - 1;
      Assert.equal(Said, 1, "the action line is said once in the AI card");
      // Block: one message, no notice.
      const NoticesBefore = await Page.locator(".hud-notice p").allInnerTexts();
      await Page.getByRole("button", { name: "Block", exact: true }).click();
      await Page.waitForTimeout(800);
      const NewNotices = (await Page.locator(".hud-notice p").allInnerTexts()).filter(Text => !NoticesBefore.includes(Text));
      Assert.deepEqual(NewNotices.filter(Text => /block|stopped/i.test(Text)), [], NewNotices.join(" | "));
      // A reply that is only its action line: the reply box shows it, and Clancy's line does not say it again.
      Queue.push({ action_line: "A cup on the desk", response_to_user: "A cup on the desk.", task_status: "done", motion_proposal: null });
      await Submit("what is there?");
      await Page.locator(".ai-reply").filter({ hasText: "A cup on the desk." }).waitFor({ timeout: 30000 });
      Assert.equal((await Page.locator(".ai-panel").innerText()).split("A cup on the desk").length - 1, 1, "the one-line reply is said once");
      // No action_line: the first clause of the reply, at most 60 characters.
      Queue.push({ response_to_user: "Opening the gripper first, then raising the tip 3 cm straight up so the jaws clear the eraser and the cup beside it.",
        task_status: "continue", motion_proposal: { move_delta_cm: { left: 0, farther: 0, up: 3 }, gripper_before: 0.8 } });
      await Submit("open the gripper and move up 3 cm");
      await Page.locator(".ai-companion p[data-action]").waitFor({ timeout: 30000 });
      const Fallback = await Page.locator(".ai-companion p[data-action]").textContent();
      Assert.ok(Fallback.length <= 60 && /^Opening the gripper first/.test(Fallback), Fallback);
      Assert.doesNotMatch(await Page.locator(".ai-panel").innerText(), /\braw \d+/, "no raw servo steps in the chained steps");
      // Approve focused (put there by focus(), never clicked): Space is Stop and hold, not an approval.
      const Approve = Page.getByRole("button", { name: "Approve", exact: true });
      Assert.equal(await Approve.evaluate(Element => Element.hasAttribute("data-move-button")), true);
      await Approve.focus();
      await Page.keyboard.press("Space");
      await WaitFor(() => Stops(Ctl) === 1, "Space with Approve focused");
      await WaitFor(async () => !(await Approve.count()), "the proposal ends with Stop and hold");
      Assert.equal(Ctl.Sent.filter(Message => Message?.type && Message.type !== "stop_motion" && /ik|move/.test(Message.type)).length, 0, "nothing was approved or moved");
      Assert.deepEqual(Ctl.Errors, []);
    } finally { await Close(); }
  });
} finally {
  await Browser.close(); await Server.Close();
}
console.log(`\n${Passed} passed, ${Failed} failed`);
process.exit(Failed ? 1 : 0);
