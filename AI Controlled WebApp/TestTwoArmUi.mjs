import { chromium as Chromium } from "playwright";
import { CadReadyMs, LaunchOptions, StartUiServer, BackendPython } from "./UiTestLib.mjs";
import { execFileSync as Execute } from "node:child_process";
import { fileURLToPath as FilePath } from "node:url";
import { mkdirSync as MakeDirectory } from "node:fs";
import Path from "node:path";
import Assert from "node:assert/strict";

// Two arms, one arm selector (2026-11-18, .claude/TwoArmUi.md; Aaran: "redo the entire UI and UX to make it work better
// for the fact there are two arms"). The top bar holds a card per arm (its state, its port, its setup progress) with
// BOTH between them: one radio group ("Arm") that the Joints, Current position, Target and Motion panels follow, each
// saying which arm in a heading chip; no per-panel switches. The left arm joins the right arm's connect only once its
// setup is done, never by itself after a Disconnect; Stop and hold and Disconnect cover both; Set Home waits for one arm;
// Hold is not offered for an arm whose servo offsets are not 0. The 3D view still draws the left arm on its mount, live
// or ghosted. Everything is mocked (bridge, camera); the state is the real bridge's StateMessage (its left arm
// disconnected, on no hardware). Serves this checkout on 5191-5199 (UiTestLib.mjs). Screenshots:
// back end/TestArtifacts/TwoArmUi (desktop 1600x1000 and 1280x720).
const Root = Path.dirname(FilePath(import.meta.url)), Backend = Path.resolve(Root, "../back end");
const Base = JSON.parse(Execute(BackendPython(), ["-c", "import json, bridge_server as B; print(json.dumps(B.StateMessage()))"],
  { cwd: Backend, encoding: "utf8", env: { ...process.env, SO101_DEPTH_CAMERA: "0", SO101_RECORDER: "0" } }));
Assert.ok(Base.arms?.left, "the bridge's state names the left arm");
Assert.ok(Base.arms.left.setup && Base.arms.left.setup.ready === false, "the bridge reports the left arm's setup (not ready here)");
const Server = await StartUiServer();
const Browser = await Chromium.launch(LaunchOptions({ args: ["--use-fake-device-for-media-stream", "--use-fake-ui-for-media-stream"] }));
const Errors = [];
const Pause = Milliseconds => new Promise(Resolve => setTimeout(Resolve, Milliseconds));
const Shots = Path.join(Backend, "TestArtifacts", "TwoArmUi"), ConnectShots = Path.join(Backend, "TestArtifacts", "ConnectBoth");
MakeDirectory(Shots, { recursive: true }); MakeDirectory(ConnectShots, { recursive: true });

async function Open(Send, { Width = 1600, Height = 1000, Scope = null } = {}) {
  const Page = await Browser.newPage({ viewport: { width: Width, height: Height } });
  const Sent = [], Posts = [], Previews = [], Timers = new Set();
  Page.on("pageerror", Error => Errors.push(Error.message));
  if (Scope) await Page.addInitScript(Value => { localStorage.setItem("SO101.ArmScope", Value); }, Scope);
  await Page.route("**/session-log/**", Route => Route.fulfill({ json: { ok: true } }));
  await Page.route("**/bridge-launch/**", Route => Route.fulfill({ json: { ok: true } }));
  await Page.route("**/ollama/**", Route => Route.fulfill({ json: { models: [] } }));
  await Page.route("**/depth-server/**", Route => Route.fulfill({ json: {} }));
  await Page.route("**:8000/**", Route => {
    const Url = new URL(Route.request().url());
    if (Url.pathname === "/ports") return Route.fulfill({ json: ["FAKE"] });
    if (Url.pathname === "/emergency-stop") { Posts.push(Url.pathname); return Route.fulfill({ json: { ok: true, message: "coasted" } }); }
    if (Url.pathname === "/ik/preview") {
      // The left arm's preview (ArmIkVersion): reachable, its solved pose in URDF degrees; the right arm's, as before, none.
      const Body = JSON.parse(Route.request().postData() || "{}");
      Previews.push(Body);
      return Route.fulfill({ json: Body.arm === "left" ? { ok: true, arm: "left", reachable: true, collision_reason: null, effective_wrist_pitch: Body.wrist_pitch,
        angles: { shoulder_pan: 10, shoulder_lift: 30, elbow_flex: -40, wrist_flex: 20, wrist_roll: 0, gripper: 0 },
        urdf_deg: { shoulder_pan: 10, shoulder_lift: -30, elbow_flex: 40, wrist_flex: 20, wrist_roll: 0, gripper: 0 } } : { ok: false } });
    }
    return Route.fulfill({ json: { ok: true, calibrated: false, points: [] } });
  });
  const Sockets = [];
  await Page.routeWebSocket("**/ws", Connected => {
    Sockets.push(Connected);
    Connected.send(JSON.stringify(Send()));
    const Timer = setInterval(() => Connected.send(JSON.stringify(Send())), 100); Timers.add(Timer);
    Connected.onClose(() => { clearInterval(Timer); Timers.delete(Timer); });
    Connected.onMessage(Message => Sent.push(JSON.parse(String(Message))));
  });
  await Page.goto(Server.Url, { waitUntil: "domcontentloaded" });
  await Page.locator("canvas[data-cad-ready=true][data-assembly-ready=true]").waitFor({ timeout: CadReadyMs });
  await Page.getByRole("button", { name: "Manual control mode", exact: true }).click().catch(() => {});
  return { Page, Sent, Posts, Previews, Sockets, Close: async () => { Timers.forEach(Timer => clearInterval(Timer)); await Page.close(); } };
}

const Canvas = Page => Page.locator("canvas.cad-canvas");
const Card = (Page, Arm) => Page.locator(`.arm-card[data-arm=${Arm}]`);
const CardState = async (Page, Arm) => (await Card(Page, Arm).locator(".arm-card-state").textContent()).trim();
const Attention = (Page, Arm) => Page.locator(`.arm-attention[data-arm=${Arm}]`);
const Setup = Page => Page.locator("[data-arm-setup=left]");
const Drawer = Page => Page.getByRole("dialog", { name: "Arm setup", exact: true });
const Step = (Page, Id) => Setup(Page).locator(`[data-step=${Id}]`);
const Section = (Page, Id) => Page.locator(`[data-section="${Id}"]`);
const Chip = async (Page, Id) => (await Section(Page, Id).locator(".panel-heading .arm-scope-chip").textContent()).trim();
const Selector = Page => Page.getByRole("radiogroup", { name: "Arm", exact: true });
async function Pick(Page, Name) {
  await Selector(Page).getByRole("radio", { name: Name, exact: true }).click();
  await Selector(Page).getByRole("radio", { name: Name, exact: true, checked: true }).waitFor();
}
const Motion = (Page, Name) => Section(Page, "Motion").getByRole("button", { name: Name, exact: true });
const ConnectResult = Page => Page.locator(".topbar .connect-arms-result");
const ConnectLine = (Page, Arm) => ConnectResult(Page).locator(`.connect-arm-line[data-arm=${Arm}]`);
const ForLeft = Sent => Sent.filter(Command => Command.arm === "left");
const ForRight = Sent => Sent.filter(Command => !("arm" in Command));
const Since = (Sent, Count) => Sent.slice(Count);
async function OtherArm(Page, Look, Note) {
  await Page.waitForFunction(([Look, Note]) => {
    const Element = document.querySelector("canvas.cad-canvas");
    return Element?.dataset.otherArm === Look && Element.dataset.otherArmNote === Note;
  }, [Look, Note], { timeout: 5000 }).catch(async () => {
    const Data = await Canvas(Page).evaluate(Element => ({ ...Element.dataset }));
    Assert.fail(`the 3D view's left arm: expected ${Look} "${Note}", found ${Data.otherArm} "${Data.otherArmNote}"`);
  });
  return Canvas(Page).evaluate(Element => ({ ...Element.dataset }));
}
// The 3D view's name labels (each arm over its pan axis, the other with why it is not live) and the selector's arms
// (a ring on each one's mount, its label bright; the other's dim).
async function ViewLabels(Page, Selected, Labels) {
  await Page.waitForFunction(([Selected, Labels]) => {
    const Element = document.querySelector("canvas.cad-canvas");
    return Element?.dataset.selectedArms === Selected && Element.dataset.armLabels === Labels;
  }, [Selected, JSON.stringify(Labels)], { timeout: 5000 }).catch(async () => {
    const Data = await Canvas(Page).evaluate(Element => ({ ...Element.dataset }));
    Assert.fail(`the 3D view's labels: expected rings "${Selected}" ${JSON.stringify(Labels)}, found "${Data.selectedArms}" ${Data.armLabels}`);
  });
}
// Nothing scrolls or clips (TestNoScroll.mjs's rule for the dashboard's columns and panels) with the selector, the chips
// and the attention lines in, in the smallest window the dashboard fits and a common one; each chip and line inside its
// panel, the top bar's cards inside the window, no top bar control under another.
async function Fits(Page, What) {
  for (const [Width, Height] of [[1280, 720], [1920, 1080]]) {
    await Page.setViewportSize({ width: Width, height: Height });
    await Pause(700);
    const Found = await Page.evaluate(() => {
      const Out = [], Shown = Element => Element.getClientRects().length > 0;
      const Root = document.scrollingElement;
      if (Root.scrollHeight > innerHeight || Root.scrollWidth > innerWidth) Out.push(`page scrolls: ${Root.scrollWidth}x${Root.scrollHeight}`);
      for (const Element of document.querySelectorAll(".dashboard-layout aside, .dashboard-layout .column-fit, .dashboard-section, .dashboard-section-content"))
        if (Shown(Element) && Element.scrollHeight > Element.clientHeight + 1)
          Out.push(`${Element.dataset.section ?? Element.className} clips: ${Element.scrollHeight} > ${Element.clientHeight}`);
      for (const Element of document.querySelectorAll(".arm-scope-chip, .arm-attention, .arm-switch")) {
        const Box = Element.getBoundingClientRect(), Panel = Element.closest(".dashboard-section").getBoundingClientRect();
        if (Shown(Element) && (Box.left < Panel.left - 0.5 || Box.right > Panel.right + 0.5)) Out.push(`${Element.className} leaves its panel`);
      }
      const Bar = [...document.querySelectorAll(".topbar .arm-card, .topbar .arm-deck-both, .topbar .annunciator, .topbar-actions > *")].filter(Shown)
        .map(Element => ({ Name: Element.className, Box: Element.getBoundingClientRect() }));
      for (const Each of Bar) if (Each.Box.right > innerWidth + 0.5 || Each.Box.bottom > 56.5) Out.push(`${Each.Name} leaves the top bar`);
      for (let A = 0; A < Bar.length; A++) for (let B = A + 1; B < Bar.length; B++) {
        const P = Bar[A].Box, Q = Bar[B].Box;
        if (P.left < Q.right - 0.5 && Q.left < P.right - 0.5 && P.top < Q.bottom - 0.5 && Q.top < P.bottom - 0.5) Out.push(`${Bar[A].Name} overlaps ${Bar[B].Name}`);
      }
      return Out;
    });
    Assert.deepEqual(Found, [], `${What} at ${Width}x${Height}`);
  }
  await Page.setViewportSize({ width: 1600, height: 1000 });
  await Pause(300);
}
// A left arm ready (surveyed clean, offsets 0, zero pose, mount), connected or not, its joints on a 1000..3000 arc at 2000.
function ReadyLeft(State, Connected) {
  Object.assign(State.arms.left, { connected: Connected, port: Connected ? "COM3" : "", torque: Connected, zero_pose: true, mount_verified: true,
    home_saved: true, motion_gate: null, status: Connected ? "Connected on COM3" : "Left arm not connected", disconnected_on_purpose: false,
    servo_offsets: Connected ? { shoulder_pan: 0, shoulder_lift: 0, elbow_flex: 0, wrist_flex: 0, wrist_roll: 0, gripper: 0 } : null,
    setup: { ready: true, needs: [], servos: null, surveyed_at: "2026-11-17T20:00:00" } });
  for (const Joint of Object.values(State.arms.left.servos)) Object.assign(Joint, { feedback_ok: Connected, present_raw: 2000, target_raw: 2000,
    range_min: 1000, range_max: 3000, arc_inverted: false, angle_deg: Connected ? 0 : null });
}

try {
  // 1. The right arm connected, the left not set up: the selector (BOTH by default), a card per arm, the left one SETUP;
  //    a line in Motion says what it needs; no per-panel switches; nothing connects it by itself.
  const NotReady = structuredClone(Base);
  Object.assign(NotReady, { arm_connected: true, torque: true, port: "FAKE", motion_fault: null });
  const A = await Open(() => NotReady);
  await Card(A.Page, "left").locator(".arm-card-state", { hasText: "SETUP" }).waitFor();
  Assert.equal(await CardState(A.Page, "right"), "HOLD", "the right arm's card: holding");
  Assert.equal(await A.Page.locator('[data-section^="Arm-"], .second-arm, .arm-switch, .annunciator-button').count(), 0, "no left-arm panel, no per-panel switch");
  Assert.deepEqual(await Selector(A.Page).getByRole("radio").evaluateAll(Radios => Radios.map(Radio => Radio.getAttribute("aria-label"))),
    ["Left arm", "Both arms", "Right arm"], "left, both, right, in that order");
  Assert.equal(await Selector(A.Page).getByRole("radio", { name: "Both arms" }).getAttribute("aria-checked"), "true", "both by default");
  Assert.match(await Card(A.Page, "left").getAttribute("data-selected"), /true/, "both: each card is selected");
  Assert.equal(await A.Page.locator(".annunciator").filter({ hasText: /^(RIGHT|LEFT|TORQUE)/ }).count(), 0, "the arms' lamps are their cards now");
  for (const [Id, Text] of [["Joints", "RIGHT ARM"], ["CurrentPosition", "BOTH ARMS"], ["Target", "RIGHT ARM"], ["Motion", "BOTH ARMS"]])
    Assert.equal(await Chip(A.Page, Id), Text, `${Id}'s chip`);
  // One Connect arms control, no port picker; per arm its result, the left's setup a link to it.
  Assert.equal(await A.Page.locator(".topbar select, .topbar .port-select").count(), 0, "no port picker in the top bar");
  await ConnectLine(A.Page, "left").filter({ hasText: "setup needed" }).waitFor();
  Assert.equal(await ConnectResult(A.Page).getAttribute("data-summary"), "Right connected · Left setup needed");
  Assert.match(await ConnectResult(A.Page).getAttribute("data-tip"), /Left stays off: its setup is not done/);
  Assert.match(await A.Page.locator(".topbar").getByRole("button", { name: "Disconnect arms", exact: true }).getAttribute("data-tip"), /Disconnects both arms/);
  await A.Page.locator(".topbar").screenshot({ path: Path.join(ConnectShots, "TopBarLeftNeedsSetup.png") });
  await ConnectResult(A.Page).getByRole("button", { name: "Left arm: setup needed, open its setup" }).click();
  await Setup(A.Page).waitFor();
  await A.Page.keyboard.press("Escape");
  await Drawer(A.Page).waitFor({ state: "detached" });
  await Attention(A.Page, "left").waitFor();
  Assert.match(await Attention(A.Page, "left").textContent(), /^LEFTLeft arm needs setup: .*zero pose.*mount/);
  Assert.match(await Card(A.Page, "left").locator(".arm-card-select").getAttribute("data-tip"), /Left arm needs setup.*Connect takes the right arm alone/);
  Assert.match(await Card(A.Page, "left").locator(".arm-card-marks").getAttribute("aria-label"), /^Setup [0-3] of 4$/);
  // The 3D view still draws it, at rest on its own mount.
  const View = await OtherArm(A.Page, "ghost", "left arm: not connected");
  Assert.equal(View.liveSide, "Right");
  await ViewLabels(A.Page, "Left,Right", [{ Side: "Right", Text: "RIGHT ARM", Selected: true }, { Side: "Left", Text: "LEFT ARM · not connected", Selected: true }]);
  await A.Page.screenshot({ path: Path.join(Shots, "DashboardLeftNeedsSetup-1600x1000.png") });
  await Fits(A.Page, "the left arm not set up");
  await Pause(600);
  Assert.deepEqual(ForLeft(A.Sent), [], "a left arm that is not set up is never connected by itself");
  // Its card's wrench (and its Motion line) opens Arm setup on it: one drawer, the same six steps for each arm, every step
  // shown even while it is not connected, each disabled button saying why.
  await Card(A.Page, "left").getByRole("button", { name: "Open the left arm setup" }).click();
  await Setup(A.Page).waitFor();
  Assert.ok(await Drawer(A.Page).isVisible(), "the card opens Arm setup");
  Assert.match(await Drawer(A.Page).getByRole("tab", { selected: true }).getAttribute("aria-label"), /^Left arm, setup [0-3] of 4$/);
  Assert.equal(await Setup(A.Page).getAttribute("data-ready"), "false");
  Assert.deepEqual(await Setup(A.Page).locator("[data-step]").evaluateAll(Steps => Steps.map(Step => Step.dataset.step)),
    ["connection", "servos", "offsets", "zero-pose", "mount", "home"], "every step, in order, while it is not connected");
  Assert.equal(await Step(A.Page, "zero-pose").getAttribute("data-ok"), "false");
  Assert.match(await Step(A.Page, "zero-pose").textContent(), /Not recorded./);
  Assert.equal(await Step(A.Page, "zero-pose").getByRole("button", { name: "Record left arm zero pose" }).isDisabled(), true);
  Assert.match(await Step(A.Page, "zero-pose").locator(".arm-setup-why").textContent(), /Connect the left arm first/);
  Assert.equal(await Step(A.Page, "offsets").getByRole("button", { name: "Zero servo offsets (left)" }).isDisabled(), true);
  Assert.match(await Step(A.Page, "offsets").locator(".arm-setup-why").textContent(), /Connect the left arm first: its offsets are read at connect/);
  Assert.match(await Step(A.Page, "mount").textContent(), /Left: not confirmed/);
  Assert.equal(await Step(A.Page, "home").getByRole("button", { name: "Set Home for the left arm" }).isDisabled(), true);
  Assert.match(await Step(A.Page, "connection").locator(".arm-setup-why").textContent(), /Connect the left arm first/);
  await Setup(A.Page).getByRole("button", { name: "Connect left arm", exact: true }).click();
  await Pause(300);
  Assert.deepEqual(ForLeft(A.Sent), [{ type: "connect", explicit: true, arm: "left" }], "its own Connect: explicit, no port (found by USB serial)");
  await Setup(A.Page).getByLabel("I checked where it is mounted").check();
  await Setup(A.Page).getByRole("button", { name: "Confirm mount", exact: true }).click();
  await Pause(300);
  Assert.deepEqual(ForLeft(A.Sent).at(-1), { type: "confirm_mount", confirmed: true, arm: "left" });
  // Connected (holding where it stood) with the left arm's offsets of 2026-11-18: the table shows them, Hold is not
  // offered once it coasts, recording waits for them, and zeroing needs Coast and the typed confirmation.
  Object.assign(NotReady.arms.left, { connected: true, port: "COM3", torque: true, status: "Connected on COM3", mount_verified: true,
    servo_offsets: { shoulder_pan: 85, shoulder_lift: 85, elbow_flex: 85, wrist_flex: -2023, wrist_roll: 795, gripper: 2030 },
    hold_block: "Hold refused: the left arm's servos have a nonzero Position Correction (register 31: shoulder pan 85, shoulder lift 85, elbow flex 85, wrist flex -2023, wrist roll 795, gripper 2030). Nothing sent.",
    setup: { ready: false, needs: ["servo offsets not 0", "zero pose"], servos: "Position Correction (register 31) not 0: shoulder pan 85. Zero them first",
      surveyed_at: "2026-11-18T20:01:35", checks: { servos: { ok: true, text: "all six answered" }, offsets: { ok: false, text: "not 0: shoulder pan 85, shoulder lift 85, elbow flex 85, wrist flex -2023, wrist roll 795, gripper 2030" },
        angle_limits: { ok: null, text: "checked once the offsets are 0" } } } });
  await Step(A.Page, "offsets").locator("td[data-joint=wrist_flex][data-nonzero=true]", { hasText: "-2023" }).waitFor();
  Assert.deepEqual(await Step(A.Page, "offsets").locator("td").allTextContents(), ["85", "85", "85", "-2023", "795", "2030"]);
  Assert.equal(await Step(A.Page, "offsets").getAttribute("data-ok"), "false");
  Assert.match(await Step(A.Page, "offsets").locator(".arm-setup-why").textContent(), /press Coast first/);
  Assert.equal(await Step(A.Page, "offsets").getByLabel("Type ZERO LEFT to confirm").isDisabled(), true, "nothing typed while it holds");
  Assert.match(await Step(A.Page, "zero-pose").locator(".arm-setup-why").textContent(), /Zero its servo offsets first/);
  await A.Page.screenshot({ path: Path.join(Shots, "ArmSetupLeftOffsets-1600x1000.png") });
  await Setup(A.Page).getByRole("button", { name: "Coast left arm", exact: true }).click();
  NotReady.arms.left.torque = false;
  const Hold = Setup(A.Page).getByRole("button", { name: "Hold left arm", exact: true });
  await Hold.waitFor();
  Assert.equal(await Hold.isDisabled(), true, "no Hold while its offsets are not 0");
  Assert.match(await Step(A.Page, "connection").locator(".arm-setup-why").textContent(), /nonzero Position Correction/);
  const Zero = Step(A.Page, "offsets").getByRole("button", { name: "Zero servo offsets (left)" });
  await Step(A.Page, "offsets").getByLabel("Type ZERO LEFT to confirm").fill("ZERO LEF");
  Assert.equal(await Zero.isDisabled(), true, "only the exact words");
  Assert.match(await Step(A.Page, "offsets").locator(".arm-setup-why").textContent(), /Type ZERO LEFT exactly/);
  await Step(A.Page, "offsets").getByLabel("Type ZERO LEFT to confirm").fill("ZERO RIGHT");
  Assert.equal(await Zero.isDisabled(), true, "nor the other arm's");
  await Step(A.Page, "offsets").getByLabel("Type ZERO LEFT to confirm").fill("ZERO LEFT");
  Assert.equal(await Zero.isDisabled(), false);
  let Mark = A.Sent.length;
  await Zero.click();
  await Pause(300);
  Assert.deepEqual(Since(A.Sent, Mark), [{ type: "zero_servo_offsets", confirm: "ZERO LEFT", arm: "left" }], "one command, for the left arm, typed");
  Assert.equal(await Step(A.Page, "offsets").getByLabel("Type ZERO LEFT to confirm").inputValue(), "", "the confirmation is used once");
  // Zeroed: its old zero pose is stale, Hold is offered again, and recording its zero pose is next.
  Object.assign(NotReady.arms.left, { servo_offsets: { shoulder_pan: 0, shoulder_lift: 0, elbow_flex: 0, wrist_flex: 0, wrist_roll: 0, gripper: 0 },
    hold_block: null, zero_pose: false, zero_pose_stale: true,
    setup: { ready: false, needs: ["zero pose"], servos: null, surveyed_at: "2026-11-18T20:05:00",
      checks: { servos: { ok: true, text: "all six answered" }, offsets: { ok: true, text: "all 0" }, angle_limits: { ok: true, text: "clear" } } } });
  await Step(A.Page, "offsets").locator("[data-ok=true]").first().waitFor();
  Assert.equal(await Hold.isDisabled(), false, "Hold once they read 0");
  Assert.match(await Step(A.Page, "zero-pose").locator(".arm-setup-alert").textContent(), /zeroed after this zero pose was recorded: record it again/);
  Assert.match(await Step(A.Page, "offsets").locator(".arm-setup-why").textContent(), /All six read 0: nothing to zero/);
  const Record = Setup(A.Page).getByRole("button", { name: "Record left arm zero pose", exact: true });
  Assert.equal(await Record.isDisabled(), true, "recording waits for Posed");
  await Setup(A.Page).getByLabel("Posed as the CAD reference").check();
  Assert.equal(await Record.isDisabled(), false);
  await Record.click();
  await Pause(300);
  Assert.deepEqual(ForLeft(A.Sent).slice(-2), [{ type: "zero_servo_offsets", confirm: "ZERO LEFT", arm: "left" }, { type: "capture_cad_reference", confirmed: true, arm: "left" }]);
  A.Sockets[0].send(JSON.stringify({ type: "status", ok: false, arm: "left", text: "Switch to Coast and support the arm before recording alignment" }));
  await Setup(A.Page).getByRole("alert").filter({ hasText: "Switch to Coast" }).waitFor();
  // The CAD zero pose in the 3D view: the drawer narrows to the zero-pose step beside it.
  await Step(A.Page, "zero-pose").getByRole("button", { name: "Show the CAD zero pose" }).click();
  await A.Page.locator(".arm-setup-drawer[data-focus=zero-pose]").waitFor();
  Assert.equal(await Step(A.Page, "offsets").isVisible(), false, "only the zero-pose step while posing");
  await Step(A.Page, "zero-pose").getByRole("button", { name: "Return to live pose" }).click();
  // The same steps for the right arm, its tab beside the left's: its offsets read 0, its mount the reference.
  NotReady.arm_setup = { servo_offsets: { shoulder_pan: 0, shoulder_lift: 0, elbow_flex: 0, wrist_flex: 0, wrist_roll: 0, gripper: 0 },
    offsets_read_at: "2026-11-18T19:00:00", zero_pose_stale: false, hold_block: null };
  await Drawer(A.Page).getByRole("tab", { name: /^Right arm, setup/ }).click();
  await A.Page.locator("[data-arm-setup=right]").waitFor();
  const Right = Id => A.Page.locator(`[data-arm-setup=right] [data-step=${Id}]`);
  Assert.deepEqual(await A.Page.locator("[data-arm-setup=right] [data-step]").evaluateAll(Steps => Steps.map(Step => Step.dataset.step)),
    ["connection", "servos", "offsets", "zero-pose", "mount", "home"], "the same steps for the right arm");
  await Right("offsets").locator(".arm-setup-why", { hasText: "All six read 0: nothing to zero" }).waitFor();
  Assert.match(await Right("mount").textContent(), /reference mount/);
  Assert.equal(await Right("connection").getByRole("button", { name: "Disconnect both arms" }).count(), 1, "its Disconnect says it is both arms'");
  await A.Page.screenshot({ path: Path.join(Shots, "ArmSetupRight-1600x1000.png") });
  // The right arm with an offset not 0 (as on the left): Hold not offered for it there either, and zeroing it names no arm.
  NotReady.torque = false;
  NotReady.arm_setup = { ...NotReady.arm_setup, servo_offsets: { ...NotReady.arm_setup.servo_offsets, wrist_roll: 85 },
    hold_block: "Hold refused: the right arm's servos have a nonzero Position Correction (register 31: wrist roll 85). Nothing sent." };
  await Right("offsets").locator("td[data-joint=wrist_roll][data-nonzero=true]").waitFor();
  Assert.equal(await Right("connection").getByRole("button", { name: "Hold right arm" }).isDisabled(), true);
  await Right("offsets").getByLabel("Type ZERO RIGHT to confirm").fill("ZERO RIGHT");
  Mark = A.Sent.length;
  await Right("offsets").getByRole("button", { name: "Zero servo offsets (right)" }).click();
  await Pause(300);
  Assert.deepEqual(Since(A.Sent, Mark), [{ type: "zero_servo_offsets", confirm: "ZERO RIGHT" }], "the right arm's: no arm named");
  NotReady.torque = true;
  delete NotReady.arm_setup;
  // Settings and Arm setup never show together; Settings links back to each arm's setup.
  await A.Page.getByRole("button", { name: "Settings", exact: true }).first().click();
  await A.Page.locator("#dashboard-settings").waitFor();
  Assert.equal(await Drawer(A.Page).count(), 0, "opening Settings closes Arm setup");
  Assert.equal(await A.Page.locator("#dashboard-settings").getByRole("button", { name: "CAD reference alignment" }).count(), 0, "the right arm's zero pose is in its Arm setup now");
  await A.Page.locator("#dashboard-settings [data-arm-setup-links]").getByRole("button", { name: /^Left arm setup \(\d\/4\)$/ }).click();
  await Setup(A.Page).waitFor();
  Assert.equal(await A.Page.locator("#dashboard-settings").count(), 0, "and Arm setup closes Settings");
  await A.Page.setViewportSize({ width: 1280, height: 720 });
  await Pause(500);
  const Box = await Drawer(A.Page).boundingBox();
  Assert.ok(Box.y + Box.height <= 720 + 0.5 && Box.x >= 0 && Box.x + Box.width <= 1280 + 0.5, `Arm setup inside the window at 1280x720: ${JSON.stringify(Box)}`);
  Assert.equal(await A.Page.evaluate(() => document.scrollingElement.scrollHeight <= innerHeight && document.scrollingElement.scrollWidth <= innerWidth), true, "the page does not scroll");
  await A.Page.screenshot({ path: Path.join(Shots, "ArmSetupLeft-1280x720.png") });
  await A.Page.keyboard.press("Escape");
  await Drawer(A.Page).waitFor({ state: "detached" });
  await A.Close();

  // 2. Ready: it joins the right arm's connect. By itself (the page opening with the right arm connected) as a connect
  //    "with_primary", not explicit; never after it was disconnected on purpose.
  const Auto = structuredClone(Base);
  Object.assign(Auto, { arm_connected: true, torque: true, port: "FAKE", motion_fault: null });
  ReadyLeft(Auto, false);
  const B = await Open(() => Auto);
  await Card(B.Page, "left").locator(".arm-card-state", { hasText: "OFFLINE" }).waitFor();
  Assert.equal(await Attention(B.Page, "left").count(), 0, "no attention line once it is ready");
  await Pause(800);
  Assert.deepEqual(ForLeft(B.Sent), [{ type: "connect", with_primary: true, arm: "left" }], "joined once, by itself, not explicit");
  await B.Close();
  const OnPurpose = structuredClone(Auto);
  OnPurpose.arms.left.disconnected_on_purpose = true;
  const C = await Open(() => OnPurpose);
  await Pause(1500);
  Assert.deepEqual(ForLeft(C.Sent), [], "disconnected on purpose: only a Connect click takes it again");
  await C.Close();

  // 3. Both connected. Left in the selector: every scoped panel says LEFT ARM; Joints shows its sliders, which move it;
  //    Current position its joint angles; Target and Send wait (the right arm's only); Motion acts on it alone.
  const Both = structuredClone(Base);
  Object.assign(Both, { arm_connected: true, torque: true, port: "FAKE", motion_fault: null });
  ReadyLeft(Both, true);
  Both.arms.left.urdf_deg = { shoulder_pan: 20, shoulder_lift: -40, elbow_flex: 55, wrist_flex: 30, wrist_roll: -10, gripper: 5 };
  Both.arms.left.servos.shoulder_pan.angle_deg = 20.4;
  Assert.equal(Both.arm_ik_version, "arm-ik-v1", "the bridge runs the left arm's Cartesian moves");
  Object.assign(Both.arms.left.ik, { target_cm: { x: -2, y: 25, z: 8 }, wrist_pitch: -20, elbow_mode: "down", tip_cm: { x: -1.6, y: 22.5, z: 3 }, tip_pitch: -15.5 });
  const D = await Open(() => Both);
  await Card(D.Page, "left").locator(".arm-card-state", { hasText: "HOLD" }).waitFor();
  await ConnectLine(D.Page, "left").filter({ hasText: "connected" }).waitFor();
  Assert.equal(await ConnectResult(D.Page).getAttribute("data-summary"), "Right connected · Left connected");
  await D.Page.locator(".topbar").screenshot({ path: Path.join(ConnectShots, "TopBarBothConnected.png") });
  await OtherArm(D.Page, "live", "left arm: live");
  await ViewLabels(D.Page, "Left,Right", [{ Side: "Right", Text: "RIGHT ARM", Selected: true }, { Side: "Left", Text: "LEFT ARM", Selected: true }]);
  await Pick(D.Page, "Left arm");
  Assert.equal(await Card(D.Page, "right").getAttribute("data-selected"), "false");
  await ViewLabels(D.Page, "Left", [{ Side: "Right", Text: "RIGHT ARM", Selected: false }, { Side: "Left", Text: "LEFT ARM", Selected: true }]);
  await Canvas(D.Page).screenshot({ path: Path.join(Shots, "ViewLeftSelected.png") });
  // The IK controls follow the selector (Aaran, 2026-11-18): Target, Current position, Send, Set Current and Elbow are the
  // left arm's, in its own frame; the 3D view puts the target where the left arm stands, with its preview ghost there.
  for (const Id of ["Joints", "CurrentPosition", "Target", "Motion"]) Assert.equal(await Chip(D.Page, Id), "LEFT ARM", `${Id} follows the selector`);
  await Section(D.Page, "Target").locator(".target-grid[data-ik-arm=left]").waitFor();
  Assert.equal(await Section(D.Page, "Target").locator("[data-target-elsewhere]").count(), 0);
  Assert.ok(Number.isFinite(Number(await Section(D.Page, "Target").getByLabel("Target Y").inputValue())), "its staged target");
  Assert.match(await Section(D.Page, "CurrentPosition").locator(".arm-tip-grid[data-arm=left]").textContent(), /Wrist-15\.5/);
  Assert.match(await Section(D.Page, "CurrentPosition").locator(".arm-position-line[data-arm=left]").textContent(), /Pan 20\.4/);
  await D.Page.waitForFunction(() => document.querySelector("canvas.cad-canvas")?.dataset.otherTargetPose, null, { timeout: 5000 });
  const LeftView = await Canvas(D.Page).evaluate(Element => ({ ...Element.dataset }));
  Assert.equal(LeftView.ikArm, "Left");
  Assert.ok(D.Previews.some(Body => Body.arm === "left" && Body.y === 25 && Body.wrist_pitch === -20), JSON.stringify(D.Previews.slice(-3)));
  await Canvas(D.Page).screenshot({ path: Path.join(Shots, "ViewLeftTarget.png") });
  // Set Current takes its tip; a typed Z moves the target; Send sends its tip move to it, for the left arm.
  await D.Page.getByRole("button", { name: "Set Current", exact: true }).click();
  await D.Page.waitForFunction(() => document.querySelector("canvas.cad-canvas")?.dataset.targetPosition !== undefined);
  await Section(D.Page, "Target").getByLabel("Target Z").fill("6");
  for (let Try = 0; Try < 30 && !D.Previews.some(Body => Body.arm === "left" && Body.y === 22.5); Try++) await Pause(100);
  Assert.ok(D.Previews.some(Body => Body.arm === "left" && Body.y === 22.5 && Body.wrist_pitch === -15.5), "Set Current: its tip and pitch");
  const Send = Motion(D.Page, "Send");
  for (let Try = 0; Try < 30 && await Send.isDisabled(); Try++) await Pause(100);
  Assert.equal(await Send.isDisabled(), false, await Send.getAttribute("data-tip"));
  Mark = D.Sent.length;
  await Send.click();
  await Pause(300);
  const LeftSends = Since(D.Sent, Mark).filter(Command => Command.type === "send_ik");
  Assert.equal(LeftSends.length, 1, JSON.stringify(LeftSends));
  Assert.equal(LeftSends[0].arm, "left");
  Assert.deepEqual(Object.keys(LeftSends[0]).sort(), ["arm", "target", "type"], "a plain tip move: no scene, gripper or plan");
  Assert.equal(LeftSends[0].target.y, 22.5);
  Assert.equal(LeftSends[0].target.wrist_pitch, -15.5);
  Mark = D.Sent.length;
  await D.Page.getByRole("button", { name: "Elbow down", exact: true }).click();
  await Pause(200);
  Assert.deepEqual(Since(D.Sent, Mark).filter(Command => Command.type === "toggle_elbow"), [{ type: "toggle_elbow", arm: "left" }], "its own elbow");
  const Joints = Section(D.Page, "Joints");
  await D.Page.locator(".other-arm-joints").waitFor();
  const Count = D.Sent.length;
  const Wrist = Joints.getByRole("slider", { name: "wrist flex target" });
  await Wrist.focus();
  await D.Page.keyboard.press("ArrowRight");
  await D.Page.keyboard.press("ArrowRight");
  await Pause(400);
  const Moves = Since(D.Sent, Count).filter(Command => Command.type === "move_servo");
  Assert.ok(Moves.length >= 1 && Moves.every(Command => Command.arm === "left" && Command.name === "wrist_flex"), JSON.stringify(Moves));
  Assert.ok(Moves.at(-1).raw !== 2000 && Moves.at(-1).raw >= 1000 && Moves.at(-1).raw <= 3000, "a step along its own 1000..3000 arc");
  await D.Page.screenshot({ path: Path.join(Shots, "DashboardLeftSelected-1600x1000.png") });
  await Fits(D.Page, "both arms connected, the left arm chosen");
  Mark = D.Sent.length;
  await Motion(D.Page, "Coast").click();
  await Motion(D.Page, "Home").click();
  await Motion(D.Page, "Set Home").click();
  await Pause(300);
  Assert.deepEqual(Since(D.Sent, Mark).filter(Command => ["toggle_torque", "go_home", "set_home"].includes(Command.type)),
    [{ type: "toggle_torque", enable: false, arm: "left" }, { type: "go_home", arm: "left" }, { type: "set_home", arm: "left" }]);
  // Both: Joints keeps the last arm picked (and says so); Coast and Home go to both arms; Set Home waits for one.
  await Pick(D.Page, "Both arms");
  Assert.equal(await Chip(D.Page, "Joints"), "LEFT ARM", "Joints keeps the last single arm picked");
  Assert.equal(await Chip(D.Page, "Target"), "LEFT ARM", "so does the target");
  Assert.equal(await Chip(D.Page, "Motion"), "BOTH ARMS");
  await D.Page.locator(".other-arm-joints").waitFor();
  Assert.match(await Section(D.Page, "CurrentPosition").locator(".arm-position-line[data-arm=left]").textContent(), /^LEFTPan 20\.4/);
  Mark = D.Sent.length;
  await Motion(D.Page, "Coast").click();
  await Pause(300);
  Assert.deepEqual(Since(D.Sent, Mark).filter(Command => Command.type === "toggle_torque"),
    [{ type: "toggle_torque", enable: false }, { type: "toggle_torque", enable: false, arm: "left" }]);
  Mark = D.Sent.length;
  await Motion(D.Page, "Home").click();
  await Pause(300);
  Assert.deepEqual(Since(D.Sent, Mark).filter(Command => Command.type === "go_home"), [{ type: "go_home" }, { type: "go_home", arm: "left" }]);
  // Its Home refused only because the right arm moves: sent again once neither moves.
  Both.motion_route = { stage: 1, stages: 2 };
  await Pause(300);
  D.Sockets[0].send(JSON.stringify({ type: "status", ok: false, arm: "left", text: "Cannot move the left arm now: its route could meet the right arm's, which is moving (its upper arm and the right arm's upper arm meet). Wait for the right arm to stop, then try again. No motion sent." }));
  await Pause(500);
  Assert.equal(ForLeft(Since(D.Sent, Mark)).filter(Command => Command.type === "go_home").length, 1, "not while the right arm moves");
  Both.motion_route = null;
  await Pause(600);
  Assert.equal(ForLeft(Since(D.Sent, Mark)).filter(Command => Command.type === "go_home").length, 2, "once it stopped, once");
  await Pause(400);
  Assert.equal(ForLeft(Since(D.Sent, Mark)).filter(Command => Command.type === "go_home").length, 2, "only once");
  Assert.equal(await Motion(D.Page, "Set Home").isDisabled(), true, "both: Set Home waits for one arm");
  Assert.match(await Motion(D.Page, "Set Home").getAttribute("data-tip"), /pick Left or Right/);
  await D.Page.screenshot({ path: Path.join(Shots, "DashboardBothArms-1600x1000.png") });
  await Section(D.Page, "Motion").screenshot({ path: Path.join(Shots, "MotionBothArms.png") });
  // Right: only the right arm; Joints shows its sliders.
  await Pick(D.Page, "Right arm");
  await D.Page.locator(".other-arm-joints").waitFor({ state: "detached" });
  await ViewLabels(D.Page, "Right", [{ Side: "Right", Text: "RIGHT ARM", Selected: true }, { Side: "Left", Text: "LEFT ARM", Selected: false }]);
  Assert.equal(await Chip(D.Page, "Joints"), "RIGHT ARM");
  // The IK controls swap back: the right arm's target, its view, no left ghost.
  Assert.equal(await Chip(D.Page, "Target"), "RIGHT ARM");
  await Section(D.Page, "Target").locator(".target-grid[data-ik-arm=right]").waitFor();
  await D.Page.waitForFunction(() => document.querySelector("canvas.cad-canvas")?.dataset.ikArm === "Right", null, { timeout: 5000 });
  const RightView = await Canvas(D.Page).evaluate(Element => ({ ...Element.dataset }));
  Assert.equal(RightView.otherTargetPose, "", "no left-arm ghost");
  Assert.notEqual(RightView.targetPosition, LeftView.targetPosition, "the target ghost moved to the right arm's target");
  Assert.equal(await D.Page.getByRole("button", { name: /^Elbow (up|down)$/ }).count(), 1);
  Mark = D.Sent.length;
  await Motion(D.Page, "Home").click();
  await Motion(D.Page, "Set Home").click();
  await Pause(300);
  Assert.deepEqual(Since(D.Sent, Mark).filter(Command => ["go_home", "set_home"].includes(Command.type)), [{ type: "go_home" }, { type: "set_home" }]);
  // Stop and hold stops every arm whatever the selector says: one stop naming no arm (the bridge stops both).
  await Pick(D.Page, "Left arm");
  Mark = D.Sent.length;
  await Motion(D.Page, "Stop and hold").click();
  await Pause(300);
  Assert.deepEqual(Since(D.Sent, Mark).filter(Command => Command.type === "stop_motion"), [{ type: "stop_motion" }]);
  Assert.match(await Motion(D.Page, "Stop and hold").getAttribute("data-tip"), /every arm/);
  // The choice is kept across a reload.
  await D.Page.reload({ waitUntil: "domcontentloaded" });
  await Selector(D.Page).getByRole("radio", { name: "Left arm", checked: true }).waitFor();
  await Pick(D.Page, "Both arms");
  // One Disconnect for both.
  Mark = D.Sent.length;
  await D.Page.locator(".topbar").getByRole("button", { name: "Disconnect arms", exact: true }).click();
  await Pause(300);
  Assert.deepEqual(Since(D.Sent, Mark).filter(Command => Command.type === "disconnect"), [{ type: "disconnect" }, { type: "disconnect", arm: "left" }]);
  // One Connect arms click: the right arm, then the left joins it as an explicit connect once the right is connected;
  // the result says so per arm as it goes.
  Object.assign(Both, { arm_connected: false, torque: false });
  Object.assign(Both.arms.left, { connected: false, torque: false, disconnected_on_purpose: true, urdf_deg: null });
  const ConnectArms = D.Page.locator(".topbar").getByRole("button", { name: "Connect arms", exact: true });
  await ConnectArms.waitFor();
  Assert.match(await ConnectArms.getAttribute("data-tip"), /right arm on its own adapter, then the left arm on its own once its setup is done.*no port to pick.*does not move an arm/);
  Mark = D.Sent.length;
  await ConnectArms.click();
  for (let Try = 0; Try < 50 && !Since(D.Sent, Mark).some(Command => Command.type === "connect"); Try++) await Pause(100);
  Assert.deepEqual(ForRight(Since(D.Sent, Mark)).filter(Command => Command.type === "connect").map(Command => Command.explicit), [true]);
  Assert.deepEqual(ForLeft(Since(D.Sent, Mark)), [], "the left arm waits for the right one");
  await ConnectLine(D.Page, "left").filter({ hasText: "waiting" }).waitFor();
  Assert.equal(await ConnectResult(D.Page).getAttribute("data-summary"), "Right connecting · Left waiting");
  await D.Page.locator(".topbar").screenshot({ path: Path.join(ConnectShots, "TopBarConnecting.png") });
  // The bridge's answer to the right arm's connect, then the left's own (a busy port): each on its own line.
  D.Sockets.at(-1).send(JSON.stringify({ type: "status", ok: true, text: "Connected on FAKE" }));
  Object.assign(Both, { arm_connected: true, torque: true });
  for (let Try = 0; Try < 30 && !ForLeft(Since(D.Sent, Mark)).length; Try++) await Pause(100);
  Assert.deepEqual(ForLeft(Since(D.Sent, Mark)), [{ type: "connect", with_primary: true, explicit: true, arm: "left" }]);
  D.Sockets.at(-1).send(JSON.stringify({ type: "status", ok: false, arm: "left", text: "Connect failed: could not open port 'COM3': PermissionError(13, 'Access is denied.', None, 5)" }));
  await ConnectLine(D.Page, "left").filter({ hasText: "port busy" }).waitFor();
  Assert.equal(await ConnectResult(D.Page).getAttribute("data-summary"), "Right connected · Left port busy");
  await D.Page.locator(".topbar").screenshot({ path: Path.join(ConnectShots, "TopBarLeftPortBusy.png") });
  // Then it connects: both say connected, and the button disconnects both.
  Object.assign(Both.arms.left, { connected: true, torque: true, disconnected_on_purpose: false });
  await ConnectLine(D.Page, "left").filter({ hasText: "connected" }).waitFor();
  Assert.equal(await ConnectResult(D.Page).getAttribute("data-summary"), "Right connected · Left connected");
  await D.Page.locator(".topbar").getByRole("button", { name: "Disconnect arms", exact: true }).waitFor();
  // The port override is in Settings (Advanced), not the main flow: Automatic by default.
  await D.Page.getByRole("button", { name: "Settings", exact: true }).first().click();
  const Override = D.Page.locator("#dashboard-settings").getByLabel("Right arm port");
  Assert.equal(await Override.inputValue(), "", "automatic: found by USB serial");
  Assert.deepEqual(await Override.locator("option").allTextContents(), ["Automatic · found by USB serial", "FAKE"]);
  await D.Page.keyboard.press("Escape");
  // The emergency stop is the page's one, for both arms.
  Assert.match(await D.Page.locator(".topbar-emergency").getAttribute("data-tip"), /BOTH arms/);
  await D.Close();

  // 4. Hold is not offered for an arm whose servo offsets are not 0 (Aaran, 2026-11-18: Hold on the left arm moved it):
  //    its card and a Motion line say why; with it in scope Hold is disabled; the right arm alone still holds.
  const Offsets = structuredClone(Base);
  Object.assign(Offsets, { arm_connected: true, torque: false, port: "FAKE", motion_fault: null });
  ReadyLeft(Offsets, true);
  Object.assign(Offsets.arms.left, { torque: false, servo_offsets: { shoulder_pan: 85, shoulder_lift: 85, elbow_flex: 85, wrist_flex: -2023, wrist_roll: 795, gripper: 2030 },
    setup: { ready: false, needs: ["servo offsets not 0"], servos: "Position Correction (register 31) not 0: shoulder pan 85. Zero them first", surveyed_at: "2026-11-18T20:01:35" } });
  const E = await Open(() => Offsets, { Scope: "left" });
  await Card(E.Page, "left").locator(".arm-card-state", { hasText: "COAST" }).waitFor();
  Assert.match(await Card(E.Page, "left").locator(".arm-card-select").getAttribute("data-tip"), /Hold is off until its servo offsets are 0/);
  await Attention(E.Page, "left").filter({ hasText: /Hold is off until its servo offsets are 0 \(register 31: shoulder pan 85.*wrist flex -2023/ }).waitFor();
  Assert.equal(await Motion(E.Page, "Hold").isDisabled(), true, "no Hold for the left arm");
  Assert.match(await Motion(E.Page, "Hold").getAttribute("data-tip"), /servo offsets are 0/);
  await E.Page.screenshot({ path: Path.join(Shots, "HoldBlockedLeftOffsets-1600x1000.png") });
  await Pick(E.Page, "Both arms");
  Assert.equal(await Motion(E.Page, "Hold").isDisabled(), true, "nor for both");
  Assert.match(await Motion(E.Page, "Hold").getAttribute("data-tip"), /Pick the other arm/);
  await Pick(E.Page, "Right arm");
  Assert.equal(await Motion(E.Page, "Hold").isDisabled(), false, "the right arm alone holds");
  Mark = E.Sent.length;
  await Motion(E.Page, "Hold").click();
  await Pause(300);
  Assert.deepEqual(Since(E.Sent, Mark).filter(Command => Command.type === "toggle_torque"), [{ type: "toggle_torque", enable: true }]);
  Assert.ok(!E.Sent.some(Command => Command.type === "toggle_torque" && Command.enable === true && Command.arm === "left"), "never Hold for the left arm");
  await E.Close();

  // 5. The smaller window: the top bar's cards, chips and lines fit at 1280x720 (screenshot for the report).
  const F = await Open(() => Both, { Width: 1280, Height: 720 });
  await Card(F.Page, "left").waitFor();
  await Pause(800);
  await F.Page.screenshot({ path: Path.join(Shots, "DashboardBothArms-1280x720.png") });
  // AI mode: the same cards and chips; Arm setup opens on the left there, so the 3D view (on the right) stays beside it.
  await F.Page.getByRole("button", { name: "AI control mode", exact: true }).click();
  await Pause(800);
  Assert.equal(await Chip(F.Page, "AiControl"), "RIGHT ARM", "AI tasks move the right arm");
  await F.Page.screenshot({ path: Path.join(Shots, "DashboardAiMode-1280x720.png") });
  await Card(F.Page, "right").getByRole("button", { name: "Open the right arm setup" }).click();
  await F.Page.locator("[data-arm-setup=right]").waitFor();
  const AiBox = await Drawer(F.Page).boundingBox(), ViewBox = await Canvas(F.Page).boundingBox();
  Assert.ok(AiBox.x < 200 && AiBox.x + AiBox.width <= ViewBox.x + ViewBox.width / 2, `AI mode: Arm setup on the left, the 3D view's centre clear: ${JSON.stringify({ AiBox, ViewBox })}`);
  await F.Page.screenshot({ path: Path.join(Shots, "ArmSetupAiMode-1280x720.png") });
  await F.Page.setViewportSize({ width: 1600, height: 1000 });
  await Pause(600);
  await F.Page.screenshot({ path: Path.join(Shots, "ArmSetupAiMode-1600x1000.png") });
  await F.Page.getByRole("button", { name: "Close arm setup", exact: true }).click();
  await F.Page.screenshot({ path: Path.join(Shots, "DashboardAiMode-1600x1000.png") });
  await F.Page.getByRole("button", { name: "Manual control mode", exact: true }).click();
  await F.Close();

  // 6. A bridge from before (no two_arm_version): one arm, as it was; nothing is ever sent with "arm".
  const Old = structuredClone(Base);
  delete Old.two_arm_version;
  Object.assign(Old, { arm_connected: true, torque: true, port: "FAKE" });
  const G = await Open(() => Old, { Scope: "left" });
  await Pause(1500);
  Assert.equal(await G.Page.locator(".arm-deck, .arm-card, .arm-scope-chip, .arm-attention").count(), 0, "no selector, chips or lines");
  await OtherArm(G.Page, "parked", "");
  await ViewLabels(G.Page, "", []);
  Assert.match(await G.Page.locator(".annunciator").filter({ hasText: "ARM" }).first().textContent(), /ARM\s*ONLINE/);
  await Motion(G.Page, "Coast").click();
  await Motion(G.Page, "Home").click();
  await Pause(300);
  Assert.ok(!G.Sent.some(Command => "arm" in Command));
  Assert.deepEqual(G.Sent.filter(Command => ["toggle_torque", "go_home"].includes(Command.type)), [{ type: "toggle_torque", enable: false }, { type: "go_home" }]);
  Assert.doesNotMatch(await G.Page.locator(".topbar-emergency").getAttribute("data-tip"), /BOTH arms/);
  await G.Close();

  Assert.deepEqual(Errors, []);
  console.log("PASS: one arm selector (LEFT | BOTH | RIGHT cards, BOTH by default, kept across a reload) that Joints, Current position, Target and Motion follow and name in their chips; no per-panel switches; a not-ready left arm shows SETUP and a Motion line, opening its setup; it joins the right arm's connect only when ready, never after a Disconnect; Joints moves the arm chosen; Target, Current position, Send, Set Current and Elbow follow it (the left arm in its own frame, its target and preview ghost where it stands in the 3D view; Both: the last single arm picked); Hold/Coast and Home act on the arms chosen, Set Home on one; Stop and Disconnect cover both; Hold is not offered for an arm whose offsets are not 0; Arm setup shows the same six steps for each arm (every one with why it waits), zeroes offsets only with the arm coasting and ZERO LEFT / ZERO RIGHT typed, and opens beside the 3D view in either mode; the 3D view names both arms and rings the chosen ones; it fits at 1280x720 and 1920x1080; an older bridge sees one arm as before.");
} finally { await Browser.close(); await Server.Close(); }
