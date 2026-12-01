// The page plans the manual target's route ahead once it settles (lib/RoutePrePlan.ts, the bridge's POST /ik/preplan),
// never while it is being edited, and shows "route ready" only for the target the bridge planned. And Home's route
// (POST /home/preplan): asked for while the arm holds still, again every couple of seconds, never while a route runs
// or the arm coasts. Fake bridge only.
import { chromium as Chromium } from "playwright";
import { CadReadyMs, LaunchOptions, StartUiServer, BackendPython } from "./UiTestLib.mjs";
import { execFileSync as Execute } from "node:child_process";
import { fileURLToPath as FilePath } from "node:url";
import Path from "node:path";
import Assert from "node:assert/strict";
const Root = Path.dirname(FilePath(import.meta.url)), Backend = Path.resolve(Root, "../back end");
const State = JSON.parse(Execute(BackendPython(), ["-c", "import json, bridge_server; print(json.dumps(bridge_server.BridgeController().state_snapshot()))"],
  { cwd: Backend, encoding: "utf8" }));
Assert.equal(State.route_preplan_version, "preplan-v1");
Assert.equal(State.home_preplan_version, "home-preplan-v1");
Object.assign(State, { arm_connected: true, torque: true, port: "FAKE", control_age_ms: 20 });
for (const Servo of Object.values(State.servos)) Servo.feedback_ok = true;
const Server = await StartUiServer();
const Browser = await Chromium.launch(LaunchOptions());
const Page = await Browser.newPage({ viewport: { width: 1920, height: 1080 } });
const Errors = [], PrePlans = [], HomePlans = [], Commands = [];
let Answer = null;
Page.on("pageerror", Error => Errors.push(Error.message));
await Page.route("**/bridge-launch/**", Route => Route.fulfill({ json: { ok: true } }));
await Page.route("**/ollama/**", Route => Route.fulfill({ json: { models: [] } }));
await Page.route("**/depth-server/**", Route => Route.fulfill({ json: {} }));
await Page.route("**/session-log/**", Route => Route.fulfill({ json: { ok: true } }));
await Page.route("**:8000/**", async Route => {
  const Url = new URL(Route.request().url());
  if (Url.pathname === "/ports") return Route.fulfill({ json: ["FAKE"] });
  // The bridge's preview: the arm's own pose, reachable (the page only pre-plans a target the bridge previewed).
  if (Url.pathname === "/ik/preview") return Route.fulfill({ json: { ok: true, reachable: true, angles: State.ik_angles,
    joints: State.joint_positions, error_cm: 0, wrist_pitch_reachable: true } });
  if (Url.pathname === "/ik/preplan") {
    PrePlans.push({ At: Date.now(), Body: Route.request().postDataJSON() });
    if (Answer) await Answer;
    return Route.fulfill({ json: { ok: true, ready: true, cached: false, plan_s: 0.3, stages: 2 } });
  }
  if (Url.pathname === "/home/preplan") {
    HomePlans.push({ At: Date.now(), Body: Route.request().postDataJSON() });
    return Route.fulfill({ json: { ok: true, ready: true, cached: HomePlans.length > 1, plan_s: 1.4, stages: 12 } });
  }
  if (Route.request().method() !== "GET") Commands.push(Url.pathname);
  return Route.fulfill({ json: { ok: true, calibrated: false, points: [] } });
});
let Timer;
await Page.routeWebSocket("**/ws", Socket => {
  Socket.send(JSON.stringify(State));
  Timer = setInterval(() => Socket.send(JSON.stringify(State)), 100);
  Socket.onClose(() => clearInterval(Timer));
  Socket.onMessage(Message => Commands.push(JSON.parse(String(Message)).type));
});
const Status = Page.locator(".cad-legend span[role=status]");
try {
  await Page.goto(Server.Url, { waitUntil: "domcontentloaded" });
  await Page.locator("canvas[data-cad-ready=true][data-assembly-ready=true]").waitFor({ timeout: CadReadyMs });
  // Its first settled target is planned ahead once, and shown ready.
  await Page.waitForFunction(() => document.querySelector(".cad-legend span[role=status]")?.dataset.routeReady === "true", null, { timeout: 15000 });
  Assert.match(await Status.innerText(), /route ready/);
  Assert.equal(PrePlans.length, 1);
  for (const Key of ["x", "y", "z", "wrist_pitch"]) Assert.ok(Number.isFinite(PrePlans[0].Body.target[Key]));
  Assert.equal(PrePlans[0].Body.type, "send_ik");
  await Page.waitForTimeout(1000);
  Assert.equal(PrePlans.length, 1, "a target that stays put is planned ahead once");

  // While a typed value is being edited nothing is planned; after it settles, the new target is, and "route ready"
  // waits for the bridge's answer about it.
  let Release; Answer = new Promise(Resolve => { Release = Resolve; });
  const X = Page.getByLabel("Target X", { exact: true });
  await X.focus();
  const Before = Number(await X.inputValue());
  await X.fill(String((Before + 0.5).toFixed(3)));
  await Page.waitForTimeout(700);
  Assert.equal(PrePlans.length, 1, "no pre-plan while the target is being edited");
  Assert.doesNotMatch(await Status.innerText(), /route ready/);
  await X.press("Enter");
  const Deadline = Date.now() + 10000;
  while (PrePlans.length < 2 && Date.now() < Deadline) await Page.waitForTimeout(50);
  Assert.equal(PrePlans.length, 2);
  Assert.notEqual(PrePlans[1].Body.target.x, PrePlans[0].Body.target.x);
  Assert.doesNotMatch(await Status.innerText(), /route ready/, "not ready before the bridge answers for this target");
  Release(); Answer = null;
  await Page.waitForFunction(() => document.querySelector(".cad-legend span[role=status]")?.dataset.routeReady === "true", null, { timeout: 10000 });

  // Home's route: asked for since the arm held still (the right arm, so no arm is named), and again every couple of
  // seconds, one question at a time.
  const Until = async (Done, Ms) => { const End = Date.now() + Ms; while (!Done() && Date.now() < End) await Page.waitForTimeout(50); return Done(); };
  Assert.ok(HomePlans.length >= 1, "Home's route was planned ahead while the arm held still");
  Assert.deepEqual(HomePlans[0].Body, {});
  const Asked = HomePlans.length;
  Assert.ok(await Until(() => HomePlans.length >= Asked + 2, 6000), "asked again every couple of seconds");
  const Gaps = HomePlans.slice(1).map((Each, Index) => Each.At - HomePlans[Index].At);
  Assert.ok(Math.min(...Gaps) > 1500 && Math.max(...Gaps) < 4000, `Home asked every 2 s or so: ${Gaps}`);

  // A route running (or the arm coasting) plans nothing and shows nothing ready.
  State.motion_route = { stage: 1, stages: 2 };
  await Page.waitForFunction(() => document.querySelector(".cad-legend span[role=status]")?.dataset.routeReady !== "true", null, { timeout: 5000 });
  await Page.waitForTimeout(300);
  const WhileMoving = HomePlans.length;
  await Page.waitForTimeout(3000);
  Assert.equal(HomePlans.length, WhileMoving, "no Home route is planned ahead while a route runs");
  // At rest again, Home's route is asked for at once (after the settle time), not at the next refresh.
  const Stopped = Date.now();
  State.motion_route = null;
  Assert.ok(await Until(() => HomePlans.length > WhileMoving, 1500), "Home planned ahead again once the arm stopped");
  Assert.ok(HomePlans.at(-1).At - Stopped < 1500);
  // Coasting: there is nothing to plan Home from.
  State.torque = false;
  await Page.waitForTimeout(500);
  const Coasting = HomePlans.length;
  await Page.waitForTimeout(2600);
  Assert.equal(HomePlans.length, Coasting, "no Home route is planned ahead while the arm coasts");
  State.torque = true;
  Assert.deepEqual(Commands.filter(Type => ["send_ik", "go_home", "move_servo"].includes(Type)), [], "planning ahead never sends a motion");
  Assert.deepEqual(Errors, []);
  console.log(`PASS: ${PrePlans.length} pre-plans, none while editing, "route ready" only for the planned target; `
    + `Home planned ahead ${HomePlans.length} times, never while a route ran or the arm coasted`);
} finally {
  clearInterval(Timer);
  await Browser.close();
  await Server.Close();
}
