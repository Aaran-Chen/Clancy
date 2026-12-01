import { chromium as Chromium } from "playwright";
import { CadReadyMs, LaunchOptions, StartUiServer, BackendPython } from "./UiTestLib.mjs";
import { execFileSync as Execute } from "node:child_process";
import { fileURLToPath as FilePath } from "node:url";
import Path from "node:path";
import Assert from "node:assert/strict";

// Settings > AI framework in a real task (src/lib/SpatialGrounding.ts through App.tsx): with Base Qwen, the default, a
// task asks the bridge nothing new (no /spatial/point) and binds its object as it always did; with Qwen + Spatial the
// pointing stage runs on the depth camera's capture after /locate, seeds the task object the locator did not pick,
// falls back to Base on low confidence, sends the pointing model chosen in Settings, and the task log and the session
// record say so. The bridge, the depth camera and the model are mocked; the model only asks, so nothing moves.
// It serves this checkout on 5191-5199 (UiTestLib.mjs).
const Root = Path.dirname(FilePath(import.meta.url)), Backend = Path.resolve(Root, "../back end");
const Python = BackendPython();
const State = JSON.parse(Execute(Python, ["-c", "import json, bridge_server; print(json.dumps(bridge_server.BridgeController().state_snapshot()))"], { cwd: Backend, encoding: "utf8" }));
Object.assign(State, { arm_connected: true, torque: true, port: "FAKE", motion_epoch: 5, motion_route: null, motion_fault: null });
delete State.contact_stop_version;
for (const Servo of Object.values(State.servos)) Servo.moving = false;
const Jpeg = Buffer.from(Execute(Python, ["-c", `import base64, cv2, numpy as np
Frame = np.full((720, 1280, 3), 90, np.uint8); cv2.rectangle(Frame, (560, 300), (620, 340), (20, 20, 20), -1)
print(base64.b64encode(cv2.imencode('.jpg', Frame)[1]).decode())`], { encoding: "utf8" }).trim(), "base64");

const Server = await StartUiServer();
const Browser = await Chromium.launch(LaunchOptions());
const Page = await Browser.newPage({ viewport: { width: 1600, height: 1000 } });
const Errors = [], Completions = [], Events = [], Timers = new Set(), SpatialBodies = [], LocateBodies = [];
const Pause = Milliseconds => new Promise(Resolve => setTimeout(Resolve, Milliseconds));
Page.on("pageerror", Error => Errors.push(Error.message));
await Page.addInitScript(() => {
  Object.defineProperty(Navigator.prototype, "webdriver", { get: () => false });  // the session record, for this test
  localStorage.setItem("SO101.ViewSettings.v1", JSON.stringify({ CameraSource: "Depth" }));
  window.Notices = [];
  new MutationObserver(() => document.querySelectorAll(".hud-notice p").forEach(Element => {
    if (!window.Notices.includes(Element.textContent)) window.Notices.push(Element.textContent);
  })).observe(document, { childList: true, subtree: true, characterData: true });
});
await Page.route("**/session-log/**", Route => { Events.push({ ...Route.request().postDataJSON(), At: Date.now() }); return Route.fulfill({ json: { ok: true } }); });
await Page.route("**/bridge-launch/**", Route => Route.fulfill({ json: { ok: true } }));
await Page.route("**/depth-server/**", Route => Route.fulfill({ json: {} }));
let Replies = [];
const Preloads = [];
await Page.route("**/ollama/**", async Route => {
  const Url = new URL(Route.request().url());
  if (Url.pathname.endsWith("/tags")) return Route.fulfill({ json: { models: [{ name: "SpatialTest", size: 1000 }] } });
  if (Url.pathname.endsWith("/show")) return Route.fulfill({ json: { capabilities: ["vision"] } });
  if (Url.pathname.endsWith("/ps")) return Route.fulfill({ json: { models: [{ name: "SpatialTest", context_length: 32768 }] } });
  if (!Url.pathname.endsWith("/api/chat")) return Route.fulfill({ json: { data: [{ id: "SpatialTest" }] } });
  const Body = Route.request().postDataJSON();
  if (Body.options?.num_predict === 1 && Body.messages.at(-1)?.role === "assistant") return Route.fulfill({ json: { model: Body.model, message: { role: "assistant", content: "" }, done: true, done_reason: "length" } });
  if (Body.messages.length === 0) { Preloads.push(Body); return Route.fulfill({ json: { model: Body.model, message: { role: "assistant", content: "" }, done: true, done_reason: "load" } }); }
  Completions.push({ At: Date.now(), Text: Body.messages.filter(Message => Message.role === "user" && Message.content).at(-1).content });
  const Reply = Replies.shift() ?? { response_to_user: "Which one?", task_status: "ask", motion_proposal: null };
  return Route.fulfill({ json: { model: Body.model, message: { role: "assistant", content: JSON.stringify(Reply) }, done: true, done_reason: "stop", prompt_eval_count: 10, eval_count: 5 } }).catch(() => {});
});

// The bridge: one depth frame (seq 7), the locator finds two objects and picks neither; the pointing stage answers Point.
const CameraCheck = { ok: true, angle_deg: 0.06, offset_cm: 0.004, reason: "desk matches the calibration", reference_fitted_at: "2026-11-17T10:00:00", seq: 7 };
const Row = ([label, x, y, size_cm]) => ({ label, x, y, z: -2.3, top_z: 1.2, height_cm: 3.5, size_cm, method: "depth", extrapolated: false, support_branch: "desk",
  support_measured: true, support_z_measured: -2.3, refined: false, task_match: false, task_query_only: false, valid_fraction: 0.95, outside_calibration_cm: 0 });
const Locate = { ok: true, rms_cm: 0.3, camera_check: CameraCheck, withheld: [], objects: [["small block", -5, 35, [2, 4]], ["mug", 6, 40, [8, 8]]].map(Row) };
let Point = null;
const At = (x, y, Confidence) => ({ grid: [470, 450], confidence: Confidence, pixel: [601.6, 324], depth_cm: 52.1, display_cm: { x, y, z: 0.4 }, lift_error: null });
await Page.route("**:8000/**", async Route => {
  const Url = new URL(Route.request().url()), After = Number(Url.searchParams.get("after") ?? 0);
  if (Url.pathname === "/ports") return Route.fulfill({ json: [] });
  if (Url.pathname === "/ik/preview") return Route.fulfill({ json: { ok: false } });
  if (Url.pathname === "/depthcam/status") return Route.fulfill({ json: { ok: true, available: true, running: true, seq: 7, fps: 30, calibrated: true, version: "orbbec-v2" } });
  if (Url.pathname === "/depthcam/frame.jpg") return After >= 7 ? Route.fulfill({ status: 204 })
    : Route.fulfill({ body: Jpeg, contentType: "image/jpeg", headers: { "X-Frame-Seq": "7", "Access-Control-Expose-Headers": "X-Frame-Seq" } });
  if (Url.pathname === "/depthcam/depth") return Route.fulfill({ json: { ok: false, error: "no depth image in this test" } });
  if (Url.pathname === "/locate") { LocateBodies.push(Route.request().postDataJSON()); return Route.fulfill({ json: Locate }).catch(() => {}); }
  if (Url.pathname === "/spatial/point") { SpatialBodies.push(Route.request().postDataJSON()); return Route.fulfill({ json: Point }).catch(() => {}); }
  return Route.fulfill({ json: { ok: true, calibrated: false, points: [], point_count: 0 } });
});
await Page.routeWebSocket("**/ws", Connected => {
  Connected.send(JSON.stringify(State));
  const Timer = setInterval(() => Connected.send(JSON.stringify(State)), 100); Timers.add(Timer);
  Connected.onClose(() => { clearInterval(Timer); Timers.delete(Timer); });
  Connected.onMessage(() => Connected.send(JSON.stringify({ type: "status", ok: true, text: "OK" })));
});

const Submit = async Text => {
  await Page.getByPlaceholder("Describe a task or movement").fill(Text);
  await Page.getByRole("button", { name: "Send to AI", exact: true }).click();
};
const WaitFor = async (Condition, Message, TimeoutMs = 30000) => {
  const Started = Date.now();
  while (!(await Condition())) {
    if (Date.now() - Started > TimeoutMs) throw new Error(`Timed out: ${Message}\nAI panel: ${await Page.locator(".ai-panel").innerText().catch(() => "")}`);
    await Pause(50);
  }
};
const Since = () => Date.now();
const After = (Type, From) => Events.filter(Event => Event.type === Type && Event.At >= From);
const Notices = () => Page.evaluate(() => window.Notices);
const Task = async Text => {
  const From = Since();
  await Submit(Text);
  await WaitFor(async () => After("task_end", From).length > 0, `"${Text}" ends`);
  return From;
};
try {
  await Page.goto(Server.Url, { waitUntil: "domcontentloaded" });
  await Page.locator("canvas[data-cad-ready=true][data-assembly-ready=true]").waitFor({ timeout: CadReadyMs });
  await Page.getByRole("button", { name: "AI control mode", exact: true }).click();
  await Page.waitForFunction(() => document.querySelector(".camera-window video, video")?.videoWidth === 1280, null, { timeout: 20000 });
  await Page.locator('.ai-companion[data-state="ready"]').waitFor();
  await WaitFor(async () => Preloads.length === 1, "the model warm-up");

  // Base Qwen, the default: nothing new is asked, and the task binds the object by its name as before.
  Assert.equal(await Page.evaluate(() => localStorage.getItem("SO101.AiFramework")), null);
  let From = await Task("grab the small block");
  Assert.equal(LocateBodies.at(-1).depth_seq, 7, "the depth camera's capture");
  Assert.equal(SpatialBodies.length, 0, "Base Clancy never calls the pointing stage");
  Assert.equal(After("spatial_grounding", From).length, 0);
  Assert.ok((await Notices()).includes("AI framework: Base Clancy"));
  Assert.ok(After("task_object_bound", From).some(Event => Event.measured_label === "small block" && Event.source === "name"), JSON.stringify(After("task_object_bound", From)));

  // Qwen + Spatial: "the black thing" names no label; the point on the small block makes it the task object.
  await Page.evaluate(() => localStorage.setItem("SO101.AiFramework", "spatial"));
  Point = { ok: true, model: "SpatialTest", seq: 7, found: true, target: At(-4.6, 35.4, 0.86), grasp: At(-5, 35, 0.8), duration_ms: 1800 };
  From = await Task("grab the black thing");
  Assert.equal(SpatialBodies.length, 1);
  Assert.deepEqual({ ...SpatialBodies[0], image: typeof SpatialBodies[0].image }, { image: "string", depth_seq: 7, mirrored: SpatialBodies[0].mirrored,
    phrase: "black thing", label: "black thing", model: "SpatialTest" });
  Assert.match(SpatialBodies[0].image, /^data:image\/jpeg;base64,/);
  const [Seeded] = After("spatial_grounding", From);
  Assert.equal(Seeded.verdict, "seeded");
  Assert.equal(Seeded.object_label, "small block");
  Assert.equal(Seeded.grasp_on_object, true);
  Assert.ok(After("task_object_bound", From).some(Event => Event.measured_label === "small block" && Event.source === "query"), JSON.stringify(After("task_object_bound", From)));
  Assert.match(Completions.at(-1).Text, /TASK OBJECT "black thing": detected this check-in/);
  const Said = await Notices();
  Assert.ok(Said.includes("AI framework: Clancy + Spatial"), Said.join("\n"));
  Assert.ok(Said.some(Text => /^Clancy \+ Spatial: picked the task object from the point, .*"small block".*1\.8 s$/.test(Text)), Said.join("\n"));
  // The episode gets the same record: every session event goes to the bridge's /dataset/event as well (TrainingData.ts).

  // Unsure: the stage falls back to Base and says why; the pointing model chosen in Settings is the one asked.
  await Page.evaluate(() => localStorage.setItem("SO101.SpatialModel", "clancy-pointer:7b"));
  Point = { ok: true, model: "clancy-pointer:7b", seq: 7, found: true, target: At(-5, 35, 0.2), grasp: null, duration_ms: 900 };
  From = await Task("grab the black thing");
  Assert.equal(SpatialBodies.at(-1).model, "clancy-pointer:7b");
  const [Unsure] = After("spatial_grounding", From);
  Assert.equal(Unsure.verdict, "fallback");
  Assert.match(Unsure.reason, /unsure \(confidence 0\.20/);
  Assert.ok((await Notices()).some(Text => /^Clancy \+ Spatial fell back to Base: the pointing model is unsure/.test(Text)));
  // A failed stage too: the task goes on with the locator's result.
  Point = { ok: false, error_code: "model_failed", error: "Ollama request failed: refused" };
  From = await Task("grab the small block");
  Assert.equal(After("spatial_grounding", From)[0].error_code, "model_failed");
  Assert.ok(After("task_object_bound", From).some(Event => Event.measured_label === "small block" && Event.source === "name"));

  Assert.deepEqual(Errors, []);
  console.log("PASS TestSpatialGroundingUi: Base Clancy asks nothing new; Clancy + Spatial seeds the task object from the point, falls back when unsure or failed, asks the chosen pointing model, and logs it");
} finally {
  for (const Timer of Timers) clearInterval(Timer);
  await Browser.close();
  await Server.Close();
}
