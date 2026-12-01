import { chromium as Chromium } from "playwright";
import { CadReadyMs, LaunchOptions, StartUiServer, BackendPython } from "./UiTestLib.mjs";
import { execFileSync as Execute } from "node:child_process";
import { fileURLToPath as FilePath } from "node:url";
import Path from "node:path";
import Assert from "node:assert/strict";

// Settings > AI framework > the skills frameworks (src/lib/Skills.ts through TrainingDataSettings.tsx and App.tsx).
// Clancy + SmolVLA (the stored value "skills"): the choice is there among the four and Base stays the default; the sign-off
// button stays disabled until the exact phrase and then sends the sign_off command (and Withdraw its withdrawal); a busy
// run shows the AI Control card's skill run card (its one-line status, detail and a Stop); a task under it sends only {type: "skill", action: "start",
// policy: "smolvla"} and ends with the run (a dry run), and a run the bridge hands back goes on into the Base loop with the
// same prompt. Clancy + π0.5 (the stored value "pi05"): the same pipeline on the other skill policy. Its start names
// policy "pi05"; its readiness and sign-off are its own (SmolVLA signed off shows nothing signed off there); on the base
// checkpoint it says "not trained yet", offers no sign-off and runs dry; the strip, the log and the session record say
// π0.5 ran; and on a bridge from before π0.5 nothing is started and the task runs on Base.
// Split reach (back end/SkillReach.py): Settings has its toggle (on by default, one for both skills frameworks) and its
// standoff (2 cm by default, 1 to 6), stored in the browser and sent with each start beside the wrist preset; the strip
// shows the skill's two phases, "Reaching (IK)" then "Policy", with the pre-pose (planned only in a dry run, reached, or
// refused and why) and the ended skill's times; a bridge from before it shows none of that.
// The bridge, the depth camera and the model are mocked; the model only asks, so nothing moves. It serves this checkout on
// 5191-5199 (UiTestLib.mjs).
const Root = Path.dirname(FilePath(import.meta.url)), Backend = Path.resolve(Root, "../back end");
const Python = BackendPython();
const State = JSON.parse(Execute(Python, ["-c", "import json, bridge_server; print(json.dumps(bridge_server.BridgeController().state_snapshot()))"], { cwd: Backend, encoding: "utf8" }));
Object.assign(State, { arm_connected: true, torque: true, port: "FAKE", motion_epoch: 5, motion_route: null, motion_fault: null });
delete State.contact_stop_version;
for (const Servo of Object.values(State.servos)) Servo.moving = false;
const Jpeg = Buffer.from(Execute(Python, ["-c", `import base64, cv2, numpy as np
Frame = np.full((720, 1280, 3), 90, np.uint8); cv2.rectangle(Frame, (560, 300), (620, 340), (20, 20, 20), -1)
print(base64.b64encode(cv2.imencode('.jpg', Frame)[1]).decode())`], { encoding: "utf8" }).trim(), "base64");

// The bridge's skills block (SkillRunner.Runner.State), changed by the test and by the commands the page sends.
const Idle = { version: "skills-v1", state: "idle", task: "", skill: "", arm: "", subtask: "", text: "", hand_back: "", chunks: 0, moved: false,
  dry_run: true, busy: false, history: [], timings: [], needs: ["start the skill policy server (SkillPolicyServer.py; http://127.0.0.1:8010: refused)"],
  signed_off: false, sign_off_why: "no sign-off" };
let Skill = { ...Idle };
// The same block from a bridge that runs both skill policies (skills.policies): SmolVLA signed off on a trained
// checkpoint, π0.5 up on its base checkpoint (not trained, so not signed off and not signable).
const Pi05Note = "the π0.5 base checkpoint (lerobot/pi05_base) is not fine-tuned on SO-101 data yet";
const Both = { ...Idle, needs: [], common_needs: [], signed_off: true, sign_off_why: "", policy: "", policies: {
  smolvla: { label: "SmolVLA", needs: [], signed_off: true, sign_off_why: "", trained: true, note: "", model: "smolvla" },
  pi05: { label: "π0.5", needs: [], signed_off: false, sign_off_why: `${Pi05Note}: dry runs only`, trained: false, note: Pi05Note, model: "pi05" } } };
const DatasetTasks = [];   // the body of every POST /dataset/task (the training-data episode's signals)
const ViewFetches = [];   // the query of every GET /skills/view.jpg
let OnStart = null;   // what the fake runner does with a start: (Message) => void

const Server = await StartUiServer();
const Browser = await Chromium.launch(LaunchOptions());
const Page = await Browser.newPage({ viewport: { width: 1600, height: 1000 } });
const Errors = [], Completions = [], Events = [], Timers = new Set(), Sent = [];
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
const Preloads = [];
await Page.route("**/ollama/**", async Route => {
  const Url = new URL(Route.request().url());
  if (Url.pathname.endsWith("/tags")) return Route.fulfill({ json: { models: [{ name: "SkillsTest", size: 1000 }] } });
  if (Url.pathname.endsWith("/show")) return Route.fulfill({ json: { capabilities: ["vision"] } });
  if (Url.pathname.endsWith("/ps")) return Route.fulfill({ json: { models: [{ name: "SkillsTest", context_length: 32768 }] } });
  if (!Url.pathname.endsWith("/api/chat")) return Route.fulfill({ json: { data: [{ id: "SkillsTest" }] } });
  const Body = Route.request().postDataJSON();
  if (Body.options?.num_predict === 1 && Body.messages.at(-1)?.role === "assistant") return Route.fulfill({ json: { model: Body.model, message: { role: "assistant", content: "" }, done: true, done_reason: "length" } });
  if (Body.messages.length === 0) { Preloads.push(Body); return Route.fulfill({ json: { model: Body.model, message: { role: "assistant", content: "" }, done: true, done_reason: "load" } }); }
  Completions.push({ At: Date.now(), Text: Body.messages.filter(Message => Message.role === "user" && Message.content).at(-1).content });
  const Reply = { response_to_user: "Which one?", task_status: "ask", motion_proposal: null };
  return Route.fulfill({ json: { model: Body.model, message: { role: "assistant", content: JSON.stringify(Reply) }, done: true, done_reason: "stop", prompt_eval_count: 10, eval_count: 5 } }).catch(() => {});
});
const CameraCheck = { ok: true, angle_deg: 0.06, offset_cm: 0.004, reason: "desk matches the calibration", reference_fitted_at: "2026-11-17T10:00:00", seq: 7 };
const Row = ([label, x, y, size_cm]) => ({ label, x, y, z: -2.3, top_z: 1.2, height_cm: 3.5, size_cm, method: "depth", extrapolated: false, support_branch: "desk",
  support_measured: true, support_z_measured: -2.3, refined: false, task_match: false, task_query_only: false, valid_fraction: 0.95, outside_calibration_cm: 0 });
const Locate = { ok: true, rms_cm: 0.3, camera_check: CameraCheck, withheld: [], objects: [["small block", -5, 35, [2, 4]], ["mug", 6, 40, [8, 8]]].map(Row) };
await Page.route("**:8000/**", async Route => {
  const Url = new URL(Route.request().url()), After = Number(Url.searchParams.get("after") ?? 0);
  if (Url.pathname === "/ports") return Route.fulfill({ json: [] });
  if (Url.pathname === "/ik/preview") return Route.fulfill({ json: { ok: false } });
  if (Url.pathname === "/depthcam/status") return Route.fulfill({ json: { ok: true, available: true, running: true, seq: 7, fps: 30, calibrated: true, version: "orbbec-v2" } });
  if (Url.pathname === "/depthcam/frame.jpg") return After >= 7 ? Route.fulfill({ status: 204 })
    : Route.fulfill({ body: Jpeg, contentType: "image/jpeg", headers: { "X-Frame-Seq": "7", "Access-Control-Expose-Headers": "X-Frame-Seq" } });
  if (Url.pathname === "/depthcam/depth") return Route.fulfill({ json: { ok: false, error: "no depth image in this test" } });
  if (Url.pathname === "/skills/view.jpg") { ViewFetches.push(Url.search); return Route.fulfill({ body: Jpeg, contentType: "image/jpeg" }); }
  if (Url.pathname === "/locate") return Route.fulfill({ json: Locate }).catch(() => {});
  if (Url.pathname === "/dataset/task") { DatasetTasks.push({ ...Route.request().postDataJSON(), At: Date.now() }); return Route.fulfill({ json: { ok: true, recording: true } }); }
  return Route.fulfill({ json: { ok: true, calibrated: false, points: [], point_count: 0 } });
});
await Page.routeWebSocket("**/ws", Connected => {
  const Push = () => Connected.send(JSON.stringify({ ...State, skills: Skill }));
  Push();
  const Timer = setInterval(Push, 100); Timers.add(Timer);
  Connected.onClose(() => { clearInterval(Timer); Timers.delete(Timer); });
  Connected.onMessage(Text => {
    const Message = JSON.parse(String(Text));
    Sent.push({ ...Message, At: Date.now() });
    let Reply = "OK";
    // A sign-off is its policy's alone: on a bridge with skills.policies only that policy's entry changes (the top level
    // is SmolVLA's); a bridge from before π0.5 has the one, SmolVLA's, at the top level.
    const Signed = (Yes, Why) => {
      const Top = { signed_off: Yes, sign_off_why: Why };
      if (!Skill.policies) return { ...Skill, ...Top };
      const Policy = Message.policy ?? "smolvla";
      return { ...Skill, ...(Policy === "smolvla" ? Top : {}), policies: { ...Skill.policies, [Policy]: { ...Skill.policies[Policy], ...Top } } };
    };
    if (Message.type === "skill" && Message.action === "sign_off") { Skill = Signed(true, ""); Reply = "Signed off"; }
    if (Message.type === "skill" && Message.action === "withdraw_sign_off") { Skill = Signed(false, "no sign-off"); Reply = "Sign-off withdrawn: skills run dry"; }
    if (Message.type === "skill" && Message.action === "stop") Skill = { ...Skill, busy: false, state: "stopped", text: "Stopped: Stop pressed" };
    if (Message.type === "skill" && Message.action === "start") { OnStart?.(Message); Reply = "Skill run started (dry: no sign-off)"; }
    Connected.send(JSON.stringify({ type: "status", ok: true, text: Reply }));
  });
});

const Submit = async Text => {
  await Page.getByPlaceholder("Describe a task or movement").fill(Text);
  await Page.getByRole("button", { name: "Send to AI", exact: true }).click();
};
const WaitFor = async (Condition, Message, TimeoutMs = 30000) => {
  const Started = Date.now();
  while (!(await Condition())) {
    if (Date.now() - Started > TimeoutMs) throw new Error(`Timed out: ${Message}\nAI panel: ${await Page.locator(".ai-panel").innerText().catch(() => "")}\nNotices: ${(await Notices().catch(() => [])).join("\n")}`);
    await Pause(50);
  }
};
const After = (Type, From) => Events.filter(Event => Event.type === Type && Event.At >= From);
const Notices = () => Page.evaluate(() => window.Notices);
const SkillSent = (Action, From = 0) => Sent.filter(Message => Message.type === "skill" && Message.action === Action && Message.At >= From);
const Motion = From => Sent.filter(Message => Message.At >= From && ["send_ik", "move_servo", "go_home", "send_joint_motion", "move_joints"].includes(Message.type));
try {
  await Page.goto(Server.Url, { waitUntil: "domcontentloaded" });
  await Page.locator("canvas[data-cad-ready=true][data-assembly-ready=true]").waitFor({ timeout: CadReadyMs });
  await Page.getByRole("button", { name: "AI control mode", exact: true }).click();
  await Page.waitForFunction(() => document.querySelector(".camera-window video, video")?.videoWidth === 1280, null, { timeout: 20000 });
  await Page.locator('.ai-companion[data-state="ready"]').waitFor();
  await WaitFor(async () => Preloads.length === 1, "the model warm-up");

  // Settings: the choice is there, Base is the default; choosing Qwen + Skills shows the status and the sign-off.
  Assert.equal(await Page.evaluate(() => localStorage.getItem("SO101.AiFramework")), null);
  await Page.getByRole("button", { name: "Settings", exact: true }).click();
  const Choice = Page.getByLabel("AI framework", { exact: true });
  Assert.equal(await Choice.inputValue(), "base");
  Assert.deepEqual(await Choice.locator("option").allTextContents(), ["Base Clancy", "Clancy + Spatial", "Clancy + SmolVLA", "Clancy + π0.5"]);
  Assert.equal(await Page.locator(".settings-skills").count(), 0, "nothing of skills under Base");
  await Choice.selectOption("skills");
  Assert.equal(await Page.evaluate(() => localStorage.getItem("SO101.AiFramework")), "skills");
  const Group = Page.getByRole("group", { name: "Clancy + SmolVLA" });
  await Group.waitFor();
  Assert.match(await Group.locator("[data-skills-status]").innerText(), /^Not ready: start the skill policy server/);
  Assert.match(await Group.locator("[data-skills-policy]").innerText(), /not ready \(start the skill policy server/);
  Assert.match(await Group.innerText(), /Without the sign-off skill runs are dry: Qwen plans, the policy proposes, every check runs, and nothing moves/);
  Assert.equal(await Group.locator("[data-skills-signoff]").getAttribute("data-skills-signoff"), "no");
  // SKILLS_SHOTS=<folder>: pictures of the Settings section and the strip, to look at (nothing checks them).
  if (process.env.SKILLS_SHOTS) {
    await Group.scrollIntoViewIfNeeded();
    await Pause(600);
    await Page.screenshot({ path: Path.join(process.env.SKILLS_SHOTS, "skills-settings.png") });
  }
  const SignOff = Group.getByRole("button", { name: "Sign off", exact: true });
  const Phrase = Group.getByLabel("Skill sign-off phrase");
  Assert.equal(await SignOff.isDisabled(), true, "disabled with nothing typed");
  for (const Typed of ["I have a hand on stop", "I have a hand on Stop.", "I have a hand"]) {
    await Phrase.fill(Typed);
    Assert.equal(await SignOff.isDisabled(), true, `disabled for "${Typed}"`);
  }
  Assert.equal(SkillSent("sign_off").length, 0);
  await Phrase.fill("I have a hand on Stop");
  Assert.equal(await SignOff.isDisabled(), false);
  await SignOff.click();
  await WaitFor(async () => SkillSent("sign_off").length === 1, "the sign_off command");
  Assert.equal(SkillSent("sign_off")[0].phrase, "I have a hand on Stop");
  Assert.equal(SkillSent("sign_off")[0].policy, "smolvla", "the sign-off names the policy it is for");
  const Withdraw = Group.getByRole("button", { name: "Withdraw sign-off", exact: true });
  await Withdraw.waitFor();
  Assert.equal(await Group.locator("[data-skills-signoff]").getAttribute("data-skills-signoff"), "yes");
  await Withdraw.click();
  await WaitFor(async () => SkillSent("withdraw_sign_off").length === 1, "the withdraw_sign_off command");
  Assert.equal(SkillSent("withdraw_sign_off")[0].policy, "smolvla");
  await SignOff.waitFor();

  // Split reach (lib/AiFramework.ts): on by default, a toggle to turn it off, and its standoff, 2 cm by default and kept
  // within 1 to 6, both stored in this browser. This bridge's state says nothing of split reach (a bridge from before
  // it), and the note says so.
  const Split = Group.getByRole("checkbox", { name: "Split reach", exact: true });
  const Standoff = Group.getByRole("slider", { name: "Split reach standoff", exact: true });
  const SplitNote = Group.locator("[data-skills-split-reach]");
  const StoredSplit = () => Page.evaluate(() => [localStorage.getItem("SO101.SkillSplitReach"), localStorage.getItem("SO101.SkillStandoffCm")]);
  Assert.equal(await Split.isChecked(), true, "on by default");
  Assert.equal(await Standoff.inputValue(), "2");
  Assert.deepEqual(await Standoff.evaluate(Slider => [Slider.min, Slider.max, Slider.step, Slider.disabled]), ["1", "6", "0.5", false]);
  Assert.deepEqual(await StoredSplit(), [null, null], "the defaults store nothing");
  Assert.match(await Standoff.locator("xpath=..").innerText(), /Standoff\s*2\.0 cm/);
  Assert.equal(await SplitNote.getAttribute("data-skills-split-reach"), "on");
  Assert.match(await SplitNote.innerText(), /^This bridge does not do split reach yet \(load the bridge update\): skills run as before\. Before a pick, place or push the arm's own IK takes the hand, as an ordinary checked move at the throttle's speed, to a pre-pose 2\.0 cm from where contact begins \(default 2 cm\); the policy starts there\./);
  Assert.match(await SplitNote.innerText(), /Out of reach or refused, the task goes back to Base\. A dry run plans and shows it; nothing moves\. For both skills frameworks, from the next task you send\.$/);
  await Standoff.press("End");
  await WaitFor(async () => (await StoredSplit())[1] === "6", "the standoff stops at 6 cm");
  Assert.match(await Standoff.locator("xpath=..").innerText(), /Standoff\s*6\.0 cm/);
  await Standoff.press("ArrowRight");
  Assert.equal(await Standoff.inputValue(), "6", "never past 6 cm");
  await Standoff.press("Home");
  await WaitFor(async () => (await StoredSplit())[1] === "1", "the standoff stops at 1 cm");
  await Standoff.press("ArrowLeft");
  Assert.equal(await Standoff.inputValue(), "1", "never under 1 cm");
  for (let Step = 0; Step < 5; Step += 1) await Standoff.press("ArrowRight");
  await WaitFor(async () => (await StoredSplit())[1] === "3.5", "the standoff at 3.5 cm");
  Assert.match(await SplitNote.innerText(), /to a pre-pose 3\.5 cm from where contact begins/);
  // Off: stored, the standoff has nothing to set, and the note says what a skill then does.
  await Split.uncheck();
  await WaitFor(async () => (await StoredSplit())[0] === "off", "split reach stored off");
  Assert.equal(await Standoff.isDisabled(), true);
  Assert.equal(await SplitNote.getAttribute("data-skills-split-reach"), "off");
  Assert.match(await SplitNote.innerText(), /Off: the policy does the whole motion, as before split reach\. For both skills frameworks, from the next task you send\.$/);
  await Split.check();
  await WaitFor(async () => (await StoredSplit())[0] === null, "split reach back on");
  Assert.equal(await Standoff.isDisabled(), false);
  if (process.env.SKILLS_SHOTS) {
    await Split.scrollIntoViewIfNeeded();
    await Pause(400);
    await Page.screenshot({ path: Path.join(process.env.SKILLS_SHOTS, "split-reach-settings.png") });
  }
  await Page.getByRole("button", { name: "Close settings" }).click();

  // A busy run: the skill run card's one-line status (in the AI Control card), and its Stop.
  Skill = { ...Idle, needs: [], state: "running", busy: true, task: "pick up the cup", skill: "pick", arm: "right", text: "picking the cup", chunks: 2 };
  const Strip = Page.locator(".skills-strip");
  await Strip.waitFor();
  Assert.match(await Strip.innerText(), /Clancy \+ SmolVLA picking the cup \[pick, right arm\], 2 chunks \(dry run: nothing moves\)/);
  Assert.equal(await Strip.locator(".skills-view").count(), 0, "nothing sent to the policy yet: no frame shown");

  // The skill's two phases (components/SkillPhases.tsx): "Reaching (IK)", the bridge's own checked move to the pre-pose
  // (split reach), then "Policy". A bridge from before split reach says nothing of it: no phases row.
  const Phases = Strip.locator(".skills-phases");
  Assert.equal(await Phases.count(), 0, "nothing of split reach from an older bridge");
  const Chip = Name => Phases.locator(`[data-phase-name="${Name}"]`);
  const Marks = async () => [await Chip("reach").getAttribute("data-state"), await Chip("policy").getAttribute("data-state")].join();
  // The two lines under the chips: "reach" (the pre-pose, or why there is none) and "times" (the ended skill's).
  const Line = async Name => (await Phases.locator(`small[data-phase-detail="${Name}"]`).innerText({ timeout: 500 }).catch(() => "")).replace(/\s+/g, " ").trim();
  const Detail = async () => [await Line("reach"), await Line("times")].join(" | ");
  const Busy = { ...Skill };
  // Reaching: the bridge plans the pre-pose, then makes the reach.
  Skill = { ...Busy, split_reach: true, standoff_cm: 2, phase: "reach", chunks: 0, text: "Reaching (IK): planning the pre-pose for the pick", reach: null, phases: [] };
  await Phases.waitFor();
  Assert.deepEqual([await Chip("reach").innerText(), await Chip("policy").innerText()], ["Reaching (IK)", "Policy"]);
  await WaitFor(async () => (await Marks()) === "active,idle", "the reach is the phase now");
  Assert.deepEqual([await Phases.getAttribute("data-phase"), await Phases.getAttribute("data-split-reach")], ["reach", "on"]);
  Assert.equal(await Detail(), " | ", "no pre-pose yet, no times");
  const Pose = { skill: "pick", arm: "right", ok: true, why: "", words: "2 cm above the grasp spot", standoff_cm: 2, wrist_pitch: -45, point_cm: { x: -11.1, y: 28.2, z: 5.32 },
    planned: true, sent: true, dry_run: false, stages: 4, plan_ms: 390, reach_ms: null, settle_ms: null, blended: null };
  const Times = { skill: "pick", split_reach: true, plan_ms: 390, reach_ms: null, settle_ms: 0, handoff_ms: null, blended: null, looks: 0, look_ms: 0, chunks: 0, chunk_ms: 0,
    policy_ms: null, total_ms: 400, ended: "ended" };
  const Where = "Pre-pose (pick): 2 cm above the grasp spot, X -11.1 Y 28.2 Z 5.3 cm, wrist -45°";
  Skill = { ...Skill, text: "Reaching (IK): 2 cm above the grasp spot, wrist -45 deg", reach: Pose };
  await WaitFor(async () => (await Detail()) === `${Where}; reaching | `, "the pre-pose while the arm reaches");
  Assert.match((await Strip.innerText()).replace(/\s+/g, " "), /Clancy \+ SmolVLA Reaching \(IK\): 2 cm above the grasp spot, wrist -45 deg \[pick, right arm\] \(dry run: nothing moves\)/);
  // The short settle after it still reads as the reach; then the policy takes over, and the reach is done.
  Skill = { ...Skill, phase: "settle" };
  await WaitFor(async () => (await Phases.getAttribute("data-phase")) === "settle", "the settle");
  Assert.equal(await Marks(), "active,idle");
  Skill = { ...Skill, phase: "policy", chunks: 1, text: "Pick: the cup", reach: { ...Pose, reach_ms: 1840, settle_ms: 0, blended: true } };
  await WaitFor(async () => (await Marks()) === "done,active", "the policy is the phase now");
  Assert.equal(await Detail(), `${Where}; reached in 1.8 s | `, "the times come once the skill has ended");
  if (process.env.SKILLS_SHOTS) await Strip.screenshot({ path: Path.join(process.env.SKILLS_SHOTS, "skills-phases-policy.png") });
  // Split reach off for the run, or no 3D target to reach for: the reach is struck out, and the line says which.
  Skill = { ...Skill, split_reach: false, reach: null };
  await WaitFor(async () => (await Marks()) === "off,active", "split reach off");
  Assert.equal(await Line("reach"), "Split reach is off: the policy does the whole motion");
  Assert.equal(await Phases.getAttribute("data-split-reach"), "off");
  Skill = { ...Skill, split_reach: true };
  await WaitFor(async () => (await Line("reach")) === "No 3D target to reach for: the policy does the whole motion", "no 3D target");
  Assert.equal(await Marks(), "off,active");
  // A pre-pose the bridge refused (the task goes back to Base): the row says so and why.
  const Unreachable = "IK target is unreachable at this wrist angle: the tip gets no closer than 23.81 cm to it";
  Skill = { ...Skill, state: "handed_back", busy: false, phase: "", chunks: 0, hand_back: `the pick's pre-pose (2 cm above the grasp spot) was refused: ${Unreachable}`,
    text: "Back to Base Clancy: the pick's pre-pose was refused", reach: { ...Pose, ok: false, planned: false, sent: false, why: Unreachable },
    phases: [{ ...Times, plan_ms: 190, ended: "handed_back" }] };
  await WaitFor(async () => (await Marks()) === "refused,idle", "a refused pre-pose");
  Assert.equal(await Detail(), `Pre-pose refused (pick): ${Unreachable} | plan 0.2 s`);
  // A dry run's end: the pre-pose was planned and shown, not sent. A signed-off skill's end: its times.
  Skill = { ...Skill, state: "dry_run", hand_back: "", text: "Dry run (nothing sent): pick (right arm) cup: dry run: pre-pose planned", reach: { ...Pose, sent: false, dry_run: true },
    phases: [{ ...Times, looks: 1, look_ms: 700, policy_ms: 730, total_ms: 1130 }] };
  await WaitFor(async () => (await Marks()) === "done,done", "a dry run's end");
  Assert.equal(await Detail(), `${Where}; planned, not sent (dry run) | plan 0.4 s · policy 0.7 s (0 chunks)`);
  Skill = { ...Skill, state: "done", dry_run: false, moved: true, text: "Done: pick up the cup", reach: { ...Pose, reach_ms: 1840, settle_ms: 0, blended: true },
    phases: [{ ...Times, reach_ms: 1840, blended: true, handoff_ms: 760, looks: 3, look_ms: 2100, chunks: 3, chunk_ms: 2400, policy_ms: 4130, total_ms: 6400 }] };
  await WaitFor(async () => (await Detail()) === `${Where}; reached in 1.8 s | plan 0.4 s · reach 1.8 s · blended (no settle) · policy 4.1 s (3 chunks)`, "a signed-off skill's times");
  // A reach that waited for its settle says how long.
  Skill = { ...Skill, phases: [{ ...Skill.phases[0], blended: false, settle_ms: 340 }] };
  await WaitFor(async () => (await Line("times")) === "plan 0.4 s · reach 1.8 s · settle 0.3 s · policy 4.1 s (3 chunks)", "a settled reach's times");
  // The chips share one line; each line under them is its own title and keeps to two lines at most.
  Assert.equal((await Chip("reach").boundingBox()).y, (await Chip("policy").boundingBox()).y);
  for (const Name of ["reach", "times"]) {
    const Small = Phases.locator(`small[data-phase-detail="${Name}"]`);
    Assert.equal(await Small.getAttribute("title"), await Line(Name));
    Assert.ok((await Small.boundingBox()).height <= 28, `${Name}: two lines at most`);
  }
  if (process.env.SKILLS_SHOTS) await Strip.screenshot({ path: Path.join(process.env.SKILLS_SHOTS, "skills-phases-done.png") });
  // Back to the busy run, in its policy phase, for the frame below (the page must not scroll with both shown).
  Skill = { ...Busy, split_reach: true, standoff_cm: 2, phase: "policy", reach: { ...Pose, reach_ms: 1840, settle_ms: 0, blended: true }, phases: [] };
  await WaitFor(async () => (await Marks()) === "done,active", "the busy run again");

  // THE CARD'S PLACE AND DETAIL (components/SkillDetail.tsx; Aaran 2026-11-22). It sits in the AI Control card, under the
  // task status, not in the Motion panel; the Emergency stop and Stop and hold stay where they were.
  Assert.equal(await Page.locator('[data-section="AiControl"] .skills-strip').count(), 1, "the card is in the AI Control card");
  Assert.equal(await Page.locator('[data-section="Motion"] .skills-strip').count(), 0, "and no longer in the Motion panel");
  Assert.equal(await Page.locator('[data-section="Motion"] .stop-hold').count(), 1, "Stop and hold stays in the Motion panel");
  Assert.equal(await Page.locator(".topbar-emergency").isVisible(), true, "the Emergency stop stays in the top bar");
  const Fact = async Name => (await Strip.locator(`[data-skill-fact="${Name}"]`).innerText({ timeout: 500 }).catch(() => "")).replace(/\s+/g, " ").trim();
  const DetailRow = async Name => (await Strip.locator(`[data-skill-detail="${Name}"] dd`).innerText({ timeout: 500 }).catch(() => "")).replace(/\s+/g, " ").trim();
  const Seconds = Text => Number((Text.match(/([\d.]+) s/) ?? [])[1]);
  // An older bridge (no plan, chunk log, live or clock): the plan's model and time and the chunk from its timings, and
  // a clock from when the page first saw the stage, ticking.
  Skill = { ...Skill, timings: [{ at: 1, stage: "system2", ms: 2800, model: "qwen2.5vl:7b", skill: "pick" },
    { at: 2, stage: "system1", chunk: 0, propose_ms: 430, infer_ms: 412, gate_ms: 3, confidence: 0.82, goals: 6 }] };
  await WaitFor(async () => (await Fact("chunk")) !== "", "the chunk from the timings");
  Assert.equal(await Strip.locator(".skills-detail").getAttribute("data-chunk-log"), "timings");
  Assert.equal(await Fact("chunk"), "chunk 1 (pick) · conf 0.82 · infer 412 ms · gate 3 ms · 6 goals");
  Assert.equal(await Fact("plan"), "Qwen (qwen2.5vl:7b, 2.8 s): pick");
  Assert.equal(await Fact("live"), "", "nothing live from an older bridge");
  Assert.equal(await Fact("steps"), "Steps: pick …");
  const Ticked = Seconds(await Strip.locator('[data-clock="stage"]').innerText());
  Assert.match(await Strip.locator('[data-clock="stage"]').innerText(), /^Policy [\d.]+ s$/);
  await Pause(700);
  Assert.ok(Seconds(await Strip.locator('[data-clock="stage"]').innerText()) >= Ticked + 0.4, "the clock ticks");
  // A bridge with the detail: the clock from its own times, the arm now, each chunk with what became of it, Qwen's step.
  const Now = Date.now() / 1000;
  const Chunk = { skill: "pick", n: 1, confidence: 0.82, spread: 0.104, ood: { state_z: 1.4, image: "" }, infer_ms: 412, propose_ms: 430, gate_ms: 3,
    goals: 8, waypoints: 6, checkpoint_sha: "9f3c2a1be07d", outcome: "sent", why: "", jaws: "", at: Now - 3 };
  const Dropped = "the policy is unsure (confidence 0.21, at least 0.35 asked)";
  Skill = { ...Skill, now: Now, phase_at: Now - 4.2, step_at: Now - 12.3, started_at: Now - 18.3, wrist_preset: "auto", notes_told: [4, 5], notes_waiting: 1,
    history: ["open gripper (right arm) : done"],
    phases: [{ ...Times, skill: "open_gripper", split_reach: false, plan_ms: 0, total_ms: 600, ended: "ended" }],
    plan: { skill: "pick", arm: "right", object: "small block", subtask: "pick up the small block", model: "qwen-pointer", ms: 3100, pointer_ms: 2750, hand_back: "",
      target: { grid: [480, 470], pixel: [614.4, 338.4], confidence: 0.91, depth_cm: 41.2, display_cm: { x: -11.1, y: 28.2, z: 1.2 }, nearby_px: null, lift_error: null },
      place: null, at: Now - 13 },
    chunk_log: [Chunk, { ...Chunk, n: 2, confidence: 0.21, spread: 0.6, ood: { state_z: 4.1, image: "dark frame" }, waypoints: null, outcome: "dropped", why: Dropped }],
    live: { arm: "right", to_target_cm: 3.43, to_pre_pose_cm: 0.61, gripper: 0.784, grasp_hold: false },
    reach: { ...Pose, reach_ms: 1840, settle_ms: 0, blended: true, jaws: "open", target_cm: { x: -11.1, y: 28.2, z: 1.2 },
      tried: [{ wrist_pitch: 0, ok: false, why: "out of reach", plan_ms: 120 }, { wrist_pitch: -45, ok: true, why: "", plan_ms: 270 }] } };
  await WaitFor(async () => (await Strip.locator(".skills-detail").getAttribute("data-chunk-log")) === "full", "the chunk log");
  Assert.equal(await Fact("live"), "tip → target 3.4 cm · → pre-pose 0.6 cm · jaws 78% open");
  Assert.equal(await Fact("chunk"), `chunk 2 (pick) · conf 0.21 · spread 0.60 · state 4.1σ · unseen frame: dark frame · infer 412 ms · gate 3 ms · 8 goals · dropped by the gate: ${Dropped} · 2 proposed, 1 sent`);
  Assert.equal(await Strip.locator('[data-skill-fact="chunk"]').getAttribute("data-tone"), "warn");
  Assert.equal(await Fact("plan"), 'Qwen (qwen-pointer, 2.8 s): pick "small block" (right arm) · grid (480, 470) → px (614, 338) · depth 41.2 cm · X -11.1 Y 28.2 Z 1.2 cm · conf 0.91');
  Assert.equal(await Fact("steps"), "Steps: open gripper ✓ → pick …");
  const Clock = { Stage: Seconds(await Strip.locator('[data-clock="stage"]').innerText()), Skill: Seconds(await Strip.locator('[data-clock="skill"]').innerText()),
    Run: Seconds(await Strip.locator('[data-clock="run"]').innerText()) };
  Assert.ok(Clock.Stage >= 4.2 && Clock.Stage < 6.5 && Clock.Skill >= 12.3 && Clock.Skill < 14.5 && Clock.Run >= 18.3 && Clock.Run < 20.5, JSON.stringify(Clock));
  // A bridge whose clock is off this page's: the times are the bridge's own, from its "now".
  Skill = { ...Skill, now: Now - 3600, phase_at: Now - 3600 - 4.2 };
  await Pause(300);
  Assert.ok(Math.abs(Seconds(await Strip.locator('[data-clock="stage"]').innerText()) - 4.5) < 1.6, "the bridge's clock, not the page's");
  Skill = { ...Skill, now: Date.now() / 1000, phase_at: Now - 4.2 };
  // Details: closed at first (the card stays short), then everything else.
  const Details = Strip.locator("details.skills-details");
  Assert.equal(await Details.evaluate(Element => Element.open), false);
  Assert.equal(await Strip.locator('[data-skill-detail="policy"]').isVisible(), false);
  await Details.locator("summary").click();
  await WaitFor(async () => Strip.locator('[data-skill-detail="policy"]').isVisible(), "the details open");
  Assert.equal(await Page.evaluate(() => localStorage.getItem("SO101.SkillDetailsOpen")), "1", "the choice is remembered");
  Assert.equal(await DetailRow("policy"), "SmolVLA · ckpt 9f3c2a1 · dry run (no sign-off)");
  Assert.equal(await DetailRow("task"), "pick up the cup");
  Assert.equal(await DetailRow("plan"), `${await Fact("plan")} · subtask: pick up the small block · step 3.1 s`);
  Assert.equal(await DetailRow("pre-pose"), "standoff 2.0 cm · wrist preset auto → -45° · tried 0° ✕ (out of reach), -45° ✓ · 4 route stages · IK plan 390 ms · reach 1.8 s · blended (no settle) · jaws open first · target X -11.1 Y 28.2 Z 1.2 cm · pre-pose X -11.1 Y 28.2 Z 5.3 cm · sent");
  Assert.deepEqual(await Strip.locator('[data-skill-detail="chunks"] li').evaluateAll(Items => Items.map(Item => Item.dataset.outcome)), ["sent", "dropped"]);
  Assert.equal((await Strip.locator('[data-skill-detail="chunks"] li').first().innerText()).trim(), "chunk 1 (pick) · conf 0.82 · spread 0.10 · state 1.4σ · infer 412 ms · gate 3 ms · 6 wp of 8 goals · sent");
  Assert.equal(await DetailRow("times"), "open gripper (ended): 0.6 s in all");
  Assert.equal(await DetailRow("history"), "open gripper (right arm) : done");
  Assert.equal(await DetailRow("notes"), "2 told to Qwen · 1 waiting for the next step");
  Assert.equal(await Strip.locator('[data-skill-detail="hand-back"]').count(), 0, "no hand-back while it runs");
  // It fits, without clipping, at 1600x1000, 1280x720 and 960 px wide: nothing wider than the card, the Stop on screen.
  for (const [Width, Height] of [[1600, 1000], [1280, 720], [960, 720]]) {
    await Page.setViewportSize({ width: Width, height: Height });
    await Pause(400);
    await Strip.scrollIntoViewIfNeeded();
    const Fit = await Strip.evaluate(Card => {
      const Box = Card.getBoundingClientRect(), Panel = Card.closest('[data-section="AiControl"]').getBoundingClientRect();
      const Wide = [...Card.querySelectorAll(".skills-fact, .skills-phases, .skills-details dl, .skills-view, button")]
        .filter(Each => Each.getBoundingClientRect().right > Box.right + 0.5 || Each.scrollWidth > Each.clientWidth + 1).map(Each => Each.className || Each.tagName);
      return { Wide, Inside: Box.left >= Panel.left - 0.5 && Box.right <= Panel.right + 0.5, Overflow: Card.scrollWidth > Card.clientWidth + 1 };
    });
    Assert.deepEqual(Fit, { Wide: [], Inside: true, Overflow: false }, `${Width}x${Height}`);
    const Stop = Strip.getByRole("button", { name: "Stop skill run" });
    await Stop.scrollIntoViewIfNeeded();
    const Box = await Stop.boundingBox();
    Assert.ok(Box && Box.width > 40 && Box.y >= 0 && Box.y + Box.height <= Height, `${Width}x${Height}: the Stop is on screen: ${JSON.stringify(Box)}`);
    // Nothing over it where there is room for the floating camera window elsewhere (at 960 px there is none: the
    // window, which can be moved or minimized, may cover the AI column, as it does the Approve button there).
    if (Width >= 1280) Assert.equal(await Stop.evaluate(Button => { const R = Button.getBoundingClientRect();
      return Button.contains(document.elementFromPoint(R.left + R.width / 2, R.top + R.height / 2)); }), true, `${Width}x${Height}: nothing covers the Stop`);
    if (process.env.SKILLS_SHOTS) await Page.screenshot({ path: Path.join(process.env.SKILLS_SHOTS, `skills-card-${Width}.png`) });
  }
  await Page.setViewportSize({ width: 1600, height: 1000 });
  if (process.env.SKILLS_SHOTS) await Strip.screenshot({ path: Path.join(process.env.SKILLS_SHOTS, "skills-card-details.png") });
  // A hand-back spells its whole reason out; the clock says the run's length once it ended.
  const Reason = `chunk 2 of pick dropped: ${Dropped}`;
  Skill = { ...Skill, busy: false, state: "handed_back", phase: "", hand_back: Reason, text: "Back to Base Clancy: chunk 2 of pick dropped", ended_at: Now - 1.3, live: null };
  await WaitFor(async () => (await DetailRow("hand-back")) === Reason, "the hand-back's reason");
  Assert.equal(await Strip.locator('[data-skill-detail="hand-back"] dt').innerText(), "Handed back");
  Assert.equal(await Fact("clock"), "run 17.0 s (ended)");
  Assert.equal(await Fact("live"), "");
  await Details.locator("summary").click();
  await WaitFor(async () => !(await Details.evaluate(Element => Element.open)), "the details closed again");
  Skill = { ...Busy, split_reach: true, standoff_cm: 2, phase: "policy", reach: { ...Pose, reach_ms: 1840, settle_ms: 0, blended: true }, phases: [] };
  await WaitFor(async () => (await Fact("plan")) === "", "back to the busy run");

  // What SmolVLA was sent (the bridge's skills.view and GET /skills/view.jpg): the frame, small, and its exact words.
  const Words = "Pick up the cup (outlined in green) at X 10.6, Y 33.2, Z -2.0 cm.";
  Skill = { ...Skill, view: { seq: 3, time: 1795155317.6, task: Words, annotated: true, why: "", skill: "pick", arm: "right", chunk: 2 } };
  const View = Strip.locator(".skills-view");
  await WaitFor(async () => View.locator("img").evaluate(Image => Image.complete && Image.naturalWidth === 1280).catch(() => false), "the frame SmolVLA was sent");
  Assert.equal((await View.innerText()).replace(/\s+/g, " ").trim(), `Sent to SmolVLA ${Words}`);
  Assert.equal(await View.getAttribute("data-annotated"), "yes");
  Assert.ok(ViewFetches.includes("?seq=3"), `the frame is fetched by its seq: ${ViewFetches}`);
  Assert.ok((await View.locator("img").boundingBox()).width <= 130, "a small image");
  Assert.equal(await Page.evaluate(() => document.documentElement.scrollHeight <= window.innerHeight), true, "the page still does not scroll");
  if (process.env.SKILLS_SHOTS) await Strip.screenshot({ path: Path.join(process.env.SKILLS_SHOTS, "skills-strip.png") });
  if (process.env.SKILLS_SHOTS) await Page.screenshot({ path: Path.join(process.env.SKILLS_SHOTS, "skills-page.png") });
  // The next chunk's frame replaces it; one that could not be drawn says so.
  const Fetched = ViewFetches.length;
  Skill = { ...Skill, view: { ...Skill.view, seq: 4, time: 1795155318.5, task: "Pick up the cup.", annotated: false, why: "no camera calibration", chunk: 3 } };
  await WaitFor(async () => /Sent to SmolVLA Pick up the cup\. \(raw frame: no camera calibration\)/.test((await View.innerText()).replace(/\s+/g, " ")), "the next chunk's words");
  await WaitFor(async () => ViewFetches.slice(Fetched).includes("?seq=4"), "the next chunk's frame");
  Assert.equal(await View.getAttribute("data-annotated"), "no");
  await Strip.getByRole("button", { name: "Stop skill run" }).click();
  await WaitFor(async () => SkillSent("stop").length === 1, "the stop command");
  await WaitFor(async () => /Stopped: Stop pressed/.test(await Strip.innerText()), "the stopped line");
  Assert.equal(await Strip.getByRole("button", { name: "Stop skill run" }).count(), 0, "no Stop once it ended");

  // A task under Qwen + Skills: only the start is sent; the dry run ends the task here, the model is never asked. This
  // bridge does split reach (its state says so): the start carries the toggle, the standoff set above and the wrist
  // preset (Auto: neither the task's words nor Settings chose one), and the record keeps the pre-pose and the phases.
  Skill = { ...Idle, needs: [], split_reach: true, standoff_cm: 2, phase: "", reach: null, phases: [] };
  OnStart = Message => {
    Skill = { ...Skill, state: "running", busy: true, task: Message.task, skill: "pick", arm: "right", text: "Qwen chose pick", chunks: 1,
      split_reach: Message.split_reach, standoff_cm: Message.standoff_cm, phase: "reach" };
    setTimeout(() => { Skill = { ...Skill, state: "dry_run", busy: false, text: "Dry run finished: 3 chunks proposed, all passed the gate", chunks: 3, phase: "",
      reach: { ...Pose, standoff_cm: Message.standoff_cm, words: `${Message.standoff_cm} cm above the grasp spot`, sent: false, dry_run: true },
      phases: [{ ...Times, looks: 1, look_ms: 700, policy_ms: 730, total_ms: 1130 }] }; }, 1200);
  };
  await Pause(500);
  let From = Date.now();
  await Submit("pick up the small block");
  await WaitFor(async () => After("skills", From).some(Event => Event.stage === "end"), "the skill run ends");
  const [Start] = SkillSent("start", From);
  Assert.equal(Start.task, "pick up the small block");
  Assert.equal(Start.model, "SkillsTest");
  Assert.equal(Start.policy, "smolvla", "the stored value \"skills\" still means SmolVLA");
  Assert.deepEqual([Start.split_reach, Start.standoff_cm, Start.wrist_preset], [true, 3.5, "auto"], "split reach on, at the standoff chosen in Settings");
  Assert.equal(SkillSent("start", From).length, 1);
  Assert.deepEqual(After("skills", From).map(Event => [Event.stage, Event.outcome ?? null]), [["start", null], ["end", "finished"]]);
  Assert.deepEqual([After("skills", From)[0].split_reach, After("skills", From)[0].standoff_cm, After("skills", From)[0].wrist_preset], [true, 3.5, "auto"]);
  Assert.deepEqual([After("skills", From)[1].reach.words, After("skills", From)[1].reach.sent, After("skills", From)[1].phases.length, After("skills", From)[1].phases[0].plan_ms],
    ["3.5 cm above the grasp spot", false, 1, 390], "the session record keeps the pre-pose and each skill's phase times");
  await WaitFor(async () => (await Marks()) === "done,done", "the ended dry run's phases");
  Assert.equal(await Detail(), "Pre-pose (pick): 3.5 cm above the grasp spot, X -11.1 Y 28.2 Z 5.3 cm, wrist -45°; planned, not sent (dry run) | plan 0.4 s · policy 0.7 s (0 chunks)");
  await Page.waitForFunction(() => !document.querySelector(".ai-panel")?.textContent?.includes("Qwen is choosing"), null, { timeout: 5000 }).catch(() => {});
  await Pause(1500);
  Assert.equal(Completions.filter(Each => Each.At >= From && /small block/.test(Each.Text)).length, 0, "the model never got the task");
  Assert.equal(After("task_end", From).length, 0, "no Base task ran");
  Assert.deepEqual(Motion(From), [], "the page sent no motion");
  Assert.ok((await Notices()).some(Text => /^Clancy \+ SmolVLA started: "pick up the small block" \(dry run: not signed off/.test(Text)), (await Notices()).join("\n"));
  Assert.ok((await Notices()).some(Text => /^Clancy \+ SmolVLA: Dry run finished: 3 chunks proposed.*\(dry run: nothing moved\)$/.test(Text)), (await Notices()).join("\n"));
  Assert.deepEqual(After("skills", From).map(Event => Event.policy), ["smolvla", "smolvla"], "the session record says which skill policy ran");
  Assert.deepEqual(DatasetTasks.filter(Each => Each.At >= From && Each.state === "start"), [], "a dry run moves nothing: no training-data episode");

  // Handed back: the same prompt goes on into the Base loop, which asks the model (it asks back, so nothing moves).
  OnStart = Message => {
    Skill = { ...Skill, state: "planning", busy: true, task: Message.task, skill: "", text: "Qwen is choosing the first skill", chunks: 0 };
    setTimeout(() => { Skill = { ...Skill, state: "handed_back", busy: false, hand_back: "no skill fits: opening a drawer", text: "Handed back" }; }, 800);
  };
  From = Date.now();
  await Submit("grab the small block");
  await WaitFor(async () => After("task_end", From).length > 0, "the Base task runs and ends");
  Assert.deepEqual(After("skills", From).map(Event => [Event.stage, Event.outcome ?? null]), [["start", null], ["end", "fallback"]]);
  Assert.ok((await Notices()).includes("Clancy + SmolVLA handed back to Base: no skill fits: opening a drawer"), (await Notices()).join("\n"));
  Assert.ok(Completions.some(Each => Each.At >= From), "Base asked the model");
  Assert.ok(After("skills", From)[1].At <= Completions.find(Each => Each.At >= From).At, "Base ran after the hand-back");
  // The Base task that took over is logged and recorded under the framework that ran: Clancy + SmolVLA ("skills").
  Assert.ok((await Notices()).includes("AI framework: Clancy + SmolVLA"), (await Notices()).join("\n"));
  Assert.deepEqual(After("ai_framework", From).map(Event => Event.framework), ["skills"]);
  Assert.deepEqual([...new Set(DatasetTasks.filter(Each => Each.At >= From).map(Each => Each.framework))], ["skills"], "the training-data episode is tagged skills");

  // Stop task while the page waits on a run: the wait ends, the run is told to stop, and Base does not run.
  OnStart = Message => { Skill = { ...Skill, state: "running", busy: true, task: Message.task, skill: "push", arm: "right", text: "pushing the mug", hand_back: "", chunks: 1 }; };
  await Pause(500);
  From = Date.now();
  await Submit("push the mug from the side");
  await WaitFor(async () => SkillSent("start", From).length === 1 && /pushing the mug/.test(await Page.locator(".ai-panel").innerText()), "the run shows in the AI status");
  Assert.equal(SkillSent("start", From)[0].wrist_preset, "horizontal", "the task's words name the wrist preset, as for a Base task");
  await Page.getByRole("button", { name: "Stop task", exact: true }).click();
  await WaitFor(async () => SkillSent("stop", From).length === 1, "the skill stop on Stop task");
  await WaitFor(async () => After("skills", From).some(Event => Event.stage === "end"), "the wait ends");
  Assert.equal(After("skills", From).find(Event => Event.stage === "end").outcome, "aborted");
  await Pause(800);
  Assert.equal(Completions.filter(Each => Each.At >= From && /push the mug/.test(Each.Text)).length, 0, "Base did not run after Stop");
  Assert.deepEqual(Motion(From), []);

  // Not ready (needs): nothing is started, the task runs on Base and the log says why.
  Skill = { ...Idle, needs: ["the depth camera"] };
  OnStart = null;
  await Pause(500);  // the page has the new state (it comes every 100 ms)
  From = Date.now();
  await Submit("grab the small block");
  await WaitFor(async () => After("task_end", From).length > 0, "the Base task runs");
  Assert.equal(SkillSent("start", From).length, 0, `a start was sent while skills may not run: ${JSON.stringify(SkillSent("start", From))}\n${(await Notices()).join("\n")}`);
  Assert.ok((await Notices()).includes("Clancy + SmolVLA cannot start: the depth camera. Running Base."), (await Notices()).join("\n"));

  // ---- Clancy + π0.5, on a bridge that runs both skill policies (skills.policies): SmolVLA signed off on a trained
  // checkpoint, π0.5 on its base checkpoint.
  const Stored = () => Page.evaluate(() => localStorage.getItem("SO101.AiFramework"));
  const Pill = Page.locator(".ai-framework-pill");
  const Pick = async Name => { await Pill.click(); await Page.getByRole("menuitemradio", { name: Name }).click(); };
  Skill = { ...Both };
  OnStart = null;
  await Page.getByRole("button", { name: "Settings", exact: true }).click();
  // SmolVLA's section says it is signed off...
  await WaitFor(async () => (await Group.locator("[data-skills-signoff]").getAttribute("data-skills-signoff")) === "yes", "SmolVLA shows signed off");
  Assert.match(await Group.locator("[data-skills-policy]").innerText(), /^Skill policy server \(SmolVLA\): ready\.$/);
  Assert.equal(await Group.locator("[data-skills-status]").innerText(), "Ready");
  // ...and choosing π0.5 shows π0.5's own state: SmolVLA's sign-off is not π0.5's, and its base checkpoint is not trained.
  await Choice.selectOption("pi05");
  Assert.equal(await Stored(), "pi05");
  const PiGroup = Page.getByRole("group", { name: "Clancy + π0.5" });
  await PiGroup.waitFor();
  Assert.equal(await Page.getByRole("group", { name: "Clancy + SmolVLA" }).count(), 0);
  Assert.equal(await PiGroup.getAttribute("data-skills-policy-name"), "pi05");
  Assert.equal(await PiGroup.locator("[data-skills-status]").innerText(), `Ready for dry runs only, not trained yet (${Pi05Note})`);
  Assert.match(await PiGroup.locator("[data-skills-policy]").innerText(), /^Skill policy server \(π0\.5\): ready\.$/);
  Assert.equal(await PiGroup.locator("[data-skills-signoff]").getAttribute("data-skills-signoff"), "no", "SmolVLA's sign-off does not sign off π0.5");
  Assert.match(await PiGroup.locator("[data-skills-signoff]").innerText(), /The sign-off is for π0\.5 alone: it never covers the other skill policy/);
  Assert.match(await PiGroup.locator("[data-skills-trained]").innerText(),
    /^Not signed off: a checkpoint that is not trained cannot be\. It can be tried dry \(Qwen plans, the policy proposes, every check runs, and nothing moves\); the sign-off opens once a fine-tuned π0\.5 checkpoint is running\./);
  Assert.equal(await PiGroup.getByLabel("Skill sign-off phrase").count(), 0, "a checkpoint that is not trained cannot be signed off");
  Assert.equal(await PiGroup.getByRole("button", { name: "Sign off", exact: true }).count(), 0);
  Assert.equal(await PiGroup.getByRole("button", { name: "Withdraw sign-off", exact: true }).count(), 0);
  if (process.env.SKILLS_SHOTS) { await PiGroup.scrollIntoViewIfNeeded(); await Pause(400); await Page.screenshot({ path: Path.join(process.env.SKILLS_SHOTS, "pi05-settings.png") }); }
  // A fine-tuned π0.5 checkpoint: its sign-off opens, the command names π0.5, and SmolVLA's stays as it was.
  Skill = { ...Both, policies: { ...Both.policies, pi05: { ...Both.policies.pi05, trained: true, note: "", sign_off_why: "no hardware sign-off yet" } } };
  const PiPhrase = PiGroup.getByLabel("Skill sign-off phrase");
  await PiPhrase.waitFor();
  Assert.equal(await PiGroup.locator("[data-skills-trained]").count(), 0);
  Assert.equal(await PiGroup.locator("[data-skills-status]").innerText(), "Ready (dry runs only until you sign off)");
  const SignOffs = SkillSent("sign_off").length, Withdrawals = SkillSent("withdraw_sign_off").length;
  await PiPhrase.fill("I have a hand on Stop");
  await PiGroup.getByRole("button", { name: "Sign off", exact: true }).click();
  await WaitFor(async () => SkillSent("sign_off").length === SignOffs + 1, "π0.5's sign_off command");
  Assert.equal(SkillSent("sign_off").at(-1).policy, "pi05");
  await WaitFor(async () => (await PiGroup.locator("[data-skills-signoff]").getAttribute("data-skills-signoff")) === "yes", "π0.5 shows signed off");
  Assert.match(await PiGroup.locator("[data-skills-signoff]").innerText(), /^Signed off: π0\.5 skill runs move the arm\./);
  await PiGroup.getByRole("button", { name: "Withdraw sign-off", exact: true }).click();
  await WaitFor(async () => SkillSent("withdraw_sign_off").length === Withdrawals + 1, "π0.5's withdraw_sign_off command");
  Assert.equal(SkillSent("withdraw_sign_off").at(-1).policy, "pi05");
  await WaitFor(async () => (await PiGroup.locator("[data-skills-signoff]").getAttribute("data-skills-signoff")) === "no", "π0.5's sign-off withdrawn");
  Assert.equal(Skill.signed_off, true, "SmolVLA's sign-off was never touched");
  // A phrase typed for one policy is not left in the box for the other.
  await PiGroup.getByLabel("Skill sign-off phrase").fill("I have a hand on Stop");
  await Choice.selectOption("skills");
  await Group.waitFor();
  await Group.getByRole("button", { name: "Withdraw sign-off", exact: true }).waitFor();
  await Choice.selectOption("pi05");
  Assert.equal(await PiGroup.getByLabel("Skill sign-off phrase").inputValue(), "");
  // Split reach is one choice for both skills frameworks: π0.5's section shows what was set under SmolVLA's, and switching
  // it off here switches it off for both (the next starts say so). On a bridge that does split reach the note no longer
  // says it is missing.
  const PiSplit = PiGroup.getByRole("checkbox", { name: "Split reach", exact: true });
  Assert.equal(await PiSplit.isChecked(), true);
  Assert.equal(await PiGroup.getByRole("slider", { name: "Split reach standoff", exact: true }).inputValue(), "3.5");
  Assert.match(await PiGroup.locator("[data-skills-split-reach]").innerText(), /^This bridge does not do split reach yet/);
  Skill = { ...Both, split_reach: true, standoff_cm: 2, phase: "", reach: null, phases: [] };
  await WaitFor(async () => /^Before a pick, place or push the arm's own IK takes the hand/.test(await PiGroup.locator("[data-skills-split-reach]").innerText()), "the note on a bridge that does split reach");
  await PiSplit.uncheck();
  await WaitFor(async () => (await StoredSplit())[0] === "off", "split reach off, for both frameworks");
  Skill = { ...Both };
  await Page.getByRole("button", { name: "Close settings" }).click();

  // The picker shows the choice and π0.5's own gate; the menu says each skills framework's.
  Assert.equal(await Pill.getAttribute("aria-label"), "AI framework: Clancy + π0.5");
  await WaitFor(async () => (await Pill.locator("[data-skills-gate]").innerText()) === "not trained: dry run", "π0.5's gate on the pill");
  await Pill.click();
  const Options = Page.getByRole("menuitemradio");
  Assert.deepEqual(await Options.evaluateAll(Items => Items.map(Item => [Item.querySelector("b").firstChild.textContent, Item.querySelector(".ai-framework-tag")?.textContent ?? null])),
    [["Base Clancy", null], ["Clancy + Spatial", null], ["Clancy + SmolVLA", "signed off"], ["Clancy + π0.5", "not trained: dry run"]]);
  Assert.equal(await Options.nth(3).getAttribute("aria-checked"), "true");
  if (process.env.SKILLS_SHOTS) await Page.screenshot({ path: Path.join(process.env.SKILLS_SHOTS, "pi05-picker.png") });
  await Page.keyboard.press("Escape");

  // A task under Clancy + π0.5: the start names the pi05 policy, the dry run ends the task here, and the log, the strip
  // and the session record say π0.5 ran.
  OnStart = Message => {
    Skill = { ...Skill, policy: Message.policy, state: "running", busy: true, task: Message.task, skill: "pick", arm: "right", text: "Qwen chose pick", chunks: 1,
      view: { seq: 21, time: 1795155400.1, task: "Pick up the small block.", annotated: false, why: "no camera calibration", skill: "pick", arm: "right", chunk: 1 } };
    setTimeout(() => { Skill = { ...Skill, state: "dry_run", busy: false, text: "Dry run (nothing sent): pick (right arm) small block: dry run: chunk 1 certified" }; }, 1200);
  };
  await Pause(500);
  From = Date.now();
  await Submit("pick up the small block");
  await WaitFor(async () => After("skills", From).some(Event => Event.stage === "end"), "the π0.5 run ends");
  Assert.equal(SkillSent("start", From).length, 1);
  Assert.deepEqual([SkillSent("start", From)[0].policy, SkillSent("start", From)[0].task], ["pi05", "pick up the small block"]);
  Assert.deepEqual([SkillSent("start", From)[0].split_reach, SkillSent("start", From)[0].standoff_cm], [false, 3.5], "split reach was switched off in Settings");
  Assert.deepEqual(After("skills", From).map(Event => [Event.stage, Event.policy, Event.outcome ?? null]), [["start", "pi05", null], ["end", "pi05", "finished"]]);
  Assert.deepEqual([After("skills", From)[0].trained, After("skills", From)[0].signed_off, After("skills", From)[1].ran_policy], [false, false, "pi05"]);
  Assert.ok((await Notices()).includes('Clancy + π0.5 started: "pick up the small block" (dry run: not trained yet, nothing moves)'), (await Notices()).join("\n"));
  Assert.ok((await Notices()).some(Text => /^Clancy \+ π0\.5: Dry run \(nothing sent\): pick.*\(dry run: nothing moved\)$/.test(Text)), (await Notices()).join("\n"));
  await WaitFor(async () => /^Clancy \+ π0\.5 Dry run \(nothing sent\)/.test((await Strip.innerText()).replace(/\s+/g, " ")), "the strip says π0.5 ran");
  Assert.equal(await Strip.getAttribute("data-policy"), "pi05");
  await WaitFor(async () => /Sent to π0\.5 Pick up the small block\./.test((await Strip.locator(".skills-view").innerText()).replace(/\s+/g, " ")), "what π0.5 was sent");
  if (process.env.SKILLS_SHOTS) await Page.screenshot({ path: Path.join(process.env.SKILLS_SHOTS, "pi05-page.png") });
  await Pause(1200);
  Assert.equal(Completions.filter(Each => Each.At >= From && /small block/.test(Each.Text)).length, 0, "the model never got the task");
  Assert.deepEqual(Motion(From), [], "the page sent no motion");
  Assert.deepEqual(DatasetTasks.filter(Each => Each.At >= From && Each.state === "start"), [], "a dry run moves nothing: no training-data episode");

  // π0.5 hands back: Base runs the same prompt, and the log and the training-data episode are tagged pi05.
  OnStart = Message => {
    Skill = { ...Skill, policy: Message.policy, state: "planning", busy: true, task: Message.task, skill: "", text: "Qwen is choosing the first skill", chunks: 0, view: null };
    setTimeout(() => { Skill = { ...Skill, state: "handed_back", busy: false, hand_back: "chunk 1 of pick dropped: the policy is unsure (confidence 0.12, at least 0.35 asked)",
      text: "Back to Base Clancy: chunk 1 of pick dropped" }; }, 800);
  };
  await Pause(500);
  From = Date.now();
  await Submit("grab the small block");
  await WaitFor(async () => After("task_end", From).length > 0, "the Base task runs and ends");
  Assert.equal(SkillSent("start", From)[0].policy, "pi05");
  Assert.ok((await Notices()).includes("Clancy + π0.5 handed back to Base: chunk 1 of pick dropped: the policy is unsure (confidence 0.12, at least 0.35 asked)"), (await Notices()).join("\n"));
  Assert.ok((await Notices()).includes("AI framework: Clancy + π0.5"), (await Notices()).join("\n"));
  Assert.deepEqual(After("ai_framework", From).map(Event => Event.framework), ["pi05"]);
  Assert.ok(DatasetTasks.some(Each => Each.At >= From && Each.state === "start"), "the Base task that took over is an episode");
  Assert.deepEqual([...new Set(DatasetTasks.filter(Each => Each.At >= From).map(Each => Each.framework))], ["pi05"], "the training-data episode is tagged pi05");

  // Clancy + SmolVLA on the same bridge, signed off: the run may move the arm, so it is a training-data episode of its
  // own, tagged "skills", from its start to its end; its start names smolvla.
  await Pick(/Clancy \+ SmolVLA/);
  Assert.equal(await Stored(), "skills");
  await WaitFor(async () => (await Pill.locator("[data-skills-gate]").innerText()) === "signed off", "SmolVLA's gate on the pill");
  OnStart = Message => {
    Skill = { ...Skill, policy: Message.policy, dry_run: false, state: "running", busy: true, task: Message.task, skill: "pick", arm: "right", text: "Pick: the small block",
      hand_back: "", chunks: 1, view: null };
    setTimeout(() => { Skill = { ...Skill, state: "done", busy: false, moved: true, text: "Done: pick up the small block", chunks: 4 }; }, 1200);
  };
  await Pause(500);
  From = Date.now();
  await Submit("pick up the small block");
  await WaitFor(async () => After("skills", From).some(Event => Event.stage === "end"), "the SmolVLA run ends");
  Assert.equal(SkillSent("start", From)[0].policy, "smolvla");
  Assert.equal(SkillSent("start", From)[0].split_reach, false, "the one split reach choice holds for SmolVLA too");
  Assert.ok((await Notices()).includes('Clancy + SmolVLA started: "pick up the small block"'), (await Notices()).join("\n"));
  const Opened = DatasetTasks.find(Each => Each.At >= From && Each.state === "start");
  Assert.ok(Opened, `a signed-off run opens an episode: ${JSON.stringify(DatasetTasks.filter(Each => Each.At >= From))}`);
  await WaitFor(async () => DatasetTasks.some(Each => Each.task_id === Opened.task_id && Each.state === "end"), "the run's episode ends with it");
  const Episode = DatasetTasks.filter(Each => Each.task_id === Opened.task_id);
  Assert.deepEqual(Episode.map(Each => [Each.state, Each.framework]), [["start", "skills"], ["end", "skills"]]);
  Assert.equal(Episode[0].task, "pick up the small block");
  Assert.equal(Episode[1].task_id, Episode[0].task_id);
  Assert.equal(Episode[1].reason, "Clancy + SmolVLA: Done: pick up the small block");
  Assert.deepEqual(Motion(From), [], "the page itself still sent no motion: the bridge runs the skills");

  // A bridge from before π0.5 (no skills.policies) would run SmolVLA whatever policy a start names: under Clancy + π0.5
  // nothing is started there, the log says why, and Base runs the task.
  await Pick(/Clancy \+ π0\.5/);
  Assert.equal(await Stored(), "pi05");
  Skill = { ...Idle, needs: [], signed_off: true, sign_off_why: "" };
  OnStart = null;
  await WaitFor(async () => (await Pill.locator("[data-skills-gate]").innerText()) === "not on this bridge", "π0.5 is not on an older bridge");
  From = Date.now();
  await Submit("grab the small block");
  await WaitFor(async () => After("task_end", From).length > 0, "the Base task runs");
  Assert.equal(SkillSent("start", From).length, 0, "no start: an older bridge would have run SmolVLA under π0.5's name");
  Assert.ok((await Notices()).includes("Clancy + π0.5 cannot start: this bridge does not run π0.5 (load the bridge update). Running Base."), (await Notices()).join("\n"));
  Assert.deepEqual(After("skills", From).map(Event => [Event.stage, Event.policy]), [["not_started", "pi05"]]);

  Assert.deepEqual(Errors, []);
  console.log("PASS TestSkillsUi: four frameworks (Base the default); Clancy + SmolVLA: sign-off only on the exact phrase, and withdraw; the busy status line and its Stop; a task sends only the skill start (policy smolvla) and ends with a dry run; Stop task stops the run; a hand-back or not-ready runs Base; a signed-off run is a training-data episode tagged skills. Clancy + π0.5: its own readiness and sign-off (SmolVLA's does not count), not trained yet on the base checkpoint (no sign-off offered, dry run), the start names pi05, the log, strip, session record and episode tag say π0.5, and an older bridge runs Base instead. Split reach: on by default with a 2 cm standoff kept within 1 to 6, one toggle for both frameworks, sent with each start (with the wrist preset); the strip shows Reaching (IK) then Policy, the pre-pose (planned only in a dry run, reached, or refused and why) and the ended skill's times");
} finally {
  for (const Timer of Timers) clearInterval(Timer);
  await Browser.close();
  await Server.Close();
}
