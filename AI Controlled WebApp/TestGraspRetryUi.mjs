import { chromium as Chromium } from "playwright";
import { CadReadyMs, LaunchOptions, StartUiServer, BackendPython } from "./UiTestLib.mjs";
import { mkdirSync as MakeDirectory } from "node:fs";
import { execFileSync as Execute } from "node:child_process";
import { fileURLToPath as FilePath } from "node:url";
import Path from "node:path";
import Assert from "node:assert/strict";

// RE-HOME AND RE-MEASURE AFTER A FAILED GRASP ATTEMPT (src/lib/GraspRetry.ts), in the app, against a mocked bridge, camera
// and model (as TestAppPlannedStepsUi.mjs). 2026-11-13 14:45 "grabe the tube thing": the jaws closed on nothing, and the
// steps opened them beside the tube and planned again from a reading taken there; the second close missed the same way.
// Here a close on nothing (the gripper fully closed, no grasp hold) makes the app offer Home itself, on the approval card,
// without a model call; Approve sends ONE go_home; the check-in after it throws away the old measurement and GRASP PLAN,
// measures the object where it stands now, and calls the model with the retry's note and a new plan; the second attempt
// holds it and the task ends. With every close missing, two re-homes are made and the third miss stops the task with what
// failed each time. A lift that stopped low first rises clear; a grasp that held is never judged again (the object carried
// off and let go); the model's own go_home is not sent. Nothing is sent before Approve. No request reaches the real bridge,
// camera or model.
const Root = Path.dirname(FilePath(import.meta.url)), Backend = Path.resolve(Root, "../back end");
const Python = BackendPython();
const State = JSON.parse(Execute(Python, ["-c", "import json, bridge_server; print(json.dumps(bridge_server.BridgeController().state_snapshot()))"], { cwd: Backend, encoding: "utf8" }));
Object.assign(State, { arm_connected: true, torque: true, port: "FAKE", motion_epoch: 5, motion_route: null, motion_fault: null });
// This suite runs the hover and descent, as a bridge without the contact advance gets them: the push-in approach (GraspPlan.ts
// GraspRules.PushIn), which the page plans for a bridge that reports contact_stop_version, has its own suite (TestPushInUi.mjs).
delete State.contact_stop_version;
for (const Servo of Object.values(State.servos)) Servo.moving = false;
const HomeJoints = structuredClone(State.joint_positions), HomeServos = structuredClone(State.servos);
const Output = Path.join(Backend, "TestArtifacts"); MakeDirectory(Output, { recursive: true });
const Server = await StartUiServer();
const Browser = await Chromium.launch(LaunchOptions({ args: ["--use-fake-device-for-media-stream", "--use-fake-ui-for-media-stream"] }));
const Page = await Browser.newPage({ viewport: { width: 1600, height: 1000 }, permissions: ["camera"] });
const Errors = [], Commands = [], Completions = [], Events = [], Timers = new Set();
const Pause = Milliseconds => new Promise(Resolve => setTimeout(Resolve, Milliseconds));
Page.on("pageerror", Error => Errors.push(Error.message));
// The session record is skipped for automated browsers; show it to this test.
await Page.addInitScript(() => Object.defineProperty(Navigator.prototype, "webdriver", { get: () => false }));
await Page.route("**/session-log/**", Route => { Events.push({ ...Route.request().postDataJSON(), At: Date.now() }); return Route.fulfill({ json: { ok: true } }); });
await Page.route("**/bridge-launch/**", Route => Route.fulfill({ json: { ok: true } }));
await Page.route("**/depth-server/**", Route => Route.fulfill({ json: {} }));

// The NEXT STEP's motion_proposal in a prompt.
const NextStep = Text => {
  const From = Text.indexOf('"motion_proposal":', Text.indexOf("NEXT STEP of the grasp"));
  if (From < 0) return null;
  let Depth = 0;
  for (let Index = From + 18; Index < Text.length; Index++) {
    Depth += Text[Index] === "{" ? 1 : Text[Index] === "}" ? -1 : 0;
    if (Depth === 0) return JSON.parse(Text.slice(From + 18, Index + 1));
  }
  return null;
};
// The model (Ollama's native /api/chat): it copies each prompt's NEXT STEP, or asks without one; a scenario's Scripted
// replies come first. Every prompt is kept.
const Scripted = []; let UseScript = false;
const LastUserText = Body => Body.messages.filter(Message => Message.role === "user" && Message.content).at(-1).content;
await Page.route("**/ollama/**", async Route => {
  const Url = new URL(Route.request().url());
  if (Url.pathname.endsWith("/tags")) return Route.fulfill({ json: { models: [{ name: "GraspRetryTest", size: 1000 }] } });
  if (Url.pathname.endsWith("/show")) return Route.fulfill({ json: { capabilities: ["vision"] } });
  if (Url.pathname.endsWith("/ps")) return Route.fulfill({ json: { models: [{ name: "GraspRetryTest", context_length: 32768 }] } });
  if (!Url.pathname.endsWith("/api/chat")) return Route.fulfill({ json: { data: [{ id: "GraspRetryTest" }] } });
  const Body = Route.request().postDataJSON();
  // The check-in prefix warm-up (App.tsx warmAiPromptPrefix): one token, its reply thrown away; not a model ask.
  if (Body.options?.num_predict === 1 && Body.messages.at(-1)?.role === "assistant") return Route.fulfill({ json: { model: Body.model, message: { role: "assistant", content: "" }, done: true, done_reason: "length" } });
  if (Body.messages.length === 0) return Route.fulfill({ json: { model: Body.model, message: { role: "assistant", content: "" }, done: true, done_reason: "load" } });
  const Text = LastUserText(Body), Step = NextStep(Text);
  Completions.push({ At: Date.now(), Body, Text, Step });
  const Content = (UseScript ? Scripted.shift() : null) ?? (Step ? { response_to_user: "Following the NEXT STEP.", task_status: "continue", motion_proposal: Step }
    : { response_to_user: "Nothing to do.", task_status: "ask", motion_proposal: null });
  return Route.fulfill({ json: { model: Body.model, message: { role: "assistant", content: JSON.stringify(Content) }, done: true, done_reason: "stop",
    prompt_eval_count: 10, eval_count: 5 } }).catch(() => {});
});

// The bridge's /locate: the eraser lies with its 2 cm side across the jaws (the fixed-jaw GRASP PLAN grasps it).
const CameraCheck = { ok: true, angle_deg: 0.12, offset_cm: 0.08, reason: "", reference_fitted_at: "2026-09-28T21:10:00", seq: null };
const Eraser = { label: "eraser", x: -5, y: 35, z: -2.3, top_z: -0.3, height_cm: 2, size_cm: [2, 5], method: "depth",
  support_measured: true, support_z_measured: -2.3, valid_fraction: 0.9, support_branch: "desk" };
const Cup = { label: "cup", x: 14, y: 40.8, z: -2.3, top_z: 6.7, height_cm: 9, size_cm: [7, 7], method: "depth" };
const Measured = { ok: true, rms_cm: 0.22, camera_check: CameraCheck, withheld: [], objects: [Eraser, Cup] };
const Without = { ...Measured, objects: [Cup] };
// Where the missed close left it: 2.2 cm from where the first plan was made.
const Pushed = { ...Measured, objects: [{ ...Eraser, x: -3, y: 36 }, Cup] };
let Locate = Measured;
await Page.route("**:8000/**", async Route => {
  const Url = new URL(Route.request().url());
  if (Url.pathname === "/ports") return Route.fulfill({ json: [] });
  if (Url.pathname === "/ik/preview") return Route.fulfill({ json: { ok: false } });
  if (Url.pathname === "/locate") {
    const Answer = { ...Locate, objects: Locate.objects.map(Object_ => ({ task_match: false, task_query_only: false, ...Object_ })) };
    return Route.fulfill({ json: Answer }).catch(() => {});
  }
  return Route.fulfill({ json: { ok: true, calibrated: false, points: [], point_count: 0 } });
});

// The websocket bridge: commands run one at a time with one status reply each. A tip move takes the reported tip to its
// target and the shoulder pan 150 steps off its Home (so the arm no longer reads as standing at Home); go_home brings
// every joint and the tip back, the gripper to its Home value. A gripper close stops on the eraser (the bridge's grasp
// hold, 25% open), or with Miss closes all the way on nothing, with no grasp hold.
const GripperMin = State.servos.gripper.range_min, GripperMax = State.servos.gripper.range_max, ClosedRaw = HomeServos.gripper.present_raw;
const HeldRaw = Math.round(GripperMin + 0.25 * (GripperMax - GripperMin));
// ShortZCm: a tip move stops this far under its target (the lift after a close, sagging).
let Quiet = false, CommandQueue = Promise.resolve(), Miss = false, OnCommand = null, ShortZCm = 0;
const PlanMs = 150;
const RunCommand = async (Connected, Command) => {
  Commands.push({ ...Command, At: Date.now() });
  const Reply = (Ok, Text) => Connected.send(JSON.stringify({ type: "status", ok: Ok, text: Text }));
  if (!["send_ik", "move_servo", "go_home"].includes(Command.type)) return Reply(true, "OK");
  if (State.motion_route) return Reply(false, "Wait for this motion to finish, or press Stop before another move");
  Quiet = true;
  await Pause(PlanMs);
  Quiet = false;
  OnCommand?.(Command);
  State.motion_epoch += 1; State.motion_route = { stage: 1, stages: 1 };
  const Gripper = State.servos.gripper;
  const SetGripper = Raw => Object.assign(Gripper, Raw < Gripper.present_raw - 50 && !Miss
    ? { target_raw: Math.max(Raw, HeldRaw), present_raw: Math.max(Raw, HeldRaw), grasp_hold: Raw < HeldRaw }
    : { target_raw: Raw, present_raw: Raw, grasp_hold: false });
  if (Command.type === "go_home") {
    State.joint_positions = structuredClone(HomeJoints);
    const Tip = HomeJoints.at(-1);
    State.target_cm = { x: -Tip.x, y: Tip.y, z: Tip.z };
    for (const [Name, Servo] of Object.entries(State.servos)) Object.assign(Servo, { target_raw: HomeServos[Name].target_raw, present_raw: HomeServos[Name].present_raw, grasp_hold: false });
  } else if (Command.type === "send_ik") {
    State.target_cm = { x: Command.target.x, y: Command.target.y, z: Command.target.z }; State.wrist_pitch = Command.target.wrist_pitch;
    State.joint_positions = [...State.joint_positions.slice(0, -1), { x: -Command.target.x, y: Command.target.y, z: Command.target.z - ShortZCm }];
    const Pan = HomeServos.shoulder_pan.present_raw - 150;
    Object.assign(State.servos.shoulder_pan, { target_raw: Pan, present_raw: Pan });
    if (Command.gripper_raw != null) SetGripper(Command.gripper_raw);
  } else if (Command.name === "gripper") SetGripper(Command.raw);
  else Object.assign(State.servos[Command.name], { target_raw: Command.raw, present_raw: Command.raw });
  for (const Servo of Object.values(State.servos)) Servo.moving = true;
  Reply(true, Command.type === "go_home" ? "Moving home" : "Moving");
  Connected.send(JSON.stringify(State));
  Timers.add(setTimeout(() => {
    State.motion_route = null;
    for (const Servo of Object.values(State.servos)) Servo.moving = false;
  }, 500));
};
await Page.routeWebSocket("**/ws", Connected => {
  Connected.send(JSON.stringify(State));
  const Timer = setInterval(() => { if (!Quiet) Connected.send(JSON.stringify(State)); }, 100); Timers.add(Timer);
  Connected.onClose(() => { clearInterval(Timer); Timers.delete(Timer); });
  Connected.onMessage(Message => { CommandQueue = CommandQueue.then(() => RunCommand(Connected, JSON.parse(String(Message)))); });
});

const Approve = Page.getByRole("button", { name: "Approve", exact: true });
const Strip = Page.locator(".ai-task-strip");
const ReplyText = () => Page.locator(".ai-reply").innerText().catch(() => "");
const Submit = async Text => {
  await Page.getByPlaceholder("Describe a task or movement").fill(Text);
  await Page.getByRole("button", { name: "Send to AI", exact: true }).click();
};
const WaitFor = async (Condition, Message, TimeoutMs = 30000) => {
  const Started = Date.now();
  while (!(await Condition())) {
    if (Date.now() - Started > TimeoutMs) {
      const Shown = await Page.locator(".ai-panel").innerText().catch(() => "");
      throw new Error(`Timed out: ${Message}\nAI panel: ${Shown}\nLast events: ${JSON.stringify(Events.slice(-8).map(Event => [Event.type, Event.phase ?? Event.reason ?? Event.reply ?? Event.issues ?? Event.model_call_reason]))}`);
    }
    await Pause(50);
  }
};
const Since = (Type, At) => Events.filter(Event => Event.type === Type && Event.At >= At);
const MovesSince = At => Commands.filter(Command => Command.At >= At && ["move_servo", "send_ik", "go_home"].includes(Command.type));
// Approves the card shown now; checks nothing moved before the click.
const ApproveNow = async () => {
  const Before = Date.now();
  await Pause(700);
  Assert.equal(MovesSince(Before).length, 0, "Nothing is sent while the card waits for Approve");
  const At = Date.now();
  await Approve.click();
  return At;
};
const CardTitle = () => Page.locator(".ai-motion-copy h2").innerText().catch(() => "");
// A new grab from the arm's Home pose, the jaws at their Home value.
const StartGrab = async Task => {
  await WaitFor(async () => await Strip.count() === 0 && await Approve.count() === 0, "no task is left before the next one");
  State.joint_positions = structuredClone(HomeJoints);
  State.target_cm = { x: 0, y: 45, z: 0 };
  for (const [Name, Servo] of Object.entries(State.servos)) Object.assign(Servo, { target_raw: HomeServos[Name].target_raw, present_raw: HomeServos[Name].present_raw, grasp_hold: false });
  Locate = Measured; Miss = false; OnCommand = null; ShortZCm = 0;
  await Pause(600);
  const At = Date.now(), Asked = Completions.length;
  await Submit(Task);
  await WaitFor(async () => await Approve.count() > 0, "the model's first step is offered");
  Assert.equal(Completions.length, Asked + 1);
  const First = Completions.at(-1).Step;
  Assert.ok(First?.gripper_before != null && First.target_cm, `The first step opens and hovers: ${JSON.stringify(First)}`);
  return { At, Asked, First };
};
// One attempt from the card of its first step (open and hover): the hover, the descent and the close and lift, each
// approved; the app's own steps without a model call. Returns when the lift's command is sent.
const RunAttempt = async Label => {
  const Hover = await ApproveNow();
  await WaitFor(async () => MovesSince(Hover).length === 1, `${Label}: the open-and-hover motion is sent`);
  await WaitFor(async () => Since("result", Hover).length >= 1 && await Approve.count() > 0, `${Label}: the descent is offered`);
  const Descent = await ApproveNow();
  await WaitFor(async () => MovesSince(Descent).length === 1, `${Label}: the descent is sent`);
  await WaitFor(async () => Since("result", Descent).length >= 1 && await Approve.count() > 0, `${Label}: the close and lift is offered`);
  const Close = await ApproveNow();
  await WaitFor(async () => MovesSince(Close).length === 2, `${Label}: the close, then the lift`);
  const [Grip, Up] = MovesSince(Close);
  Assert.deepEqual([Grip.type, Grip.name, Grip.raw, Up.type], ["move_servo", "gripper", GripperMin, "send_ik"], `${Label}: the close to 0, then the lift`);
  return Close;
};
// The app's Home card after a failed attempt, offered without a model call: approves it and waits for the one go_home.
const HomeAfterMiss = async (Asked, Since_, Attempt, Retry) => {
  await WaitFor(async () => await Approve.count() > 0 && await CardTitle() === "Back to Home", `attempt ${Attempt}: the app offers Home`);
  Assert.equal(Completions.length, Asked, `Attempt ${Attempt}: no model call for the recovery`);
  Assert.match(await Page.locator('[data-planned-step="true"]').innerText(), /the app's recovery step after a failed grasp attempt, proposed by the app without asking the AI/);
  Assert.match(await Page.locator('[data-home-step="true"]').innerText(), /Every joint goes to its saved Home pose/);
  Assert.match(await ReplyText(), new RegExp(`Grasp attempt ${Attempt} failed: the jaws closed all the way on nothing at the GRASP PLAN's grasp point\\. The app's recovery step \\(re-home retry ${Retry} of 2; the AI was not asked\\): go all the way back to Home`));
  const Failed = Since("grasp_retry", Since_).filter(Event => Event.phase === "failed").at(-1);
  Assert.deepEqual([Failed?.kind, Failed?.attempt, Failed?.rehomes, Failed?.grasp_hold], ["closed_on_nothing", Attempt, Retry - 1, false], JSON.stringify(Failed));
  const Offer = Since("planned_step", Since_).filter(Event => Event.app_run && Event.offered).at(-1);
  Assert.deepEqual([Offer.grasp_retry, Offer.step, Offer.motion.home, Offer.model_call_skipped], ["home", '{"go_home":true}', true, true], JSON.stringify(Offer));
  const At = await ApproveNow();
  await WaitFor(async () => MovesSince(At).length >= 1, `attempt ${Attempt}: Home is sent`);
  await Pause(400);
  Assert.deepEqual(MovesSince(At).map(Command => Command.type), ["go_home"], "ONE command: the bridge's Home");
  const Approved = Since("approve", At).at(-1);
  Assert.deepEqual([Approved.motion.home, Approved.home_sent, Approved.sent], [true, true, true], JSON.stringify(Approved));
  return At;
};

try {
  // The app's Home is the mocked bridge's: the retry reads the arm as standing at Home from the servos.
  Assert.deepEqual(Object.fromEntries(Object.entries(HomeServos).map(([Name, Servo]) => [Name, Servo.present_raw])), State.home_raw, "The snapshot stands at Home");
  await Page.goto(Server.Url, { waitUntil: "domcontentloaded" });
  await Page.locator("canvas[data-cad-ready=true][data-assembly-ready=true]").waitFor({ timeout: CadReadyMs });
  await Page.getByRole("button", { name: "AI control mode", exact: true }).click();
  await Page.waitForFunction(() => document.querySelector("video")?.dataset.captureReady === "true");
  await Page.locator('.ai-companion[data-state="ready"]').waitFor();

  // 1. The first close misses: Home, a new measurement and plan, and the second attempt holds it.
  {
    const Seen = await StartGrab("Grab the eraser");
    Miss = true;
    const Close1 = await RunAttempt("attempt 1");
    const Asked = Completions.length;
    // The eraser stands where the close pushed it from now on; the re-measure must find it there.
    Locate = Pushed;
    const HomeAt = await HomeAfterMiss(Asked, Close1, 1, 1);
    Assert.deepEqual(Since("grasp_retry", Close1).map(Event => Event.phase), ["failed", "home_sent"]);
    Miss = false;
    // The check-in at Home: the model is called with the retry's note, the new measurement and a new GRASP PLAN.
    await WaitFor(async () => Completions.length === Asked + 1 && await Approve.count() > 0, "the re-measure calls the model and its step is offered");
    const Again = Completions.at(-1);
    Assert.match(Again.Text, /GRASP RETRY 1 of 2: grasp attempt 1 failed \(the jaws closed all the way on nothing at the GRASP PLAN's grasp point\)\. The arm went all the way back to Home and the eraser is measured again in this check-in/);
    Assert.match(Again.Text, /TASK OBJECT "eraser": detected this check-in at X -3\.0, Y 36\.0/);
    // Home was the app's own motion: it comes on top of the 14 the task is allowed.
    Assert.match(Again.Text, /^AUTO CHECK-IN — motion 5 of 15 max for the ongoing task/m);
    Assert.match(Again.Text, /- Motion 4 \(the app's planned NEXT STEP, proposed by the app without asking you\): all the way back to Home \(every joint to its saved Home pose\) after a failed grasp attempt/);
    Assert.doesNotMatch(Again.Text, /GRASP ATTEMPT 1 FAILED|jaws missed|closed on nothing at the GRASP PLAN's grasp point \(the close may have pushed it\)/);
    const Rehomed = Since("grasp_retry", HomeAt).find(Event => Event.phase === "rehomed");
    Assert.deepEqual([Rehomed?.rehomes, "after_depth_seq" in (Rehomed ?? {})], [1, true], JSON.stringify(Rehomed));
    // The capture waited for a frame taken after the arm stopped at Home (the fake webcam has no frame numbers).
    const Vision = Since("vision", HomeAt).at(-1);
    Assert.equal("fresh_after_seq" in Vision, true, "The re-measure's capture is the fresh one");
    Assert.equal(Since("vision", Seen.At).filter(Event => "fresh_after_seq" in Event).length, 1, "Only the re-measure waits for a new frame");
    // The new plan is made from where it stands now: nothing of the first measurement is kept.
    const Plans = Since("grasp_plan", Seen.At);
    const Fresh = Plans.at(-1);
    Assert.deepEqual([Fresh.kept, Fresh.missed, Fresh.after_miss, Fresh.jaws_missed, Fresh.note], [false, null, null, false, null], JSON.stringify(Fresh));
    Assert.ok(Math.hypot(Fresh.grasp.x - Plans[0].grasp.x - 2, Fresh.grasp.y - Plans[0].grasp.y - 1) < 1.0,
      `The grasp point moved with the eraser (2 cm, 1 cm): ${JSON.stringify(Plans[0].grasp)} to ${JSON.stringify(Fresh.grasp)}`);
    Assert.equal(Since("reply", HomeAt).at(-1).model_call_reason, "the arm went back to Home after a failed grasp attempt and the object was measured again: the AI reads the new GRASP PLAN");
    Assert.ok(Again.Step?.gripper_before != null && Again.Step.target_cm, `The retry starts over (open and hover): ${JSON.stringify(Again.Step)}`);
    // The second attempt holds it; the lifted eraser is no longer measured on the desk, and the app ends the grab.
    OnCommand = Command => { if (Command.type === "move_servo" && Command.name === "gripper") Locate = Without; };
    await RunAttempt("attempt 2");
    await WaitFor(async () => await Strip.count() === 0, "the app ends the task after the second attempt's lift");
    Assert.match(await ReplyText(), /The GRASP PLAN is complete: the jaws closed partway on the eraser/);
    Assert.deepEqual(Since("task_end", Seen.At).map(Event => Event.source), ["app_done"]);
    // (A step that needs a look at the image, the descent beside an object measured once, is the model's as before.)
    Assert.equal(Since("reply", Seen.At).filter(Event => /went back to Home after a failed grasp attempt/.test(Event.model_call_reason ?? "")).length, 1, "The re-measure is told once");
    Assert.deepEqual(MovesSince(Seen.At).map(Command => Command.type), ["send_ik", "send_ik", "move_servo", "send_ik", "go_home", "send_ik", "send_ik", "move_servo", "send_ik"]);
    Assert.equal(Since("approve", Seen.At).length, 7, "Every motion was approved, Home included");
    await Page.screenshot({ path: Path.join(Output, "GraspRetry.png") });
  }

  // 1b. The lift after the missed close stops 3 cm short, low beside the eraser (2026-11-13 14:46:45: 1.1 cm short): the app
  // first rises straight up to the hover height, on its own card, then offers Home.
  {
    const Seen = await StartGrab("Grab the eraser");
    Miss = true;
    OnCommand = Command => { if (Command.type === "move_servo" && Command.name === "gripper") ShortZCm = 3; };
    const Close = await RunAttempt("the short lift");
    const Asked = Completions.length, Lift = MovesSince(Close)[1];
    await WaitFor(async () => await Approve.count() > 0 && await CardTitle() === "App's planned step", "the app offers the rise");
    ShortZCm = 0; OnCommand = null;
    Assert.equal(Completions.length, Asked, "No model call for the rise");
    Assert.match(await Page.locator('[data-planned-step="true"]').innerText(), /the app's recovery step after a failed grasp attempt/);
    Assert.match(await ReplyText(), /Grasp attempt 1 failed: .* The app's recovery step \(re-home retry 1 of 2; the AI was not asked\): rise straight up 3\.0 cm, clear of the eraser, before going back to Home/);
    const Offer = Since("planned_step", Close).filter(Event => Event.app_run && Event.offered).at(-1);
    Assert.deepEqual([Offer.grasp_retry, Offer.step], ["rise", '{"move_delta_cm":{"left":0,"farther":0,"up":3.0}}'], JSON.stringify(Offer));
    const RiseAt = await ApproveNow();
    await WaitFor(async () => MovesSince(RiseAt).length === 1, "the rise is sent");
    const Rise = MovesSince(RiseAt)[0];
    Assert.equal(Rise.type, "send_ik");
    Assert.ok(Math.hypot(Rise.target.x - Lift.target.x, Rise.target.y - Lift.target.y) < 0.11 && Math.abs(Rise.target.z - Lift.target.z) < 0.11,
      `Straight up to the hover height (where the lift was sent): ${JSON.stringify(Rise.target)} / ${JSON.stringify(Lift.target)}`);
    await HomeAfterMiss(Asked, Close, 1, 1);
    await WaitFor(async () => Completions.length === Asked + 1 && await Approve.count() > 0, "the re-measure calls the model");
    Assert.match(Completions.at(-1).Text, /GRASP RETRY 1 of 2/);
    Assert.match(Completions.at(-1).Text, /^AUTO CHECK-IN — motion 6 of 16 max for the ongoing task/m);
    await Page.getByRole("button", { name: "Stop task", exact: true }).click();
    await WaitFor(async () => await Strip.count() === 0, "Stop task ends the task");
    Assert.deepEqual(Since("grasp_retry", Seen.At).map(Event => Event.phase), ["failed", "home_sent", "rehomed"]);
  }

  // 2. Every close misses: two re-homes, then the third miss stops the task and says what failed each time.
  {
    const Seen = await StartGrab("Grab the eraser");
    Miss = true;
    let Asked = Completions.length;
    for (const Attempt of [1, 2]) {
      const Close = await RunAttempt(`attempt ${Attempt}`);
      Asked = Completions.length;
      await HomeAfterMiss(Asked, Close, Attempt, Attempt);
      await WaitFor(async () => Completions.length === Asked + 1 && await Approve.count() > 0, `retry ${Attempt}: the re-measure calls the model`);
      Assert.match(Completions.at(-1).Text, new RegExp(`GRASP RETRY ${Attempt} of 2: grasp attempt ${Attempt} failed`));
      Assert.equal(/This is the last retry: if this attempt fails too, the app stops the task\./.test(Completions.at(-1).Text), Attempt === 2);
      Asked = Completions.length;
    }
    const Close3 = await RunAttempt("attempt 3");
    Asked = Completions.length;
    await WaitFor(async () => await Strip.count() === 0, "the third miss stops the task");
    await Pause(1500);
    Assert.equal(MovesSince(Close3).length, 2, "Nothing is sent after the third miss (its close and lift were the last)");
    Assert.equal(await Approve.count(), 0);
    Assert.equal(Completions.length, Asked, "No model call at the stop");
    Assert.match(await ReplyText(), /Stopped: the grasp of the eraser failed 3 times, the last 2 after going back to Home and measuring it again \(the limit is 2 re-home retries\): attempt 1: the jaws closed all the way on nothing at the GRASP PLAN's grasp point; attempt 2: .*; attempt 3: /);
    Assert.equal(MovesSince(Seen.At).filter(Command => Command.type === "go_home").length, 2, "Two re-homes in all");
    Assert.deepEqual(Since("grasp_retry", Seen.At).map(Event => Event.phase), ["failed", "home_sent", "rehomed", "failed", "home_sent", "rehomed", "stopped"]);
    Assert.deepEqual(Since("task_end", Seen.At).map(Event => Event.source), ["app"]);
  }

  // 2b. A grasp that held is done with retries: the eraser is carried off and let go, and is then measured 13 cm from where
  // the plan had it, with the jaws open, nine motions into the task. No failed attempt, no Home.
  {
    const Seen = await StartGrab("Grab the eraser and move it closer");
    OnCommand = Command => { if (Command.type === "move_servo" && Command.name === "gripper") Locate = Without; };
    Scripted.length = 0;
    Scripted.push({ response_to_user: "Carrying it closer.", task_status: "continue", motion_proposal: { move_delta_cm: { left: 0, farther: -8, up: 2 } } },
      { response_to_user: "Letting it go.", task_status: "continue", motion_proposal: { direct_servo_targets: [{ name: "gripper", target_fraction: 0.8 }] } },
      { response_to_user: "It is where you wanted it.", task_status: "done", motion_proposal: null });
    await RunAttempt("the grasp that holds");
    UseScript = true;
    // The model is called after the lift (the request asks for more): it carries the eraser, then opens the jaws.
    await WaitFor(async () => Scripted.length === 2 && await Approve.count() > 0, "the model's carry is offered");
    const Carry = await ApproveNow();
    await WaitFor(async () => MovesSince(Carry).length === 1, "the carry is sent");
    await WaitFor(async () => Scripted.length === 1 && await Approve.count() > 0, "the model's release is offered");
    // Let go, it lies 13 cm nearer the arm than where the plan had it.
    OnCommand = () => { Locate = { ...Measured, objects: [{ ...Eraser, y: 22 }, Cup] }; };
    const Release = await ApproveNow();
    await WaitFor(async () => MovesSince(Release).length === 1, "the opening is sent");
    await WaitFor(async () => Scripted.length === 0 && await Strip.count() === 0, "the model ends the task");
    Assert.deepEqual(Since("task_end", Seen.At).map(Event => Event.source), ["model_done"]);
    UseScript = false;
    Assert.deepEqual(Since("grasp_retry", Seen.At), [], "A grasp that held is never a failed attempt");
    Assert.equal(MovesSince(Seen.At).filter(Command => Command.type === "go_home").length, 0);
  }

  // 3. The model's own go_home, outside a retry, is not sent.
  {
    await WaitFor(async () => await Strip.count() === 0 && await Approve.count() === 0, "no task is left");
    for (const [Name, Servo] of Object.entries(State.servos)) Object.assign(Servo, { target_raw: HomeServos[Name].target_raw, present_raw: HomeServos[Name].present_raw, grasp_hold: false });
    Object.assign(State.servos.shoulder_pan, { target_raw: HomeServos.shoulder_pan.present_raw - 150, present_raw: HomeServos.shoulder_pan.present_raw - 150 });
    Locate = Without; Miss = false; OnCommand = null;
    await Pause(600);
    const At = Date.now();
    await Page.unroute("**/ollama/**");
    await Page.route("**/ollama/**", async Route => {
      const Url = new URL(Route.request().url());
      if (!Url.pathname.endsWith("/api/chat")) return Route.fulfill({ json: { models: [{ name: "GraspRetryTest", size: 1000, context_length: 32768 }], capabilities: ["vision"] } });
      const Body = Route.request().postDataJSON();
      if (Body.messages.length === 0 || (Body.options?.num_predict === 1 && Body.messages.at(-1)?.role === "assistant")) return Route.fulfill({ json: { model: Body.model, message: { role: "assistant", content: "" }, done: true } });
      return Route.fulfill({ json: { model: Body.model, message: { role: "assistant", content: JSON.stringify({ response_to_user: "Going home.", task_status: "continue", motion_proposal: { go_home: true } }) },
        done: true, done_reason: "stop", prompt_eval_count: 10, eval_count: 5 } }).catch(() => {});
    });
    await Submit("Move the arm back a little");
    await WaitFor(async () => Since("result", At).length >= 1, "the model's go_home is answered");
    await Pause(1000);
    Assert.equal(await Approve.count(), 0, "No card to approve");
    Assert.equal(MovesSince(At).length, 0, "Nothing is sent");
    Assert.ok(Since("reply", At).some(Event => Event.possible === false && Event.issues.some(Issue => /go_home is accepted only as the NEXT STEP after a failed grasp attempt/.test(Issue))),
      JSON.stringify(Since("reply", At).map(Event => [Event.possible, Event.issues])));
  }

  Assert.deepEqual(Errors, []);
  console.log("PASS: a close on nothing makes the app offer Home itself (no model call), Approve sends one go_home, the check-in at Home keeps nothing measured before, waits for a new frame, plans again from where the object stands and tells the model; the second attempt holds it. With every close missing: two re-homes, then the third miss stops the task with each attempt's failure. A grasp that held is not judged again when the object is carried off and let go. The model's own go_home is not sent.");
} finally {
  for (const Timer of Timers) { clearInterval(Timer); clearTimeout(Timer); }
  await Browser.close(); await Server.Close();
}
