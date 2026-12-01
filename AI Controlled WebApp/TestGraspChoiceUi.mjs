import { chromium as Chromium } from "playwright";
import { CadReadyMs, LaunchOptions, StartUiServer, BackendPython } from "./UiTestLib.mjs";
import { mkdirSync as MakeDirectory } from "node:fs";
import { execFileSync as Execute } from "node:child_process";
import { fileURLToPath as FilePath } from "node:url";
import Path from "node:path";
import Assert from "node:assert/strict";

// GRASP CHOICES (src/lib/GraspChoice.ts, GripStrength.ts, WristPreset.ts), in the page, against a mocked bridge, camera
// and model. 2026-11-13, Aaran: the AI decides how hard the gripper presses per object ("for the bag of chips, maybe it
// doesn't need to press at its max servo strength") and the wrist angle ("for the popcorn bag it's probably not the best
// idea to use a horizontal wrist angle to the table").
// 1. A popcorn bag standing up is planned level by its shape (Auto). The model's first reply names wrist_preset "angled"
//    and grip_strength "gentle": the grasp is planned again with the model's preset, the stale step is not left to approve,
//    the model gets the new plan's NEXT STEP in one more turn, and the close goes to the bridge with "grip":"gentle"
//    (the card says so). The opening before it carries no grip.
// 2. The task's words and Settings come first: "horizontally" keeps the level plan whatever the model says (no re-plan,
//    one model call), and Settings > Grasp > Grip strength Firm closes firm whatever the model says.
// 3. A reply that names neither: nothing changes (one model call, the close carries no grip: full strength as before).
// No request reaches the real bridge, camera or model. It serves this checkout on 5191-5199 itself (UiTestLib.mjs).
const Root = Path.dirname(FilePath(import.meta.url)), Backend = Path.resolve(Root, "../back end");
const Python = BackendPython();
const State = JSON.parse(Execute(Python, ["-c", "import json, bridge_server; print(json.dumps(bridge_server.BridgeController().state_snapshot()))"], { cwd: Backend, encoding: "utf8" }));
Assert.equal(State.grip_strength_version, "torque-limit-v1", "the bridge's state reports the grip strength version");
Object.assign(State, { arm_connected: true, torque: true, port: "FAKE", motion_epoch: 5, motion_route: null, motion_fault: null });
// This suite runs the hover and descent, as a bridge without the contact advance gets them: the push-in approach (GraspPlan.ts
// GraspRules.PushIn), which the page plans for a bridge that reports contact_stop_version, has its own suite (TestPushInUi.mjs).
delete State.contact_stop_version;
for (const Servo of Object.values(State.servos)) Servo.moving = false;
const HomeJoints = structuredClone(State.joint_positions);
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

// The model (Ollama's native /api/chat): each scenario queues replies; a reply may read the prompt it answers.
let Replies = [];
const LastUserText = Body => Body.messages.filter(Message => Message.role === "user" && Message.content).at(-1).content;
const TextOf = Content => typeof Content === "string" ? Content : Content.filter(Part => Part.type === "text").map(Part => Part.text).join("\n");
await Page.route("**/ollama/**", async Route => {
  const Url = new URL(Route.request().url());
  if (Url.pathname.endsWith("/tags")) return Route.fulfill({ json: { models: [{ name: "GraspChoiceTest", size: 1000 }] } });
  if (Url.pathname.endsWith("/show")) return Route.fulfill({ json: { capabilities: ["vision"] } });
  if (Url.pathname.endsWith("/ps")) return Route.fulfill({ json: { models: [{ name: "GraspChoiceTest", context_length: 32768 }] } });
  if (!Url.pathname.endsWith("/api/chat")) return Route.fulfill({ json: { data: [{ id: "GraspChoiceTest" }] } });
  const Body = Route.request().postDataJSON();
  // The check-in prefix warm-up (App.tsx warmAiPromptPrefix): one token, its reply thrown away; not a model ask.
  if (Body.options?.num_predict === 1 && Body.messages.at(-1)?.role === "assistant") return Route.fulfill({ json: { model: Body.model, message: { role: "assistant", content: "" }, done: true, done_reason: "length" } });
  if (Body.messages.length === 0) return Route.fulfill({ json: { model: Body.model, message: { role: "assistant", content: "" }, done: true, done_reason: "load" } });
  const Text = TextOf(LastUserText(Body));
  Completions.push({ At: Date.now(), Body, Text });
  const Reply = Replies.shift() ?? { response_to_user: "Nothing to do.", task_status: "ask", motion_proposal: null };
  const Content = typeof Reply === "function" ? await Reply(Text, Body) : Reply;
  return Route.fulfill({ json: { model: Body.model, message: { role: "assistant", content: JSON.stringify(Content) }, done: true, done_reason: "stop",
    prompt_eval_count: 10, eval_count: 5 } }).catch(() => {});
});

// The bridge's /locate: a popcorn bag standing on the desk (10 cm tall, 6 by 4.5 cm across: "upright" by its shape, as a
// can is) and an eraser lying flat.
const CameraCheck = { ok: true, angle_deg: 0.12, offset_cm: 0.08, reason: "", reference_fitted_at: "2026-09-28T21:10:00", seq: null };
const Bag = { label: "popcorn bag", x: 0.4, y: 26, z: -3.99, top_z: 6, height_cm: 9.99, size_cm: [6, 4.5], method: "depth",
  support_measured: true, support_z_measured: -3.55, valid_fraction: 0.7, support_branch: "desk" };
const Eraser = { label: "eraser", x: -5, y: 35, z: -2.3, top_z: -0.3, height_cm: 2, size_cm: [2, 5], method: "depth",
  support_measured: true, support_z_measured: -2.3, valid_fraction: 0.9, support_branch: "desk" };
const Measured = { ok: true, rms_cm: 0.22, camera_check: CameraCheck, withheld: [], objects: [Bag, Eraser] };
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
// target; a gripper close stops on the object (the bridge's grasp hold, 25% open); an opening gets there.
const GripperMin = State.servos.gripper.range_min, GripperMax = State.servos.gripper.range_max, ClosedRaw = 699;
const HeldRaw = Math.round(GripperMin + 0.25 * (GripperMax - GripperMin));
let Quiet = false, CommandQueue = Promise.resolve(), OnCommand = null;
const RunCommand = async (Connected, Command) => {
  Commands.push({ ...Command, At: Date.now() });
  const Reply = (Ok, Text) => Connected.send(JSON.stringify({ type: "status", ok: Ok, text: Text }));
  if (!["send_ik", "move_servo", "go_home"].includes(Command.type)) return Reply(true, "OK");
  if (State.motion_route) return Reply(false, "Wait for this motion to finish, or press Stop before another move");
  if (Command.type === "go_home") return Reply(true, "Moving home");
  Quiet = true;
  await Pause(150);
  Quiet = false;
  OnCommand?.(Command);
  State.motion_epoch += 1; State.motion_route = { stage: 1, stages: 1 };
  const Gripper = State.servos.gripper;
  const SetGripper = Raw => Object.assign(Gripper, Raw < Gripper.present_raw - 50
    ? { target_raw: Math.max(Raw, HeldRaw), present_raw: Math.max(Raw, HeldRaw), grasp_hold: Raw < HeldRaw }
    : { target_raw: Raw, present_raw: Raw, grasp_hold: false });
  if (Command.type === "send_ik") {
    State.target_cm = { x: Command.target.x, y: Command.target.y, z: Command.target.z }; State.wrist_pitch = Command.target.wrist_pitch;
    State.joint_positions = [...State.joint_positions.slice(0, -1), { x: -Command.target.x, y: Command.target.y, z: Command.target.z }];
    if (Command.gripper_raw != null) SetGripper(Command.gripper_raw);
  } else if (Command.name === "gripper") {
    SetGripper(Command.raw);
    // As the bridge does (GripStrength.py): the level a close was asked with, none once the jaws move any other way.
    State.grip_strength = Command.grip && Gripper.grasp_hold ? { level: Command.grip, torque_limit: { gentle: 300, normal: 600, firm: 1000 }[Command.grip] } : null;
  } else Object.assign(State.servos[Command.name], { target_raw: Command.raw, present_raw: Command.raw });
  for (const Servo of Object.values(State.servos)) Servo.moving = true;
  Reply(true, "Moving");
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
const WaitFor = async (Condition, Message, TimeoutMs = 60000) => {
  const Started = Date.now();
  while (!(await Condition())) {
    if (Date.now() - Started > TimeoutMs) {
      const Shown = await Page.locator(".ai-panel").innerText().catch(() => "");
      throw new Error(`Timed out: ${Message}\nAI panel: ${Shown}\nLast events: ${JSON.stringify(Events.slice(-8).map(Event => [Event.type, Event.reason ?? Event.reply ?? Event.issues ?? Event.outcome ?? Event.wrist_verdict]))}`
        + `\nModel calls: ${JSON.stringify(Events.filter(Event => Event.type === "reply").slice(-4).map(Event => Event.model_call_reason ?? Event.attempt))}`
        + `\nPlans: ${JSON.stringify(Events.filter(Event => Event.type === "grasp_plan").slice(-4).map(Event => [Event.kept, Event.note, Event.wrist_preset, Event.pitch]))}`);
    }
    await Pause(50);
  }
};
const Since = (Type, At) => Events.filter(Event => Event.type === Type && Event.At >= At);
const MovesSince = At => Commands.filter(Command => Command.At >= At && ["move_servo", "send_ik", "go_home"].includes(Command.type));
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
const GripNote = Page.locator("[data-grip-strength]");

// A new grab from the arm's home pose, the jaws nearly closed. Choice: the keys the model adds to each of its replies.
// Returns what the model was shown: its first prompt, and the prompts of any later turns.
const StartGrab = async (Task, Choice) => {
  await WaitFor(async () => await Strip.count() === 0 && await Approve.count() === 0, "no task is left before the next one");
  State.joint_positions = structuredClone(HomeJoints);
  State.target_cm = { x: 0, y: 45, z: 0 };
  Object.assign(State.servos.gripper, { present_raw: ClosedRaw, target_raw: ClosedRaw, grasp_hold: false });
  State.grip_strength = null;
  Locate = Measured; OnCommand = null;
  await Pause(600);
  const Seen = { Texts: [], Steps: [], Asked: Completions.length, At: Date.now(), ApproveSeenBeforeLastReply: false };
  Replies.length = 0;
  const Copy = async Text => {
    // Whether a card could be approved while this turn was being asked: the step of a plan made again must not be.
    if (Seen.Texts.length) Seen.ApproveSeenBeforeLastReply = await Approve.count() > 0;
    Seen.Texts.push(Text); Seen.Steps.push(NextStep(Text));
    return { response_to_user: `Step for turn ${Seen.Texts.length}.`, task_status: "continue", motion_proposal: Seen.Steps.at(-1), ...Choice };
  };
  // (Later steps: the app proposes a kept plan's steps itself; a best-effort plan's descent goes to the model, which copies it.)
  Replies.push(Copy, Copy, Copy, Copy, Copy, Copy);
  await Submit(Task);
  return Seen;
};
// Approves the card shown now; checks nothing moved before the click.
const ApproveNow = async () => {
  const Before = Date.now();
  await Pause(500);
  Assert.equal(MovesSince(Before).length, 0, "Nothing is sent while the card waits for Approve");
  const At = Date.now();
  await Approve.click();
  return At;
};
// From the offered open-and-hover: approve each step of the grasp (the hover, the descent, the close and lift), whoever
// proposes it (the app, or the model copying the NEXT STEP). Returns the hover, the close and the lift as they reached
// the bridge, what the card said of the grip before the close was approved, and what it said on the steps before it.
const RunToTheClose = async () => {
  const CardNow = async () => await GripNote.count() ? { Text: await GripNote.innerText(), Level: await GripNote.getAttribute("data-grip-strength") } : null;
  const Closes = Command => Command.type === "move_servo" && Command.name === "gripper" && Command.raw < HeldRaw;
  // Held in the jaws from the close on, the camera no longer measures it on the desk.
  OnCommand = Command => { if (Closes(Command)) Locate = { ...Measured, objects: [Eraser] }; };
  let Hover = null, Grip = null, Up = null, Card = null;
  const Earlier = [];
  for (let Step = 1; Step <= 6 && !Grip; Step++) {
    await WaitFor(async () => await Approve.count() > 0, `step ${Step} of the grasp is offered`);
    const Shown = await CardNow();
    const At = await ApproveNow();
    await WaitFor(async () => MovesSince(At).length >= 1 && (await Approve.count() > 0 || await Strip.count() === 0), `step ${Step} ran, and the next is offered or the task ended`);
    const Moves = MovesSince(At);
    Hover ??= Moves[0];
    Grip = Moves.find(Closes) ?? null;
    if (Grip) { Up = Moves[Moves.indexOf(Grip) + 1] ?? null; Card = Shown; } else Earlier.push(Shown);
  }
  Assert.ok(Grip, "the grasp reached its close");
  // The grab-only task ends after the lift (the app's own ending, or Stop task where the model was asked for the step).
  if (await Strip.count()) await Page.getByRole("button", { name: "Stop task", exact: true }).click();
  await WaitFor(async () => await Strip.count() === 0, "the task ended");
  return { Hover, Grip, Up, Card, Earlier };
};

try {
  await Page.goto(Server.Url, { waitUntil: "domcontentloaded" });
  await Page.locator("canvas[data-cad-ready=true][data-assembly-ready=true]").waitFor({ timeout: CadReadyMs });
  await Page.getByRole("button", { name: "AI control mode", exact: true }).click();
  await Page.waitForFunction(() => document.querySelector("video")?.dataset.captureReady === "true");
  await Page.locator('.ai-companion[data-state="ready"]').waitFor();

  // 1. The popcorn bag: planned level by its shape; the model says "angled" and "gentle".
  {
    const Seen = await StartGrab("Grab the popcorn bag", { wrist_preset: "angled", grip_strength: "gentle" });
    await WaitFor(async () => await Approve.count() > 0 && Seen.Texts.length >= 2, "the step of the grasp planned again is offered");
    // The prompt teaches the choices, and the first plan was Auto's: level, because the bag measures upright.
    const System = Completions[Seen.Asked].Body.messages[0].content;
    Assert.match(System, /GRASP CHOICES: when the task is to grasp, pick up or carry an object, add two keys to your reply beside task_status/);
    Assert.match(Seen.Texts[0], /WRIST PRESET: horizontal \(level with the ground\), wrist -?[\d.]+ deg \(Auto: it stands upright/);
    // Two model turns: the task's start, and the one after the grasp was planned again with the model's preset.
    Assert.equal(Completions.length, Seen.Asked + 2, "One more turn, with the new plan's NEXT STEP");
    Assert.match(Seen.Texts[1], /^WRIST PRESET: you chose "angled" \(45 deg down\) for the popcorn bag, and the GRASP PLAN you were given was made with another wrist preset\. The app has planned the grasp again with yours\./);
    Assert.match(Seen.Texts[1], /WRIST PRESET: 45 deg down, wrist -?[\d.]+ deg \(you chose it for this object \(your wrist_preset\)\)/);
    Assert.equal(Seen.ApproveSeenBeforeLastReply, false, "The first plan's step was not left to approve while the grasp was planned again");
    const [Shape, Chosen] = Since("grasp_plan", Seen.At);
    Assert.deepEqual([Shape.wrist_preset, Shape.wrist_preset_by, Shape.wrist_preset_setting], ["horizontal", "auto", "auto"], JSON.stringify(Shape));
    Assert.deepEqual([Chosen.wrist_preset, Chosen.wrist_preset_by, Chosen.wrist_preset_setting, Chosen.kept], ["angled", "ai", "angled", false], JSON.stringify(Chosen));
    Assert.ok(Shape.pitch >= -10 && Math.abs(Chosen.pitch + 45) <= 10, `level ${Shape.pitch}, then ${Chosen.pitch}`);
    const Choice = Since("grasp_choice", Seen.At);
    Assert.deepEqual([Choice[0].wrist_preset, Choice[0].grip_strength, Choice[0].wrist_verdict, Choice[0].grip, Choice[0].grip_by], ["angled", "gentle", "take", "gentle", "ai"]);
    const Replan = Since("wrist_preset_replan", Seen.At);
    Assert.deepEqual(Replan.map(Event => [Event.wrist_preset, Event.outcome, Event.planned_preset]), [["angled", "replanned", "angled"]]);
    // The step offered is the new plan's: its hover point at the new wrist pitch, not the level plan's.
    Assert.notDeepEqual(Seen.Steps[1], Seen.Steps[0]);
    Assert.ok(Math.abs(Seen.Steps[1].wrist_pitch_degrees + 45) <= 10 && Seen.Steps[0].wrist_pitch_degrees >= -10, JSON.stringify(Seen.Steps));
    const Offered = Since("result", Seen.At).at(-1);
    Assert.ok(Math.abs(Offered.approvable.wrist_pitch_degrees - Seen.Steps[1].wrist_pitch_degrees) < 0.11, JSON.stringify(Offered.approvable));
    const Run = await RunToTheClose();
    // The hover went out at the model's wrist angle, opening the jaws on the way, with no grip: an opening is full strength.
    Assert.ok(Math.abs(Run.Hover.target.wrist_pitch - Seen.Steps[1].wrist_pitch_degrees) < 0.11, JSON.stringify(Run.Hover));
    Assert.equal("grip" in Run.Hover, false);
    // The close carries the model's grip strength, and the card said so before it was approved; the lift carries none.
    Assert.deepEqual([Run.Grip.type, Run.Grip.name, Run.Grip.raw, Run.Grip.grip], ["move_servo", "gripper", GripperMin, "gentle"], JSON.stringify(Run.Grip));
    Assert.equal(Run.Up.type, "send_ik");
    Assert.equal("grip" in Run.Up, false);
    Assert.deepEqual(Run.Card, { Text: "Grip strength: gentle (30% of the gripper's strength), the AI's choice for this object", Level: "gentle" });
    Assert.deepEqual(Run.Earlier, [null, null], "The hover (an opening) and the descent show no grip strength: only the close");
    Assert.deepEqual(Since("grip_strength", Seen.At).map(Event => [Event.level, Event.by, Event.torque_limit]), [["gentle", "ai", 300]]);
    Assert.equal(Since("task_end", Seen.At).length, 1);
    await Page.screenshot({ path: Path.join(Output, "GraspChoice.png") });
  }

  // 2. The task's words and Settings come first.
  {
    await Page.getByRole("button", { name: "Settings", exact: true }).click();
    const Panel = Page.getByRole("dialog", { name: "Settings", exact: true });
    await Panel.waitFor();
    const Select = Panel.getByLabel("Grip strength", { exact: true });
    Assert.equal(await Select.inputValue(), "auto");
    Assert.deepEqual(await Select.locator("option").allInnerTexts(), ["Auto (the AI picks by the object)", "Gentle (30%)", "Normal (60%)", "Firm (full strength)"]);
    await Select.selectOption("firm");
    await Page.waitForFunction(() => localStorage.getItem("SO101.Dashboard.v1.GripStrength") === '"firm"');
    Assert.equal(await Panel.getByLabel("Wrist angle", { exact: true }).locator("option").first().innerText(), "Auto (the AI picks by the object, else by its shape)");
    await Panel.getByRole("button", { name: "Close settings" }).click().catch(async () => { await Page.keyboard.press("Escape"); });
    await Panel.waitFor({ state: "hidden" });
    const Seen = await StartGrab("Grab the popcorn bag horizontally", { wrist_preset: "above", grip_strength: "gentle" });
    await WaitFor(async () => await Approve.count() > 0, "the model's first step is offered");
    Assert.equal(Completions.length, Seen.Asked + 1, "One model call: the task's words chose the wrist, nothing is planned again");
    Assert.match(Seen.Texts[0], /WRIST PRESET: horizontal \(level with the ground\), wrist -?[\d.]+ deg \(the task asked for it\)/);
    const Choice = Since("grasp_choice", Seen.At);
    Assert.deepEqual([Choice[0].wrist_verdict, Choice[0].wrist_preset_setting, Choice[0].wrist_preset_by, Choice[0].grip, Choice[0].grip_by], ["overruled", "horizontal", "task", "firm", "setting"]);
    Assert.equal(Since("wrist_preset_replan", Seen.At).length, 0);
    Assert.deepEqual(Since("grasp_plan", Seen.At).map(Event => [Event.wrist_preset, Event.wrist_preset_by]), [["horizontal", "task"]]);
    const Run = await RunToTheClose();
    Assert.ok(Run.Hover.target.wrist_pitch >= -10, JSON.stringify(Run.Hover.target));
    Assert.equal(Run.Grip.grip, "firm", JSON.stringify(Run.Grip));
    Assert.deepEqual(Run.Card, { Text: "Grip strength: firm (the gripper's full strength), Settings", Level: "firm" });
    Assert.deepEqual(Since("grip_strength", Seen.At).map(Event => [Event.level, Event.by, Event.torque_limit]), [["firm", "setting", 1000]]);
    // Back to Auto for the last scenario.
    await Page.getByRole("button", { name: "Settings", exact: true }).click();
    await Panel.waitFor();
    await Panel.getByLabel("Grip strength", { exact: true }).selectOption("auto");
    await Page.waitForFunction(() => localStorage.getItem("SO101.Dashboard.v1.GripStrength") === '"auto"');
    await Panel.getByRole("button", { name: "Close settings" }).click().catch(async () => { await Page.keyboard.press("Escape"); });
    await Panel.waitFor({ state: "hidden" });
  }

  // 3. A reply that names neither: as before. One model call, the plan by the shape, the close with no grip.
  {
    const Seen = await StartGrab("Grab the popcorn bag", {});
    await WaitFor(async () => await Approve.count() > 0, "the model's first step is offered");
    Assert.equal(Completions.length, Seen.Asked + 1);
    Assert.equal(Since("grasp_choice", Seen.At).length, 0);
    Assert.equal(Since("wrist_preset_replan", Seen.At).length, 0);
    Assert.deepEqual(Since("grasp_plan", Seen.At).map(Event => [Event.wrist_preset, Event.wrist_preset_by]), [["horizontal", "auto"]]);
    const Run = await RunToTheClose();
    Assert.deepEqual([Run.Grip.type, Run.Grip.name, Run.Grip.raw], ["move_servo", "gripper", GripperMin]);
    Assert.equal("grip" in Run.Grip, false, "No level: the close is sent as before, and the bridge runs it at full strength");
    Assert.equal(Run.Card, null);
    Assert.equal(Since("grip_strength", Seen.At).length, 0);
  }

  Assert.deepEqual(Errors, []);
  console.log("PASS: a popcorn bag standing up is planned level by its shape; the model's wrist_preset plans it again at 45 deg with one more model turn and no stale step to approve, and its grip_strength goes to the bridge with the close (gentle), shown on the card; the task's words and Settings come before the model's choices; a reply naming neither changes nothing (no grip sent).");
} finally {
  for (const Timer of Timers) { clearInterval(Timer); clearTimeout(Timer); }
  await Browser.close(); await Server.Close();
}
