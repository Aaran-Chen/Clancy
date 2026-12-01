import { chromium as Chromium } from "playwright";
import { CadReadyMs, LaunchOptions, StartUiServer, BackendPython } from "./UiTestLib.mjs";
import { mkdirSync as MakeDirectory } from "node:fs";
import { execFileSync as Execute } from "node:child_process";
import { fileURLToPath as FilePath } from "node:url";
import Path from "node:path";
import Assert from "node:assert/strict";

// QUEUED MESSAGES (src/lib/QueuedMessages.ts; Aaran 2026-11-22): while an AI task runs, the task box stays usable; what
// is sent there waits under it (chips with an x, and a count) and the task goes on. The next check-in's prompt carries
// it, marked as the user's words, in order; then it leaves the queue and shows as sent. Later check-ins say it again as
// earlier words. A task that ends on its own (done, ask) sends what is still queued as an ordinary prompt; Stop task puts
// it back in the box unsent. Under a skills framework the bridge's skill planner gets it (skill "notes"); a bridge
// without notes keeps it for the Base task a hand-back runs. Everything is mocked (bridge, camera, model); no request
// reaches the real bridge or arm. It serves this checkout on 5191-5199 itself (UiTestLib.mjs).
const Root = Path.dirname(FilePath(import.meta.url)), Backend = Path.resolve(Root, "../back end");
const Python = BackendPython();
const State = JSON.parse(Execute(Python, ["-c", "import json, bridge_server; print(json.dumps(bridge_server.BridgeController().state_snapshot()))"], { cwd: Backend, encoding: "utf8" }));
Object.assign(State, { arm_connected: true, torque: true, port: "FAKE", motion_epoch: 5, motion_route: null, motion_fault: null });
for (const Servo of Object.values(State.servos)) Servo.moving = false;
// The bridge's skills block (back end/SkillRunner.py Runner.State): ready, not signed off (dry), with notes.
const IdleSkills = { version: "skills-v1", state: "idle", task: "", skill: "", arm: "", subtask: "", text: "", hand_back: "", chunks: 0, moved: false,
  dry_run: true, busy: false, history: [], timings: [], needs: [], signed_off: false, sign_off_why: "no sign-off", notes_told: [], notes_waiting: 0 };
let Skill = { ...IdleSkills };
let OnStart = null;
const Output = Path.join(Backend, "TestArtifacts"); MakeDirectory(Output, { recursive: true });
const Server = await StartUiServer();
const Browser = await Chromium.launch(LaunchOptions({ args: ["--use-fake-device-for-media-stream", "--use-fake-ui-for-media-stream"] }));
const Page = await Browser.newPage({ viewport: { width: 1600, height: 1000 }, permissions: ["camera"] });
const Errors = [], Commands = [], Completions = [], Events = [], Timers = new Set();
const Pause = Milliseconds => new Promise(Resolve => setTimeout(Resolve, Milliseconds));
Page.on("pageerror", Error => Errors.push(Error.message));
await Page.addInitScript(() => {
  Object.defineProperty(Navigator.prototype, "webdriver", { get: () => false });  // the session record, for this test
  localStorage.setItem("SO101.ManualDisconnect", "true");  // never connect an arm by itself
});
await Page.route("**/session-log/**", Route => { Events.push({ ...Route.request().postDataJSON(), At: Date.now() }); return Route.fulfill({ json: { ok: true } }); });
await Page.route("**/bridge-launch/**", Route => Route.fulfill({ json: { ok: true } }));
await Page.route("**/depth-server/**", Route => Route.fulfill({ json: {} }));

// The model: each scenario queues replies; a reply held until the test releases it is a call still in flight.
let Replies = [];
const Preloads = [], Held = [];
const LastUserText = Body => Body.messages.filter(Message => Message.role === "user" && Message.content).at(-1).content;
const TextOf = Content => typeof Content === "string" ? Content : Content.filter(Part => Part.type === "text").map(Part => Part.text).join("\n");
await Page.route("**/ollama/**", async Route => {
  const Url = new URL(Route.request().url());
  if (Url.pathname.endsWith("/tags")) return Route.fulfill({ json: { models: [{ name: "QueueTest", size: 1000 }] } });
  if (Url.pathname.endsWith("/show")) return Route.fulfill({ json: { capabilities: ["vision"] } });
  if (Url.pathname.endsWith("/ps")) return Route.fulfill({ json: { models: [{ name: "QueueTest", context_length: 32768 }] } });
  if (!Url.pathname.endsWith("/api/chat")) return Route.fulfill({ json: { data: [{ id: "QueueTest" }] } });
  const Body = Route.request().postDataJSON();
  if (Body.options?.num_predict === 1 && Body.messages.at(-1)?.role === "assistant") return Route.fulfill({ json: { model: Body.model, message: { role: "assistant", content: "" }, done: true, done_reason: "length" } });
  if (Body.messages.length === 0) {
    Preloads.push(Body);
    return Route.fulfill({ json: { model: Body.model, message: { role: "assistant", content: "" }, done: true, done_reason: "load" } });
  }
  const Text = TextOf(LastUserText(Body));
  Completions.push({ At: Date.now(), Body, Text });
  const Reply = Replies.shift() ?? { response_to_user: "Nothing to do.", task_status: "done", motion_proposal: null };
  const Content = typeof Reply === "function" ? await Reply(Text, Body) : Reply;
  return Route.fulfill({ json: { model: Body.model, message: { role: "assistant", content: JSON.stringify(Content) }, done: true, done_reason: "stop",
    prompt_eval_count: 10, eval_count: 5 } }).catch(() => {});
});
const HoldReply = Content => () => new Promise(Resolve => Held.push(() => Resolve(Content)));
const ReleaseHeld = () => { while (Held.length) Held.shift()(); };

// The bridge: /locate measures an eraser and a cup; the websocket runs each move like the real bridge.
const CameraCheck = { ok: true, angle_deg: 0.12, offset_cm: 0.08, reason: "", reference_fitted_at: "2026-09-28T21:10:00", seq: null };
const Measured = { ok: true, rms_cm: 0.22, camera_check: CameraCheck, withheld: [],
  objects: [{ label: "eraser", x: -5, y: 35, z: -2.3, top_z: -0.3, height_cm: 2, size_cm: [2, 5], method: "depth",
    support_measured: true, support_z_measured: -2.3, valid_fraction: 0.9, support_branch: "desk", task_match: false, task_query_only: false },
  { label: "cup", x: 0.2, y: 40.8, z: -2.3, top_z: 6.7, height_cm: 9, size_cm: [7, 7], method: "depth", task_match: false, task_query_only: false }] };
await Page.route("**:8000/**", async Route => {
  const Url = new URL(Route.request().url());
  if (Url.pathname === "/ports") return Route.fulfill({ json: [] });
  if (Url.pathname === "/ik/preview") return Route.fulfill({ json: { ok: false } });
  if (Url.pathname === "/locate") return Route.fulfill({ json: Measured }).catch(() => {});
  return Route.fulfill({ json: { ok: true, calibrated: false, points: [], point_count: 0 } });
});
let CommandQueue = Promise.resolve();
const RunCommand = async (Connected, Command) => {
  Commands.push({ ...Command, At: Date.now() });
  const Reply = (Ok, Text) => Connected.send(JSON.stringify({ type: "status", ok: Ok, text: Text }));
  if (Command.type === "skill") {
    if (Command.action === "start") { OnStart?.(Command); return Reply(true, "Skill run started (dry: no sign-off)"); }
    if (Command.action === "stop") { Skill = { ...Skill, busy: false, state: "stopped", text: "Stopped: Stop pressed" }; return Reply(true, "Skill run stopped"); }
    if (Command.action === "notes") { if ("notes_waiting" in Skill) Skill = { ...Skill, notes_waiting: Command.notes.length }; return Reply(true, `${Command.notes.length} messages wait for the skill planner`); }
  }
  if (!["send_ik", "move_servo", "go_home"].includes(Command.type)) return Reply(true, Command.type === "set_motion_speed" ? `Motion speed set to ${Command.percent}%` : "OK");
  if (State.motion_route) return Reply(false, "Wait for this motion to finish, or press Stop before another move");
  if (Command.type === "go_home") return Reply(true, "Moving home");
  await Pause(300);
  State.motion_epoch += 1; State.motion_route = { stage: 1, stages: 1 };
  if (Command.type === "send_ik") {
    State.target_cm = { x: Command.target.x, y: Command.target.y, z: Command.target.z }; State.wrist_pitch = Command.target.wrist_pitch;
    State.joint_positions = [...State.joint_positions.slice(0, -1), { x: -Command.target.x, y: Command.target.y, z: Command.target.z }];
  } else {
    Object.assign(State.servos[Command.name], { target_raw: Command.raw, present_raw: Command.raw });
  }
  for (const Servo of Object.values(State.servos)) Servo.moving = true;
  Reply(true, "Moving");
  Connected.send(JSON.stringify({ ...State, skills: Skill }));
  Timers.add(setTimeout(() => {
    State.motion_route = null;
    for (const Servo of Object.values(State.servos)) Servo.moving = false;
  }, 700));
};
await Page.routeWebSocket("**/ws", Connected => {
  const Push = () => Connected.send(JSON.stringify({ ...State, skills: Skill }));
  Push();
  const Timer = setInterval(Push, 100); Timers.add(Timer);
  Connected.onClose(() => { clearInterval(Timer); Timers.delete(Timer); });
  Connected.onMessage(Message => { CommandQueue = CommandQueue.then(() => RunCommand(Connected, JSON.parse(String(Message)))); });
});

const Approve = Page.getByRole("button", { name: "Approve", exact: true });
const Strip = Page.locator(".ai-task-strip");
const Box = Page.getByPlaceholder("Describe a task or movement");
const Chips = Page.locator(".ai-queue-chip");
const ChipTexts = async () => (await Chips.allInnerTexts()).map(Text => Text.trim());
const Sent = Page.locator(".ai-queue-sent");
const Submit = async Text => {
  await Box.fill(Text);
  await Page.getByRole("button", { name: "Send to AI", exact: true }).click();
};
const WaitFor = async (Condition, Message, TimeoutMs = 30000) => {
  const Started = Date.now();
  while (!(await Condition())) {
    if (Date.now() - Started > TimeoutMs) {
      throw new Error(`Timed out: ${Message}\nAI panel: ${await Page.locator(".ai-panel").innerText().catch(() => "")}\nLast events: ${JSON.stringify(Events.slice(-6).map(Event => [Event.type, Event.source ?? Event.reason ?? Event.reply]))}`);
    }
    await Pause(50);
  }
};
const TaskEnds = Since => Events.filter(Event => Event.type === "task_end" && Event.At >= Since);
const After = (Type, Since) => Events.filter(Event => Event.type === Type && Event.At >= Since);
let Rise = 1;
const Up = (Words = "Moving up.") => ({ response_to_user: Words, task_status: "continue", motion_proposal: { move_delta_cm: { left: 0, farther: 0, up: 2 + (Rise++ % 2) * 0.5 } } });
const NewBlock = /\nThe user said during the task \(new since your last reply, in order\): "use the left side", then "stop after this one"\.\nThese are the user's latest instructions: where they differ from the task, follow them\./;
try {
  await Page.goto(Server.Url, { waitUntil: "domcontentloaded" });
  await Page.locator("canvas[data-cad-ready=true][data-assembly-ready=true]").waitFor({ timeout: CadReadyMs });
  await Page.getByRole("button", { name: "AI control mode", exact: true }).click();
  await Page.waitForFunction(() => document.querySelector("video")?.dataset.captureReady === "true");
  await Page.locator('.ai-companion[data-state="ready"]').waitFor();
  await WaitFor(async () => Preloads.length === 1, "the model warm-up");

  // 1. Queued while motion 1 waits for approval: three chips, one removed; nothing is sent, the task does not stop.
  let Since = Date.now();
  Replies.push(Up());
  await Submit("Raise the arm a little");
  await WaitFor(async () => (await Approve.count()) > 0, "Approve shows");
  let Asked = Completions.length;
  await Submit("use the left side");
  // Typing spaces in the box is typing, never Stop and hold.
  await Box.click();
  await Page.keyboard.type("stop after this one");
  await Page.keyboard.press("Enter");
  await Submit("oops wrong one");
  await WaitFor(async () => (await Chips.count()) === 3, "three chips");
  Assert.deepEqual(await ChipTexts(), ["use the left side", "stop after this one", "oops wrong one"]);
  Assert.match(await Page.locator(".ai-queue-count").innerText(), /^3 queued for the next check-in$/);
  Assert.equal(await Box.inputValue(), "", "the box is cleared for the next message");
  await Page.getByRole("button", { name: "Remove queued message: oops wrong one", exact: true }).click();
  await WaitFor(async () => (await Chips.count()) === 2, "the chip is removed");
  Assert.deepEqual(await ChipTexts(), ["use the left side", "stop after this one"]);
  Assert.equal(await Page.locator(".ai-queue").getAttribute("data-count"), "2");
  await Page.screenshot({ path: Path.join(Output, "QueuedMessages.png") });
  await Pause(600);
  Assert.equal(Completions.length, Asked, "queuing calls nothing");
  Assert.deepEqual(TaskEnds(Since), [], "the task goes on");
  Assert.equal(await Strip.count(), 1);
  Assert.equal(await Approve.count(), 1, "motion 1 still waits for approval");
  Assert.ok(!Commands.some(Command => Command.At >= Since && /stop|hold|torque/.test(Command.type)), `nothing stopped: ${JSON.stringify(Commands.filter(Command => Command.At >= Since).map(Command => Command.type))}`);
  Assert.equal(After("message_queued", Since).length, 3);

  // 2. The check-in after motion 1 carries both, in order, marked as the user's; the chips go and show as sent. A message
  // queued while that check-in's model call is in flight (the box is not disabled) waits for the next one.
  Replies.push(HoldReply(Up("Going left.")));
  await Approve.click();
  await WaitFor(async () => Completions.length === Asked + 1 && Held.length === 1, "the check-in reaches the model");
  const CheckIn = Completions.at(-1).Text;
  Assert.match(CheckIn, /^AUTO CHECK-IN — motion 2 of \d+ max for the ongoing task: "Raise the arm a little"\./);
  Assert.match(CheckIn, NewBlock);
  Assert.doesNotMatch(CheckIn, /oops/);
  await WaitFor(async () => (await Chips.count()) === 0, "the delivered chips go");
  Assert.match(await Sent.innerText(), /^Sent to the AI at check-in 2: "use the left side", "stop after this one"$/);
  Assert.deepEqual(After("queued_messages_delivered", Since).map(Event => Event.texts), [["use the left side", "stop after this one"]]);
  Assert.equal(await Box.isEnabled(), true, "the box takes messages while the AI thinks");
  await Submit("a bit faster");
  await WaitFor(async () => (await Chips.count()) === 1, "queued while the model thinks");
  ReleaseHeld();
  await WaitFor(async () => (await Approve.count()) > 0, "Approve shows");
  Assert.deepEqual(await ChipTexts(), ["a bit faster"], "kept for the next check-in");
  Assert.deepEqual(TaskEnds(Since), []);
  // The stored turn keeps them for the conversation; the next check-in says the new one and the earlier ones again.
  Asked = Completions.length;
  Replies.push(HoldReply({ response_to_user: "Done: on the left.", task_status: "done", motion_proposal: null }));
  await Approve.click();
  await WaitFor(async () => Completions.length === Asked + 1 && Held.length === 1, "check-in 3 reaches the model");
  const CheckIn3 = Completions.at(-1);
  Assert.match(CheckIn3.Text, /\nThe user said during the task \(new since your last reply, in order\): "a bit faster"\.\nEarlier in this task the user said: "use the left side", then "stop after this one"\./);
  Assert.ok(CheckIn3.Body.messages.some(Message => Message.role === "user" && TextOf(Message.content).includes('"use the left side", then "stop after this one"') && Message !== CheckIn3.Body.messages.at(-1)),
    "the earlier check-in with the messages is in the conversation history");

  // 3. Queued at check-in 3 and the AI ends the task (done): the message is sent as an ordinary prompt afterwards.
  await Submit("now put it back");
  await WaitFor(async () => (await Chips.count()) === 1, "queued during check-in 3");
  Replies.push({ response_to_user: "Putting it back is not needed.", task_status: "done", motion_proposal: null });
  ReleaseHeld();
  await WaitFor(async () => TaskEnds(Since).some(Event => Event.source === "model_done"), "the AI ends the task");
  await WaitFor(async () => Completions.length === Asked + 2, "the queued message is sent after the task");
  Assert.match(Completions.at(-1).Text, /^now put it back\n/, "sent as a typed prompt: its own task");
  Assert.doesNotMatch(Completions.at(-1).Text, /The user said during the task|Earlier in this task/, "a new task starts without the last one's messages");
  await WaitFor(async () => (await Chips.count()) === 0, "no chips left");
  Assert.match(await Sent.innerText(), /^Sent to the AI after the task: "now put it back"$/);
  Assert.equal(After("queued_messages_sent_after", Since).length, 1);
  await WaitFor(async () => TaskEnds(Since).length === 2 && await Strip.count() === 0, "that prompt's task ends too");

  // 4. Stop task with a message queued: the stop is as always, nothing is sent, and the message is back in the box.
  Since = Date.now();
  Replies.push(Up());
  await Submit("Raise the arm a little");
  await WaitFor(async () => (await Approve.count()) > 0, "Approve shows");
  Asked = Completions.length;
  await Submit("grab the cup instead");
  await WaitFor(async () => (await Chips.count()) === 1, "queued");
  await Page.getByRole("button", { name: "Stop task", exact: true }).click();
  await WaitFor(async () => TaskEnds(Since).length === 1, "Stop task ends the task");
  Assert.equal(TaskEnds(Since)[0].source, "stop_task");
  await WaitFor(async () => (await Box.inputValue()) === "grab the cup instead", "the message is back in the box");
  await Pause(800);
  Assert.equal(Completions.length, Asked, "nothing is sent after a stop");
  Assert.equal(await Chips.count(), 0);
  Assert.equal(await Approve.count(), 0);
  Assert.equal(After("queued_messages_restored", Since).length, 1);
  await Box.fill("");

  // 5. Clancy + SmolVLA on a bridge with notes: queued during the skill run, the whole list goes to the bridge (a removed
  // chip goes too) and leaves the queue once the planner was told (notes_told); handed back, the Base task's first prompt
  // says it again as earlier words.
  await Page.evaluate(() => localStorage.setItem("SO101.AiFramework", "skills"));
  Skill = { ...IdleSkills };
  OnStart = Message => { Skill = { ...Skill, state: "planning", busy: true, task: Message.task, text: "Qwen is choosing the first skill", notes_told: [], notes_waiting: 0 }; };
  Since = Date.now();
  Replies.push({ response_to_user: "Which cup?", task_status: "ask", motion_proposal: null });
  await Submit("pick up the cup");
  await WaitFor(async () => Commands.some(Command => Command.At >= Since && Command.type === "skill" && Command.action === "start"), "the skill run starts");
  await Submit("use the left arm");
  await Submit("never mind");
  const Notes = () => Commands.filter(Command => Command.At >= Since && Command.type === "skill" && Command.action === "notes");
  await WaitFor(async () => Notes().some(Command => Command.notes.length === 2), "both notes go to the bridge");
  await Page.getByRole("button", { name: "Remove queued message: never mind", exact: true }).click();
  await WaitFor(async () => Notes().at(-1).notes.length === 1, "the removal goes to the bridge too");
  const [Note] = Notes().at(-1).notes;
  Assert.equal(Note.text, "use the left arm");
  Skill = { ...Skill, notes_told: [Note.id], notes_waiting: 0, state: "running", skill: "pick", text: "Pick: the cup" };
  await WaitFor(async () => (await Chips.count()) === 0, "told to the planner, it leaves the queue");
  Assert.match(await Sent.innerText(), /^Sent to Clancy \+ SmolVLA's skill planner: "use the left arm"$/);
  Asked = Completions.length;
  Skill = { ...Skill, state: "handed_back", busy: false, hand_back: "no skill fits", text: "Handed back" };
  await WaitFor(async () => Completions.length === Asked + 1, "Base runs the handed-back task");
  Assert.match(Completions.at(-1).Text, /^pick up the cup\n/);
  Assert.match(Completions.at(-1).Text, /\nEarlier in this task the user said: "use the left arm"\./);
  Assert.doesNotMatch(Completions.at(-1).Text, /never mind|new since your last reply/);
  await WaitFor(async () => TaskEnds(Since).some(Event => Event.source === "model_ask"), "the Base task asks");

  // 6. A bridge without notes: the message waits through the skill run and the Base task the hand-back runs reads it.
  const { notes_told, notes_waiting, ...NoNotes } = IdleSkills;
  Skill = { ...NoNotes };
  OnStart = Message => { Skill = { ...Skill, state: "planning", busy: true, task: Message.task, text: "Qwen is choosing the first skill" }; };
  Since = Date.now();
  Replies.push({ response_to_user: "The left one?", task_status: "ask", motion_proposal: null });
  await Submit("pick up the eraser");
  await WaitFor(async () => Commands.some(Command => Command.At >= Since && Command.type === "skill" && Command.action === "start"), "the skill run starts");
  await Submit("the one on the left");
  await WaitFor(async () => (await Chips.count()) === 1, "queued");
  await Pause(600);
  Assert.equal(Notes().length, 0, "no notes to a bridge without them");
  Asked = Completions.length;
  Skill = { ...Skill, state: "handed_back", busy: false, hand_back: "no skill fits", text: "Handed back" };
  await WaitFor(async () => Completions.length === Asked + 1, "Base runs the handed-back task");
  Assert.match(Completions.at(-1).Text, /^pick up the eraser\nThe user said during the task \(new since your last reply, in order\): "the one on the left"\./);
  await WaitFor(async () => (await Chips.count()) === 0, "delivered");
  await WaitFor(async () => TaskEnds(Since).some(Event => Event.source === "model_ask"), "the Base task asks");
  await Page.evaluate(() => localStorage.removeItem("SO101.AiFramework"));

  // 7. With nothing running, Send sends at once as before.
  Since = Date.now();
  Asked = Completions.length;
  await Submit("Describe the workspace; do not move.");
  await WaitFor(async () => Completions.length === Asked + 1, "sent at once");
  Assert.equal(After("message_queued", Since).length, 0);

  Assert.deepEqual(Errors, []);
  console.log("PASS: messages sent during a task are queued (chips with an x and a count) without calling the model or stopping the task; the next check-in carries them in order as the user's latest instructions, they leave the queue and show as sent, and later check-ins repeat them as earlier words; one queued while the model thinks waits for the next check-in; a task the AI ends sends what is still queued as a prompt; Stop task puts it back in the box unsent; under Clancy + SmolVLA the bridge's planner gets them (notes, removals included) and the hand-back's Base prompt repeats them, and a bridge without notes leaves them for that Base prompt; idle, Send sends at once.");
} finally {
  for (const Timer of Timers) { clearInterval(Timer); clearTimeout(Timer); }
  await Browser.close(); await Server.Close();
}
