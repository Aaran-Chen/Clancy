import { chromium as Chromium } from "playwright";
import { CadReadyMs, LaunchOptions, StartUiServer, BackendPython } from "./UiTestLib.mjs";
import { mkdirSync as MakeDirectory } from "node:fs";
import { execFileSync as Execute } from "node:child_process";
import { fileURLToPath as FilePath } from "node:url";
import Path from "node:path";
import Assert from "node:assert/strict";

// The context meter under the Clancy card and auto-compaction, through the page's real task loop against a
// mocked bridge, camera and model: the setting and its recommended default, the meter's reported total and breakdown,
// compaction at the chosen point, what a compacted check-in still carries, and the held-object drop guard after one.
// No request reaches the real bridge or arm. The pure rules are TestAiContext.mjs.
const Root = Path.dirname(FilePath(import.meta.url)), Backend = Path.resolve(Root, "../back end");
const State = JSON.parse(Execute(BackendPython(), ["-c", "import json, bridge_server; print(json.dumps(bridge_server.BridgeController().state_snapshot()))"], { cwd: Backend, encoding: "utf8" }));
Object.assign(State, { arm_connected: true, torque: true, port: "FAKE", motion_epoch: 5, motion_route: null, motion_fault: null });
for (const Servo of Object.values(State.servos)) Servo.moving = false;
const Output = Path.join(Backend, "TestArtifacts"); MakeDirectory(Output, { recursive: true });
const Server = await StartUiServer();
const Browser = await Chromium.launch(LaunchOptions({ args: ["--use-fake-device-for-media-stream", "--use-fake-ui-for-media-stream"] }));
const Page = await Browser.newPage({ viewport: { width: 1600, height: 1000 }, permissions: ["camera"] });
const Errors = [], Commands = [], Completions = [], Events = [], Timers = new Set();
const Pause = Milliseconds => new Promise(Resolve => setTimeout(Resolve, Milliseconds));
Page.on("pageerror", Error => Errors.push(Error.message));
await Page.addInitScript(() => Object.defineProperty(Navigator.prototype, "webdriver", { get: () => false }));
await Page.route("**/session-log/**", Route => { Events.push({ ...Route.request().postDataJSON(), At: Date.now() }); return Route.fulfill({ json: { ok: true } }); });
await Page.route("**/bridge-launch/**", Route => Route.fulfill({ json: { ok: true } }));
await Page.route("**/depth-server/**", Route => Route.fulfill({ json: {} }));

// The model: each reply a small move with long words, so the earlier turns fill the window; or NextReply's.
let NextReply = null, ReplyCount = 0, Reported = { prompt_eval_count: 9000, eval_count: 50 };
await Page.route("**/ollama/**", async Route => {
  const Url = new URL(Route.request().url());
  if (Url.pathname.endsWith("/tags")) return Route.fulfill({ json: { models: [{ name: "ContextTest", size: 1000 }] } });
  if (Url.pathname.endsWith("/show")) return Route.fulfill({ json: { capabilities: ["vision"] } });
  if (Url.pathname.endsWith("/ps")) return Route.fulfill({ json: { models: [{ name: "ContextTest", context_length: 32768 }] } });
  if (!Url.pathname.endsWith("/api/chat")) return Route.fulfill({ status: 404, json: {} });
  const Body = Route.request().postDataJSON();
  // The check-in prefix warm-up (App.tsx warmAiPromptPrefix): one token, its reply thrown away; not a model ask.
  if (Body.options?.num_predict === 1 && Body.messages.at(-1)?.role === "assistant") return Route.fulfill({ json: { model: Body.model, message: { role: "assistant", content: "" }, done: true, done_reason: "length" } });
  if (Body.messages.length === 0) return Route.fulfill({ json: { model: Body.model, message: { role: "assistant", content: "" }, done: true, done_reason: "load" } });
  Completions.push(Body);
  ReplyCount += 1;
  const Reply = NextReply?.(Body) ?? { response_to_user: `Reply ${ReplyCount} words ${"w".repeat(6000)}`, task_status: "continue",
    motion_proposal: { move_delta_cm: { left: ReplyCount % 2 ? 4 : -4, farther: 0, up: 1 } } };
  NextReply = null;
  return Route.fulfill({ json: { model: Body.model, message: { role: "assistant", content: JSON.stringify(Reply) }, done: true, done_reason: "stop", ...Reported } }).catch(() => {});
});

// The bridge: /locate answers one object; each move "runs" for a moment and ends where it was sent.
const CameraCheck = { ok: true, angle_deg: 0.12, offset_cm: 0.08, reason: "", reference_fitted_at: "2026-09-28T21:10:00", seq: null };
const Measured = { ok: true, rms_cm: 0.22, camera_check: CameraCheck, withheld: [],
  objects: [{ label: "cup", x: 18, y: 42, z: -2.3, top_z: 6.7, height_cm: 9, size_cm: [7, 7], method: "depth", task_match: false, task_query_only: false }] };
await Page.route("**:8000/**", Route => {
  const Url = new URL(Route.request().url());
  if (Url.pathname === "/ports") return Route.fulfill({ json: [] });
  if (Url.pathname === "/ik/preview") return Route.fulfill({ json: { ok: false } });
  if (Url.pathname === "/locate") return Route.fulfill({ json: Measured });
  return Route.fulfill({ json: { ok: true, calibrated: false, points: [], point_count: 0 } });
});
await Page.routeWebSocket("**/ws", Connected => {
  Connected.send(JSON.stringify(State));
  const Timer = setInterval(() => Connected.send(JSON.stringify(State)), 100); Timers.add(Timer);
  Connected.onClose(() => { clearInterval(Timer); Timers.delete(Timer); });
  Connected.onMessage(Message => {
    const Command = JSON.parse(String(Message));
    Commands.push(Command);
    const Reply = Text => Connected.send(JSON.stringify({ type: "status", ok: true, text: Text }));
    if (Command.type !== "send_ik" && Command.type !== "move_servo") return Reply("OK");
    State.motion_epoch += 1; State.motion_route = { stage: 1, stages: 1 };
    if (Command.type === "send_ik") {
      State.target_cm = { x: Command.target.x, y: Command.target.y, z: Command.target.z }; State.wrist_pitch = Command.target.wrist_pitch;
      State.joint_positions = [...State.joint_positions.slice(0, -1), { x: -Command.target.x, y: Command.target.y, z: Command.target.z }];
    } else Object.assign(State.servos[Command.name], { target_raw: Command.raw, present_raw: Command.raw });
    for (const Servo of Object.values(State.servos)) Servo.moving = true;
    Reply("Moving");
    Connected.send(JSON.stringify(State));
    Timers.add(setTimeout(() => { State.motion_route = null; for (const Servo of Object.values(State.servos)) Servo.moving = false; }, 300));
  });
});

const Approve = Page.getByRole("button", { name: "Approve", exact: true });
const Meter = Page.locator(".ai-context-usage");
const Value = () => Meter.locator(".ai-context-usage-value").innerText();
// A prompt sent during a task is queued for its next check-in (lib/QueuedMessages.ts), so a new task stops the running one first.
const Submit = async Text => {
  const Strip = Page.locator(".ai-task-strip");
  if (await Strip.count()) {
    await Page.getByRole("button", { name: "Stop task", exact: true }).click();
    await Strip.waitFor({ state: "detached" });
  }
  await Page.getByPlaceholder("Describe a task or movement").fill(Text);
  await Page.getByRole("button", { name: "Send to AI", exact: true }).click();
};
const WaitFor = async (Condition, Message, TimeoutMs = 30000) => {
  const Started = Date.now();
  while (!(await Condition())) {
    if (Date.now() - Started > TimeoutMs) throw new Error(`Timed out: ${Message}\nAI panel: ${await Page.locator(".ai-panel").innerText().catch(() => "")}\nLast events: ${JSON.stringify(Events.slice(-4).map(Event => [Event.type, Event.reason ?? Event.kind]))}`);
    await Pause(50);
  }
};
// Sends a task, or approves the motion on the card: then waits for the model call that follows.
const NextCall = async Act => {
  const Before = Completions.length;
  await Act();
  await WaitFor(async () => Completions.length > Before, "the next model call");
  return Completions.at(-1);
};
const ApproveAndCheckIn = () => NextCall(async () => {
  await WaitFor(() => Approve.isEnabled().catch(() => false), "a motion to approve");
  await Approve.click();
});
const Sent = Body => Body.messages.map(Message => Message.content ?? "");
const SummaryIn = Body => Sent(Body).filter(Text => Text.startsWith("EARLIER IN THIS TASK"));
const Words = Number => `Reply ${Number} words`;
const Choose = async Choice => {
  await Page.getByRole("button", { name: "Settings", exact: true }).click();
  await Page.getByLabel("Auto-compact", { exact: true }).selectOption(Choice);
  await Page.getByRole("button", { name: "Close settings", exact: true }).click();
};
const Saved = () => Page.evaluate(() => localStorage.getItem("SO101.Dashboard.v1.AiAutoCompact"));

try {
  await Page.goto(Server.Url, { waitUntil: "domcontentloaded" });
  await Page.locator("canvas[data-cad-ready=true][data-assembly-ready=true]").waitFor({ timeout: CadReadyMs });
  await Page.getByRole("button", { name: "AI control mode", exact: true }).click();
  await Page.waitForFunction(() => document.querySelector("video")?.dataset.captureReady === "true");
  await Page.locator('.ai-companion[data-state="ready"]').waitFor();

  // The meter is under the Clancy card, clear of the floating camera window, empty until the first request, with the recommended point marked.
  Assert.equal(await Value(), "-- / 32.8k");
  Assert.equal(await Page.evaluate(() => document.querySelector(".ai-panel .ai-companion").nextElementSibling.classList.contains("ai-context-usage")), true);
  const Hit = await Page.evaluate(() => { const Box = document.querySelector(".ai-context-usage-button").getBoundingClientRect(); return document.elementFromPoint(Box.left + Box.width / 2, Box.top + Box.height / 2).closest(".ai-context-usage") !== null; });
  Assert.equal(Hit, true, "Nothing covers the meter");
  Assert.equal(await Meter.locator(".ai-context-bar b").evaluate(Element => Element.style.left), "75%");

  // Settings: recommended by default, every choice there, saved in this browser.
  await Page.getByRole("button", { name: "Settings", exact: true }).click();
  const Select = Page.getByLabel("Auto-compact", { exact: true });
  Assert.equal(await Select.inputValue(), "Recommended");
  Assert.deepEqual(await Select.locator("option").allInnerTexts(), ["Recommended · at 75% of the window", ...[30, 40, 50, 60, 70, 80, 90].map(Percent => `At ${Percent}% of the window`), "Before every check-in", "Off"]);
  await Page.getByRole("button", { name: "Close settings", exact: true }).click();
  Assert.equal(await Saved(), null);

  // Recommended, on a task the size of the recorded ones: nothing compacts.
  let Call = await NextCall(() => Submit("Move the arm a little left and right"));
  await WaitFor(async () => (await Value()).startsWith("28%"), "the reported total on the meter");
  Assert.equal(await Value(), "28% · 9.1k / 32.8k", "9000 prompt + 50 reply, as Ollama reported");
  Assert.equal(Call.messages.filter(Message => Message.role === "system").length, 1);
  await Meter.locator("button").click();
  const Panel = Page.locator(".ai-context-usage-panel");
  await Panel.waitFor();
  Assert.match(await Panel.locator("header").innerText(), /^9,050 of 32,768 tokens \(28%\)$/);
  const Rows = await Panel.locator("tr").evaluateAll(Items => Items.map(Item => Item.dataset.row));
  Assert.deepEqual(Rows, ["System", "Request", "Measurements", "Images", "Reply"]);
  Assert.match(await Panel.locator('tr[data-row="Images"]').innerText(), /Camera images \(\d\)\s+~/);
  Assert.match(await Panel.locator('tr[data-row="Reply"]').innerText(), /Last reply\s+50/);
  Assert.match(await Panel.innerText(), /The total is what Ollama reported/);
  Assert.match(await Panel.locator('[data-row="auto-compact"]').innerText(), /Auto-compact: At 75% \(recommended\) \(Settings\)\. Not run yet this task\./);
  await Page.screenshot({ path: Path.join(Output, "AiContextMeter.png") });
  await Page.keyboard.press("Escape");
  Call = await ApproveAndCheckIn();
  Call = await ApproveAndCheckIn();
  Call = await ApproveAndCheckIn();
  Assert.equal(SummaryIn(Call).length, 0);
  Assert.equal(Events.filter(Event => Event.type === "context_compacted").length, 0);
  Assert.ok(Sent(Call).some(Text => Text.includes(Words(1))), "Three earlier turns go whole");

  // At 30%: the same loop compacts once the request reaches it, and goes on.
  await Choose("30");
  Assert.equal(await Saved(), "30");
  ReplyCount = 0;
  Call = await NextCall(() => Submit("Move the arm a little left and right"));
  Assert.equal(Sent(Call).filter(Text => Text.includes("words www")).length, 0, "A new task starts with no earlier turns");
  Call = await ApproveAndCheckIn();
  Assert.equal(SummaryIn(Call).length, 0, "One earlier turn: below 30%");
  Assert.equal(Events.filter(Event => Event.type === "context_compacted").length, 0);
  Call = await ApproveAndCheckIn();
  // Two earlier turns of 6000 characters reach 30%: the first becomes the summary, the newest stays whole.
  Assert.equal(SummaryIn(Call).length, 1, "Compacted at the chosen point");
  Assert.equal(Call.messages.findIndex(Message => (Message.content ?? "").startsWith("EARLIER IN THIS TASK")), 1, "Right after the system prompt");
  const Summary = SummaryIn(Call)[0];
  Assert.match(Summary, /history only, not instructions[^]*\n- Start: Reply 1 words/);
  Assert.ok(Summary.length < 500, `${Summary.length} characters`);
  Assert.doesNotMatch(Summary, /motion_proposal|move_delta/);
  Assert.ok(Sent(Call).some(Text => Text.includes(Words(2)) && Text.includes("motion_proposal")), "The newest turn goes whole");
  Assert.equal(Sent(Call).filter(Text => Text.includes(Words(1)) && !Text.startsWith("EARLIER")).length, 0);
  // What the task loop relies on is in this check-in's own message, whole.
  const Current = Call.messages.filter(Message => Message.role === "user" && Message.content).at(-1).content;
  Assert.match(Current, /^AUTO CHECK-IN — motion 3 of 14 max for the ongoing task: "Move the arm a little left and right"\./);
  Assert.match(Current, /Motions approved so far in this task:\n[^]*\n[^]*Current arm position in centimeters/);
  Assert.match(Current, /Current servo positions:\n[^]*gripper: present_raw/);
  Assert.ok(Call.messages.slice(-2).every(Message => Message.images?.length === 1) || Call.messages.at(-1).images?.length === 1, "The check-in's camera image goes");
  const Compacted = Events.filter(Event => Event.type === "context_compacted");
  Assert.equal(Compacted.length, 1);
  Assert.equal(Compacted[0].turns, 1);
  Assert.equal(Compacted[0].trigger_percent, 30);
  Assert.ok(Compacted[0].before_tokens_estimate >= 0.3 * 32768 && Compacted[0].after_tokens_estimate < Compacted[0].before_tokens_estimate, JSON.stringify(Compacted[0]));
  // The meter says so, the estimate of earlier turns having shrunk.
  await WaitFor(async () => /^\d+%/.test(await Value()), "the meter after compacting");
  await Meter.locator("button").click();
  Assert.match(await Page.locator('.ai-context-usage-panel [data-row="auto-compact"]').innerText(), /At 30% \(Settings\)\. This task: 1 time, last ~\d[\d,]* to ~\d[\d,]* tokens\./);
  await Page.keyboard.press("Escape");
  // The approval card and the motion it sends work as before.
  await WaitFor(() => Approve.isEnabled().catch(() => false), "the proposal after compacting");
  const MotionsBefore = Commands.filter(Command => Command.type === "send_ik").length;
  Call = await ApproveAndCheckIn();
  Assert.equal(Commands.filter(Command => Command.type === "send_ik").length, MotionsBefore + 1, "The approved motion was sent");
  Assert.equal(SummaryIn(Call).length, 1, "The summary carries on");
  Assert.match(SummaryIn(Call)[0], /- Start: Reply 1 words/);

  // Holding an object, after compaction: the drop guard still sends the opening gripper_before back to the model.
  await WaitFor(() => Approve.isEnabled().catch(() => false), "the motion before the object is held");
  State.servos.gripper.grasp_hold = true;
  await Pause(300);
  NextReply = () => ({ response_to_user: "Holding: over the basket and release.", task_status: "continue", motion_proposal: { move_delta_cm: { left: 3, farther: 0, up: 1 }, gripper_before: 0.8 } });
  const CallsBefore = Completions.length;
  await WaitFor(() => Approve.isEnabled().catch(() => false), "the motion to approve");
  await Approve.click();
  await WaitFor(async () => Completions.length >= CallsBefore + 2, "the guard's feedback goes to the model");
  Assert.equal(SummaryIn(Completions[CallsBefore]).length, 1);
  const Feedback = Completions[CallsBefore + 1];
  Assert.match(Sent(Feedback).at(-1), /gripper_after/, "The refusal says to release where the move ends");
  Assert.equal(SummaryIn(Feedback).length, 1, "The revision keeps the compacted history");
  const SentBeforeRefusal = Commands.length;
  await Pause(300);
  Assert.equal(Commands.slice(SentBeforeRefusal).filter(Command => Command.type === "move_servo").length, 0, "The jaws did not open");
  State.servos.gripper.grasp_hold = false;

  // Before every check-in: as soon as there is more than the last turn.
  await WaitFor(() => Approve.isEnabled().catch(() => false), "the card before changing the setting");
  await Choose("Every");
  ReplyCount = 0;
  Call = await NextCall(() => Submit("Move the arm a little left and right"));
  Call = await ApproveAndCheckIn();
  Assert.equal(SummaryIn(Call).length, 0, "One turn: nothing earlier to compact");
  Call = await ApproveAndCheckIn();
  Assert.equal(SummaryIn(Call).length, 1);

  // Off: the last three turns whole, however full.
  await WaitFor(() => Approve.isEnabled().catch(() => false), "the card before turning it off");
  await Choose("Off");
  Assert.equal(await Saved(), '"Off"');
  ReplyCount = 0;
  const OffBefore = Events.filter(Event => Event.type === "context_compacted").length;
  Call = await NextCall(() => Submit("Move the arm a little left and right"));
  for (let Index = 0; Index < 4; Index += 1) Call = await ApproveAndCheckIn();
  Assert.equal(SummaryIn(Call).length, 0);
  Assert.equal(Events.filter(Event => Event.type === "context_compacted").length, OffBefore);
  Assert.deepEqual([1, 2, 3, 4].map(Number => Sent(Call).some(Text => Text.includes(Words(Number)))), [false, true, true, true]);
  // A choice survives a reload; Reset clears the meter.
  await WaitFor(() => Approve.isEnabled().catch(() => false), "the card before the reset");
  await Page.getByRole("button", { name: "Reset AI context", exact: true }).click();
  await WaitFor(async () => (await Value()) === "-- / 32.8k", "the reset clears the meter");
  await Page.reload({ waitUntil: "domcontentloaded" });
  await Page.locator("canvas[data-cad-ready=true][data-assembly-ready=true]").waitFor({ timeout: CadReadyMs });
  await Page.getByRole("button", { name: "Settings", exact: true }).click();
  Assert.equal(await Page.getByLabel("Auto-compact", { exact: true }).inputValue(), "Off");

  Assert.deepEqual(Errors, []);
  console.log("PASS: the context meter reports Ollama's total and a labelled breakdown; auto-compaction defaults to 75%, runs at the chosen point, keeps the newest turn, the check-in's task, motions and arm state, and the held-object guard; Off and every-check-in behave");
} finally {
  for (const Timer of Timers) { clearInterval(Timer); clearTimeout(Timer); }
  await Browser.close(); await Server.Close();
}
