import { chromium as Chromium } from "playwright";
import { CadReadyMs, LaunchOptions, StartUiServer, BackendPython } from "./UiTestLib.mjs";
import { execFileSync as Execute } from "node:child_process";
import { fileURLToPath as FilePath } from "node:url";
import Path from "node:path";
import Assert from "node:assert/strict";

// THE PUSH-IN APPROACH (src/lib/GraspPlan.ts GraspRules.PushIn, lib/ContactAdvance.ts; back end/ContactStop.py), in the
// page, against a mocked bridge, camera and model. 2026-11-13, Aaran: "start by getting to the object's Y level and then
// pushing into the object to the point where you actually move the object a little ... instead of going above and then
// down."
// 1. A bridge that reports the contact advance: "Grab the can" is planned level with a push-in. The steps run above the
//    approach point (the gripper opening on the way), straight down to it, then the way in as ONE send_ik with
//    "until_contact": true. The mocked bridge stops that move on contact 2 cm in and says so (contact_advance); the next
//    card is the close and lift, proposed with no word of a miss and no retreat to Home, and the close goes out there.
// 2. A bridge without it (an older one): the same task is planned and run as before 2026-11-13, the hover point above
//    the grasp point and the descent to it, and no command carries until_contact.
// No request reaches the real bridge, camera or model. It serves this checkout on 5191-5199 itself (UiTestLib.mjs).
const Root = Path.dirname(FilePath(import.meta.url)), Backend = Path.resolve(Root, "../back end");
const Python = BackendPython();
const State = JSON.parse(Execute(Python, ["-c", "import json, bridge_server; print(json.dumps(bridge_server.BridgeController().state_snapshot()))"], { cwd: Backend, encoding: "utf8" }));
Assert.equal(State.contact_stop_version, "contact-advance-v1", "the bridge's state reports the contact advance");
Assert.equal(State.contact_advance, null);
Object.assign(State, { arm_connected: true, torque: true, port: "FAKE", motion_epoch: 5, motion_route: null, motion_fault: null });
for (const Servo of Object.values(State.servos)) Servo.moving = false;
const HomeJoints = structuredClone(State.joint_positions), ContactVersion = State.contact_stop_version;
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

// The model (Ollama's native /api/chat): it copies the NEXT STEP of the prompt it answers.
const LastUserText = Body => Body.messages.filter(Message => Message.role === "user" && Message.content).at(-1).content;
const TextOf = Content => typeof Content === "string" ? Content : Content.filter(Part => Part.type === "text").map(Part => Part.text).join("\n");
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
await Page.route("**/ollama/**", async Route => {
  const Url = new URL(Route.request().url());
  if (Url.pathname.endsWith("/tags")) return Route.fulfill({ json: { models: [{ name: "PushInTest", size: 1000 }] } });
  if (Url.pathname.endsWith("/show")) return Route.fulfill({ json: { capabilities: ["vision"] } });
  if (Url.pathname.endsWith("/ps")) return Route.fulfill({ json: { models: [{ name: "PushInTest", context_length: 32768 }] } });
  if (!Url.pathname.endsWith("/api/chat")) return Route.fulfill({ json: { data: [{ id: "PushInTest" }] } });
  const Body = Route.request().postDataJSON();
  // The check-in prefix warm-up (App.tsx warmAiPromptPrefix): one token, its reply thrown away; not a model ask.
  if (Body.options?.num_predict === 1 && Body.messages.at(-1)?.role === "assistant") return Route.fulfill({ json: { model: Body.model, message: { role: "assistant", content: "" }, done: true, done_reason: "length" } });
  if (Body.messages.length === 0) return Route.fulfill({ json: { model: Body.model, message: { role: "assistant", content: "" }, done: true, done_reason: "load" } });
  const Text = TextOf(LastUserText(Body));
  Completions.push({ At: Date.now(), Body, Text });
  const Step = NextStep(Text);
  const Content = Step ? { response_to_user: "The next step of the grasp.", task_status: "continue", motion_proposal: Step }
    : { response_to_user: "Nothing to do.", task_status: "ask", motion_proposal: null };
  return Route.fulfill({ json: { model: Body.model, message: { role: "assistant", content: JSON.stringify(Content) }, done: true, done_reason: "stop",
    prompt_eval_count: 10, eval_count: 5 } }).catch(() => {});
});

// The bridge's /locate: a drink can standing on the desk, 30 cm out.
const CameraCheck = { ok: true, angle_deg: 0.12, offset_cm: 0.08, reason: "", reference_fitted_at: "2026-09-28T21:10:00", seq: null };
const Can = { label: "can", x: 2, y: 30, z: -2.3, top_z: 9.9, height_cm: 12.2, size_cm: [5.0, 4.5], method: "depth",
  support_measured: true, support_z_measured: -2.3, valid_fraction: 0.9, support_branch: "desk" };
const Measured = { ok: true, rms_cm: 0.22, camera_check: CameraCheck, withheld: [], objects: [Can] };
let Locate = Measured;
await Page.route("**:8000/**", async Route => {
  const Url = new URL(Route.request().url());
  if (Url.pathname === "/ports") return Route.fulfill({ json: [] });
  if (Url.pathname === "/ik/preview") return Route.fulfill({ json: { ok: false } });
  if (Url.pathname === "/locate") {
    return Route.fulfill({ json: { ...Locate, objects: Locate.objects.map(Object_ => ({ task_match: false, task_query_only: false, ...Object_ })) } }).catch(() => {});
  }
  return Route.fulfill({ json: { ok: true, calibrated: false, points: [], point_count: 0 } });
});

// The websocket bridge: commands run one at a time with one status reply each. A tip move takes the reported tip to its
// target. A contact advance (send_ik "until_contact") stops ContactAtCm into its way and reports how it ended; any other
// motion clears that record, as the bridge does. A gripper close stops on the object (grasp hold, 25% open).
const GripperMin = State.servos.gripper.range_min, GripperMax = State.servos.gripper.range_max, ClosedRaw = 699;
const HeldRaw = Math.round(GripperMin + 0.25 * (GripperMax - GripperMin));
const ContactAtCm = 2.0;
let Quiet = false, CommandQueue = Promise.resolve();
const RunCommand = async (Connected, Command) => {
  Commands.push({ ...Command, At: Date.now() });
  const Reply = (Ok, Text) => Connected.send(JSON.stringify({ type: "status", ok: Ok, text: Text }));
  if (!["send_ik", "move_servo", "go_home"].includes(Command.type)) return Reply(true, "OK");
  if (State.motion_route) return Reply(false, "Wait for this motion to finish, or press Stop before another move");
  if (Command.type === "go_home") return Reply(true, "Moving home");
  Quiet = true;
  await Pause(150);
  Quiet = false;
  State.motion_epoch += 1; State.motion_route = { stage: 1, stages: 1 };
  State.contact_advance = null;
  // Held in the jaws from the close on, the camera no longer measures it on the desk.
  if (Closes(Command)) Locate = { ...Measured, objects: [] };
  const Gripper = State.servos.gripper;
  const SetGripper = Raw => Object.assign(Gripper, Raw < Gripper.present_raw - 50
    ? { target_raw: Math.max(Raw, HeldRaw), present_raw: Math.max(Raw, HeldRaw), grasp_hold: Raw < HeldRaw }
    : { target_raw: Raw, present_raw: Raw, grasp_hold: false });
  let Ended = null;
  if (Command.type === "send_ik") {
    const Target = { x: Command.target.x, y: Command.target.y, z: Command.target.z };
    const Tip = State.joint_positions.at(-1), From = { x: -Tip.x, y: Tip.y, z: Tip.z };
    let To = Target;
    if (Command.until_contact === true) {
      // Met something ContactAtCm into the way in: stopped there, short of the target.
      const Travel = Math.hypot(Target.x - From.x, Target.y - From.y, Target.z - From.z), Part = Math.min(1, ContactAtCm / Travel);
      To = { x: From.x + Part * (Target.x - From.x), y: From.y + Part * (Target.y - From.y), z: From.z + Part * (Target.z - From.z) };
      Ended = { contact: true, cause: "stall", joint: "elbow_flex", stalled_s: 1.0, target_cm: Target, wrist_pitch: Command.target.wrist_pitch, tip_cm: To,
        short_cm: Number((Travel - ContactAtCm).toFixed(2)), at_s: Date.now() / 1000, speed_percent: 10, load_peak: { elbow_flex: 35 } };
    }
    State.target_cm = Target; State.wrist_pitch = Command.target.wrist_pitch;
    State.joint_positions = [...State.joint_positions.slice(0, -1), { x: -To.x, y: To.y, z: To.z }];
    if (Command.gripper_raw != null) SetGripper(Command.gripper_raw);
  } else if (Command.name === "gripper") SetGripper(Command.raw);
  else Object.assign(State.servos[Command.name], { target_raw: Command.raw, present_raw: Command.raw });
  for (const Servo of Object.values(State.servos)) Servo.moving = true;
  Reply(true, "Moving");
  Connected.send(JSON.stringify(State));
  Timers.add(setTimeout(() => {
    State.motion_route = null;
    State.contact_advance = Ended;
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
const Panel = () => Page.locator(".ai-panel").innerText().catch(() => "");
const Submit = async Text => {
  await Page.getByPlaceholder("Describe a task or movement").fill(Text);
  await Page.getByRole("button", { name: "Send to AI", exact: true }).click();
};
const WaitFor = async (Condition, Message, TimeoutMs = 60000) => {
  const Started = Date.now();
  while (!(await Condition())) {
    if (Date.now() - Started > TimeoutMs) {
      throw new Error(`Timed out: ${Message}\nAI panel: ${await Panel()}\nLast events: ${JSON.stringify(Events.slice(-10).map(Event => [Event.type, Event.reason ?? Event.reply ?? Event.issues ?? Event.kind]))}`
        + `\nPlans: ${JSON.stringify(Events.filter(Event => Event.type === "grasp_plan").slice(-3).map(Event => [Event.kept, Event.note, Event.pitch, Event.push_in, Event.push_in_missed]))}`
        + `\nCommands: ${JSON.stringify(Commands.slice(-6).map(Command => [Command.type, Command.name ?? Command.target, Command.until_contact ?? null]))}`);
    }
    await Pause(50);
  }
};
const Since = (Type, At) => Events.filter(Event => Event.type === Type && Event.At >= At);
const MovesSince = At => Commands.filter(Command => Command.At >= At && ["move_servo", "send_ik", "go_home"].includes(Command.type));
const Closes = Command => Command.type === "move_servo" && Command.name === "gripper" && Command.raw < HeldRaw;

// A new grab from the arm's home pose, the jaws nearly closed.
const StartGrab = async Task => {
  await WaitFor(async () => await Strip.count() === 0 && await Approve.count() === 0, "no task is left before the next one");
  State.joint_positions = structuredClone(HomeJoints);
  State.target_cm = { x: 0, y: 45, z: 0 };
  State.contact_advance = null;
  Object.assign(State.servos.gripper, { present_raw: ClosedRaw, target_raw: ClosedRaw, grasp_hold: false });
  Locate = Measured;
  await Pause(600);
  const At = Date.now();
  await Submit(Task);
  return At;
};
// Approves each step of the grasp up to the close: what reached the bridge for each (its moves, and what the card said).
const RunToTheClose = async () => {
  const Steps = [];
  for (let Step = 1; Step <= 7; Step++) {
    await WaitFor(async () => await Approve.count() > 0, `step ${Step} of the grasp is offered`);
    const Card = await Panel(), Asked = Completions.length;
    await Pause(400);
    const At = Date.now();
    await Approve.click();
    await WaitFor(async () => MovesSince(At).length >= 1 && (await Approve.count() > 0 || await Strip.count() === 0), `step ${Step} ran, and the next is offered or the task ended`);
    const Moves = MovesSince(At);
    Steps.push({ Card, Moves, At, ModelAskedBefore: Asked });
    if (Moves.some(Closes)) break;
  }
  if (await Strip.count()) await Page.getByRole("button", { name: "Stop task", exact: true }).click();
  await WaitFor(async () => await Strip.count() === 0, "the task ended");
  return Steps;
};
const Near = (A, B, Cm = 0.15) => Math.abs(A - B) <= Cm;
// The bridge's targets are in its own frame (the arm's base at the origin), the plan's points in the AI's: Y and Z differ by
// the same offset for every point. It is taken from the first move of scenario 1 and must hold for every other move of both
// scenarios (so that first move went above the approach point: the hover point is 3.5 cm from it).
let Frame = null;
const AtPoint = (Target, Point, Cm = 0.15) => Near(Target.y - Frame.y, Point.y, Cm) && Near(Target.z - Frame.z, Point.z, Cm);

try {
  await Page.goto(Server.Url, { waitUntil: "domcontentloaded" });
  await Page.locator("canvas[data-cad-ready=true][data-assembly-ready=true]").waitFor({ timeout: CadReadyMs });
  await Page.getByRole("button", { name: "AI control mode", exact: true }).click();
  await Page.waitForFunction(() => document.querySelector("video")?.dataset.captureReady === "true");
  await Page.locator('.ai-companion[data-state="ready"]').waitFor();

  // 1. The bridge has the contact advance: a push-in.
  {
    const At = await StartGrab("Grab the can");
    await WaitFor(async () => await Approve.count() > 0, "the first step is offered");
    const Plan = Since("grasp_plan", At)[0];
    Assert.ok(Plan.push_in, `the can is planned with a push-in: ${Plan.push_in_missed}`);
    Assert.equal(Plan.push_in_asked, true);
    Assert.equal(Plan.wrist_preset, "horizontal");
    Assert.ok(Math.abs(Plan.pitch) <= 15, `a level wrist: ${Plan.pitch}`);
    const { approach: Start, above: Above, stop: Stop } = Plan.push_in;
    Assert.deepEqual([Plan.push_in.short_cm, Plan.push_in.push_cm], [3.5, 1.5]);
    Assert.ok(Near(Start.z, Plan.grasp.z) && Near(Stop.z, Plan.grasp.z) && Near(Above.z, Plan.hover.z), "the approach point and the stop at the grasp height, the point above it at the hover height");
    Assert.ok(Near(Math.hypot(Stop.x - Start.x, Stop.y - Start.y), 5.0, 0.2), "the way in is 5 cm");
    // The model was told the push-in, in the system prompt and in the plan.
    const First = Completions.find(Completion => Completion.At >= At);
    Assert.match(First.Body.messages[0].content, /PUSH-IN APPROACH: when the TASK OBJECT line gives a PUSH-IN APPROACH/);
    Assert.match(First.Text, /PUSH-IN APPROACH: the jaws do not come down at the GRASP POINT\./);
    Assert.match(First.Text, /NEXT STEP of the grasp \([^)]*\): open the gripper to \d+% and go to the point above the APPROACH POINT/);

    const Steps = await RunToTheClose();
    const Sent = Steps.map(Step => Step.Moves.map(Move => Move.type === "send_ik" ? `tip${Move.until_contact ? " until_contact" : ""}${Move.gripper_raw != null ? " opening" : ""}` : `${Move.name}`).join(" + "));
    Assert.deepEqual(Sent, ["tip opening", "tip", "tip until_contact", "gripper + tip"], JSON.stringify(Sent));
    const [ToAbove, Down, In, Close] = Steps;
    // Above the approach point (not above the grasp point), then straight down to it.
    Frame = { y: ToAbove.Moves[0].target.y - Above.y, z: ToAbove.Moves[0].target.z - Above.z };
    Assert.ok(!AtPoint(ToAbove.Moves[0].target, Plan.hover, 1.0), "not the hover point above the grasp point");
    Assert.ok(AtPoint(Down.Moves[0].target, Start), JSON.stringify([Down.Moves[0].target, Start, Frame]));
    // The way in: one send_ik to the push stop, as a contact advance, on its own; the card says how the bridge runs it.
    Assert.equal(In.Moves.length, 1);
    Assert.equal(In.Moves[0].until_contact, true);
    Assert.equal("gripper_raw" in In.Moves[0], false);
    Assert.ok(AtPoint(In.Moves[0].target, Stop), JSON.stringify([In.Moves[0].target, Stop, Frame]));
    Assert.match(In.Card, /contact advance: the bridge runs it slowly and stops, holding, where the arm meets resistance/);
    // The bridge stopped it on contact 3 cm short. Not a miss, not a failed attempt: no retreat, no Home, and the close follows.
    const After = Since("contact_advance", In.At);
    Assert.equal(After.length, 1);
    Assert.deepEqual([After[0].ended.contact, After[0].ended.cause], [true, "stall"]);
    Assert.equal(Since("grasp_retry", At).length, 0, JSON.stringify(Since("grasp_retry", At)));
    Assert.equal(MovesSince(At).some(Move => Move.type === "go_home"), false);
    Assert.match(Close.Card, /the push-in stopped on contact \d\.\d cm before the GRASP POINT/);
    Assert.equal(Closes(Close.Moves[0]), true);
    Assert.deepEqual([Close.Moves[1].type, Close.Moves[1].until_contact ?? null], ["send_ik", null]);
    // The close went out where the arm stopped (2 cm into the way in), not at the push stop: the lift starts from there.
    const StoppedY = Start.y + (Stop.y - Start.y) * ContactAtCm / Math.hypot(Stop.x - Start.x, Stop.y - Start.y);
    Assert.ok(Near(Close.Moves[1].target.y - Frame.y, StoppedY, 0.4), `the lift rises from where the advance stopped: ${Close.Moves[1].target.y - Frame.y} against ${StoppedY}`);
    Assert.ok(Close.Moves[1].target.z - Frame.z > Plan.grasp.z + 4);
    // The app proposed the close itself: the contact stop is a motion that went as planned (no model call for it).
    const Planned = Since("planned_step", In.At).filter(Event => Event.app_run && Event.offered);
    Assert.ok(Planned.some(Event => /"gripper_before":0\.0/.test(Event.step ?? "")), `the app ran the close: ${JSON.stringify(Since("planned_step", In.At).map(Event => [Event.app_run, Event.reason]))}`);
    // Every plan of the task kept the push-in (the plan lock held through the push).
    Assert.ok(Since("grasp_plan", At).every(Event => Event.push_in), "the plan kept its push-in");
  }

  // 2. A bridge without the contact advance: the hover and the descent, as before.
  {
    delete State.contact_stop_version;
    await Pause(400);
    const At = await StartGrab("Grab the can");
    await WaitFor(async () => await Approve.count() > 0, "the first step is offered");
    const Plan = Since("grasp_plan", At)[0];
    Assert.equal(Plan.push_in, null);
    Assert.equal(Plan.push_in_asked, false);
    Assert.equal(Plan.push_in_missed, null);
    const First = Completions.find(Completion => Completion.At >= At);
    Assert.doesNotMatch(First.Text, /PUSH-IN APPROACH: the jaws do not come down/);
    Assert.match(First.Text, /go to the HOVER POINT, straight above the grasp point/);
    const Steps = await RunToTheClose();
    const Moves = Steps.flatMap(Step => Step.Moves);
    Assert.equal(Moves.some(Move => "until_contact" in Move), false, "no command carries until_contact");
    Assert.equal(Steps.length, 3, "open and hover, descend, close and lift");
    Assert.ok(AtPoint(Steps[0].Moves[0].target, Plan.hover), JSON.stringify([Steps[0].Moves[0].target, Plan.hover, Frame]));
    Assert.ok(AtPoint(Steps[1].Moves[0].target, Plan.grasp, 0.6), JSON.stringify([Steps[1].Moves[0].target, Plan.grasp, Frame]));
    State.contact_stop_version = ContactVersion;
  }

  Assert.deepEqual(Errors, []);
  console.log("PASS: with a bridge that reports the contact advance, a can is planned level with a push-in and run above the approach point, straight down, in until contact (one send_ik with until_contact), then closed where the bridge stopped it, the app proposing the close itself; with an older bridge the same task runs the hover and descent as before");
} finally {
  for (const Timer of Timers) { clearInterval(Timer); clearTimeout(Timer); }
  await Browser.close(); await Server.Close();
}
