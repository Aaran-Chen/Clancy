// lib/RoutePrePlan.ts: the page plans a route ahead once its target settles, never for a stale target.
import { build as Build } from "esbuild";
import { test as Test } from "node:test";
import Assert from "node:assert/strict";
const Load = async File => {
  const Bundle = await Build({ entryPoints: [File], bundle: true, write: false, platform: "node", format: "esm" });
  return import(`data:text/javascript;base64,${Buffer.from(Bundle.outputFiles[0].text).toString("base64")}`);
};
const Plan = await Load("src/lib/RoutePrePlan.ts");

// A scheduler on a hand-driven clock: Tick(ms) runs the timers due by then.
function Harness(Reply = () => Promise.resolve({ ok: true, ready: true }), Options = {}) {
  let Now = 0; const Timers = new Map(); let Next = 1;
  const Sent = [], Statuses = [];
  const Scheduler = new Plan.PrePlanScheduler({
    Request: Message => { Sent.push(Message); return Reply(Message); },
    OnStatus: (Status, Key) => Statuses.push([Status, Key]),
    SetTimer: (Run, Ms) => { const Id = Next++; Timers.set(Id, [Now + Ms, Run]); return Id; },
    ClearTimer: Id => Timers.delete(Id),
    ...Options,
  });
  const Tick = async Ms => {
    Now += Ms;
    for (const [Id, [At, Run]] of [...Timers]) if (At <= Now) { Timers.delete(Id); Run(); }
    await new Promise(Resolve => setImmediate(Resolve));
  };
  return { Scheduler, Sent, Statuses, Tick, Status: () => Scheduler.StatusNow(), Pending: () => Timers.size };
}
const Request = (Key, X = 1) => ({ Key, Message: { type: "send_ik", target: { x: X, y: 2, z: 3, wrist_pitch: 0 } } });

Test("plans once the target has stayed put for the settle time", async () => {
  const H = Harness();
  H.Scheduler.Update(Request("a"));
  await H.Tick(Plan.PrePlanSettleMs - 1);
  Assert.equal(H.Sent.length, 0);
  Assert.equal(H.Status(), "waiting");
  await H.Tick(1);
  Assert.equal(H.Sent.length, 1);
  Assert.equal(H.Status(), "ready");
  // The same key again (every render) asks nothing more.
  H.Scheduler.Update(Request("a"));
  await H.Tick(1000);
  Assert.equal(H.Sent.length, 1);
  Assert.equal(H.Status(), "ready");
});

Test("a target still moving is never planned; only the one it settles on", async () => {
  const H = Harness();
  for (let Step = 0; Step < 10; Step++) { H.Scheduler.Update(Request(`drag${Step}`, Step)); await H.Tick(50); }
  Assert.equal(H.Sent.length, 0);
  await H.Tick(Plan.PrePlanSettleMs);
  Assert.equal(H.Sent.length, 1);
  Assert.equal(H.Sent[0].target.x, 9);
});

Test("a reply for a target that moved on meanwhile is dropped", async () => {
  let Answer;
  const H = Harness(() => new Promise(Resolve => { Answer = Resolve; }));
  H.Scheduler.Update(Request("old"));
  await H.Tick(Plan.PrePlanSettleMs);
  Assert.equal(H.Status(), "planning");
  H.Scheduler.Update(Request("new", 5));
  Answer({ ok: true, ready: true });
  await H.Tick(0);
  Assert.equal(H.Status(), "waiting", "the old target's route is not shown ready for the new one");
  await H.Tick(Plan.PrePlanSettleMs);
  Assert.equal(H.Sent.length, 2);
  Assert.equal(H.Sent[1].target.x, 5);
});

Test("nothing is planned while not eligible, and a failure or skip is not shown ready", async () => {
  const H = Harness(() => Promise.resolve({ ok: false, skipped: "the arm is moving" }));
  H.Scheduler.Update(Request("a"));
  H.Scheduler.Update(null);
  await H.Tick(1000);
  Assert.equal(H.Sent.length, 0);
  Assert.equal(H.Status(), "idle");
  H.Scheduler.Update(Request("a"));
  await H.Tick(Plan.PrePlanSettleMs);
  Assert.equal(H.Status(), "failed");
  const Broken = Harness(() => Promise.reject(new Error("offline")));
  Broken.Scheduler.Update(Request("a"));
  await Broken.Tick(Plan.PrePlanSettleMs);
  Assert.equal(Broken.Status(), "failed");
});

Test("the key moves on with the target, elbow, motion epoch and throttle", () => {
  const Pose = { x: 1, y: 2, z: 3, wristPitch: 4 };
  const Base = Plan.PrePlanKey(Pose, "up", 7, 18);
  Assert.equal(Plan.PrePlanKey({ ...Pose }, "up", 7, 18), Base);
  for (const Other of [Plan.PrePlanKey({ ...Pose, x: 1.01 }, "up", 7, 18), Plan.PrePlanKey({ ...Pose, wristPitch: 5 }, "up", 7, 18),
    Plan.PrePlanKey(Pose, "down", 7, 18), Plan.PrePlanKey(Pose, "up", 8, 18), Plan.PrePlanKey(Pose, "up", 7, 30)]) {
    Assert.notEqual(Other, Base);
  }
});

// ---- Home's route, planned ahead while the arm holds still (the bridge's POST /home/preplan) ----

const Home = (Arm = "right") => ({ Key: Plan.HomePrePlanKey(Arm, 30), Message: Arm === "right" ? {} : { arm: Arm } });
const Refreshing = Reply => Harness(Reply, { RefreshMs: Plan.HomePrePlanRefreshMs });

Test("Home's route is asked for once the arm has settled, then again every refresh while nothing changes", async () => {
  const H = Refreshing();
  H.Scheduler.Update(Home());
  await H.Tick(Plan.PrePlanSettleMs - 1);
  Assert.equal(H.Sent.length, 0);
  await H.Tick(1);
  Assert.equal(H.Sent.length, 1);
  Assert.equal(H.Status(), "ready");
  // The same request on every render asks nothing more; the refresh does, one question at a time.
  for (let Round = 2; Round <= 4; Round++) {
    H.Scheduler.Update(Home());
    await H.Tick(Plan.HomePrePlanRefreshMs - 1);
    Assert.equal(H.Sent.length, Round - 1);
    await H.Tick(1);
    Assert.equal(H.Sent.length, Round);
    Assert.equal(H.Pending(), 1, "one timer: the next refresh");
  }
  // Asked again, what the last answer said stands: never back to "planning" in between.
  Assert.deepEqual(H.Statuses.map(([Status]) => Status), ["waiting", "planning", "ready", "ready", "ready", "ready"]);
  // Without RefreshMs (the manual target's route) it is asked once.
  const Once = Harness();
  Once.Scheduler.Update(Home());
  await Once.Tick(Plan.PrePlanSettleMs);
  await Once.Tick(10 * Plan.HomePrePlanRefreshMs);
  Assert.equal(Once.Sent.length, 1);
  Assert.equal(Once.Pending(), 0);
});

Test("a skipped or failed Home pre-plan is asked again at the next refresh", async () => {
  const Replies = [{ ok: false, skipped: "the arm is moving or a motion is starting" }, null, { ok: true, ready: true }];
  const H = Refreshing(() => { const Reply = Replies.shift(); return Reply ? Promise.resolve(Reply) : Promise.reject(new Error("offline")); });
  H.Scheduler.Update(Home());
  await H.Tick(Plan.PrePlanSettleMs);
  Assert.equal(H.Status(), "failed");
  await H.Tick(Plan.HomePrePlanRefreshMs);
  Assert.equal(H.Sent.length, 2);
  Assert.equal(H.Status(), "failed");
  await H.Tick(Plan.HomePrePlanRefreshMs);
  Assert.equal(H.Sent.length, 3);
  Assert.equal(H.Status(), "ready");
});

Test("nothing is asked while the arm moves, and a late answer starts no second round", async () => {
  let Answer;
  const H = Refreshing(() => new Promise(Resolve => { Answer = Resolve; }));
  H.Scheduler.Update(Home());
  await H.Tick(Plan.PrePlanSettleMs);
  Assert.equal(H.Sent.length, 1);
  // The arm starts to move while the bridge still plans: no longer eligible.
  H.Scheduler.Update(null);
  const Late = Answer;
  await H.Tick(10 * Plan.HomePrePlanRefreshMs);
  Assert.equal(H.Sent.length, 1);
  Assert.equal(H.Status(), "idle");
  // At rest again (the same key): it waits out the settle time and asks once; the first question's answer, arriving
  // only now, is dropped and arms no refresh of its own.
  H.Scheduler.Update(Home());
  Late({ ok: true, ready: true });
  await H.Tick(0);
  Assert.equal(H.Status(), "waiting");
  Assert.equal(H.Pending(), 1, "only the settle timer");
  await H.Tick(Plan.PrePlanSettleMs);
  Assert.equal(H.Sent.length, 2);
  Answer({ ok: true, ready: true });
  await H.Tick(0);
  Assert.equal(H.Status(), "ready");
  Assert.equal(H.Pending(), 1);
  await H.Tick(Plan.HomePrePlanRefreshMs);
  Assert.equal(H.Sent.length, 3, "one question per refresh, not two");
  // Forgotten (unmount): the refresh stops.
  H.Scheduler.Cancel();
  Assert.equal(H.Pending(), 0);
});

Test("each arm's Home is asked for by name, under its own key", () => {
  Assert.deepEqual(Home("right").Message, {});
  Assert.deepEqual(Home("left").Message, { arm: "left" });
  Assert.notEqual(Plan.HomePrePlanKey("left", 30), Plan.HomePrePlanKey("right", 30));
  Assert.notEqual(Plan.HomePrePlanKey("right", 30), Plan.HomePrePlanKey("right", 50), "a new throttle asks at once");
  Assert.equal(Plan.HomePrePlanVersion, "home-preplan-v1");
});

Test("Home is planned ahead only for an arm a Home press would move now", () => {
  const Still = { Bridge: true, Live: true, Connected: true, Torque: true, Moving: false, Healthy: true, HomeSaved: true, Blocked: false };
  Assert.equal(Plan.HomePrePlanEligible(Still), true);
  for (const Change of [{ Bridge: false }, { Live: false }, { Connected: false }, { Torque: false }, { Moving: true }, { Healthy: false },
    { HomeSaved: false }, { Blocked: true }]) {
    Assert.equal(Plan.HomePrePlanEligible({ ...Still, ...Change }), false, JSON.stringify(Change));
  }
});
