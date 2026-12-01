// The Qwen + Spatial framework's pointing stage, the page's half (src/lib/SpatialGrounding.ts): verified, seeded or
// fallback against the locator's measurements, a seeded reply read again by ReadLocateResponse itself (desk objects,
// only the pointed object the task match), every failure a fallback and only the task's own abort a throw, the stage
// skipped on anything Base would not use, and App.tsx's hook: Base Clancy never calls it. Node only: fetch is a stub.
import { build as Build } from "esbuild";
import { test as Test } from "node:test";
import Assert from "node:assert/strict";
import Fs from "node:fs";
import Path from "node:path";

const App = import.meta.dirname;
const Bundle = await Build({ entryPoints: [Path.join(App, "src/lib/SpatialGrounding.ts")], bundle: true, write: false, platform: "node", format: "esm",
  loader: { ".json": "json" }, logLevel: "silent" });
const Spatial = await import(`data:text/javascript;base64,${Buffer.from(Bundle.outputFiles[0].text).toString("base64")}`);
const Measures = await import(`data:text/javascript;base64,${Buffer.from((await Build({ stdin: { contents: 'export { ReadLocateResponse } from "./src/lib/AiMeasurements";', resolveDir: App },
  bundle: true, write: false, platform: "node", format: "esm", logLevel: "silent" })).outputFiles[0].text).toString("base64")}`);

const Api = "http://127.0.0.1:59999";
const Raw = (Objects, Extra = {}) => ({ ok: true, rms_cm: 0.4, camera_check: { ok: true, reason: "" },
  objects: Objects.map(([label, x, y, Size, Match]) => ({ label, x, y, z: 0, top_z: 4, size_cm: [Size, Size], method: "depth", task_match: !!Match })), ...Extra });
const Located = Reply => Spatial.RememberLocateReply(Measures.ReadLocateResponse(Reply), Reply);
const Point = (x, y, Confidence = 0.9, Extra = {}) => ({ grid: [500, 500], confidence: Confidence, pixel: [640, 360], depth_cm: 60,
  display_cm: { x, y, z: 4 }, lift_error: null, ...Extra });
const Reply = (Target, Grasp = null) => Spatial.ReadSpatialReply({ ok: true, model: "qwen3.8:27b", seq: 41, found: Target != null,
  target: Target, grasp: Grasp, duration_ms: 2400 });
const Inputs = { Image: "data:image/jpeg;base64,AAAA", DepthSeq: 41, Mirrored: false, TaskObject: { Phrase: "the green block", Name: "green block" }, Model: null };

const Sent = [];
let Answer = async () => ({ ok: true, status: 200, json: async () => ({}) });
globalThis.fetch = async (Url, Options = {}) => { Sent.push({ Url: String(Url), Body: JSON.parse(Options.body ?? "null") }); return Answer(Options); };

Test("the decision: verified, a disagreement, low confidence, no 3D point, a failure", () => {
  const Desk = Located(Raw([["green block", 10, 30, 6, true], ["mug", -15, 40, 8]]));
  const Verified = Spatial.DecideSpatial(Desk, Reply(Point(11, 31), Point(10, 29)));
  Assert.equal(Verified.Verdict, "verified");
  Assert.equal(Verified.ObjectLabel, "green block");
  Assert.equal(Verified.DistanceCm, 0);
  Assert.equal(Verified.GraspOnObject, true);
  const Apart = Spatial.DecideSpatial(Desk, Reply(Point(-14, 40)));
  Assert.equal(Apart.Verdict, "fallback");
  Assert.match(Apart.Reason, /"green block" the locator picked .*the locator's pick stands/);
  Assert.equal(Spatial.DecideSpatial(Desk, Reply(Point(10, 30, 0.3))).Verdict, "fallback");
  Assert.match(Spatial.DecideSpatial(Desk, Reply(Point(10, 30, 0.3))).Reason, /unsure \(confidence 0\.30, below 0\.5\)/);
  Assert.match(Spatial.DecideSpatial(Desk, Reply(Point(0, 0, 0.9, { display_cm: null, lift_error: "no depth at that pixel" }))).Reason, /no 3D position at the point \(no depth at that pixel\)/);
  Assert.match(Spatial.DecideSpatial(Desk, Reply(null)).Reason, /did not find the object/);
  Assert.match(Spatial.DecideSpatial(Desk, Spatial.ReadSpatialReply({ ok: false, error_code: "model_failed", error: "Ollama request failed" })).Reason,
    /the pointing stage failed: Ollama request failed/);
});

Test("seeded: no task match from the locator, the point on one measured object, which becomes the only one", () => {
  const Reply_ = Raw([["small block", 10, 30, 4], ["mug", -15, 40, 8]], { scene: { id: "s1", revision: 3 }, scene_id: "s1" });
  const Before = Located(Reply_);
  Assert.ok(Before.objects.every(Object_ => !Object_.taskMatch));
  const Decision = Spatial.DecideSpatial(Before, Reply(Point(11.5, 31), Point(30, 30)));
  Assert.equal(Decision.Verdict, "seeded");
  Assert.equal(Decision.ObjectIndex, 0);
  Assert.equal(Decision.ObjectLabel, "small block");
  Assert.equal(Decision.GraspOnObject, false, "a grasp spot off the object is said, not used");
  const Seeded = Spatial.SeedLocated(Before, Decision.ObjectIndex);
  Assert.deepEqual(Seeded.objects.map(Object_ => [Object_.label, Object_.taskMatch]), [["small block", true], ["mug", false]]);
  Assert.equal(Seeded.scene ?? null, null, "read as desk objects");
  Assert.match(Seeded.sceneNote, /picked by the pointing stage/);
  Assert.deepEqual(Seeded.objects.map(Object_ => [Object_.x, Object_.y, Object_.sizeCm]), Before.objects.map(Object_ => [Object_.x, Object_.y, Object_.sizeCm]),
    "the measurements themselves are the bridge's, unchanged");
  Assert.equal(Reply_.objects[0].task_match, false, "the kept reply itself is not changed");
  // The point on no measured object, or nothing measured: fallback.
  Assert.match(Spatial.DecideSpatial(Before, Reply(Point(40, 70))).Reason, /lies on no measured object \(the nearest, "small block", is 48 cm away\)/);
  Assert.equal(Spatial.DecideSpatial(Located(Raw([])), Reply(Point(1, 1))).Verdict, "fallback");
  // A result whose reply is not at hand is not seeded.
  Assert.equal(Spatial.SeedLocated(Measures.ReadLocateResponse(Raw([["small block", 10, 30, 4]])), 0), null);
});

Test("the request: what it sends, a failure is a reply, a timeout too, the task's abort throws", async () => {
  Sent.length = 0;
  Answer = async () => ({ ok: true, status: 200, json: async () => ({ ok: true, model: "qwen3.8:27b", seq: 41, found: true, target: Point(1, 2), grasp: null, duration_ms: 900 }) });
  const Good = await Spatial.RequestSpatialPoint(Api, Inputs);
  Assert.equal(Good.Ok, true);
  Assert.equal(Good.Target.DisplayCm.y, 2);
  Assert.deepEqual(Sent[0], { Url: `${Api}/spatial/point`, Body: { image: Inputs.Image, depth_seq: 41, mirrored: false, phrase: "the green block", label: "green block" } });
  await Spatial.RequestSpatialPoint(Api, { ...Inputs, Model: "clancy-pointer:7b" });
  Assert.equal(Sent[1].Body.model, "clancy-pointer:7b");
  Answer = async () => ({ ok: false, status: 404, json: async () => ({}) });
  Assert.equal((await Spatial.RequestSpatialPoint(Api, Inputs)).Code, "http_404");
  Answer = async () => { throw new TypeError("fetch failed"); };
  Assert.deepEqual(await Spatial.RequestSpatialPoint(Api, Inputs), { Ok: false, Code: "unreachable", Error: "fetch failed" });
  Answer = Options => new Promise((_, Reject) => Options.signal.addEventListener("abort", () => Reject(new Error("aborted"))));
  Assert.equal((await Spatial.RequestSpatialPoint(Api, Inputs, undefined, 20)).Code, "timeout");
  const Task = new AbortController();
  const Pending = Spatial.RequestSpatialPoint(Api, Inputs, Task.signal);
  Task.abort();
  await Assert.rejects(Pending);
});

Test("the stage in the app: skipped on what Base would not use, its log line and record otherwise", async () => {
  const Desk = Located(Raw([["small block", 10, 30, 4], ["mug", -15, 40, 8]]));
  const Logs = [], Records = [];
  const Run = (Value, Overrides = {}, Signal = new AbortController().signal) => Spatial.ApplySpatialFramework(Api, Value, { ...Inputs, ...Overrides }, Signal,
    (Level, Text) => Logs.push([Level, Text]), Details => Records.push(Details));
  Sent.length = 0;
  for (const [Value, Overrides, Why] of [[Desk, { TaskObject: null }, "the task names no object"], [Desk, { DepthSeq: null }, "the capture is not the depth camera's"],
    [Located({ ok: false, error: "moved", error_code: "camera_moved" }), {}, "the objects were not measured"],
    [Located({ ...Raw([["small block", 10, 30, 4]]), camera_check: { ok: false, reason: "moved" } }), {}, "the camera is not verified"], [null, {}, "the objects were not measured"]]) {
    Assert.equal(await Run(Value, Overrides), Value, "skipped: the locator's result as it was");
    Assert.equal(Records.at(-1).verdict, "skipped");
    Assert.equal(Records.at(-1).reason, Why);
  }
  Assert.equal(Sent.length, 0, "a skipped stage asks nothing");
  Assert.match(Logs.at(-1)[1], /^Clancy \+ Spatial: no pointing on this capture/);
  Answer = async () => ({ ok: true, status: 200, json: async () => ({ ok: true, model: "qwen3.8:27b", seq: 41, found: true, target: Point(10.5, 30.5), grasp: Point(10, 30), duration_ms: 2100 }) });
  const Seeded = await Run(Desk);
  Assert.notEqual(Seeded, Desk);
  Assert.equal(Seeded.objects.find(Object_ => Object_.taskMatch).label, "small block");
  Assert.deepEqual(Logs.at(-1), ["info", 'Clancy + Spatial: picked the task object from the point, the locator picked no task object; the point lies on the measured "small block" (0 cm from its footprint), 2.1 s']);
  Assert.equal(Records.at(-1).verdict, "seeded");
  Assert.deepEqual(Records.at(-1).target.display_cm, { x: 10.5, y: 30.5, z: 4 });
  Assert.equal(Records.at(-1).framework, "spatial");
  Answer = async () => ({ ok: true, status: 200, json: async () => ({ ok: false, error_code: "model_failed", error: "Ollama request failed: refused" }) });
  Assert.equal(await Run(Desk), Desk, "a failure falls back to the locator's own result");
  Assert.equal(Logs.at(-1)[0], "warn");
  Assert.match(Logs.at(-1)[1], /^Clancy \+ Spatial fell back to Base: the pointing stage failed: Ollama request failed: refused/);
  Assert.equal(Records.at(-1).error_code, "model_failed");
  const Task = new AbortController();
  Answer = Options => new Promise((_, Reject) => Options.signal.addEventListener("abort", () => Reject(new Error("aborted"))));
  const Pending = Run(Desk, {}, Task.signal);
  Task.abort();
  await Assert.rejects(Pending, "the task's own abort ends it");
});

Test("App.tsx: Base Clancy never calls the stage; the locator's reply is kept for seeding", () => {
  const Source = Fs.readFileSync(Path.join(App, "src/App.tsx"), "utf8");
  Assert.match(Source, /const located = GetAiFramework\(\) === "spatial"\s*\? await ApplySpatialFramework\(API_URL, LocatedBase, [^;]*\s*: LocatedBase;/);
  Assert.equal(Source.split("ApplySpatialFramework(").length - 1, 1, "one call, inside the spatial branch");
  Assert.equal(Source.split("/spatial/").length - 1, 0, "no other request to the stage");
  Assert.match(Source, /const Reply = await response\.json\(\) as unknown;\s*return RememberLocateReply\(ReadLocateResponse\(Reply\), Reply\);/);
  Assert.match(Source, /recordSessionEvent\("spatial_grounding", Details\)/);
});
