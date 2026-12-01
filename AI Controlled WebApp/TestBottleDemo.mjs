// The bottle demo's page side (src/lib/BottleDemo.ts) and the left mount's touch calibration state (src/lib/SecondArm.ts),
// against the state the bridge really sends (bridge_server's StateMessage, both arms disconnected, on no hardware).
import { build as Build } from "esbuild";
import { test as Test } from "node:test";
import Assert from "node:assert/strict";
import { execFileSync as Execute } from "node:child_process";
import Path from "node:path";
import { fileURLToPath as FilePath } from "node:url";
import { BackendPython } from "./UiTestLib.mjs";

const Load = async Entry => {
  const Bundle = await Build({ entryPoints: [Entry], bundle: true, write: false, platform: "node", format: "esm" });
  return import(`data:text/javascript;base64,${Buffer.from(Bundle.outputFiles[0].text).toString("base64")}`);
};
const Demo = await Load("src/lib/BottleDemo.ts");
const Arms = await Load("src/lib/SecondArm.ts");
const Backend = Path.resolve(Path.dirname(FilePath(import.meta.url)), "../back end");
const Bridge = JSON.parse(Execute(BackendPython(), ["-c",
  "import json, bridge_server as B, BottleDemoRun as R; print(json.dumps({'state': B.StateMessage(), 'version': R.Version}, default=str))"],
  { cwd: Backend, encoding: "utf8", env: { ...process.env, SO101_DEPTH_CAMERA: "0", SO101_RECORDER: "0" } }));

Test("the page reads the bridge's own bottle demo state, and its version is the bridge's", () => {
  Assert.equal(Demo.BottleDemoVersion, Bridge.version);
  const State = Demo.ReadBottleDemo(Bridge.state);
  Assert.ok(State, "a two-arm bridge sends bottle_demo");
  Assert.equal(State.State, "idle");
  Assert.equal(State.Busy, false);
  Assert.ok(State.Needs.some(Need => /connect the right arm/.test(Need)), State.Needs.join("; "));
  Assert.ok(State.Needs.some(Need => /touch-calibrate the left arm's mount/.test(Need)), State.Needs.join("; "));
  Assert.match(Demo.BottleDemoLine(State), /^Not ready: /);
  Assert.equal(Demo.ReadBottleDemo({ ...Bridge.state, bottle_demo: { ...Bridge.state.bottle_demo, version: "bottle-demo-v0" } }), null);
  Assert.equal(Demo.ReadBottleDemo({}), null);
});

Test("the left arm's touch calibration state comes through", () => {
  const Left = Arms.ReadArms(Bridge.state).left;
  Assert.ok(Left.MountTouch, "the bridge reports mount_touch");
  Assert.equal(typeof Left.MountTouch.Count, "number");
  Assert.match(Left.MountTouch.Problem ?? "", /touch-calibrated|stale|not usable/);
});

Test("only a plain ask to open a bottle starts the demo", () => {
  for (const Prompt of ["open the water bottle", "Open the bottle.", "please unscrew the water bottle", "uncap a bottle!", "open this bottle please"])
    Assert.equal(Demo.AsksForBottleDemo(Prompt), true, Prompt);
  for (const Prompt of ["pick up the water bottle", "open the gripper next to the bottle", "move the bottle and open it", "open the drawer"])
    Assert.equal(Demo.AsksForBottleDemo(Prompt), false, Prompt);
});

Test("while it runs the line says the step, and a failure says why", () => {
  const Running = { State: "running", Step: "twist 2: turning the cap", StepIndex: 14, Steps: 42, Text: "Twist 2: turning the cap", Busy: true, Needs: [], Twists: [], Plan: null };
  Assert.equal(Demo.BottleDemoLine(Running), "Twist 2: turning the cap (step 14 of up to 42)");
  Assert.equal(Demo.BottleDemoLine({ ...Running, Busy: false, State: "failed", Text: "Bottle demo stopped: the jaws closed on nothing" }),
    "Bottle demo stopped: the jaws closed on nothing");
});
