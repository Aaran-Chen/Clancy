// The wave's page side (src/lib/WaveDemo.ts), against the state the bridge really sends (bridge_server's StateMessage,
// both arms disconnected, on no hardware).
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
const Wave = await Load("src/lib/WaveDemo.ts");
const Backend = Path.resolve(Path.dirname(FilePath(import.meta.url)), "../back end");
const Bridge = JSON.parse(Execute(BackendPython(), ["-c",
  "import json, bridge_server as B, WaveDemo as W; print(json.dumps({'state': B.StateMessage(), 'version': W.Version}, default=str))"],
  { cwd: Backend, encoding: "utf8", env: { ...process.env, SO101_DEPTH_CAMERA: "0", SO101_RECORDER: "0" } }));

Test("the page reads the bridge's own wave state, and its version is the bridge's", () => {
  Assert.equal(Wave.WaveDemoVersion, Bridge.version);
  const State = Wave.ReadWaveDemo(Bridge.state);
  Assert.ok(State, "the bridge sends wave_demo");
  Assert.equal(State.State, "idle");
  Assert.equal(State.Busy, false);
  Assert.deepEqual(State.Arms, []);
  Assert.ok(State.Needs.some(Need => /connect the right arm/.test(Need)), State.Needs.join("; "));
  Assert.match(Wave.WaveDemoLine(State), /^Not ready: /);
  Assert.equal(Wave.ReadWaveDemo({ ...Bridge.state, wave_demo: { ...Bridge.state.wave_demo, version: "wave-demo-v0" } }), null);
  Assert.equal(Wave.ReadWaveDemo({}), null);
});

Test("only a plain ask to wave or say hi starts it", () => {
  for (const Prompt of ["wave", "Wave hello!", "say hi", "please say hello to Aaran", "wave at me please", "Say hi."])
    Assert.equal(Wave.AsksForWave(Prompt), true, Prompt);
  for (const Prompt of ["wave the bottle around", "pick up the cup and say hi", "say high", "hi", "microwave"])
    Assert.equal(Wave.AsksForWave(Prompt), false, Prompt);
});

Test("the line says which arms wave, the step while it runs, and why it stopped", () => {
  const Idle = { State: "idle", Step: "", StepIndex: 0, Steps: 0, Text: "", Busy: false, Needs: [], Arms: ["right arm", "left arm"], SittingOut: [] };
  Assert.match(Wave.WaveDemoLine(Idle), /both arms wave/);
  Assert.equal(Wave.WaveDemoLine({ ...Idle, Arms: ["right arm"], SittingOut: ["the left arm is not ready (connect the left arm)"] }),
    "Ready: the right arm waves alone (the left arm is not ready (connect the left arm))");
  const Running = { ...Idle, State: "running", Step: "waving", StepIndex: 2, Steps: 5, Text: "Waving", Busy: true };
  Assert.equal(Wave.WaveDemoLine(Running), "Waving (step 2 of 5)");
  Assert.equal(Wave.WaveDemoLine({ ...Running, Busy: false, State: "stopped", Text: "Wave stopped: stopped" }), "Wave stopped: stopped");
});
