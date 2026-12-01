// The arm at a capture (lib/CaptureState.ts, 2026-11-18): the joints read with the pixels go beside the archived photo
// (POST /captures arm_state, back end/CaptureState.py writes the tool point by the bridge's FK), and the tool point in the
// AI's frame goes into the vision record. Before, where the gripper was at a capture lived only in prompt text.
import { build as Build } from "esbuild";
import { test as Test } from "node:test";
import Assert from "node:assert/strict";
import { readFileSync } from "node:fs";

const Load = async File => {
  const Bundle = await Build({ entryPoints: [File], bundle: true, write: false, platform: "node", format: "esm" });
  return import(`data:text/javascript;base64,${Buffer.from(Bundle.outputFiles[0].text).toString("base64")}`);
};
const { CaptureArmState } = await Load("src/lib/CaptureState.ts");
const At = new Date("2026-11-18T19:00:00.000Z");

Test("the capture's record: whole encoder readings, the tip rounded, the depth frame and the time", () => {
  const Joints = [["shoulder_pan", 3476], ["shoulder_lift", 3192.4], ["elbow_flex", 2687], ["wrist_flex", 855], ["wrist_roll", 1529], ["gripper", 701]];
  const Record = CaptureArmState(Joints, { x: -15.18321, y: 22.4567, z: 7.77111 }, -15.4699, 812, At);
  Assert.deepEqual(Record.Sidecar, { joints_raw: { shoulder_pan: 3476, shoulder_lift: 3192, elbow_flex: 2687, wrist_flex: 855, wrist_roll: 1529, gripper: 701 },
    depth_seq: 812, captured_at: "2026-11-18T19:00:00.000Z" });
  Assert.deepEqual(Record.Tip, { x: -15.18, y: 22.46, z: 7.77, wrist_pitch: -15.5 });
  // The sidecar's shape is what back end/CaptureState.py reads (arm_state.joints_raw, depth_seq, captured_at).
  const Python = readFileSync("../back end/CaptureState.py", "utf8");
  for (const Key of ["joints_raw", "depth_seq", "captured_at"]) Assert.match(Python, new RegExp(`Page\\.get\\("${Key}"\\)|\\(Page or \\{\\}\\)\\.get\\("${Key}"\\)`));
});

Test("a reading that is no encoder value is left out (the bridge then uses its own), a tip that is not finite is null", () => {
  const Record = CaptureArmState([["shoulder_pan", NaN], ["gripper", 5000], ["elbow_flex", -1], ["wrist_flex", 100]], { x: NaN, y: 1, z: 2 }, 0, null, At);
  Assert.deepEqual(Record.Sidecar.joints_raw, { wrist_flex: 100 });
  Assert.equal(Record.Sidecar.depth_seq, null);
  Assert.equal(Record.Tip, null);
  Assert.equal(CaptureArmState([], { x: 1, y: 2, z: 3 }, NaN, 1.5, At).Tip, null, "no wrist pitch, no tip");
  Assert.equal(CaptureArmState([], null, 0, 1.5, At).Sidecar.depth_seq, null, "a depth frame is a whole number");
});

Test("the page sends it with every archived AI frame and records the tip in the vision record", () => {
  const App = readFileSync("src/App.tsx", "utf8");
  const Archives = App.match(/(?<!function )archiveCapture\([^;]*\);/g) ?? [];
  Assert.ok(Archives.length >= 2, Archives.join("\n"));
  for (const Call of Archives) Assert.match(Call, /AtCapture\.Sidecar\)|ArmAtCapture\(.*\)\.Sidecar\)/, Call);
  // Read with the pixels: right after the frame and its depth sequence, before the first await of the measurement.
  const Capture = App.slice(App.indexOf("const originalImageUrl = captureVideoFrame("), App.indexOf("await WithTimeout(LocateSignal"));
  Assert.match(Capture, /const AtCapture = ArmAtCapture\(depthSeq\);/);
  Assert.doesNotMatch(Capture.slice(0, Capture.indexOf("const AtCapture")), /await /);
  Assert.match(App, /recordSessionEvent\("vision", \{[\s\S]*?tip_at_capture: AtCapture\.Tip, joints_raw_at_capture: AtCapture\.Sidecar\.joints_raw/);
  Assert.match(App, /body: JSON\.stringify\(\{ image: imageDataUrl, kind, mirrored, \.\.\.\(ArmState \? \{ arm_state: ArmState \} : \{\}\) \}\)/);
});
