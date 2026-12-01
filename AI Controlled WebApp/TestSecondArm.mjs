// The second arm's state and jog (src/lib/SecondArm.ts), against the state the bridge really sends (bridge_server's
// StateMessage, with its SecondArmController for the left arm, disconnected, on no hardware).
import { build as Build } from "esbuild";
import { test as Test } from "node:test";
import Assert from "node:assert/strict";
import { execFileSync as Execute } from "node:child_process";
import Path from "node:path";
import { fileURLToPath as FilePath } from "node:url";
import { BackendPython } from "./UiTestLib.mjs";

const Bundle = await Build({ entryPoints: ["src/lib/SecondArm.ts"], bundle: true, write: false, platform: "node", format: "esm" });
const Lib = await import(`data:text/javascript;base64,${Buffer.from(Bundle.outputFiles[0].text).toString("base64")}`);
const Backend = Path.resolve(Path.dirname(FilePath(import.meta.url)), "../back end");
const Bridge = JSON.parse(Execute(BackendPython(), ["-c", "import json, bridge_server as B; print(json.dumps({'state': B.StateMessage(), 'version': B.TwoArmVersion}))"],
  { cwd: Backend, encoding: "utf8", env: { ...process.env, SO101_DEPTH_CAMERA: "0", SO101_RECORDER: "0" } }));

Test("the page reads the bridge's own second-arm state, and its version is the bridge's", () => {
  Assert.equal(Lib.TwoArmVersion, Bridge.version);
  const Arms = Lib.ReadArms(Bridge.state);
  Assert.ok(Arms.left, "the left arm from Arms.json");
  Assert.equal(Arms.left.Label, "left arm");
  Assert.equal(Arms.left.Connected, false);
  Assert.equal(Arms.left.Mount, "Left");
  Assert.deepEqual(Object.keys(Arms.left.Servos), [...Lib.ArmJoints]);
  Assert.match(Lib.ArmMoveBlock(Arms.left), /Connect the left arm first/);
});

Test("a bridge that does not drive a second arm gets no second-arm panel (it would run the command on the right arm)", () => {
  const Old = { ...Bridge.state };
  delete Old.two_arm_version;
  Assert.equal(Lib.ReadArms(Old), null);
  Assert.equal(Lib.ReadArms({ ...Bridge.state, two_arm_version: "two-arms-v0" }), null);
  Assert.equal(Lib.ReadArms(null), null);
  Assert.match(Lib.ArmMoveBlock(null), /does not drive a second arm/);
});

Test("a jog goes along the slider and stops at its end, both arc directions", () => {
  const Plain = { PresentRaw: 1000, TargetRaw: 1000, Min: 900, Max: 1100, ArcInverted: false, FeedbackOk: true, Moving: false, AngleDeg: 0, Limits: "derived" };
  Assert.equal(Lib.JogTarget(Plain, 50, 1), 1050);
  Assert.equal(Lib.JogTarget(Plain, 50, -1), 950);
  Assert.equal(Lib.JogTarget({ ...Plain, PresentRaw: 1080 }, 50, 1), 1100, "stopped at the arc's end");
  Assert.equal(Lib.JogTarget({ ...Plain, PresentRaw: 1100 }, 50, 1), null, "already there");
  Assert.equal(Lib.JogTarget({ ...Plain, PresentRaw: 2000 }, 50, 1), null, "off its arc: Home brings it back");
  // An inverted arc runs from Min down to Max, across 0.
  const Inverted = { ...Plain, Min: 100, Max: 3900, ArcInverted: true, PresentRaw: 50 };
  Assert.equal(Lib.JogTarget(Inverted, 100, 1), 4046);
  Assert.equal(Lib.JogTarget(Inverted, 100, -1), 100);
});

Test("a recorded, connected arm with nothing in the way may be jogged; the bridge's gate text is shown otherwise", () => {
  const Arms = Lib.ReadArms({ ...Bridge.state, arms: { left: { ...Bridge.state.arms.left, connected: true, motion_gate: null } } });
  Assert.equal(Lib.ArmMoveBlock(Arms.left), null);
  const Gated = Lib.ReadArms(Bridge.state);
  Gated.left.Connected = true;
  Assert.match(Lib.ArmMoveBlock(Gated.left), /no recorded zero pose/);
});

Test("the 3D view's left arm: live only with the bridge's URDF pose, else at rest with why; its lamp", () => {
  const Arm = Lib.ReadArms(Bridge.state).left;
  Assert.equal(Arm.UrdfDeg, null, "a disconnected arm has no live pose");
  Assert.deepEqual(Arm.MissingServos, []);
  Assert.deepEqual(Lib.ArmViewOf(Arm), { Arm: "left", Side: "Left", Live: false, UrdfRadians: null, Note: "left arm: not connected" });
  Assert.equal(Lib.ArmLamp(Arm).State, "SETUP", "not set up on this checkout (no survey, zero pose or mount here)");
  const Ready = Lib.ReadArms({ ...Bridge.state, arms: { left: { ...Bridge.state.arms.left, setup: { ready: true, needs: [], servos: null, surveyed_at: "x" } } } }).left;
  Assert.deepEqual(Lib.ArmLamp(Ready), { Label: "LEFT", State: "OFFLINE", Lit: "off", Title: "Left arm: not connected." });
  Assert.equal(Lib.IdList([3, 1, 2]), "1-3");
  Assert.equal(Lib.IdList([1, 3]), "1, 3");
  Assert.equal(Lib.IdList([1, 2, 4, 5, 6]), "1, 2, 4-6");
  const Missing = Lib.ReadArms({ ...Bridge.state, arms: { left: { ...Bridge.state.arms.left, missing_servos: [1, 2, 3, "x"] } } }).left;
  Assert.deepEqual(Missing.MissingServos, [1, 2, 3]);
  Assert.equal(Lib.ArmViewOf(Missing).Note, "left arm: missing servos 1-3");
  Assert.equal(Lib.ArmLamp(Missing).State, "MISSING 1-3");
  const Urdf = { shoulder_pan: 90, shoulder_lift: 0, elbow_flex: -45, wrist_flex: 0, wrist_roll: 180, gripper: 10 };
  const Live = Lib.ReadArms({ ...Bridge.state, arms: { left: { ...Bridge.state.arms.left, connected: true, torque: true, zero_pose: true, urdf_deg: Urdf } } }).left;
  const View = Lib.ArmViewOf(Live);
  Assert.equal(View.Live, true);
  Assert.equal(View.Note, "left arm: live");
  Assert.ok(Math.abs(View.UrdfRadians.shoulder_pan - Math.PI / 2) < 1e-12 && Math.abs(View.UrdfRadians.wrist_roll - Math.PI) < 1e-12);
  Assert.equal(Lib.ArmLamp(Live).State, "HOLD");
  // One joint's angle missing or not a number: not live (the bridge sends all six or none).
  const Partial = Lib.ReadArms({ ...Bridge.state, arms: { left: { ...Bridge.state.arms.left, connected: true, zero_pose: true, urdf_deg: { ...Urdf, gripper: null } } } }).left;
  Assert.equal(Lib.ArmViewOf(Partial).Live, false);
  Assert.equal(Lib.ArmViewOf(Partial).Note, "left arm: feedback not fresh");
});

Test("its setup: the bridge's needs, its lamp says SETUP until ready, and an older bridge never counts it ready", () => {
  const Arm = Lib.ReadArms(Bridge.state).left;
  Assert.equal(Arm.Setup.Ready, false);
  Assert.ok(Arm.Setup.Needs.includes("zero pose") && Arm.Setup.Needs.includes("mount"), Arm.Setup.Needs.join(", "));
  Assert.match(Lib.SetupText(Arm), /^Left arm needs setup: .*zero pose, mount$/);
  Assert.equal(Lib.ArmName(Arm), "Left");
  const Lamp = Lib.ArmLamp(Arm);
  Assert.equal(Lamp.State, "SETUP");
  Assert.equal(Lamp.Lit, "lamp");
  // Ready only with ready true and no needs; a bridge without "setup" (before 2026-11-17's page) never.
  const With = Setup => Lib.ReadArms({ ...Bridge.state, arms: { left: { ...Bridge.state.arms.left, setup: Setup } } }).left.Setup;
  Assert.deepEqual(With({ ready: true, needs: [], servos: null, surveyed_at: "2026-11-17T20:00:00" }),
    { Ready: true, Needs: [], Servos: null, SurveyedAt: "2026-11-17T20:00:00" });
  Assert.equal(With({ ready: true, needs: ["mount"] }).Ready, false);
  const { setup: _, ...Older } = Bridge.state.arms.left;
  const Old = Lib.ReadArms({ ...Bridge.state, arms: { left: Older } }).left;
  Assert.equal(Old.Setup.Ready, false);
  Assert.match(Lib.SetupText(Old), /the bridge update/);
  // Missing servos outrank it on the lamp: a hardware problem.
  const Missing = Lib.ReadArms({ ...Bridge.state, arms: { left: { ...Bridge.state.arms.left, missing_servos: [1, 2, 3] } } }).left;
  Assert.equal(Lib.ArmLamp(Missing).State, "MISSING 1-3");
  // Connected while not ready (setting it up): HOLD or COAST, its setup in the tip.
  const Connected = Lib.ReadArms({ ...Bridge.state, arms: { left: { ...Bridge.state.arms.left, connected: true, torque: false } } }).left;
  Assert.equal(Lib.ArmLamp(Connected).State, "COAST");
  Assert.match(Lib.ArmLamp(Connected).Title, /needs setup/);
});

Test("Motion's scope: both arms by default (only connected ones), or one; and which refusals wait for the other arm", () => {
  const Arms = Lib.ReadArms({ ...Bridge.state, arms: { left: { ...Bridge.state.arms.left, connected: true } } });
  Assert.deepEqual(Lib.ScopeArms("both", Lib.PrimaryArmId, Arms), ["right", "left"]);
  Assert.deepEqual(Lib.ScopeArms("left", Lib.PrimaryArmId, Arms), ["left"]);
  Assert.deepEqual(Lib.ScopeArms("right", Lib.PrimaryArmId, Arms), ["right"]);
  Assert.deepEqual(Lib.ScopeArms("both", Lib.PrimaryArmId, Lib.ReadArms(Bridge.state)), ["right"], "a disconnected arm has nothing to hold or home");
  Assert.deepEqual(Lib.ScopeArms("left", Lib.PrimaryArmId, Lib.ReadArms(Bridge.state)), []);
  Assert.deepEqual(Lib.ScopeArms("both", Lib.PrimaryArmId, null), ["right"]);
  for (const Text of ["Cannot move the left arm yet: the right arm is about to move. Try again in a moment",
    "Cannot move the left arm now: its route could meet the right arm's, which is moving (x). Wait for the right arm to stop, then try again. No motion sent.",
    "Cannot move the left arm: the right arm is moving or about to. One arm moves at a time: wait for it to stop (or press its Stop)"])
    Assert.ok(Lib.WaitsForOtherArm(Text), Text);
  for (const Text of ["The left arm has no saved Home yet: pose it, press Set Home, then Home. No motion sent.",
    "Cannot move the left arm: the right arm is moving without a checked route (a calibration, hand guiding or a stream). Wait for it to stop (or press its Stop)",
    "Cannot move the left arm: the right arm is behind its route's timeline (stage 1/2 has run 9.0 s against about 1.0 s expected)"])
    Assert.ok(!Lib.WaitsForOtherArm(Text), Text);
});

Test("the Joints panel's sliders take its own limits and readings, a drag until the bridge catches up", () => {
  const Arm = Lib.ReadArms({ ...Bridge.state, arms: { left: { ...Bridge.state.arms.left, connected: true } } }).left;
  Arm.Servos.elbow_flex = { ...Arm.Servos.elbow_flex, PresentRaw: 1500, TargetRaw: 1600, Min: 1000, Max: 3000, ArcInverted: true };
  const Servos = Lib.ArmServoStates(Arm, { wrist_flex: 2222 });
  Assert.deepEqual(Object.keys(Servos), [...Lib.ArmJoints]);
  Assert.deepEqual(Servos.elbow_flex, { name: "elbow_flex", presentRaw: 1500, targetRaw: 1600, guiAngleRaw: null, min: 1000, max: 3000, arcInverted: true });
  Assert.equal(Servos.wrist_flex.targetRaw, 2222);
  Arm.Connected = false;
  Assert.equal(Lib.ArmServoStates(Arm).elbow_flex.presentRaw, 1600, "not connected: no reading, its target");
});

// Servo offsets (2026-11-18: Hold on the left arm moved it; register 31 read 85, 85, 85, -2023, 795, 2030): the bridge's
// setup contract is the page's, Hold is not offered while any is not 0, zeroing needs the bridge's update, the arm
// connected and coasting and something to zero, and the zero pose waits for the offsets.
Test("servo offsets: Hold, zeroing and the zero pose wait for them, for either arm alike", () => {
  Assert.equal(Bridge.state.arm_setup_version, Lib.ArmSetupVersion, "the bridge runs the per-arm setup this page builds on");
  Assert.ok(Lib.ReadPrimarySetup(Bridge.state), "the right arm's setup is in the state");
  Assert.equal(Lib.ReadPrimarySetup({ ...Bridge.state, arm_setup_version: "older" }), null);
  const Zeros = Object.fromEntries(Lib.ArmJoints.map(Joint => [Joint, 0]));
  const LeftOffsets = { shoulder_pan: 85, shoulder_lift: 85, elbow_flex: 85, wrist_flex: -2023, wrist_roll: 795, gripper: 2030 };
  const Left = Extra => Lib.ReadArms({ ...Bridge.state, arms: { left: { ...Bridge.state.arms.left, connected: true, torque: true, ...Extra } } }).left;
  const Holding = Left({ servo_offsets: LeftOffsets });
  Assert.equal(Lib.ZeroConfirmText(Holding), "ZERO LEFT");
  Assert.match(Lib.HoldBlockOf(Holding), /^Left arm: Hold is off until its servo offsets are 0 \(register 31: shoulder pan 85, .*wrist flex -2023, wrist roll 795, gripper 2030\)/);
  Assert.equal(Lib.HoldBlockOf(Left({ servo_offsets: LeftOffsets, hold_block: "Hold refused: bridge text" })), "Hold refused: bridge text", "the bridge's own reason first");
  Assert.equal(Lib.HoldBlockOf(Left({ servo_offsets: Zeros })), null);
  Assert.match(Lib.ZeroOffsetsBlock(Holding), /press Coast first/);
  const Coasting = Left({ servo_offsets: LeftOffsets, torque: false });
  Assert.equal(Lib.ZeroOffsetsBlock(Coasting), null, "connected, coasting, offsets to zero: allowed");
  Assert.match(Lib.ZeroOffsetsBlock({ ...Coasting, SetupVersion: null }), /restart the bridge/);
  Assert.match(Lib.ZeroOffsetsBlock({ ...Coasting, Connected: false }), /Connect the left arm first/);
  Assert.match(Lib.ZeroOffsetsBlock({ ...Coasting, Moving: true }), /stops moving/);
  Assert.match(Lib.ZeroOffsetsBlock({ ...Coasting, Offsets: null }), /not read at this connect/);
  Assert.match(Lib.ZeroOffsetsBlock(Left({ servo_offsets: Zeros, torque: false })), /nothing to zero/);
  Assert.match(Lib.RecordZeroPoseBlock(Coasting, true), /Zero its servo offsets first/);
  const Zeroed = Left({ servo_offsets: Zeros, torque: false, zero_pose_stale: true });
  Assert.equal(Lib.RecordZeroPoseBlock(Zeroed, true), null);
  Assert.match(Lib.RecordZeroPoseBlock(Zeroed, false), /tick Posed/);
  Assert.match(Lib.RecordZeroPoseBlock({ ...Zeroed, Torque: true }, true), /Press Coast first/);
  Assert.equal(Zeroed.Checks.ZeroPose.Ok, false, "a zero pose from before the zeroing is not done");
  Assert.match(Zeroed.Checks.ZeroPose.Text, /record it again/);
  // The right arm: the same checks from the page's own state and the bridge's arm_setup.
  const Servos = Object.fromEntries(Lib.ArmJoints.map(Joint => [Joint, { presentRaw: 2048, targetRaw: 2048, min: 0, max: 4095, arcInverted: false }]));
  const Right = Setup => Lib.PrimaryArm({ Connected: true, Port: "COM4", Torque: false, Status: "", Moving: false, LinkDown: false, Trip: "",
    CoastConfirmed: false, Acknowledge: "", MotionFault: null, ZeroPose: true, HandGuide: null, Setup, Temperatures: {}, Servos });
  const Read = Offsets => Lib.ReadPrimarySetup({ ...Bridge.state, arm_setup: { servo_offsets: Offsets, offsets_read_at: "2026-11-18T19:00:00", zero_pose_stale: false, hold_block: null } });
  const Clean = Right(Read(Zeros));
  Assert.equal(Clean.Checks.Offsets.Ok, true);
  Assert.equal(Lib.HoldBlockOf(Clean), null);
  Assert.equal(Lib.ZeroConfirmText(Clean), "ZERO RIGHT");
  Assert.match(Lib.ZeroOffsetsBlock(Clean), /nothing to zero/);
  const Off = Right(Read({ ...Zeros, wrist_roll: 85 }));
  Assert.equal(Off.Checks.Offsets.Ok, false);
  Assert.match(Lib.HoldBlockOf(Off), /^Right arm: Hold is off .*wrist roll 85/);
  Assert.equal(Lib.ZeroOffsetsBlock(Off), null);
  Assert.equal(Lib.SetupProgress(Off).Done, 3, "servos, zero pose, mount");
  const Older = Right(null);
  Assert.equal(Older.Checks.Offsets.Ok, null, "an older bridge: not known");
  Assert.equal(Lib.HoldBlockOf(Older), null, "and Hold as before (they were zeroed on 2026-09-12)");
  Assert.match(Lib.ZeroOffsetsBlock(Older), /restart the bridge/);
});