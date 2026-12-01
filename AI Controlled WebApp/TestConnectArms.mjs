// The top bar's one Connect arms button (src/lib/ConnectArms.ts, 2026-11-18): no port picker, each arm's adapter found
// by its USB serial; per arm, how its connect went: connected, connecting, waiting for the right arm, its setup needed,
// its adapter not plugged in, its port busy, or the bridge's reason.
import { build as Build } from "esbuild";
import { test as Test } from "node:test";
import Assert from "node:assert/strict";

const Bundle = await Build({ entryPoints: ["src/lib/ConnectArms.ts", "src/lib/ArmPorts.ts"], bundle: true, write: false, platform: "node", format: "esm",
  outdir: "dist/TestConnectArms" });
const Load = async Name => import(`data:text/javascript;base64,${Buffer.from(Bundle.outputFiles.find(File => File.path.endsWith(`${Name}.js`)).text).toString("base64")}`);
const Lib = await Load("ConnectArms"), Ports = await Load("ArmPorts");

const Arm = (Id, Patch = {}) => ({ Arm: Id, Label: `${Id} arm`, Primary: Id === "right", Connected: false, Port: "",
  Setup: { Ready: true, Needs: [] }, ...Patch });
const Listing = (RightPort, LeftPort) => Ports.ReadPortListing({
  ports: [...(RightPort ? [{ device: RightPort, serial_number: "5AE6083452", arm: "right", label: "right arm" }] : []),
    ...(LeftPort ? [{ device: LeftPort, serial_number: "5AE6085304", arm: "left", label: "left arm" }] : [])],
  primary: "right",
  arms: { right: { label: "right arm", usb_serial: "5AE6083452", port: RightPort }, left: { label: "left arm", usb_serial: "5AE6085304", port: LeftPort } } });
const States = Lines => Lines.map(Line => `${Line.Name}:${Line.State}`);

Test("both connected: right first, each with its port", () => {
  const Lines = Lib.ConnectLines([Arm("left", { Connected: true, Port: "COM3" }), Arm("right", { Connected: true, Port: "COM4" })], Listing("COM4", "COM3"), null, 0);
  Assert.deepEqual(States(Lines), ["Right:connected", "Left:connected"]);
  Assert.equal(Lib.ConnectSummary(Lines), "Right connected · Left connected");
  Assert.equal(Lines[0].Text, "Right connected on COM4");
});

Test("a click: the right arm connecting, the left waiting for it, then joining", () => {
  const Replies = { At: 1000, Right: null, Others: {} };
  Assert.deepEqual(States(Lib.ConnectLines([Arm("left"), Arm("right")], Listing("COM4", "COM3"), Replies, 2000)), ["Right:connecting", "Left:waiting"]);
  Assert.deepEqual(States(Lib.ConnectLines([Arm("left"), Arm("right", { Connected: true })], Listing("COM4", "COM3"), Replies, 2000)), ["Right:connected", "Left:connecting"]);
  // Long after the click, an arm not connected is just off.
  Assert.deepEqual(States(Lib.ConnectLines([Arm("left"), Arm("right")], Listing("COM4", "COM3"), Replies, 1000 + Lib.ConnectAttemptMs + 1)), ["Right:off", "Left:off"]);
});

Test("the left arm's setup not done: it stays off, says why, and its line opens its setup", () => {
  const Left = Arm("left", { Setup: { Ready: false, Needs: ["zero pose", "mount"] } });
  const Lines = Lib.ConnectLines([Left, Arm("right", { Connected: true })], Listing("COM4", "COM3"), { At: 0, Right: { Ok: true, Text: "Connected" }, Others: {} }, 10);
  Assert.deepEqual(States(Lines), ["Right:connected", "Left:setup"]);
  Assert.equal(Lines[1].Setup, true);
  Assert.match(Lines[1].Text, /Left stays off: its setup is not done \(zero pose, mount\).*connect it from its setup/);
  Assert.equal(Lib.ConnectSummary(Lines), "Right connected · Left setup needed");
});

Test("an adapter not plugged in, by USB serial", () => {
  const Lines = Lib.ConnectLines([Arm("left"), Arm("right")], Listing("COM4", null), null, 0);
  Assert.deepEqual(States(Lines), ["Right:off", "Left:unplugged"]);
  Assert.match(Lines[1].Text, /adapter \(USB serial 5AE6085304\) is not plugged in/);
  Assert.deepEqual(States(Lib.ConnectLines([Arm("left"), Arm("right")], Listing(null, "COM3"), null, 0)), ["Right:unplugged", "Left:off"]);
});

Test("a busy port and another failure, from the bridge's own reply", () => {
  const Busy = { At: 0, Right: { Ok: false, Text: "Connect failed: could not open port 'COM4': PermissionError(13, 'Access is denied.', None, 5)" }, Others: {} };
  const Lines = Lib.ConnectLines([Arm("left"), Arm("right")], Listing("COM4", "COM3"), Busy, 10);
  Assert.deepEqual(States(Lines), ["Right:busy", "Left:off"]);
  Assert.match(Lines[0].Text, /port is busy/);
  Assert.match(Lines[1].Text, /joins the right arm's connect, which failed/);
  const Left = { At: 0, Right: { Ok: true, Text: "Connected" }, Others: { left: { Ok: false, Text: "Connect failed: Missing: shoulder_pan (id 1)" } } };
  const Failed = Lib.ConnectLines([Arm("left"), Arm("right", { Connected: true })], Listing("COM4", "COM3"), Left, 10);
  Assert.deepEqual(States(Failed), ["Right:connected", "Left:failed"]);
  Assert.match(Failed[1].Text, /Left did not connect: Connect failed: Missing: shoulder_pan/);
  Assert.equal(Lib.PortBusy("Access is denied."), true);
  Assert.equal(Lib.PortBusy("Missing: gripper (id 6)"), false);
});

Test("one arm (a bridge without the second): its line alone; a bridge that names no arms never says unplugged", () => {
  Assert.deepEqual(States(Lib.ConnectLines([Arm("right")], Ports.ReadPortListing(["COM4"]), null, 0)), ["Right:off"]);
  Assert.deepEqual(States(Lib.ConnectLines([Arm("right")], null, null, 0)), ["Right:off"]);
});
