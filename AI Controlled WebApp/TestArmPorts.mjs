// Which port the page connects (src/lib/ArmPorts.ts): by itself only the port the bridge identified as the primary
// arm's adapter by its USB serial (back end/ArmPorts.py), never ports[0]; a Connect click the user's pick, else that
// port. Both arms share one USB hub since 2026-11-17 (COM4 the right arm, COM3 the second).
import { build as Build } from "esbuild";
import { test as Test } from "node:test";
import Assert from "node:assert/strict";
import { readFileSync } from "node:fs";

const Bundle = await Build({ entryPoints: ["src/lib/ArmPorts.ts"], bundle: true, write: false, platform: "node", format: "esm" });
const Lib = await import(`data:text/javascript;base64,${Buffer.from(Bundle.outputFiles[0].text).toString("base64")}`);

/** A bridge's /ports?detail=1 answer (ArmPorts.PortsReport) for ports in comports() order. */
const Detail = (Ports) => {
  const Rank = Arm => (Arm === "right" ? 0 : Arm === "left" ? 1 : 2);
  const Order = Ports.map((Each, Index) => [Each, Index]).sort((A, B) => Rank(A[0].arm) - Rank(B[0].arm) || A[1] - B[1]).map(([Each]) => Each.device);
  return {
    ports: Ports.map(Each => ({ ...Each, label: Each.arm ? `${Each.arm} arm` : null })), order: Order, primary: "right",
    arms: { right: { label: "right arm", usb_serial: "5AE6083452", port: Ports.find(Each => Each.arm === "right")?.device ?? null },
      left: { label: "left arm", usb_serial: "5AE6085304", port: Ports.find(Each => Each.arm === "left")?.device ?? null } },
  };
};
const Right = (Device) => ({ device: Device, serial_number: "5AE6083452", arm: "right" });
const Left = (Device) => ({ device: Device, serial_number: "5AE6085304", arm: "left" });
const Stranger = (Device) => ({ device: Device, serial_number: "DEADBEEF", arm: null });

Test("by itself the page connects the right arm's adapter whatever COM number and list position it has", () => {
  for (const Ports of [[Right("COM4"), Left("COM3")], [Left("COM3"), Right("COM4")], [Left("COM4"), Right("COM3")]]) {
    const Listing = Lib.ReadPortListing(Detail(Ports));
    const Expected = Ports.find(Each => Each.arm === "right").device;
    Assert.equal(Listing.Identified, true);
    Assert.equal(Listing.PrimaryPort, Expected);
    Assert.equal(Lib.ConnectPort(Listing, "", false, false), Expected);
    // Whatever the select shows by itself, an automatic connect takes the identified port.
    for (const Selected of Ports.map(Each => Each.device)) Assert.equal(Lib.ConnectPort(Listing, Selected, false, false), Expected);
    // A user's pick is not used for an automatic connect either: only a click uses it.
    const Other = Ports.find(Each => Each.arm === "left").device;
    Assert.equal(Lib.ConnectPort(Listing, Other, true, false), Expected);
    Assert.equal(Lib.NextSelectedPort(Listing, "", false), Expected);
    Assert.equal(Lib.NextSelectedPort(Listing, Other, false), Expected, "the page's own earlier choice follows the adapter");
  }
});

Test("no right arm adapter: nothing connects by itself, and the log says why once", () => {
  for (const Ports of [[Left("COM3")], [Left("COM3"), Stranger("COM7")], []]) {
    const Listing = Lib.ReadPortListing(Detail(Ports));
    Assert.equal(Lib.ConnectPort(Listing, "", false, false), null);
    Assert.equal(Lib.ConnectPort(Listing, Ports[0]?.device ?? "", false, false), null, "not the second arm, not a stranger");
    Assert.equal(Lib.ConnectPort(Listing, "", false, true), null, "a click with nothing picked connects nothing");
    Assert.match(Lib.PrimaryMissingNote(Listing), /right arm's adapter \(USB serial 5AE6083452\) is not plugged in: nothing connects by itself/);
  }
  Assert.equal(Lib.PrimaryMissingNote(Lib.ReadPortListing(Detail([Right("COM4")]))), null);
});

Test("a click connects the port the user picked; the bridge refuses another arm's port itself", () => {
  const Listing = Lib.ReadPortListing(Detail([Left("COM3"), Right("COM4"), Stranger("COM7")]));
  Assert.equal(Lib.ConnectPort(Listing, "COM7", true, true), "COM7");
  Assert.equal(Lib.ConnectPort(Listing, "COM3", true, true), "COM3", "sent; the bridge answers that COM3 is the left arm");
  Assert.equal(Lib.ConnectPort(Listing, "COM3", false, true), "COM4", "the page's own value is not a pick");
  Assert.equal(Lib.ConnectPort(Listing, "COM9", true, true), "COM4", "a pick that is gone");
  Assert.equal(Lib.NextSelectedPort(Listing, "COM7", true), "COM7");
  Assert.equal(Lib.NextSelectedPort(Listing, "COM9", true), "COM4");
});

Test("an older bridge (names only) keeps the page's old rule, as before", () => {
  const Listing = Lib.ReadPortListing(["COM3", "COM4"]);
  Assert.equal(Listing.Identified, false);
  Assert.equal(Lib.ConnectPort(Listing, "", false, false), "COM3");
  Assert.equal(Lib.ConnectPort(Listing, "COM4", false, false), "COM4");
  Assert.equal(Lib.NextSelectedPort(Listing, "", false), "COM3");
  Assert.equal(Lib.PortOptionLabel(Listing, "COM3"), "COM3");
  Assert.equal(Lib.PrimaryMissingNote(Listing), null);
});

Test("the port select names each port's arm", () => {
  const Listing = Lib.ReadPortListing(Detail([Left("COM3"), Right("COM4"), Stranger("COM7"), { device: "COM1", serial_number: null, arm: null }]));
  Assert.deepEqual(Listing.Devices, ["COM4", "COM3", "COM7", "COM1"], "the bridge's order: the right arm first");
  Assert.equal(Lib.PortOptionLabel(Listing, "COM4"), "COM4 · right arm");
  Assert.equal(Lib.PortOptionLabel(Listing, "COM3"), "COM3 · left arm");
  Assert.equal(Lib.PortOptionLabel(Listing, "COM7"), "COM7 · no arm (USB DEADBEEF)");
  Assert.equal(Lib.PortOptionLabel(Listing, "COM1"), "COM1 · no arm");
});

Test("refusals and junk are no port list", () => {
  for (const Junk of [null, undefined, 5, "COM4", { ok: false, access: "password_required" }, { ports: "COM4" }]) Assert.equal(Lib.ReadPortListing(Junk), null);
  // Two ports claiming the right arm (the bridge already says neither is): no primary port.
  const Twice = Lib.ReadPortListing({ ports: [Right("COM4"), Right("COM8")], primary: "right", arms: {} });
  Assert.equal(Twice.PrimaryPort, null);
});

Test("the page asks for the identified listing and connects through ConnectPort, never ports[0]", () => {
  const App = readFileSync("src/App.tsx", "utf8");
  Assert.match(App, /fetch\(`\$\{API_URL\}\/ports\?detail=1`\)/);
  Assert.match(App, /const port = ConnectPort\(Listing, selectedPort, UserPickedPortRef\.current, Clicked\);/);
  Assert.doesNotMatch(App, /selectedPort \|\| ports\[0\]/);
});
