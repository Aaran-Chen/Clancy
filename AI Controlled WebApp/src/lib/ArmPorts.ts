// Which serial port is which arm: the bridge identifies each servo bus adapter by its USB serial number (GET
// /ports?detail=1, back end/ArmPorts.py, back end/Arms.json), never by COM order. On 2026-11-17 both arms went onto one
// USB hub (COM4 the right arm, COM3 the second) and the page connected `selectedPort || ports[0]`: the day Windows
// listed COM3 first it would have connected the second arm with the right arm's calibration. So the page connects by
// itself only the port the bridge says is the primary arm's adapter, and a Connect click uses the port the user picked,
// or else that one (the bridge refuses another arm's port either way).

export type PortArm = { Device: string; Arm: string | null; Label: string | null; Serial: string | null };
export type ArmPlace = { Label: string; Serial: string | null; Port: string | null };
export type PortListing = {
  Devices: string[];
  // Whether the bridge identified the ports (a bridge from before 2026-11-17, or a test's fake one, sends names only).
  Identified: boolean;
  Ports: PortArm[];
  Primary: string | null;
  PrimaryPort: string | null;
  Arms: Record<string, ArmPlace>;
};

const Text = (Value: unknown): string | null => (typeof Value === "string" && Value ? Value : null);

/** The bridge's /ports answer, either shape, or null when it is neither (a refusal, an error page). */
export function ReadPortListing(Data: unknown): PortListing | null {
  if (Array.isArray(Data)) {
    const Devices = Data.filter((Port): Port is string => typeof Port === "string");
    return { Devices, Identified: false, Ports: Devices.map(Device => ({ Device, Arm: null, Label: null, Serial: null })),
      Primary: null, PrimaryPort: null, Arms: {} };
  }
  if (!Data || typeof Data !== "object" || !Array.isArray((Data as { ports?: unknown }).ports)) return null;
  const Raw = Data as { ports: unknown[]; order?: unknown; primary?: unknown; arms?: unknown };
  const Ports: PortArm[] = Raw.ports.filter((Each): Each is Record<string, unknown> => Boolean(Each) && typeof Each === "object")
    .map(Each => ({ Device: String(Each.device ?? ""), Arm: Text(Each.arm), Label: Text(Each.label), Serial: Text(Each.serial_number) }))
    .filter(Each => Each.Device);
  const Order = Array.isArray(Raw.order) ? Raw.order.filter((Port): Port is string => typeof Port === "string") : [];
  const Devices = Order.length ? Order : Ports.map(Each => Each.Device);
  const Arms: Record<string, ArmPlace> = {};
  if (Raw.arms && typeof Raw.arms === "object") {
    for (const [Id, Arm] of Object.entries(Raw.arms as Record<string, Record<string, unknown>>)) {
      if (!Arm || typeof Arm !== "object") continue;
      Arms[Id] = { Label: Text(Arm.label) ?? `${Id} arm`, Serial: Text(Arm.usb_serial), Port: Text(Arm.port) };
    }
  }
  const Primary = Text(Raw.primary);
  // The primary arm's port only when the listing itself agrees (one port, that arm's).
  const Claimed = Primary ? Ports.filter(Each => Each.Arm === Primary) : [];
  const PrimaryPort = Claimed.length === 1 ? Claimed[0].Device : null;
  return { Devices, Identified: true, Ports, Primary, PrimaryPort, Arms };
}

/**
 * The port this page's connect goes to, or null (connect nothing). Selected: the port select's value; UserPicked: the
 * user chose it there (not the page). Identified listings: an automatic connect only ever takes the primary arm's own
 * adapter; a click takes the user's pick, else that adapter. A bridge that names no arms keeps the old rule.
 */
export function ConnectPort(Listing: PortListing | null, Selected: string, UserPicked: boolean, Clicked: boolean): string | null {
  if (!Listing) return Selected || null;
  if (!Listing.Identified) return Selected || Listing.Devices[0] || null;
  if (Clicked && UserPicked && Selected && Listing.Devices.includes(Selected)) return Selected;
  return Listing.PrimaryPort;
}

/** The port select's value after a fresh listing: the user's pick while it is still there, else the primary arm's port. */
export function NextSelectedPort(Listing: PortListing, Current: string, UserPicked: boolean): string {
  if (!Listing.Identified) return Current || Listing.Devices[0] || "";
  if (UserPicked && Current && Listing.Devices.includes(Current)) return Current;
  return Listing.PrimaryPort ?? "";
}

/** How the port select names a port: "COM4 · right arm", "COM7 · no arm (USB DEADBEEF)". */
export function PortOptionLabel(Listing: PortListing | null, Device: string): string {
  if (!Listing?.Identified) return Device;
  const Port = Listing.Ports.find(Each => Each.Device === Device);
  if (Port?.Arm) return `${Device} · ${Port.Label ?? `${Port.Arm} arm`}`;
  return `${Device} · no arm${Port?.Serial ? ` (USB ${Port.Serial})` : ""}`;
}

/** Why nothing connects by itself, for the log (once), or null when the primary arm's adapter is there. */
export function PrimaryMissingNote(Listing: PortListing | null): string | null {
  if (!Listing?.Identified || Listing.PrimaryPort) return null;
  const Arm = Listing.Primary ? Listing.Arms[Listing.Primary] : undefined;
  const Name = Arm?.Label ?? "primary arm";
  return `The ${Name}'s adapter${Arm?.Serial ? ` (USB serial ${Arm.Serial})` : ""} is not plugged in: nothing connects by itself. Plug it in, or pick a port and press Connect.`;
}
