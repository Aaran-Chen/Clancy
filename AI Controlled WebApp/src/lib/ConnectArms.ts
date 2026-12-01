// The top bar's one Connect arms button (2026-11-18, Aaran: "Make it so I can connect both of them at the same time. It's
// kind of confusing how there are two ports and I select it"). No port picker: the bridge finds each arm's adapter by its
// USB serial (back end/ArmPorts.py, Arms.json). The click connects the right arm on its own adapter, and the left arm joins
// it once the right one is connected, only when its setup is done (the bridge's SecondArmController.ConnectRefusal checks
// that again); nothing about what a connect energises changed. This says, per arm, how that went: connected, connecting,
// waiting for the right arm, its setup needed, its adapter not plugged in, its port busy, or the bridge's own reason.
import type { PortListing } from "./ArmPorts";
import type { ArmState } from "./SecondArm";

export type ArmConnectState = "connected" | "connecting" | "waiting" | "setup" | "unplugged" | "busy" | "failed" | "off";
export type ArmConnectLine = { Arm: string; Name: string; State: ArmConnectState; Text: string; Setup: boolean };
/** The last Connect click's replies: the right arm's (the first status reply after its connect), each other arm's own. */
export type ConnectReplies = { At: number; Right: { Ok: boolean; Text: string } | null; Others: Record<string, { Ok: boolean; Text: string }> };

/** How long after a click its arms show "connecting" (the page's ConnectClickMs plus its ArmJoinMs). */
export const ConnectAttemptMs = 30000;

const Capital = (Text: string) => Text.replace(/^./, Letter => Letter.toUpperCase());
const ShortName = (Arm: Pick<ArmState, "Arm" | "Label">) => Capital(Arm.Label.replace(/ arm$/i, "") || Arm.Arm);

/** A connect failure the port's being open elsewhere explains (Windows: "Access is denied", PermissionError 13). */
export function PortBusy(Text: string): boolean {
  return /access is denied|permissionerror|permission denied|resource busy|in use by another|port is busy/i.test(Text);
}

/**
 * One line per arm (right first): where its connect stands. Arms: every arm (the right one's PrimaryArm too); Listing:
 * the bridge's /ports?detail=1; Replies: the last click's, or null; Now: performance.now().
 */
export function ConnectLines(Arms: ArmState[], Listing: PortListing | null, Replies: ConnectReplies | null, Now: number): ArmConnectLine[] {
  const Recent = Replies !== null && Now - Replies.At < ConnectAttemptMs;
  const Right = Arms.find(Arm => Arm.Primary) ?? null;
  const Ordered = [...Arms].sort((A, B) => Number(B.Primary) - Number(A.Primary));
  return Ordered.map(Arm => {
    const Name = ShortName(Arm);
    const Line = (State: ArmConnectState, Text: string): ArmConnectLine => ({ Arm: Arm.Arm, Name, State, Text, Setup: State === "setup" });
    if (Arm.Connected) return Line("connected", `${Name} connected${Arm.Port ? ` on ${Arm.Port}` : ""}`);
    if (!Arm.Primary && !Arm.Setup.Ready)
      return Line("setup", `${Name} stays off: its setup is not done${Arm.Setup.Needs.length ? ` (${Arm.Setup.Needs.join(", ")})` : ""}. Connect arms takes it along once it is; until then connect it from its setup`);
    const Place = Listing?.Identified ? Listing.Arms[Arm.Arm] : undefined;
    if (Place && !Place.Port)
      return Line("unplugged", `${Name}: its adapter${Place.Serial ? ` (USB serial ${Place.Serial})` : ""} is not plugged in`);
    const Reply = Arm.Primary ? Replies?.Right : Replies?.Others[Arm.Arm];
    if (Recent && Reply && !Reply.Ok)
      return PortBusy(Reply.Text) ? Line("busy", `${Name}: its port is busy (another program has it open): ${Reply.Text}`)
        : Line("failed", `${Name} did not connect: ${Reply.Text}`);
    if (Recent && !Arm.Primary && Right && !Right.Connected) {
      const RightFailed = Replies?.Right && !Replies.Right.Ok;
      return Line(RightFailed ? "off" : "waiting", RightFailed ? `${Name} stays off: it joins the right arm's connect, which failed`
        : `${Name} waits for the right arm, then joins it`);
    }
    if (Recent) return Line("connecting", `${Name} connecting`);
    return Line("off", `${Name} not connected`);
  });
}

/** The lines as the button's short result: "Right connected · Left connected". */
export function ConnectSummary(Lines: ArmConnectLine[]): string {
  return Lines.map(Line => `${Line.Name} ${ConnectWord[Line.State]}`).join(" · ");
}

/** Each state's word in the top bar. */
export const ConnectWord: Record<ArmConnectState, string> = { connected: "connected", connecting: "connecting", waiting: "waiting",
  setup: "setup needed", unplugged: "not plugged in", busy: "port busy", failed: "failed", off: "off" };
