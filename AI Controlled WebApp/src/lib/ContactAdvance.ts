import type { Point3 } from "./robotModel";

// THE CONTACT ADVANCE, as the page uses it (back end/ContactStop.py; bridge_server.py send_ik "until_contact"). A grasp's
// push-in (lib/GraspPlan.ts GraspRules.PushIn) sends its way in as a tip move with "until_contact": true: the bridge runs
// that route slowly and ends it, the arm holding where it is, as soon as the arm meets something that resists (the arm
// stops making progress; or, once that rule is tuned on the arm and switched on, a joint's load stands off its own
// baseline). A light object slides without either, and is carried to the move's target. The bridge reports the feature
// (contact_stop_version) and how the last such move ended (contact_advance), until any other motion starts.
// The page plans a push-in only for a bridge that reports the version it knows, sends the flag only to such a bridge, and
// takes an advance that stopped short on contact as a motion that went as planned (StoppedOnContact).

/** The bridge's contact advance this page knows (ContactStop.py Version). */
export const ContactStopVersion = "contact-advance-v1";

/**
 * How the bridge's last contact advance ended (the state's contact_advance): whether it stopped on contact, the tip
 * target it was sent to and where the tip stopped (the bridge's model frame, as its target_cm), how far short, and why
 * ("stall" or "load", with the joint). Record: the bridge's own record, for the session log.
 */
export type BridgeContactAdvance = { Contact: boolean; Target: Point3; Tip: Point3 | null; ShortCm: number | null; Cause: string | null; Joint: string | null;
  Record: Record<string, unknown> };

const Fields = (Value: unknown) => (Value && typeof Value === "object" && !Array.isArray(Value) ? Value as Record<string, unknown> : null);
const PointOf = (Value: unknown): Point3 | null => {
  const Point = Fields(Value);
  const Axes = Point ? [Point.x, Point.y, Point.z] : [];
  return Axes.length === 3 && Axes.every(Axis => typeof Axis === "number" && Number.isFinite(Axis)) ? { x: Axes[0] as number, y: Axes[1] as number, z: Axes[2] as number } : null;
};

/** The state's contact_advance read (null: none, or not one this page can read). */
export function ReadContactAdvance(Value: unknown): BridgeContactAdvance | null {
  const Record = Fields(Value), Target = Record ? PointOf(Record.target_cm) : null;
  if (!Record || !Target || typeof Record.contact !== "boolean") return null;
  return { Contact: Record.contact, Target, Tip: PointOf(Record.tip_cm), ShortCm: typeof Record.short_cm === "number" ? Record.short_cm : null,
    Cause: typeof Record.cause === "string" ? Record.cause : null, Joint: typeof Record.joint === "string" ? Record.joint : null, Record };
}

// The same target within this (cm): the bridge's record carries the target as it was sent.
const SameTargetCm = 0.2;
/**
 * Whether a tip move that stopped short of its target went as planned: it was sent as a contact advance (UntilContact)
 * to Target, and the bridge's record of its last contact advance is for that target and says it stopped on contact.
 * Both points in the bridge's model frame.
 */
export function StoppedOnContact(Motion: { UntilContact?: boolean; Target: Point3 | null } | null | undefined, Advance: BridgeContactAdvance | null | undefined): boolean {
  if (!Motion?.UntilContact || !Motion.Target || !Advance?.Contact) return false;
  return Math.hypot(Motion.Target.x - Advance.Target.x, Motion.Target.y - Advance.Target.y, Motion.Target.z - Advance.Target.z) <= SameTargetCm;
}

/** The approval card's note for a contact advance. */
export const ContactAdvanceNote = "This move is a contact advance: the bridge runs it slowly and stops, holding, where the arm meets resistance (at the latest at this target).";

/** What the check-in after a contact advance says of how it ended, for the model; null without a record. */
export function ContactAdvanceFact(Advance: BridgeContactAdvance | null | undefined): string | null {
  if (!Advance) return null;
  const Short = Advance.ShortCm != null ? `${Advance.ShortCm.toFixed(1)} cm short of its target` : "short of its target";
  return Advance.Contact
    ? `That motion was a contact advance ("until_contact"), and the bridge stopped it on contact ${Short}`
      + ` (${Advance.Cause === "load" ? `the ${Advance.Joint?.replace(/_/g, " ") ?? "arm"}'s load rose` : `the ${Advance.Joint?.replace(/_/g, " ") ?? "arm"} stopped making progress`}): the arm met something there and holds. That is the move's planned end, not a fault and not a miss.`
    : `That motion was a contact advance ("until_contact"), and it reached its target without the bridge feeling contact (a light object slides without resistance the servos can feel).`;
}
