// The other arms on the cart (2026-11-17: the left arm, on the same USB hub as the right). The bridge drives each with
// its own controller (back end/bridge_server.py SecondArmController) and sends their state as "arms" beside the primary
// arm's own state; a command for one names it ("arm"). Only a bridge that reports TwoArmVersion routes by "arm": an
// older one would run such a command on the right arm, so the page sends none to it (ReadArms returns null).
// Two arms are the page's default (Aaran, 2026-11-17): one Connect for both, one arm selector in the top bar
// (components/ArmDeck.tsx: LEFT | BOTH | RIGHT) that Joints, Current position, Target and Motion follow, Stop on every
// arm; each arm's one-time setup, the same steps for both, in Arm setup (components/ArmSetupDrawer.tsx), opened from its
// card (.claude/TwoArmUi.md).

export const TwoArmVersion = "two-arms-v1";
// The primary arm (Arms.json "Primary"): the page's own state is its, and its commands name no arm.
export const PrimaryArmId = "right";
export const ArmJoints = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"] as const;
export type ArmJoint = typeof ArmJoints[number];

export type ArmServo = {
  PresentRaw: number; TargetRaw: number; Min: number; Max: number; ArcInverted: boolean;
  FeedbackOk: boolean; Moving: boolean; AngleDeg: number | null; Limits: "own" | "derived";
};
export type ArmState = {
  Arm: string; Label: string; Connected: boolean; Port: string; Torque: boolean; Status: string; MotionFault: string | null;
  Moving: boolean; Trip: { Reason: string; CoastConfirmed: boolean } | null; Acknowledge: string; SerialLinkDown: boolean;
  Servos: Record<ArmJoint, ArmServo>; ZeroPose: boolean; HomeSaved: boolean; MotionGate: string | null;
  Mount: string; MountVerified: boolean;
  /** Its pose in the CAD model's joint angles (URDF degrees, through its own zero pose), or null: not live (the bridge
   * sends it only while the arm is connected with a recorded zero pose and fresh feedback on every joint). */
  UrdfDeg: Record<ArmJoint, number> | null;
  /** The servo IDs its last connect found missing (none: it connected, or failed for another reason). */
  MissingServos: number[];
  /** Its one-time setup (the bridge's SetupNeeds): Ready once its servos were surveyed clean (all answered, Position
   * Correction 0, angle limits clear), its zero pose is recorded and its mount confirmed. Only then may the page's
   * Connect, or its automatic connect, take it along with the right arm; until then it connects from its setup alone. */
  Setup: { Ready: boolean; Needs: string[]; /** Why its servos are not ready, or null: surveyed clean (SurveyedAt). */
    Servos: string | null; SurveyedAt: string | null };
  /** Disconnected on purpose (its own Disconnect, or the page's): no automatic connect takes it until a Connect click. */
  DisconnectedOnPurpose: boolean;
  /** Each servo's last reported temperature (its protection telemetry). */
  Temperatures: Partial<Record<ArmJoint, number>>;
  /** The bottle demo's touch calibration of its mount (back end/MountCalibration.py), or null from a bridge without it. */
  MountTouch: MountTouch | null;
  /** The bridge's primary arm (the page's own state, PrimaryArm), not one from "arms". */
  Primary: boolean;
  /** Each servo's Position Correction (register 31) as read at this connect (null: not read: not connected, or a read
   * failed); null altogether when none was read. */
  Offsets: Record<ArmJoint, number | null> | null;
  /** Why Hold may not be offered for this arm (the bridge's hold_block, else its offsets), or null. */
  HoldBlock: string | null;
  /** Its zero pose was recorded before its servo offsets were zeroed: record it again (the bridge's zero_pose_stale). */
  ZeroPoseStale: boolean;
  /** Whether the bridge runs the per-arm setup this page builds on (ArmSetupVersion: zero_servo_offsets, the Hold refusal). */
  SetupVersion: string | null;
  /** The four setup checks, each ok, failing or not known yet (ChecksOf). */
  Checks: ArmChecks;
  /** Hand guiding (the primary arm's only): guiding, calibrating, or null. */
  HandGuide: "guide" | "calibrate" | null;
  /** Its Cartesian target, in its own model frame (the bridge's "ik", ArmIkVersion), or null: a bridge without it, or
   * the primary arm (the page's own target). */
  Ik: ArmIk | null;
};
/** Another arm's Cartesian state (its own model frame, cm and degrees): the staged target and elbow, and its tip and
 * wrist pitch now (null unless live with a recorded zero pose). */
export type ArmIk = { Target: { x: number; y: number; z: number }; WristPitch: number; Elbow: "up" | "down";
  Tip: { x: number; y: number; z: number } | null; TipPitch: number | null };
/** The bridge's per-arm Cartesian target contract (back end/bridge_server.py ArmIkVersion): another arm takes set_target,
 * toggle_elbow and send_ik, /ik/preview takes "arm", and its state carries "ik". */
export const ArmIkVersion = "arm-ik-v1";
function ReadIk(Value: unknown): ArmIk | null {
  if (!IsRecord(Value) || !IsRecord(Value.target_cm)) return null;
  const Point = (Raw: unknown) => IsRecord(Raw) && [Raw.x, Raw.y, Raw.z].every(Each => typeof Each === "number" && Number.isFinite(Each))
    ? { x: Raw.x as number, y: Raw.y as number, z: Raw.z as number } : null;
  const Target = Point(Value.target_cm);
  if (!Target) return null;
  return { Target, WristPitch: Num(Value.wrist_pitch, 0), Elbow: Value.elbow_mode === "up" ? "up" : "down", Tip: Point(Value.tip_cm),
    TipPitch: typeof Value.tip_pitch === "number" && Number.isFinite(Value.tip_pitch) ? Value.tip_pitch : null };
}

/** The bridge's per-arm setup contract (back end/bridge_server.py ArmSetupVersion): the offset zeroing command, the Hold
 * refusal for nonzero offsets, the primary arm's offsets in the state ("arm_setup") and each arm's setup checks. */
export const ArmSetupVersion = "arm-setup-v1";
/** One setup check: Ok true (passed), false (failing) or null (not known yet), and what it says. */
export type SetupCheck = { Ok: boolean | null; Text: string };
/** An arm's one-time setup, in the order it is done: its servos (all answered, angle limit windows), its offsets
 * (register 31 all 0), its zero pose (recorded after the offsets), its mount. */
export type ArmChecks = { Servos: SetupCheck; Offsets: SetupCheck; ZeroPose: SetupCheck; Mount: SetupCheck };
export const SetupCheckOrder = ["Servos", "Offsets", "ZeroPose", "Mount"] as const;
export const SetupCheckTitles: Record<keyof ArmChecks, string> = { Servos: "Servos", Offsets: "Servo offsets", ZeroPose: "Zero pose", Mount: "Mount" };

/** Which arm the page's controls act on (the top bar's arm selector): one arm by id, or both. */
export type ArmScope = "both" | string;
export const ArmScopeKey = "SO101.ArmScope";
export function ReadArmScope(): ArmScope {
  try {
    const Saved = localStorage.getItem(ArmScopeKey);
    if (Saved && /^[a-z0-9_-]{1,32}$/i.test(Saved)) return Saved;
  } catch { /* Storage optional. */ }
  return "both";
}
export function SaveArmScope(Scope: ArmScope): void {
  try { localStorage.setItem(ArmScopeKey, Scope); } catch { /* Storage optional. */ }
}

/** "1, 2: 85; wrist flex -2023": the offsets that are not 0, in a sentence, or "" when none is. */
export function NonzeroOffsets(Offsets: Record<string, number | null> | null): string {
  return Object.entries(Offsets ?? {}).filter(([, Value]) => typeof Value === "number" && Value !== 0)
    .map(([Joint, Value]) => `${Joint.replace(/_/g, " ")} ${Value}`).join(", ");
}

function ReadOffsets(Value: unknown): Record<ArmJoint, number | null> | null {
  if (!IsRecord(Value)) return null;
  const Out = {} as Record<ArmJoint, number | null>;
  for (const Joint of ArmJoints) Out[Joint] = typeof Value[Joint] === "number" && Number.isInteger(Value[Joint]) ? Value[Joint] : null;
  return Out;
}

function ReadCheck(Value: unknown): SetupCheck | null {
  if (!IsRecord(Value)) return null;
  return { Ok: Value.ok === true ? true : Value.ok === false ? false : null, Text: Str(Value.text) };
}

/** Why Hold may not be offered for this arm, or null: the bridge's own reason, else a nonzero offset read at connect
 * (the left arm's survey too). Hold's sag corrections switch a joint to velocity mode, which ignores register 31. */
export function HoldBlockOf(Arm: Pick<ArmState, "Label" | "Offsets" | "HoldBlock" | "Connected">): string | null {
  if (Arm.HoldBlock) return Arm.HoldBlock;
  const Set = NonzeroOffsets(Arm.Offsets);
  if (!Arm.Connected || !Set) return null;
  const Name = Arm.Label.replace(/^./, Letter => Letter.toUpperCase());
  return `${Name}: Hold is off until its servo offsets are 0 (register 31: ${Set}). Zero them in its Arm setup first.`;
}

/** What zeroing an arm's servo offsets needs typed ("ZERO LEFT"): the bridge checks the same (ZeroServoOffsets). */
export function ZeroConfirmText(Arm: Pick<ArmState, "Arm">): string {
  return `ZERO ${Arm.Arm.toUpperCase()}`;
}

/** Why its servo offsets cannot be zeroed now, or null: the bridge checks each again before it writes (ZeroServoOffsets). */
export function ZeroOffsetsBlock(Arm: ArmState): string | null {
  if (Arm.SetupVersion !== ArmSetupVersion) return "This bridge cannot zero servo offsets yet: restart the bridge to load the update.";
  if (!Arm.Connected) return `Connect the ${Arm.Label} first: its offsets are read at connect.`;
  if (Arm.SerialLinkDown) return `The ${Arm.Label}'s USB serial link is down.`;
  if (!Arm.Offsets || ArmJoints.every(Joint => Arm.Offsets?.[Joint] === null)) return "Its offsets were not read at this connect: disconnect it and connect again.";
  if (!NonzeroOffsets(Arm.Offsets)) return "All six read 0: nothing to zero.";
  if (Arm.HandGuide) return "End hand guiding first.";
  if (Arm.Moving) return "Wait until it stops moving.";
  if (Arm.Torque) return `Support the ${Arm.Label} and press Coast first: offsets are written with torque off (it goes limp).`;
  return null;
}

/** Why its zero pose cannot be recorded now, or null (Posed: the user ticked that it is posed as the CAD reference). */
export function RecordZeroPoseBlock(Arm: ArmState, Posed: boolean): string | null {
  if (!Arm.Connected) return `Connect the ${Arm.Label} first.`;
  if (NonzeroOffsets(Arm.Offsets)) return "Zero its servo offsets first (step 3): a zero pose recorded with them is wrong once they are 0.";
  if (Arm.HandGuide) return "End hand guiding first.";
  if (Arm.Torque) return "Press Coast first: the arm is posed by hand.";
  if (!Posed) return "Pose it as the CAD reference, then tick Posed.";
  return null;
}

/**
 * The arm's four setup checks (ArmChecks): the bridge's own (setup.checks) when it sends them, else read from its
 * SetupNeeds (an older bridge names only the first servo problem, so the ones behind it are not known yet).
 */
export function ChecksOf(Arm: Omit<ArmState, "Checks">, Raw: Record<string, unknown> = {}): ArmChecks {
  const Setup = IsRecord(Raw.setup) ? Raw.setup : {};
  const Given = IsRecord(Setup.checks) ? Setup.checks : null;
  const Needs = Arm.Setup.Needs;
  const ZeroPose: SetupCheck = Arm.ZeroPoseStale
    ? { Ok: false, Text: "recorded before its servo offsets were zeroed: record it again" }
    : { Ok: Arm.ZeroPose, Text: Arm.ZeroPose ? "recorded" : "not recorded" };
  const Mount: SetupCheck = { Ok: Arm.MountVerified, Text: `${Arm.Mount || "?"}${Arm.MountVerified ? " (confirmed)" : ": not confirmed"}` };
  if (Given) {
    const Servos = ReadCheck(Given.servos), Limits = ReadCheck(Given.angle_limits), Offsets = ReadCheck(Given.offsets);
    const ServosOk = Servos?.Ok === false || Limits?.Ok === false ? false : Servos?.Ok === true && Limits?.Ok !== null ? true : null;
    return { Servos: { Ok: ServosOk, Text: [Servos?.Text, Limits?.Text].filter(Boolean).join("; ") },
      Offsets: Offsets ?? { Ok: null, Text: "not reported" }, ZeroPose, Mount };
  }
  const ServoNeed = Needs.find(Need => /^(servo survey|missing servo)/.test(Need));
  const OffsetNeed = Needs.find(Need => /^servo offsets/.test(Need));
  const Masked = Boolean(ServoNeed);
  const Set = NonzeroOffsets(Arm.Offsets);
  return {
    Servos: ServoNeed ? { Ok: false, Text: Arm.Setup.Servos ?? ServoNeed }
      : Needs.includes("servo angle limits") ? { Ok: false, Text: Arm.Setup.Servos ?? "its servos' angle limits leave its joint limits" }
      : OffsetNeed ? { Ok: null, Text: "angle limits checked once the offsets are 0" }
      : { Ok: true, Text: `all six answered, angle limits clear${Arm.Setup.SurveyedAt ? ` (${Arm.Setup.SurveyedAt})` : ""}` },
    Offsets: Masked ? { Ok: null, Text: "read at its first clean connect" }
      : OffsetNeed ? { Ok: false, Text: Set ? `not 0: ${Set}` : Arm.Setup.Servos ?? OffsetNeed }
      : { Ok: true, Text: "all 0" },
    ZeroPose, Mount };
}

/** A fit of the touches (MountCalibration.Fit): how far the mount sits from its CAD place, and how well the touches agree. */
export type MountFit = { Ok: boolean; Count: number; YawDeg: number | null; OffsetCm: number[] | null; RmsCm: number | null;
  MaxCm: number | null; Problem: string | null };
/** The touches so far (Count) and their fit, why the saved fit cannot place the arm (Problem; null: it can), and the saved
 * fit with when it was saved. */
export type MountTouch = { Count: number; Fit: MountFit | null; Problem: string | null; Saved: (MountFit & { At: string }) | null };

const Num = (Value: unknown, Default = 0): number => (typeof Value === "number" && Number.isFinite(Value) ? Value : Default);
const Str = (Value: unknown): string => (typeof Value === "string" ? Value : "");
const IsRecord = (Value: unknown): Value is Record<string, any> => Boolean(Value) && typeof Value === "object" && !Array.isArray(Value);

/** The state message's other arms, or null when this bridge does not drive them (no two_arm_version of ours). */
export function ReadArms(Message: unknown): Record<string, ArmState> | null {
  if (!IsRecord(Message) || Message.two_arm_version !== TwoArmVersion || !IsRecord(Message.arms)) return null;
  const Out: Record<string, ArmState> = {};
  for (const [Id, Raw] of Object.entries(Message.arms)) {
    if (!IsRecord(Raw)) continue;
    const Servos = {} as Record<ArmJoint, ArmServo>;
    for (const Joint of ArmJoints) {
      const S = IsRecord(Raw.servos) && IsRecord(Raw.servos[Joint]) ? Raw.servos[Joint] : {};
      Servos[Joint] = { PresentRaw: Num(S.present_raw, 2048), TargetRaw: Num(S.target_raw, 2048), Min: Num(S.range_min, 0),
        Max: Num(S.range_max, 4095), ArcInverted: S.arc_inverted === true, FeedbackOk: S.feedback_ok === true,
        Moving: S.moving === true, AngleDeg: typeof S.angle_deg === "number" ? S.angle_deg : null,
        Limits: S.limits === "own" ? "own" : "derived" };
    }
    const Protection = IsRecord(Raw.protection) ? Raw.protection : {};
    const Trip = IsRecord(Protection.trip) ? { Reason: Str(Protection.trip.reason), CoastConfirmed: Protection.trip.coast_confirmed === true } : null;
    const Acknowledge = (Array.isArray(Protection.acknowledge) ? Protection.acknowledge : []).filter(IsRecord)
      .map((Each: Record<string, unknown>) => `${Str(Each.joint).replace(/_/g, " ")} ${Str(Each.cause)}`).join("; ");
    const Temperatures: Partial<Record<ArmJoint, number>> = {};
    for (const Joint of ArmJoints) {
      const Item = IsRecord(Protection.telemetry) && IsRecord(Protection.telemetry[Joint]) ? Protection.telemetry[Joint] : {};
      if (typeof Item.temperature_c === "number" && Number.isFinite(Item.temperature_c)) Temperatures[Joint] = Item.temperature_c;
    }
    // A bridge without "setup" (one from before 2026-11-17's two-arm page) never counts the arm as ready.
    const Setup = IsRecord(Raw.setup) ? Raw.setup : {};
    const Needs = (Array.isArray(Setup.needs) ? Setup.needs : []).filter((Each: unknown): Each is string => typeof Each === "string" && Each.length > 0);
    const Arm: Omit<ArmState, "Checks"> = { Arm: Id, Label: Str(Raw.label) || `${Id} arm`, Connected: Raw.connected === true, Port: Str(Raw.port),
      Torque: Raw.torque === true, Status: Str(Raw.status), MotionFault: Str(Raw.motion_fault) || null, Moving: Raw.moving === true,
      Trip, Acknowledge, SerialLinkDown: Raw.serial_link === "down", Servos, ZeroPose: Raw.zero_pose === true,
      HomeSaved: Raw.home_saved === true, MotionGate: Str(Raw.motion_gate) || null, Mount: Str(Raw.mount),
      MountVerified: Raw.mount_verified === true, UrdfDeg: ReadUrdf(Raw.urdf_deg),
      MissingServos: (Array.isArray(Raw.missing_servos) ? Raw.missing_servos : [])
        .filter((Id: unknown): Id is number => typeof Id === "number" && Number.isInteger(Id)),
      Setup: { Ready: Setup.ready === true && Needs.length === 0, Needs: IsRecord(Raw.setup) ? Needs : ["the bridge update"],
        Servos: IsRecord(Raw.setup) ? Str(Setup.servos) || null : "not reported by this bridge", SurveyedAt: Str(Setup.surveyed_at) || null },
      DisconnectedOnPurpose: Raw.disconnected_on_purpose === true, Temperatures, MountTouch: ReadMountTouch(Raw.mount_touch),
      Primary: false, Offsets: ReadOffsets(Raw.servo_offsets), HoldBlock: Str(Raw.hold_block) || null,
      ZeroPoseStale: Raw.zero_pose_stale === true, SetupVersion: Str(Message.arm_setup_version) || null, HandGuide: null,
      Ik: Message.arm_ik_version === ArmIkVersion ? ReadIk(Raw.ik) : null };
    Out[Id] = { ...Arm, Checks: ChecksOf(Arm, Raw) };
  }
  return Out;
}

/** The primary arm's setup in the state ("arm_setup", ArmSetupVersion), or null from a bridge without it. */
export type PrimarySetup = { Offsets: Record<ArmJoint, number | null> | null; OffsetsReadAt: string | null; ZeroPoseStale: boolean;
  HoldBlock: string | null; Version: string };
export function ReadPrimarySetup(Message: unknown): PrimarySetup | null {
  if (!IsRecord(Message) || !IsRecord(Message.arm_setup) || Message.arm_setup_version !== ArmSetupVersion) return null;
  const Setup = Message.arm_setup;
  return { Offsets: ReadOffsets(Setup.servo_offsets), OffsetsReadAt: Str(Setup.offsets_read_at) || null,
    ZeroPoseStale: Setup.zero_pose_stale === true, HoldBlock: Str(Setup.hold_block) || null, Version: ArmSetupVersion };
}

/** What the page knows of its primary arm (its own state), for PrimaryArm. */
export type PrimaryInput = {
  Connected: boolean; Port: string; Torque: boolean; Status: string; Moving: boolean; LinkDown: boolean;
  Trip: string; CoastConfirmed: boolean; Acknowledge: string; MotionFault: string | null; ZeroPose: boolean;
  HandGuide: "guide" | "calibrate" | null; Setup: PrimarySetup | null; Temperatures: Partial<Record<ArmJoint, number>>;
  Servos: Record<ArmJoint, { presentRaw: number; targetRaw: number; min: number; max: number; arcInverted: boolean }>;
};

/**
 * The primary (right) arm as an ArmState, from the page's own state, so the top bar, the panels' scope and Arm setup
 * treat both arms alike. Its mount is the reference (the CAD model's own), its servos are checked at connect (a missing
 * one fails the connect), its offsets are read there (arm_setup: an older bridge reads none; they were zeroed on
 * 2026-09-12, servo_offset_zeroing_backup.json), its zero pose is the page's own CAD alignment.
 */
export function PrimaryArm(Input: PrimaryInput): ArmState {
  const Offsets = Input.Setup?.Offsets ?? null;
  const Read = Offsets && ArmJoints.every(Joint => Offsets[Joint] !== null);
  const Set = NonzeroOffsets(Offsets);
  const Servos = {} as Record<ArmJoint, ArmServo>;
  for (const Joint of ArmJoints) {
    const S = Input.Servos[Joint];
    Servos[Joint] = { PresentRaw: S.presentRaw, TargetRaw: S.targetRaw, Min: S.min, Max: S.max, ArcInverted: S.arcInverted,
      FeedbackOk: Input.Connected, Moving: false, AngleDeg: null, Limits: "own" };
  }
  const ZeroPoseStale = Input.Setup?.ZeroPoseStale === true;
  const Checks: ArmChecks = {
    Servos: Input.Connected ? { Ok: true, Text: "all six answered at connect" } : { Ok: null, Text: "checked at every connect" },
    Offsets: !Input.Setup ? { Ok: null, Text: "zeroed on 2026-09-12; this bridge does not read them (load the bridge update)" }
      : Set ? { Ok: false, Text: `not 0: ${Set}` }
      : Read ? { Ok: true, Text: `all 0${Input.Setup.OffsetsReadAt ? ` (read ${Input.Setup.OffsetsReadAt})` : ""}` }
      : { Ok: null, Text: "read at every connect (zeroed on 2026-09-12)" },
    ZeroPose: ZeroPoseStale ? { Ok: false, Text: "recorded before its servo offsets were zeroed: record it again" }
      : { Ok: Input.ZeroPose, Text: Input.ZeroPose ? "recorded" : "not recorded" },
    Mount: { Ok: true, Text: "Right: the reference mount (the CAD model's own)" },
  };
  const Needs = [...(Checks.Offsets.Ok === false ? ["servo offsets not 0"] : []), ...(Checks.ZeroPose.Ok === false ? ["zero pose"] : [])];
  return { Arm: PrimaryArmId, Label: "right arm", Connected: Input.Connected, Port: Input.Port, Torque: Input.Torque, Status: Input.Status,
    MotionFault: Input.MotionFault, Moving: Input.Moving, Trip: Input.Trip ? { Reason: Input.Trip, CoastConfirmed: Input.CoastConfirmed } : null,
    Acknowledge: Input.Acknowledge, SerialLinkDown: Input.LinkDown, Servos, ZeroPose: Input.ZeroPose && !ZeroPoseStale, HomeSaved: true,
    MotionGate: null, Mount: "Right", MountVerified: true, UrdfDeg: null, MissingServos: [],
    Setup: { Ready: Needs.length === 0, Needs, Servos: null, SurveyedAt: Input.Setup?.OffsetsReadAt ?? null },
    DisconnectedOnPurpose: false, Temperatures: Input.Temperatures, MountTouch: null, Primary: true, Offsets,
    HoldBlock: Input.Setup?.HoldBlock ?? null, ZeroPoseStale, SetupVersion: Input.Setup?.Version ?? null, Checks, HandGuide: Input.HandGuide,
    Ik: null };
}

/** How far its setup is: the checks passed of the four, and each check's mark (ok, failing, not known). */
export function SetupProgress(Arm: ArmState): { Done: number; Total: number; Marks: { Key: keyof ArmChecks; Title: string; Ok: boolean | null; Text: string }[] } {
  const Marks = SetupCheckOrder.map(Key => ({ Key, Title: SetupCheckTitles[Key], Ok: Arm.Checks[Key].Ok, Text: Arm.Checks[Key].Text }));
  return { Done: Marks.filter(Mark => Mark.Ok === true).length, Total: Marks.length, Marks };
}

/** A joint's short name on a tile. */
export const ArmJointShort: Record<ArmJoint, string> = { shoulder_pan: "Pan", shoulder_lift: "Lift", elbow_flex: "Elbow",
  wrist_flex: "Flex", wrist_roll: "Roll", gripper: "Grip" };
/** Another arm's joint angles from its own zero pose (the bridge's angle_deg), as tiles: "—" while not known. */
export function ArmAngleTiles(Arm: ArmState): { Joint: ArmJoint; Label: string; Value: string }[] {
  return ArmJoints.map(Joint => {
    const Angle = Arm.Connected ? Arm.Servos[Joint].AngleDeg : null;
    return { Joint, Label: ArmJointShort[Joint], Value: Angle === null ? "—" : Angle.toFixed(1) };
  });
}
/** Why another arm's joint angles are not shown, or null when they are. */
export function ArmAngleNote(Arm: ArmState): string | null {
  if (!Arm.Connected) return "Not connected: its joint angles show once it is.";
  if (Arm.ZeroPoseStale) return "Its zero pose was recorded before its servo offsets were zeroed: record it again (Arm setup) to see its angles.";
  if (!Arm.ZeroPose) return "No zero pose yet: its angles are unknown until it is recorded (Arm setup).";
  if (Arm.SerialLinkDown) return "Its USB serial link is down.";
  if (ArmJoints.some(Joint => Arm.Servos[Joint].AngleDeg === null)) return "Its joint feedback is not fresh.";
  return null;
}

/** The arms a scope covers, by id: both (every arm), or the one it names (none when the page has no such arm). */
export function ScopeIncludes(Scope: ArmScope, Arm: string): boolean {
  return Scope === "both" || Scope === Arm;
}

function ReadFit(Value: unknown): MountFit | null {
  if (!IsRecord(Value)) return null;
  const Maybe = (Each: unknown) => (typeof Each === "number" && Number.isFinite(Each) ? Each : null);
  return { Ok: Value.ok === true, Count: Num(Value.count), YawDeg: Maybe(Value.yaw_deg), RmsCm: Maybe(Value.rms_cm), MaxCm: Maybe(Value.max_cm),
    OffsetCm: Array.isArray(Value.offset_cm) ? Value.offset_cm.map((Each: unknown) => Num(Each)) : null, Problem: Str(Value.problem) || null };
}

function ReadMountTouch(Value: unknown): MountTouch | null {
  if (!IsRecord(Value)) return null;
  const Saved = ReadFit(Value.saved);
  return { Count: Num(Value.count), Fit: ReadFit(Value.fit), Problem: Str(Value.problem) || null,
    Saved: Saved && IsRecord(Value.saved) ? { ...Saved, At: Str(Value.saved.At) } : null };
}

function ReadUrdf(Value: unknown): Record<ArmJoint, number> | null {
  if (!IsRecord(Value)) return null;
  const Out = {} as Record<ArmJoint, number>;
  for (const Joint of ArmJoints) {
    if (typeof Value[Joint] !== "number" || !Number.isFinite(Value[Joint])) return null;
    Out[Joint] = Value[Joint];
  }
  return Out;
}

/** "1-3" for [1, 2, 3], "1, 3" for [1, 3]: servo IDs in a sentence. */
export function IdList(Ids: number[]): string {
  const Sorted = [...new Set(Ids)].sort((A, B) => A - B), Runs: string[] = [];
  for (let Index = 0; Index < Sorted.length;) {
    let End = Index;
    while (End + 1 < Sorted.length && Sorted[End + 1] === Sorted[End] + 1) End++;
    Runs.push(End - Index >= 2 ? `${Sorted[Index]}-${Sorted[End]}` : Sorted.slice(Index, End + 1).join(", "));
    Index = End + 1;
  }
  return Runs.join(", ");
}

/** How the 3D view draws another arm on its mount (Side, a CAD mount): posed live from its joint readouts (URDF
 * radians), or at rest, marked not live, with why in Note. */
export type ArmView = { Arm: string; Side: string; Live: boolean; UrdfRadians: Record<ArmJoint, number> | null; Note: string };
export function ArmViewOf(Arm: ArmState): ArmView {
  const Radians = Arm.UrdfDeg
    ? Object.fromEntries(ArmJoints.map(Joint => [Joint, Arm.UrdfDeg![Joint] * Math.PI / 180])) as Record<ArmJoint, number> : null;
  const Why = Radians ? "live"
    : Arm.MissingServos.length ? `missing servo${Arm.MissingServos.length > 1 ? "s" : ""} ${IdList(Arm.MissingServos)}`
    : !Arm.Connected ? "not connected"
    : !Arm.ZeroPose ? "no zero pose yet"
    : Arm.SerialLinkDown ? "USB link down" : "feedback not fresh";
  return { Arm: Arm.Arm, Side: Arm.Mount, Live: Radians !== null, UrdfRadians: Radians, Note: `${Arm.Label}: ${Why}` };
}

/** Its glareshield lamp beside the right arm's (App.tsx annunciators): the word on it, its colour and its tip. */
export function ArmLamp(Arm: ArmState): { Label: string; State: string; Lit: "go" | "lamp" | "alarm" | "off"; Title: string } {
  const Label = Arm.Label.replace(/ arm$/i, "").toUpperCase() || Arm.Arm.toUpperCase();
  const Name = Arm.Label.replace(/^./, Letter => Letter.toUpperCase());
  if (Arm.Trip) return { Label, State: "TRIP", Lit: "alarm", Title: `${Name}: protection tripped (${Arm.Trip.Reason}).` };
  if (Arm.Connected && Arm.SerialLinkDown) return { Label, State: "LINK LOST", Lit: "alarm", Title: `${Name}: its USB serial link is down.` };
  const Setup = SetupText(Arm);
  if (!Arm.Connected) return Arm.MissingServos.length
    ? { Label, State: `MISSING ${IdList(Arm.MissingServos)}`, Lit: "alarm", Title: `${Name}: servo${Arm.MissingServos.length > 1 ? "s" : ""} ${IdList(Arm.MissingServos)} did not answer at connect.` }
    : Setup && !Arm.Primary ? { Label, State: "SETUP", Lit: "lamp", Title: `${Setup}. Connect takes the right arm alone until then.` }
    : { Label, State: "OFFLINE", Lit: "off", Title: `${Name}: not connected.${Setup ? ` ${Setup}.` : ""}` };
  if (Arm.HandGuide === "guide") return { Label, State: "GUIDE", Lit: "alarm", Title: `${Name}: hand guiding: it carries its own weight; any fault makes it go limp.` };
  if (Arm.HandGuide === "calibrate") return { Label, State: "CALIB", Lit: "alarm", Title: `${Name}: calibrating hand guiding.` };
  if (Arm.MotionFault || Arm.Acknowledge) return { Label, State: "FAULT", Lit: "alarm", Title: `${Name}: ${Arm.MotionFault || Arm.Acknowledge}.` };
  if (Arm.Moving) return { Label, State: "RUN", Lit: "lamp", Title: `${Name}: moving.` };
  const Hold = HoldBlockOf(Arm);
  return { Label, State: Arm.Torque ? "HOLD" : "COAST", Lit: Arm.Torque ? "go" : Hold ? "lamp" : "off",
    Title: `${Name}: connected on ${Arm.Port || "its port"}, ${Arm.Torque ? "holding" : "coasting"}${Arm.MotionGate ? ". Moves wait: " + Arm.MotionGate : ""}${Setup ? `. ${Setup}` : ""}${Hold && !Arm.Torque ? `. ${Hold}` : ""}.`.replace(/\.\.$/, ".") };
}

/** "Left": the arm's name on a switch or a lamp. */
export function ArmName(Arm: Pick<ArmState, "Arm" | "Label">): string {
  const Short = Arm.Label.replace(/ arm$/i, "") || Arm.Arm;
  return Short.replace(/^./, Letter => Letter.toUpperCase());
}

/** "Left arm needs setup: missing servos 1-3, zero pose, mount", or null once it is ready (the bridge's SetupNeeds). */
export function SetupText(Arm: ArmState): string | null {
  if (Arm.Setup.Ready) return null;
  const Name = Arm.Label.replace(/^./, Letter => Letter.toUpperCase());
  return `${Name} needs setup${Arm.Setup.Needs.length ? `: ${Arm.Setup.Needs.join(", ")}` : ""}`;
}

/**
 * The arm's joints as the Joints panel's sliders take them (lib/robotModel.ts ServoState): its own limits, its readings
 * while connected (its targets otherwise), and a slider's latest drag (Drafts, raw by joint) until the bridge's target
 * catches up. Its angles come from its own slider arcs (trackAngleFromRaw), not the right arm's calibration.
 */
export function ArmServoStates(Arm: ArmState, Drafts: Partial<Record<ArmJoint, number>> = {}) {
  return Object.fromEntries(ArmJoints.map(Joint => {
    const Servo = Arm.Servos[Joint];
    return [Joint, { name: Joint, presentRaw: Arm.Connected ? Servo.PresentRaw : Servo.TargetRaw, targetRaw: Drafts[Joint] ?? Servo.TargetRaw,
      guiAngleRaw: null, min: Servo.Min, max: Servo.Max, arcInverted: Servo.ArcInverted }];
  })) as Record<ArmJoint, { name: ArmJoint; presentRaw: number; targetRaw: number; guiAngleRaw: null; min: number; max: number; arcInverted: boolean }>;
}

/** Which arms the Motion panel's Hold/Coast and Home act on: "both" (the default), or one arm by id. */
export type MotionScope = "both" | string;
/** The arms a Motion button acts on: the right arm ("right": the bridge's primary) and each other arm in scope that is
 * connected (a disconnected one has nothing to hold or home). */
export function ScopeArms(Scope: MotionScope, Primary: string, Arms: Record<string, ArmState> | null): string[] {
  const Others = Object.values(Arms ?? {}).filter(Arm => Arm.Connected).map(Arm => Arm.Arm);
  if (Scope === "both") return [Primary, ...Others];
  return Scope === Primary || Others.includes(Scope) ? [Scope] : [];
}

/** A bridge refusal that only says the other arm is (about to be) moving: worth sending again once it has stopped. */
export function WaitsForOtherArm(Text: string): boolean {
  return /is about to move|One arm moves at a time|could meet the .* which is moving|Wait for the .* to stop|is moving or about to/i.test(Text);
}

/** Whether raw lies on the joint's slider arc (the bridge's _contains_raw). */
export function OnArc(Servo: Pick<ArmServo, "Min" | "Max" | "ArcInverted">, Raw: number): boolean {
  const Span = ((Servo.ArcInverted ? Servo.Min - Servo.Max : Servo.Max - Servo.Min) % 4096 + 4096) % 4096;
  const From = ((Servo.ArcInverted ? Servo.Min - Raw : Raw - Servo.Min) % 4096 + 4096) % 4096;
  return Span > 0 && From <= Span;
}

/**
 * A jog's goal: StepRaw steps from where the joint is, along its slider (Sign +1 toward the arc's max end), stopped at the
 * arc's end; null when it would not move (already at that end, or not on its arc: then Home or a checked move brings it
 * back, as on the right arm). The bridge limits and checks it again.
 */
export function JogTarget(Servo: ArmServo, StepRaw: number, Sign: 1 | -1): number | null {
  if (!OnArc(Servo, Servo.PresentRaw)) return null;
  const Span = ((Servo.ArcInverted ? Servo.Min - Servo.Max : Servo.Max - Servo.Min) % 4096 + 4096) % 4096;
  const Along = ((Servo.ArcInverted ? Servo.Min - Servo.PresentRaw : Servo.PresentRaw - Servo.Min) % 4096 + 4096) % 4096;
  const Next = Math.max(0, Math.min(Span, Along + Sign * Math.abs(StepRaw)));
  if (Next === Along) return null;
  return ((Servo.ArcInverted ? Servo.Min - Next : Servo.Min + Next) % 4096 + 4096) % 4096;
}

/** Why the panel's moves wait, in the bridge's words, or null (the bridge checks the rest when one is sent). */
export function ArmMoveBlock(Arm: ArmState | null): string | null {
  if (!Arm) return "This bridge does not drive a second arm: load the bridge update.";
  if (!Arm.Connected) return `Connect the ${Arm.Label} first.`;
  if (Arm.MotionGate) return Arm.MotionGate;
  if (Arm.SerialLinkDown) return "Its USB serial link is down.";
  return null;
}
