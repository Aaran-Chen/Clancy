import { useEffect, useRef, useState, type ReactNode } from "react";
import { CheckCircle2, CircleAlert, CircleDashed, Target, Undo2, Wrench, X } from "lucide-react";
import {
  ArmJointShort, ArmJoints, ArmName, HoldBlockOf, NonzeroOffsets, RecordZeroPoseBlock, SetupProgress, ZeroConfirmText,
  ZeroOffsetsBlock, type ArmState,
} from "../lib/SecondArm";
import { ArmSide } from "./ArmDeck";
import "./ArmSetupDrawer.css";

/** What the drawer does for the primary (right) arm through the page's own controls: its connect is the page's Connect,
 * its zero pose the page's CAD reference alignment (App's CaptureCadReference). */
export type PrimarySetupControls = {
  OnConnect: () => void;
  OnDisconnect: () => void;
  /** Why the page cannot record the right arm's zero pose now beyond the arm's own state (a bridge without CAD alignment
   * support), or null. */
  RecordBlock: string | null;
  Recording: boolean;
  OnRecord: () => void;
};

type ArmSetupDrawerProps = {
  /** Every arm, in the top bar's order (left first, the right arm last). */
  Arms: ArmState[];
  /** The arm shown. */
  Open: string;
  OnOpen: (Arm: string) => void;
  OnClose: () => void;
  /** The bridge's last answer to one of each arm's commands (the right arm's is the page status). */
  Replies: Record<string, { Ok: boolean; Text: string } | undefined>;
  /** Sends a command for that arm (App: the right arm's without "arm", the others' with it); false when it was not sent. */
  Send: (Arm: string, Message: Record<string, unknown>) => boolean;
  Primary: PrimarySetupControls;
  /** The 3D view's CAD zero pose, to pose an arm against before recording its zero pose. */
  Reference: { Active: boolean; OnToggle: () => void };
};

type StepState = boolean | null;
const StepMark = ({ Ok }: { Ok: StepState }) => Ok === true ? <CheckCircle2 size={13} aria-hidden="true" />
  : Ok === false ? <CircleAlert size={13} aria-hidden="true" /> : <CircleDashed size={13} aria-hidden="true" />;
const Sentence = (Text: string) => Text ? Text[0].toUpperCase() + Text.slice(1) : Text;
const StepWord = (Ok: StepState) => Ok === true ? "Done" : Ok === false ? "Needed" : "Not known";

/** Why a button is off, beside it: every step stays on screen, and says what it waits for. */
const Why = ({ Text, Id }: { Text: string | null; Id?: string }) => Text ? <p className="arm-setup-why" id={Id}>{Text}</p> : null;

/** Settings, Calibration, with two arms: where each arm's setup went (Arm setup), its progress, and a button to it. */
export function ArmSetupLinks({ Arms, OnOpen }: { Arms: ArmState[]; OnOpen: (Arm: string) => void }) {
  return (
    <div className="settings-calibration-item" data-arm-setup-links="true">
      <div className="settings-calibration-title"><Wrench size={14} aria-hidden="true" /><strong>Arm setup</strong></div>
      <p className="settings-note">Each arm's connection, servos, servo offsets, zero pose (the right arm's CAD reference alignment), mount and
        Home, in one place. Its card in the top bar opens it too (the wrench).</p>
      <div className="button-grid">
        {Arms.map(Arm => {
          const Progress = SetupProgress(Arm);
          return (
            <button key={Arm.Arm} type="button" className="action-button" data-arm-side={ArmSide(Arm)} onClick={() => OnOpen(Arm.Arm)}
              data-tip={`Opens the ${Arm.Label}'s setup: ${Progress.Done} of ${Progress.Total} checks pass.`}>
              <Wrench size={14} aria-hidden="true" />{ArmName(Arm)} arm setup ({Progress.Done}/{Progress.Total})
            </button>
          );
        })}
      </div>
    </div>
  );
}

/**
 * Arm setup: one drawer, the same steps for each arm (Connection, Servos, Servo offsets, Zero pose, Mount, Home), opened
 * from an arm's card in the top bar (its wrench), its attention line, or Settings. Every step is always shown, with why
 * its button is off when it is. Nothing here moves an arm: connecting holds it where it stands, zeroing and recording
 * read and write registers with torque off, and the bridge checks every step again.
 */
export default function ArmSetupDrawer({ Arms, Open, OnOpen, OnClose, Replies, Send, Primary, Reference }: ArmSetupDrawerProps) {
  const Arm = Arms.find(Each => Each.Arm === Open) ?? Arms[0];
  const PanelRef = useRef<HTMLElement>(null);
  const CloseRef = useRef<HTMLButtonElement>(null);
  const CloseLatest = useRef(OnClose); CloseLatest.current = OnClose;
  const [Typed, SetTyped] = useState("");
  const [Posed, SetPosed] = useState(false);
  const [MountChecked, SetMountChecked] = useState(false);
  // Another arm: nothing typed or ticked for one carries over to it.
  useEffect(() => { SetTyped(""); SetPosed(false); SetMountChecked(false); }, [Arm?.Arm]);
  useEffect(() => {
    const PreviousFocus = document.activeElement as HTMLElement | null;
    const Panel = PanelRef.current;
    CloseRef.current?.focus();
    const Escape = (Event: KeyboardEvent) => { if (Event.key === "Escape") CloseLatest.current(); };
    window.addEventListener("keydown", Escape);
    return () => {
      window.removeEventListener("keydown", Escape);
      if (document.activeElement === document.body || Panel?.contains(document.activeElement)) PreviousFocus?.focus();
    };
  }, []);
  if (!Arm) return null;
  const Name = ArmName(Arm), Lower = Name.toLowerCase(), Label = Arm.Label, Side = ArmSide(Arm);
  const SendHere = (Message: Record<string, unknown>) => Send(Arm.Arm, Message);
  const Reply = Replies[Arm.Arm];
  const Fault = Arm.Trip?.Reason || Arm.MotionFault;
  const Progress = SetupProgress(Arm);
  const Checks = Arm.Checks;
  const Nonzero = NonzeroOffsets(Arm.Offsets);
  const HoldBlock = Arm.Connected ? HoldBlockOf(Arm) : `Connect the ${Label} first.`;
  const ZeroBlock = ZeroOffsetsBlock(Arm);
  const Confirm = ZeroConfirmText(Arm);
  const ConfirmOk = Typed.trim() === Confirm;
  const RecordBlock = RecordZeroPoseBlock(Arm, Posed) ?? (Arm.Primary ? Primary.RecordBlock : null);
  const HomeBlock = !Arm.Connected ? `Connect the ${Label} first.` : Arm.Moving ? "Wait until it stops moving." : null;
  const StatusText = Arm.Connected
    ? `Connected on ${Arm.Port || "its port"}, ${Arm.HandGuide === "guide" ? "hand guiding" : Arm.HandGuide === "calibrate" ? "calibrating hand guiding" : Arm.Torque ? "holding" : "coasting"}`
    : "Not connected";
  const ExtraStatus = Arm.Status && !/^(connected on|.* not connected$|not connected$)/i.test(Arm.Status) ? `. ${Arm.Status}` : "";
  const Steps: { Key: string; Title: string; Ok: StepState }[] = [
    { Key: "connection", Title: "Connection", Ok: Arm.Connected ? true : null },
    { Key: "servos", Title: "Servos", Ok: Checks.Servos.Ok },
    { Key: "offsets", Title: "Servo offsets", Ok: Checks.Offsets.Ok },
    { Key: "zero-pose", Title: "Zero pose", Ok: Checks.ZeroPose.Ok },
    { Key: "mount", Title: "Mount", Ok: Checks.Mount.Ok },
    { Key: "home", Title: "Home", Ok: Arm.HomeSaved },
  ];
  const Step = (Index: number, Body: ReactNode) => {
    const Each = Steps[Index];
    return (
      <li className="arm-setup-step" data-step={Each.Key} data-ok={String(Each.Ok)} role="group" aria-label={`${Name} arm: ${Each.Title}`}>
        <h3><span className="arm-setup-step-number">{Index + 1}</span>{Each.Title}
          <span className="arm-setup-step-state" data-ok={String(Each.Ok)}><StepMark Ok={Each.Ok} />{StepWord(Each.Ok)}</span></h3>
        {Body}
      </li>
    );
  };
  return (
    <aside ref={PanelRef} className="arm-setup-drawer" role="dialog" aria-modal="false" aria-labelledby="arm-setup-title" data-arm-side={Side}
      data-focus={Reference.Active ? "zero-pose" : undefined}>
      <div className="arm-setup-heading">
        <Wrench size={16} aria-hidden="true" /><h2 id="arm-setup-title">Arm setup</h2>
        <div className="arm-setup-tabs" role="tablist" aria-label="Arm to set up">
          {Arms.map(Each => {
            const Mine = SetupProgress(Each);
            return (
              <button key={Each.Arm} type="button" role="tab" id={`arm-setup-tab-${Each.Arm}`} aria-controls="arm-setup-body"
                aria-selected={Each.Arm === Arm.Arm} data-arm-side={ArmSide(Each)} onClick={() => OnOpen(Each.Arm)}
                aria-label={`${ArmName(Each)} arm, setup ${Mine.Done} of ${Mine.Total}`}>
                <b>{ArmName(Each).toUpperCase()}</b><em>{Mine.Done}/{Mine.Total}</em>
              </button>
            );
          })}
        </div>
        <button ref={CloseRef} type="button" className="arm-setup-close" aria-label="Close arm setup" data-tip="Closes Arm setup. Nothing is undone." onClick={OnClose}><X size={18} /></button>
      </div>
      <div className="arm-setup-body" id="arm-setup-body" role="tabpanel" aria-labelledby={`arm-setup-tab-${Arm.Arm}`}
        data-arm-setup={Arm.Arm} data-arm-side={Side} data-ready={Arm.Setup.Ready}>
        <div className="arm-setup-summary">
          <p role="status" aria-label={`${Label} status`}><b>{Name.toUpperCase()} ARM</b>{StatusText}{ExtraStatus}</p>
          <p className="arm-setup-progress">{Progress.Done} of {Progress.Total} setup checks pass.{" "}
            {Arm.Primary ? "Every command without an arm named goes to this arm."
              : Arm.Setup.Ready ? `Connect takes the ${Label} along with the right arm.`
              : `Until they all pass, Connect takes the right arm alone and the ${Label} connects only from here.`}</p>
          {Reply && !Reply.Ok && <p className="arm-setup-alert" role="alert">{Reply.Text}</p>}
          {Fault && <p className="arm-setup-alert">{Fault}</p>}
          {Arm.Acknowledge && <p className="arm-setup-alert">Clear fault to move again: {Arm.Acknowledge}</p>}
        </div>
        <ol className="arm-setup-steps">
          {Step(0, <>
            <p>{Arm.Primary
              ? "The page's Connect connects the right arm on its saved port, then each other arm whose setup is done. Disconnect here disconnects both arms (each then waits for a Connect click)."
              : `Connects the ${Label} on its own adapter (found by its USB serial) and surveys its servos. They hold where they are; nothing moves.`}</p>
            <div className="arm-setup-buttons">
              <button type="button" className="action-button"
                onClick={() => Arm.Primary ? (Arm.Connected ? Primary.OnDisconnect() : Primary.OnConnect())
                  : SendHere(Arm.Connected ? { type: "disconnect" } : { type: "connect", explicit: true })}
                data-tip={Arm.Connected ? `Disconnects ${Arm.Primary ? "both arms" : `the ${Label}`}: torque goes off and ${Arm.Primary ? "they drop" : "it drops"}. Support ${Arm.Primary ? "them" : "it"} first.`
                  : Arm.Primary ? "Connects the right arm, then the other arms that are set up." : `Connects the ${Label} and surveys its servos. They then hold where they are.`}>
                {Arm.Connected ? (Arm.Primary ? "Disconnect both arms" : `Disconnect ${Lower} arm`) : (Arm.Primary ? "Connect arms" : `Connect ${Lower} arm`)}
              </button>
              <button type="button" className="action-button" disabled={Arm.Torque ? !Arm.Connected : Boolean(HoldBlock)}
                aria-label={`${Arm.Torque ? "Coast" : "Hold"} ${Lower} arm`} aria-describedby={!Arm.Torque && HoldBlock ? "arm-setup-hold-why" : undefined}
                onClick={() => SendHere({ type: "toggle_torque", enable: !Arm.Torque })}
                data-tip={Arm.Torque ? `Torque off on every joint of the ${Label}, so it can be posed by hand. Unsupported, it drops: hold it first.`
                  : HoldBlock ?? `Torque on: every joint of the ${Label} holds where it is.`}>
                {Arm.Torque ? "Coast" : "Hold"} ({Lower})
              </button>
              {Arm.Acknowledge && !Arm.Primary && <button type="button" className="action-button" onClick={() => SendHere({ type: "clear_fault" })}>Clear fault ({Lower})</button>}
            </div>
            {!Arm.Torque && <Why Id="arm-setup-hold-why" Text={HoldBlock} />}
          </>)}
          {Step(1, <>
            <p>{Sentence(Checks.Servos.Text) || "Surveyed at connect."}</p>
            {Arm.MissingServos.length > 0 && <p className="arm-setup-alert">Missing at its last connect: ID {Arm.MissingServos.join(", ")}. Check their cables and power.</p>}
            {Checks.Servos.Ok === null && <Why Text={Arm.Connected ? "Read again at its next clean connect." : `Connect the ${Label} to survey them.`} />}
          </>)}
          {Step(2, <>
            <p>Position Correction (register 31) shifts what a servo reports in position mode. Hold's sag corrections switch a joint to
              velocity mode, which ignores it, so a joint with a nonzero offset jumps by it: Hold stays off for this arm until all six read 0.</p>
            <table className="arm-setup-offsets" aria-label={`${Name} arm servo offsets`}>
              <thead><tr>{ArmJoints.map(Joint => <th key={Joint} scope="col">{ArmJointShort[Joint]}</th>)}</tr></thead>
              <tbody><tr>{ArmJoints.map(Joint => {
                const Value = Arm.Connected ? Arm.Offsets?.[Joint] ?? null : null;
                return <td key={Joint} data-joint={Joint} data-nonzero={Value !== null && Value !== 0}>{Value === null ? "—" : Value}</td>;
              })}</tr></tbody>
            </table>
            <p className="arm-setup-note">{Sentence(Checks.Offsets.Text)}</p>
            <div className="arm-setup-zero" role="group" aria-label={`Zero the ${Label}'s servo offsets`} data-needed={Boolean(Nonzero)}>
              <strong>Zero the offsets</strong>
              {Checks.Offsets.Ok !== true && <ol>
                <li>Support the arm by hand and press Coast (step 1).</li>
                <li>Type <code>{Confirm}</code> below and press Zero servo offsets. The bridge first saves the old values to a backup file in this
                  arm's folder (ServoOffsetZeroingBackup-{Arm.Arm}-<i>time</i>.json), then writes 0 to each servo that is not 0 with torque off,
                  reads each back, and shifts its saved Home and joint limits by the same counts. Nothing moves.</li>
                <li><b>Then record its zero pose again (step 4).</b> The one recorded before is wrong once the offsets are 0.</li>
              </ol>}
              <label className="arm-setup-type">
                <span>Type {Confirm} to confirm</span>
                <input type="text" value={Typed} onChange={Event => SetTyped(Event.target.value)} placeholder={Confirm} autoComplete="off" spellCheck={false}
                  aria-label={`Type ${Confirm} to confirm`} disabled={Boolean(ZeroBlock)} />
              </label>
              <div className="arm-setup-buttons">
                <button type="button" className={`action-button${!ZeroBlock && ConfirmOk ? " danger" : ""}`} disabled={Boolean(ZeroBlock) || !ConfirmOk}
                  onClick={() => { if (SendHere({ type: "zero_servo_offsets", confirm: Typed.trim() })) SetTyped(""); }}
                  data-tip={`Backs up, then writes 0 to the ${Label}'s nonzero servo offsets (EEPROM, torque off). Record its zero pose again after.`}>
                  Zero servo offsets ({Lower})
                </button>
              </div>
              <Why Text={ZeroBlock ?? (ConfirmOk ? null : `Type ${Confirm} exactly to enable it.`)} />
            </div>
          </>)}
          {Step(3, <>
            <p>{Sentence(Checks.ZeroPose.Text)}. {Arm.Primary ? "The right arm's zero pose is the page's CAD reference alignment." : "Its own file, beside its Home."}{" "}
              Support the arm, press Coast and pose every joint, the wrist roll and the gripper as the CAD reference pose, then record. Recording reads the encoders; nothing moves.</p>
            {Arm.ZeroPoseStale && <p className="arm-setup-alert">Its offsets were zeroed after this zero pose was recorded: record it again.</p>}
            <div className="arm-setup-buttons">
              <button type="button" className="action-button" aria-pressed={Reference.Active} onClick={Reference.OnToggle}
                data-tip={Reference.Active ? "Shows the live arms in the 3D view again." : "Shows the CAD zero pose in the 3D view, to pose the arm against."}>
                {Reference.Active ? <Undo2 size={15} aria-hidden="true" /> : <Target size={15} aria-hidden="true" />}
                {Reference.Active ? "Return to live pose" : "Show the CAD zero pose"}</button>
            </div>
            <label className="arm-setup-confirm"><input type="checkbox" checked={Posed} onChange={Event => SetPosed(Event.target.checked)} /> Posed as the CAD reference</label>
            <div className="arm-setup-buttons">
              <button type="button" className={`action-button${RecordBlock ? "" : " primary"}`} disabled={Boolean(RecordBlock) || (Arm.Primary && Primary.Recording)}
                aria-label={`Record ${Lower} arm zero pose`}
                onClick={() => {
                  if (Arm.Primary) { Primary.OnRecord(); SetPosed(false); return; }
                  if (SendHere({ type: "capture_cad_reference", confirmed: true })) SetPosed(false);
                }}
                data-tip={`Reads every joint of the ${Label} and saves it as its zero pose. Nothing moves.`}>
                {Arm.Primary && Primary.Recording ? "Recording..." : "Record zero pose"}
              </button>
            </div>
            <Why Text={RecordBlock} />
          </>)}
          {Step(4, Arm.Primary ? <p>{Sentence(Checks.Mount.Text)}. The collision model is built around it, so there is nothing to confirm.</p> : <>
            <p>{Sentence(Checks.Mount.Text)}. Its collision checks (the basket, the body, the right arm) assume it stands on the cart's {Arm.Mount || "?"} mount,
              the mirror image of the right arm's. Nothing moves it until that is confirmed.</p>
            {!Arm.MountVerified && <>
              <label className="arm-setup-confirm"><input type="checkbox" checked={MountChecked} onChange={Event => SetMountChecked(Event.target.checked)} /> I checked where it is mounted</label>
              <div className="arm-setup-buttons">
                <button type="button" className="action-button" disabled={!MountChecked}
                  onClick={() => { if (SendHere({ type: "confirm_mount", confirmed: true })) SetMountChecked(false); }}
                  data-tip="Records that this arm stands on its CAD mount (its own Mount.json). Nothing moves.">Confirm mount</button>
              </div>
              <Why Text={MountChecked ? null : "Tick that you checked where it is mounted first."} />
            </>}
            {Arm.MountTouch && Arm.MountVerified && <div className="arm-setup-touch" role="group" aria-label={`${Name} arm touch calibration`}
              data-touch-ok={Arm.MountTouch.Problem === null}>
              <strong>Touch calibration (the bottle demo){Arm.MountTouch.Problem === null ? ": saved and current" : ""}</strong>
              <p>Where this arm really stands beside the right arm, to the millimetre the bottle demo needs. Press Coast on both arms, hold the two
                gripper tips together (the fixed, taped fingers' pads touching) and press Record touch, at 4 or more places spread over the space in
                front of the cart (6 cm or more apart, high and low), then Save. Recording reads both arms' encoders; nothing moves.</p>
              <p className="arm-setup-note" role="status" aria-label={`${Label} touch calibration status`}>
                {`${Arm.MountTouch.Count} touch${Arm.MountTouch.Count === 1 ? "" : "es"}`}
                {Arm.MountTouch.Fit && (Arm.MountTouch.Fit.Problem
                  ? `: ${Arm.MountTouch.Fit.Problem}`
                  : `: they agree to ${Arm.MountTouch.Fit.RmsCm?.toFixed(2)} cm rms; the mount sits ${Math.hypot(...(Arm.MountTouch.Fit.OffsetCm ?? [0])).toFixed(1)} cm and ${Arm.MountTouch.Fit.YawDeg?.toFixed(1)} deg from its CAD place`)}
                {Arm.MountTouch.Saved ? `. Saved ${Arm.MountTouch.Saved.At} (${Arm.MountTouch.Saved.Count} touches, ${Arm.MountTouch.Saved.RmsCm?.toFixed(2)} cm rms)` : ". None saved yet"}
                {Arm.MountTouch.Problem && Arm.MountTouch.Saved ? `. ${Arm.MountTouch.Problem}` : ""}</p>
              <div className="arm-setup-buttons">
                <button type="button" className="action-button" disabled={!Arm.Connected} onClick={() => SendHere({ type: "mount_touch", action: "record" })}
                  data-tip="Reads both arms' joints now and keeps where their tips are as one touch. Both arms must be connected and still. Nothing moves.">Record touch</button>
                <button type="button" className="action-button" disabled={Arm.MountTouch.Count === 0} onClick={() => SendHere({ type: "mount_touch", action: "undo" })}
                  data-tip="Forgets the last touch.">Undo touch</button>
                <button type="button" className="action-button" disabled={Arm.MountTouch.Count === 0} onClick={() => SendHere({ type: "mount_touch", action: "clear" })}
                  data-tip="Forgets every touch (the saved calibration stays until a new one is saved).">Clear touches</button>
                <button type="button" className={`action-button${Arm.MountTouch.Fit?.Ok ? " primary" : ""}`} disabled={!Arm.MountTouch.Fit?.Ok}
                  onClick={() => SendHere({ type: "mount_touch", action: "save" })}
                  data-tip="Saves the fit (its own MountFit.json), with both arms' zero poses: recording either again makes it stale.">Save touch calibration</button>
              </div>
              <Why Text={!Arm.Connected ? `Connect the ${Label} to record touches.` : null} />
            </div>}
          </>)}
          {Step(5, <>
            <p>{Arm.HomeSaved ? "Saved." : "Not saved: Home needs it, Connect does not."} Set Home saves where every joint is now as this arm's Home (its own file). Nothing moves.</p>
            <div className="arm-setup-buttons">
              <button type="button" className="action-button" disabled={Boolean(HomeBlock)} onClick={() => SendHere({ type: "set_home" })}
                aria-label={`Set Home for the ${Label}`} data-tip={`Saves where every joint of the ${Label} is now as its Home. Refused while it moves.`}>
                Set Home ({Lower})
              </button>
            </div>
            <Why Text={HomeBlock} />
          </>)}
        </ol>
      </div>
    </aside>
  );
}
