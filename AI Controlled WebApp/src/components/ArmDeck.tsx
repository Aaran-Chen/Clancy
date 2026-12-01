import { Wrench } from "lucide-react";
import { ArmLamp, ArmName, HoldBlockOf, SetupProgress, type ArmScope, type ArmState } from "../lib/SecondArm";
import "./ArmDeck.css";

/** The side an arm stands on (its mount), for its colour: Left orange, Right cyan. */
export const ArmSide = (Arm: Pick<ArmState, "Mount" | "Arm">): "Left" | "Right" =>
  (Arm.Mount || (Arm.Arm === "left" ? "Left" : "Right")) === "Left" ? "Left" : "Right";

type ArmDeckProps = {
  /** Every arm, left first (ArmDeck sorts them by mount). */
  Arms: ArmState[];
  Scope: ArmScope;
  OnScope: (Scope: ArmScope) => void;
  OnSetup: (Arm: string) => void;
};

/**
 * The top bar's arm selector (2026-11-18, .claude/TwoArmUi.md): a card per arm (its name in its colour, its state, its
 * port, its setup progress) with BOTH between them. The choice is which arm the page's controls act on: the Joints,
 * Current position, Target and Motion panels follow it and say so in their headings (ArmScopeChip). Each card's wrench
 * opens that arm's setup (ArmSetupDrawer). Nothing here sends a command.
 */
export default function ArmDeck({ Arms, Scope, OnScope, OnSetup }: ArmDeckProps) {
  const Sorted = [...Arms].sort((A, B) => (ArmSide(A) === "Left" ? 0 : 1) - (ArmSide(B) === "Left" ? 0 : 1));
  const Card = (Arm: ArmState) => {
    const Lamp = ArmLamp(Arm), Progress = SetupProgress(Arm), Name = ArmName(Arm), Side = ArmSide(Arm);
    const Selected = Scope === "both" || Scope === Arm.Arm;
    const Hold = HoldBlockOf(Arm);
    const Pending = Progress.Marks.filter(Mark => Mark.Ok !== true).map(Mark => `${Mark.Title.toLowerCase()}: ${Mark.Text}`);
    return (
      <div className="arm-card" key={Arm.Arm} data-arm={Arm.Arm} data-arm-side={Side} data-selected={Selected} data-lit={Lamp.Lit}>
        <button type="button" role="radio" className="arm-card-select" aria-checked={Scope === Arm.Arm} aria-label={`${Name} arm`}
          data-tip={`${Lamp.Title} Click to point the Joints, Current position, Target and Motion panels at the ${Arm.Label} only.`
            + (Pending.length ? ` Setup ${Progress.Done}/${Progress.Total}: ${Pending.join("; ")}.` : " Setup done.")
            + (Hold && Arm.Connected ? ` ${Hold}` : "")}
          onClick={() => OnScope(Arm.Arm)}>
          <span className="arm-card-line"><b>{Name.toUpperCase()}</b><small className="arm-card-state" data-lit={Lamp.Lit}>{Lamp.State}</small></span>
          <span className="arm-card-line arm-card-detail">
            <span className="arm-card-port">{Arm.Connected ? Arm.Port || "connected" : "no link"}</span>
            <span className="arm-card-marks" aria-label={`Setup ${Progress.Done} of ${Progress.Total}`}>
              {Progress.Marks.map(Mark => <i key={Mark.Key} data-ok={Mark.Ok === null ? "unknown" : String(Mark.Ok)} />)}
              <em>{Progress.Done}/{Progress.Total}</em>
            </span>
          </span>
        </button>
        <button type="button" className="arm-card-setup" aria-label={`Open the ${Arm.Label} setup`}
          data-tip={`Opens the ${Arm.Label}'s setup: connection, servos, servo offsets, zero pose, mount and Home.`}
          onClick={() => OnSetup(Arm.Arm)}><Wrench size={13} aria-hidden="true" /></button>
      </div>
    );
  };
  return (
    <div className="arm-deck" role="radiogroup" aria-label="Arm">
      {Sorted.length > 0 && Card(Sorted[0])}
      <button type="button" role="radio" className="arm-deck-both" aria-checked={Scope === "both"} aria-label="Both arms"
        data-tip="Points the Motion panel's Hold/Coast and Home at both arms. Joints shows one arm at a time (the last one picked); Target is the right arm's. Stop and hold and the emergency stop always act on every arm."
        onClick={() => OnScope("both")}>BOTH</button>
      {Sorted.slice(1).map(Card)}
    </div>
  );
}

/**
 * Which arm a panel shows or acts on, in its heading: "LEFT ARM", "RIGHT ARM" or "BOTH ARMS", in the arm's colour. Tip
 * says why when the panel differs from the selector (Note).
 */
export function ArmScopeChip({ Arms, Note }: { Arms: Pick<ArmState, "Arm" | "Label" | "Mount">[]; Note?: string }) {
  const Both = Arms.length > 1;
  const Side = Both ? "Both" : Arms[0] ? ArmSide(Arms[0]) : "Right";
  const Text = Both ? "BOTH ARMS" : `${Arms[0] ? ArmName(Arms[0]).toUpperCase() : "RIGHT"} ARM`;
  return <span className="arm-scope-chip" data-arm-side={Side} data-tip={Note ?? (Both ? "This panel acts on both arms (the top bar's arm selector)."
    : `This panel shows and acts on the ${Arms[0]?.Label ?? "right arm"} (the top bar's arm selector).`)}>{Text}</span>;
}
