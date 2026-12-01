import { useEffect, useRef, type ReactNode } from "react";
import { Camera, CheckCircle2, CircleDashed, Settings2, Target, Undo2, X } from "lucide-react";
import { CadJointOffsetRangeDeg, CadOffsetJoints, DefaultViewSettings, type ViewSettings } from "../lib/ViewSettings";
import { DefaultGraspGapCm, GraspGapRange } from "../lib/GraspGap";
import { NormalizeWristPreset, WristPresetChoices } from "../lib/WristPreset";
import { GripStrengthChoices, NormalizeGripStrength, type GripStrengthSetting } from "../lib/GripStrength";
import type { WristPresetSetting } from "../lib/GraspPlan";
import { AutoCompactPercents, NormalizeAutoCompact, RecommendedCompactPercent, type AutoCompactChoice } from "../lib/AiContext";
import TrainingDataSettings, { AiFrameworkSettings } from "./TrainingDataSettings";
import type { SkillsState } from "../lib/Skills";
import "./SettingsPanel.css";

// GraspGapCm: the grasp gap at the fixed finger (lib/GraspGap.ts), not a display preference: Reset display settings keeps it.
type SettingsPanelProps = { Settings: ViewSettings; CameraLocked?: boolean; OnChange: (Patch: Partial<ViewSettings>) => void; OnClose: () => void;
  CameraStatus: string; DepthCameraStatus?: string; OnReconnectCamera: () => void; OnCalibrate: () => void; OnPopoutCamera?: () => void;
  GraspGapCm?: number; OnGraspGapChange?: (Cm: number) => void; WristPreset?: WristPresetSetting; OnWristPresetChange?: (Value: WristPresetSetting) => void;
  GripStrength?: GripStrengthSetting; OnGripStrengthChange?: (Value: GripStrengthSetting) => void;
  AutoCompact?: AutoCompactChoice; AutoCompactWindow?: number; OnAutoCompactChange?: (Choice: AutoCompactChoice) => void;
  OnForgetRemotePassword?: () => void; CadReference?: CadReferenceControls;
  // The bridge's address: Settings then shows the AI framework choice and the training-data recorder (TrainingDataSettings).
  TrainingDataApiUrl?: string;
  /** Qwen + Skills (lib/Skills.ts): the bridge's skill state and the sign-off's command, for the AI framework choice. */
  Skills?: SkillsState | null; OnSkillCommand?: (Message: Record<string, unknown>) => boolean;
  /** Two arms: where each arm's setup is (components/ArmSetupDrawer.tsx ArmSetupLinks), in Calibration. */
  ArmSetup?: ReactNode;
  /** Advanced: a serial port for the right arm's Connect instead of its adapter found by USB serial ("" automatic). The
   * top bar has no port picker since 2026-11-18; the bridge still refuses a port that is another arm's. */
  PortOverride?: PortOverrideControls };
export type PortOverrideControls = { Ports: { Port: string; Label: string }[]; Value: string; OnChange: (Port: string) => void; OnRefresh: () => void };
/** CAD reference alignment, in Calibration: the 3D view shows the CAD zero pose while Active, for the real arm to be matched
 * to; Record reads the encoders (App's CaptureCadReference) and, when it succeeds, leaves the mode. */
export type CadReferenceControls = { Active: boolean; Recorded: boolean; CanRecord: boolean; Recording: boolean;
  OnToggle: () => void; OnRecord: () => void };
type ToggleKey = { [Key in keyof ViewSettings]: ViewSettings[Key] extends boolean ? Key : never }[keyof ViewSettings];
type RangeKey = { [Key in keyof ViewSettings]: ViewSettings[Key] extends number ? Key : never }[keyof ViewSettings];

export default function SettingsPanel({ Settings, CameraLocked, OnChange, OnClose, CameraStatus, DepthCameraStatus, OnReconnectCamera, OnCalibrate, OnPopoutCamera,
  GraspGapCm, OnGraspGapChange, WristPreset, OnWristPresetChange, GripStrength, OnGripStrengthChange, AutoCompact, AutoCompactWindow, OnAutoCompactChange, OnForgetRemotePassword, CadReference,
  TrainingDataApiUrl, Skills, OnSkillCommand, ArmSetup, PortOverride }: SettingsPanelProps) {
  const PanelRef = useRef<HTMLElement>(null);
  const CloseRef = useRef<HTMLButtonElement>(null);
  const CloseLatest = useRef(OnClose); CloseLatest.current = OnClose;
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
  const Toggle = (Key: ToggleKey, Label: string, Detail?: string, Disabled = false) => (
    <label className="settings-toggle"><span>{Label}{Detail && <small>{Detail}</small>}</span>
      <input type="checkbox" aria-label={Label} checked={Settings[Key]} disabled={Disabled} onChange={Event => OnChange({ [Key]: Event.currentTarget.checked })} />
    </label>
  );
  const Range = (Key: RangeKey, Label: string, Min: number, Max: number, Step: number, Unit: string, Disabled = false) => (
    <label className="settings-range"><span>{Label}<output>{Settings[Key]}{Unit}</output></span>
      <input type="range" min={Min} max={Max} step={Step} value={Settings[Key]} aria-label={Label} disabled={Disabled}
        onChange={Event => OnChange({ [Key]: Number(Event.currentTarget.value) })} />
    </label>
  );
  return (
    // While CAD reference alignment is on, the panel narrows to Calibration alone, so the 3D view's reference pose shows beside it.
    <aside ref={PanelRef} id="dashboard-settings" className="settings-panel" role="dialog" aria-modal="false" aria-labelledby="settings-title"
      data-focus={CadReference?.Active ? "calibration" : undefined}>
      <div className="settings-heading"><Settings2 size={18} /><h2 id="settings-title">Settings</h2>
        <button ref={CloseRef} type="button" aria-label="Close settings" data-tip="Closes settings. Your choices are already saved in this browser." onClick={OnClose}><X size={18} /></button>
      </div>
      <div className="settings-content">
        <p className="settings-intro">Display preferences are saved in this browser.</p>
        <fieldset className="settings-calibration"><legend>Calibration</legend>
          <div className="settings-calibration-item">
            <div className="settings-calibration-title"><Camera size={14} aria-hidden="true" /><strong>Camera</strong></div>
            <p className="settings-note">Maps camera pixels to table positions, so the AI can measure where objects are. Recalibrate after moving a camera.</p>
            <div className="button-grid">
              <button type="button" className="action-button" data-tip="Closes settings and opens camera calibration, which maps camera pixels to table positions for the AI." onClick={OnCalibrate}>Calibrate camera</button>
            </div>
          </div>
          {CadReference && <div className="settings-calibration-item" data-active={CadReference.Active}>
            <div className="settings-calibration-title"><Target size={14} aria-hidden="true" /><strong>CAD reference alignment{ArmSetup ? " (right arm)" : ""}</strong>
              <span className="settings-calibration-state" data-recorded={CadReference.Recorded}>
                {CadReference.Recorded ? <CheckCircle2 size={12} aria-hidden="true" /> : <CircleDashed size={12} aria-hidden="true" />}
                {CadReference.Recorded ? "Recorded" : "Not recorded"}</span></div>
            <p className="settings-note">Lines the 3D model's joints up with the real arm's encoders. While it is on, the 3D view shows the CAD zero pose instead of the live arm.</p>
            <div className="button-grid">
              <button type="button" className="action-button" aria-pressed={CadReference.Active} onClick={CadReference.OnToggle}
                data-tip={CadReference.Active ? "Leaves CAD reference alignment and shows the live arm in the 3D view again. Nothing is recorded."
                  : "Shows the CAD zero pose in the 3D view, so you can match the real arm to it and record the alignment."}>
                {CadReference.Active ? <Undo2 size={15} aria-hidden="true" /> : <Target size={15} aria-hidden="true" />}
                {CadReference.Active ? "Return to live pose" : "CAD reference alignment"}</button>
            </div>
            {CadReference.Active && <div className="settings-calibration-steps" role="group" aria-label="Match this reference pose">
              <strong>Match this reference pose</strong>
              <p>This is the original CAD zero pose. With the arm supported and torque off, align every joint, wrist rotation, and gripper to this model. Recording reads the encoders without moving the arm.</p>
              <div className="button-grid">
                <button type="button" className={`action-button${CadReference.CanRecord ? " primary" : ""}`} disabled={!CadReference.CanRecord || CadReference.Recording} onClick={CadReference.OnRecord}
                  data-tip="Reads the joint encoders, without moving the arm, and records them as the CAD zero pose. Then the 3D view shows the live arm again.">
                  <Target size={15} aria-hidden="true" />{CadReference.Recording ? "Recording..." : "I've matched this pose, record alignment"}</button>
              </div>
              {!CadReference.CanRecord && <p className="settings-note" role="status">Connect the arm and switch to Coast to record.</p>}
              <p className="settings-note">Workspace position and camera calibration still need a physical check after alignment.</p>
              <p className="settings-note">The other settings come back when you return to the live pose.</p>
            </div>}
          </div>}
          {ArmSetup}
        </fieldset>
        <fieldset><legend>Coordinate graph</legend>
          {Toggle("ShowGraph", "Show graph", "Axes and floor grid")}
          <label className="settings-select"><span>Coordinate labels</span>
            <select aria-label="Coordinate labels" value={Settings.CoordinateLabels} disabled={!Settings.ShowGraph} onChange={Event => OnChange({ CoordinateLabels: Event.currentTarget.value as ViewSettings["CoordinateLabels"] })}>
              <option value="Hidden">Hidden</option><option value="PositiveY">Positive Y only</option><option value="All">X, Y and Z</option>
            </select>
          </label>
          {Range("AxisWidth", "Axis line thickness", 1, 6, .5, " px", !Settings.ShowGraph)}
          {Toggle("ShowOrigin", "Show origin point", undefined, !Settings.ShowGraph)}
          {Toggle("ShowGrid", "Show floor grid", undefined, !Settings.ShowGraph)}
          {Range("GridOpacity", "Grid opacity", .1, .8, .05, "", !Settings.ShowGraph || !Settings.ShowGrid)}
          <p className="settings-note">Red X, green Y, blue Z. Positive Y faces the front of the robot.</p>
        </fieldset>
        <fieldset><legend>Robot and target</legend>
          {Toggle("ShowBody", "Show robot body and basket")}
          {Toggle("ShowParkedArm", "Show inactive arm")}
          {Toggle("ShowPosePreview", "Show target pose preview")}
          {Toggle("ShowJointMarkers", "Show joint handles", "Click a joint on the live or target arm")}
          {Toggle("ScanLines", "Scan lines", "Subtle texture on the AI portrait and backdrop; camera and workspace stay clear")}
          {Toggle("ShowApproachRay", "Show approach ray")}
          {Toggle("ShowAngleGuide", "Show acceptable-angle indicator", "The green arc around the target")}
          <p className="settings-note">Visibility changes only the view. Basket avoidance stays active.</p>
        </fieldset>
        <fieldset><legend>3D view joint offsets</legend>
          {CadOffsetJoints.map(Name => {
            const Label = `${Name.replace("_", " ").replace(/^./, Letter => Letter.toUpperCase())} offset`;
            const Deg = Settings.CadJointOffsets?.[Name] ?? 0;
            return <label key={Name} className="settings-range"><span>{Label}<output>{Deg > 0 ? "+" : ""}{Deg.toFixed(1)}°</output></span>
              <input type="range" min={-CadJointOffsetRangeDeg} max={CadJointOffsetRangeDeg} step={.5} value={Deg} aria-label={Label}
                onChange={Event => OnChange({ CadJointOffsets: { ...DefaultViewSettings.CadJointOffsets, ...Settings.CadJointOffsets, [Name]: Number(Event.currentTarget.value) } })} />
            </label>;
          })}
          <div className="button-grid">
            <button type="button" className="action-button" data-tip="Sets every 3D view joint offset back to 0°." onClick={() => OnChange({ CadJointOffsets: DefaultViewSettings.CadJointOffsets })}>Zero the offsets</button>
          </div>
          <p className="settings-note">Turns each joint of the 3D arm by this much so it matches the real arm when the calibration is off. The view only:
            the arm's moves, the AI and collision checks still use the calibration.</p>
        </fieldset>
        {GraspGapCm != null && OnGraspGapChange && <fieldset><legend>Grasp</legend>
          <label className="settings-range"><span>Grasp gap at the fixed finger<output>{GraspGapCm.toFixed(1)} cm</output></span>
            <input type="range" min={GraspGapRange.MinCm} max={GraspGapRange.MaxCm} step={GraspGapRange.StepCm} value={GraspGapCm} aria-label="Grasp gap at the fixed finger"
              onChange={Event => OnGraspGapChange(Number(Event.currentTarget.value))} />
          </label>
          <p className="settings-note">How far from the object the grasp plan puts the fixed (red-taped) jaw: smaller brings it nearer. Default {DefaultGraspGapCm.toFixed(1)} cm.
            Below the default it applies to round objects (cans, bottles) only: their plan corrects for where the real finger stands and checks the way down
            with it nearer still. Other objects keep {DefaultGraspGapCm.toFixed(1)} cm. A gap too small for an object is refused with the reason. Applies from the next task you send.</p>
          {WristPreset != null && OnWristPresetChange && <>
            <label className="settings-select"><span>Wrist angle</span>
              <select aria-label="Wrist angle" value={WristPreset} onChange={Event => OnWristPresetChange(NormalizeWristPreset(Event.currentTarget.value))}>
                {WristPresetChoices.map(Choice => <option key={Choice.Value} value={Choice.Value}>{Choice.Label}</option>)}
              </select>
            </label>
            <p className="settings-note">The wrist angle a grasp tries first. Auto: level with the ground for upright things (cans, bottles), from above for low
              things, 45 deg otherwise. If no grasp passes the checks near it, the app takes the nearest angle that does. A task can ask for one too
              ("grab the can from above"). Applies from the next task you send.</p>
          </>}
          {GripStrength != null && OnGripStrengthChange && <>
            {/* No note under it (the panel is already taller than a short window): the choices say what they do, the rest is the tooltip. */}
            <label className="settings-select" title={'How hard the jaws press when the AI closes them on an object. Auto: the AI picks for the object (gentle for a bag of chips), else full strength. Firm is the full strength. A task can ask for one too ("gently pick up the bag"). Applies from the next task you send.'}>
              <span>Grip strength</span>
              <select aria-label="Grip strength" value={GripStrength} onChange={Event => OnGripStrengthChange(NormalizeGripStrength(Event.currentTarget.value))}>
                {GripStrengthChoices.map(Choice => <option key={Choice.Value} value={Choice.Value}>{Choice.Label}</option>)}
              </select>
            </label>
          </>}
        </fieldset>}
        {AutoCompact != null && OnAutoCompactChange && <fieldset><legend>AI context</legend>
          <label className="settings-select"><span>Auto-compact</span>
            <select aria-label="Auto-compact" value={String(AutoCompact)} onChange={Event => {
              const Value = Event.currentTarget.value;
              OnAutoCompactChange(NormalizeAutoCompact(/^\d+$/.test(Value) ? Number(Value) : Value));
            }}>
              <option value="Recommended">Recommended · at {RecommendedCompactPercent(AutoCompactWindow ?? 0)}% of the window</option>
              {AutoCompactPercents.map(Percent => <option key={Percent} value={Percent}>At {Percent}% of the window</option>)}
              <option value="Every">Before every check-in</option>
              <option value="Off">Off</option>
            </select>
          </label>
          <p className="settings-note">Summarizes earlier turns at this point; the last stays whole. Recommended: the highest point where a check-in with every revision still fits.</p>
        </fieldset>}
        {TrainingDataApiUrl && <AiFrameworkSettings Skills={Skills} OnSkillCommand={OnSkillCommand} />}
        {TrainingDataApiUrl && <TrainingDataSettings ApiUrl={TrainingDataApiUrl} />}
        <fieldset><legend>Camera and appearance</legend>
          {Toggle("ShowBottomText", "Show bottom visualization text", "All legends, instructions and context at the bottom")}
          {Toggle("ShowViewCube", "Show view cube")}
          {Toggle("ShowHints", "Show control hints")}
          {Toggle("Shadows", "Show shadows")}
          <label className="settings-select"><span>Render quality</span><select aria-label="Render quality" value={Settings.RenderQuality} onChange={Event => OnChange({ RenderQuality: Event.currentTarget.value as ViewSettings["RenderQuality"] })}>
            <option value="Ultra">Ultra · supersampled</option><option value="Balanced">Balanced · native resolution</option></select></label>
          <label className="settings-select"><span>Camera source</span><select aria-label="Camera source" disabled={CameraLocked} value={Settings.CameraSource} onChange={Event => OnChange({ CameraSource: Event.currentTarget.value as ViewSettings["CameraSource"] })}>
            <option value="Auto">Auto · depth camera when streaming</option><option value="Depth">Depth camera (Orbbec)</option><option value="Webcam">Webcam</option></select></label>
          {DepthCameraStatus && <p className="settings-note" role="status">{DepthCameraStatus}</p>}
          {Toggle("DepthOverlay", "Depth overlay on the live view", "Blue near, red far; depth camera only. Never sent to the AI.")}
          <label className="settings-select"><span>Depth camera view</span><select aria-label="Depth camera view" disabled={CameraLocked} value={Settings.DepthCameraView} onChange={Event => OnChange({ DepthCameraView: Event.currentTarget.value as ViewSettings["DepthCameraView"] })}>
            <option value="Behind">Behind the arm, looking forward</option><option value="Facing">Facing the arm</option></select></label>
          <label className="settings-select"><span>Webcam view</span><select aria-label="Webcam view" disabled={CameraLocked} value={Settings.WebcamView} onChange={Event => OnChange({ WebcamView: Event.currentTarget.value as ViewSettings["WebcamView"] })}>
            <option value="Facing">Facing the arm</option><option value="Behind">Behind the arm, looking forward</option></select></label>
          <p className="settings-note">View sets which way the AI's image is turned so its left is the arm's left. Recalibrate (Calibration, Calibrate camera) after moving a camera.</p>
          <label className="settings-select"><span>Camera profile</span><select aria-label="Camera profile" disabled={CameraLocked} value={Settings.CameraProfile} onChange={Event => OnChange({ CameraProfile: Event.currentTarget.value as ViewSettings["CameraProfile"] })}>
            <option value="Smooth">Smooth · prefer 720p / 60 fps</option><option value="Detail">Detail · prefer 1080p / 60 fps</option></select></label>
          <p className="settings-note">Profile applies to webcams; the depth camera always streams 1280x720. Changing either reconnects the camera; unavailable during calibration or recording.</p>
          <p className="settings-note" role="status">{CameraStatus}</p>
          <div className="button-grid">
            <button type="button" className="action-button" disabled={CameraLocked} data-tip="Restarts the camera stream with the chosen source and profile." onClick={OnReconnectCamera}>Reconnect camera</button>
            {OnPopoutCamera && <button type="button" className="action-button" data-tip="Opens the live view in a picture-in-picture window that stays above other apps." onClick={OnPopoutCamera}>Float above other apps</button>}
          </div>
          {Range("ZoomSpeed", "Zoom sensitivity", .25, 2, .05, "x")}
          {Range("OrbitSpeed", "Orbit sensitivity", .25, 2, .05, "x")}
          {Range("PanSpeed", "Pan sensitivity", .25, 2, .05, "x")}
        </fieldset>
        {PortOverride && <fieldset className="settings-port-override"><legend>Advanced: serial port</legend>
          {/* No note under it (the panel fills a short window already): the tooltip says the rest. */}
          <label className="settings-select" title="Leave it on Automatic: Connect finds each arm's adapter by its USB serial. Pick a port only for an adapter the bridge cannot identify: the next Connect click uses it for the right arm, and a port that is another arm's is still refused.">
            <span>Right arm port</span>
            <select aria-label="Right arm port" value={PortOverride.Value} onFocus={PortOverride.OnRefresh} onChange={Event => PortOverride.OnChange(Event.currentTarget.value)}>
              <option value="">Automatic · found by USB serial</option>
              {PortOverride.Ports.map(Each => <option key={Each.Port} value={Each.Port}>{Each.Label}</option>)}
            </select>
          </label>
        </fieldset>}
        {OnForgetRemotePassword && <fieldset><legend>This device</legend>
          <p className="settings-note">This browser keeps the arm password you entered for the robot's PC. Forget it on a device others use.</p>
          <div className="button-grid">
            <button type="button" className="action-button" data-tip="Removes the arm password saved in this browser; you will be asked for it again." onClick={OnForgetRemotePassword}>Forget the arm password</button>
          </div>
        </fieldset>}
        <button type="button" className="settings-reset" data-tip="Puts the display settings back to their defaults. The 3D view joint offsets and the grasp gap are kept." onClick={() => OnChange({ ...DefaultViewSettings, CadJointOffsets: Settings.CadJointOffsets })}>Reset display settings</button>
      </div>
    </aside>
  );
}
