// HOLDING, LIFTING OUT AND THE DROP POSE, as the model is told at every check-in (prompt only: the model stays in control).
// 2026-12-04 Q14 (back end/captures/2026-12-04/recording/ai.jsonl 08:20:15-08:21:37): the jaws stopped at 21% on the
// crumpled cup and it was lifted; the model then read the image as "the cup is still on the desk", went down to
// (-11.7, 27.1, 0.3) and put the cup back. Aaran: "no the app does not take over simple edit the embedded prompt and for
// load sensing it should be a strong suggestion to the AI".

import { BasketDropOpenFraction, BasketDropPose, LargeHeldCm } from "./BasketDrop";

/** The rule for lifting an object out of something and taking it to the basket (Aaran 2026-12-04). */
// RELEASE-UNHOOK (Q24 2026-12-04 09:17-09:19): after the release at the drop pose the cup's thin wall stayed hooked on the
// fixed finger, the jaws fully open; the model then sent wrist_flex to the end of its range, which flipped the tip up and
// behind the robot (Y -6.8, Z 38) and the cup fell off out of sight. A hooked object comes off with the wrist tipped down
// and a small wiggle over the basket, then a look; and whether it landed is judged from an image with the arm away.
export const UnhookPitchDeg = -40;
export const UnhookWiggleCm = 2;
export const ReleaseUnhookRule = "IF IT IS STILL IN THE JAWS AFTER THE RELEASE (the image shows it on the gripper, or the gripper load still reads high): "
  + `it is hooked on a finger. Stay at the drop pose's X, Y and Z and tip the wrist down to ${UnhookPitchDeg} degrees `
  + `("wrist_pitch_degrees": ${UnhookPitchDeg} beside target_cm), then wiggle sideways over the basket, ${UnhookWiggleCm} cm left and back `
  + `("move_delta_cm": {"left": ${UnhookWiggleCm}, "farther": 0, "up": 0}, then {"left": -${UnhookWiggleCm}, "farther": 0, "up": 0}), then look again. `
  + "Never shake it off by sending one joint (wrist_flex or any other) to the end of its range: that flings the gripper up and behind the robot.";
export const LandedRule = "WHETHER IT LANDED IN THE BASKET: do not ask the human. Once the jaws look empty, go back to Home "
  + '("motion_proposal": {"go_home": true}) so the arm is out of the camera view of the basket, and judge from the next image; '
  + "reply done only once the basket shows it.";
export const StagedLiftRule = "LIFTING OUT AND DROPPING: when lifting an object out of something (a cup holder, box or cup), "
  + "first move straight up (same X and Y) to a lift point that clears it (the object's height + the holder's + about 5 cm, at least 8 cm up), "
  + "then carry it at that safe height, then go to the basket drop pose; never move sideways while it's still inside. "
  + `The basket drop pose is X ${BasketDropPose.x.toFixed(2)}, Y ${BasketDropPose.y.toFixed(2)}, Z ${BasketDropPose.z.toFixed(2)}, wrist pitch ${BasketDropPose.wristPitchDeg} degrees: `
  + `large items (taller or longer than ${LargeHeldCm} cm, like a cup or bottle) are let go exactly there; small items may be let go lower at the same X and Y, never higher. `
  + `Release with "gripper_after": ${BasketDropOpenFraction} on the move that arrives there (or open the gripper to ${BasketDropOpenFraction} once there); `
  + "opening wider at the drop pose would hit the robot's camera head, so the bridge refuses it. "
  + `Put wrist_pitch_degrees beside target_cm in the motion_proposal, never inside it. ${ReleaseUnhookRule} ${LandedRule}`;

/** The check-in's line while the jaws hold the object: trust the gripper over the image, never put it down outside the basket. */
export function HeldPromptLine(Label: string, Percent: number): string {
  return `THE GRIPPER IS HOLDING THE ${Label.toUpperCase()}: the jaws stopped at ${Percent}% open on it instead of closing. `
    + "Trust this over the camera image, which may be stale or hide the object behind the gripper: do not conclude it is still on the desk from the image alone. "
    + "Do not put it back down or open the jaws anywhere outside the basket; lift it straight up, carry it and drop it at the basket drop pose.";
}

export type GripperLoad = { percent: number; at_s: number; present_raw?: number | null; grasp_hold?: boolean | null };

// The gripper's Present_Load (percent of the servo's maximum) with nothing in the jaws: 0% read at rest, closed, at
// 2026-12-04 00:44 (bridge pid 60032); a few percent allowed for the jaws' own friction.
export const EmptyLoadPercent = 6;
// Under this open the jaws are shut on each other (lib/AiMeasurements.ts HeldFraction): any load is their own push.
export const ShutFraction = 0.08;
// How far above empty the load reads before the line says "very likely holding".
export const HoldingLoadMarginPercent = 10;
// A reading older than this is not told.
export const LoadMaxAgeS = 5;

export function ReadGripperLoad(Value: unknown): GripperLoad | null {
  const Load = Value as Partial<GripperLoad> | null;
  return Load && typeof Load.percent === "number" && Number.isFinite(Load.percent) && typeof Load.at_s === "number"
    ? { percent: Load.percent, at_s: Load.at_s, present_raw: Load.present_raw ?? null, grasp_hold: Load.grasp_hold ?? null } : null;
}

/**
 * The check-in's GRIPPER LOAD line while the jaws are closed or closing (a strong suggestion, never a gate): the load with
 * the empty reading beside it, and what it most likely means. Null with the jaws open, or no recent reading.
 */
export function GripperLoadLine(Load: GripperLoad | null, OpenFraction: number, NowS: number, Empty = EmptyLoadPercent): string | null {
  if (!Load || OpenFraction > 0.5 || NowS - Load.at_s > LoadMaxAgeS) return null;
  const Head = `GRIPPER LOAD: ${Math.round(Load.percent)}% (empty about ${Math.round(Empty)}%)`;
  // Shut (the jaws pressing on each other) also loads the servo: only jaws stopped open on something read as holding.
  if (OpenFraction < ShutFraction) return `${Head}, but the jaws are fully shut (${Math.round(OpenFraction * 100)}% open), so they are likely holding nothing; check the image.`;
  // Low with the jaws stopped part open is no sign of empty: the bridge holds the jaws where a close stopped, so a
  // crushable object held there loads the servo hardly at all (Q16 00:49:40: the cup held at 30% read 0%).
  return Load.percent >= Empty + HoldingLoadMarginPercent
    ? `${Head}, so you are very likely HOLDING the object; don't conclude the grasp failed from the image alone.`
    : `${Head}. A low load does not mean empty: the bridge holds the jaws where they stopped, so jaws stopped at ${Math.round(OpenFraction * 100)}% open after a close most likely still hold the object; judge by that and the image.`;
}
