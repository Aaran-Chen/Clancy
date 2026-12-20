import type { ChatContentPart, ChatMessage } from "./OllamaChat";
import type { Cm3, PointToObjectReply, QuickBridge, RouteStepResult, RunRouteReply, Waypoint } from "./ClancyQuickBridge";
import { GraspRules } from "./GraspPlan";
import SavedHome from "../../../back end/home_preset.json";

// CLANCY QUICK (Aaran 2026-12-11, the booth demo on 2026-12-13): Qwen drives the arm directly, one item at a time.
//   1 Look & point  Qwen sees the colour frame and the task, and points at the next item to move (0-1000 grid), or says
//                   done with a summary of what stayed. The same call says whether the previous item is gone (step 5).
//   2 Measure       the bridge's /point_to_object measures the item at that pixel. Refused: Qwen is told why and points
//                   again (at most MaxPointRetries more times for one item).
//   3 Route         Qwen gets the measurements and the fixed facts (gripper, poses, reach, rules) and writes waypoints.
//   4 Run           the bridge's /run_route runs them. Refused or stopped (look_after, empty grasp, fault): Qwen gets a
//                   fresh frame and the result and writes the rest or a new route (at most MaxReplans per item).
// Qwen's numbers go to the bridge as they are: this file never edits a waypoint. No red-line keep-out in this mode.
// Pure apart from the injected calls, so TestClancyQuick.mjs runs the whole loop against a mock bridge and a fake Qwen.

// Which loop the page runs (logged at each task's start): a task keeps the code it started with, so a fix landed mid-task
// only applies to the next task after a page reload (2026-12-12 16:43 UTC: a task started 5 min before 3b513bb re-planned
// at the old position).
export const QuickLoopVersion = "slowrelease-2026-12-17";
// MaxMeasureFails (2026-12-14 04:09: the paper ball and the cube measured as one 38 cm region on every try, and each item
// that could not be measured started the next: 12 "items" in 2 minutes, nothing moved): this many looks in a row whose
// measurement the bridge could not make end the task with the reason, instead of starting another item.
// MaxUnusableItems (2026-12-16 01:28-01:30: every measure ok but the paper ball 55 cm from the pan axis, out of reach: items
// 4-12 each ended "could not be measured" and the task ran to the 12-item limit): this many items in a row that ended with
// no usable target (not measured, out of reach, merged, given up) end the task with the last reason.
export const QuickLimits = { MaxPointRetries: 2, MaxReplans: 3, MaxCheckpoints: 6, MaxItems: 12, MaxBadReplies: 1, MaxItemFails: 2, MaxMeasureFails: 3, MaxUnusableItems: 3 };

// The fixed facts Qwen plans with (lib/GripperProfile.ts soft gripper, lib/BasketDrop.ts saved pose, ReachEnvelope).
export const QuickFacts = {
  BasketPose: { x: 2.07, y: 9.4, z: 19.53, pitch: -4.13 },
  DeskZCm: -2.3,
  MaxJawOpeningCm: 10,
  FullCloseGapCm: 1.06,
  FingerLengthCm: 12.7,
  FingerWidthCm: 2.6,
  DeskReachCm: [[-90, 26], [-75, 31.5], [-60, 36.5], [-45, 40.5], [-30, 44]] as [number, number][],
  MaxReachCm: 45,
  // How far past MaxReachCm the bridge's reach check (a pitch for the grasp and the lift) still counts as reachable.
  ReachMarginCm: 3,
};

// ---------- prompts ----------

export const LookSystemPrompt = [
  "You are Clancy, a robot arm with a camera and a gripper, doing the user's task one step at a time. Any task: pick and place, stack, line up or arrange, sort into spots, push or slide an item, point at or touch something, hand an item over, gestures (wave, nod), open or close the jaws, or a mix.",
  "Reply with JSON only, no other text:",
  '{"reasoning": "<one or two short sentences>", "previous_gone": true | false | null, "done": false, "step": "<the NEXT step, short: e.g. pick up the red cube and put it on the blue cube; push the box 10 cm left; touch the cup; wave>", "targets": [{"label": "<short name>", "point": [x, y]}, ...]}',
  "targets: 0 to 3 things the step needs measured, in order: the item to grab or push or touch first, then where it goes (the item it goes on, or a desk spot). None for a gesture.",
  "point: integers on a 0-1000 grid over the image (0,0 top-left, 1000,1000 bottom-right), on the middle of the item's top face (a desk spot: the desk point itself).",
  "The basket: ONLY when the task is about cleaning up, trash, or putting things in the basket (\"basket\" ONLY when the task is about cleaning up, trash or the basket); then the step says \"put the X in the basket\" and the basket needs no target.",
  "An item something was placed on (the bottom of a stack) stays where it is: never move it unless the task says so.",
  "When the task says where the item goes, a pick step lists BOTH targets: the item, then where it goes (each at its own middle: two targets are never the same point); the step goes all the way to the release.",
  "Leave everything else where it is. Skip items already in the basket and items listed as failed (skip).",
  "The cameras already see the whole workspace: never plan a scan, search or sweep with the arm. If you cannot find an item in this image, point at it more carefully, choose another step, or say done (the summary says what was not found).",
  "label names what is really at your point. Failed attempts list items whose pick missed: a miss may have nudged the item, so find it again in THIS image wherever it is now (the same object, not another one).",
  "After a step, assume it worked: previous_gone (whether the previous step happened: the item left its old spot, was placed, pushed, or touched) is false ONLY when it obviously did not (the item clearly still where it was); when unsure, previous_gone is true.",
  'When the task is complete: {"reasoning": "...", "previous_gone": ..., "done": true, "summary": "<what was done and what stayed, and why>"}.',
].join("\n");

export const OfferPressDown = false;

// Aaran 2026-12-12 18:00: the fixed-finger nudge (PlaceFixedFinger) is off: with it the paper-ball grasps missed (17:59:42
// 2.39 cm, 18:00:37 empty), and single grabs were reliable before it. Qwen's grasp x, y are used exactly.
// Back on 2026-12-12 21:20 with a small clearance (FixedFingerRules.ClearanceCm 0.3): with the fixed pad at the paper ball's
// centre (nudge off) the pad came down into the ball and pushed it aside, so every close was empty (21:13, 21:19).
export const FixedFingerNudge = true;

/** Every close grips "normal" (live 2026-12-12 18:20: Qwen chose "gentle" for the paper ball, it closed at 2.84 cm with
 * 18% load and the ball slipped out during the carry, landing between the pick and the cube). */
export function FirmGrip(Waypoints: Waypoint[]): Waypoint[] {
  // Only a grasp (a close after a move); a push's close-first is left as written.
  const FirstMove = Waypoints.findIndex(W => "x" in W);
  return Waypoints.map((W, I) => FirstMove >= 0 && I > FirstMove && "action" in W && W.action === "close" ? { ...W, grip: "normal" } as Waypoint : W);
}

export function RouteSystemPrompt(): string {
  const F = QuickFacts;
  return [
    "You are Clancy's motion planner. You write the arm's route for one step of the user's task. Reply with JSON only:",
    '{"reasoning": "<short>", "waypoints": [ ... ]}',
    "Waypoint kinds (the arm runs them in order, exactly as written):",
    '  {"x": cm, "y": cm, "z": cm, "pitch": deg, "jaws": cm (optional), "wrist": "flipped" | "normal" (optional), "look_after": true (optional, rarely needed: stops the route there for a new image; only when unsure of the aim)}',
    "  wrist: the wrist camera is on the gripper's upper side at the normal roll; \"flipped\" turns the wrist roll half a turn so the camera is on the lower side, low enough to see a low item and the jaws. It stays as set until a waypoint sets it again; ready and home bring it back to normal. A waypoint may change only the wrist (same x, y, z).",
    "  From above (Aaran 2026-12-16): PREFER a top-down approach: the steepest pitch that reaches (the item's steepest pitch for the lift; -90 is jaws straight down), the SAME pitch for the hover, the descent, the grasp and the lift, so the hand drops straight down and only the tip comes near the desk (less in the way). The wrist camera sees at any pitch: never pick a shallower pitch for the view.",
    "  Top-down (pitch -70 or steeper): leave \"wrist\" out (no flip): the camera points down either way. Only a shallower (side) approach to an item under about 6 cm tall may flip: \"wrist\": \"flipped\" on the hover, kept through the descent, the close, the lift, the carry and the release (never change the wrist between the close and the release: the item is held). Ready after the release brings it back.",
    "  Leave look_after out by default, and never put it on the approach or hover waypoint: it stops the route and costs a whole re-plan.",
    '  {"action": "open", "jaws": cm}   {"action": "close", "grip": "gentle" | "normal"}',
    '  {"pose": "basket"} (over the basket, ready to drop)   {"pose": "ready"}   {"pose": "home"}',
    '  {"action": "checkpoint"}: the route pauses there; you get fresh images, the results so far and the waypoints still left, and continue or re-plan. Put one at important points; ALWAYS one right after each release open (a place or the basket drop); one right after a grasp\'s lift is good too.',
    "Recipes (adapt them to the step; they are not forced):",
    "  pick: open wider than the item, above it, straight down, close, lift straight up; then carry it where the step says (assume it is held):",
    "  basket: {\"pose\": \"basket\"}, {\"action\": \"open\", \"jaws\": 6}, {\"pose\": \"ready\"}.",
    "  place (on an item or at a desk spot): lift high, a waypoint above the destination (x, y = the destination's centre exactly, z as the request says), straight down to the release z, {\"action\": \"open\"} (the release opens the jaws fully, whatever you ask), straight up 8 cm, {\"pose\": \"ready\"}. Never the basket pose for a place.",
    "  For a place, write the destination's centre x, y as given: the system adds the item's offset from the fixed finger itself.",
    "  push or slide: jaws closed, the tool down beside the item on the side away from where it should go, at about its mid height, then move straight through to where it should end (the item's travel plus its half width), then up and ready.",
    "  point at or touch: the tool 3 cm above the item's top (point) or at its top (touch), then up and ready.",
    "  hand over: carry it to {\"pose\": \"show\"}, then {\"action\": \"open\", \"jaws\": 6}, then ready. show: the item held up in front of the camera.",
    "  gestures: moves in the free space over the desk (z 15 to 25), e.g. a wave swings x by 8 cm a few times; end at ready.",
    "  The basket only when the step says so.",
    "  Never end a pick at ready while holding: one route goes all the way to the release (the basket or the place). While holding, never open the jaws before the release.",
    // 2026-12-11 22:00 live + sim: at the basket pose an open wider than 7 cm is refused (the moving jaw meets the body).
    "The drop at the basket opens to 6 cm (never wider than 7 there: the moving jaw would hit the robot's body).",
    // press_down is not offered (2026-12-11 21:45 supervised check: with the soft fingers it never sensed the desk and
    // went its full 5 cm, about 1.5 cm into the desk). The bridge still runs one if sent.
    ...(OfferPressDown ? ['  {"action": "press_down", "max_cm": 5} lowers the tool straight down until it touches the desk or the item, max 5 cm: use it before closing on low or flat items'] : []),
    "Frame: the camera's desk frame in cm (the same frame as the item's measurements); +X is the arm's left, +Y is forward, +Z is up. The desk top is at Z " + F.DeskZCm + ".",
    "The arm's pan axis is NOT at X 0, Y 0: each item comes with its distance from the pan axis, which is what reach depends on.",
    "x, y, z is the tool point: the centre of the fixed finger's tip pad. pitch: wrist pitch, 0 level, -90 jaws straight down.",
    ...(FixedFingerNudge ? ["Fixed finger: if your grasp would bring the fixed finger down ON TOP of the item, the system nudges the pick just beside it; otherwise your x, y are used exactly."] : []),
    "Grasp height: the pads must close ON the item, so the grasp z must be BETWEEN the item's bottom and its top, never above its top (that closes on air).",
    "Use about the item's mid height; for a low or flat item (under about 3 cm tall) go to the desk top or 0.5 to 1 cm below it: the soft fingers may press into the desk and scoop it.",
    `Gripper: soft fingers ${F.FingerWidthCm} cm wide, ${F.FingerLengthCm} cm long; jaws open up to ${F.MaxJawOpeningCm} cm between the pads; a full close leaves ${F.FullCloseGapCm} cm. jaws values are the opening in cm.`,
    'Basket: always use {"pose": "basket"} for the drop (the saved drop pose); never write the basket\'s coordinates yourself.',
    `Reach by pitch, at desk height, as distance from the pan axis: ${F.DeskReachCm.map(([P, R]) => `${P} deg: ${R} cm`).join(", ")}; never more than ${F.MaxReachCm} cm from the pan axis, unless the item comes with a steepest pitch for its grasp and lift (the bridge checked it: reachable at that pitch). Farther needs a shallower pitch (closer to 0).`,
    "Each item also comes with the steepest pitch that reaches its grasp and its lift (10 cm over its top) when the bridge knows it: never steeper than that, and prefer that pitch itself (the most top-down that reaches). A waypoint higher up may need a shallower pitch than the grasp.",
    "Use the lift's steepest pitch itself (closer to 0 only if a waypoint needs it) for the waypoint above the item, the way down, the grasp and the lift: one pitch for the whole pick reaches all of them, a straight vertical drop.",
    "jaws on a move SETS the jaws to that opening: after the close, never put jaws on a waypoint (it opens them and drops the item); the drop's open is the only opening after the close.",
    "Rules: open the jaws wider than the item before going down; go above the item, then straight down; close; lift straight up",
    "(same x, y, higher z) before carrying it anywhere; then carry it to the destination and open. Never send the wrist to its range end.",
    "Use hundredths precisely (e.g. 12.34): your numbers are used exactly as written. End with {\"pose\": \"ready\"} after the drop.",
  ].join("\n");
}

// ---------- the wrist camera (C920 on the right gripper, 2026-12-14): an extra close-up, evidence only ----------
// Image 1 is always the head depth camera: every point, pixel and measurement refers to it alone. Image 2, when the
// bridge has a fresh wrist frame, only helps Qwen judge what is between or near the jaws, what an item is, and whether a
// grasp held. It never changes the coordinate frame or what gets pointed at.
export type WristFrame = { Image: string; AgeS: number | null; Seq: number | null };
export type WristUse = { Used: boolean; AgeS: number | null };
// Aaran 2026-12-14: the C920 is on the right arm's hand, on the gripper's UPPER side at the normal wrist roll (it looks
// down and forward at the jaws from above); with the wrist flipped (a route's "wrist": "flipped") it is under them.
export const WristMountNote = "The wrist camera sits on the right gripper's upper side at the normal wrist roll, so image 2 looks down and forward at the jaws from above; "
  + "a route may flip the wrist half a turn (\"wrist\": \"flipped\") to put the camera on the lower side for a lower view of the item and jaws.";
export const WristImageNote = "Image 1 is the head depth camera: every point, pixel coordinate and grid answer refers ONLY to image 1. "
  + "Image 2 is the wrist camera on the right gripper (a close-up from the hand): use it only as evidence (whether an item is between or near the jaws, what it is, whether a grasp held); never point in it. "
  + WristMountNote;
export const WristImageLabel = "Image 2: the wrist camera on the right gripper (evidence only; no coordinates).";
export function WristUseOf(Wrist: WristFrame | null | undefined): WristUse {
  return Wrist ? { Used: true, AgeS: Wrist.AgeS } : { Used: false, AgeS: null };
}
/** The content parts for a head image and, when there is one, the wrist image after it under its label. */
function ImageParts(Image: string | null, Wrist: WristFrame | null | undefined): ChatContentPart[] {
  const Parts: ChatContentPart[] = [];
  if (Image) Parts.push({ type: "image_url", image_url: { url: Image } });
  if (Image && Wrist) Parts.push({ type: "text", text: WristImageLabel }, { type: "image_url", image_url: { url: Wrist.Image } });
  return Parts;
}

export type PreviousItem = { Label: string; Trash: boolean; Outcome: string; GripLoad: number | null; JawsEmpty: boolean | null };

export function BuildLookMessages(Input: {
  Task: string; Image: string | null; Width: number; Height: number;
  Previous: PreviousItem | null; Handled: string[]; Feedback: string | null; Failed?: string[]; Holding?: string | null;
  Wrist?: WristFrame | null;
}): ChatMessage[] {
  const Wrist = Input.Image ? Input.Wrist ?? null : null;
  const Lines = [`Task: ${Input.Task}`, `${Wrist ? "Image 1" : "Image"}: ${Input.Width} x ${Input.Height} px, answer on the 0-1000 grid.`];
  if (Wrist) Lines.push(WristImageNote);
  if (Input.Holding) Lines.push(`The arm may be HOLDING the ${Input.Holding} in its jaws right now (its close completed and it was not released). Not seeing it on the desk does NOT mean it is gone or done: `
    + `it is gone only if you see it at its destination or in the basket, or the jaws are visibly empty. If it is held, the next step carries it to where the task says (no target needed for it).`);
  // Handled: only what a look confirmed gone (previous_gone true) or chose to keep; a finished route is only an attempt.
  if (Input.Handled.length) Lines.push(`Confirmed done: ${Input.Handled.join("; ")}.`);
  if (Input.Failed?.length) Lines.push(`Failed attempts: ${Input.Failed.join("; ")}.`);
  if (Input.Previous) {
    const P = Input.Previous;
    Lines.push(`Previous attempt: the ${P.Label} (${P.Outcome}; grip load ${P.GripLoad ?? "unknown"}; jaws empty ${P.JawsEmpty == null ? "unknown" : P.JawsEmpty ? "yes" : "no"}). `
      + "Say in previous_gone whether that step happened (the item gone from where it was, placed, pushed or touched): false ONLY if it is obviously still there (then try it again); when unsure, true.");
  } else Lines.push("previous_gone: null (no previous item).");
  if (Input.Feedback) Lines.push(Input.Feedback);
  const Content: ChatContentPart[] = [{ type: "text", text: Lines.join("\n") }, ...ImageParts(Input.Image, Wrist)];
  return [{ role: "system", content: LookSystemPrompt }, { role: "user", content: Content }];
}

export function DescribeMeasure(Label: string, M: PointToObjectReply): string {
  const C = M.center_cm, S = M.size_cm, R = M.reach;
  // The item's bottom: what it stands on (support_z_cm), else its top less its height, else the desk.
  const Bottom = M.support_z_cm ?? (M.top_z_cm != null && S ? M.top_z_cm - S.height : QuickFacts.DeskZCm);
  const PitchText = (P: number | null | undefined) => P == null ? "none found" : `${P.toFixed(1)} deg`;
  return [`Item: ${Label}.`,
    C ? `Centre: X ${C.x.toFixed(2)} Y ${C.y.toFixed(2)} Z ${C.z.toFixed(2)} cm.` : "Centre: unknown.",
    M.ok && M.reason ? `Shape: ${M.reason}.` : "",
    M.top_z_cm != null ? `Top: Z ${M.top_z_cm.toFixed(2)} cm. Bottom: Z ${Bottom.toFixed(2)} cm (grasp z between the two, never above the top).` : "",
    R?.distance_cm != null ? `Distance from the arm's pan axis: ${R.distance_cm.toFixed(2)} cm${R.pan_axis_cm ? ` (pan axis at X ${R.pan_axis_cm.x.toFixed(2)} Y ${R.pan_axis_cm.y.toFixed(2)})` : ""}.` : "",
    R?.grasp ? `Steepest pitch that reaches the grasp (z ${R.grasp.z.toFixed(2)}): ${PitchText(R.grasp.steepest_pitch)}.` : "",
    R?.lift ? `Steepest pitch that reaches the lift (z ${R.lift.z.toFixed(2)}): ${PitchText(R.lift.steepest_pitch)}.` : "",
    S ? `Size: ${S.width.toFixed(2)} wide (shorter side), ${S.length.toFixed(2)} long (longer side), ${S.height.toFixed(2)} tall (cm).` : "",
    M.yaw_deg != null ? `Footprint yaw: ${M.yaw_deg.toFixed(1)} deg (the long side's direction).` : "",
    M.in_basket ? "It is already in the basket." : ""].filter(Boolean).join(" ");
}

/** The route request for one item, from its measurement alone. Retry (a miss before): only that the last try missed and
 * the item may have moved; nothing from the failed attempt (its position, route or replies) is passed on. */
export type DestFacts = { Kind: "basket" } | { Kind: "on" | "at"; Label: string; Measure: PointToObjectReply };

/** The place's heights (tool z) for an item gripped at GraspZ: its bottom 0.5 cm over the destination's top on release,
 * 2 cm over it (plus the item's height) above. */
export function PlaceHeights(Item: PointToObjectReply, Dest: PointToObjectReply, GraspZ: number): { Above: number; Release: number } | null {
  const Top = Dest.top_z_cm ?? null, H = Item.size_cm?.height ?? null;
  const Bottom = Item.support_z_cm ?? (Item.top_z_cm != null && H != null ? Item.top_z_cm - H : null);
  if (Top == null || Bottom == null) return null;
  const Up = GraspZ - Bottom;
  return { Above: Math.round((Top + (H ?? 0) + 2 + Up) * 100) / 100, Release: Math.round((Top + 0.5 + Up) * 100) / 100 };
}

export type StepTarget = { Label: string; Measure: PointToObjectReply };

/** The route request for a general step: the task, the step and every measured target. */
export function BuildStepMessages(Task: string, Step: string, Targets: StepTarget[], Retry = false): ChatMessage[] {
  const Lines = [`Task: ${Task}`, `Step: ${Step}`];
  Targets.forEach((T, I) => Lines.push(`Target ${I + 1}: ${DescribeMeasure(T.Label, T.Measure)}`));
  if (!Targets.length) Lines.push("No targets: the step needs no measured item.");
  if (Retry) Lines.push("The last try at this item missed; the item may have moved. The measurements above are new (taken after the miss): use only them.");
  Lines.push("Write the route for this step.");
  return [{ role: "system", content: RouteSystemPrompt() }, { role: "user", content: Lines.join("\n") }];
}

export function BuildRouteMessages(Label: string, Measure: PointToObjectReply, Retry = false, Task = "", Dest: DestFacts = { Kind: "basket" }): ChatMessage[] {
  let Where = "Destination: the basket. Write the route: pick it up and drop it in the basket.";
  if (Dest.Kind !== "basket") {
    const D = Dest.Measure, C = D.center_cm!;
    const Mid = Measure.top_z_cm != null && Measure.size_cm ? Measure.top_z_cm - Measure.size_cm.height / 2 : Measure.center_cm?.z ?? 0;
    const H = PlaceHeights(Measure, D, Mid);
    Where = `Destination: ${Dest.Kind === "on" ? `on top of the ${Dest.Label}` : `the desk spot ${Dest.Label}`}: centre X ${C.x.toFixed(2)} Y ${C.y.toFixed(2)}`
      + (D.top_z_cm != null ? `, top Z ${D.top_z_cm.toFixed(2)}` : "")
      + (D.size_cm ? `, ${D.size_cm.width.toFixed(2)} x ${D.size_cm.length.toFixed(2)} cm` : "")
      + (D.reach?.distance_cm != null ? `, ${D.reach.distance_cm.toFixed(2)} cm from the pan axis` : "") + "."
      + (H ? ` Gripping at the item's mid height (z ${Mid.toFixed(2)}): above the destination z ${H.Above.toFixed(2)}, release z ${H.Release.toFixed(2)}`
        + " (a different grasp z moves both by the same amount)." : "")
      + ` Write the route: pick it up and place it ${Dest.Kind === "on" ? `on the ${Dest.Label}` : "there"} (no basket).`;
  }
  return [{ role: "system", content: RouteSystemPrompt() },
    { role: "user", content: (Task ? `Task: ${Task}\n` : "") + `${DescribeMeasure(Label, Measure)}\n`
      + (Retry ? "The last try at this item missed; the item may have moved. The measurements above are new (taken after the miss): use only them.\n" : "")
      + Where }];
}

/** A place route's moves at the destination (after the close, within 3 cm of its centre): shifted by the grasp's offset
 * from the item's centre, so the ITEM (not the fixed finger) lands on the destination's centre. Qwen writes the centre. */
export function PlaceAtDest(Waypoints: Waypoint[], Item: PointToObjectReply, Dest: PointToObjectReply, StartFlipped = false,
  HomeRollRaw = HomeWristRollRaw): Waypoint[] {
  const Grip = HeldAlong(Waypoints, Item, StartFlipped, null, HomeRollRaw);
  if (!Grip) return Waypoints;
  return ShiftAtDest(Waypoints, Dest, { ...DestOffset(Dest, Grip.Along, Grip.Flipped, HomeRollRaw), MinZ: PlaceMinZ(Waypoints, Item, Dest, Grip.Close) ?? undefined }, Grip.Close);
}

/** Where the held item's centre sits from the tool point (the fixed pad) along the closing axis once the jaws closed: the
 * item is squeezed against the pad, so at most half the closed gap (JawsCm, from the close's result), else
 * HeldCentreCapCm. Live 2026-12-16 04:57-04:58 (Aaran: "didn't drop it on the Rubik's cube at the correct spot"): the
 * place shifted the tool by the grasp's world x, y offset from the ball's centre (2.67 cm, the nudge), but the closed jaws
 * (1.91 cm) held the ball about 1 cm from the pad, and the pan turned 28 deg between the pick and the cube, turning the
 * closing axis with it: the ball came down about 2 cm off the cube's centre. */
export const HeldCentreCapCm = 1.0;
// JAW MIDPOINT + SQUASH (Test Record 6, 2026-12-16 06:23:42: the place put the tool 1.15 cm (half the 2.30 cm closed gap)
// from the cube centre and the ball still came down off-centre; Aaran ~22:33 local: "finding the space from like the
// center point from tip to tip of the closed jaw, and then adding a little bit of an offset ... the object probably got
// shrunken a little bit if it's something like a paper ball"): the held centre is half the closed gap (jaws_cm, the
// close's result) plus HeldSquashCm from the pad, never farther than it sat from the pad at the pick. Before the close
// (a place planned in the same part as its pick): half the item's measured span along the closing axis (the pad
// touches its side), else HeldCentreCapCm. TUNABLE: HeldSquashCm (ASSUMED 0.75 cm; no landing offset was measurable
// at the release in Test Record 6, so it is not fitted).
export const HeldSquashCm = 0.75;
export function HeldAlong(Waypoints: Waypoint[], Item: PointToObjectReply, StartFlipped = false, JawsCm: number | null = null,
  HomeRollRaw = HomeWristRollRaw): { Along: number; Flipped: boolean; Close: number } | null {
  const C = Item.center_cm;
  const Close = Waypoints.findIndex(W => "action" in W && W.action === "close");
  if (!C || Close < 1) return null;
  let GraspAt = -1;
  for (let I = Close - 1; I >= 0 && GraspAt < 0; I -= 1) if ("x" in Waypoints[I]) GraspAt = I;
  if (GraspAt < 0) return null;
  const Grasp = Waypoints[GraspAt] as Extract<Waypoint, { x: number }>;
  const Flipped = WristFlippedAt(Waypoints, Close, StartFlipped);
  const U = ClosingAxis(C, Item.reach?.pan_axis_cm ?? DefaultPanAxis, Flipped !== RollTurned(HomeRollRaw));
  const Before = (C.x - Grasp.x) * U.x + (C.y - Grasp.y) * U.y;
  const Half = HalfSpanAlong(Item, U);
  const Cap = JawsCm != null && JawsCm > 0 ? JawsCm / 2 + HeldSquashCm : Half > 0 ? Half : HeldCentreCapCm;
  return { Along: Math.max(0, Math.min(Before, Cap)), Flipped, Close };
}

/** The tool's x, y offset from the destination's centre that puts the held item's centre (Along from the pad on the
 * closing axis) over it, with the closing axis at the destination (it turns with the pan). */
export const DefaultPanAxis = { x: -13.3, y: 0 };
export function DestOffset(Dest: PointToObjectReply, Along: number, Flipped: boolean, HomeRollRaw = HomeWristRollRaw): { Dx: number; Dy: number } {
  const D = Dest.center_cm;
  if (!D) return { Dx: 0, Dy: 0 };
  const U = ClosingAxis(D, Dest.reach?.pan_axis_cm ?? DefaultPanAxis, Flipped !== RollTurned(HomeRollRaw));
  return { Dx: -U.x * Along, Dy: -U.y * Along };
}

/** The lowest tool z over the destination that keeps the held item's bottom ReleaseGapCm above the destination's top
 * (live 2026-12-12 17:59: Qwen released at the cube's top + 0.5 for the TOOL, so the ball's bottom went 3 cm below the
 * cube's top and was pushed off its side). The tool sits (grasp z - the item's bottom) above the item's bottom. */
export const ReleaseGapCm = 0.8;
export function PlaceMinZ(Waypoints: Waypoint[], Item: PointToObjectReply, Dest: PointToObjectReply, Close: number): number | null {
  const Up = GraspUp(Waypoints, Item, Close);
  return Up == null ? null : MinZOver(Dest, Up);
}

/** How far the tool sits above the held item's bottom: the grasp z (the move before the close) less the item's bottom. */
export function GraspUp(Waypoints: Waypoint[], Item: PointToObjectReply, Close = Waypoints.findIndex(W => "action" in W && W.action === "close")): number | null {
  if (Close < 1) return null;
  let GraspZ: number | null = null;
  for (let I = Close - 1; I >= 0 && GraspZ == null; I -= 1) { const W = Waypoints[I]; if ("x" in W) GraspZ = W.z; }
  const Bottom = Item.support_z_cm ?? (Item.top_z_cm != null && Item.size_cm ? Item.top_z_cm - Item.size_cm.height : null);
  if (GraspZ == null || Bottom == null) return null;
  return Math.max(0, GraspZ - Bottom);
}

/** The release floor over a destination for a held item whose bottom is Up below the tool. */
export function MinZOver(Dest: PointToObjectReply, Up: number): number | null {
  return Dest.top_z_cm == null ? null : Math.round((Dest.top_z_cm + Up + ReleaseGapCm) * 100) / 100;
}

/** The grasp's offset from the item's centre (the move before the route's first close), or null. */
export function GraspOffset(Waypoints: Waypoint[], Item: PointToObjectReply): { Dx: number; Dy: number; Close: number } | null {
  const C = Item.center_cm;
  const Close = Waypoints.findIndex(W => "action" in W && W.action === "close");
  if (!C || Close < 1) return null;
  let Grasp: Extract<Waypoint, { x: number }> | null = null;
  for (let I = Close - 1; I >= 0 && !Grasp; I -= 1) { const W = Waypoints[I]; if ("x" in W) Grasp = W; }
  return Grasp ? { Dx: Grasp.x - C.x, Dy: Grasp.y - C.y, Close } : null;
}

/** Moves after index After within 3 cm of the destination's centre, shifted by the held item's grasp offset. */
export function ShiftAtDest(Waypoints: Waypoint[], Dest: PointToObjectReply, Offset: { Dx: number; Dy: number; MinZ?: number }, After = -1): Waypoint[] {
  const D = Dest.center_cm;
  if (!D) return Waypoints;
  return Waypoints.map((W, I) => I > After && "x" in W && Math.hypot(W.x - D.x, W.y - D.y) <= 3
    ? { ...W, x: Math.round((D.x + Offset.Dx) * 100) / 100, y: Math.round((D.y + Offset.Dy) * 100) / 100,
      z: Offset.MinZ != null ? Math.max(W.z, Offset.MinZ) : W.z } : W);
}

/** While holding (live 2026-12-12 17:48: a route planned with the ball in the jaws began with an open and dropped it):
 * every open, close and move "jaws" before the release is removed. The release: the first basket pose, else the lowest
 * move within 3 cm (x, y) of the destination's centre; with neither, nothing is released. */
export function NoOpenWhileHolding(Waypoints: Waypoint[], Dest: PointToObjectReply | null): { Waypoints: Waypoint[]; Removed: number } {
  let Release = Waypoints.findIndex(W => "pose" in W && W.pose === "basket");
  const D = Dest?.center_cm;
  if (Release < 0 && D) {
    let Low = Infinity;
    Waypoints.forEach((W, I) => { if ("x" in W && Math.hypot(W.x - D.x, W.y - D.y) <= 3 && W.z < Low) { Low = W.z; Release = I; } });
  }
  let Removed = 0;
  const Out: Waypoint[] = [];
  Waypoints.forEach((W, I) => {
    const Before = Release < 0 || I < Release;
    if (Before && "action" in W && (W.action === "open" || W.action === "close")) { Removed += 1; return; }
    if (Before && "x" in W && W.jaws != null) { const { jaws: _Jaws, ...Rest } = W; Removed += 1; Out.push(Rest); return; }
    Out.push(W);
  });
  return { Waypoints: Out, Removed };
}

/** Whether a route's close completed and nothing after it released the item: the close reached (or the route got
 * past it) with the jaws not obviously empty (closed on nothing), and no open reached after it. Live 2026-12-12 17:34:
 * the carry stopped after the close and the app sent the arm Home with the ball in its jaws. */
export function HoldingAfter(Waypoints: Waypoint[], Result: RunRouteReply): { Close: number; Stopped: number | null } | null {
  const Close = Waypoints.findIndex(W => "action" in W && W.action === "close");
  // A grasp: a move before the close (a close first, as a push's, holds nothing).
  if (Close < 0 || !Waypoints.slice(0, Close).some(W => "x" in W)) return null;
  const Steps = Result.results ?? [];
  const AtClose = Steps.find(R => R.index === Close);
  const Done = (AtClose?.reached ?? false) || (Result.stopped_at != null && Result.stopped_at > Close) || Steps.some(R => R.index > Close && R.reached);
  if (!Done || AtClose?.jaws_empty === true) return null;
  const Released = Waypoints.some((W, I) => I > Close && "action" in W && W.action === "open" && Steps.some(R => R.index === I && R.reached));
  return Released ? null : { Close, Stopped: Result.stopped_at ?? null };
}

export function DescribeRouteResult(Result: RunRouteReply): string {
  const Parts: string[] = [];
  if (Result.refused) Parts.push(`The bridge refused waypoint ${Result.refused.index} before moving: ${Result.refused.reason}.`);
  if (Result.stopped_at != null || Result.stop_reason) Parts.push(`The route stopped at waypoint ${Result.stopped_at ?? "?"}: ${Result.stop_reason ?? "no reason given"}.`);
  if (Result.error) Parts.push(`Error: ${Result.error}.`);
  const Steps = (Result.results ?? []).map(R => `#${R.index} ${R.reached ? "reached" : "not reached"}`
    + (R.error_cm != null ? ` (off ${Number(R.error_cm).toFixed(2)} cm)` : "")
    + (R.grip_load != null ? ` grip load ${R.grip_load}` : "") + (R.jaws_empty != null ? ` jaws ${R.jaws_empty ? "EMPTY" : "holding"}` : "")
    + (R.jaws_cm != null ? ` (jaws ${Number(R.jaws_cm).toFixed(2)} cm apart)` : ""));
  if (Steps.length) Parts.push(`Results: ${Steps.join("; ")}.`);
  if (Result.warnings?.length) Parts.push(`Warnings: ${Result.warnings.join("; ")}.`);
  if (WristAfter(Result, false)) Parts.push("The wrist is flipped now (the wrist camera on the lower side); it stays flipped until a waypoint sets \"wrist\": \"normal\" or the ready pose.");
  return Parts.join(" ");
}

/** The re-plan's message: what happened, a fresh image, and the ask for the rest of the route or a new one. */
export function BuildReplanMessage(Result: RunRouteReply, Image: string | null, Wrist: WristFrame | null = null): ChatMessage {
  // A refusal moves nothing: the arm is still at its start and holds nothing (Qwen once wrote a route from the basket).
  const Text = Result.refused
    ? `${DescribeRouteResult(Result)}\nNothing moved: the arm is still where it started, holding nothing${Image ? " (fresh image attached)" : ""}. `
      + "Write the WHOLE route again from the start (open, above the item, down, close, lift, then to where the step goes, open, ready), fixing what was refused, as the same JSON."
    : `${DescribeRouteResult(Result)}\nThe arm is where the route left it${Image ? " (fresh image attached)" : ""}. `
      + "Write the rest of the route, or a new one, from here, as the same JSON. Empty jaws mean the grasp missed: go again.";
  const Note = Image && Wrist ? `\n${WristImageNote}` : "";
  return { role: "user", content: Image ? [{ type: "text", text: Text + Note }, ...ImageParts(Image, Wrist)] : Text };
}

export const IsCheckpoint = (W: Waypoint): boolean => "action" in W && W.action === "checkpoint";

/** CHECKPOINT (Aaran 2026-12-16): the route ran up to a checkpoint: the results, fresh frames and the waypoints still left;
 * Qwen continues ({"continue": true}: those run as they are) or writes a new route from here. */
export function BuildCheckpointMessage(Result: RunRouteReply, Rest: Waypoint[], Holding: string | null, Image: string | null, Wrist: WristFrame | null = null, Released: string | null = null): ChatMessage {
  const Text = `CHECKPOINT: the route ran up to its checkpoint. ${DescribeRouteResult(Result)}\n`
    + (Holding ? `You are HOLDING the ${Holding}. ` : "Nothing is held. ")
    // No stuck-item question from the wrist image any more (Test Record 6, 06:23:45 and 06:24:12: Qwen said "still stuck"
    // with the ball resting on the cube in front of the wrist camera, and with no ball in view at all): the app decides
    // after a release from the gripper reading and the head image (AfterRelease), and normally Qwen is not asked at all.
    + (Released ? `The jaws just opened to release the ${Released}. ` : "")
    + `The arm is where the route left it${Image ? " (fresh images attached)" : ""}. Still to run: ${JSON.stringify(Rest)}.\n`
    + 'Look at the images: if those still fit, reply {"reasoning": "...", "continue": true} and they run as they are; otherwise write a new route from here as the same JSON (no Home in between).';
  const Note = Image && Wrist ? `\n${WristImageNote}` : "";
  return { role: "user", content: Image ? [{ type: "text", text: Text + Note }, ...ImageParts(Image, Wrist)] : Text };
}

/** CHECKPOINT AFTER A RELEASE (Test Record 4, 2026-12-16 05:45: Qwen left it out and the dropped ball went unchecked):
 * a checkpoint right after each open that releases a held item at a place (held from the start, Holding, or after a close
 * in the route; not the basket drop), when Qwen did not put one there and something follows it. */
export function CheckpointAfterRelease(Waypoints: Waypoint[], Holding: boolean): Waypoint[] {
  const Out: Waypoint[] = [];
  let Held = Holding;
  Waypoints.forEach((W, I) => {
    Out.push(W);
    if ("action" in W && W.action === "close") Held = true;
    if (!("action" in W && W.action === "open")) return;
    const Before = Waypoints[I - 1], Next = Waypoints[I + 1];
    if (Held && Next && !IsCheckpoint(Next) && !(Before && "pose" in Before && Before.pose === "basket")) Out.push({ action: "checkpoint" });
    Held = false;
  });
  return Out;
}

// ---------- after a release (Test Record 6, 2026-12-16 06:23:42-06:24:22) ----------
// Aaran ~22:24 local: "I actually stacked on the Rubik's Cube, and then it did some absolute shenanigans"; ~22:27: "it
// should go straight up or just like figure out a path that won't affect the object". The ball was on the cube; the wrist
// question made Qwen write a shake (IK-refused), the refusal re-plan restarted the WHOLE pick at the ball's old desk
// coordinates, and that route's first "open 6" narrowed the jaws at the cube (1700 -> 1231 raw) and knocked it off.
// Now the app does the release's aftermath itself, with no Qwen route: the jaws open (the gripper reading rose by
// OpenedDeg or more since the route part began, or no reading: assumed open) -> straight up (same x, y, the jaws open,
// pitch_auto) then ready. Only when the reading says the jaws did NOT open is the head image asked whether the item is on
// the destination; not on it -> ShakeClear (open fully, up, away from the destination toward the pan axis, a small
// side-to-side shake there, ready). Either way the item's route ends: any new grasp comes from the next look's fresh
// measure, never from the old coordinates.
// BACK OFF BEFORE READY (stack run 2026-12-17 15:38:06-15:38:17 UTC; Aaran ~15:38: "It didn't reach high enough. It
// reached up, and then after that, when it was returning home, it still collided. Also, when it got home, it closed the
// gripper, and then that ended up clipping on the basket rim."): the 5 cm lift (tool z 11.91, 3.5 cm over the ball's top)
// went straight into ready, whose flight began right over the stack and dipped 3.9 cm there (tool 11.8 -> 7.9 cm at
// (5.6, 25.8) in its first 0.4 s: the shoulder lift lagged the elbow) and knocked the ball off the cube. Now: up by
// LiftClearCm (2 -> 4) over the item's top, then back toward the pan axis (RetreatCm: past the stack's near edge plus
// RetreatClearCm, at least AwayCm) at that height, then ready, so ready's flight starts clear of the stack. The route is
// sent "released": the bridge closes the jaws to Home's on the way to ready (RouteRunner PoseBlend), never at Home over
// the basket rim. TUNABLE: LiftClearCm, RetreatClearCm (ASSUMED: about 1.5 cm dip at a short flight's start, Test Record
// of 15:38:08, plus the finger tip below the pad).
// SLOW BESIDE THE STACK (stack runs 2026-12-17 19:46:26-19:48:07 and 19:48:55-19:50:02 UTC): both times the ball was carried
// and released over the cube, then was on the desk 12-15 cm away within 4 s (run 10) / 9 s (run 9). At 100% flights start
// out of step (the lift and the elbow 0.55 of a move apart in their first 0.8 s: median of 101 lift+elbow flights in
// route_timing 2026-11-19 to 12-17): the lift-away's first 0.17 s took the tool 1.6 cm DOWN next to the ball with the jaws
// wide open, and the back-off dipped 5.5-5.7 cm (z 14.8 -> 9.3, 14.2 -> 8.5) over the cube's near edge, below the ball's top. The after-release route now runs at SpeedPercent at most (RouteRunner
// "speed_percent"): the lead one joint gains while another is still starting scales with its speed. TUNABLE, ASSUMED.
export const AfterReleaseRules = { OpenedDeg: 20, LiftMinCm: 5, LiftClearCm: 4, AwayCm: 4, ShakeCm: 2, RetreatClearCm: 2, SpeedPercent: 40 };
export type ReleaseState = "released" | "held" | "unknown";

/** Index of a route part's release: its last waypoint is an open with an item held before it (held at the start, or a
 * close earlier in the part), not the basket drop; else -1. */
export function ReleaseAtEnd(Part: Waypoint[], Holding: boolean): number {
  const Last = Part.length - 1;
  const W = Part[Last];
  if (!W || !("action" in W) || W.action !== "open") return -1;
  const Before = Part[Last - 1];
  if (Before && "pose" in Before && Before.pose === "basket") return -1;
  const Held = Holding || Part.slice(0, Last).some(P => "action" in P && P.action === "close");
  return Held ? Last : -1;
}

/** Whether the gripper opened at the release: its reading at the open against the narrowest reading before it in the part. */
export function ReleaseData(Part: Waypoint[], Result: RunRouteReply, Open: number): ReleaseState {
  const Steps = Result.results ?? [];
  const At = Steps.find(R => R.index === Open)?.joints_deg?.gripper;
  const Before = Steps.filter(R => R.index < Open && R.joints_deg?.gripper != null).map(R => R.joints_deg!.gripper);
  if (At == null || !Before.length) return "unknown";
  return At - Math.min(...Before) >= AfterReleaseRules.OpenedDeg ? "released" : "held";
}

type MoveWaypoint = Extract<Waypoint, { x: number }>;
/** The move the release happened at: the last move before the part's open, else Fallback (the last move run before). */
export function ReleasePoint(Part: Waypoint[], Open: number, Fallback: MoveWaypoint | null): MoveWaypoint | null {
  for (let I = Open - 1; I >= 0; I -= 1) { const W = Part[I]; if ("x" in W) return W; }
  return Fallback;
}

/** How far straight up from the release: the item's top over the tool (its height less the tool's height over its
 * bottom) plus LiftClearCm, at least LiftMinCm. */
export function LiftAwayCm(Item: PointToObjectReply | null, Up: number | null): number {
  const H = Item?.size_cm?.height ?? null;
  const Need = H != null && Up != null ? H - Up + AfterReleaseRules.LiftClearCm : 0;
  return Math.round(Math.max(AfterReleaseRules.LiftMinCm, Need) * 100) / 100;
}

const Up_ = (P: MoveWaypoint, Cm: number): MoveWaypoint => ({ x: P.x, y: P.y, z: Math.round((P.z + Cm) * 100) / 100, pitch: P.pitch, pitch_auto: true });

/** How far back toward the pan axis (from the release point, at the lift's height) the stack's near edge is cleared by
 * RetreatClearCm: the destination's centre ahead of the tool along that way plus the larger half span of the destination
 * and the item (no destination measured: the item's, centred at the release); at least AwayCm. */
export function RetreatCm(Point: { x: number; y: number }, Dest: PointToObjectReply | null | undefined, Item: PointToObjectReply | null | undefined,
  PanAxis: { x: number; y: number } = DefaultPanAxis): number {
  const R = AfterReleaseRules;
  const Dx = PanAxis.x - Point.x, Dy = PanAxis.y - Point.y, L = Math.hypot(Dx, Dy) || 1;
  const Half = (M: PointToObjectReply | null | undefined) => M?.size_cm ? Math.max(M.size_cm.width, M.size_cm.length) / 2 : 0;
  const C = Dest?.center_cm ?? Point;
  const Ahead = ((C.x - Point.x) * Dx + (C.y - Point.y) * Dy) / L;
  return Math.round(Math.max(R.AwayCm, Ahead + Math.max(Half(Dest), Half(Item)) + R.RetreatClearCm) * 100) / 100;
}

const Toward_ = (Up: MoveWaypoint, PanAxis: { x: number; y: number }, Along: number, Side = 0): MoveWaypoint => {
  const Dx = PanAxis.x - Up.x, Dy = PanAxis.y - Up.y, L = Math.hypot(Dx, Dy) || 1;
  return { ...Up, x: Math.round((Up.x + Dx / L * Along - Dy / L * Side) * 100) / 100, y: Math.round((Up.y + Dy / L * Along + Dx / L * Side) * 100) / 100 };
};

/** The default after a release: straight up from the release point (same x, y; the jaws stay open), BackCm toward the
 * pan axis at that height (none: 0), then ready. */
export function LiftAway(Point: MoveWaypoint, LiftCm: number, BackCm = 0, PanAxis: { x: number; y: number } = DefaultPanAxis): Waypoint[] {
  const Up = Up_(Point, LiftCm);
  return BackCm > 0 ? [Up, Toward_(Up, PanAxis, BackCm), { pose: "ready" }] : [Up, { pose: "ready" }];
}

/** Only when the jaws did not open and the head image does not show the item on the destination: open fully, straight
 * up, then AwayCm (or BackCm when farther) toward the pan axis (away from the destination), a ShakeCm side-to-side shake
 * there (twice), ready. */
export function ShakeClear(Point: MoveWaypoint, LiftCm: number, PanAxis: { x: number; y: number } = DefaultPanAxis, BackCm = 0): Waypoint[] {
  const R = AfterReleaseRules, Up = Up_(Point, LiftCm), Away = Math.max(R.AwayCm, BackCm);
  const At = (Along: number, Side: number): MoveWaypoint => Toward_(Up, PanAxis, Along, Side);
  return [{ action: "open", jaws: QuickFacts.MaxJawOpeningCm }, Up, At(Away, 0), At(Away, R.ShakeCm), At(Away, -R.ShakeCm),
    At(Away, R.ShakeCm), At(Away, -R.ShakeCm), At(Away, 0), { pose: "ready" }];
}

export const PlacedSystemPrompt = [
  "You are Clancy, a robot arm with a camera. The arm just opened its jaws to put an item down on a destination.",
  'Look at image 1 (the head camera). Reply with JSON only: {"reasoning": "<one short sentence>", "on_destination": true | false}.',
  "on_destination: true if the item is resting on (or at) the destination; false only if you can clearly see it somewhere else or still in the jaws.",
].join("\n");

export function BuildPlacedMessages(Label: string, DestLabel: string, Image: string): ChatMessage[] {
  return [{ role: "system", content: PlacedSystemPrompt }, { role: "user", content: [
    { type: "text", text: `Item: the ${Label}. Destination: the ${DestLabel}. Is the ${Label} on the ${DestLabel}?` }, { type: "image_url", image_url: { url: Image } }] }];
}

/** on_destination from the reply; unreadable: null (treated as on it: no shake). */
export function ParsePlacedReply(Text: string): boolean | null {
  try { return Bool(Obj(ExtractJson(Text))?.on_destination); } catch { return null; }
}

/** {"continue": true} at a checkpoint. */
export function ContinueReply(Text: string): boolean {
  try { return Obj(ExtractJson(Text))?.continue === true; } catch { return false; }
}

// ---------- the fixed finger beside the item (Aaran 2026-12-12 16:44-16:49: five misses on a Rubik's cube) ----------
// The tool point is the fixed finger's pad and only the moving jaw opens, so a pick at the item's centre brought the fixed
// finger down onto its top. The app places it: the pick's moves at the grasp's x, y (above it, down, the grasp, the lift)
// go to the centre less (the item's half span across the jaws + the clearance) along the jaws' closing axis, and the
// open before the descent is widened to clear the far side. Always from the MEASURED centre, never from Qwen's x, y,
// so an offset Qwen added itself is not doubled.
// The closing axis (sim, CAD FK of gripper_link x at the routes' fixed wrist roll -87.7 deg, 2026-12-12): horizontal,
// the pan axis->item direction turned 90 deg clockwise in the display frame (x, y) -> (y, -x), at any pan.
export const FixedFingerRules = {
  // The pad face to the item's side: the planner's fixed-jaw gap (GraspRules.FixedJawClearanceCm) plus slack for the
  // measurement and the soft finger, about 1.2 cm.
  // 0.3 cm (was GraspRules.FixedJawClearanceCm + 0.5 = 1.2): the pad just beside the item, so the close starts on it.
  ClearanceCm: 0.3,
  // Aaran 2026-12-17 (run 11, 03:44 UTC): the pick sat too far beside the paper ball (1.5 cm closer was too close, run 12; halfway: 0.75); the measured
  // half span runs wide, so the pad comes this much closer than half span + clearance. The jaw opening is unchanged.
  PadInsetCm: 0.75,
  // Only for these items (soft, round: the width reading runs wide); a rigid box like the Rubik's cube keeps the full offset.
  PadInsetLabels: /ball|paper/i,
  // The moving jaw's clearance from the far side while it comes down.
  FarClearanceCm: 1.0,
  // The pick's moves: within this of the grasp's x, y.
  SameSpotCm: 2.0,
  // The grasp's tool z for a tall item (3 cm or more): at most its mid height, at least this over what it stands on.
  AboveSupportCm: 1.0,
  TallCm: 3.0,
  // Home's wrist_roll raw when the closing axis was simulated (2026-12-12, roll -87.7 deg). Home's roll was turned half a
  // turn on 2026-12-14 20:05 (home_preset.json wrist_roll 1529 -> 3570, roll +92 deg), so the "normal" wrist is now the
  // sim's flipped one and "flipped" (-87 deg, 2026-12-16 01:28 run) the sim's normal one: the axis follows the real roll.
  SimHomeRollRaw: 1529,
};

/** Home's wrist_roll raw (back end/home_preset.json): the routes' normal roll (RouteRunner NormalRollDeg). */
export const HomeWristRollRaw: number = (SavedHome as { wrist_roll: number }).wrist_roll;

/** Whether a Home wrist roll (raw) is half a turn from the sim's (FixedFingerRules.SimHomeRollRaw): the jaws then sit on
 * the other sides at the normal wrist. The servo's 4096 counts are one turn. */
export function RollTurned(HomeRollRaw = HomeWristRollRaw): boolean {
  return Math.cos((HomeRollRaw - FixedFingerRules.SimHomeRollRaw) * 2 * Math.PI / 4096) < 0;
}

/** The unit closing axis (from the fixed pad toward the moving jaw) at an item, display frame (x, y), at the sim's roll
 * (Reversed false: roll -87.7 deg) or half a turn from it (Reversed true). */
// Half a turn of roll swaps the fixed and moving jaws' sides: the axis reverses (sim 2026-12-14, CAD FK at the grasp pose:
// the moving jaw's side of the tool point changed sign, -2.27 -> +2.25 cm along it). Which roll a grasp runs at:
// PlaceFixedFinger (the wrist flag and Home's roll, RollTurned). CAD check 2026-12-16 (GripperSamples at the 01:28 run's
// grasp joints): at roll -87.01 the moving jaw sits 7.6 cm along the unreversed axis from the fixed finger, at +92 against it.
export function ClosingAxis(Centre: { x: number; y: number }, PanAxis: { x: number; y: number }, Flipped = false): { x: number; y: number } {
  const Rx = Centre.x - PanAxis.x, Ry = Centre.y - PanAxis.y, L = Math.hypot(Rx, Ry) || 1, S = Flipped ? -1 : 1;
  return { x: S * Ry / L, y: -S * Rx / L };
}

/** Whether the wrist is flipped at waypoint Index (RouteRunner WRIST FLIP): a move's "wrist" sets it and it stays until
 * set again; the ready and home poses bring it back to normal. StartFlipped: the arm's wrist before the route. */
export function WristFlippedAt(Waypoints: Waypoint[], Index: number, StartFlipped = false): boolean {
  let Flipped = StartFlipped;
  for (let I = 0; I <= Index && I < Waypoints.length; I += 1) {
    const W = Waypoints[I];
    if ("x" in W && W.wrist != null) Flipped = W.wrist === "flipped";
    else if ("pose" in W && (W.pose === "ready" || W.pose === "home")) Flipped = false;
  }
  return Flipped;
}

/** The arm's wrist after a run (the last result that says), or Was when none does. */
export function WristAfter(Result: RunRouteReply, Was: boolean): boolean {
  const Said = [...(Result.results ?? [])].reverse().find(R => R.wrist === "flipped" || R.wrist === "normal");
  return Said ? Said.wrist === "flipped" : Was;
}

/** Half the item's footprint span along a unit direction (a width x length rectangle, its long side at yaw_deg). */
export function HalfSpanAlong(Measure: PointToObjectReply, U: { x: number; y: number }): number {
  const S = Measure.size_cm;
  if (!S) return 0;
  const Yaw = (Measure.yaw_deg ?? 0) * Math.PI / 180;
  const Long = { x: Math.cos(Yaw), y: Math.sin(Yaw) };
  const Cos = Math.abs(Long.x * U.x + Long.y * U.y), Sin = Math.abs(Long.x * U.y - Long.y * U.x);
  return (S.length * Cos + S.width * Sin) / 2;
}

/** Aaran 2026-12-12: "always assume something hit": no show stop. A {"pose": "show"} goes straight to the drop (basket);
 * one right before the basket pose is dropped. */
export function DropNotShow(Waypoints: Waypoint[], Basket = true): Waypoint[] {
  const Out: Waypoint[] = [];
  Waypoints.forEach((W, I) => {
    if (!("pose" in W) || W.pose !== "show") { Out.push(W); return; }
    // A place route: the show is simply left out (never the basket).
    if (!Basket) return;
    const Next = Waypoints[I + 1];
    if (!(Next && "pose" in Next && Next.pose === "basket")) Out.push({ pose: "basket" });
  });
  return Out;
}

/** The destination object a task names ("on the cube", "onto X", "next to the cup") when it does not ask for the basket
 * (2026-12-12 17:10 "stack the paper ball on the cube" came back dest basket: the paper looked like trash). Null: the
 * basket is allowed (a clean-up / trash / basket task, or no destination named). */
export function TaskDestination(Task: string): string | null {
  if (/\b(basket|bin|trash|garbage|clean|tidy|throw)\b/i.test(Task)) return null;
  const M = /\b(?:on top of|onto|on|next to|in front of|beside|behind|into|in)\s+(?:the\s+|a\s+|an\s+)?([a-z][\w' -]{0,30}?)(?=$|[.,;!?]|\s+(?:and|then|please)\b)/i.exec(Task.trim());
  if (M) return M[1].trim();
  return /\b(stack|pile)\b/i.test(Task) ? "the item the task stacks it on" : null;
}

/** Why a measurement looks like the item merged with a neighbour (2026-12-12 17:10: a paper ball measured 4.38 x 15.26
 * x 6.43, merged with the cube beside it): another target's centre inside its footprint, or one side over 12 cm and
 * 2.5 times the other. Null: plausible. */
export function LooksMerged(M: PointToObjectReply, Others: (Cm3 | null | undefined)[]): string | null {
  const C = M.center_cm, S = M.size_cm;
  if (!C || !S) return null;
  for (const O of Others) if (O && Math.hypot(O.x - C.x, O.y - C.y) < Math.max(S.length, S.width) / 2)
    return `it measured ${S.width.toFixed(1)} x ${S.length.toFixed(1)} cm with the other target's centre inside it: the two were measured as one`;
  if (S.length > 12 && S.length > 2.5 * S.width) return `it measured ${S.width.toFixed(1)} x ${S.length.toFixed(1)} cm, which looks like it merged with something next to it`;
  return null;
}

export type FixedFingerPlacement = { Waypoints: Waypoint[]; Note: string | null };

/** Qwen's waypoints with the pick placed so the fixed finger comes down beside the item (see above). Unchanged when the
 * route has no close after a move, or the item has no measured centre. */
export function PlaceFixedFinger(Waypoints: Waypoint[], Measure: PointToObjectReply, StartFlipped = false, HomeRollRaw = HomeWristRollRaw, Label = ""): FixedFingerPlacement {
  const C = Measure.center_cm;
  const Close = Waypoints.findIndex(W => "action" in W && W.action === "close");
  if (!C || Close < 1) return { Waypoints, Note: null };
  let GraspAt = -1;
  for (let I = Close - 1; I >= 0; I -= 1) if ("x" in Waypoints[I]) { GraspAt = I; break; }
  if (GraspAt < 0) return { Waypoints, Note: null };
  const Grasp = Waypoints[GraspAt] as Extract<Waypoint, { x: number }>;
  const Pan = Measure.reach?.pan_axis_cm ?? { x: -13.3, y: 0 };
  // The closing axis at the grasp's real wrist roll: the flag (flipped: Home's roll + half a turn) and Home's own roll
  // (2026-12-16 01:28: Home turned half a turn since the sim, so the flipped grasp's pad went to the moving jaw's side,
  // 3.45 cm off the paper ball, and the jaws closed empty at 1.27 cm).
  const Flipped = WristFlippedAt(Waypoints, GraspAt, StartFlipped);
  const U = ClosingAxis(C, Pan, Flipped !== RollTurned(HomeRollRaw));
  const Half = HalfSpanAlong(Measure, U);
  const R = FixedFingerRules;
  // Aaran 2026-12-12 (the always-on offset threw a paper pick off): keep Qwen's grasp point and only move it when the
  // fixed tip would come down INSIDE the item's footprint below its top. Then it moves the least distance, along the
  // closing axis only, to just outside the footprint (plus the clearance) on the fixed-finger side.
  if (!FixedTipPenetrates(Grasp, Measure)) return { Waypoints, Note: null };
  const Along = (Grasp.x - C.x) * U.x + (Grasp.y - C.y) * U.y;
  const Inset = R.PadInsetLabels.test(Label) ? R.PadInsetCm : 0;
  const Offset = Math.max(0, Half + R.ClearanceCm - Inset);
  const Shift = -Offset - Along;
  const Pad = { x: Math.round((Grasp.x + U.x * Shift) * 100) / 100, y: Math.round((Grasp.y + U.y * Shift) * 100) / 100 };
  // The jaws open past the far side: the pad's gap to the item, the item, the far clearance.
  const Need = Math.min(Math.round((R.ClearanceCm + 2 * Half + R.FarClearanceCm) * 100) / 100, QuickFacts.MaxJawOpeningCm);
  const Height = Measure.size_cm?.height ?? 0;
  const Bottom = Measure.support_z_cm ?? (Measure.top_z_cm != null ? Measure.top_z_cm - Height : null);
  const Mid = Measure.top_z_cm != null ? Measure.top_z_cm - Height / 2 : null;
  // The pick segment: from after the last pose/open-free stretch before the grasp to the first pose after the close.
  let From = GraspAt;
  while (From > 0 && !("pose" in Waypoints[From - 1])) From -= 1;
  let To = Close;
  while (To + 1 < Waypoints.length && !("pose" in Waypoints[To + 1])) To += 1;
  const Out = Waypoints.map((W, I) => {
    if (I < From || I > To) return W;
    if ("x" in W && Math.hypot(W.x - Grasp.x, W.y - Grasp.y) <= R.SameSpotCm) {
      const Moved = { ...W, x: Math.round((W.x + U.x * Shift) * 100) / 100, y: Math.round((W.y + U.y * Shift) * 100) / 100 };
      if (I === GraspAt && Height >= R.TallCm && Mid != null) {
        let Z = Math.min(W.z, Mid);
        if (Bottom != null) Z = Math.max(Z, Bottom + R.AboveSupportCm);
        Moved.z = Math.round(Z * 100) / 100;
      }
      if (I < Close && Moved.jaws != null && Moved.jaws < Need) Moved.jaws = Need;
      return Moved;
    }
    if (I < Close && "action" in W && W.action === "open" && W.jaws < Need) return { ...W, jaws: Need };
    return W;
  });
  // No open before the descent at all: one at the segment's start.
  const Opened = Out.slice(From, GraspAt + 1).some(W => ("action" in W && W.action === "open") || ("x" in W && W.jaws != null));
  if (!Opened) Out.splice(From, 0, { action: "open", jaws: Need });
  return { Waypoints: Out, Note: `fixed tip would land on the item: pick moved ${Math.abs(Shift).toFixed(2)} cm to (${Pad.x.toFixed(2)}, ${Pad.y.toFixed(2)})${Flipped ? " (wrist flipped)" : ""}, `
    + `just beside it (centre ${C.x.toFixed(2)}, ${C.y.toFixed(2)}); jaws open at least ${Need.toFixed(2)} cm` };
}

/** The fixed tip's pad margin for the inside test: the pad's half width. */
export const FixedTipMarginCm = 0.5;

/** True when the fixed tip at the grasp would come down inside the item's measured footprint (its size_cm rectangle at
 * yaw_deg, grown by the pad's half width) and below its top: it would land on the item instead of beside it. */
export function FixedTipPenetrates(Grasp: { x: number; y: number; z: number }, Measure: PointToObjectReply): boolean {
  const C = Measure.center_cm, S = Measure.size_cm;
  if (!C || !S) return false;
  if (Measure.top_z_cm != null && Grasp.z >= Measure.top_z_cm) return false;
  const Yaw = (Measure.yaw_deg ?? 0) * Math.PI / 180;
  const Dx = Grasp.x - C.x, Dy = Grasp.y - C.y;
  const A = Dx * Math.cos(Yaw) + Dy * Math.sin(Yaw), B = -Dx * Math.sin(Yaw) + Dy * Math.cos(Yaw);
  return Math.abs(A) <= S.length / 2 + FixedTipMarginCm && Math.abs(B) <= S.width / 2 + FixedTipMarginCm;
}

// PITCH AUTO ON EVERY MOVE BUT THE GRASP (stack runs 2026-12-17 19:46-19:50 UTC: 9 refusals in 4 items, all "IK target is
// unreachable at this wrist angle ... wrist X deg reaches this point" at hovers, lifts, carries and a release 33-35 cm out;
// each cost a Qwen re-plan of about 3 s, and the 19:49:15 item ended "failed" on its 4th): the bridge solves such a move at
// the nearest pitch that reaches it (RouteRunner PITCH AUTO), the asked pitch when it does. The grasp (the last move before
// a close) keeps its pitch exactly: a refusal there still comes back to Qwen.
export function TravelPitchAuto(Waypoints: Waypoint[]): Waypoint[] {
  const Grasps = new Set<number>();
  Waypoints.forEach((W, I) => {
    if (!("action" in W) || W.action !== "close") return;
    for (let J = I - 1; J >= 0; J -= 1) {
      const P = Waypoints[J];
      if ("x" in P) { Grasps.add(J); break; }
      if (!("action" in P)) break;
    }
  });
  return Waypoints.map((W, I) => ("x" in W && !Grasps.has(I) && W.pitch_auto !== true ? { ...W, pitch_auto: true } : W));
}

// ---------- the show check (Aaran 2026-12-11 21:50) ----------
// After a close, the route's {"pose": "show"} holds the item up level in front of the camera and stops ("show_check").
// One short look decides: held, the rest of the route (basket, open, ready) runs as Qwen wrote it; not held, a re-plan.

export const HeldSystemPrompt = [
  "You are Clancy, a robot arm with a camera. The arm just closed its jaws on an item and lifted it up in front of the camera.",
  'Look at the jaws in the image. Reply with JSON only: {"reasoning": "<one short sentence>", "held": true | false}.',
  "held: true only if you can see the item between the jaws (or hanging from them); false if the jaws are empty or the item is still on the desk.",
].join("\n");

export function BuildHeldMessages(Label: string, Image: string, Hint: string, Wrist: WristFrame | null = null): ChatMessage[] {
  const Note = Wrist ? ` ${WristImageNote} The wrist close-up is the better view of the jaws.` : "";
  return [{ role: "system", content: HeldSystemPrompt }, { role: "user", content: [
    { type: "text", text: `Item: the ${Label}. ${Hint} Is it held in the jaws?${Note}` }, ...ImageParts(Image, Wrist)] }];
}

export function ParseHeldReply(Text: string): Parsed<{ Held: boolean; Reasoning: string }> {
  let Data: Record<string, unknown> | null;
  try { Data = Obj(ExtractJson(Text)); } catch (Failure) { return { Ok: false, Error: (Failure as Error).message }; }
  // Qwen sometimes answers "yes"/"no", "True", or uses "is_held": read those too.
  const Raw = Data ? (Data.held ?? Data.is_held ?? Data.holding) : null;
  const Word = typeof Raw === "string" ? Raw.trim().toLowerCase() : Raw;
  const Held = Word === "yes" || Word === "held" ? true : Word === "no" || Word === "not held" ? false : Bool(Word);
  if (Held == null) return { Ok: false, Error: "held must be true or false" };
  return { Ok: true, Value: { Held, Reasoning: typeof Data!.reasoning === "string" ? Data!.reasoning.trim() : "" } };
}

/** What the close told (a hint for the show check): jaws gap, grip load, the bridge's guess. */
export function GripHint(Result: RunRouteReply): string {
  const Close = [...(Result.results ?? [])].reverse().find(R => R.jaws_cm != null || R.jaws_empty != null);
  if (!Close) return "";
  const Parts = [Close.jaws_cm != null ? `the jaws closed to ${Number(Close.jaws_cm).toFixed(2)} cm (a full close is ${QuickFacts.FullCloseGapCm} cm)` : "",
    Close.grip_load_percent != null ? `grip load ${Close.grip_load_percent}%` : "",
    Close.jaws_empty === true ? "nothing stopped the jaws (probably empty)" : Close.jaws_empty === false ? "something stopped the jaws" : ""].filter(Boolean);
  return Parts.length ? `Hint from the gripper: ${Parts.join(", ")}.` : "";
}

// ---------- parsing ----------

/** The first balanced {...} in a reply (fences, prose and trailing text around it are dropped), parsed. */
export function ExtractJson(Text: string): unknown {
  const Clean = Text.replace(/```(?:json)?/gi, "");
  const Start = Clean.indexOf("{");
  if (Start < 0) throw new Error("no JSON object in the reply");
  let Depth = 0, InString = false, Escaped = false;
  for (let At = Start; At < Clean.length; At += 1) {
    const C = Clean[At];
    if (InString) { if (Escaped) Escaped = false; else if (C === "\\") Escaped = true; else if (C === "\"") InString = false; continue; }
    if (C === "\"") InString = true;
    else if (C === "{") Depth += 1;
    else if (C === "}" && --Depth === 0) {
      const Body = Clean.slice(Start, At + 1);
      try { return JSON.parse(Body); } catch {
        // Trailing commas are the usual slip.
        return JSON.parse(Body.replace(/,\s*([}\]])/g, "$1"));
      }
    }
  }
  throw new Error("the reply's JSON is cut off");
}

const IsNum = (Value: unknown): Value is number => typeof Value === "number" && Number.isFinite(Value);
const Obj = (Value: unknown): Record<string, unknown> | null => Value && typeof Value === "object" && !Array.isArray(Value) ? Value as Record<string, unknown> : null;
const Bool = (Value: unknown): boolean | null => Value === true || Value === "true" ? true : Value === false || Value === "false" ? false : null;

export type LookReply = { Reasoning: string; PreviousGone: boolean | null } & (
  | { Done: true; Summary: string }
  | { Done: false; Label: string; Point: [number, number]; Trash: boolean; Dest: QuickDest; Step?: string; Targets?: { Label: string; Point: [number, number] }[] });
/** Where the item goes: the basket, or on top of another item / a desk spot at a 0-1000 grid point. */
export type QuickDest = { Kind: "basket" } | { Kind: "on" | "at"; Label: string; Point: [number, number] };

function ParseDest(Value: unknown): QuickDest | string {
  if (Value == null || Value === "basket") return { Kind: "basket" };
  const D = Obj(Value);
  if (!D) return typeof Value === "string" ? { Kind: "basket" } : "dest must be \"basket\" or an object";
  const Kind = Array.isArray(D.on_point) ? "on" : Array.isArray(D.at_point) ? "at" : null;
  if (!Kind) return D.basket === true || D.kind === "basket" ? { Kind: "basket" } : "dest needs on_point or at_point [x, y]";
  const P = (Kind === "on" ? D.on_point : D.at_point) as unknown[];
  if (P.length !== 2 || !P.every(IsNum) || (P as number[]).some(V => V < 0 || V > 1000)) return "dest point must be [x, y] on the 0-1000 grid";
  return { Kind, Label: typeof D.label === "string" && D.label.trim() ? D.label.trim() : Kind === "on" ? "item" : "spot", Point: [P[0] as number, P[1] as number] };
}
export type Parsed<T> = { Ok: true; Value: T } | { Ok: false; Error: string };

export function ParseLookReply(Text: string): Parsed<LookReply> {
  let Data: Record<string, unknown> | null;
  try { Data = Obj(ExtractJson(Text)); } catch (Failure) { return { Ok: false, Error: (Failure as Error).message }; }
  if (!Data) return { Ok: false, Error: "the reply is not a JSON object" };
  const Reasoning = typeof Data.reasoning === "string" ? Data.reasoning.trim() : "";
  const PreviousGone = Bool(Data.previous_gone);
  if (Bool(Data.done) === true) {
    const Summary = typeof Data.summary === "string" && Data.summary.trim() ? Data.summary.trim() : Reasoning || "Done.";
    return { Ok: true, Value: { Done: true, Reasoning, PreviousGone, Summary } };
  }
  // THE GENERAL STEP (Aaran 2026-12-12 "make sure Clancy is GENERAL"): a step and 0-3 targets to measure.
  if (typeof Data.step === "string" || Array.isArray(Data.targets)) {
    const Step = typeof Data.step === "string" && Data.step.trim() ? Data.step.trim() : "the next step";
    const Raw = Array.isArray(Data.targets) ? Data.targets : [];
    if (Raw.length > 3) return { Ok: false, Error: "at most 3 targets" };
    const Targets: { Label: string; Point: [number, number] }[] = [];
    for (const [Index, Each] of Raw.entries()) {
      const T = Obj(Each), P = T?.point;
      if (!T || !Array.isArray(P) || P.length !== 2 || !P.every(IsNum) || (P as number[]).some(V => V < 0 || V > 1000))
        return { Ok: false, Error: `targets[${Index}].point must be [x, y] on the 0-1000 grid` };
      Targets.push({ Label: typeof T.label === "string" && T.label.trim() ? T.label.trim() : `target ${Index + 1}`, Point: [P[0] as number, P[1] as number] });
    }
    return { Ok: true, Value: { Done: false, Reasoning, PreviousGone, Label: Targets[0]?.Label ?? Step, Point: Targets[0]?.Point ?? [500, 500], Trash: true,
      Dest: { Kind: "basket" }, Step, Targets } };
  }
  const Target = Obj(Data.target);
  if (!Target) return { Ok: false, Error: "no target (and done is not true)" };
  const Point = Target.point;
  if (!Array.isArray(Point) || Point.length !== 2 || !Point.every(IsNum)) return { Ok: false, Error: "target.point must be [x, y] numbers" };
  const [X, Y] = Point as number[];
  if (X < 0 || X > 1000 || Y < 0 || Y > 1000) return { Ok: false, Error: "target.point is off the 0-1000 grid" };
  const Label = typeof Target.label === "string" && Target.label.trim() ? Target.label.trim() : "item";
  const Dest = ParseDest(Data.dest ?? Target.dest);
  if (typeof Dest === "string") return { Ok: false, Error: Dest };
  return { Ok: true, Value: { Done: false, Reasoning, PreviousGone, Label, Point: [X, Y], Trash: (Bool(Target.move) ?? Bool(Target.trash)) !== false, Dest } };
}

export type RouteReply = { Reasoning: string; Waypoints: Waypoint[] };

/** One waypoint checked for shape only; its numbers are kept exactly. */
export function CheckWaypoint(Value: unknown, Index: number): string | null {
  const W = Obj(Value);
  if (!W) return `waypoint ${Index} is not an object`;
  if ("pose" in W) return W.pose === "basket" || W.pose === "ready" || W.pose === "home" || W.pose === "show" ? null : `waypoint ${Index}: unknown pose ${String(W.pose)}`;
  if ("action" in W) {
    if (W.action === "close") return W.grip === "gentle" || W.grip === "normal" ? null : `waypoint ${Index}: close needs grip "gentle" or "normal"`;
    if (W.action === "open") return IsNum(W.jaws) ? null : `waypoint ${Index}: open needs jaws (cm)`;
    if (W.action === "checkpoint") return null;
    if (W.action === "press_down") {
      if ("max_cm" in W && !(IsNum(W.max_cm) && W.max_cm > 0 && W.max_cm <= 6)) return `waypoint ${Index}: press_down max_cm must be a number over 0, at most 6`;
      const Given = ["x", "y", "z", "pitch"].filter(Key => W[Key] != null);
      if (Given.length && (Given.length < 4 || Given.some(Key => !IsNum(W[Key])))) return `waypoint ${Index}: press_down needs x, y, z and pitch together as numbers, or none`;
      return null;
    }
    return `waypoint ${Index}: unknown action ${String(W.action)}`;
  }
  for (const Key of ["x", "y", "z", "pitch"]) if (!IsNum(W[Key])) return `waypoint ${Index}: ${Key} must be a number`;
  if ("jaws" in W && !IsNum(W.jaws)) return `waypoint ${Index}: jaws must be a number`;
  if ("wrist" in W && W.wrist != null && W.wrist !== "normal" && W.wrist !== "flipped") return `waypoint ${Index}: wrist must be "normal" or "flipped"`;
  return null;
}

export function ParseRouteReply(Text: string): Parsed<RouteReply> {
  let Data: Record<string, unknown> | null;
  try { Data = Obj(ExtractJson(Text)); } catch (Failure) { return { Ok: false, Error: (Failure as Error).message }; }
  if (!Data) return { Ok: false, Error: "the reply is not a JSON object" };
  if (!Array.isArray(Data.waypoints) || !Data.waypoints.length) return { Ok: false, Error: "no waypoints" };
  // An open with no jaws (Muse Glimmer 1.5 leaves it out, 2026-12-20): as wide as the route last opened them, else 6 cm.
  let LastJaws = 6;
  for (const Each of Data.waypoints) {
    const W = Obj(Each);
    if (!W) continue;
    if (W.action === "open" && W.jaws == null) W.jaws = LastJaws;
    else if (IsNum(W.jaws)) LastJaws = W.jaws as number;
  }
  for (let Index = 0; Index < Data.waypoints.length; Index += 1) {
    const Problem = CheckWaypoint(Data.waypoints[Index], Index);
    if (Problem) return { Ok: false, Error: Problem };
  }
  return { Ok: true, Value: { Reasoning: typeof Data.reasoning === "string" ? Data.reasoning.trim() : "", Waypoints: Data.waypoints as Waypoint[] } };
}

/** A waypoint list in one compact readable line ("(1.00, 20.00, 8.00) p-90 j6 → close normal → basket"). */
export function WaypointsLine(Waypoints: Waypoint[]): string {
  return Waypoints.map(W => "pose" in W ? W.pose : "action" in W ? (W.action === "close" ? `close ${W.grip}` : W.action === "checkpoint" ? "checkpoint" : `open ${W.jaws}`)
    : `(${W.x}, ${W.y}, ${W.z}) p${W.pitch}${W.jaws != null ? ` j${W.jaws}` : ""}${W.wrist ? ` wrist ${W.wrist}` : ""}${W.look_after ? " look" : ""}`).join(" → ");
}

// ---------- the loop ----------

// Wrist: the wrist camera's frame taken with it (null or absent: none fresh; everything runs as before without it).
export type QuickFrame = { Image: string; Width: number; Height: number; Mirrored: boolean; Seq: number | null; Wrist?: WristFrame | null };
export type QuickTiming = { look_ms: number; measure_ms: number; route_ms: number; motion_ms: number; total_ms: number };
export type QuickItem = { Index: number; Label: string; Trash: boolean; Outcome: "attempted" | "failed" | "missed" | "kept" | "unmeasured"; Replans: number; Timing: QuickTiming; Note: string };

export type QuickEvent =
  | { Kind: "look"; Item: number; Try: number; Reply: LookReply; Ms: number; Wrist: WristUse }
  | { Kind: "bad_reply"; Item: number; Stage: "look" | "route"; Error: string; Reply: string }
  | { Kind: "measure"; Item: number; Label: string; Pixel: [number, number]; Reply: PointToObjectReply; Ms: number }
  | { Kind: "route"; Item: number; Plan: number; Reply: RouteReply; Ms: number; Wrist?: WristUse }
  | { Kind: "run"; Item: number; Plan: number; Reply: RunRouteReply; Ms: number }
  | { Kind: "held"; Item: number; Plan: number; Held: boolean; Reasoning: string; Ms: number; Wrist: WristUse }
  | { Kind: "rehome"; Item: number; Why: string; Seq: number | null }
  | { Kind: "placed"; Item: number; Plan: number; Note: string; Waypoints: Waypoint[] }
  | { Kind: "item_end"; Item: QuickItem }
  | { Kind: "done"; Summary: string; Items: QuickItem[] };

export type QuickDeps = {
  Ask(Messages: ChatMessage[], Signal: AbortSignal): Promise<string>;
  Capture(): Promise<QuickFrame | null>;
  Bridge: QuickBridge;
  Signal: AbortSignal;
  Emit(Event: QuickEvent): void;
  Now?: () => number;
  Arm?: "right" | "left";
  /** A wait between captures while waiting for a frame newer than the arm's arrival at Home (tests pass a no-op). */
  Sleep?: (Ms: number) => Promise<void>;
};

// Moved: items a later look confirmed gone (previous_gone true).
export type QuickOutcome = { Ended: "done" | "stopped" | "item_limit" | "error"; Summary: string; Items: QuickItem[]; Moved: number };

const Stopped = (Signal: AbortSignal) => { if (Signal.aborted) throw new QuickStop(); };
class QuickStop extends Error { constructor() { super("stopped"); } }
/** The pixel of a 0-1000 grid point in the image Qwen saw (mirrored or not: the request says which, and the bridge un-mirrors). */
/** The capture pixel of a 0-1000 grid point (un-mirrored: the bridge measures in the camera's own frame). */
// A look step that only searches (scan, search, locate...: nothing picked, placed, pushed or touched): never run as an arm move.
export function SearchStep(Step: string): boolean {
  return /\b(scan|scanning|search|searching|survey|explore|locate|look (?:around|for))\b/i.test(Step)
    && !/\b(pick|grab|take|lift|put|place|stack|push|slide|carry|touch|press|drop|hand|wave|point at)\b/i.test(Step);
}

export function GridToPixel(Point: [number, number], Frame: { Width: number; Height: number }): [number, number] {
  return [Math.round(Point[0] / 1000 * Frame.Width * 10) / 10, Math.round(Point[1] / 1000 * Frame.Height * 10) / 10];
}

/** Whether a route result means the item's route finished. */
export function RouteFinished(Result: RunRouteReply): boolean {
  return Result.ok && !Result.refused && Result.stopped_at == null && !Result.stop_reason;
}

type Attempt = { Label: string; Center: Cm3 | null; Fails: number };

/** The attempt at the same item: within 4 cm of where it was measured, else (no centre) the same label. */
function FindAttempt(Attempts: Attempt[], Label: string, Center: Cm3 | null): Attempt | null {
  for (const A of Attempts) {
    if (Center && A.Center) { if (Math.hypot(Center.x - A.Center.x, Center.y - A.Center.y) <= 4) return A; }
    else if (A.Label.toLowerCase() === Label.toLowerCase()) return A;
  }
  // A missed item may have been nudged more than 4 cm: the same label is still the same attempt.
  return Attempts.find(A => A.Fails > 0 && A.Label.toLowerCase() === Label.toLowerCase()) ?? null;
}

/** Why a measured item is out of the arm's reach (farther than QuickFacts.MaxReachCm from the pan axis, or no pitch
 * reaches its grasp), or null when it may be reachable. */
export function OutOfReach(Measure: PointToObjectReply): string | null {
  const Reach = Measure.reach;
  if (!Reach || Reach.error) return null;
  // Just past the cutoff, the bridge's own reach check decides (2026-12-16 20:41: the ball 45.14 cm out, grasp pitch -22
  // and lift -11.7 reachable per the bridge, but the 45 cm cutoff ended the task without trying).
  const BridgeReaches = Reach.grasp?.steepest_pitch != null && Reach.lift?.steepest_pitch != null;
  if (Reach.distance_cm != null && Reach.distance_cm > QuickFacts.MaxReachCm
    && !(BridgeReaches && Reach.distance_cm <= QuickFacts.MaxReachCm + QuickFacts.ReachMarginCm))
    return `${Reach.distance_cm.toFixed(0)} cm from the arm's pan axis, beyond its ${QuickFacts.MaxReachCm} cm reach`;
  if (Reach.grasp && Reach.grasp.steepest_pitch == null && Reach.lift && Reach.lift.steepest_pitch == null) return "out of the arm's reach (no wrist pitch reaches it)";
  return null;
}

function FailedLines(Attempts: Attempt[]): string[] {
  // No positions: a miss may have moved the item (Aaran 2026-12-12: a nudged item was retried at its old position).
  return Attempts.filter(A => A.Fails > 0).map(A => `the ${A.Label} failed ${A.Fails} time${A.Fails > 1 ? "s" : ""}`
    + (A.Fails >= QuickLimits.MaxItemFails ? " (skip it: leave it where it is)" : " (try it again if it is still there)"));
}

/** The reasoning line a loop event carries for the AI card's reasoning list (lib/AiReasoning.ts), or null. */
export function QuickReasoning(E: QuickEvent): string | null {
  if (E.Kind === "look") {
    if (E.Reply.Done) return [E.Reply.Reasoning, `Done: ${E.Reply.Summary}`].filter(Boolean).join(" ");
    return E.Reply.Reasoning ? `Item ${E.Item}, ${E.Reply.Label}: ${E.Reply.Reasoning}` : null;
  }
  if (E.Kind === "route") return E.Reply.Reasoning ? `Item ${E.Item} route ${E.Plan}${E.Plan > 1 ? " (re-plan)" : ""}: ${E.Reply.Reasoning}` : null;
  return null;
}

function LastGrip(Results: RouteStepResult[] | undefined): { GripLoad: number | null; JawsEmpty: boolean | null } {
  let GripLoad: number | null = null, JawsEmpty: boolean | null = null;
  for (const R of Results ?? []) { if (R.grip_load != null) GripLoad = R.grip_load; if (R.jaws_empty != null) JawsEmpty = R.jaws_empty; }
  return { GripLoad, JawsEmpty };
}

export async function RunClancyQuick(Task: string, Deps: QuickDeps): Promise<QuickOutcome> {
  const Now = Deps.Now ?? (() => performance.now());
  const Arm = Deps.Arm ?? "right";
  const Items: QuickItem[] = [];
  const Handled: string[] = [];
  let Previous: PreviousItem | null = null;
  // Each item tried: a failed route, or a finished one whose next look still sees it (previous_gone false), is a failure.
  // After QuickLimits.MaxItemFails failures it is skipped. Pending: the attempt the next look confirms or not.
  const Attempts: Attempt[] = [];
  // HeldLabel: the item the arm may still hold (a close completed, no release seen): every look is told.
  let HeldLabel: string | null = null;
  // The arm's wrist roll after the last route (its results' "wrist"): flipped, the next pick's closing axis reverses.
  let WristFlipped = false;
  // Holding: a close completed and the item was not released (its grasp offset and place target).
  // Up: the tool's height above the held item's bottom (GraspUp), for the release floor over the destination.
  type HeldState = { Along: number; Flipped: boolean; Dest: PointToObjectReply | null; Up?: number | null };
  // The held item from the close's result: its centre from the pad (HeldAlong, the closed gap) and the wrist it is held at.
  const HeldFrom = (Way_: Waypoint[], Measure: PointToObjectReply, Result_: RunRouteReply, StartFlipped: boolean) => {
    const Close_ = Way_.findIndex(W => "action" in W && W.action === "close");
    const Jaws = (Result_.results ?? []).find(R => R.index === Close_)?.jaws_cm ?? null;
    const Grip = HeldAlong(Way_, Measure, StartFlipped, Jaws);
    return { Along: Grip?.Along ?? 0, Flipped: Grip?.Flipped ?? StartFlipped };
  };
  let Held = null as HeldState | null;
  // The last move a route reached (a release part may have none of its own: the open where the arm stands).
  let LastMove: MoveWaypoint | null = null;
  let Pending: Attempt | null = null, Moved = 0, PendingWhere = "moved to the basket", PendingGrasp = true, LastClosed = true;
  const Ask = async (Messages: ChatMessage[]) => { Stopped(Deps.Signal); const Reply = await Deps.Ask(Messages, Deps.Signal); Stopped(Deps.Signal); return Reply; };
  const Capture = async () => { Stopped(Deps.Signal); const Frame = await Deps.Capture(); Stopped(Deps.Signal); return Frame; };
  // PARK (Aaran 2026-12-11 21:21: a task that gave up left the arm hovering over the cash): Away while a route moved the
  // arm and did not finish (a finished route ends at ready). A failed item parks at ready (out of the camera's view of
  // the desk) before the next look; the task ending (done, item limit, error; not Stop) parks at Home.
  let Away = false, ItemAt = 0;
  const Park = async (Pose: "ready" | "home", Force = false) => {
    if ((!Away && !Force) || Deps.Signal.aborted) return;
    const T = Now();
    try {
      const Result = await Deps.Bridge.RunRoute({ arm: Arm, waypoints: [{ pose: Pose }] }, Deps.Signal);
      Deps.Emit({ Kind: "run", Item: ItemAt, Plan: 0, Reply: Result, Ms: Now() - T });
      WristFlipped = WristAfter(Result, WristFlipped);
      if (RouteFinished(Result)) Away = false;
    } catch { /* the task's own ending is reported; parking is best effort */ }
  };
  // AFTER A MISS (Aaran 2026-12-12: a nudged item was retried at its old position): the arm goes Home, out of the
  // camera's way, and the next look uses a frame captured after it got there (a depth seq newer than the first one read
  // at Home); the look and the measurement are new, and the route is planned from them alone (Retry).
  const Sleep = Deps.Sleep ?? ((Ms: number) => new Promise<void>(Done => setTimeout(Done, Ms)));
  let NextFrame: QuickFrame | null = null, Retry: string | null = null;
  const Rehome = async (Item: number, Label: string, Why: string) => {
    await Park("home", true);
    Stopped(Deps.Signal);
    const AtHome = await Capture();
    let Frame = AtHome;
    for (let Wait = 0; Wait < 40; Wait += 1) {
      await Sleep(50);
      Frame = await Capture();
      // Without a seq one more capture after the wait is all that can be told.
      if (!Frame || AtHome?.Seq == null || Frame.Seq == null || Frame.Seq > AtHome.Seq) break;
    }
    NextFrame = Frame;
    Retry = Label;
    Previous = null;
    Deps.Emit({ Kind: "rehome", Item, Why, Seq: Frame?.Seq ?? null });
  };
  // A DESTINATION-ONLY LOOK while holding: Qwen points only at where the held item goes; measured on that frame.
  const LookForDest = async (ItemNo: number, Label: string, Goes: string, Item: PointToObjectReply, Timing: QuickTiming): Promise<PointToObjectReply | null> => {
    for (let Try = 0; Try < 2; Try += 1) {
      const Frame = await Capture();
      if (!Frame) return null;
      let T = Now();
      const Text = await Ask([{ role: "system", content: LookSystemPrompt }, { role: "user", content: [
        { type: "text", text: `Task: ${Task}\nYou are holding the ${Label} in the jaws (it is not on the desk). Point ONLY at where it goes: the ${Goes}. `
          + `Reply {"reasoning": "...", "previous_gone": true, "done": false, "step": "carry the ${Label} to the ${Goes}", "targets": [{"label": "${Goes}", "point": [x, y]}]}.` },
        { type: "image_url", image_url: { url: Frame.Image } }] }]);
      Timing.look_ms += Now() - T;
      const Look = ParseLookReply(Text);
      const Spot = Look.Ok && !Look.Value.Done ? ((Look.Value.Targets ?? [])[(Look.Value.Targets ?? []).length - 1]?.Point ?? Look.Value.Point) : null;
      if (!Spot) continue;
      const At = GridToPixel(Spot, Frame);
      T = Now();
      const M = await Deps.Bridge.PointToObject({ u: At[0], v: At[1], arm: Arm, ...(Frame.Seq != null ? { seq: Frame.Seq } : {}),
        mirrored: Frame.Mirrored, image_width: Frame.Width, image_height: Frame.Height }, Deps.Signal);
      Timing.measure_ms += Now() - T;
      Stopped(Deps.Signal);
      Deps.Emit({ Kind: "measure", Item: ItemNo, Label: `destination: ${Goes}`, Pixel: At, Reply: M, Ms: Now() - T });
      if (M.ok && M.center_cm && !OutOfReach(M)) return M;
    }
    return null;
  };
  // MEASURE FAILURES IN A ROW (QuickLimits.MaxMeasureFails): looks whose targets the bridge could not measure (not ok),
  // across items; any look whose targets all measured resets it. GiveUp: the task's end reason once it reaches the limit.
  let MeasureFails = 0;
  let GiveUp: string | null = null;
  // ITEMS IN A ROW WITH NO USABLE TARGET (QuickLimits.MaxUnusableItems): measured or not, out of reach, merged, given up.
  let UnusableItems = 0;
  const MeasureFailed = (Labels: string[], Why: string) => {
    MeasureFails += 1;
    if (MeasureFails >= QuickLimits.MaxMeasureFails)
      GiveUp = `Could not measure ${Labels.map(L => `the ${L}`).join(" and ")} ${MeasureFails} times in a row (last: ${Why}): ended instead of starting another item.`;
  };
  const RetryNote = (Label: string) => `The last try at the ${Label} missed; it may have moved. This image was taken after the miss: find the ${Label} again wherever it is now`
    + " (or point at another item, or say done).";
  try {
    for (let ItemNo = 1; ItemNo <= QuickLimits.MaxItems; ItemNo += 1) {
      ItemAt = ItemNo;
      const Start = Now();
      const Timing: QuickTiming = { look_ms: 0, measure_ms: 0, route_ms: 0, motion_ms: 0, total_ms: 0 };
      // 1-2: look & point, measure (with retries).
      let Feedback: string | null = Retry ? RetryNote(Retry) : null, Fails = 0, BadReplies = 0, BasketAsks = 0, MergeAsks = 0, AskedHeldDone = false, DestAsked = false, SameAsks = 0;
      let Retrying = Retry;
      Retry = null;
      let Target: { Label: string; Trash: boolean; Measure: PointToObjectReply; Dest: DestFacts; Step?: string; Targets?: StepTarget[] } | null = null;
      let Kept: { Label: string; Why: string } | null = null;
      // Why this item's last point could not be used (the item's note when none could).
      let LastWhy: string | null = null;
      for (let Try = 1; !Target; Try += 1) {
        const Frame = NextFrame ?? await Capture();
        NextFrame = null;
        if (!Frame) throw new Error("no camera frame");
        let T = Now();
        const Text = await Ask(BuildLookMessages({ Task, Image: Frame.Image, Width: Frame.Width, Height: Frame.Height, Previous, Handled, Feedback, Failed: FailedLines(Attempts), Holding: HeldLabel, Wrist: Frame.Wrist ?? null }));
        Timing.look_ms += Now() - T;
        const Parsed = ParseLookReply(Text);
        if (!Parsed.Ok) {
          Deps.Emit({ Kind: "bad_reply", Item: ItemNo, Stage: "look", Error: Parsed.Error, Reply: Text });
          if (++BadReplies > QuickLimits.MaxBadReplies) throw new Error(`Qwen's reply could not be read: ${Parsed.Error}`);
          Feedback = `Your last reply could not be read (${Parsed.Error}). Reply with the JSON only.`;
          continue;
        }
        const Look = Parsed.Value;
        // No previous item: previous_gone means nothing (shown as nothing).
        Deps.Emit({ Kind: "look", Item: ItemNo, Try, Reply: Previous ? Look : { ...Look, PreviousGone: null }, Ms: Now() - T, Wrist: WristUseOf(Frame.Wrist) });
        if (Pending) {
          const Missed = Pending;
          Pending = null;
          if (Look.PreviousGone === true) { Handled.push(`${Missed.Label} (${PendingWhere}: done, leave it there)`); Moved += 1; }
          else if (Look.PreviousGone === false && !PendingGrasp) {
            // A step that grasped nothing (a push, a touch): counted, and this look goes on (nothing was dropped).
            Missed.Fails += 1;
            Feedback = `The last step ("${PendingWhere}") did not work: try it again (differently) or choose another step.`;
          }
          else if (Look.PreviousGone === false && HeldLabel) {
            // Possibly still in the jaws: never a Home trip with it (live 2026-12-12 17:34); this look goes on.
          }
          else if (Look.PreviousGone === false) {
            // A miss: Home first, then this look is thrown away for a new one on a frame taken at Home.
            Missed.Fails += 1;
            await Rehome(ItemNo, Missed.Label, `the ${Missed.Label} is still on the desk after its route`);
            Feedback = RetryNote(Missed.Label);
            Retrying = Retry;
            Retry = null;
            continue;
          }
        }
        if (Look.Done && HeldLabel && !AskedHeldDone) {
          AskedHeldDone = true;
          Feedback = `You may still be holding the ${HeldLabel}: if it is in the jaws, the task is not done: give the step that carries it to where the task says.`;
          continue;
        }
        if (Look.Done) {
          await Park("home");
          Deps.Emit({ Kind: "done", Summary: Look.Summary, Items });
          return { Ended: "done", Summary: Look.Summary, Items, Moved };
        }
        Previous = null;
        // THE BASKET FROM THE TASK ONLY: a task that names where it goes never gets the basket (a re-ask, once per look try).
        const Named = TaskDestination(Task);
        const WantsBasket = Look.Step != null ? /\bbasket\b/i.test(Look.Step) : Look.Dest.Kind === "basket";
        if (Named && WantsBasket && Look.Trash && BasketAsks < 2) {
          BasketAsks += 1;
          Feedback = `The task says put it on ${Named}, not the basket: choose the step (and its targets) that does what the task says.`;
          continue;
        }
        if (!Look.Trash) {
          // An item to keep: noted, and Qwen is asked for the next one to move.
          Kept = { Label: Look.Label, Why: Look.Reasoning };
          break;
        }
        if (Look.Step != null && !HeldLabel && Named && (Look.Targets?.length ?? 0) < 2 && /\b(pick|grab|take|lift)\b/i.test(Look.Step) && !DestAsked) {
          DestAsked = true;
          Feedback = `The task says it goes on ${Named}: list BOTH targets (the ${Look.Label}, then the ${Named}) and make the step go all the way to the release there.`;
          continue;
        }
        if (Look.Step != null && (Look.Targets ?? []).some((A, I, All) => All.some((B, J) => J > I && Math.hypot(A.Point[0] - B.Point[0], A.Point[1] - B.Point[1]) < 15)) && SameAsks < 2) {
          SameAsks += 1;
          Feedback = "Two of your targets are the same point: each target must be at that item's own middle (the item and where it goes are different places). Point again.";
          continue;
        }
        if (Look.Step != null && SearchStep(Look.Step)) {
          // NO SEARCH SWEEPS (live 2026-12-16 05:17:27: "scan the desk and surrounding area to locate the paper ball", no
          // targets, ran as a 9-waypoint sweep): never run; looked again, and the item ends unmeasured after the caps.
          LastWhy = `the step "${Look.Step}" is a search sweep (not run: the cameras already see the whole workspace)`;
          if (++Fails > QuickLimits.MaxPointRetries) break;
          Feedback = "Never scan or search with the arm: the cameras already see the whole workspace. Point at the item in this image, choose another step, or say done (the summary says what was not found).";
          continue;
        }
        if (Look.Step != null) {
          // THE GENERAL STEP: every target measured on this frame; the ones that fail are pointed again.
          const Measured: StepTarget[] = [], Failed: string[] = [], Unmeasured: string[] = [];
          let UnmeasuredWhy = "";
          for (const Each of Look.Targets ?? []) {
            const At = GridToPixel(Each.Point, Frame);
            T = Now();
            const M = await Deps.Bridge.PointToObject({ u: At[0], v: At[1], arm: Arm, ...(Frame.Seq != null ? { seq: Frame.Seq } : {}),
              mirrored: Frame.Mirrored, image_width: Frame.Width, image_height: Frame.Height }, Deps.Signal);
            Timing.measure_ms += Now() - T;
            Stopped(Deps.Signal);
            Deps.Emit({ Kind: "measure", Item: ItemNo, Label: Each.Label, Pixel: At, Reply: M, Ms: Now() - T });
            const TooFar = M.ok && M.center_cm ? OutOfReach(M) : null;
            if (M.ok && M.center_cm && !TooFar) Measured.push({ Label: Each.Label, Measure: M });
            else Failed.push(`the ${Each.Label}: ${TooFar ? `it is ${TooFar}` : M.reason ?? "the bridge could not measure it"}`);
            // Out of reach (2026-12-16 01:28: the ball 55 cm out, pointed at on 30 looks): the look is told to leave it there.
            if (TooFar && M.center_cm) {
              const Note = `the ${Each.Label} at X ${M.center_cm.x.toFixed(1)} Y ${M.center_cm.y.toFixed(1)} (out of the arm's reach: leave it)`;
              if (!Handled.includes(Note)) Handled.push(Note);
            }
            if (!M.ok && !M.in_basket) { Unmeasured.push(Each.Label); UnmeasuredWhy = M.reason ?? "the bridge could not measure it"; }
          }
          if (Unmeasured.length) MeasureFailed(Unmeasured, UnmeasuredWhy); else MeasureFails = 0;
          if (GiveUp) break;
          // Two targets measured as the same thing (live 17:48: the ball and the cube both measured at the cube).
          if (!Failed.length) for (const [I, A] of Measured.entries()) for (const B of Measured.slice(I + 1)) {
            const Ca = A.Measure.center_cm!, Cb = B.Measure.center_cm!;
            if (Math.hypot(Ca.x - Cb.x, Ca.y - Cb.y) < 1.5 && !Failed.length) Failed.push(`the ${A.Label} and the ${B.Label} measured as the same item; point at each one's own middle`);
          }
          // A target that measured merged with a neighbour: pointed again once at its own middle.
          if (!Failed.length && MergeAsks < 1) for (const [I, Each] of Measured.entries()) {
            const Merged = LooksMerged(Each.Measure, Measured.filter((_, J) => J !== I).map(O => O.Measure.center_cm));
            if (Merged) { Failed.push(`the ${Each.Label}: ${Merged}; point at the ${Each.Label}'s own middle, away from the other items`); MergeAsks += 1; break; }
          }
          const First = Measured[0]?.Measure;
          const Gave = First?.center_cm ? FindAttempt(Attempts, Measured[0].Label, First.center_cm) : null;
          if (!Failed.length && !(Gave && Gave.Fails >= QuickLimits.MaxItemFails)) {
            Target = { Label: Look.Label, Trash: true, Measure: First ?? ({ ok: false } as PointToObjectReply), Dest: { Kind: "basket" }, Step: Look.Step, Targets: Measured };
            break;
          }
          LastWhy = Failed.length ? Failed.join("; ") : `the ${Gave!.Label} already failed ${Gave!.Fails} times`;
          if (++Fails > QuickLimits.MaxPointRetries) break;
          Feedback = Failed.length ? `Some targets could not be used: ${Failed.join("; ")}. Point at them again (more precisely), or choose another step.`
            : `the ${Gave!.Label} already failed ${Gave!.Fails} times: skip it, choose another step or say done.`;
          continue;
        }
        const Pixel = GridToPixel(Look.Point, Frame);
        T = Now();
        const Measure = await Deps.Bridge.PointToObject({ u: Pixel[0], v: Pixel[1], arm: Arm, ...(Frame.Seq != null ? { seq: Frame.Seq } : {}),
          mirrored: Frame.Mirrored, image_width: Frame.Width, image_height: Frame.Height }, Deps.Signal);
        Timing.measure_ms += Now() - T;
        Stopped(Deps.Signal);
        Deps.Emit({ Kind: "measure", Item: ItemNo, Label: Look.Label, Pixel, Reply: Measure, Ms: Now() - T });
        if (!Measure.ok && !Measure.in_basket) { MeasureFailed([Look.Label], Measure.reason ?? "the bridge could not measure it"); if (GiveUp) break; }
        const Given = Measure.ok && Measure.center_cm && !Measure.in_basket ? FindAttempt(Attempts, Look.Label, Measure.center_cm) : null;
        const GivenUp = Given && Given.Fails >= QuickLimits.MaxItemFails ? Given : null;
        // OUT OF REACH (2026-12-11 21:58: four re-plans at an item 75 cm away): beyond the arm's reach it is not planned.
        const Far = Measure.ok && Measure.center_cm ? OutOfReach(Measure) : null;
        if (Far && Measure.center_cm) Handled.push(`the ${Look.Label} at X ${Measure.center_cm.x.toFixed(1)} Y ${Measure.center_cm.y.toFixed(1)} (out of the arm's reach: leave it)`);
        let DestWhy: string | null = null;
        if (Measure.ok && Measure.center_cm && !Measure.in_basket && !GivenUp && !Far) {
          if (Look.Dest.Kind === "basket") { MeasureFails = 0; Target = { Label: Look.Label, Trash: Look.Trash, Measure, Dest: { Kind: "basket" } }; break; }
          // THE DESTINATION (stacking, a desk spot): measured on the same frame as the item.
          const DestPixel = GridToPixel(Look.Dest.Point, Frame);
          T = Now();
          const DestMeasure = await Deps.Bridge.PointToObject({ u: DestPixel[0], v: DestPixel[1], arm: Arm, ...(Frame.Seq != null ? { seq: Frame.Seq } : {}),
            mirrored: Frame.Mirrored, image_width: Frame.Width, image_height: Frame.Height }, Deps.Signal);
          Timing.measure_ms += Now() - T;
          Stopped(Deps.Signal);
          Deps.Emit({ Kind: "measure", Item: ItemNo, Label: `destination: ${Look.Dest.Label}`, Pixel: DestPixel, Reply: DestMeasure, Ms: Now() - T });
          const DestFar = DestMeasure.ok && DestMeasure.center_cm ? OutOfReach(DestMeasure) : null;
          if (!DestMeasure.ok && !DestMeasure.in_basket) { MeasureFailed([Look.Dest.Label], DestMeasure.reason ?? "the bridge could not measure it"); if (GiveUp) break; }
          else MeasureFails = 0;
          const Merged = MergeAsks < 1 && DestMeasure.center_cm ? LooksMerged(Measure, [DestMeasure.center_cm]) : null;
          if (Merged) MergeAsks += 1;
          if (DestMeasure.ok && DestMeasure.center_cm && !DestFar && !Merged) {
            Target = { Label: Look.Label, Trash: Look.Trash, Measure, Dest: { Kind: Look.Dest.Kind, Label: Look.Dest.Label, Measure: DestMeasure } };
            break;
          }
          DestWhy = Merged ? `the ${Look.Label} ${Merged}; point at the ${Look.Label}'s own middle, away from the ${Look.Dest.Label}` : `the destination (${Look.Dest.Label}) ${DestFar ? `is ${DestFar}` : `could not be measured: ${DestMeasure.reason ?? "no reason given"}`}`;
        }
        // A failed point is pointed again on a new frame (the arm is where it was: at Home after a miss, else out of the way).
        const Why = DestWhy ? DestWhy
          : Far ? `the ${Look.Label} is ${Far}: leave it, point at another item or say done`
          : GivenUp ? `that is the ${GivenUp.Label} that already failed ${GivenUp.Fails} times: skip it, point at another item or say done`
          : Measure.ok && Measure.in_basket ? "that item is already in the basket" : !Measure.ok && Measure.reason ? Measure.reason : "the bridge could not measure it";
        LastWhy = `the ${Look.Label}: ${Why}`;
        if (++Fails > QuickLimits.MaxPointRetries) break;
        Feedback = `Your point at the ${Look.Label} failed: ${Why}. Point again (the same item more precisely, or another one).`;
      }
      if (Kept || Target) UnusableItems = 0;
      if (Kept) {
        Handled.push(`${Kept.Label} (left on the desk on purpose: not part of the task)`);
        const Item: QuickItem = { Index: ItemNo, Label: Kept.Label, Trash: false, Outcome: "kept", Replans: 0, Note: Kept.Why,
          Timing: { ...Timing, total_ms: Now() - Start } };
        Items.push(Item); Deps.Emit({ Kind: "item_end", Item });
        continue;
      }
      if (GiveUp) {
        const Item: QuickItem = { Index: ItemNo, Label: "item", Trash: true, Outcome: "unmeasured", Replans: 0, Note: GiveUp,
          Timing: { ...Timing, total_ms: Now() - Start } };
        Items.push(Item); Deps.Emit({ Kind: "item_end", Item });
        await Park("home");
        return { Ended: "error", Summary: GiveUp, Items, Moved };
      }
      if (!Target) {
        Handled.push("an item that could not be measured (skip it)");
        // The real reason (2026-12-16: nine "could not be measured" items whose measures were all ok, the ball out of reach).
        const Note = LastWhy ? `no usable target: ${LastWhy}` : "could not be measured";
        const Item: QuickItem = { Index: ItemNo, Label: "item", Trash: true, Outcome: "unmeasured", Replans: 0, Note,
          Timing: { ...Timing, total_ms: Now() - Start } };
        Items.push(Item); Deps.Emit({ Kind: "item_end", Item });
        if (++UnusableItems >= QuickLimits.MaxUnusableItems) {
          const Summary = `No usable target on ${UnusableItems} items in a row (last: ${LastWhy ?? "could not be measured"}): ended instead of starting another item.`;
          await Park("home");
          return { Ended: "error", Summary, Items, Moved };
        }
        continue;
      }
      // 3-4: route and run, with re-plans.
      const Messages = Target.Step != null ? BuildStepMessages(Task, Target.Step, Target.Targets ?? [], Boolean(Retrying))
        : BuildRouteMessages(Target.Label, Target.Measure, Boolean(Retrying), Task, Target.Dest);
      const StepTargets = Target.Targets ?? [];
      const Dest = Target.Dest;
      let Replans = 0, Finished = false, LastResult: RunRouteReply | null = null, BadRoutes = 0;
      let Miss: string | null = null;
      // CHECKPOINT: the placed waypoints still to run after the last checkpoint reached (null: none pending), and how many.
      let AfterCheckpoint: Waypoint[] | null = null, Checkpoints = 0;
      // Whether the newest re-plan message carried a wrist frame (logged with the route it produced).
      let ReplanWrist: WristUse | null = null;
      // Still holding from the step before (its re-plans ran out): no open before the release from the start.
      if (!HeldLabel) Held = null;
      for (let Plan = 1; ; Plan += 1) {
        let T = Now();
        const Text = await Ask(Messages);
        Timing.route_ms += Now() - T;
        const Continued = AfterCheckpoint && ContinueReply(Text) ? AfterCheckpoint : null;
        AfterCheckpoint = null;
        const Parsed: Parsed<RouteReply> = Continued ? { Ok: true, Value: { Reasoning: "continue", Waypoints: Continued } } : ParseRouteReply(Text);
        Messages.push({ role: "assistant", content: Text });
        if (!Parsed.Ok) {
          Deps.Emit({ Kind: "bad_reply", Item: ItemNo, Stage: "route", Error: Parsed.Error, Reply: Text });
          if (++BadRoutes > QuickLimits.MaxBadReplies) break;
          Messages.push({ role: "user", content: `That could not be used (${Parsed.Error}). Reply with the route JSON only.` });
          continue;
        }
        Deps.Emit({ Kind: "route", Item: ItemNo, Plan, Reply: Parsed.Value, Ms: Now() - T, ...(ReplanWrist ? { Wrist: ReplanWrist } : {}) });
        T = Now();
        // Qwen's waypoints, the pick placed so the fixed finger comes down beside the item (PlaceFixedFinger).
        // The app's helpers, each only where it applies: no show stop in a route to the basket (DropNotShow), the fixed
        // finger beside the item for a move followed by a close (PlaceFixedFinger), the item centred on a place
        // over a measured second target (PlaceAtDest).
        const Way = Parsed.Value.Waypoints;
        const ToBasket = Way.some(W => "pose" in W && W.pose === "basket");
        const Closes = Way.some(W => "action" in W && W.action === "close");
        const Shown_ = Target.Step != null ? (ToBasket ? DropNotShow(Way, true) : Way) : DropNotShow(Way, Dest.Kind === "basket");
        const Placed: FixedFingerPlacement = Held || !FixedFingerNudge ? { Waypoints: Shown_, Note: null } : PlaceFixedFinger(Shown_, Target.Measure, WristFlipped, undefined, Target.Label);
        if (Held) {
          const Kept = NoOpenWhileHolding(Placed.Waypoints, Held.Dest);
          if (Kept.Removed) Placed.Note = `holding the ${HeldLabel ?? Target.Label}: ${Kept.Removed} jaw action(s) before the release removed`;
          Placed.Waypoints = Kept.Waypoints;
        }
        if (!Held && Target.Step == null && Dest.Kind !== "basket") Placed.Waypoints = PlaceAtDest(Placed.Waypoints, Target.Measure, Dest.Measure, WristFlipped);
        if (!Held && Target.Step != null && Closes && !ToBasket && StepTargets.length > 1)
          Placed.Waypoints = PlaceAtDest(Placed.Waypoints, StepTargets[0].Measure, StepTargets[1].Measure, WristFlipped);
        LastClosed = Closes || Boolean(Held);
        // The rest of a step while holding the item: the place offset from the grasp that picked it.
        if (Held && Held.Dest) Placed.Waypoints = ShiftAtDest(Placed.Waypoints, Held.Dest,
          { ...DestOffset(Held.Dest, Held.Along, Held.Flipped), MinZ: Held.Up != null ? MinZOver(Held.Dest, Held.Up) ?? undefined : undefined });
        Placed.Waypoints = CheckpointAfterRelease(FirmGrip(Placed.Waypoints), Boolean(Held));
        // A continue runs the waypoints left at the checkpoint as they were placed, except that a held item's moves at
        // the destination are placed again from the close's measured gap (Test Record 6: the carry placed before the
        // close used the pre-close estimate).
        if (Continued) Placed.Waypoints = Held && Held.Dest ? ShiftAtDest(Continued, Held.Dest,
          { ...DestOffset(Held.Dest, Held.Along, Held.Flipped), MinZ: Held.Up != null ? MinZOver(Held.Dest, Held.Up) ?? undefined : undefined }) : Continued, Placed.Note = null;
        // CHECKPOINT: only the part up to the first checkpoint runs now (leading ones dropped; past MaxCheckpoints, none).
        while (Placed.Waypoints.length && IsCheckpoint(Placed.Waypoints[0])) Placed.Waypoints = Placed.Waypoints.slice(1);
        const Cp = Checkpoints < QuickLimits.MaxCheckpoints ? Placed.Waypoints.findIndex(IsCheckpoint) : -1;
        const Rest = Cp >= 0 ? Placed.Waypoints.slice(Cp + 1) : [];
        Placed.Waypoints = Cp >= 0 ? Placed.Waypoints.slice(0, Cp) : Placed.Waypoints.filter(W => !IsCheckpoint(W));
        Placed.Waypoints = TravelPitchAuto(Placed.Waypoints);
        if (Placed.Note) Deps.Emit({ Kind: "placed", Item: ItemNo, Plan, Note: Placed.Note, Waypoints: Placed.Waypoints });
        const RouteStartFlipped = WristFlipped;
        let Result = await Deps.Bridge.RunRoute({ arm: Arm, waypoints: Placed.Waypoints, ...(Held ? { holding: true } : {}) }, Deps.Signal);
        Timing.motion_ms += Now() - T;
        Stopped(Deps.Signal);
        LastResult = Result;
        WristFlipped = WristAfter(Result, WristFlipped);
        Deps.Emit({ Kind: "run", Item: ItemNo, Plan, Reply: Result, Ms: Now() - T });
        const MovedTo = (Way_: Waypoint[], Result_: RunRouteReply) => {
          for (const R of [...(Result_.results ?? [])].reverse()) { const W = Way_[R.index]; if (R.reached && W && "x" in W) return W; }
          return null;
        };
        LastMove = MovedTo(Placed.Waypoints, Result) ?? LastMove;
        // AFTER A RELEASE: the app's lift-away (or, only when the jaws did not open and the item is not on the
        // destination, ShakeClear); then the item's route is over (AfterReleaseRules).
        const ReleasedAt = Result.stop_reason === "show_check" ? -1 : ReleaseAtEnd(Placed.Waypoints, Boolean(Held));
        if (ReleasedAt >= 0 && RouteFinished(Result)) {
          const Item_ = Target.Step != null ? StepTargets[0]?.Measure ?? Target.Measure : Target.Measure;
          const DestM = Target.Step != null ? StepTargets[1]?.Measure : Dest.Kind !== "basket" ? Dest.Measure : undefined;
          const DestLabel = Target.Step != null ? StepTargets[1]?.Label ?? "destination" : Dest.Kind !== "basket" ? Dest.Label : "destination";
          const Up = Held?.Up ?? GraspUp(Placed.Waypoints, Item_);
          const Data = ReleaseData(Placed.Waypoints, Result, ReleasedAt);
          let OnDest: boolean | null = null;
          if (Data === "held") {
            const Frame = await Capture();
            if (Frame) {
              T = Now();
              OnDest = ParsePlacedReply(await Ask(BuildPlacedMessages(HeldLabel ?? Target.Label, DestLabel, Frame.Image)));
              Timing.look_ms += Now() - T;
            }
          }
          const Point = ReleasePoint(Placed.Waypoints, ReleasedAt, LastMove);
          const Lift = LiftAwayCm(Item_, Up);
          const Shake = Data === "held" && OnDest === false;
          const Pan = DestM?.reach?.pan_axis_cm ?? Item_?.reach?.pan_axis_cm ?? DefaultPanAxis;
          const Back = Point ? RetreatCm(Point, DestM, Item_, Pan) : 0;
          const After: Waypoint[] = Point ? (Shake ? ShakeClear(Point, Lift, Pan, Back) : LiftAway(Point, Lift, Back, Pan)) : [{ pose: "ready" }];
          Deps.Emit({ Kind: "placed", Item: ItemNo, Plan, Waypoints: After, Note: `after the release (jaws ${Data}${Data === "held" ? `, on the ${DestLabel}: ${OnDest ?? "unknown"}` : ""}): `
            + (Shake ? "open fully, up, away from the destination, shake clear, ready" : `straight up ${Lift.toFixed(2)} cm, back ${Back.toFixed(2)} cm toward the base, ready`)
            + " (no Qwen route; a new grasp needs a fresh look)" });
          Held = null; HeldLabel = null;
          T = Now();
          // "released": the jaws close to Home's on the way to ready, not at Home over the basket rim.
          // At SpeedPercent at most: the start-of-flight dips beside the stack scale with the speed (AfterReleaseRules).
          const Slow = AfterReleaseRules.SpeedPercent;
          let AfterResult = await Deps.Bridge.RunRoute({ arm: Arm, waypoints: After, released: true, speed_percent: Slow }, Deps.Signal);
          if (AfterResult.refused && Point && !Shake && Back > 0) {
            // The back-off refused (nothing moved): straight up and ready as before, rather than staying over the stack.
            const Plain = LiftAway(Point, Lift);
            Deps.Emit({ Kind: "placed", Item: ItemNo, Plan, Waypoints: Plain, Note: `the back-off was refused (${AfterResult.refused.reason}): straight up ${Lift.toFixed(2)} cm, ready` });
            Stopped(Deps.Signal);
            AfterResult = await Deps.Bridge.RunRoute({ arm: Arm, waypoints: Plain, released: true, speed_percent: Slow }, Deps.Signal);
          }
          Timing.motion_ms += Now() - T;
          Stopped(Deps.Signal);
          WristFlipped = WristAfter(AfterResult, WristFlipped);
          Deps.Emit({ Kind: "run", Item: ItemNo, Plan, Reply: AfterResult, Ms: Now() - T });
          LastResult = AfterResult;
          Finished = true;
          Away = !RouteFinished(AfterResult);
          LastClosed = true;
          break;
        }
        if (Result.ok && Result.stop_reason === "show_check") {
          // THE SHOW CHECK: is the item in the jaws? Held: the rest of Qwen's route (from after the show) runs as written.
          Away = true;
          const Shown = await Capture();
          T = Now();
          const HeldText = Shown ? await Ask(BuildHeldMessages(Target.Label, Shown.Image, GripHint(Result), Shown.Wrist ?? null)) : "";
          Timing.look_ms += Now() - T;
          const HeldReply = ParseHeldReply(HeldText);
          // Unreadable: carried on (the next look tells whether the item went).
          const Held = HeldReply.Ok ? HeldReply.Value.Held : true;
          Deps.Emit({ Kind: "held", Item: ItemNo, Plan, Held, Reasoning: HeldReply.Ok ? HeldReply.Value.Reasoning : `unreadable reply: ${HeldReply.Error}`, Ms: Now() - T, Wrist: WristUseOf(Shown?.Wrist) });
          if (!Held) { Miss = "the show check saw it not held"; break; }
          const Rest = Placed.Waypoints.slice((Result.stopped_at ?? -1) + 1);
          if (Rest.length) {
            T = Now();
            Result = await Deps.Bridge.RunRoute({ arm: Arm, waypoints: Rest, holding: true }, Deps.Signal);
            Timing.motion_ms += Now() - T;
            Stopped(Deps.Signal);
            LastResult = Result;
            WristFlipped = WristAfter(Result, WristFlipped);
            Deps.Emit({ Kind: "run", Item: ItemNo, Plan, Reply: Result, Ms: Now() - T });
          } else {
            Result = { ...Result, stopped_at: null, stop_reason: null };
          }
        }
        if (Rest.some(W => !IsCheckpoint(W)) && RouteFinished(Result)) {
          // CHECKPOINT reached: the holding state carries over (a close in this part and no open after it: held; an open
          // after a close or while holding: released), no Home; Qwen sees fresh frames and continues or re-plans.
          const Part = Placed.Waypoints, Close_ = Part.findIndex(W => "action" in W && W.action === "close");
          const Opened = (Close_ >= 0 || Held) && Part.some((W, I) => I > Close_ && "action" in W && W.action === "open");
          const ReleasedLabel = Opened ? HeldLabel ?? Target.Label : null;
          if (Opened) { Held = null; HeldLabel = null; }
          else if (Close_ > 0 && !(Result.results ?? []).some(R => R.index === Close_ && R.jaws_empty === true)) {
            const DestM = Target.Step != null ? StepTargets[1]?.Measure : Dest.Kind !== "basket" ? Dest.Measure : undefined;
            Held = { ...HeldFrom(Part, Target.Measure, Result, RouteStartFlipped), Dest: DestM?.center_cm ? DestM : null, Up: GraspUp(Part, Target.Measure) };
            HeldLabel = Target.Label;
          }
          Away = true;
          Checkpoints += 1;
          AfterCheckpoint = Rest;
          const Fresh = await Capture();
          Messages.push(BuildCheckpointMessage(Result, Rest, Held ? Target.Label : null, Fresh?.Image ?? null, Fresh?.Wrist ?? null, ReleasedLabel));
          ReplanWrist = WristUseOf(Fresh?.Image ? Fresh.Wrist : null);
          continue;
        }
        if (RouteFinished(Result)) {
          // Still held only if this route closed (or carried) and never opened after its close.
          const Way_: Waypoint[] = Placed.Waypoints, Close_ = Way_.findIndex(W => "action" in W && W.action === "close");
          const Opened = Way_.some((W, I) => I > Close_ && "action" in W && W.action === "open");
          const Grasped = Close_ > 0 && Way_.slice(0, Close_).some(W => "x" in W) && !(Result.results ?? []).some(R => R.index === Close_ && R.jaws_empty === true);
          const StillHolding = (Grasped || Boolean(Held)) && !Opened;
          const Goes = TaskDestination(Task);
          if (StillHolding && Goes && Replans < QuickLimits.MaxReplans + 1) {
            // FINISHED HOLDING (live 2026-12-12 17:48: a pick ended at ready with the ball, and the next pick dropped
            // it): the item is not done; the step goes on to its destination, measured first if it is not yet.
            if (Grasped) Held = { ...HeldFrom(Way_, Target.Measure, Result, RouteStartFlipped), Dest: Held?.Dest ?? null, Up: GraspUp(Way_, Target.Measure) };
            Held ??= { Along: 0, Flipped: WristFlipped, Dest: null };
            HeldLabel = Target.Label;
            Away = true;
            Held.Dest ??= (Target.Step != null ? StepTargets[1]?.Measure : Dest.Kind !== "basket" ? Dest.Measure : undefined) ?? null;
            if (!Held.Dest) Held.Dest = await LookForDest(ItemNo, Target.Label, Goes, Target.Measure, Timing);
            Replans += 1;
            const Facts = Held.Dest ? `\nDestination (${Goes}): ${DescribeMeasure(Goes, Held.Dest)}` : "";
            Messages.push({ role: "user", content: `You are HOLDING the ${Target.Label} in the jaws (the route finished with it held). Carry it to ${Goes} and release it there: `
              + `above it, straight down to the release, open (the release opens fully), straight up, ready. Write the route from where the arm is now; do not open the jaws before the release.${Facts}` });
            continue;
          }
          Finished = true; Away = false;
          HeldLabel = StillHolding ? Target.Label : null;
          if (!StillHolding) Held = null;
          break;
        }
        const Moved_ = (Result.results ?? []).some(Step => Step.reached);
        if (Moved_) Away = true;
        // STOPPED AFTER A RELEASE (Test Record 6: a re-plan after the release restarted the pick at the old coordinates):
        // the place happened; the item ends here and the next look decides (a fresh measure), never a re-plan.
        const PassedRelease = Placed.Waypoints.some((W, I) => "action" in W && W.action === "open"
          && (Boolean(Held) || Placed.Waypoints.slice(0, I).some(P => "action" in P && P.action === "close"))
          && (Result.results ?? []).some(R => R.index === I && R.reached));
        if (PassedRelease) { Held = null; HeldLabel = null; Finished = true; LastClosed = true; await Park("ready"); break; }
        // STOPPED AFTER THE CLOSE (live 2026-12-12 17:34): the item is in the jaws (assume held): no Home, the rest of
        // the step is re-planned from where the arm stands, with the same targets.
        const Holding = HoldingAfter(Placed.Waypoints, Result);
        // REFUSED WHILE HOLDING (Test Record 4, 05:46:22: a continue refused before moving was told "holding nothing ... the
        // WHOLE route again", and the arm took the held ball back down to the pick spot): held, moved or not, it is the rest.
        if (Holding || (Held && !Closes)) {
          if (Holding) {
            const DestM = Target.Step != null ? StepTargets[1]?.Measure : Dest.Kind !== "basket" ? Dest.Measure : undefined;
            Held = { ...HeldFrom(Placed.Waypoints, Target.Measure, Result, RouteStartFlipped), Dest: DestM?.center_cm ? DestM : null, Up: GraspUp(Placed.Waypoints, Target.Measure) };
          }
          HeldLabel = Target.Label;
          if (++Replans > QuickLimits.MaxReplans) break;
          const Where = Target.Step != null ? `finish the step "${Target.Step}"` : Dest.Kind === "basket" ? "carry it to the basket and drop it" : `place it ${Dest.Kind === "on" ? `on the ${Dest.Label}` : "at its spot"}`;
          const Why = Result.stop_reason ?? Result.refused?.reason ?? Result.error ?? "stopped";
          const Text = `You are HOLDING the ${Target.Label}${Holding ? ` (the close at waypoint ${Holding.Close} completed)` : ""}; the arm stopped at waypoint ${Result.stopped_at ?? Result.refused?.index ?? "?"}: ${Why}. `
            + `Write the REST from where the arm is now: ${Where}. Do not open or grasp again before the release; the targets' measurements above still hold (the item is in the jaws, not on the desk).`;
          Messages.push({ role: "user", content: Text });
          ReplanWrist = null;
          continue;
        }
        // Stopped mid-pick after moving (not a look_after the route asked for): the item may have been nudged.
        if (Moved_ && !(Result.ok && Result.stop_reason === "look_after")) { Miss = `the route stopped mid-pick (${Result.stop_reason ?? Result.refused?.reason ?? Result.error ?? "stopped"})`; break; }
        if (++Replans > QuickLimits.MaxReplans) break;
        const Fresh = await Capture();
        Messages.push(BuildReplanMessage(Result, Fresh?.Image ?? null, Fresh?.Wrist ?? null));
        ReplanWrist = WristUseOf(Fresh?.Image ? Fresh.Wrist : null);
      }
      const Grip = LastGrip(LastResult?.results);
      const Outcome = Finished ? "route finished" : Miss ? `missed: ${Miss}` : LastResult ? `route failed: ${DescribeRouteResult(LastResult).slice(0, 160)}` : "no usable route";
      Previous = { Label: Target.Label, Trash: Target.Trash, Outcome, ...Grip };
      const Tried = FindAttempt(Attempts, Target.Label, Target.Measure.center_cm ?? null)
        ?? (Attempts[Attempts.push({ Label: Target.Label, Center: Target.Measure.center_cm ?? null, Fails: 0 }) - 1]);
      Tried.Center = Target.Measure.center_cm ?? Tried.Center;
      if (Finished) {
        Pending = Tried; PendingGrasp = LastClosed;
        PendingWhere = Target.Step != null ? `step "${Target.Step}" done` : Dest.Kind === "basket" ? "moved to the basket" : `placed ${Dest.Kind === "on" ? `on the ${Dest.Label}` : `at the ${Dest.Label}`}`;
      }
      else if (Miss) { Tried.Fails += 1; await Rehome(ItemNo, Target.Label, Miss); }
      else { Tried.Fails += 1; await Park("ready"); }
      const Item: QuickItem = { Index: ItemNo, Label: Target.Label, Trash: Target.Trash, Outcome: Finished ? "attempted" : Miss ? "missed" : "failed",
        Replans: Math.min(Replans, QuickLimits.MaxReplans), Note: Outcome, Timing: { ...Timing, total_ms: Now() - Start } };
      Items.push(Item); Deps.Emit({ Kind: "item_end", Item });
    }
    const Summary = `Stopped after ${QuickLimits.MaxItems} items.`;
    await Park("home");
    return { Ended: "item_limit", Summary, Items, Moved };
  } catch (Failure) {
    if (Failure instanceof QuickStop || Deps.Signal.aborted) return { Ended: "stopped", Summary: "Stopped.", Items, Moved };
    await Park("home").catch(() => undefined);
    return { Ended: "error", Summary: (Failure as Error).message || String(Failure), Items, Moved };
  }
}
