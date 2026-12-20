// Types only: AiMeasurements imports nothing from this file, App.tsx wires it in.
import type { LocatedObject } from "./AiMeasurements";

// THE TASK OBJECT'S STABLE POSITION (2026-12-04 07:49-07:59, "pick up and drop the paper cup into your basket"). The camera
// measured the same paper cup, standing still in its holder, at X -17.6, Y 29.5, then X -18.8, Y 22.8, X -19.4, Y 28.9 and
// X -16.6, Y 25.0 within minutes: each check-in's GRASP PLAN was made from the reading of that moment, so a 6 cm jump moved
// the grasp point 6 cm, and the jaws closed on air beside the cup. One reading is noise; the median of the last few clean
// readings of the same object is where it stands. So the working position is the coordinate-wise median of its last
// StableRules.Window clean readings (with at least MinReadings of them; fewer, the reading as measured), where clean means
// taken with the jaws open and the arm away from it (App.tsx: not closed, no miss, not ArmOver). A reading JumpCm or more
// from the median so far, or of another kind of object (Family), starts the history again: the object really moved, or it
// is another object. The jaws closing on it clears the history (it may be in them). Only X and Y are taken from the
// median: its size, top and the rest stay this reading's, as the camera measured them now.

export const StableRules = {
  // How many clean readings the median is taken over, and the fewest it needs (fewer: the reading as measured).
  Window: 5,
  MinReadings: 3,
  // A clean reading this far from the median so far starts the history again (it moved). The 6.8 cm jump of 07:5x stays
  // under it, so it joins the history and the median leaves it out.
  JumpCm: 8,
  // A reading whose footprint is under this share of the median footprint of the clean readings before it is PARTIAL: the
  // camera saw part of it (Q22 2026-12-04 09:04: the cup, 6.3 x 9.7 cm from Home, read 2.8 x 3.4 with the gripper beside
  // it, and the rim grasp was not planned). Its shape and place are then the median's, and it does not join the history.
  PartialAreaFraction: 0.6,
} as const;

/** What kind of object a label names: its last word, lower case, a plural s dropped ("paper cup", "Cups" and "cup": "cup"). */
export function LabelFamily(Label: string): string {
  const Words = Label.trim().toLowerCase().split(/\s+/);
  const Last = Words[Words.length - 1] ?? "";
  return Last.length > 3 && Last.endsWith("s") && !Last.endsWith("ss") ? Last.slice(0, -1) : Last;
}

const Median = (Values: number[]) => {
  const Sorted = [...Values].sort((A, B) => A - B), Middle = Sorted.length >> 1;
  return Sorted.length % 2 ? Sorted[Middle] : (Sorted[Middle - 1] + Sorted[Middle]) / 2;
};
const MedianXY = (Readings: LocatedObject[]) => ({ x: Median(Readings.map(R => R.x)), y: Median(Readings.map(R => R.y)) });
// A reading's footprint, short side first (the turned box where the bridge measured one, else the axis-aligned box).
const Footprint = (Reading: LocatedObject): [number, number] | null => {
  const Size = Reading.orientedSizeCm ?? Reading.sizeCm;
  return Size && Size[0] > 0 && Size[1] > 0 ? [Math.min(Size[0], Size[1]), Math.max(Size[0], Size[1])] : null;
};
const MedianOf = (Values: (number | null | undefined)[]) => {
  const Kept = Values.filter((V): V is number => typeof V === "number" && Number.isFinite(V));
  return Kept.length ? Median(Kept) : null;
};
/**
 * The median shape of Readings (their footprints, short side first; top and height), or null when none measured a
 * footprint. Used for a partial reading: the footprint the camera saw of the whole object.
 */
export function MedianShape(Readings: LocatedObject[]): { SizeCm: [number, number]; TopZ: number | null; HeightCm: number | null } | null {
  const Sizes = Readings.map(Footprint).filter((S): S is [number, number] => !!S);
  if (!Sizes.length) return null;
  return { SizeCm: [Number(Median(Sizes.map(S => S[0])).toFixed(2)), Number(Median(Sizes.map(S => S[1])).toFixed(2))],
    TopZ: MedianOf(Readings.map(R => R.topZ)), HeightCm: MedianOf(Readings.map(R => R.heightCm)) };
}
/** Whether Reading's footprint is under PartialAreaFraction of Shape's: the camera saw only part of it. */
export function IsPartial(Reading: LocatedObject, Shape: { SizeCm: [number, number] } | null): boolean {
  const Size = Footprint(Reading);
  if (!Shape || !Size) return false;
  return Size[0] * Size[1] < StableRules.PartialAreaFraction * Shape.SizeCm[0] * Shape.SizeCm[1];
}

export type StableReading = {
  // The reading to plan from: this one with X and Y the median's (the same object when the median is not used).
  Object: LocatedObject;
  // The clean readings kept for the next check-in (newest last).
  History: LocatedObject[];
  // How many readings the median was taken over (0: the reading as measured), and how far it moved the reading (cm).
  Used: number;
  ShiftCm: number;
  // A partial reading (IsPartial): its footprint, top, height and place were taken from the clean readings before it.
  Partial?: { Measured: [number, number] | null; SizeCm: [number, number] };
};

/**
 * The task object's working position from this check-in's Reading and the clean readings before it (History, newest last).
 * Clean: the reading was taken with the jaws open and the arm away from it (it joins the history). Held: the jaws are
 * closed on it (the history is cleared). Not clean, the reading is used as measured and the history is kept as it was.
 */
export function StablePosition(History: LocatedObject[], Reading: LocatedObject, Options: { Clean: boolean; Held: boolean }): StableReading {
  const AsMeasured = (Kept: LocatedObject[]): StableReading => ({ Object: Reading, History: Kept, Used: 0, ShiftCm: 0 });
  if (Options.Held) return AsMeasured([]);
  const Family = LabelFamily(Reading.label);
  const Same = History.filter(Old => LabelFamily(Old.label) === Family);
  // PARTIAL (clean or not): the whole object is where and what the clean readings before it saw; the history stays.
  const Shape = MedianShape(Same);
  if (Same.length && Shape && IsPartial(Reading, Shape)) {
    const At = MedianXY(Same), Rounded = { x: Number(At.x.toFixed(2)), y: Number(At.y.toFixed(2)) };
    return { Object: { ...Reading, ...Rounded, sizeCm: Shape.SizeCm, orientedSizeCm: null, yawDeg: null,
      topZ: Shape.TopZ ?? Reading.topZ, heightCm: Shape.HeightCm ?? Reading.heightCm },
      History, Used: Same.length, ShiftCm: Math.hypot(Rounded.x - Reading.x, Rounded.y - Reading.y),
      Partial: { Measured: Footprint(Reading), SizeCm: Shape.SizeCm } };
  }
  if (!Options.Clean) return AsMeasured(History);
  const Centre = Same.length ? MedianXY(Same) : null;
  const Moved = !Centre || Same.length < History.length || Math.hypot(Reading.x - Centre.x, Reading.y - Centre.y) >= StableRules.JumpCm;
  // (A copy: the caller may move the reading itself to the median, App.tsx.)
  const Kept = [...(Moved ? [] : Same), { ...Reading }].slice(-StableRules.Window);
  if (Kept.length < StableRules.MinReadings) return AsMeasured(Kept);
  const At = MedianXY(Kept);
  const Rounded = { x: Number(At.x.toFixed(2)), y: Number(At.y.toFixed(2)) };
  return { Object: { ...Reading, ...Rounded }, History: Kept, Used: Kept.length, ShiftCm: Math.hypot(Rounded.x - Reading.x, Rounded.y - Reading.y) };
}
