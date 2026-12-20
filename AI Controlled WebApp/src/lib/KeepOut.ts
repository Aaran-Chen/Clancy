// KEEP-OUT LINE: a line on the desk the arm must never reach past (Aaran 2026-12-03: "dont mess or try to mess
// with stuff beyhond the red line"). Everything on the far side of it (away from the robot) is his: it is never
// a task object, never trash, and the gripper's tool point never goes there.
// Measured from the depth camera (display cm, desk z about -1) along the red tape at 2026-12-03 23:44:
// left end (11.7, 50.6), right end (-11.0, 43.7). The line is taken as extended past both ends.

export type KeepOutPoint = { x: number; y: number };
export type KeepOutLine = { Name: string; A: KeepOutPoint; B: KeepOutPoint; Robot: KeepOutPoint; MarginCm: number };

// MarginCm: how close a tool-point target may come to the line, so the jaws around the tool point stay short of it.
export const RedLine: KeepOutLine = { Name: "the red line", A: { x: 11.7, y: 50.6 }, B: { x: -11.0, y: 43.7 },
  Robot: { x: -13.3, y: 0 }, MarginCm: 3 };

// Signed distance (cm) of a point past the line: positive on the far side (away from the robot), negative on the robot's side.
export function BeyondCm(Line: KeepOutLine, Point: KeepOutPoint): number {
  const Dx = Line.B.x - Line.A.x, Dy = Line.B.y - Line.A.y, Length = Math.hypot(Dx, Dy);
  const Nx = -Dy / Length, Ny = Dx / Length;
  const Side = (P: KeepOutPoint) => Nx * (P.x - Line.A.x) + Ny * (P.y - Line.A.y);
  return Side(Line.Robot) > 0 ? -Side(Point) : Side(Point);
}

// An object whose centre is past the line is not the arm's to touch.
export function KeepOutAllows(Line: KeepOutLine | null, Object_: KeepOutPoint): boolean {
  return !Line || BeyondCm(Line, Object_) <= 0;
}

// Why a tool-point target (or an estimate the reply points at) is refused: it is past the line, or within the margin of it.
export function KeepOutViolation(Line: KeepOutLine | null, Point: KeepOutPoint | null | undefined, MarginCm = Line?.MarginCm ?? 0): string | null {
  if (!Line || !Point || !Number.isFinite(Point.x) || !Number.isFinite(Point.y)) return null;
  const Past = BeyondCm(Line, Point);
  if (Past <= -MarginCm) return null;
  return Past > 0
    ? `the point (${Point.x.toFixed(1)}, ${Point.y.toFixed(1)}) is ${Past.toFixed(1)} cm past ${Line.Name}, where nothing may be touched`
    : `the point (${Point.x.toFixed(1)}, ${Point.y.toFixed(1)}) is ${(-Past).toFixed(1)} cm from ${Line.Name} (the gripper keeps ${MarginCm} cm short of it)`;
}

// The prompt's line about it.
export function KeepOutPromptLine(Line: KeepOutLine | null): string {
  return Line ? `KEEP-OUT: never move the gripper past ${Line.Name} on the desk (from (${Line.A.x}, ${Line.A.y}) to (${Line.B.x}, ${Line.B.y}) cm, extended); `
    + "every object beyond it belongs to the user and is never a target, never trash and never touched." : "";
}
