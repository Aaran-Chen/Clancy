// TRASH SORT (2026-12-03, Aaran: "its not going for the right stuff"). A trash-sorting task ("clear the trash off the
// desk") first asks the model, with thinking on and a strict rubric, which measured objects are trash; that list is
// LOCKED for the task: only an object on it marked trash may become the task object, and the model is shown the list at
// every check-in. Tonight qwen4 (and qwen3.8 15/15 before it) called the sealed Barebells bar, the banknotes, Aaran's
// sheet and the foam puzzle piece trash in the task's own reply; the separate, thinking classification called them right
// in 17 of 18 replays of the recorded frames (TrainingCache/eval/classify-2026-12-03, Classify.py), and the one
// miss was thinking that ran out of tokens, which the retry with low thinking covers.
// It also fixes the generic phrase's binding: "each piece" bound the tissue box under the crumpled tissue (Q1,
// 2026-12-03 23:17), because the two stood within 1.5 cm and the bigger, better measured box won the spot.
import type { LocatedObject } from "./AiMeasurements";

/** A typed task that sorts trash: its words, not the object it names. */
export function IsTrashSortTask(Task: string | null | undefined): boolean {
  return !!Task && /\b(trash|rubbish|garbage|junk|litter)\b|\bclean(?:\s+up)?\s+(?:the\s+|my\s+)?desk\b|\bclear\s+(?:off\s+)?(?:the\s+|my\s+)?desk\b/i.test(Task);
}

export const TrashRubric = `You sort a desk for a robot arm that throws trash into its basket. Decide, for each listed object, whether it is TRASH.

TRASH (throw away) only when the object itself is clearly used up, crumpled, empty, crushed, torn or discarded:
- a crumpled paper or tissue ball, a balled-up wrapper
- a drink can standing or lying loose on the desk (empty, opened or crushed: a loose can on a desk is an empty can)
- a crumpled, crushed, dented or empty plastic bottle or cup (Aaran 2026-12-04: "the crumpled and empty bottle" is trash),
  for example a squashed green and white bottle or cup standing or lying by the desk's edge
- a torn, ripped or crumpled small wrapper scrap or packet (red, silver, foil), clearly opened and empty

NOT TRASH (leave it):
- a sealed snack or protein bar: a long rectangular printed packet (for example a dark blue packet with white brand text such as "Barebells" or "CHOCOLATE DOUGH") is a full sealed bar even when it lies flat, NOT trash
- paper that is flat: a sheet, page, form or stack of paper, a notebook, anything being written on or near a person's hands
- money (banknotes, bills, coins) in any shape, even folded or crumpled
- toys and puzzle pieces: a blue and white foam puzzle piece with notched, wavy edges (it can look like a tray, frame, eraser or crinkled wrapper) is a toy, NOT trash
- blocks, tools, pens, electronics, earbuds or their case, a clean undamaged mug or a full capped bottle, containers, boxes, tissue boxes and tissue cubes, tape, cloths, the orange cloth in the basket
- anything held by, under or touching a person
If you are unsure, it is NOT trash.

Each object is given with an id, the detector's label (it can be wrong: judge from the picture), its box in the image (x1,y1,x2,y2 in pixels of the image) and its measured position. Look at the image inside each box before deciding.`;

const AskJson = `Reply with JSON only, no prose before or after:
{"objects": [{"id": <id>, "label": "<what it really is, 2-5 words>", "trash": true|false, "reason": "<one short line: what you see that decides it>"}]}
List every id exactly once, in order.`;

type BoxedObject = LocatedObject;

/** The classification request's text: every measured object, its box in pixels and its position. */
export function TrashObjectLines(Objects: BoxedObject[], Width = 1280, Height = 720): string {
  return Objects.map((Object_, Id) => {
    const B = Object_.box;
    const Box = B ? `box (${Math.round(B[0] * Width)},${Math.round(B[1] * Height)},${Math.round(B[2] * Width)},${Math.round(B[3] * Height)})` : "box unknown";
    const Size = Object_.sizeCm ? `, footprint ${Object_.sizeCm[0].toFixed(0)} x ${Object_.sizeCm[1].toFixed(0)} cm` : "";
    return `id ${Id}: "${Object_.label}", ${Box}, at X=${Object_.x.toFixed(1)} Y=${Object_.y.toFixed(1)} cm, base Z=${Object_.z.toFixed(1)}`
      + (Object_.topZ != null ? `, top Z=${Object_.topZ.toFixed(1)}` : "") + Size + (Object_.supportBranch === "bin" ? ", in the basket" : "");
  }).join("\n");
}

/** The classification's chat messages (system rubric, the object list, then the image), image as base64 without a data: prefix. */
export function TrashClassifyMessages(Objects: BoxedObject[], ImageBase64: string, Width = 1280, Height = 720) {
  return [{ role: "system" as const, content: TrashRubric },
    { role: "user" as const, content: `Objects measured on and around the desk:\n${TrashObjectLines(Objects, Width, Height)}\n\n${AskJson}` },
    { role: "user" as const, content: "", images: [ImageBase64] }];
}

// Picked: carried to the basket in this task; nothing measured near its old spot is it any more (TrashLockAllows).
export type TrashItem = { Id: number; Label: string; Measured: string; X: number; Y: number; Z: number; TopZ: number | null; Trash: boolean; Reason: string;
  Picked?: boolean };
export type TrashList = { Task: string; At: number; Items: TrashItem[]; Seconds: number | null; Retried: boolean };

/** The reply read against the objects it was asked about; null without a usable JSON list. Ids it skipped are not trash. */
export function ParseTrashClassification(Content: string, Objects: LocatedObject[]): TrashItem[] | null {
  let Parsed: unknown;
  try {
    Parsed = JSON.parse(Content.slice(Content.indexOf("{"), Content.lastIndexOf("}") + 1));
  } catch {
    return null;
  }
  const Rows = Parsed && typeof Parsed === "object" && Array.isArray((Parsed as { objects?: unknown }).objects) ? (Parsed as { objects: unknown[] }).objects : null;
  if (!Rows) return null;
  const Called = new Map<number, { Label: string; Trash: boolean; Reason: string }>();
  for (const Row of Rows) {
    if (!Row || typeof Row !== "object") continue;
    const R = Row as Record<string, unknown>;
    const Id = Number(R.id);
    if (!Number.isInteger(Id) || Id < 0 || Id >= Objects.length || Called.has(Id)) continue;
    Called.set(Id, { Label: typeof R.label === "string" ? R.label : Objects[Id].label, Trash: R.trash === true,
      Reason: typeof R.reason === "string" ? R.reason : "" });
  }
  if (!Called.size) return null;
  return Objects.map((Object_, Id) => {
    const Call = Called.get(Id);
    return { Id, Label: Call?.Label ?? Object_.label, Measured: Object_.label, X: Object_.x, Y: Object_.y, Z: Object_.z, TopZ: Object_.topZ,
      Trash: Call?.Trash === true, Reason: Call ? Call.Reason : "not classified: kept" };
  });
}

// A measured object is the classified one within this distance (XY, cm) of where it was classified.
export const TrashLockCm = 3;
const Xy = (A: { x: number; y: number } | { X: number; Y: number }, B: { X: number; Y: number }) =>
  Math.hypot(("x" in A ? A.x : A.X) - B.X, ("y" in A ? A.y : A.Y) - B.Y);

/**
 * Which classified item a measured object is: within TrashLockCm, the one with its label first (a crumpled tissue on a
 * tissue box stands within 1 cm of it), else the nearest (base height included); null when none is that close.
 */
export function ClassifiedItemOf(Items: TrashItem[], Object_: { x: number; y: number; z?: number; label?: string }): TrashItem | null {
  // Nearest by base height too where it is known: a ball renamed on its box stands centimetres above the box's base.
  const Apart = (Item: TrashItem) => Object_.z != null ? Math.hypot(Xy(Object_, Item), Object_.z - Item.Z) : Xy(Object_, Item);
  const Near = Items.filter(Item => Xy(Object_, Item) <= TrashLockCm).sort((A, B) => Apart(A) - Apart(B));
  return Near.find(Item => Object_.label != null && Item.Measured.toLowerCase() === Object_.label.toLowerCase()) ?? Near[0] ?? null;
}

// CRUSHABLE TRASH: the grip the jaws close on cups, bottles, cans and paper with by default. Gentle at first (Q12, 2026-12-04:
// the full-strength close on the crushed cup squeezed it and pushed the arm off its hold); back to normal after Q14, where
// the gentle grip let the cup slip, now that the bridge re-anchors a squeeze instead of stopping (ccb228a).
// A grip the user, the settings or the task words chose stands; the model's does not.
export const CrushableTrash = /\b(cups?|bottles?|cans?|paper|papers|tissues?|napkins?|wrappers?|packets?|cartons?)\b/i;
export function CrushableTrashGrip<C extends { Level: string | null; By: string | null }>(Choice: C, List: TrashList | null,
  Object_: { x: number; y: number; z?: number; label?: string } | null): C | { Level: "normal"; By: "task" } {
  // (The model's own choice does not stand: Q16 00:48:10 it chose gentle, the GRASP PLAN closed only to 30% and held nothing.)
  if ((Choice.Level && Choice.By !== "ai") || !Object_) return Choice;
  // A direct pick, no trash sort ("pick up the green paper cup and drop it into your basket", Q24 2026-12-04): the object's
  // own name decides it.
  if (!List) return CrushableTrash.test(Object_.label ?? "") ? { Level: "normal", By: "task" } : Choice;
  const Item = ClassifiedItemOf(List.Items, Object_);
  return Item?.Trash && (CrushableTrash.test(Item.Label) || CrushableTrash.test(Item.Measured)) ? { Level: "normal", By: "task" } : Choice;
}

/** Whether the locked list lets this measured object be the task's object (a grasp target). */
export function TrashLockAllows(List: TrashList | null, Object_: { x: number; y: number; z?: number; label?: string }): boolean {
  if (!List) return true;
  const Item = ClassifiedItemOf(List.Items, Object_);
  return Item?.Trash === true && !Item.Picked;
}

/**
 * The name the measuring (bridge /locate) is asked to find for a trash-sorting task, or null to ask with the task's
 * own phrase: the trash item the task object is bound to (the one within TrashLockCm of where it was last measured),
 * else the first trash item not yet carried to the basket (the one the first bind takes). "each piece" named nothing,
 * so the single call flagged no row and the strict task query ran on 85% of the 2026-12-04 captures (1.6 s each); a
 * concrete name ("crumpled paper ball") is found in the same call. What may be grasped is still decided by the lock.
 */
export function TrashLocateLabel(List: TrashList | null, LastSeen: { x: number; y: number; z?: number; label?: string } | null): string | null {
  if (!List) return null;
  const Bound = LastSeen ? ClassifiedItemOf(List.Items, LastSeen) : null;
  const Item = Bound?.Trash && !Bound.Picked ? Bound : List.Items.find(Each => Each.Trash && !Each.Picked) ?? null;
  const Label = Item?.Label.trim() || Item?.Measured.trim() || "";
  return Label ? Label.slice(0, 60) : null;
}

/**
 * A reply that points at an object the list keeps: its target_estimate_cm within TrashLockCm of an item classified NOT
 * trash and of no trash item. The reason the task pauses, or null.
 */
export function TrashLockViolation(List: TrashList | null, Estimate: { x: number; y: number } | null): string | null {
  if (!List || !Estimate) return null;
  const Near = List.Items.filter(Item => Xy(Estimate, Item) <= TrashLockCm);
  if (!Near.length || Near.some(Item => Item.Trash)) return null;
  const Kept = Near.sort((A, B) => Xy(Estimate, A) - Xy(Estimate, B))[0];
  return `the AI pointed at the ${Kept.Label} (${Kept.Measured}), which the trash list locked at the task's start keeps: ${Kept.Reason || "not trash"}`;
}

/**
 * The locked list as the prompt's lines: what may be picked up, and what must stay. A trash item with no object measured
 * within TrashLockCm of it now (Now given) is said to be gone, likely in the basket.
 */
export function TrashListLines(List: TrashList, Now: LocatedObject[] | null = null): string {
  const Gone = (Item: TrashItem) => Now != null && !Now.some(Object_ => Xy(Object_, Item) <= TrashLockCm);
  const Trash = List.Items.filter(Item => Item.Trash);
  const Keep = List.Items.filter(Item => !Item.Trash);
  const Line = (Item: TrashItem) => `- ${Item.Label} (measured as "${Item.Measured}") at X=${Item.X.toFixed(1)} Y=${Item.Y.toFixed(1)}: ${Item.Reason}`;
  return ["TRASH LIST (locked when this task started, from a separate careful look at this scene): you may pick up ONLY these, one at a time:",
    ...(Trash.length ? Trash.map(Item => Line(Item) + (Item.Picked ? " [DONE: carried to the basket in this task; whatever is measured near its spot now is something else]"
      : Gone(Item) ? " [not measured at its spot now: it may already be in the basket]" : "")) : ["- (none: say done)"]),
    "NOT TRASH (never pick up, push or move these; they stay on the desk):", ...Keep.map(Line),
    "Do not add trash items of your own: anything not on the TRASH LIST stays. When every TRASH LIST item is in the basket, say done."].join("\n");
}

/** The reply's "reasoning" (the model's stated reason for this step), or null. */
export function ExtractReasoning(Content: string): string | null {
  try {
    const Parsed = JSON.parse(Content.slice(Content.indexOf("{"), Content.lastIndexOf("}") + 1)) as Record<string, unknown>;
    return typeof Parsed.reasoning === "string" && Parsed.reasoning.trim() ? Parsed.reasoning.trim() : null;
  } catch {
    const Match = Content.match(/"reasoning"\s*:\s*"((?:[^"\\]|\\.)*)"/);
    return Match ? Match[1] : null;
  }
}

// How long the classification may think (medium), then the one retry (low) when it gives no JSON.
export const TrashClassifyTimeoutMs = 60000;

/**
 * One classification of the measured objects on this frame (thinking medium, then low once if no usable JSON came back);
 * null when neither gave one. ImageUrl: the frame's data URL. Calls Ollama the way the app does (same num_ctx and
 * num_batch, or it reloads the model), through the dev server's /ollama proxy, which records it in ai.jsonl.
 */
export async function ClassifyTrash(Objects: LocatedObject[], ImageUrl: string, Model: string, Task: string, Signal: AbortSignal,
  Options: { Url: string; NumCtx: number; NumBatch: number; KeepAlive: string; Fetch?: typeof fetch }): Promise<TrashList | null> {
  const Image = ImageUrl.slice(ImageUrl.indexOf(",") + 1);
  const Started = performance.now();
  for (const [Attempt, Think] of (["medium", "low"] as const).entries()) {
    const Timeout = new AbortController();
    const Timer = setTimeout(() => Timeout.abort(), TrashClassifyTimeoutMs);
    const Abort = () => Timeout.abort();
    Signal.addEventListener("abort", Abort);
    try {
      const Response = await (Options.Fetch ?? fetch)(Options.Url, { method: "POST", headers: { "Content-Type": "application/json" }, signal: Timeout.signal,
        body: JSON.stringify({ model: Model, stream: false, think: Think, keep_alive: Options.KeepAlive, messages: TrashClassifyMessages(Objects, Image),
          options: { num_ctx: Options.NumCtx, num_batch: Options.NumBatch, temperature: 0.2, num_predict: 4000 } }) });
      if (Response.ok) {
        const Data = await Response.json() as { message?: { content?: string } };
        const Items = ParseTrashClassification(Data.message?.content ?? "", Objects);
        if (Items) return { Task, At: Date.now(), Items, Seconds: (performance.now() - Started) / 1000, Retried: Attempt > 0 };
      }
    } catch (Failure) {
      if (Signal.aborted) throw Failure;
    } finally {
      clearTimeout(Timer);
      Signal.removeEventListener("abort", Abort);
    }
  }
  return null;
}
