// Replays the GRASP PLANs a recorded session made (src/lib/AiMeasurements.ts TaskObjectReachability), on the inputs the
// recording holds: the /locate reply the plan was made from (grounding.jsonl "locate"), the servo raws of that step (the
// model request's "Current servo positions"), and the task's grasp settings (the grasp_plan event). For each new plan it
// times the two searches the app runs at once (clear of every neighbour, and NeighboursWarn), and writes each result in a
// canonical form, so a change to the planner can be held to the same results (--golden writes them, --check compares).
//
//   node scripts/ReplayGraspPlans.mjs --captures "<back end>/captures" --days 2026-12-03,2026-12-04 [--golden out.json | --check out.json]
//        [--only 17:04] [--limit 20] [--rules RimSearchMs=1e9]
//
// No bridge, no model, no hardware: it reads the recording and runs the planner in this process.
import { build as Build } from 'esbuild';
import { createRequire as CreateRequire } from 'node:module';
import Fs from 'node:fs';
import Path from 'node:path';
import { fileURLToPath as FilePath } from 'node:url';

const Root = Path.dirname(Path.dirname(FilePath(import.meta.url)));
const Args = Object.fromEntries(process.argv.slice(2).reduce((Pairs, Arg, Index, All) => {
  if (Arg.startsWith('--')) Pairs.push([Arg.slice(2), All[Index + 1] && !All[Index + 1].startsWith('--') ? All[Index + 1] : true]);
  return Pairs;
}, []));
const Captures = Args.captures ?? Path.join(Root, '..', 'back end', 'captures');
const Days = String(Args.days ?? '2026-12-04').split(',');

const Bundle = await Build({ stdin: { contents: `export { ReadLocateResponse, TaskObjectReachability, TaskSupport, KeptDeskFloor } from './lib/AiMeasurements';
  export { NeighbourObjects, GraspRules } from './lib/GraspPlan';
  export { INITIAL_SERVOS } from './lib/robotModel';`, resolveDir: Path.join(Root, 'src'), loader: 'ts' },
  bundle: true, platform: 'node', format: 'cjs', write: false, loader: { '.css': 'empty' }, logLevel: 'error' });
globalThis.window ??= { location: { hostname: 'localhost' } };
const Module = { exports: {} };
new Function('require', 'module', 'exports', Bundle.outputFiles[0].text)(CreateRequire(import.meta.url), Module, Module.exports);
const Api = Module.exports;
// --rules RimSearchMs=1e9 (or JSON): GraspRules overridden for the run. The planner's clock-bounded searches (RimSearchMs,
// BestEffortRefuseMs, SearchCapMs) plan differently on a loaded PC; unbounded, two versions compare on the same work.
if (Args.rules) Object.assign(Api.GraspRules, String(Args.rules).trim().startsWith('{') ? JSON.parse(Args.rules)
  : Object.fromEntries(String(Args.rules).split(',').map(Pair => Pair.split('=')).map(([Key, Value]) => [Key.trim(), Number(Value)])));

const ReadJsonl = File => Fs.existsSync(File) ? Fs.readFileSync(File, 'utf8').split('\n').filter(Boolean).map(Line => JSON.parse(Line)) : [];
const RawsOf = Text => {
  const Raws = {};
  for (const Match of Text.matchAll(/^(shoulder_pan|shoulder_lift|elbow_flex|wrist_flex|wrist_roll|gripper): present_raw (\d+)/gm)) Raws[Match[1]] = Number(Match[2]);
  return Object.keys(Raws).length === 6 ? Raws : null;
};
const Snapshot = Raw => {
  const Servos = structuredClone(Api.INITIAL_SERVOS);
  for (const [Name, Value] of Object.entries(Raw)) Object.assign(Servos[Name], { presentRaw: Value, targetRaw: Value, guiAngleRaw: null });
  return Servos;
};
const R = (Value, Places = 2) => typeof Value === 'number' ? Number(Value.toFixed(Places)) : Value;
const P = Point => Point ? { x: R(Point.x), y: R(Point.y), z: R(Point.z) } : null;
// The plan as the app uses it, rounded (what the GRASP PLAN line, the steps and the guard read).
const Canonical = Reach => {
  if (!Reach) return null;
  const Plan = Reach.Plan;
  return { kind: Reach.Kind ?? null, refusal: Reach.Refusal ? { code: Reach.Refusal.Code ?? null, text: Reach.Refusal.Text ?? null } : null,
    plan: Plan ? { pitch: R(Plan.Pitch), hoverPitch: R(Plan.HoverPitch), grasp: P(Plan.Grasp), hover: P(Plan.Hover), side: Plan.Side, heightBy: Plan.HeightBy,
      open: R(Plan.OpenFraction), closing: Plan.Closing?.Mode ?? null, offset: R(Plan.OffsetCm), widthEff: R(Plan.WidthEffCm),
      preset: Plan.WristPreset ? { name: Plan.WristPreset.Name, missed: (Plan.WristPreset.Missed ?? []).map(Miss => Miss.Name) } : null,
      pushIn: Plan.PushIn ? { start: P(Plan.PushIn.Start), stop: P(Plan.PushIn.Stop) } : null, pushInMissed: Plan.PushInMissed ?? null,
      rim: Plan.Rim ? { variant: Plan.Rim.Variant ?? null } : null, rollRaw: Plan.RollRaw ?? null, warnings: Plan.Warnings ?? null } : null };
};

const Cases = [];
for (const Day of Days) {
  const Dir = Path.join(Captures, Day, 'recording');
  const Ai = ReadJsonl(Path.join(Dir, 'ai.jsonl'));
  const Locates = ReadJsonl(Path.join(Dir, 'grounding.jsonl')).filter(Row => Row.kind === 'locate' && Row.ok && Row.task_object);
  const Models = Ai.filter(Row => Row.kind === 'model' && Row.request?.messages?.length >= 3);
  for (const Event of Ai.filter(Row => Row.kind === 'app' && Row.type === 'grasp_plan' && !Row.kept)) {
    if (Args.only && !Event.time.slice(11).startsWith(String(Args.only))) continue;
    const Locate = Locates.filter(Row => Row.time <= Event.time).at(-1);
    if (!Locate || Event.t - Locate.t > 240) continue;
    // That step's servo raws: the model request after the plan, else the one before it.
    const Text = Model => Model.request.messages.filter(Message => Message.role === 'user' && Message.content).at(-1)?.content ?? '';
    const After = Models.find(Model => Model.time >= Event.time && Model.t - Event.t < 30);
    const Before = Models.filter(Model => Model.time <= Event.time).at(-1);
    const Raws = (After && RawsOf(Text(After))) ?? (Before && RawsOf(Text(Before)));
    if (!Raws) continue;
    const Located = Api.ReadLocateResponse(Locate);
    const Object_ = Located?.objects.find(Item => Item.taskMatch) ?? Located?.objects.find(Item => Item.label === Event.label);
    if (!Object_) continue;
    Cases.push({ Day, Event, Located, Object_, Raws });
  }
}
const Limit = Args.limit ? Number(Args.limit) : Cases.length;
const Results = [];
for (const Case of Cases.slice(0, Limit)) {
  const { Event, Located, Object_, Raws } = Case;
  const Floor = Api.KeptDeskFloor(Api.TaskSupport(Object_, Event.label).Floor, Object_, null);
  const Context = { Servos: Snapshot(Raws), ElbowMode: 'up', Limits: undefined, ClearanceCm: Event.grasp_gap_cm ?? null,
    WristPreset: Event.wrist_preset_setting ?? 'auto', WristPresetBy: Event.wrist_preset_by ?? null, PushIn: Boolean(Event.push_in_asked),
    ...(Floor.Surface || Floor.Solids?.length ? { Floor } : {}) };
  const Planned = { Others: Api.NeighbourObjects(Located.objects, Object_), Kind: Event.label, Label: Event.label };
  const Run = Ctx => { const Started = performance.now(); const Reach = Api.TaskObjectReachability(Object_, Ctx, Planned); return { Ms: Math.round(performance.now() - Started), Reach }; };
  const Clear = Run(Context), Warn = Run({ ...Context, NeighboursWarn: true });
  const Recorded = { pitch: Event.pitch, grasp: Event.grasp, preset: Event.wrist_preset ?? null, code: Event.code, ms: Event.ms };
  const Row = { time: Event.time, label: Event.label, recorded: Recorded, clearMs: Clear.Ms, warnMs: Warn.Ms, clear: Canonical(Clear.Reach), warn: Canonical(Warn.Reach) };
  const Chosen = Row.clear?.plan ?? Row.warn?.plan;
  const Matches = Chosen && Event.grasp ? Math.hypot(Chosen.grasp.x - Event.grasp.x, Chosen.grasp.y - Event.grasp.y, Chosen.grasp.z - Event.grasp.z) < 0.2 && Math.abs(Chosen.pitch - Event.pitch) < 0.2
    : !Chosen && !Event.grasp;
  Row.matchesRecording = Boolean(Matches);
  Results.push(Row);
  console.log(`${Event.time.slice(0, 19)} ${Event.label.padEnd(16)} recorded ${String(Event.ms).padStart(6)} ms | replay clear ${String(Clear.Ms).padStart(6)} ms, warn ${String(Warn.Ms).padStart(6)} ms`
    + ` | ${Chosen ? `pitch ${Chosen.pitch} preset ${Chosen.preset?.name ?? '-'}` : `refused ${Row.clear?.refusal?.code ?? Row.clear?.kind}`} | same as recorded: ${Row.matchesRecording}`);
}
if (Args.golden) Fs.writeFileSync(Args.golden, JSON.stringify(Results.map(({ clearMs, warnMs, ...Rest }) => Rest), null, 1));
if (Args.check) {
  const Golden = JSON.parse(Fs.readFileSync(Args.check, 'utf8'));
  let Differ = 0;
  for (const [Index, Row] of Results.entries()) {
    const { clearMs, warnMs, ...Rest } = Row;
    if (JSON.stringify(Rest) !== JSON.stringify(Golden[Index])) { Differ += 1; console.log(`DIFFERS: ${Row.time} ${Row.label}`); }
  }
  console.log(Differ ? `${Differ} of ${Results.length} plans differ from ${Args.check}` : `all ${Results.length} plans equal ${Args.check}`);
  if (Differ) process.exitCode = 1;
}
const Total = Results.reduce((Sum, Row) => Sum + Math.max(Row.clearMs, Row.warnMs), 0);
console.log(`${Results.length} plans, ${Results.filter(Row => Row.matchesRecording).length} match the recording; replay wall time (the slower of the two searches each): ${Math.round(Total)} ms`);
