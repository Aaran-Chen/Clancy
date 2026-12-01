// "grab the pill bottle" at the bookshelf cabinet of 2026-10-06 15:01:01Z, on the bridge's /locate replies that
// back end/TestAutomaticScene.py (CabinetSceneTests) writes from the recorded frame: as placed, and with the bottle
// slid 3 cm toward the arm, clear of the books (a counterfactual render), with the task's reach (SceneGeometry
// AssumeTaskReachFree, H2) off and on. This suite has them written afresh, into a folder of its own, by this
// checkout's back end before it runs: they used to be read from whatever TestAutomaticScene.py had last left, and
// without them the tests skipped. Without the recorded frame that fails, RECORDING MISSING. No bridge, no camera.
import { build as Build } from 'esbuild';
import { execFileSync as Execute } from 'node:child_process';
import { existsSync as Exists, readFileSync as ReadFile, rmSync as Remove } from 'node:fs';
import { createRequire as CreateRequire } from 'node:module';
import { test as Test } from 'node:test';
import Assert from 'node:assert/strict';
import Path from 'node:path';
import { fileURLToPath as FilePath } from 'node:url';
// (2026-11-07: the arm wears the soft gripper since b6329b9. This replay of the 2026-10-06 cabinet asserts what the planner did
// with the stock jaws, so the app is bundled on their geometry: UiTestLib.mjs StockGripper. And on the CAD alignment the
// Home servo steps below were recorded with, v4: RecordedAlignment, since d2bbaa3, Aaran 2026-11-10, alignment v6.)
import { BackendPython, RecordedAlignment, StockGripper } from './UiTestLib.mjs';

const Root = Path.dirname(FilePath(import.meta.url));
const Backend = Path.join(Root, '..', 'back end');
const Scenes = Path.join(Backend, 'TestArtifacts', 'CabinetScenesForGrasp');
const Reply = Name => JSON.parse(ReadFile(Path.join(Scenes, `${Name}.json`), 'utf8'));
// The replies, written now (about 30 s); its failure (a RECORDING MISSING above all) is this suite's.
Remove(Scenes, { recursive: true, force: true });
const Python = BackendPython();
let Written = null;
try {
  Execute(Python, ['-m', 'unittest', 'TestAutomaticScene.CabinetSceneTests.test_moved_clear_of_the_books_nothing_stands_against_the_bottle'],
    { cwd: Backend, encoding: 'utf8', stdio: 'pipe', timeout: 600_000,
      env: { ...process.env, SO101_CABINET_SCENES: Scenes, SO101_DEPTH_CAMERA: '0', SO101_RECORDER: '0', PYTHONDONTWRITEBYTECODE: '1' } });
} catch (Failure) {
  Written = `the cabinet replies could not be written (back end/TestAutomaticScene.py CabinetSceneTests):\n${String(Failure.stderr || Failure.message).slice(-3000)}`;
}
const Missing = Written ?? (['recorded', 'moved_3cm', 'moved_3cm_reach'].find(Name => !Exists(Path.join(Scenes, `${Name}.json`))) ? 'no cabinet replies written' : null);
const Fixture = { name: 'no-declared-surfaces', setup(Builder) {
  Builder.onLoad({ filter: /DeclaredSurfaces\.json$/ }, () => ({ loader: 'json', contents: JSON.stringify({ Surfaces: [] }) }));
} };
const Bundle = await Build({ stdin: { contents: ReadFile(Path.join(Root, 'src/App.tsx'), 'utf8')
  + '\nexport * from "./lib/AiMeasurements";\nexport * from "./lib/GraspPlan";\nexport { GripperLowestZ } from "./lib/AiTableFloor";'
  + '\nexport { INITIAL_SERVOS, currentAngles, forwardKinematics, mirrorDisplayPoint, solveIkPreview, modelPointFromDisplayPoint } from "./lib/robotModel";',
  resolveDir: Path.join(Root, 'src'), loader: 'tsx' }, bundle: true, platform: 'node', format: 'cjs', write: false, loader: { '.css': 'empty' },
  plugins: [Fixture, RecordedAlignment, StockGripper], logLevel: 'error' });
globalThis.window ??= { location: { hostname: 'localhost' } };
const AppModule = { exports: {} };
new Function('require', 'module', 'exports', Bundle.outputFiles[0].text)(CreateRequire(import.meta.url), AppModule, AppModule.exports);
const Api = AppModule.exports;

// The arm at Home for the capture (the camera gate's replay of 15:01), and the joint limits the bridge reported then.
const Servos = structuredClone(Api.INITIAL_SERVOS);
for (const [Name, Raw] of Object.entries({ shoulder_pan: 3487, shoulder_lift: 3173, elbow_flex: 2686, wrist_flex: 864, wrist_roll: 1420, gripper: 699 })) {
  Object.assign(Servos[Name], { presentRaw: Raw, targetRaw: Raw, guiAngleRaw: null });
}
const Limits = { shoulder_pan: [-126.5625, 113.37890625], shoulder_lift: [-106.083984375, 105.46875], elbow_flex: [-90.263671875, 104.0625],
  wrist_flex: [-100.458984375, 105.029296875] };
function Grab(Name) {
  const Located = Api.ReadLocateResponse(Reply(Name));
  Assert.equal(Located.error, null);
  const Query = Api.ParseTaskObject('grab the pill bottle');
  const Tip = Api.mirrorDisplayPoint(Api.forwardKinematics(Api.currentAngles(Servos)).at(-1));
  const { Binding } = Api.ResolveTaskObject(Query, Located.objects, { LastSeen: null, Track: true, Tip });
  Assert.ok(Binding, 'the task binds the measured bottle');
  const Support = Api.TaskSupport(Binding.Object, Query.Name);
  Assert.equal(Support.Refusal, null);
  Assert.ok(Support.Floor.Scene, 'with its measured scene');
  const Context = { Servos, ElbowMode: 'down', Limits, ClearanceCm: 1.0, Floor: Support.Floor };
  return { Object: Binding.Object, Reach: Api.TaskObjectReachability(Binding.Object, Context, { Others: Api.NeighbourObjects(Located.objects, Binding.Object), Kind: Query.Name, Label: Query.Name }) };
}

Test('the replies are written from the recorded frame by this checkout', () => {
  Assert.equal(Missing, null);
});

// Aaran, 2026-11-01 ("grab it as placed", "Loosen all restrictions"): against the books it plans, the books kept as a caveat
// (refused before that: GRASP ANYTHING, 2026-10-22). On this 2026-10-06 frame PlanGrasp's side entry finds nothing and the
// search from above plans it: only the Approach, where one comes, slides in level.
Test('as placed, against the books, the grasp is planned, the books named', () => {
  Assert.equal(Missing, null);
  const { Object, Reach } = Grab('recorded');
  Assert.ok(Math.hypot(Object.x + 25.0, Object.y - 40.7) < 1.0 && Math.abs(Object.z - 4.2) < 0.5, JSON.stringify(Object));
  Assert.equal(Reach.Kind, 'graspable', Reach.Text);
  const Plan = Reach.Plan;
  // Against the books at the edge of its reach (42 cm) the grip may be shallow and warn that it may slip: it plans, no more.
  Assert.ok(Plan.Pitch >= -25 && Plan.Pitch <= Api.GraspRules.SidePitchCeilingDeg, `wrist ${Plan.Pitch}`);
  Assert.ok(Plan.Grasp.z > Object.z + 2 && Plan.Grasp.z < Object.topZ, JSON.stringify(Plan.Grasp));
  if (Plan.Approach) Assert.equal(Plan.Hover.z, Plan.Grasp.z);
  Assert.ok(Plan.Caveats.some(Caveat => /^the camera did not measure it apart from the observed environment against it \(at X -2[6-9]\.\d, Y 4[2-4]\.\d, Z 1\d\.\d to 1\d\.\d\)/.test(Caveat)), JSON.stringify(Plan.Caveats));
  console.log(JSON.stringify({ Pitch: Plan.Pitch, Hover: Plan.Hover, Grasp: Plan.Grasp, Open: Plan.OpenFraction, Deep: Plan.Deep, Ms: Plan.Ms, Warnings: Plan.Warnings }));
});

// Since 2026-11-01 what the camera did not see counts as empty with the task's reach off too (SceneGeometry.UnobservedIsFree).
Test('moved clear of the books, the space the camera cannot see beside the bottle no longer refuses it', () => {
  Assert.equal(Missing, null);
  const { Reach } = Grab('moved_3cm');
  Assert.equal(Reach.Kind, 'graspable', Reach.Text);
  console.log(JSON.stringify({ Pitch: Reach.Plan.Pitch, Grasp: Reach.Plan.Grasp, Approach: Reach.Plan.Approach?.Kind ?? null, Ms: Reach.Plan.Ms }));
});

Test("moved clear, with the task's reach taken as empty where unobserved (H2), it is planned with a near-level wrist", () => {
  Assert.equal(Missing, null);
  const { Object, Reach } = Grab('moved_3cm_reach');
  Assert.equal(Reach.Kind, 'graspable', Reach.Text);
  const Plan = Reach.Plan;
  Assert.ok(Plan.Pitch >= -20 && Plan.Pitch <= Api.GraspRules.SidePitchCeilingDeg, `wrist ${Plan.Pitch}`);
  // A side entry comes in level from its pregrasp; from above, the hover clears the top.
  Assert.ok((Plan.Approach ? Plan.Hover.z === Plan.Grasp.z : Plan.Hover.z >= Object.topZ + 2.9) && Plan.Grasp.z > Object.z + 2 && Plan.Grasp.z < Object.topZ, JSON.stringify([Plan.Grasp, Plan.Hover]));
  Assert.ok(Reach.BaseDistanceCm > 38 && Reach.BaseDistanceCm < 40, `${Reach.BaseDistanceCm} cm from the pan axis`);
  const Pose = Api.solveIkPreview({ ...Api.modelPointFromDisplayPoint(Plan.Grasp), wristPitch: Plan.Pitch }, 'down', Servos);
  Assert.ok(Api.GripperLowestZ(Pose.angles) > Object.z + 0.5, `the gripper over the cabinet top at the grasp: lowest ${Api.GripperLowestZ(Pose.angles)}, base ${Object.z}, wrist ${Plan.Pitch}, grasp ${JSON.stringify(Plan.Grasp)}`);
  console.log(JSON.stringify({ Pitch: Plan.Pitch, Hover: Plan.Hover, Grasp: Plan.Grasp, Open: Plan.OpenFraction, Side: Plan.Side, Distance: Reach.BaseDistanceCm }));
});

// Aaran, 2026-11-01: "Make sure it will always try". A pill bottle on a low shelf at r 35 was refused as "no grasp is physically
// possible" (15:53), and the arm reaches beside it. This scene is the bottle moved beyond every checked plan: it stays refused by
// the planner, with a pose to try and a step to take, and a pose only where the arm truly reaches one.
Test('where no plan is found the task still tries, from any pose the arm reaches beside it', () => {
  const Prism = { Label: 'pill bottle', Footprint: [{ x: -11.8, y: 33.6 }, { x: -8, y: 33.6 }, { x: -8, y: 36.6 }, { x: -11.8, y: 36.6 }], BaseZ: -13.7, TopZ: -5.8, SupportZ: -13.4,
    Centre: { x: -9.9, y: 35.1 }, SizeCm: [3.8, 3.0] };
  const Try = Api.TryAnywayPose(Prism, { Servos, ElbowMode: 'down', Limits });
  Assert.ok(Try, 'the arm reaches beside it');
  Assert.ok(Try.Grasp.x > -8 && Try.Grasp.z < Prism.TopZ && Try.Grasp.z >= (Prism.BaseZ + Prism.TopZ) / 2 - 0.01 && Try.Hover.z > Prism.TopZ, JSON.stringify(Try));
  const Far = { ...Prism, Footprint: Prism.Footprint.map(P => ({ x: P.x, y: P.y + 30 })), Centre: { x: -9.9, y: 65.1 } };
  Assert.equal(Api.TryAnywayPose(Far, { Servos, ElbowMode: 'down', Limits }), null, 'nothing to try out of reach');
});
