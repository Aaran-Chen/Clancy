import { build as Build } from 'esbuild';
import { createRequire as CreateRequire } from 'node:module';
import { test as Test } from 'node:test';
import Assert from 'node:assert/strict';
import Path from 'node:path';
import { fileURLToPath as FilePath } from 'node:url';

// CLANCY QUICK (src/lib/ClancyQuick.ts, src/lib/ClancyQuickBridge.ts): prompt building, reply parsing and the whole loop
// against the mock bridge and a scripted fake Qwen. No page, no bridge, no model, no hardware.
const Root = Path.dirname(FilePath(import.meta.url));
async function Load(Entry) {
  const Bundle = await Build({ entryPoints: [Path.join(Root, Entry)], bundle: true, platform: 'node', format: 'cjs', write: false, logLevel: 'error' });
  const Module = { exports: {} };
  new Function('module', 'exports', 'require', Bundle.outputFiles[0].text)(Module, Module.exports, CreateRequire(import.meta.url));
  return Module.exports;
}
const Q = await Load('src/lib/ClancyQuick.ts');
const QuickLimitsOf = M => M.QuickLimits;
const { CreateMockQuickBridge } = await Load('src/lib/ClancyQuickBridge.ts');
const { NormalizeAiFramework, AiFrameworkLabel } = await Load('src/lib/AiFramework.ts');

const Look = (Label, Point, Extra = {}) => JSON.stringify({ reasoning: `the ${Label} is trash`, previous_gone: null, done: false, target: { label: Label, point: Point, trash: true }, ...Extra });
const Done = (Summary) => JSON.stringify({ reasoning: 'nothing left', previous_gone: true, done: true, summary: Summary });
const Route = (Extra = []) => JSON.stringify({ reasoning: 'above, down, close, lift, basket',
  waypoints: [{ x: -8.42, y: 24.17, z: 8.5, pitch: -90, jaws: 7.5 }, { x: -8.42, y: 24.17, z: -0.75, pitch: -90 }, { action: 'close', grip: 'normal' },
    { x: -8.42, y: 24.17, z: 10.25, pitch: -90 }, { pose: 'basket' }, { action: 'open', jaws: 6 }, ...Extra, { pose: 'ready' }] });

const Continued = JSON.stringify({ reasoning: 'released', continue: true });

Test('Clancy Quick is a framework of its own', () => {
  Assert.equal(NormalizeAiFramework('quick'), 'quick');
  Assert.equal(AiFrameworkLabel('quick'), 'Clancy Quick');
});

Test('look prompt: task, image size, previous item, feedback and the image', () => {
  const M = Q.BuildLookMessages({ Task: 'clean the trash into the basket', Image: 'data:image/jpeg;base64,AAA', Width: 640, Height: 480,
    Previous: { Label: 'wrapper', Trash: true, Outcome: 'route finished', GripLoad: 182, JawsEmpty: false }, Handled: ['wrapper (moved to the basket)'], Feedback: 'Your point failed: no depth.' });
  Assert.equal(M[0].role, 'system');
  Assert.match(M[0].content, /0-1000 grid/);
  const Text = M[1].content[0].text;
  Assert.match(Text, /Task: clean the trash/);
  Assert.match(Text, /640 x 480/);
  Assert.match(Text, /Previous attempt: the wrapper \(route finished; grip load 182; jaws empty no\)/);
  Assert.match(Text, /Confirmed done: wrapper/);
  Assert.match(Text, /no depth/);
  Assert.equal(M[1].content[1].image_url.url, 'data:image/jpeg;base64,AAA');
});

Test('route prompt carries the facts and the measurement in hundredths', () => {
  const M = Q.BuildRouteMessages('can', { ok: true, reason: 'raised', center_cm: { x: 1, y: 22.5, z: 0.333 }, top_z_cm: 9.1, size_cm: { width: 6.6, length: 6.6, height: 12 }, yaw_deg: -33.25 });
  Assert.match(M[1].content, /Shape: raised\./);
  Assert.match(M[1].content, /Footprint yaw: -33.3 deg/);
  Assert.match(M[0].content, /always use {"pose": "basket"}/);
  Assert.doesNotMatch(M[0].content, /19.53/);
  Assert.match(M[0].content, /up to 10 cm/);
  Assert.match(M[0].content, /lift straight up/);
  Assert.match(M[0].content, /range end/);
  Assert.match(M[0].content, /hundredths/);
  Assert.doesNotMatch(M[0].content, /red line|keep-out/i);
  Assert.match(M[1].content, /Centre: X 1.00 Y 22.50 Z 0.33 cm\. Shape: raised\. Top: Z 9.10/);
});

Test('look: "move" (not "trash") says whether to move it: live 2026-12-11 the cash came back trash: false and was kept', () => {
  const M = Q.BuildLookMessages({ Task: 'Grab the cash and put it in the basket', Image: null, Width: 1280, Height: 720, Previous: null, Handled: [], Feedback: null });
  // The look now asks for a step and targets; the older target/move shape is still read.
  Assert.match(M[0].content, /"step": .*"targets": \[/);
  Assert.doesNotMatch(M[0].content, /"trash"/);
  const Cash = Q.ParseLookReply('{"reasoning": "the $20 bill", "done": false, "target": {"label": "cash", "point": [470, 578], "move": true, "trash": false}}');
  Assert.ok(Cash.Ok);
  Assert.equal(Cash.Value.Trash, true, 'move wins over a stray trash: false');
  const Stay = Q.ParseLookReply('{"reasoning": "a mug", "done": false, "target": {"label": "mug", "point": [470, 578], "move": false}}');
  Assert.equal(Stay.Value.Trash, false);
});

Test('look replies: good, fenced with prose, done, malformed', () => {
  const Good = Q.ParseLookReply(Look('wrapper', [412, 655]));
  Assert.ok(Good.Ok);
  Assert.deepEqual([Good.Value.Done, Good.Value.Label, Good.Value.Point, Good.Value.Trash], [false, 'wrapper', [412, 655], true]);
  const Fenced = Q.ParseLookReply('Sure!\n```json\n{"reasoning": "a {curly} note", "done": false, "target": {"label": "cap", "point": [10, 20], "trash": "true"},}\n```\nthanks');
  Assert.ok(Fenced.Ok, Fenced.Error);
  Assert.equal(Fenced.Value.Reasoning, 'a {curly} note');
  const Finished = Q.ParseLookReply(Done('the mug stayed: it is not trash'));
  Assert.ok(Finished.Ok);
  Assert.equal(Finished.Value.Done, true);
  Assert.equal(Finished.Value.Summary, 'the mug stayed: it is not trash');
  Assert.equal(Finished.Value.PreviousGone, true);
  for (const Bad of ['not json at all', '{"reasoning": "x", "done": false', '{"done": false, "target": {"point": [5]}}', '{"done": false, "target": {"point": [1200, 5]}}', '{"done": false}'])
    Assert.equal(Q.ParseLookReply(Bad).Ok, false, Bad);
});

Test('route replies: kept exactly, shapes checked', () => {
  const R = Q.ParseRouteReply(Route());
  Assert.ok(R.Ok);
  Assert.deepEqual(R.Value.Waypoints[1], { x: -8.42, y: 24.17, z: -0.75, pitch: -90 });
  Assert.match(Q.WaypointsLine(R.Value.Waypoints), /\(-8.42, 24.17, 8.5\) p-90 j7.5 → .* → close normal → .* → basket → open 6 → ready/);
  for (const Bad of ['{"waypoints": []}', '{"waypoints": [{"x": 1, "y": 2, "z": 3}]}', '{"waypoints": [{"action": "close"}]}', '{"waypoints": [{"pose": "kitchen"}]}', 'nope'])
    Assert.equal(Q.ParseRouteReply(Bad).Ok, false, Bad);
});

Test('grid to pixel in the image Qwen saw (the bridge un-mirrors)', () => {
  Assert.deepEqual(Q.GridToPixel([500, 250], { Width: 640, Height: 480 }), [320, 120]);
  Assert.deepEqual(Q.GridToPixel([250, 500], { Width: 1280, Height: 720 }), [320, 360]);
});

function Harness(Replies, Script) {
  const Asked = [];
  const Events = [];
  const Captures = [];
  let Seq = 4711;
  const Bridge = CreateMockQuickBridge(Script);
  const Abort = new AbortController();
  let Clock = 0;
  const Deps = {
    Ask: async (Messages) => { Asked.push([...Messages]); Clock += 3000; if (!Replies.length) throw new Error('fake Qwen ran out of replies'); return Replies.shift(); },
    // Every capture is a new depth frame (its seq one higher), unless Script.FixedSeq.
    Capture: async () => { Captures.push(Seq); return { Image: `data:image/jpeg;base64,F${Seq}`, Width: 640, Height: 480, Mirrored: true, Seq: Script?.FixedSeq ? 4711 : Seq++ }; },
    Bridge, Signal: Abort.signal, Emit: E => Events.push(E), Now: () => (Clock += 10), Sleep: async () => {},
  };
  return { Deps, Asked, Events, Bridge, Abort, Captures };
}

Test('loop: two items then done; a refused route is re-planned; a miss goes Home and looks again', async () => {
  const Replies = [
    Look('wrapper', [400, 600]),           // item 1 look
    Route(),                                // item 1 route: refused
    Route(),                                // item 1 re-plan: finished
    Look('bottle cap', [700, 500], { previous_gone: true }), // item 2 look (says the wrapper is gone)
    Route(),                                // item 2 route: stops mid-pick (an empty grasp)
    Look('bottle cap', [690, 520]),         // item 3: a new look after Home
    Route(),                                // item 3 route: finished
    Done('the mug stayed: it is not trash'),
  ];
  const Finished = { ok: true, results: [{ index: 2, reached: true, grip_load: 180, jaws_empty: false }], warnings: [], elapsed_s: 5 };
  const Home = { ok: true, results: [{ index: 0, reached: true }], warnings: [] };
  const H = Harness(Replies, { Routes: [
    { ok: false, refused: { index: 1, reason: 'z -0.75 is below the desk floor' }, results: [] },
    Finished,
    { ok: true, stopped_at: 2, stop_reason: 'empty_grasp', results: [{ index: 2, reached: true, grip_load: 3, jaws_empty: true }] },
    Home,
    Finished,
  ] });
  const Out = await Q.RunClancyQuick('clean the trash off the desk into the basket', H.Deps);
  Assert.equal(Out.Ended, 'done');
  Assert.equal(Out.Summary, 'the mug stayed: it is not trash');
  Assert.deepEqual(Out.Items.map(I => [I.Label, I.Outcome, I.Replans]), [['wrapper', 'attempted', 1], ['bottle cap', 'missed', 0], ['bottle cap', 'attempted', 0]]);
  Assert.equal(Replies.length, 0);
  // The re-plan after the refusal (nothing moved) carries the reason and a fresh image.
  const Replan = H.Asked[2].at(-1);
  Assert.match(Replan.content[0].text, /refused waypoint 1 before moving: z -0.75 is below the desk floor/);
  Assert.ok(Replan.content[1].image_url);
  Assert.match(Replan.content[0].text, /Nothing moved: the arm is still where it started.*Write the WHOLE route again/s);
  // The miss: Home, then a new look and route (not a re-plan in the old conversation).
  const Sent = H.Bridge.Calls.filter(C => C.Kind === 'route').map(C => C.Request.waypoints);
  Assert.deepEqual(Sent[3], [{ pose: 'home' }]);
  Assert.match(H.Asked[5][1].content[0].text, /The last try at the bottle cap missed; it may have moved/);
  Assert.equal(H.Asked[6].length, 2, 'the retry route starts a new conversation');
  Assert.match(H.Asked[6][1].content, /The last try at this item missed; the item may have moved/);
  // The second look is told of the first item; the final look of the third.
  Assert.match(H.Asked[3][1].content[0].text, /Previous attempt: the wrapper \(route finished; grip load 180; jaws empty no\)/);
  Assert.match(H.Asked[7][1].content[0].text, /Previous attempt: the bottle cap \(route finished/);
  // Waypoints reach the bridge as Qwen wrote them, the pick placed beside the item (PlaceFixedFinger) and nothing else.
  const Measured = H.Events.find(E => E.Kind === 'measure').Reply;
  // The fixed-finger nudge is on (2026-12-12 21:20, 0.3 cm clearance): Qwen's waypoints with only the pick placed.
  Assert.equal(Q.FixedFingerNudge, true);
  Assert.ok(Measured.ok);
  Assert.deepEqual(H.Bridge.Calls.filter(C => C.Kind === 'route')[0].Request, { arm: 'right', waypoints: Q.TravelPitchAuto(Q.FirmGrip(Q.PlaceFixedFinger(JSON.parse(Route()).waypoints, Measured).Waypoints)) });
  // The point went as a pixel of the frame.
  Assert.deepEqual(H.Bridge.Calls[0].Request, { u: 256, v: 288, arm: 'right', seq: 4711, mirrored: true, image_width: 640, image_height: 480 });
  // Timings per item.
  for (const I of Out.Items) for (const Key of ['look_ms', 'measure_ms', 'route_ms', 'total_ms']) Assert.ok(I.Timing[Key] > 0, `${I.Label} ${Key}`);
});

Test('loop: a failed measurement asks Qwen to point again, at most twice more', async () => {
  const H = Harness([Look('cap', [100, 100]), Look('cap', [120, 110]), Route(), Done('all clear')], {
    Points: [{ ok: false, reason: 'no depth at that pixel' }, { ok: true, center_cm: { x: 1, y: 20, z: 0 }, top_z_cm: 1, size_cm: { width: 2, length: 2, height: 2 } }] });
  const Out = await Q.RunClancyQuick('tidy', H.Deps);
  Assert.equal(Out.Ended, 'done');
  Assert.match(H.Asked[1][1].content[0].text, /Your point at the cap failed: no depth at that pixel/);
  Assert.equal(Out.Items[0].Outcome, 'attempted');

  const H2 = Harness([Look('cap', [1, 1]), Look('cap', [2, 2]), Look('cap', [3, 3]), Done('gave up on the cap')], { Points: [{ ok: false, reason: 'nothing there' }] });
  const Out2 = await Q.RunClancyQuick('tidy', H2.Deps);
  Assert.equal(H2.Bridge.Calls.filter(C => C.Kind === 'point').length, 3);
  Assert.equal(Out2.Items[0].Outcome, 'unmeasured');
  // Three failed measurements in a row end the task with the reason (QuickLimits.MaxMeasureFails), not a new item.
  Assert.equal(Out2.Ended, 'error');
  Assert.match(Out2.Summary, /Could not measure the cap 3 times in a row \(last: nothing there\)/);
  Assert.equal(Out2.Items.length, 1);
});

Test('loop: the 2026-12-14 04:09 run: every measure "not one object" ends after 3 looks, not 12 items (MaxMeasureFails)', async () => {
  const Step = (Ball, Cube) => JSON.stringify({ reasoning: 'stack', previous_gone: null, done: false, step: 'pick up the paper ball and put it on the cube',
    targets: [{ label: 'paper ball', point: Ball }, { label: 'cube', point: Cube }] });
  const Region = { ok: false, reason: 'region 38 cm long: not one object', center_cm: { x: 4.07, y: 26.87, z: -0.02 }, size_cm: { width: 10.65, length: 37.84, height: 7.09 } };
  const Replies = Array.from({ length: 40 }, (_, I) => Step([552 + I % 3, 533], [425, 590]));
  const H = Harness(Replies, { Points: [Region] });
  const Out = await Q.RunClancyQuick('stack the paper ball onto the cube', H.Deps);
  Assert.equal(Out.Ended, 'error');
  Assert.match(Out.Summary, /Could not measure the paper ball and the cube 3 times in a row \(last: region 38 cm long: not one object\)/);
  Assert.equal(Out.Items.length, 1, 'one item, not 12');
  Assert.equal(H.Events.filter(E => E.Kind === 'look').length, 3);
  Assert.equal(H.Bridge.Calls.filter(C => C.Kind === 'route').length, 0, 'nothing moved');
  Assert.equal(QuickLimitsOf(Q).MaxMeasureFails, 3);
});

Test('loop: a measurement that works resets the failure count (two failures, a success, two failures: no early end)', async () => {
  const Good = { ok: true, center_cm: { x: 1, y: 20, z: 0 }, top_z_cm: 1, size_cm: { width: 2, length: 2, height: 2 } };
  const Bad = { ok: false, reason: 'no depth at that pixel' };
  const H = Harness([Look('cap', [1, 1]), Look('cap', [2, 2]), Look('cap', [3, 3]), Route(),
    Look('lid', [4, 4], { previous_gone: true }), Look('lid', [5, 5]), Look('lid', [6, 6]), Route(), Done('all clear')],
  { Points: [Bad, Bad, Good, Bad, Bad, Good] });
  const Out = await Q.RunClancyQuick('tidy', H.Deps);
  Assert.equal(Out.Ended, 'done', Out.Summary);
  Assert.deepEqual(Out.Items.map(I => [I.Label, I.Outcome]), [['cap', 'attempted'], ['lid', 'attempted']]);
});

Test('loop: at most 3 re-plans per item, then the next item', async () => {
  const H = Harness([Look('cap', [1, 1]), Route(), Route(), Route(), Route(), Done('the cap would not come')],
    { Routes: [{ ok: false, stopped_at: 0, stop_reason: 'fault: elbow overload', results: [] }] });
  const Out = await Q.RunClancyQuick('tidy', H.Deps);
  Assert.equal(H.Bridge.Calls.filter(C => C.Kind === 'route').length, 4);
  Assert.equal(Out.Items[0].Outcome, 'failed');
  Assert.equal(Out.Ended, 'done');
  Assert.match(H.Asked.at(-1)[1].content[0].text, /fault: elbow overload/);
});

Test('loop: a failed item that left the arm out parks it at ready; a task ending with the arm out parks it at Home', async () => {
  // Live 2026-12-11 21:21: the task gave up and left the arm hovering over the cash. (A route that stops mid-pick is a
  // miss and goes Home; a look_after stop is a planned one, re-planned until the re-plans run out.)
  const Out1 = { ok: true, stopped_at: 1, stop_reason: 'look_after', results: [{ index: 0, reached: true }, { index: 1, reached: true }] };
  const Parked = { ok: true, results: [{ index: 0, reached: true }], warnings: [] };
  const H = Harness([Look('cash', [1, 1]), Route(), Route(), Route(), Route(), Done('the cash would not come')],
    { Routes: [Out1, Out1, Out1, Out1, Parked] });
  const Out = await Q.RunClancyQuick('grab the cash', H.Deps);
  Assert.equal(Out.Ended, 'done');
  const Sent = H.Bridge.Calls.filter(C => C.Kind === 'route').map(C => C.Request.waypoints);
  Assert.equal(Sent.length, 5);
  Assert.deepEqual(Sent[4], [{ pose: 'ready' }]);
  // Out at the end (ready refused, and Qwen says done right after a look): Home.
  const Replies = [Look('cash', [1, 1]), Route(), Route(), Route(), Route(), Done('enough')];
  const H3 = Harness(Replies, { Routes: [Out1, Out1, Out1, Out1, Out1, Parked] });
  await Q.RunClancyQuick('grab the cash', H3.Deps);
  const Sent3 = H3.Bridge.Calls.filter(C => C.Kind === 'route').map(C => C.Request.waypoints);
  Assert.deepEqual(Sent3.slice(4), [[{ pose: 'ready' }], [{ pose: 'home' }]], 'ready did not finish (still out), so Home at the end');
  // A Stop leaves it where it is (Stop and hold).
  const H4 = Harness([Look('cash', [1, 1]), Route()], { DelayMs: 200, Routes: [Out1] });
  const Run = Q.RunClancyQuick('grab the cash', H4.Deps);
  setTimeout(() => H4.Abort.abort(), 250);
  Assert.equal((await Run).Ended, 'stopped');
  Assert.equal(H4.Bridge.Calls.filter(C => C.Kind === 'route').length, 1);
});

Test('an item beyond reach is not planned: the look is told to leave it (2026-12-11 four re-plans at 75 cm)', async () => {
  const Far = { ok: true, center_cm: { x: 12.4, y: 70.5, z: 3.4 }, top_z_cm: 4.7, size_cm: { width: 7, length: 17, height: 2.6 },
    reach: { distance_cm: 75.04, grasp: { z: 3.4, steepest_pitch: null }, lift: { z: 14.7, steepest_pitch: null } } };
  const Near = { ok: true, center_cm: { x: -9.4, y: 29.8, z: -1 }, top_z_cm: 1.9, size_cm: { width: 8, length: 8, height: 5.6 },
    reach: { distance_cm: 30.1, grasp: { z: 0.4, steepest_pitch: -79 }, lift: { z: 11.9, steepest_pitch: -60 } } };
  Assert.match(Q.OutOfReach(Far), /75 cm .*beyond its 45 cm reach/);
  Assert.equal(Q.OutOfReach(Near), null);
  // Just past 45 cm with the bridge's pitches (2026-12-16 20:41 ball): reachable; past the margin or with no pitch: not.
  const Edge = { ok: true, center_cm: { x: 2.53, y: 42.27, z: 0.73 }, reach: { distance_cm: 45.14, grasp: { z: 2.02, steepest_pitch: -22 }, lift: { z: 13.31, steepest_pitch: -11.7 } } };
  Assert.equal(Q.OutOfReach(Edge), null);
  Assert.match(Q.OutOfReach({ ...Edge, reach: { ...Edge.reach, distance_cm: 48.5 } }), /beyond its 45 cm reach/);
  Assert.match(Q.OutOfReach({ ...Edge, reach: { ...Edge.reach, lift: { z: 13.31, steepest_pitch: null } } }), /beyond its 45 cm reach/);
  const H = Harness([Look('paper', [1, 1]), Look('paper', [2, 2]), Route(), Done('all done')], { Points: [Far, Near] });
  const Out = await Q.RunClancyQuick('bin the paper', H.Deps);
  Assert.equal(Out.Ended, 'done');
  Assert.match(H.Asked[1][1].content[0].text, /Your point at the paper failed: the paper is 75 cm from the arm's pan axis/);
  Assert.equal(H.Bridge.Calls.filter(C => C.Kind === 'route').length, 1, 'only the reachable one was run');
  Assert.match(H.Asked.at(-1)[1].content[0].text, /out of the arm's reach: leave it/);
  Assert.match(Q.RouteSystemPrompt(), /"jaws": 6\}/);
});

Test('no show stop: after the close the arm goes straight to the drop; a show Qwen still writes becomes the basket (Aaran 2026-12-12)', async () => {
  const ShowRoute = JSON.stringify({ reasoning: 'pick and show', waypoints: [{ x: -8.42, y: 24.17, z: 8.5, pitch: -60, jaws: 7.5 },
    { x: -8.42, y: 24.17, z: -0.75, pitch: -60 }, { action: 'close', grip: 'normal' }, { x: -8.42, y: 24.17, z: 10.25, pitch: -55 },
    { pose: 'show' }, { pose: 'basket' }, { action: 'open', jaws: 6 }, { pose: 'ready' }] });
  // show is offered only for a hand-over; a route to the basket never stops at it.
  Assert.match(Q.RouteSystemPrompt(), /hand over: carry it to \{"pose": "show"\}/);
  Assert.match(Q.RouteSystemPrompt(), /pick: open wider than the item.*lift straight up; then carry it where the step says \(assume it is held\).*basket: \{"pose": "basket"\}/s);
  Assert.doesNotMatch(Q.RouteSystemPrompt(), /always carry it to the basket/);
  Assert.deepEqual(Q.DropNotShow([{ pose: 'show' }, { pose: 'basket' }]), [{ pose: 'basket' }]);
  Assert.deepEqual(Q.DropNotShow([{ action: 'close', grip: 'normal' }, { pose: 'show' }, { action: 'open', jaws: 6 }]), [{ action: 'close', grip: 'normal' }, { pose: 'basket' }, { action: 'open', jaws: 6 }]);
  const H = Harness([Look('cash', [1, 1]), ShowRoute, Done('all done')]);
  const Out = await Q.RunClancyQuick('grab the cash', H.Deps);
  Assert.equal(Out.Ended, 'done');
  const Sent = H.Bridge.Calls.filter(C => C.Kind === 'route').map(C => C.Request.waypoints);
  Assert.equal(Sent.length, 1, 'one run: no stop between the close and the drop');
  Assert.ok(!Sent[0].some(W => W.pose === 'show'));
  Assert.deepEqual(Sent[0].slice(-3), [{ pose: 'basket' }, { action: 'open', jaws: 6 }, { pose: 'ready' }]);
  Assert.ok(!H.Events.some(E => E.Kind === 'held'), 'no held check');
  Assert.equal(H.Asked.length, 3, 'look, route, the next look: no held question');
});

Test('loop: a malformed reply is asked once more, then the task ends with an error', async () => {
  const H = Harness(['garbage', Look('cap', [1, 1]), Route(), Done('ok')]);
  Assert.equal((await Q.RunClancyQuick('tidy', H.Deps)).Ended, 'done');
  Assert.match(H.Asked[1][1].content[0].text, /could not be read/);
  const H2 = Harness(['garbage', 'more garbage']);
  const Out = await Q.RunClancyQuick('tidy', H2.Deps);
  Assert.equal(Out.Ended, 'error');
  Assert.match(Out.Summary, /could not be read/);
});

Test('loop: stop ends it at once, mid-route', async () => {
  const H = Harness([Look('cap', [1, 1]), Route()], { DelayMs: 200 });
  const Run = Q.RunClancyQuick('tidy', H.Deps);
  setTimeout(() => H.Abort.abort(), 250);
  const Out = await Run;
  Assert.equal(Out.Ended, 'stopped');
});

Test('A\'s refusals (null fields) and an ok without a centre: Qwen is told why and points again', async () => {
  const H = Harness([Look('cap', [1, 1]), Done('x')], { Points: [{ ok: false, reason: 'no depth under the point', center_cm: null, top_z_cm: null, size_cm: null }] });
  Assert.equal((await Q.RunClancyQuick('tidy', H.Deps)).Ended, 'done');
  Assert.match(H.Asked[1][1].content[0].text, /no depth under the point/);
  const H2 = Harness([Look('cap', [1, 1]), Done('x')], { Points: [{ ok: true, reason: 'flat', center_cm: null }] });
  await Q.RunClancyQuick('tidy', H2.Deps);
  Assert.match(H2.Asked[1][1].content[0].text, /could not measure it/);
});

Test('done at the first look', async () => {
  const H = Harness([Done('nothing on the desk is trash')]);
  const Out = await Q.RunClancyQuick('tidy', H.Deps);
  Assert.deepEqual([Out.Ended, Out.Items.length, H.Bridge.Calls.length], ['done', 0, 0]);
});

Test('route prompt: grasp height between bottom and top, desk scoop, reach facts from the pan axis, look_after rarely', () => {
  const M = Q.BuildRouteMessages('cash', { ok: true, reason: 'raised', center_cm: { x: 0.45, y: 35.22, z: -0.5 }, top_z_cm: 1.61, size_cm: { width: 3.3, length: 6.2, height: 4.2 },
    reach: { pan_axis_cm: { x: -13.3, y: 0, z: -1.27 }, distance_cm: 37.49, grasp: { z: 0.56, steepest_pitch: -48.2 }, lift: { z: 11.61, steepest_pitch: -42 } } });
  Assert.match(M[0].content, /BETWEEN the item's bottom and its top, never above its top/);
  Assert.match(M[0].content, /0.5 to 1 cm below it/);
  Assert.match(M[0].content, /rarely needed/);
  Assert.match(M[0].content, /never on the approach|never put it on the approach/);
  Assert.match(M[0].content, /after the close, never put jaws on a waypoint/);
  Assert.match(M[0].content, /pan axis is NOT at X 0/);
  Assert.match(M[1].content, /Top: Z 1.61 cm\. Bottom: Z -2.59 cm/);
  Assert.match(M[1].content, /Distance from the arm's pan axis: 37.49 cm \(pan axis at X -13.30 Y 0.00\)/);
  Assert.match(M[1].content, /reaches the grasp \(z 0.56\): -48.2 deg/);
  Assert.match(M[1].content, /reaches the lift \(z 11.61\): -42.0 deg/);
  // An older bridge without reach facts: no reach lines.
  Assert.doesNotMatch(Q.BuildRouteMessages('cap', { ok: true, center_cm: { x: 1, y: 2, z: 3 } })[1].content, /pan axis:/);
});

Test('reasoning lines for the AI card: look, route, re-plan, done', () => {
  const LookReply = Q.ParseLookReply(Look('cash', [500, 500])).Value;
  Assert.equal(Q.QuickReasoning({ Kind: 'look', Item: 1, Try: 1, Reply: LookReply, Ms: 1 }), 'Item 1, cash: the cash is trash');
  Assert.equal(Q.QuickReasoning({ Kind: 'route', Item: 1, Plan: 2, Reply: { Reasoning: 'shallower pitch', Waypoints: [] }, Ms: 1 }), 'Item 1 route 2 (re-plan): shallower pitch');
  Assert.equal(Q.QuickReasoning({ Kind: 'look', Item: 2, Try: 1, Reply: Q.ParseLookReply(Done('all clear')).Value, Ms: 1 }), 'nothing left Done: all clear');
  Assert.equal(Q.QuickReasoning({ Kind: 'run', Item: 1, Plan: 1, Reply: { ok: true }, Ms: 1 }), null);
});

Test('a finished route is only an attempt: still seen means not picked (Home, then a new look), and two failures skip the item', async () => {
  const Cash = { ok: true, center_cm: { x: 0.45, y: 35.22, z: -0.5 }, top_z_cm: 1.61, size_cm: { width: 3.3, length: 6.2, height: 4.2 } };
  const Replies = [
    Look('cash', [500, 500]),                              // item 1
    Route(),                                                // finished (but on air)
    Look('cash', [500, 500], { previous_gone: false }),     // still there: failure 1 -> Home, this look is thrown away
    Look('cash', [500, 500]),                               // the new look at Home
    Route(),                                                // finished again
    Look('cash', [505, 500], { previous_gone: false }),     // still there: failure 2 -> Home
    Look('cash', [505, 500]),                               // the new look: skipped by the loop
    Done('the cash would not come up'),
  ];
  const H = Harness(Replies, { Points: [Cash] });
  const Out = await Q.RunClancyQuick('Grab the cash and put it in the basket', H.Deps);
  Assert.equal(Out.Ended, 'done');
  // No look ever hears the cash was moved.
  for (const Asked of H.Asked.filter(M => /0-1000 grid/.test(M[0].content)))
    Assert.doesNotMatch(Asked[1].content[0].text, /moved to the basket|Confirmed done/);
  Assert.match(H.Asked[3][1].content[0].text, /Failed attempts: the cash failed 1 time \(try it again/);
  Assert.doesNotMatch(H.Asked[3][1].content[0].text, /X 0.5|Y 35.2/, 'no old position for a missed item');
  Assert.match(H.Asked[3][1].content[0].text, /The last try at the cash missed/);
  Assert.match(H.Asked[2][1].content[0].text, /false ONLY if it is obviously still there/);
  Assert.match(H.Asked[0][0].content, /assume it worked: previous_gone .* is false ONLY when it obviously did not/);
  const Sent = H.Bridge.Calls.filter(C => C.Kind === 'route').map(C => C.Request.waypoints);
  Assert.deepEqual(Sent.map(W => W.length === 1 ? W[0].pose : 'pick'), ['pick', 'home', 'pick', 'home']);
  // The point after the second miss is refused by the loop: skip it.
  Assert.match(H.Asked[7][1].content[0].text, /already failed 2 times: skip it/);
  Assert.match(H.Asked[7][1].content[0].text, /failed 2 times \(skip it/);
  // The first look's previous_gone shows as nothing (no previous item).
  Assert.equal(H.Events.find(E => E.Kind === 'look').Reply.PreviousGone, null);
});

Test('the fixed finger comes down beside the item, not on its top (Aaran 2026-12-12: five misses on a Rubik\'s cube)', () => {
  // The live 16:48 measurement and route: the cube 4.86 x 6.09 x 7.18 at (3.62, 31.87), yaw 89.9; Qwen sent its centre.
  const Cube = { ok: true, center_cm: { x: 3.62, y: 31.87, z: 0.71 }, top_z_cm: 4.3, support_z_cm: -2.88, size_cm: { width: 4.86, length: 6.09, height: 7.18 }, yaw_deg: 89.9,
    reach: { pan_axis_cm: { x: -13.3, y: 0, z: 4.73 }, distance_cm: 36.08 } };
  const Live = [{ action: 'open', jaws: 8 }, { x: 3.62, y: 31.87, z: 14.3, pitch: -40 }, { x: 3.62, y: 31.87, z: 0.71, pitch: -40 }, { action: 'close', grip: 'normal' },
    { x: 3.62, y: 31.87, z: 14.3, pitch: -40 }, { pose: 'show' }, { pose: 'basket' }, { action: 'open', jaws: 6 }, { pose: 'ready' }];
  const Placed = Q.PlaceFixedFinger(Live, Cube, false, Q.FixedFingerRules.SimHomeRollRaw);
  const W = Placed.Waypoints;
  const U = Q.ClosingAxis(Cube.center_cm, Cube.reach.pan_axis_cm);
  Assert.ok(Math.abs(Math.hypot(U.x, U.y) - 1) < 1e-9);
  // Sim (CAD FK): the closing axis is the pan->item direction turned clockwise: here mostly +x.
  Assert.ok(U.x > 0.85 && U.y < 0, JSON.stringify(U));
  const Half = Q.HalfSpanAlong(Cube, U);
  for (const I of [1, 2, 4]) {
    // The pad: the half span + clearance from the centre, on the side away from the moving jaw; hover, grasp and lift alike.
    const Dx = W[I].x - 3.62, Dy = W[I].y - 31.87;
    Assert.ok(Math.abs(Math.hypot(Dx, Dy) - (Half + Q.FixedFingerRules.ClearanceCm)) < 0.02, `${I}: ${Dx}, ${Dy}`);
    Assert.ok(Dx * U.x + Dy * U.y < 0, 'toward the fixed-finger side');
    Assert.ok(Math.hypot(Dx, Dy) > Half, 'the fixed pad clears the cube\'s side');
  }
  Assert.equal(W[1].x, W[2].x); Assert.equal(W[2].x, W[4].x, 'straight down and straight up');
  // Jaws open past the far side before the descent.
  Assert.ok(W[0].jaws >= Q.FixedFingerRules.ClearanceCm + 2 * Half + Q.FixedFingerRules.FarClearanceCm - 0.01, String(W[0].jaws));
  Assert.ok(W[0].jaws <= 10);
  // Grasp height: the cube's mid height (0.71), above what it stands on.
  Assert.equal(W[2].z, 0.71);
  // After the pick: untouched (the drop's 6 cm open stays).
  Assert.deepEqual(W.slice(5), Live.slice(5));
  Assert.match(Placed.Note, /fixed tip would land on the item/);
  // A grasp still inside the footprint moves just outside it along the closing axis (no fixed offset from the centre).
  const Shifted = Live.map(P => 'x' in P ? { ...P, x: P.x - 1.5 } : P);
  const SW = Q.PlaceFixedFinger(Shifted, Cube, false, Q.FixedFingerRules.SimHomeRollRaw).Waypoints, SU = Q.ClosingAxis(Cube.center_cm, Cube.reach.pan_axis_cm);
  Assert.ok(Math.abs((SW[2].x - Cube.center_cm.x) * SU.x + (SW[2].y - Cube.center_cm.y) * SU.y + Q.HalfSpanAlong(Cube, SU) + Q.FixedFingerRules.ClearanceCm) < 0.02);
  // A grasp already beside the item (fixed tip outside its footprint): Qwen's point is used exactly.
  const Beside = Live.map(P => 'x' in P ? { ...P, x: Cube.center_cm.x + 6 } : P);
  Assert.deepEqual(Q.PlaceFixedFinger(Beside, Cube).Waypoints, Beside);
  // Placing a placed route again changes nothing.
  Assert.deepEqual(Q.PlaceFixedFinger(W, Cube).Waypoints, W);
  // A grasp above the top does not land on the item: untouched. One below the support is raised.
  const High = Live.map((P, I) => I === 2 ? { ...P, z: 5 } : P), Low = Live.map((P, I) => I === 2 ? { ...P, z: -4 } : P);
  Assert.deepEqual(Q.PlaceFixedFinger(High, Cube).Waypoints, High);
  Assert.equal(Q.PlaceFixedFinger(Low, Cube).Waypoints[2].z, -1.88);
});

Test('fixed finger: a 5.7 cm cube at several pan angles and yaws, either side of the arm', () => {
  const Pan = { x: -13.3, y: 0, z: 4.73 };
  for (const [X, Y] of [[3.62, 31.87], [-10.64, 30.33], [-25, 25], [5, 25], [-13.3, 34]]) {
    for (const Yaw of [0, 30, 45, 89.9, 135]) {
      const Cube = { ok: true, center_cm: { x: X, y: Y, z: 0.5 }, top_z_cm: 3.4, support_z_cm: -2.3, size_cm: { width: 5.7, length: 5.7, height: 5.7 }, yaw_deg: Yaw, reach: { pan_axis_cm: Pan } };
      const Route_ = [{ action: 'open', jaws: 7 }, { x: X, y: Y, z: 12, pitch: -55 }, { x: X, y: Y, z: 0.5, pitch: -55 }, { action: 'close', grip: 'normal' }, { x: X, y: Y, z: 12, pitch: -55 }, { pose: 'show' }];
      const W = Q.PlaceFixedFinger(Route_, Cube, false, Q.FixedFingerRules.SimHomeRollRaw).Waypoints;
      const U = Q.ClosingAxis(Cube.center_cm, Pan);
      // Perpendicular to the pan->item direction: the reach does not change much.
      Assert.ok(Math.abs(U.x * (X - Pan.x) + U.y * (Y - Pan.y)) < 1e-6);
      const Half = Q.HalfSpanAlong(Cube, U);
      // A square: 2.85 head on, up to 2.85 * sqrt(2) on the diagonal.
      Assert.ok(Half >= 2.85 - 1e-6 && Half <= 2.85 * Math.SQRT2 + 1e-6, `${Yaw}: ${Half}`);
      const Along = (W[2].x - X) * U.x + (W[2].y - Y) * U.y;
      Assert.ok(Math.abs(Along + Half + Q.FixedFingerRules.ClearanceCm) < 0.02, `${X},${Y} yaw ${Yaw}: ${Along}`);
      const R = Q.FixedFingerRules;
      Assert.ok(W[0].jaws >= Math.min(R.ClearanceCm + 2 * Half + R.FarClearanceCm, Q.QuickFacts.MaxJawOpeningCm) - 0.01, `${W[0].jaws}`);
    }
  }
  // No close, or no centre: untouched.
  const NoClose = [{ x: 1, y: 30, z: 5, pitch: -50 }, { pose: 'ready' }];
  Assert.deepEqual(Q.PlaceFixedFinger(NoClose, { ok: true, center_cm: { x: 1, y: 30, z: 0 } }).Waypoints, NoClose);
  Assert.equal(Q.PlaceFixedFinger([{ x: 1, y: 30, z: 0, pitch: -50 }, { action: 'close', grip: 'normal' }], { ok: false }).Note, null);
  // The prompt: Qwen's x, y are used exactly unless the fixed finger would land on the item.
  // The nudge is on: the prompt says so.
  Assert.match(Q.RouteSystemPrompt(), /nudges the pick/);
});

Test('stack the cubes: a place route on top of the other cube, the task in the route request, no basket (Aaran 2026-12-12)', async () => {
  const Top = { ok: true, center_cm: { x: 3.62, y: 31.87, z: 0.71 }, top_z_cm: 3.4, support_z_cm: -2.3, size_cm: { width: 5.7, length: 5.7, height: 5.7 }, yaw_deg: 0,
    reach: { pan_axis_cm: { x: -13.3, y: 0, z: 4.73 }, distance_cm: 36.1 } };
  const Bottom = { ok: true, center_cm: { x: -8.5, y: 32.1, z: 0.6 }, top_z_cm: 3.4, support_z_cm: -2.3, size_cm: { width: 5.7, length: 5.7, height: 5.7 }, yaw_deg: 0,
    reach: { pan_axis_cm: { x: -13.3, y: 0, z: 4.73 }, distance_cm: 32.5 } };
  const StackLook = JSON.stringify({ reasoning: 'stack the right cube on the left one', previous_gone: null, done: false,
    target: { label: 'right cube', point: [420, 510], move: true }, dest: { label: 'left cube', on_point: [560, 500] } });
  const Parsed = Q.ParseLookReply(StackLook);
  Assert.ok(Parsed.Ok && Parsed.Value.Dest.Kind === 'on' && Parsed.Value.Dest.Label === 'left cube');
  Assert.equal(Q.ParseLookReply(Look('wrapper', [1, 1])).Value.Dest.Kind, 'basket', 'no dest: the basket');
  // Qwen's place route: grasp 1 cm off the cube's centre in x; the destination moves at the bottom cube's centre.
  const Place = JSON.stringify({ reasoning: 'place on the left cube', waypoints: [{ action: 'open', jaws: 8 }, { x: 2.62, y: 31.87, z: 13, pitch: -45 },
    { x: 2.62, y: 31.87, z: 0.55, pitch: -45 }, { action: 'close', grip: 'normal' }, { x: 2.62, y: 31.87, z: 16, pitch: -45 }, { pose: 'show' },
    { x: -8.5, y: 32.1, z: 13.95, pitch: -45 }, { x: -8.5, y: 32.1, z: 6.75, pitch: -45 }, { action: 'open', jaws: 7 }, { x: -8.5, y: 32.1, z: 14.75, pitch: -45 }, { pose: 'ready' }] });
  // The app's checkpoint after the release (CheckpointAfterRelease) splits the place: Qwen continues after it.
  const H = Harness([StackLook, Place, Continued, Done('the cubes are stacked')], { Points: [Top, Bottom] });
  const Out = await Q.RunClancyQuick('stack the rubix cubes', H.Deps);
  Assert.equal(Out.Ended, 'done');
  // Both measured on the same frame.
  const Points = H.Bridge.Calls.filter(C => C.Kind === 'point').map(C => C.Request);
  Assert.equal(Points.length, 2);
  Assert.equal(Points[0].seq, Points[1].seq);
  Assert.deepEqual([Points[1].u, Points[1].v], [358.4, 240]);
  // The route request: the task and the destination's facts; no basket.
  const Ask = H.Asked[1][1].content;
  Assert.match(Ask, /^Task: stack the rubix cubes/);
  Assert.match(Ask, /Destination: on top of the left cube: centre X -8\.50 Y 32\.10, top Z 3\.40/);
  Assert.match(Ask, /above the destination z 13\.95, release z 6\.75/);
  Assert.match(Ask, /place it on the left cube \(no basket\)/);
  Assert.doesNotMatch(Ask, /drop it in the basket/);
  // The route run: no basket, no show; the destination moves carry the grasp's offset (item centre lands on the bottom cube).
  const Sent = H.Bridge.Calls.filter(C => C.Kind === 'route').flatMap(C => C.Request.waypoints);
  Assert.ok(!Sent.some(W => W.pose === 'basket' || W.pose === 'show'), JSON.stringify(Sent));
  // (The lift-away's back-off toward the base, its second waypoint, is checked in the stack run 2026-12-17 test.)
  const BackOff = H.Bridge.Calls.filter(C => C.Kind === 'route').at(-1).Request.waypoints[1];
  const AtDest = Sent.slice(5).filter(W => 'x' in W && W !== BackOff);
  Assert.equal(AtDest.length, 3);
  // The grasp as run (the fixed finger nudged beside the cube when Qwen's would land on it), and the same offset at the destination.
  const G = Sent[2];
  // The held cube's centre (planned before the close: half its span along the closing axis from the pad), on the closing
  // axis turned to the destination's pan.
  const Want = At(Bottom, Sent, Top);
  for (const W of AtDest) { Assert.ok(Math.abs(W.x - Want.x) < 0.011, `${W.x}`); Assert.ok(Math.abs(W.y - Want.y) < 0.011, `${W.y}`); }
  Assert.ok(Math.abs(Math.hypot(Want.x + 8.5, Want.y - 32.1) - Q.HeldAlong(Sent, Top).Along) <= 0.02, `${JSON.stringify(Want)}`);
  // Without a nudge (a grasp beside the cube already): the same rule.
  const Beside = JSON.parse(Place).waypoints.map((W, I) => I >= 1 && I <= 4 && 'x' in W ? { ...W, x: -1.5 } : W);
  const Moved = Q.PlaceAtDest(Beside, Top, Bottom);
  const Want2 = At(Bottom, Beside, Top);
  for (const W of Moved.slice(5).filter(W => 'x' in W)) { Assert.equal(W.x, Want2.x); Assert.equal(W.y, Want2.y); }
  // The release floor: the cube's bottom 0.8 cm over the other's top (grasp 0.55 - bottom -2.3 = 2.85 above it).
  Assert.equal(AtDest[1].z, 7.05, 'raised to the release floor');
  Assert.equal(AtDest[0].z, 13.95, 'higher moves as Qwen wrote them');
  // Qwen's grasp (1 cm off the centre) would land the fixed tip on the cube: nudged beside it, the same as PlaceFixedFinger.
  const Expected = Q.PlaceFixedFinger(Q.DropNotShow(JSON.parse(Place).waypoints, false), Top).Waypoints[2];
  Assert.deepEqual([Sent[2].x, Sent[2].y, Sent[2].z], [Expected.x, Expected.y, Expected.z], 'the grasp nudged beside the cube');
  Assert.notEqual(Sent[2].x, 2.62);
  // The next look: the top cube placed (leave it); the bottom cube never listed as done.
  const Next = H.Asked[3][1].content[0].text;
  Assert.match(Next, /Previous attempt: the right cube/);
  Assert.match(H.Asked[0][0].content, /An item something was placed on .* stays where it is/);
  Assert.match(H.Asked[0][0].content, /"basket\\" ONLY when the task is about cleaning up|basket" ONLY when the task is about cleaning up/);
});

Test('general: a push step measures its target, gets the task, step and push recipe, and runs without a close (Aaran 2026-12-12)', async () => {
  const Box = { ok: true, center_cm: { x: -5, y: 30, z: 0 }, top_z_cm: 2.7, support_z_cm: -2.3, size_cm: { width: 5, length: 8, height: 5 }, yaw_deg: 0,
    reach: { pan_axis_cm: { x: -13.3, y: 0, z: 4.73 }, distance_cm: 31 } };
  const PushLook = JSON.stringify({ reasoning: 'push the box left', previous_gone: null, done: false, step: 'push the box 10 cm to the left', targets: [{ label: 'box', point: [600, 500] }] });
  const P = Q.ParseLookReply(PushLook);
  Assert.ok(P.Ok && P.Value.Step === 'push the box 10 cm to the left' && P.Value.Targets.length === 1);
  const PushRoute = JSON.stringify({ reasoning: 'beside it, through it', waypoints: [{ action: 'close', grip: 'gentle' }, { x: -10, y: 30, z: 12, pitch: -50 },
    { x: -10, y: 30, z: 0.2, pitch: -50 }, { x: 2.5, y: 30, z: 0.2, pitch: -50 }, { x: 2.5, y: 30, z: 12, pitch: -50 }, { pose: 'ready' }] });
  const H = Harness([PushLook, PushRoute, Done('pushed')], { Points: [Box] });
  const Out = await Q.RunClancyQuick('push the box to the left', H.Deps);
  Assert.equal(Out.Ended, 'done');
  const Ask = H.Asked[1][1].content;
  Assert.match(Ask, /^Task: push the box to the left\nStep: push the box 10 cm to the left\nTarget 1: Item: box\. Centre: X -5\.00 Y 30\.00/);
  Assert.match(H.Asked[1][0].content, /push or slide: jaws closed, the tool down beside the item/);
  Assert.doesNotMatch(H.Asked[1][0].content, /always carry it to the basket/);
  // The route as Qwen wrote it: the close is first (no move before it), so no fixed-finger nudge, no basket.
  Assert.deepEqual(H.Bridge.Calls.filter(C => C.Kind === 'route')[0].Request.waypoints, Q.TravelPitchAuto(JSON.parse(PushRoute).waypoints));
  Assert.match(H.Asked[2][1].content[0].text, /Previous attempt: the box/);
});

Test('general: a touch step and a gesture with no targets; a step whose target cannot be measured is pointed again', async () => {
  const Cup = { ok: true, center_cm: { x: 0, y: 33, z: 2 }, top_z_cm: 7.5, size_cm: { width: 8, length: 8, height: 9.8 }, reach: { pan_axis_cm: { x: -13.3, y: 0, z: 4.73 }, distance_cm: 35.6 } };
  const Touch = JSON.stringify({ reasoning: 'touch it', previous_gone: null, done: false, step: 'touch the top of the cup', targets: [{ label: 'cup', point: [500, 450] }] });
  const TouchRoute = JSON.stringify({ reasoning: 'over the top', waypoints: [{ x: 0, y: 33, z: 10.5, pitch: -60 }, { x: 0, y: 33, z: 7.6, pitch: -60 }, { x: 0, y: 33, z: 12, pitch: -60 }, { pose: 'ready' }] });
  const Wave = JSON.stringify({ reasoning: 'now wave', previous_gone: true, done: false, step: 'wave', targets: [] });
  const WaveRoute = JSON.stringify({ reasoning: 'wave', waypoints: [{ x: -5, y: 25, z: 20, pitch: 0 }, { x: 3, y: 25, z: 20, pitch: 0 }, { x: -5, y: 25, z: 20, pitch: 0 }, { pose: 'ready' }] });
  const H = Harness([Touch, Touch, TouchRoute, Wave, WaveRoute, Done('touched and waved')], { Points: [{ ok: false, reason: 'no depth at that pixel' }, Cup] });
  const Out = await Q.RunClancyQuick('touch the cup, then wave', H.Deps);
  Assert.equal(Out.Ended, 'done');
  Assert.match(H.Asked[1][1].content[0].text, /Some targets could not be used: the cup: no depth at that pixel/);
  Assert.match(H.Asked[2][1].content, /Step: touch the top of the cup\nTarget 1: Item: cup/);
  Assert.match(H.Asked[2][0].content, /point at or touch: the tool 3 cm above the item's top \(point\) or at its top \(touch\)/);
  Assert.match(H.Asked[4][1].content, /Step: wave\nNo targets/);
  const Sent = H.Bridge.Calls.filter(C => C.Kind === 'route').map(C => C.Request.waypoints);
  Assert.deepEqual(Sent, [Q.TravelPitchAuto(JSON.parse(TouchRoute).waypoints), Q.TravelPitchAuto(JSON.parse(WaveRoute).waypoints)], 'as written (pitch_auto on the moves): no close, no basket, nothing placed');
  Assert.equal(H.Bridge.Calls.filter(C => C.Kind === 'point').length, 2, 'the wave measured nothing');
  Assert.match(H.Asked[5][1].content[0].text, /Confirmed done: cup \(step "touch the top of the cup" done/);
});

Test('general: a stack step with two targets is placed on the second (PlaceAtDest), no basket, no show stop removed', async () => {
  const Top = { ok: true, center_cm: { x: 3.62, y: 31.87, z: 0.71 }, top_z_cm: 3.4, support_z_cm: -2.3, size_cm: { width: 5.7, length: 5.7, height: 5.7 }, yaw_deg: 0, reach: { pan_axis_cm: { x: -13.3, y: 0, z: 4.73 }, distance_cm: 36 } };
  const Bottom = { ok: true, center_cm: { x: -8.5, y: 32.1, z: 0.6 }, top_z_cm: 3.4, support_z_cm: -2.3, size_cm: { width: 5.7, length: 5.7, height: 5.7 }, yaw_deg: 0, reach: { pan_axis_cm: { x: -13.3, y: 0, z: 4.73 }, distance_cm: 32.5 } };
  const StackLook = JSON.stringify({ reasoning: 'stack', previous_gone: null, done: false, step: 'put the right cube on the left cube', targets: [{ label: 'right cube', point: [420, 510] }, { label: 'left cube', point: [560, 500] }] });
  const Place = JSON.stringify({ reasoning: 'place', waypoints: [{ action: 'open', jaws: 8 }, { x: -1.5, y: 31.87, z: 13, pitch: -45 }, { x: -1.5, y: 31.87, z: 0.55, pitch: -45 },
    { action: 'close', grip: 'normal' }, { x: -1.5, y: 31.87, z: 16, pitch: -45 }, { x: -8.5, y: 32.1, z: 13.95, pitch: -45 }, { x: -8.5, y: 32.1, z: 6.75, pitch: -45 },
    { action: 'open', jaws: 7 }, { x: -8.5, y: 32.1, z: 14.75, pitch: -45 }, { pose: 'ready' }] });
  const H = Harness([StackLook, Place, Done('stacked')], { Points: [Top, Bottom] });
  await Q.RunClancyQuick('stack the rubix cubes', H.Deps);
  Assert.match(H.Asked[1][1].content, /Target 1: Item: right cube.*\nTarget 2: Item: left cube/s);
  const Sent = H.Bridge.Calls.filter(C => C.Kind === 'route')[0].Request.waypoints;
  Assert.ok(!Sent.some(W => W.pose === 'basket'));
  const Want = At(Bottom, Sent, Top);
  for (const W of Sent.slice(5).filter(W => 'x' in W)) { Assert.equal(W.x, Want.x); Assert.equal(W.y, Want.y); }
});

Test('live 2026-12-12 17:10: "stack the paper ball on the cube" never goes to the basket, and a merged measurement is pointed again', async () => {
  Assert.equal(Q.TaskDestination('stack the paper ball on the cube'), 'cube');
  Assert.equal(Q.TaskDestination('put the red cube onto the blue cube, then wave'), 'blue cube');
  Assert.equal(Q.TaskDestination('clean up the desk by putting the trash in the basket'), null);
  Assert.equal(Q.TaskDestination('pick up the cash'), null);
  // The 17:10 look: the paper ball as trash, to the basket.
  const BasketLook = JSON.stringify({ reasoning: 'paper ball is trash', previous_gone: null, done: false, step: 'put the paper ball in the basket', targets: [{ label: 'paper ball', point: [520, 560] }] });
  const StackLook = JSON.stringify({ reasoning: 'onto the cube', previous_gone: null, done: false, step: 'put the paper ball on the cube',
    targets: [{ label: 'paper ball', point: [520, 560] }, { label: 'cube', point: [600, 540] }] });
  const Merged = { ok: true, center_cm: { x: -3, y: 31, z: 0.5 }, top_z_cm: 4.1, size_cm: { width: 4.38, length: 15.26, height: 6.43 }, yaw_deg: 5, reach: { pan_axis_cm: { x: -13.3, y: 0, z: 4.73 }, distance_cm: 33 } };
  const Cube = { ok: true, center_cm: { x: 1.5, y: 31.5, z: 0.5 }, top_z_cm: 3.4, support_z_cm: -2.3, size_cm: { width: 5.7, length: 5.7, height: 5.7 }, yaw_deg: 0, reach: { pan_axis_cm: { x: -13.3, y: 0, z: 4.73 }, distance_cm: 35 } };
  const Ball = { ok: true, center_cm: { x: -6.5, y: 30.8, z: 0 }, top_z_cm: 3, support_z_cm: -2.3, size_cm: { width: 5, length: 5.6, height: 5.3 }, yaw_deg: 0, reach: { pan_axis_cm: { x: -13.3, y: 0, z: 4.73 }, distance_cm: 31.5 } };
  const Route_ = JSON.stringify({ reasoning: 'place', waypoints: [{ action: 'open', jaws: 8 }, { x: -6.5, y: 30.8, z: 12, pitch: -50 }, { x: -6.5, y: 30.8, z: 0.4, pitch: -50 },
    { action: 'close', grip: 'normal' }, { x: -6.5, y: 30.8, z: 15, pitch: -50 }, { x: 1.5, y: 31.5, z: 14, pitch: -50 }, { x: 1.5, y: 31.5, z: 6.5, pitch: -50 },
    { action: 'open', jaws: 7 }, { x: 1.5, y: 31.5, z: 14, pitch: -50 }, { pose: 'ready' }] });
  const H = Harness([BasketLook, StackLook, StackLook, Route_, Continued, Done('stacked')], { Points: [Merged, Cube, Ball, Cube] });
  const Out = await Q.RunClancyQuick('stack the paper ball on the cube', H.Deps);
  Assert.equal(Out.Ended, 'done');
  Assert.match(H.Asked[1][1].content[0].text, /The task says put it on cube, not the basket/);
  Assert.match(H.Asked[2][1].content[0].text, /the paper ball: it measured 4\.4 x 15\.3 cm .*point at the paper ball's own middle/);
  Assert.equal(H.Bridge.Calls.filter(C => C.Kind === 'point').length, 4, 'the basket look measured nothing; the merged pair measured again');
  Assert.match(H.Asked[3][1].content, /Target 1: Item: paper ball\. Centre: X -6\.50 Y 30\.80/);
  const Sent = H.Bridge.Calls.filter(C => C.Kind === 'route')[0].Request.waypoints;
  Assert.ok(!Sent.some(W => W.pose === 'basket'));
  Assert.equal(Q.LooksMerged(Ball, [Cube.center_cm]), null);
});

Test('live 2026-12-12 17:34: the carry stopped after the close: no Home, the rest re-planned holding the ball, placed on the cube', async () => {
  const Ball = { ok: true, center_cm: { x: -6.5, y: 30.8, z: 0 }, top_z_cm: 3, support_z_cm: -2.3, size_cm: { width: 5, length: 5.6, height: 5.3 }, yaw_deg: 0, reach: { pan_axis_cm: { x: -13.3, y: 0, z: 4.73 }, distance_cm: 31.5 } };
  const Cube = { ok: true, center_cm: { x: 1.5, y: 31.5, z: 0.5 }, top_z_cm: 3.4, support_z_cm: -2.3, size_cm: { width: 5.7, length: 5.7, height: 5.7 }, yaw_deg: 0, reach: { pan_axis_cm: { x: -13.3, y: 0, z: 4.73 }, distance_cm: 35 } };
  const StackLook = JSON.stringify({ reasoning: 'onto the cube', previous_gone: null, done: false, step: 'put the paper ball on the cube',
    targets: [{ label: 'paper ball', point: [450, 560] }, { label: 'cube', point: [600, 540] }] });
  const Route1 = JSON.stringify({ reasoning: 'pick and place', waypoints: [{ action: 'open', jaws: 8 }, { x: -9.5, y: 30.8, z: 0.4, pitch: -50 }, { action: 'close', grip: 'normal' },
    { x: -9.5, y: 30.8, z: 15, pitch: -50 }, { x: 1.5, y: 31.5, z: 14, pitch: -50 }, { x: 1.5, y: 31.5, z: 6.5, pitch: -50 }, { action: 'open', jaws: 7 },
    { x: 1.5, y: 31.5, z: 14, pitch: -50 }, { pose: 'ready' }] });
  const Rest = JSON.stringify({ reasoning: 'carry on', waypoints: [{ x: 1.5, y: 31.5, z: 14, pitch: -50 }, { x: 1.5, y: 31.5, z: 6.5, pitch: -50 }, { action: 'open', jaws: 7 },
    { x: 1.5, y: 31.5, z: 14, pitch: -50 }, { pose: 'ready' }] });
  const Stopped = { ok: false, stopped_at: 4, stop_reason: 'fault: the move did not finish (Motion stopped: shoulder_lift left the checked basket route by 1 step; holding where it is. Not resumed: the gripper was still moving on the route)',
    results: [{ index: 0, reached: true }, { index: 1, reached: true }, { index: 2, reached: true, jaws_cm: 4.1, jaws_empty: false }, { index: 3, reached: true }] };
  const Finished = { ok: true, results: [{ index: 0, reached: true }], warnings: [] };
  const H = Harness([StackLook, Route1, Rest, Continued, Done('the ball is on the cube')], { Points: [Ball, Cube], Routes: [Stopped, Finished] });
  const Out = await Q.RunClancyQuick('stach the paper ball on the cube', H.Deps);
  Assert.equal(Out.Ended, 'done');
  const Sent = H.Bridge.Calls.filter(C => C.Kind === 'route').map(C => C.Request.waypoints);
  Assert.equal(Sent.length, 3, 'no Home, no park between (the rest split at its release checkpoint)');
  // Test Record 4 (05:45:11): the rest has no close of its own: the bridge is told the ball is held (release in place).
  Assert.deepEqual(H.Bridge.Calls.filter(C => C.Kind === 'route').map(C => C.Request.holding), [undefined, true, undefined]);
  Assert.ok(!Sent.some(W => W.length === 1 && W[0].pose === 'home'));
  Assert.ok(!H.Events.some(E => E.Kind === 'rehome'));
  const Replan = H.Asked[2].at(-1).content;
  Assert.match(Replan, /You are HOLDING the paper ball \(the close at waypoint 2 completed\); the arm stopped at waypoint 4: fault: the move did not finish/);
  Assert.match(Replan, /Write the REST from where the arm is now: finish the step "put the paper ball on the cube"/);
  Assert.equal(H.Asked[2].length, 4, 'the same route conversation (targets kept), no new look');
  Assert.equal(H.Bridge.Calls.filter(C => C.Kind === 'point').length, 2, 'nothing measured again');
  // The rest's moves at the cube carry the grasp's offset from the ball's centre (-3 cm in x).
  // The closed gap (4.1 cm) holds the ball's centre 2.05 cm from the pad, at most its offset at the grasp.
  const Want = At(Cube, Sent[0], Ball, 4.1);
  for (const W of Sent[1].filter(W => 'x' in W)) { Assert.ok(Math.abs(W.x - Want.x) < 0.011, `${W.x}`); Assert.ok(Math.abs(W.y - Want.y) < 0.011, `${W.y}`); }
  Assert.equal(Out.Items[0].Outcome, 'attempted');
});

Test('holding: a stop before the close is still a miss; an empty close is a miss; a look while holding is told so', () => {
  const Way = [{ action: 'open', jaws: 8 }, { x: 0, y: 30, z: 0, pitch: -50 }, { action: 'close', grip: 'normal' }, { x: 0, y: 30, z: 12, pitch: -50 }, { pose: 'basket' }, { action: 'open', jaws: 6 }];
  Assert.equal(Q.HoldingAfter(Way, { ok: false, stopped_at: 1, results: [{ index: 0, reached: true }] }), null, 'before the close');
  Assert.equal(Q.HoldingAfter(Way, { ok: false, stopped_at: 3, results: [{ index: 2, reached: true, jaws_empty: true }] }), null, 'closed on nothing');
  Assert.deepEqual(Q.HoldingAfter(Way, { ok: false, stopped_at: 4, results: [{ index: 2, reached: true, jaws_empty: null }, { index: 3, reached: true }] }), { Close: 2, Stopped: 4 });
  Assert.equal(Q.HoldingAfter(Way, { ok: false, stopped_at: 6, results: [{ index: 2, reached: true }, { index: 5, reached: true }] }), null, 'released');
  const M = Q.BuildLookMessages({ Task: 't', Image: null, Width: 1, Height: 1, Previous: null, Handled: [], Feedback: null, Holding: 'paper ball' });
  Assert.match(M[1].content[0].text, /The arm may be HOLDING the paper ball.*Not seeing it on the desk does NOT mean it is gone or done/);
});

Test('live 2026-12-12 17:48: a pick that finished holding the ball goes on: a destination-only look, carried to the cube, no open before the release', async () => {
  const Ball = { ok: true, center_cm: { x: -6.5, y: 30.8, z: 0 }, top_z_cm: 3, support_z_cm: -2.3, size_cm: { width: 5, length: 5.6, height: 5.3 }, yaw_deg: 0, reach: { pan_axis_cm: { x: -13.3, y: 0, z: 4.73 }, distance_cm: 31.5 } };
  const Cube = { ok: true, center_cm: { x: 1.5, y: 31.5, z: 0.5 }, top_z_cm: 3.4, support_z_cm: -2.3, size_cm: { width: 5.7, length: 5.7, height: 5.7 }, yaw_deg: 0, reach: { pan_axis_cm: { x: -13.3, y: 0, z: 4.73 }, distance_cm: 35 } };
  const PickLook = JSON.stringify({ reasoning: 'grab the ball', previous_gone: null, done: false, step: 'pick up the paper ball', targets: [{ label: 'paper ball', point: [450, 560] }] });
  const Pick = JSON.stringify({ reasoning: 'pick', waypoints: [{ action: 'open', jaws: 8 }, { x: -9.5, y: 30.8, z: 10, pitch: -50 }, { x: -9.5, y: 30.8, z: 0.4, pitch: -50 },
    { action: 'close', grip: 'normal' }, { x: -9.5, y: 30.8, z: 15, pitch: -50 }, { pose: 'ready' }] });
  const DestLook = JSON.stringify({ reasoning: 'the cube', previous_gone: true, done: false, step: 'carry the paper ball to the rubix cube', targets: [{ label: 'rubix cube', point: [600, 540] }] });
  const Carry = JSON.stringify({ reasoning: 'carry', waypoints: [{ action: 'open', jaws: 9 }, { x: 1.5, y: 31.5, z: 15, pitch: -50, jaws: 9 }, { x: 1.5, y: 31.5, z: 6.5, pitch: -50 },
    { action: 'open', jaws: 7 }, { x: 1.5, y: 31.5, z: 15, pitch: -50 }, { pose: 'ready' }] });
  const H = Harness([PickLook, PickLook, Pick, DestLook, Carry, Continued, Done('the ball is on the cube')], { Points: [Ball, Cube] });
  const Out = await Q.RunClancyQuick('stack the paper ball on the rubix cube', H.Deps);
  Assert.equal(Out.Ended, 'done');
  Assert.match(H.Asked[1][1].content[0].text, /list BOTH targets \(the paper ball, then the rubix cube\)/);
  Assert.match(H.Asked[3][1].content[0].text, /You are holding the paper ball in the jaws.*Point ONLY at where it goes: the rubix cube/s);
  const Holding = H.Asked[4].at(-1).content;
  Assert.match(Holding, /You are HOLDING the paper ball in the jaws \(the route finished with it held\)\. Carry it to rubix cube and release it there/);
  Assert.match(Holding, /Destination \(rubix cube\): Item: rubix cube\. Centre: X 1\.50 Y 31\.50/);
  const Sent = H.Bridge.Calls.filter(C => C.Kind === 'route').map(C => C.Request.waypoints);
  Assert.equal(Sent.length, 3, 'no Home, no new pick (the carry split at its release checkpoint)');
  Assert.equal(H.Bridge.Calls.filter(C => C.Kind === 'route')[1].Request.holding, true, 'the carry is sent as held');
  const Second = Sent[1];
  const Release = Second.findIndex(W => 'action' in W && W.action === 'open');
  Assert.ok(Release > 0, JSON.stringify(Second));
  Assert.ok(Second.slice(0, Release).every(W => !('action' in W) && !('jaws' in W)), 'no open or jaws before the release: ' + JSON.stringify(Second));
  // The grasp z as run (the nudge caps a tall item's grasp at its mid height: 3 - 5.3 / 2 = 0.35).
  const G = Sent[0][2];
  Assert.equal(G.z, Q.PlaceFixedFinger(JSON.parse(Pick).waypoints, Ball).Waypoints[2].z);
  Assert.equal(Second[Release - 1].z, Math.round((3.4 + (G.z + 2.3) + 0.8) * 100) / 100, 'the release (right after the lowest move over the cube) at the floor: cube top + (grasp z - ball bottom) + 0.8');
  const Want = At(Cube, Sent[0], Ball);
  Assert.ok(Math.abs(Second[Release - 1].x - Want.x) < 0.011 && Math.abs(Second[Release - 1].y - Want.y) < 0.011, 'the ball (not the fixed finger) over the cube');
  Assert.equal(Out.Items.length, 1);
  Assert.equal(Out.Items[0].Outcome, 'attempted');
  // Opens while holding: removed before the release; a basket pose is a release.
  const Kept = Q.NoOpenWhileHolding([{ action: 'open', jaws: 9 }, { pose: 'basket' }, { action: 'open', jaws: 6 }, { pose: 'ready' }], null);
  Assert.deepEqual(Kept.Waypoints, [{ pose: 'basket' }, { action: 'open', jaws: 6 }, { pose: 'ready' }]);
  Assert.equal(Q.NoOpenWhileHolding([{ action: 'open', jaws: 9 }, { pose: 'ready' }], null).Waypoints.length, 1, 'no release: nothing opens');
});

Test('two targets at the same point are pointed again (live 17:48: the ball and the cube both at the cube)', async () => {
  const Ball = { ok: true, center_cm: { x: -6.5, y: 30.8, z: 0 }, top_z_cm: 3, support_z_cm: -2.3, size_cm: { width: 5, length: 5.6, height: 5.3 }, yaw_deg: 0, reach: { pan_axis_cm: { x: -13.3, y: 0, z: 4.73 }, distance_cm: 31.5 } };
  const Cube = { ok: true, center_cm: { x: 1.5, y: 31.5, z: 0.5 }, top_z_cm: 3.4, support_z_cm: -2.3, size_cm: { width: 5.7, length: 5.7, height: 5.7 }, yaw_deg: 0, reach: { pan_axis_cm: { x: -13.3, y: 0, z: 4.73 }, distance_cm: 35 } };
  const Same = JSON.stringify({ reasoning: 'x', previous_gone: null, done: false, step: 'put the paper ball on the rubix cube', targets: [{ label: 'paper ball', point: [600, 540] }, { label: 'rubix cube', point: [602, 541] }] });
  const Good = JSON.stringify({ reasoning: 'x', previous_gone: null, done: false, step: 'put the paper ball on the rubix cube', targets: [{ label: 'paper ball', point: [450, 560] }, { label: 'rubix cube', point: [600, 540] }] });
  const H = Harness([Same, Good, Route(), Done('ok')], { Points: [Ball, Cube] });
  await Q.RunClancyQuick('stack the paper ball on the rubix cube', H.Deps);
  Assert.match(H.Asked[1][1].content[0].text, /Two of your targets are the same point/);
  Assert.equal(H.Bridge.Calls.filter(C => C.Kind === 'point').length, 2);
});

// The tool's place over a destination for an item held Along from the pad (HeldAlong), the closing axis at the destination.
const At = (Dest, Way, Item, Jaws = null, Flipped = false) => {
  const Grip = Q.HeldAlong(Way, Item, Flipped, Jaws);
  const O = Q.DestOffset(Dest, Grip.Along, Grip.Flipped);
  return { x: Math.round((Dest.center_cm.x + O.Dx) * 100) / 100, y: Math.round((Dest.center_cm.y + O.Dy) * 100) / 100 };
};

Test('live 2026-12-16 04:57: the held ball lands on the cube centre: the closed gap and the pan turn, not the grasp offset in x, y', () => {
  const Pan = { x: -13.3, y: 0, z: 4.73 };
  const Ball = { ok: true, center_cm: { x: -8.97, y: 28.35, z: -0.34 }, top_z_cm: 3.01, support_z_cm: -3.68, size_cm: { width: 3.69, length: 4.36, height: 6.69 }, reach: { pan_axis_cm: Pan } };
  const Cube = { ok: true, center_cm: { x: 7.63, y: 29.05, z: 0.21 }, top_z_cm: 3.73, support_z_cm: -3.31, size_cm: { width: 6.32, length: 6.44, height: 7.03 }, reach: { pan_axis_cm: Pan } };
  const Way = [{ x: -8.97, y: 28.35, z: 13.01, pitch: -45, jaws: 5, wrist: 'flipped' }, { x: -8.97, y: 28.35, z: -0.34, pitch: -45, wrist: 'flipped' },
    { action: 'close', grip: 'normal' }, { x: -8.97, y: 28.35, z: 13.01, pitch: -45, wrist: 'flipped' }, { x: 7.63, y: 29.05, z: 13.01, pitch: -45, wrist: 'flipped' },
    { x: 7.63, y: 29.05, z: 3.73, pitch: -45, wrist: 'flipped' }, { action: 'open', jaws: 5 }, { x: 7.63, y: 29.05, z: 13.01, pitch: -45, wrist: 'flipped' }, { pose: 'ready' }];
  const Nudged = Q.PlaceFixedFinger(Way, Ball).Waypoints;
  const G = Nudged[1];
  const Flipped = Q.RollTurned() !== true;  // the flag's closing axis (PlaceFixedFinger's)
  const U = (C) => Q.ClosingAxis(C, Pan, Flipped);
  // Where the ball sits once the jaws closed to 1.91 cm: the jaw midpoint (0.955 cm from the pad) plus the squash offset.
  const Held = 0.955 + Q.HeldSquashCm;
  const BallAt = (Tool, Axis) => ({ x: Tool.x + Axis.x * Held, y: Tool.y + Axis.y * Held });
  const Grip = Q.HeldAlong(Nudged, Ball, false, 1.91);
  Assert.ok(Math.abs(Grip.Along - Held) < 1e-9, `${Grip.Along}`);
  const O = Q.DestOffset(Cube, Grip.Along, Grip.Flipped);
  const Release = { x: Cube.center_cm.x + O.Dx, y: Cube.center_cm.y + O.Dy };
  const Lands = BallAt(Release, U(Release));
  // Old rule: the tool at the cube + the grasp's world offset from the ball centre.
  const Old = { x: Cube.center_cm.x + G.x - Ball.center_cm.x, y: Cube.center_cm.y + G.y - Ball.center_cm.y };
  const OldLands = BallAt(Old, U(Old));
  const Miss = P => Math.hypot(P.x - Cube.center_cm.x, P.y - Cube.center_cm.y);
  Assert.ok(Miss(OldLands) > 1.0, `old rule missed by ${Miss(OldLands).toFixed(2)} cm`);
  Assert.ok(Miss(Lands) < 0.1, `new rule misses by ${Miss(Lands).toFixed(2)} cm`);
  console.log(`landing error old ${Miss(OldLands).toFixed(2)} cm, new ${Miss(Lands).toFixed(2)} cm`);
  // Single-route place (no close result yet): half the ball's span along the closing axis, the cube's top + the held
  // height + 0.8 as the release floor.
  const Placed = Q.PlaceAtDest(Nudged, Ball, Cube);
  const Want = Q.DestOffset(Cube, Q.HeldAlong(Nudged, Ball).Along, true);
  Assert.ok(Math.abs(Placed[5].x - (7.63 + Want.Dx)) < 0.011 && Math.abs(Placed[5].y - (29.05 + Want.Dy)) < 0.011, JSON.stringify(Placed[5]));
  Assert.equal(Placed[5].z, Math.round((3.73 + (-0.34 + 3.68) + 0.8) * 100) / 100);
});

Test('release floor (live 17:59): the ball gripped at z 0.61, bottom -3.03, over a cube top 3.86: no move over the cube below 8.3', () => {
  const Ball = { ok: true, center_cm: { x: -6.5, y: 30.8, z: 0 }, top_z_cm: 3.4, support_z_cm: -3.03, size_cm: { width: 5, length: 5.6, height: 6.4 } };
  const Cube = { ok: true, center_cm: { x: 1.5, y: 31.5, z: 0.5 }, top_z_cm: 3.86, size_cm: { width: 5.7, length: 5.7, height: 5.7 } };
  const Way = [{ action: 'open', jaws: 8 }, { x: -6.5, y: 30.8, z: 0.61, pitch: -50 }, { action: 'close', grip: 'normal' }, { x: -6.5, y: 30.8, z: 15, pitch: -50 },
    { x: 1.5, y: 31.5, z: 14, pitch: -50 }, { x: 1.5, y: 31.5, z: 4.36, pitch: -50 }, { action: 'open', jaws: 7 }, { pose: 'ready' }];
  Assert.equal(Q.PlaceMinZ(Way, Ball, Cube, 2), 8.3);
  Assert.ok(Math.abs(Q.GraspUp(Way, Ball) - 3.64) < 1e-9);
  Assert.equal(Q.MinZOver(Cube, 3.64), 8.3);
  const Placed = Q.PlaceAtDest(Way, Ball, Cube);
  Assert.equal(Placed[5].z, 8.3, 'Qwen\'s 4.36 (cube top + 0.5 for the tool) raised');
  Assert.equal(Placed[4].z, 14);
  Assert.equal(Placed[1].z, 0.61, 'the grasp untouched');
  // The holding re-plan path (ShiftAtDest with the held item's floor) gives the same.
  Assert.equal(Q.ShiftAtDest([{ x: 1.5, y: 31.5, z: 4.36, pitch: -50 }], Cube, { Dx: 0, Dy: 0, MinZ: Q.MinZOver(Cube, 3.64) })[0].z, 8.3);
});

Test('a basket task is unchanged: dest basket, the route request asks for the basket drop', async () => {
  const H = Harness([Look('wrapper', [400, 600]), Route(), Done('clean')]);
  await Q.RunClancyQuick('clean up the trash', H.Deps);
  Assert.match(H.Asked[1][1].content, /^Task: clean up the trash/);
  Assert.match(H.Asked[1][1].content, /Destination: the basket\. Write the route: pick it up and drop it in the basket\./);
  Assert.equal(H.Bridge.Calls.filter(C => C.Kind === 'point').length, 1, 'no destination measured');
  Assert.deepEqual(H.Bridge.Calls.filter(C => C.Kind === 'route')[0].Request.waypoints.slice(-3), [{ pose: 'basket' }, { action: 'open', jaws: 6 }, { pose: 'ready' }]);
});

Test('live 2026-12-12 16:46: a cube still obviously on the desk after its route is re-measured, and the retry route uses only the new centre', async () => {
  const Old = { ok: true, center_cm: { x: -10.64, y: 30.33, z: 0.39 }, top_z_cm: 4.3, size_cm: { width: 4.9, length: 6.1, height: 7.2 }, yaw_deg: 89.9 };
  const Nudged = { ok: true, center_cm: { x: -11.3, y: 30.92, z: 0.51 }, top_z_cm: 4.3, size_cm: { width: 4.9, length: 6.1, height: 7.2 }, yaw_deg: 88 };
  const Pick = (C) => JSON.stringify({ reasoning: 'pick', waypoints: [{ action: 'open', jaws: 9 }, { x: C.x, y: C.y, z: 13.87, pitch: -54.3 },
    { x: C.x, y: C.y, z: 0.39, pitch: -54.3 }, { action: 'close', grip: 'normal' }, { x: C.x, y: C.y, z: 13.87, pitch: -54.3 },
    { pose: 'basket' }, { action: 'open', jaws: 6 }, { pose: 'ready' }] });
  const Home = { ok: true, results: [{ index: 0, reached: true }], warnings: [] };
  const Finished = { ok: true, results: [{ index: 3, reached: true, jaws_empty: true }], warnings: [] };
  const H = Harness([Look('rubix cube', [570, 520]), Pick(Old.center_cm), Look('rubix cube', [570, 520], { previous_gone: false }),
    Look('rubix cube', [570, 490]), Pick(Nudged.center_cm), Done('done')], { Points: [Old, Nudged], Routes: [Finished, Home, Finished] });
  const Out = await Q.RunClancyQuick('put the rubix cubes in the basket', H.Deps);
  Assert.equal(Out.Ended, 'done');
  Assert.equal(H.Bridge.Calls.filter(C => C.Kind === 'point').length, 2, 'measured again after the miss');
  const RetryAsk = H.Asked[4];
  Assert.match(RetryAsk[1].content, /X -11\.30 Y 30\.92/);
  Assert.doesNotMatch(JSON.stringify(RetryAsk), /-10\.64|30\.33/);
  const Sent = H.Bridge.Calls.filter(C => C.Kind === 'route').map(C => C.Request.waypoints);
  Assert.deepEqual(Sent[1], [{ pose: 'home' }]);
  // Qwen's route at the new centre, the pick placed beside the NEW measurement.
  Assert.deepEqual(Sent[2], Q.TravelPitchAuto(Q.FirmGrip(Q.PlaceFixedFinger(JSON.parse(Pick(Nudged.center_cm)).waypoints, Nudged).Waypoints)), 'the new centre, nudged from the new measurement');
  Assert.doesNotMatch(JSON.stringify(Sent[2]), /-10\.64|30\.33/);
  Assert.equal(Q.QuickLoopVersion, 'slowrelease-2026-12-17');
});

Test('after a miss: Home, a frame newer than the arm at Home, a new look and measure, and no stale position in the retry route (Aaran 2026-12-12)', async () => {
  const Before = { ok: true, center_cm: { x: 0.45, y: 35.22, z: -0.5 }, top_z_cm: 1.61, size_cm: { width: 3.3, length: 6.2, height: 4.2 }, outline: [[1, 1], [2, 2], [3, 3]] };
  const After = { ok: true, center_cm: { x: 6.13, y: 30.44, z: -0.6 }, top_z_cm: 1.5, size_cm: { width: 3.2, length: 6.1, height: 4.1 } };
  const StoppedMidPick = { ok: false, stopped_at: 2, stop_reason: 'stall', results: [{ index: 0, reached: true }, { index: 1, reached: true }] };
  const Home = { ok: true, results: [{ index: 0, reached: true }], warnings: [] };
  const H = Harness([Look('paper', [500, 500]), Route(), Look('paper', [560, 470]), Route(), Done('done')],
    { Points: [Before, After], Routes: [StoppedMidPick, Home] });
  const Log = [];
  const Capture = H.Deps.Capture, Run = H.Deps.Bridge.RunRoute, Point = H.Deps.Bridge.PointToObject;
  H.Deps.Capture = async () => { const F = await Capture(); Log.push(`frame ${F.Seq}`); return F; };
  H.Deps.Bridge = { ...H.Deps.Bridge,
    RunRoute: async (R, S) => { Log.push(R.waypoints.length === 1 ? `pose ${R.waypoints[0].pose}` : 'route'); return Run(R, S); },
    PointToObject: async (R, S) => { Log.push(`point seq ${R.seq}`); return Point(R, S); } };
  const Out = await Q.RunClancyQuick('bin the paper', H.Deps);
  Assert.equal(Out.Ended, 'done');
  Assert.deepEqual(Out.Items.map(I => I.Outcome), ['missed', 'attempted']);
  const Home_ = Log.indexOf('pose home');
  Assert.ok(Home_ > 0, Log.join(', '));
  // The first frame read at Home is not used; the next look's frame is newer, and the new point is measured on it.
  const AtHome = Number(Log[Home_ + 1].split(' ')[1]);
  const Used = Number(Log[Home_ + 2].split(' ')[1]);
  Assert.ok(Used > AtHome, Log.join(', '));
  Assert.equal(Log[Home_ + 3], `point seq ${Used}`, Log.join(', '));
  Assert.equal(H.Events.find(E => E.Kind === 'rehome').Seq, Used);
  const LookAfter = H.Asked[2][1];
  Assert.equal(LookAfter.content[1].image_url.url, `data:image/jpeg;base64,F${Used}`, 'the look sees the frame taken at Home');
  // The retry route: a new conversation from the new measurement alone.
  const RetryRoute = H.Asked[3];
  Assert.equal(RetryRoute.length, 2);
  Assert.match(RetryRoute[1].content, /X 6\.13 Y 30\.44/);
  Assert.doesNotMatch(JSON.stringify(RetryRoute), /0\.45|35\.22|8\.42|24\.17/, 'nothing from the failed attempt');
  Assert.match(RetryRoute[1].content, /The last try at this item missed; the item may have moved/);
  Assert.doesNotMatch(JSON.stringify(H.Asked[2]), /0\.45|35\.22|0\.5 Y|35\.2/, 'the look gets no old position either');
});

Test('a confirmed pick (previous_gone true) is listed as moved', async () => {
  const H = Harness([Look('cap', [1, 1]), Route(), Look('can', [600, 600], { previous_gone: true }), Route(), Done('x')],
    { Points: [{ ok: true, center_cm: { x: 1, y: 20, z: 0 }, top_z_cm: 1 }, { ok: true, center_cm: { x: 12, y: 30, z: 0 }, top_z_cm: 5 }] });
  await Q.RunClancyQuick('tidy', H.Deps);
  Assert.match(H.Asked[2][1].content[0].text, /Previous attempt: the cap/);
  Assert.doesNotMatch(H.Asked[2][1].content[0].text, /Confirmed done/);
  Assert.match(H.Asked[4][1].content[0].text, /Confirmed done: cap \(moved to the basket: done, leave it there\)/);
});

// ---------- the wrist camera (C920 on the right gripper, 2026-12-14): a second, labelled image; evidence only ----------
const WristShot = { Image: 'data:image/jpeg;base64,WRIST', AgeS: 0.4, Seq: 77 };

Test('wrist camera: the look sends it as image 2, labelled, after the head image; points stay on image 1', () => {
  const M = Q.BuildLookMessages({ Task: 'bin the paper ball', Image: 'data:image/jpeg;base64,HEAD', Width: 1280, Height: 720,
    Previous: null, Handled: [], Feedback: null, Wrist: WristShot });
  const Parts = M[1].content;
  Assert.equal(Parts.length, 4);
  Assert.match(Parts[0].text, /Image 1: 1280 x 720 px, answer on the 0-1000 grid/);
  Assert.match(Parts[0].text, /every point, pixel coordinate and grid answer refers ONLY to image 1/);
  Assert.match(Parts[0].text, /Image 2 is the wrist camera on the right gripper/);
  Assert.equal(Parts[1].image_url.url, 'data:image/jpeg;base64,HEAD', 'the head image first');
  Assert.match(Parts[2].text, /^Image 2: the wrist camera on the right gripper \(evidence only; no coordinates\)/);
  Assert.equal(Parts[3].image_url.url, 'data:image/jpeg;base64,WRIST');
});

Test('wrist camera: absent, the look is exactly as before (one image, no image 2 wording)', () => {
  for (const Wrist of [undefined, null]) {
    const M = Q.BuildLookMessages({ Task: 't', Image: 'data:image/jpeg;base64,HEAD', Width: 640, Height: 480, Previous: null, Handled: [], Feedback: null, Wrist });
    Assert.equal(M[1].content.length, 2);
    Assert.match(M[1].content[0].text, /\nImage: 640 x 480 px/);
    Assert.doesNotMatch(JSON.stringify(M), /Image 1|Image 2|wrist/i);
  }
  // No head image: no wrist image either (it never stands in for the head camera).
  const NoHead = Q.BuildLookMessages({ Task: 't', Image: null, Width: 0, Height: 0, Previous: null, Handled: [], Feedback: null, Wrist: WristShot });
  Assert.equal(NoHead[1].content.length, 1);
  Assert.doesNotMatch(JSON.stringify(NoHead), /WRIST|wrist/);
});

Test('wrist camera: the held check and the re-plan carry it labelled; without it they are unchanged', () => {
  const Held = Q.BuildHeldMessages('paper ball', 'data:image/jpeg;base64,HEAD', 'Grip load 30%.', WristShot)[1].content;
  Assert.equal(Held.length, 4);
  Assert.match(Held[0].text, /refers ONLY to image 1/);
  Assert.equal(Held[1].image_url.url, 'data:image/jpeg;base64,HEAD');
  Assert.match(Held[2].text, /^Image 2: the wrist camera/);
  Assert.equal(Held[3].image_url.url, 'data:image/jpeg;base64,WRIST');
  const HeldPlain = Q.BuildHeldMessages('paper ball', 'data:image/jpeg;base64,HEAD', 'Grip load 30%.')[1].content;
  Assert.equal(HeldPlain.length, 2);
  Assert.doesNotMatch(JSON.stringify(HeldPlain), /wrist|Image 2/i);
  const Result = { ok: false, stopped_at: 3, stop_reason: 'look_after', results: [] };
  const Replan = Q.BuildReplanMessage(Result, 'data:image/jpeg;base64,HEAD', WristShot).content;
  Assert.equal(Replan.length, 4);
  Assert.match(Replan[0].text, /refers ONLY to image 1/);
  Assert.equal(Replan[3].image_url.url, 'data:image/jpeg;base64,WRIST');
  Assert.equal(Q.BuildReplanMessage(Result, 'data:image/jpeg;base64,HEAD').content.length, 2);
  Assert.equal(typeof Q.BuildReplanMessage(Result, null, WristShot).content, 'string', 'no head image: text only, no wrist image');
});

Test('wrist camera in the loop: sent with each look, logged as used with its age, and the point still measured on the head frame', async () => {
  const H = Harness([Look('paper ball', [500, 250]), Route(), Done('binned')],
    { Points: [{ ok: true, center_cm: { x: -8.42, y: 24.17, z: -0.5 }, top_z_cm: 1.5, size_cm: { width: 4, length: 4, height: 4 } }] });
  const Capture = H.Deps.Capture;
  H.Deps.Capture = async () => ({ ...(await Capture()), Width: 1280, Height: 720, Wrist: WristShot });
  const Out = await Q.RunClancyQuick('grab the paper ball and drop it into the basket', H.Deps);
  Assert.equal(Out.Ended, 'done');
  const FirstLook = H.Asked[0][1].content;
  Assert.equal(FirstLook.length, 4);
  Assert.equal(FirstLook[3].image_url.url, 'data:image/jpeg;base64,WRIST');
  const Looks = H.Events.filter(E => E.Kind === 'look');
  Assert.ok(Looks.length >= 2);
  for (const E of Looks) Assert.deepEqual(E.Wrist, { Used: true, AgeS: 0.4 });
  // The point: Qwen's grid point on the HEAD frame's size (1280 x 720), with the head frame's depth seq.
  const Measure = H.Events.find(E => E.Kind === 'measure');
  Assert.deepEqual(Measure.Pixel, Q.GridToPixel([500, 250], { Width: 1280, Height: 720 }));
  const Point = H.Bridge.Calls.find(C => C.Kind === 'point');
  Assert.equal(Point.Request.seq, 4711);
  Assert.doesNotMatch(JSON.stringify(Point.Request), /WRIST/);
});

Test('wrist camera in the loop: absent, looks are logged as not used and carry one image', async () => {
  const H = Harness([Look('paper ball', [500, 250]), Route(), Done('binned')],
    { Points: [{ ok: true, center_cm: { x: -8.42, y: 24.17, z: -0.5 }, top_z_cm: 1.5, size_cm: { width: 4, length: 4, height: 4 } }] });
  await Q.RunClancyQuick('grab the paper ball and drop it into the basket', H.Deps);
  Assert.equal(H.Asked[0][1].content.length, 2);
  for (const E of H.Events.filter(E => E.Kind === 'look')) Assert.deepEqual(E.Wrist, { Used: false, AgeS: null });
});

// ---------- the wrist flip (Aaran 2026-12-14: the C920 on the right hand, on the gripper's upper side at the normal roll) ----------

Test('wrist flip: the prompts say where the wrist camera is and that the wrist may be flipped for a lower view', () => {
  Assert.match(Q.WristImageNote, /upper side at the normal wrist roll/);
  Assert.match(Q.WristImageNote, /looks down and forward at the jaws from above/);
  Assert.match(Q.WristImageNote, /"wrist": "flipped"/);
  Assert.match(Q.WristImageNote, /lower side/);
  const Route_ = Q.RouteSystemPrompt();
  Assert.match(Route_, /"wrist": "flipped" \| "normal" \(optional\)/);
  Assert.match(Route_, /camera is on the gripper's upper side at the normal roll/);
  Assert.match(Route_, /ready and home bring it back to normal/);
  Assert.match(Route_, /never change the wrist between the close and the release/);
  // Look, held check and re-plan: wherever image 2 is described.
  const LookText = Q.BuildLookMessages({ Task: 't', Image: 'data:image/jpeg;base64,H', Width: 640, Height: 480, Previous: null, Handled: [], Feedback: null, Wrist: WristShot })[1].content[0].text;
  Assert.match(LookText, /upper side at the normal wrist roll/);
  Assert.match(Q.BuildHeldMessages('cube', 'data:image/jpeg;base64,H', '', WristShot)[1].content[0].text, /upper side at the normal wrist roll/);
  Assert.match(Q.BuildReplanMessage({ ok: false, stopped_at: 1, stop_reason: 'look_after', results: [] }, 'data:image/jpeg;base64,H', WristShot).content[0].text, /flipped/);
  // Without the wrist image the look is as before.
  Assert.doesNotMatch(JSON.stringify(Q.BuildLookMessages({ Task: 't', Image: 'data:image/jpeg;base64,H', Width: 640, Height: 480, Previous: null, Handled: [], Feedback: null })[1]), /upper side/);
});

Test('wrist flip: a flipped waypoint parses and shows; a bad wrist value is refused', () => {
  const Ok = Q.ParseRouteReply(JSON.stringify({ reasoning: 'lower view', waypoints: [{ x: 1, y: 30, z: 8, pitch: -60, wrist: 'flipped' }, { x: 1, y: 30, z: 8, pitch: -60, wrist: 'normal' }] }));
  Assert.ok(Ok.Ok);
  Assert.equal(Ok.Value.Waypoints[0].wrist, 'flipped');
  Assert.match(Q.WaypointsLine(Ok.Value.Waypoints), /\(1, 30, 8\) p-60 wrist flipped → \(1, 30, 8\) p-60 wrist normal/);
  const Bad = Q.ParseRouteReply(JSON.stringify({ reasoning: '', waypoints: [{ x: 1, y: 30, z: 8, pitch: -60, wrist: 'upside down' }] }));
  Assert.equal(Bad.Ok, false);
  Assert.match(Bad.Error, /wrist must be "normal" or "flipped"/);
});

Test('wrist flip: the wrist state through a route (sticky; ready and home reset it) and after a run', () => {
  const W = [{ x: 0, y: 30, z: 10, pitch: -60 }, { x: 0, y: 30, z: 10, pitch: -60, wrist: 'flipped' }, { x: 0, y: 30, z: 1, pitch: -60 },
    { action: 'close', grip: 'normal' }, { pose: 'ready' }, { x: 0, y: 30, z: 10, pitch: -60 }, { pose: 'home' }];
  Assert.deepEqual(W.map((_, I) => Q.WristFlippedAt(W, I)), [false, true, true, true, false, false, false]);
  Assert.deepEqual(W.map((_, I) => Q.WristFlippedAt(W, I, true)), [true, true, true, true, false, false, false]);
  Assert.equal(Q.WristAfter({ ok: true, results: [{ index: 0, wrist: 'normal' }, { index: 1, wrist: 'flipped' }] }, false), true);
  Assert.equal(Q.WristAfter({ ok: true, results: [{ index: 0, wrist: 'flipped' }, { index: 1, wrist: 'normal' }] }, true), false);
  Assert.equal(Q.WristAfter({ ok: false, refused: { index: 0, reason: 'x' }, results: [] }, true), true, 'nothing ran: unchanged');
  Assert.equal(Q.WristAfter({ ok: true, results: [{ index: 0 }] }, true), true, 'an older bridge: unchanged');
  Assert.match(Q.DescribeRouteResult({ ok: true, stopped_at: 2, stop_reason: 'look_after', results: [{ index: 2, reached: true, wrist: 'flipped' }] }), /The wrist is flipped now/);
  Assert.doesNotMatch(Q.DescribeRouteResult({ ok: true, results: [{ index: 2, reached: true, wrist: 'normal' }] }), /flipped/);
});

Test('wrist flip: the fixed-finger nudge mirrors for a flipped grasp (the jaws swap sides), 0.3 cm clearance both ways', () => {
  // At the sim's Home roll (FixedFingerRules.SimHomeRollRaw); Home turned half a turn swaps them (the next test).
  const Pan = { x: -13.3, y: 0, z: 4.73 }, Sim = Q.FixedFingerRules.SimHomeRollRaw;
  for (const [X, Y] of [[3.62, 31.87], [-10.64, 30.33], [-25, 25], [5, 25]]) {
    for (const Yaw of [0, 45, 89.9]) {
      const Cube = { ok: true, center_cm: { x: X, y: Y, z: 0.5 }, top_z_cm: 3.4, support_z_cm: -2.3, size_cm: { width: 5.7, length: 5.7, height: 5.7 }, yaw_deg: Yaw, reach: { pan_axis_cm: Pan } };
      const Normal = [{ action: 'open', jaws: 7 }, { x: X, y: Y, z: 12, pitch: -55 }, { x: X, y: Y, z: 0.5, pitch: -55 }, { action: 'close', grip: 'normal' }, { x: X, y: Y, z: 12, pitch: -55 }, { pose: 'basket' }];
      const Flipped = Normal.map((P, I) => I === 1 ? { ...P, wrist: 'flipped' } : P);
      const U = Q.ClosingAxis(Cube.center_cm, Pan), UF = Q.ClosingAxis(Cube.center_cm, Pan, true);
      Assert.ok(Math.abs(U.x + UF.x) < 1e-12 && Math.abs(U.y + UF.y) < 1e-12, 'flipped: the axis reverses');
      const Half = Q.HalfSpanAlong(Cube, U);
      Assert.ok(Math.abs(Half - Q.HalfSpanAlong(Cube, UF)) < 1e-9);
      const WN = Q.PlaceFixedFinger(Normal, Cube, false, Sim).Waypoints, WF = Q.PlaceFixedFinger(Flipped, Cube, false, Sim);
      const AlongN = (WN[2].x - X) * U.x + (WN[2].y - Y) * U.y, AlongF = (WF.Waypoints[2].x - X) * U.x + (WF.Waypoints[2].y - Y) * U.y;
      Assert.ok(Math.abs(AlongN + Half + Q.FixedFingerRules.ClearanceCm) < 0.02, `normal ${X},${Y},${Yaw}: ${AlongN}`);
      Assert.ok(Math.abs(AlongF - Half - Q.FixedFingerRules.ClearanceCm) < 0.02, `flipped ${X},${Y},${Yaw}: ${AlongF}`);
      Assert.equal(Q.FixedFingerRules.ClearanceCm, 0.3);
      // The wrist field reaches the bridge untouched, the hover, grasp and lift moved alike, the jaws opened as wide.
      Assert.equal(WF.Waypoints[1].wrist, 'flipped');
      Assert.equal(WF.Waypoints[1].x, WF.Waypoints[2].x); Assert.equal(WF.Waypoints[2].x, WF.Waypoints[4].x);
      Assert.equal(WF.Waypoints[0].jaws, WN[0].jaws);
      Assert.match(WF.Note, /\(wrist flipped\)/);
      // A route starting with the wrist already flipped (StartFlipped) places like a flipped one; a ready before the
      // grasp brings it back to normal.
      Assert.deepEqual(Q.PlaceFixedFinger(Normal, Cube, true, Sim).Waypoints.map(P => 'x' in P ? [P.x, P.y] : null),
        WF.Waypoints.map(P => 'x' in P ? [P.x, P.y] : null));
      const ReadyFirst = [{ pose: 'ready' }, ...Normal];
      Assert.deepEqual(Q.PlaceFixedFinger(ReadyFirst, Cube, true, Sim).Waypoints.slice(1), WN);
      // Normal written explicitly is the normal placement.
      Assert.deepEqual(Q.PlaceFixedFinger(Normal.map((P, I) => I === 1 ? { ...P, wrist: 'normal' } : P), Cube, true, Sim).Waypoints.map(P => 'x' in P ? [P.x, P.y] : null),
        WN.map(P => 'x' in P ? [P.x, P.y] : null));
    }
  }
});

Test('wrist flip in the loop: Qwen\'s flipped waypoints reach the bridge with the wrist field, the pick placed on the flipped side; the next pick knows the wrist is flipped', async () => {
  const Ball = { ok: true, center_cm: { x: -8.42, y: 24.17, z: -0.5 }, top_z_cm: 1.5, support_z_cm: -2.3, size_cm: { width: 4, length: 4, height: 4 }, reach: { pan_axis_cm: { x: -13.3, y: 0, z: 4.73 } } };
  const FlippedRoute = JSON.stringify({ reasoning: 'flip for a lower view',
    waypoints: [{ x: -8.42, y: 24.17, z: 8.5, pitch: -90, jaws: 7.5, wrist: 'flipped' }, { x: -8.42, y: 24.17, z: -0.75, pitch: -90 }, { action: 'close', grip: 'normal' },
      { x: -8.42, y: 24.17, z: 10.25, pitch: -90 }, { pose: 'basket' }, { action: 'open', jaws: 6 }] });
  // The first route ends at the basket with the wrist flipped (no ready); the second pick has no wrist field.
  const Ended = { ok: true, results: [{ index: 0, reached: true, wrist: 'flipped' }, { index: 2, reached: true, grip_load: 180, jaws_empty: false, wrist: 'flipped' }, { index: 5, reached: true, wrist: 'flipped' }], warnings: [] };
  const H = Harness([Look('paper ball', [500, 250]), FlippedRoute, Look('paper ball', [500, 250], { previous_gone: true }), Route(), Done('binned')],
    { Points: [Ball, Ball], Routes: [Ended] });
  await Q.RunClancyQuick('put the paper balls in the basket', H.Deps);
  const Sent = H.Bridge.Calls.filter(C => C.Kind === 'route').map(C => C.Request.waypoints);
  Assert.equal(Sent[0][0].wrist, 'flipped');
  Assert.deepEqual(Sent[0], Q.TravelPitchAuto(Q.FirmGrip(Q.PlaceFixedFinger(JSON.parse(FlippedRoute).waypoints, Ball).Waypoints)));
  // The pad on the fixed finger's side at the grasp's real roll (flipped, from Home's roll: RollTurned).
  const U = Q.ClosingAxis(Ball.center_cm, Ball.reach.pan_axis_cm, !Q.RollTurned());
  Assert.ok((Sent[0][1].x - Ball.center_cm.x) * U.x + (Sent[0][1].y - Ball.center_cm.y) * U.y < 0, 'flipped: the pad on the fixed finger\'s side');
  // Item 2: the wrist was left flipped, so its (unflagged) pick is placed as a flipped one.
  const Second = Sent.find((W, I) => I > 0 && W.length > 1);
  Assert.ok(Second, JSON.stringify(Sent));
  Assert.deepEqual(Second, Q.TravelPitchAuto(Q.FirmGrip(Q.PlaceFixedFinger(JSON.parse(Route()).waypoints, Ball, true).Waypoints)));
});

Test('top-down first (Aaran 2026-12-16): the prompt prefers the steepest pitch, one pitch for the pick, no flip when top-down', () => {
  const P = Q.RouteSystemPrompt();
  Assert.match(P, /PREFER a top-down approach: the steepest pitch that reaches/);
  Assert.match(P, /the SAME pitch for the hover, the descent, the grasp and the lift/);
  Assert.match(P, /never pick a shallower pitch for the view/);
  Assert.match(P, /Top-down \(pitch -70 or steeper\): leave "wrist" out \(no flip\)/);
  Assert.match(P, /Only a shallower \(side\) approach to an item under about 6 cm tall may flip/);
  Assert.match(P, /never change the wrist between the close and the release/);
  Assert.match(P, /prefer that pitch itself \(the most top-down that reaches\)/);
  Assert.doesNotMatch(P, /Flip for a low item/);
  Assert.doesNotMatch(P, /use at most that steep \(that number or closer to 0\)/);
});

// ---------- 2026-12-16 01:28-01:31 run ("stack the paper ball on the rubix cube"), back end/captures/2026-12-15/recording ----------
const { GripperSamples } = await Load('src/lib/GraspPlan.ts');
// Item 3's measure of the paper ball and route plan 3 (wrist flipped on the hover), as logged.
const Ball0128 = { ok: true, reason: 'raised', center_cm: { x: -8.38, y: 30.14, z: -0.5 }, top_z_cm: 2.1, support_z_cm: -3.09,
  size_cm: { width: 2.73, length: 5.69, height: 5.19 }, yaw_deg: -31.4,
  reach: { frame: 'display', pan_axis_cm: { x: -13.3, y: 0, z: 4.73 }, distance_cm: 30.54, grasp: { z: 0.8, steepest_pitch: -77.2 }, lift: { z: 12.1, steepest_pitch: -58.1 } } };
const Route0128 = [{ x: -8.38, y: 30.14, z: 12, pitch: -50, jaws: 5, wrist: 'flipped' }, { x: -8.38, y: 30.14, z: -0.5, pitch: -75, wrist: 'flipped' },
  { action: 'close', grip: 'normal' }, { x: -8.38, y: 30.14, z: 12, pitch: -50, wrist: 'flipped' }, { x: 3.97, y: 28, z: 12, pitch: -50, wrist: 'flipped' },
  { x: 3.97, y: 28, z: 3.79, pitch: -58, wrist: 'flipped' }, { action: 'open', jaws: 3 }, { x: 3.97, y: 28, z: 12, pitch: -50, wrist: 'flipped' }, { pose: 'ready' }];

Test('2026-12-16 01:28: the flipped grasp puts the fixed pad on the fixed finger\'s real side (Home turned half a turn), the ball between the jaws', () => {
  // home_preset.json wrist_roll 3570 (since 2026-12-14 20:05; the sim's was 1529): half a turn.
  const Turned = 3570;
  Assert.equal(Q.RollTurned(Turned), true);
  Assert.equal(Q.RollTurned(Q.FixedFingerRules.SimHomeRollRaw), false);
  Assert.equal(Q.RollTurned(1529 + 4096), false);
  const C = Ball0128.center_cm;
  const Placed = Q.PlaceFixedFinger(Route0128, Ball0128, false, Turned);
  const Pad = Placed.Waypoints[1];
  // The run's placement was (-4.98, 29.58): the moving jaw's side, the close came back empty (jaws 1.27 cm).
  Assert.ok(Math.hypot(Pad.x - -4.98, Pad.y - 29.58) > 5, JSON.stringify(Pad));
  // The same distance from the centre (half span 3.15 along the axis: 5.69 long at yaw -31.4, nearly across the jaws + 0.3)...
  const Off = Math.hypot(Pad.x - C.x, Pad.y - C.y);
  Assert.ok(Math.abs(Off - 3.45) < 0.03, `offset ${Off}`);
  // ...on the other side.
  Assert.ok(Pad.x < C.x - 3, JSON.stringify(Pad));
  Assert.match(Placed.Note, /pick moved 3\.45 cm to \(-11\.7\d, 30\.\d\d\) \(wrist flipped\)/);
  // CAD check: at the run's grasp joints (results[1], wrist_roll -87.01: the flipped roll) the moving jaw lies toward the
  // ball from the fixed finger, so the open jaws straddle it; at the normal roll (+92) the normal placement does the same.
  const Joints = { shoulder_pan: 15.29, shoulder_lift: -39.29, elbow_flex: 39.11, wrist_flex: -73.92, gripper: 57.3 };
  const Normal = Route0128.map(W => ('wrist' in W ? { ...W, wrist: 'normal' } : W));
  for (const [Roll, Waypoints] of [[-87.01, Route0128], [92.02, Normal]]) {
    const At = Q.PlaceFixedFinger(Waypoints, Ball0128, false, Turned).Waypoints[1];
    const Samples = GripperSamples({ ...Joints, wrist_roll: Roll }, [Joints.gripper]);
    const Mean = Part => { const P = Samples.filter(S => S.Part === Part).map(S => S.P); return { x: P.reduce((A, B) => A + B.x, 0) / P.length, y: P.reduce((A, B) => A + B.y, 0) / P.length }; };
    const Fixed = Mean('FixedFinger'), Moving = Mean('MovingJaw');
    const Toward = ((Moving.x - Fixed.x) * (C.x - At.x) + (Moving.y - Fixed.y) * (C.y - At.y)) / Math.hypot(C.x - At.x, C.y - At.y);
    Assert.ok(Toward > 3, `roll ${Roll}: moving jaw ${Toward.toFixed(2)} cm toward the ball from the fixed finger`);
  }
  // The live default (home_preset.json) is the turned Home.
  Assert.equal(Q.HomeWristRollRaw, 3570);
  Assert.deepEqual(Q.PlaceFixedFinger(Route0128, Ball0128).Waypoints, Placed.Waypoints);
});

Test('2026-12-16 01:29: ok measures of a ball out of reach end the task after 3 unusable items, with the reason (not 12 "could not be measured")', async () => {
  // Items 4-12: every measure ok, the paper ball 55 cm from the pan axis (center -0.5, 53.28), the cube in reach.
  const FarBall = { ok: true, reason: 'raised', center_cm: { x: -0.5, y: 53.28, z: 1.96 }, top_z_cm: 3.74, size_cm: { width: 4.29, length: 4.64, height: 3.57 }, yaw_deg: 0,
    reach: { pan_axis_cm: { x: -13.3, y: 0, z: 4.73 }, distance_cm: 55.04, grasp: { z: 1.96, steepest_pitch: null }, lift: { z: 13.7, steepest_pitch: null } } };
  const Cube = { ok: true, reason: 'raised', center_cm: { x: -4.61, y: 29.46, z: 0.44 }, top_z_cm: 3.93, size_cm: { width: 6.38, length: 6.53, height: 6.97 }, yaw_deg: 75.8,
    reach: { pan_axis_cm: { x: -13.3, y: 0, z: 4.73 }, distance_cm: 30.7, grasp: { z: 0.4, steepest_pitch: -77 }, lift: { z: 13.9, steepest_pitch: -58 } } };
  const Step = JSON.stringify({ reasoning: 'stack', previous_gone: null, done: false, step: 'pick up the paper ball and put it on the rubix cube',
    targets: [{ label: 'paper ball', point: [450, 317] }, { label: 'rubix cube', point: [512, 525] }] });
  const H = Harness(Array.from({ length: 40 }, () => Step), { Points: Array(60).fill(null).flatMap(() => [FarBall, Cube]) });
  const Out = await Q.RunClancyQuick('stack the paper ball on the rubix cube', H.Deps);
  Assert.equal(Out.Ended, 'error');
  Assert.equal(Out.Items.length, 3, 'three items, not 12');
  Assert.equal(QuickLimitsOf(Q).MaxUnusableItems, 3);
  Assert.match(Out.Summary, /No usable target on 3 items in a row \(last: the paper ball: it is 55 cm from the arm's pan axis, beyond its 45 cm reach\)/);
  for (const I of Out.Items) { Assert.equal(I.Outcome, 'unmeasured'); Assert.match(I.Note, /^no usable target: the paper ball: it is 55 cm/); }
  Assert.equal(H.Bridge.Calls.filter(C => C.Kind === 'route' && C.Request.waypoints.length > 1).length, 0, 'nothing planned');
  // The looks are told to leave it.
  Assert.match(JSON.stringify(H.Asked.at(-1)), /the paper ball at X -0\.5 Y 53\.3 \(out of the arm's reach: leave it\)/);
  // An item that gets a target in between resets the count (items 1-2 unusable, 3 planned, 4-6 unusable: ends at 6).
  const Pick = JSON.stringify({ reasoning: 'pick', waypoints: [{ x: -4.61, y: 29.46, z: 12, pitch: -55 }, { x: -4.61, y: 29.46, z: 0.4, pitch: -75 }, { action: 'close', grip: 'normal' }, { pose: 'ready' }] });
  const Near = { ...Cube, center_cm: { x: -8.38, y: 30.14, z: -0.5 } };
  const Points = [...Array(6).fill(null).flatMap(() => [FarBall, Cube]), Near, Cube, ...Array(40).fill(null).flatMap(() => [FarBall, Cube])];
  const Replies = [...Array(6).fill(Step), Step, Pick, ...Array(30).fill(JSON.stringify({ ...JSON.parse(Step), previous_gone: true }))];
  const H2 = Harness(Replies, { Points });
  const Out2 = await Q.RunClancyQuick('stack the paper ball on the rubix cube', H2.Deps);
  Assert.equal(Out2.Ended, 'error', Out2.Summary);
  // (Item 3 planned and ran: its outcome is not 'unmeasured', whatever the route did.)
  Assert.deepEqual(Out2.Items.map(I => I.Outcome === 'unmeasured'), [true, true, false, true, true, true]);
  Assert.match(Out2.Summary, /No usable target on 3 items in a row/);
  // Real measure failures still end the task on MaxMeasureFails (3 looks), as before.
  const H3 = Harness(Array.from({ length: 10 }, () => Step), { Points: [{ ok: false, reason: 'no depth at that pixel' }] });
  const Out3 = await Q.RunClancyQuick('stack the paper ball on the rubix cube', H3.Deps);
  Assert.equal(Out3.Ended, 'error');
  Assert.match(Out3.Summary, /Could not measure the paper ball and the rubix cube 3 times in a row/);
});

Test('no search sweeps: a scan step is never run as an arm route; looked again, then the item ends with the reason (live 2026-12-16 05:17:27)', async () => {
  Assert.equal(Q.SearchStep('scan the desk and surrounding area to locate the paper ball'), true);
  Assert.equal(Q.SearchStep('scan the desk area to locate the paper ball'), true);
  Assert.equal(Q.SearchStep('pick up the paper ball (look for it near the basket or desk area)'), false);
  Assert.equal(Q.SearchStep('wave'), false);
  Assert.match(Q.LookSystemPrompt, /cameras already see the whole workspace: never plan a scan/);
  const Scan = JSON.stringify({ reasoning: 'not visible: scan', previous_gone: null, done: false, step: 'scan the desk and surrounding area to locate the paper ball', targets: [] });
  // Only scans (a route reply would be read as a bad look: none is ever asked for).
  const Replies = Array(40).fill(Scan);
  const H = Harness(Replies, {});
  const Out = await Q.RunClancyQuick('stack the paper ball on the rubix cube', H.Deps);
  Assert.equal(H.Bridge.Calls.filter(C => C.Kind === 'route' && C.Request.waypoints.length > 1).length, 0, 'no sweep sent');
  Assert.equal(Out.Ended, 'error', Out.Summary);
  Assert.match(Out.Summary, /search sweep \(not run: the cameras already see the whole workspace\)/);
  Assert.ok(H.Asked.some(M => /Never scan or search with the arm/.test(JSON.stringify(M))), 'the look is told why');
  Assert.equal(H.Asked.filter(M => /waypoints/i.test(JSON.stringify(M[0]?.content ?? ''))).length, 0, 'no route asked');
});

Test('checkpoint (Aaran 2026-12-16): a checkpoint after the release open splits the route; Qwen is re-asked with fresh frames and the waypoints left, and its continue runs them', async () => {
  Assert.match(Q.RouteSystemPrompt(), /\{"action": "checkpoint"\}.*ALWAYS one right after each release open/);
  const Ball = { ok: true, center_cm: { x: -6.5, y: 30.8, z: 0 }, top_z_cm: 3, support_z_cm: -2.3, size_cm: { width: 5, length: 5.6, height: 5.3 }, yaw_deg: 0, reach: { pan_axis_cm: { x: -13.3, y: 0, z: 4.73 }, distance_cm: 31.5 } };
  const Cube = { ok: true, center_cm: { x: 1.5, y: 31.5, z: 0.5 }, top_z_cm: 3.4, support_z_cm: -2.3, size_cm: { width: 5.7, length: 5.7, height: 5.7 }, yaw_deg: 0, reach: { pan_axis_cm: { x: -13.3, y: 0, z: 4.73 }, distance_cm: 35 } };
  const StackLook = JSON.stringify({ reasoning: 'onto the cube', previous_gone: null, done: false, step: 'put the paper ball on the cube',
    targets: [{ label: 'paper ball', point: [450, 560] }, { label: 'cube', point: [600, 540] }] });
  const Place = JSON.stringify({ reasoning: 'place', waypoints: [{ action: 'open', jaws: 8 }, { x: -6.5, y: 30.8, z: 12, pitch: -50 }, { x: -6.5, y: 30.8, z: 0.4, pitch: -50 },
    { action: 'close', grip: 'normal' }, { x: -6.5, y: 30.8, z: 15, pitch: -50 }, { x: 1.5, y: 31.5, z: 14, pitch: -50 }, { x: 1.5, y: 31.5, z: 6.5, pitch: -50 },
    { action: 'open', jaws: 7 }, { action: 'checkpoint' }, { x: 1.5, y: 31.5, z: 14, pitch: -50 }, { pose: 'ready' }] });
  const Continue = JSON.stringify({ reasoning: 'released on the cube', continue: true });
  // A checkpoint after the lift: Qwen continues; the one after the release open is the app's own (the lift-away).
  const H = Harness([StackLook, Place.replace('{"x":-6.5,"y":30.8,"z":15,"pitch":-50},', '{"x":-6.5,"y":30.8,"z":15,"pitch":-50},{"action":"checkpoint"},'), Continue, Done('stacked')], { Points: [Ball, Cube] });
  const Out = await Q.RunClancyQuick('stack the paper ball on the cube', H.Deps);
  Assert.equal(Out.Ended, 'done', Out.Summary);
  const Sent = H.Bridge.Calls.filter(C => C.Kind === 'route').map(C => C.Request.waypoints);
  Assert.equal(Sent.length, 3, JSON.stringify(Sent));
  Assert.ok(!Sent.flat().some(W => W.action === 'checkpoint'), 'no checkpoint is sent to the bridge');
  Assert.deepEqual(Sent[1].at(-1), { action: 'open', jaws: 7 }, 'the carry part ends at the open');
  Assert.equal(Sent[2].length, 3, 'up, back toward the base, ready');
  Assert.deepEqual(Sent[2][2], { pose: 'ready' });
  // The re-ask at the lift's checkpoint: the route conversation, with the results so far, fresh images and the waypoints left.
  const ReAsk = H.Asked[2].at(-1);
  Assert.ok(Array.isArray(ReAsk.content), 'fresh images attached');
  Assert.match(ReAsk.content[0].text, /CHECKPOINT: the route ran up to its checkpoint\. .*Results: /s);
  Assert.match(ReAsk.content[0].text, /You are HOLDING the paper ball\./);
  Assert.equal(H.Bridge.Calls.filter(C => C.Kind === 'route' && C.Request.waypoints.length === 1 && C.Request.waypoints[0].pose === 'home').length, 0, 'no Home in between');
});

Test('Test Record 4 (2026-12-16 05:45-05:48): a held release gets a checkpoint, the bridge is told it holds, the re-ask checks the wrist for a stuck item', async () => {
  // CheckpointAfterRelease: after a held open at a place (held at the start or after a close), not after the basket drop.
  const Held = [{ x: 7.4, y: 29.12, z: 11.97, pitch: -46.3 }, { x: 7.4, y: 29.12, z: 3.74, pitch: -46.3 }, { action: 'open', jaws: 6 }, { x: 7.4, y: 29.12, z: 11.97, pitch: -46.3 }, { pose: 'ready' }];
  Assert.deepEqual(Q.CheckpointAfterRelease(Held, true), [...Held.slice(0, 3), { action: 'checkpoint' }, ...Held.slice(3)]);
  Assert.deepEqual(Q.CheckpointAfterRelease(Held, false), Held, 'nothing held: an open is no release');
  const Picked = [{ x: 1, y: 30, z: 0, pitch: -60 }, { action: 'close', grip: 'normal' }, ...Held];
  Assert.equal(Q.CheckpointAfterRelease(Picked, false).filter(Q.IsCheckpoint).length, 1, 'after a close in the route');
  const Already = [...Held.slice(0, 3), { action: 'checkpoint' }, ...Held.slice(3)];
  Assert.deepEqual(Q.CheckpointAfterRelease(Already, true), Already, 'one already there: none added');
  const Basket = [{ pose: 'basket' }, { action: 'open', jaws: 6 }, { pose: 'ready' }];
  Assert.deepEqual(Q.CheckpointAfterRelease(Basket, true), Basket, 'the basket drop is unchanged');
  Assert.deepEqual(Q.CheckpointAfterRelease(Held.slice(0, 3), true), Held.slice(0, 3), 'nothing after the open: no checkpoint');
  // The prompt: a place's release opens fully.
  Assert.match(Q.RouteSystemPrompt(), /the release opens the jaws fully, whatever you ask/);
  Assert.doesNotMatch(Q.RouteSystemPrompt(), /just wider than the item/);
  // In the loop: a checkpoint after the lift (the ball held), Qwen's carry without a checkpoint after its open.
  const Ball = { ok: true, center_cm: { x: -6.5, y: 30.8, z: 0 }, top_z_cm: 3, support_z_cm: -2.3, size_cm: { width: 5, length: 5.6, height: 5.3 }, yaw_deg: 0, reach: { pan_axis_cm: { x: -13.3, y: 0, z: 4.73 }, distance_cm: 31.5 } };
  const Cube = { ok: true, center_cm: { x: 1.5, y: 31.5, z: 0.5 }, top_z_cm: 3.4, support_z_cm: -2.3, size_cm: { width: 5.7, length: 5.7, height: 5.7 }, yaw_deg: 0, reach: { pan_axis_cm: { x: -13.3, y: 0, z: 4.73 }, distance_cm: 35 } };
  const StackLook = JSON.stringify({ reasoning: 'onto the cube', previous_gone: null, done: false, step: 'put the paper ball on the cube',
    targets: [{ label: 'paper ball', point: [450, 560] }, { label: 'cube', point: [600, 540] }] });
  const Place = JSON.stringify({ reasoning: 'place', waypoints: [{ action: 'open', jaws: 8 }, { x: -6.5, y: 30.8, z: 12, pitch: -50 }, { x: -6.5, y: 30.8, z: 0.4, pitch: -50 },
    { action: 'close', grip: 'normal' }, { x: -6.5, y: 30.8, z: 15, pitch: -50 }, { action: 'checkpoint' }, { x: 1.5, y: 31.5, z: 14, pitch: -50 }, { x: 1.5, y: 31.5, z: 6.5, pitch: -50 },
    { action: 'open', jaws: 5 }, { x: 1.5, y: 31.5, z: 14, pitch: -50 }, { pose: 'ready' }] });
  const H = Harness([StackLook, Place, Continued, Done('stacked')], { Points: [Ball, Cube] });
  const Out = await Q.RunClancyQuick('stack the paper ball on the cube', H.Deps);
  Assert.equal(Out.Ended, 'done', Out.Summary);
  const Calls = H.Bridge.Calls.filter(C => C.Kind === 'route').map(C => C.Request);
  Assert.equal(Calls.length, 3, JSON.stringify(Calls.map(C => C.waypoints)));
  Assert.deepEqual(Calls.map(C => C.holding), [undefined, true, undefined], 'the carry (no close of its own) is sent as held');
  Assert.deepEqual(Calls[1].waypoints.at(-1), { action: 'open', jaws: 5 }, 'the carry part ends at the release');
  Assert.deepEqual(Calls[2].waypoints.at(-1), { pose: 'ready' });
  // After the release no Qwen re-ask (Test Record 6): the app's lift-away; the next ask is the look.
  Assert.doesNotMatch(JSON.stringify(H.Asked), /still stuck/);
  // The checkpoint after the lift (the ball still held) says nothing about a release.
  Assert.doesNotMatch(H.Asked[2].at(-1).content[0].text, /just opened to release/);
});

Test('Test Record 4 (05:46:22): a continue refused before moving while holding is re-planned as the rest, held, not the whole route', async () => {
  const Ball = { ok: true, center_cm: { x: -6.5, y: 30.8, z: 0 }, top_z_cm: 3, support_z_cm: -2.3, size_cm: { width: 5, length: 5.6, height: 5.3 }, yaw_deg: 0, reach: { pan_axis_cm: { x: -13.3, y: 0, z: 4.73 }, distance_cm: 31.5 } };
  const Cube = { ok: true, center_cm: { x: 1.5, y: 31.5, z: 0.5 }, top_z_cm: 3.4, support_z_cm: -2.3, size_cm: { width: 5.7, length: 5.7, height: 5.7 }, yaw_deg: 0, reach: { pan_axis_cm: { x: -13.3, y: 0, z: 4.73 }, distance_cm: 35 } };
  const StackLook = JSON.stringify({ reasoning: 'onto the cube', previous_gone: null, done: false, step: 'put the paper ball on the cube',
    targets: [{ label: 'paper ball', point: [450, 560] }, { label: 'cube', point: [600, 540] }] });
  const Place = JSON.stringify({ reasoning: 'place', waypoints: [{ action: 'open', jaws: 8 }, { x: -6.5, y: 30.8, z: 12, pitch: -50 }, { x: -6.5, y: 30.8, z: 0.4, pitch: -50 },
    { action: 'close', grip: 'normal' }, { x: -6.5, y: 30.8, z: 15, pitch: -50 }, { action: 'checkpoint' }, { x: 1.5, y: 31.5, z: 14, pitch: -60 }, { x: 1.5, y: 31.5, z: 6.5, pitch: -60 },
    { action: 'open', jaws: 5 }, { action: 'checkpoint' }, { x: 1.5, y: 31.5, z: 14, pitch: -60 }, { pose: 'ready' }] });
  const Rest = JSON.stringify({ reasoning: 'pitch -45', waypoints: [{ x: 1.5, y: 31.5, z: 14, pitch: -45 }, { x: 1.5, y: 31.5, z: 6.5, pitch: -45 }, { action: 'open', jaws: 5 }, { action: 'checkpoint' },
    { x: 1.5, y: 31.5, z: 14, pitch: -45 }, { pose: 'ready' }] });
  const Refused = { ok: false, refused: { index: 0, reason: 'waypoint 0: IK target is unreachable at this wrist angle; wrist -45.1 deg reaches this point' }, results: [] };
  const Ok = { ok: true, results: [{ index: 0, reached: true }], warnings: [] };
  const H = Harness([StackLook, Place, Continued, Rest, Continued, Done('stacked')], { Points: [Ball, Cube], Routes: [Ok, Refused, Ok, Ok] });
  const Out = await Q.RunClancyQuick('stack the paper ball on the cube', H.Deps);
  Assert.equal(Out.Ended, 'done', Out.Summary);
  const ReAsk = H.Asked[3].at(-1).content;
  Assert.equal(typeof ReAsk, 'string');
  Assert.match(ReAsk, /^You are HOLDING the paper ball; the arm stopped at waypoint 0: waypoint 0: IK target is unreachable/);
  Assert.match(ReAsk, /Write the REST from where the arm is now/);
  Assert.doesNotMatch(ReAsk, /holding nothing|WHOLE route/);
  const Calls = H.Bridge.Calls.filter(C => C.Kind === 'route').map(C => C.Request);
  Assert.equal(Calls.length, 4);
  Assert.deepEqual(Calls.map(C => C.holding), [undefined, true, true, undefined], 'the refused continue and the rest are sent as held');
  Assert.ok(!Calls[2].waypoints.some(W => 'x' in W && W.x < 0), 'no way back to the pick spot');
});

// ---------- Test Record 6 (2026-12-16 06:23:07-06:24:22): after the release, and the place centring ----------
const R6Ball = { ok: true, center_cm: { x: -5.98, y: 31.17, z: -0.42 }, top_z_cm: 2.44, support_z_cm: -3.27, size_cm: { width: 3.91, length: 4.25, height: 5.71 }, yaw_deg: -75,
  reach: { pan_axis_cm: { x: -13.3, y: 0, z: 4.73 }, distance_cm: 32.02 } };
const R6Cube = { ok: true, center_cm: { x: 7.46, y: 29.09, z: 0.24 }, top_z_cm: 3.72, support_z_cm: -3.24, size_cm: { width: 6.12, length: 6.49, height: 6.96 }, yaw_deg: -89.8,
  reach: { pan_axis_cm: { x: -13.3, y: 0, z: 4.73 }, distance_cm: 35.74 } };
const R6Look = JSON.stringify({ reasoning: 'onto the cube', previous_gone: null, done: false, step: "pick up the paper ball and place it on top of the Rubik's cube",
  targets: [{ label: 'paper ball', point: [516, 540] }, { label: "Rubik's cube", point: [388, 575] }] });
// Qwen's route 1 as logged: a checkpoint after the lift and after the release.
const R6Route = JSON.stringify({ reasoning: 'pick and place', waypoints: [{ pose: 'ready' }, { x: -5.98, y: 31.17, z: 12.44, pitch: -53.9, jaws: 6 }, { x: -5.98, y: 31.17, z: -0.42, pitch: -53.9 },
  { action: 'close', grip: 'normal' }, { x: -5.98, y: 31.17, z: 12.44, pitch: -53.9 }, { action: 'checkpoint' }, { x: 7.46, y: 29.09, z: 12.44, pitch: -53.9 },
  { x: 7.46, y: 29.09, z: 3.72, pitch: -53.9 }, { action: 'open', jaws: 6 }, { x: 7.46, y: 29.09, z: 12.44, pitch: -53.9 }, { action: 'checkpoint' }, { pose: 'ready' }] });
const R6Pick = { ok: true, warnings: [], results: [{ index: 0, reached: true, joints_deg: { gripper: 4.04 } }, { index: 1, reached: true, joints_deg: { gripper: 48.34 } },
  { index: 2, reached: true, joints_deg: { gripper: 47.9 } }, { index: 3, reached: true, jaws_cm: 2.3, jaws_empty: false, joints_deg: { gripper: 4.66 } }, { index: 4, reached: true, joints_deg: { gripper: 5.1 } }] };
// The carry part: over the cube, down, the open; the gripper reading at the open (OPENED: 89.3 deg as logged; STUCK: 9 deg).
const R6Carry = (OpenDeg) => ({ ok: true, warnings: [], results: [{ index: 0, reached: true, joints_deg: { gripper: 5.1 } }, { index: 1, reached: true, joints_deg: { gripper: 5.1 } },
  { index: 2, reached: true, joints_deg: { gripper: OpenDeg } }] });
const R6Ok = { ok: true, warnings: [], results: [{ index: 0, reached: true }, { index: 1, reached: true }] };

Test('Test Record 6 (1): the jaws read open after the release: the app lifts straight up (same x, y, pitch_auto) then ready; no stuck question, no shake, no Qwen route', async () => {
  const H = Harness([R6Look, R6Route, Continued, Done('stacked')], { Points: [R6Ball, R6Cube], Routes: [R6Pick, R6Carry(89.3), R6Ok] });
  const Out = await Q.RunClancyQuick("stack the paper ball on the rubix cube", H.Deps);
  Assert.equal(Out.Ended, 'done', Out.Summary);
  const Calls = H.Bridge.Calls.filter(C => C.Kind === 'route').map(C => C.Request);
  Assert.equal(Calls.length, 3, JSON.stringify(Calls.map(C => C.waypoints)));
  const Release = Calls[1].waypoints.filter(W => 'x' in W).at(-1);
  Assert.deepEqual(Calls[1].waypoints.at(-1), { action: 'open', jaws: 6 });
  const After = Calls[2].waypoints;
  Assert.equal(After.length, 3, JSON.stringify(After));
  Assert.deepEqual([After[0].x, After[0].y, After[0].pitch, After[0].pitch_auto], [Release.x, Release.y, Release.pitch, true], 'straight up over the release point');
  // Up past the ball's top: its height 5.71 less the tool's 2.85 over its bottom, + LiftClearCm (4, stack run 2026-12-17); at least 5.
  Assert.equal(Q.AfterReleaseRules.LiftClearCm, 4);
  Assert.ok(Math.abs(After[0].z - Release.z - Math.max(5, 5.71 - 2.85 + 4)) < 0.011, `${After[0].z} vs ${Release.z}`);
  // Then back toward the base at that height (stack run 2026-12-17), then ready.
  Assert.equal(After[1].z, After[0].z);
  Assert.deepEqual(After[2], { pose: 'ready' });
  Assert.ok(!After.some(W => W.action === 'open' || W.action === 'close'), 'no jaw action of its own');
  Assert.equal(Calls[2].holding, undefined, 'nothing held any more');
  Assert.equal(Calls[2].released, true, 'the bridge closes the jaws on the way to ready, not at Home');
  // The asks: look, route, the lift's checkpoint (continue), then straight to the next look: nothing about a stuck item.
  Assert.equal(H.Asked.length, 4);
  Assert.doesNotMatch(JSON.stringify(H.Asked), /still stuck|shake/);
  Assert.match(JSON.stringify(H.Asked[3][1]), /Previous attempt: the paper ball \(route finished/);
  Assert.ok(H.Events.some(E => E.Kind === 'placed' && /after the release \(jaws released\): straight up/.test(E.Note)));
});

Test('Test Record 6 (1b): the jaws did not open: the head image decides; on the cube: lift away; not on it: shake clear, away from the cube, never toward it', async () => {
  const OnCube = JSON.stringify({ reasoning: 'on the cube', on_destination: true });
  const OffCube = JSON.stringify({ reasoning: 'still in the jaws', on_destination: false });
  for (const [Reply, Shake] of [[OnCube, false], [OffCube, true]]) {
    const H = Harness([R6Look, R6Route, Continued, Reply, Done('stacked')], { Points: [R6Ball, R6Cube], Routes: [R6Pick, R6Carry(9), R6Ok] });
    const Out = await Q.RunClancyQuick("stack the paper ball on the rubix cube", H.Deps);
    Assert.equal(Out.Ended, 'done', Out.Summary);
    // The question is about image 1 (the head camera) and the destination, with the head frame only.
    const Asked = H.Asked[3];
    Assert.match(Asked[0].content, /image 1 \(the head camera\)/);
    Assert.match(Asked[1].content[0].text, /Is the paper ball on the Rubik's cube\?/);
    const Calls = H.Bridge.Calls.filter(C => C.Kind === 'route').map(C => C.Request.waypoints);
    const Release = Calls[1].filter(W => 'x' in W).at(-1);
    const After = Calls[2];
    if (!Shake) { Assert.equal(After.length, 3); Assert.equal(After[0].x, Release.x); continue; }
    Assert.deepEqual(After[0], { action: 'open', jaws: 10 }, 'opens fully first');
    Assert.deepEqual([After[1].x, After[1].y], [Release.x, Release.y], 'then straight up');
    Assert.ok(After[1].z > Release.z);
    const Moves = After.filter(W => 'x' in W);
    const FromCube = W => Math.hypot(W.x - R6Cube.center_cm.x, W.y - R6Cube.center_cm.y);
    for (const W of Moves) { Assert.ok(W.z >= After[1].z, 'never lower than the lift'); Assert.ok(FromCube(W) >= FromCube(Release) - 1e-9, `toward the cube: ${JSON.stringify(W)}`); }
    Assert.ok(Moves.slice(1).every(W => FromCube(W) > FromCube(Release) + 1.5), `the shake is clear of the stack: ${JSON.stringify(Release)} ${JSON.stringify(Moves)}`);
    // The release itself: the jaw midpoint + squash (1.15 + squash) from the cube centre, placed again from the close's gap at the continue.
    Assert.ok(Math.abs(FromCube(Release) - (1.15 + Q.HeldSquashCm)) < 0.02, `${FromCube(Release)}`);
    Assert.deepEqual(After.at(-1), { pose: 'ready' });
  }
});

Test('Test Record 6 (2): after a release nothing grasps again at the old coordinates: a refused lift-away or a stop after the open ends the item; the next look measures afresh', async () => {
  const Refused = { ok: false, refused: { index: 0, reason: 'waypoint 0: IK target is unreachable at this wrist angle; no reachable wrist angle was found near it' }, results: [] };
  const Moved = { ...R6Ball, center_cm: { x: -4.1, y: 27.2, z: -0.5 } };
  const NextLook = JSON.stringify({ reasoning: 'the ball fell beside the cube', previous_gone: false, done: false, step: "pick up the paper ball and place it on top of the Rubik's cube",
    targets: [{ label: 'paper ball', point: [520, 600] }, { label: "Rubik's cube", point: [388, 575] }] });
  const H = Harness([R6Look, R6Route, Continued, NextLook, NextLook, Done('gave up')], { Points: [R6Ball, R6Cube, Moved, R6Cube], Routes: [R6Pick, R6Carry(89.3), Refused, R6Ok, R6Ok] });
  const Out = await Q.RunClancyQuick("stack the paper ball on the rubix cube", H.Deps);
  const Calls = H.Bridge.Calls.filter(C => C.Kind === 'route').map(C => C.Request.waypoints);
  // Nothing after the refused lift-away grasps at the old desk spot (-5.98, 31.17) or the old nudged pick (-3.03, 30.48).
  const Later = Calls.slice(3).flat();
  Assert.ok(!Later.some(W => 'x' in W && Math.hypot(W.x - -5.98, W.y - 31.17) < 3.5), JSON.stringify(Later));
  // No route re-plan after the release: the asks after the route are the lift's checkpoint and then looks (no WHOLE route).
  Assert.doesNotMatch(JSON.stringify(H.Asked), /WHOLE route|holding nothing/);
  Assert.ok(H.Bridge.Calls.filter(C => C.Kind === 'point').length >= 3, 'measured afresh');
  Assert.ok(['done', 'error', 'item_limit'].includes(Out.Ended), Out.Summary);
  // A route stopped AFTER its release open (the lift not finished) ends the item too: no re-plan.
  const Whole = [{ x: 7.46, y: 29.09, z: 7.37, pitch: -45 }, { action: 'open', jaws: 6 }, { x: 7.46, y: 29.09, z: 12.44, pitch: -45 }];
  Assert.equal(Q.ReleaseAtEnd(Whole, true), -1, 'not a part that ends at its release');
  Assert.equal(Q.ReleaseAtEnd(Whole.slice(0, 2), true), 1);
  Assert.equal(Q.ReleaseAtEnd(Whole.slice(0, 2), false), -1, 'nothing held: no release');
  Assert.equal(Q.ReleaseAtEnd([{ pose: 'basket' }, { action: 'open', jaws: 6 }], true), -1, 'the basket drop is not a place');
});

Test('Test Record 6 (3): the held centre is the closed jaws\' midpoint plus the squash offset: a wide item lands farther from the pad than a narrow one, both on the destination centre', () => {
  const Pan = { x: -13.3, y: 0 };
  const Way = JSON.parse(R6Route).waypoints;
  const Nudged = Q.PlaceFixedFinger(Way, R6Ball).Waypoints;
  // TR6: the nudge put the pad 3.03 cm from the ball centre; the jaws closed to 2.30 cm.
  const Grasp = Nudged[2];
  Assert.ok(Math.abs(Math.hypot(Grasp.x - -5.98, Grasp.y - 31.17) - 3.03) < 0.02);
  const Narrow = Q.HeldAlong(Nudged, R6Ball, false, 2.3), Wide = Q.HeldAlong(Nudged, R6Ball, false, 4.0);
  Assert.ok(Math.abs(Narrow.Along - (1.15 + Q.HeldSquashCm)) < 1e-9, `${Narrow.Along}`);
  Assert.ok(Math.abs(Wide.Along - Math.min(3.03, 2 + Q.HeldSquashCm)) < 0.01, `${Wide.Along}`);
  Assert.ok(Wide.Along > Narrow.Along);
  // Never farther from the pad than the ball was at the pick (3.03 cm).
  Assert.ok(Q.HeldAlong(Nudged, R6Ball, false, 9).Along <= 3.04);
  // At the cube: the tool goes Along back from the centre on the closing axis there, so the ball's centre lands on it.
  const Flipped = Q.RollTurned() !== Narrow.Flipped;
  for (const G of [Narrow, Wide]) {
    const O = Q.DestOffset(R6Cube, G.Along, G.Flipped);
    const Tool = { x: 7.46 + O.Dx, y: 29.09 + O.Dy };
    const U = Q.ClosingAxis(R6Cube.center_cm, Pan, Flipped);
    const Lands = { x: Tool.x + U.x * G.Along, y: Tool.y + U.y * G.Along };
    Assert.ok(Math.hypot(Lands.x - 7.46, Lands.y - 29.09) < 1e-6);
    Assert.ok(Math.abs(Math.hypot(O.Dx, O.Dy) - G.Along) < 1e-9);
  }
  // TR6's release went 1.15 cm from the cube centre (half the gap); now 1.15 + squash, the same direction.
  const Was = Q.DestOffset(R6Cube, 1.15, Narrow.Flipped), Now = Q.DestOffset(R6Cube, Narrow.Along, Narrow.Flipped);
  Assert.ok(Math.abs(Was.Dx - 0.94) < 0.01 && Math.abs(Was.Dy + 0.67) < 0.01, JSON.stringify(Was));
  Assert.ok(Now.Dx / Was.Dx > 1.5 && Math.sign(Now.Dy) === Math.sign(Was.Dy));
  // Gripper readings: open by 20 deg or more since the part began = released; less = held; none = unknown.
  const Part = [{ x: 8.4, y: 28.42, z: 12.44, pitch: -45 }, { x: 8.4, y: 28.42, z: 7.37, pitch: -45 }, { action: 'open', jaws: 6 }];
  Assert.equal(Q.ReleaseData(Part, R6Carry(89.3), 2), 'released');
  Assert.equal(Q.ReleaseData(Part, R6Carry(9), 2), 'held');
  Assert.equal(Q.ReleaseData(Part, { ok: true, results: [{ index: 2, reached: true }] }, 2), 'unknown');
});

// ---------- stack run 2026-12-17 15:37:28-15:38:29 UTC (main's run report; no Test Record) ----------
// Aaran ~15:38 UTC: "It didn't reach high enough. It reached up, and then after that, when it was returning home, it still
// collided. Also, when it got home, it closed the gripper, and then that ended up clipping on the basket rim."
const S7Ball = { ok: true, center_cm: { x: -6.79, y: 30.05, z: -1.11 }, top_z_cm: 1.23, support_z_cm: -3.45, size_cm: { width: 4.27, length: 4.49, height: 4.68 }, yaw_deg: 89.9,
  reach: { frame: 'display', pan_axis_cm: { x: -13.3, y: 0, z: 4.73 }, distance_cm: 30.75, grasp: { z: 0.06, steepest_pitch: -78 }, lift: { z: 11.23, steepest_pitch: -60 } } };
const S7Cube = { ok: true, center_cm: { x: 6.28, y: 28.85, z: 0.3 }, top_z_cm: 3.77, support_z_cm: -3.16, size_cm: { width: 6.14, length: 6.31, height: 6.94 }, yaw_deg: -89.9,
  reach: { frame: 'display', pan_axis_cm: { x: -13.3, y: 0, z: 4.73 }, distance_cm: 34.87, grasp: { z: 2.04, steepest_pitch: -63.2 }, lift: { z: 13.77, steepest_pitch: -45 } } };
const S7Look = JSON.stringify({ reasoning: 'onto the cube', previous_gone: null, done: false, step: "pick up the paper ball and put it on the Rubik's cube",
  targets: [{ label: 'paper ball', point: [535, 547] }, { label: "Rubik's cube", point: [398, 575] }] });
// Qwen's plan 3 as logged (15:37:48).
const S7Route = JSON.stringify({ reasoning: 'pick and place', waypoints: [{ x: -6.79, y: 30.05, z: 11.23, pitch: -59.5, jaws: 6 }, { x: -6.79, y: 30.05, z: -1.11, pitch: -59.5 },
  { action: 'close', grip: 'normal' }, { x: -6.79, y: 30.05, z: 11.23, pitch: -59.5 }, { x: 6.28, y: 28.85, z: 11.23, pitch: -49.5 }, { x: 6.28, y: 28.85, z: 3.77, pitch: -49.5 },
  { action: 'open', jaws: 6 }, { x: 6.28, y: 28.85, z: 11.23, pitch: -49.5 }, { pose: 'ready' }] });
// The part's run as logged (15:38:06): the gripper readings at each waypoint, the close at 1.61 cm, the open at 89.65 deg.
const S7Part = { ok: true, warnings: [], results: [45.09, 44.65, -2.11, -7.56, -7.56, -7.56, 89.65].map((G, I) => ({ index: I, reached: true, joints_deg: { gripper: G },
  ...(I === 2 ? { jaws_cm: 1.61, jaws_empty: false } : {}) })) };

Test('stack run 2026-12-17 (1): after the release: up over the stack by 4 cm, back toward the base past the cube\'s near edge, then ready, sent "released"', async () => {
  const H = Harness([S7Look, S7Route, Done('stacked')], { Points: [S7Ball, S7Cube], Routes: [S7Part, R6Ok] });
  const Out = await Q.RunClancyQuick("stack the paper ball on the rubix cube", H.Deps);
  Assert.equal(Out.Ended, 'done', Out.Summary);
  const Calls = H.Bridge.Calls.filter(C => C.Kind === 'route').map(C => C.Request);
  Assert.equal(Calls.length, 2, JSON.stringify(Calls.map(C => C.waypoints)));
  const Release = Calls[0].waypoints.filter(W => 'x' in W).at(-1);
  // As run live: the release at (8.4, 27.41, 6.91).
  Assert.ok(Math.abs(Release.x - 8.4) < 0.02 && Math.abs(Release.y - 27.41) < 0.02 && Math.abs(Release.z - 6.91) < 0.02, JSON.stringify(Release));
  const [Up, Back, Ready] = Calls[1].waypoints;
  // Up: the ball's 4.68 less the tool's 2.34 over its bottom (grasp -1.11, bottom -3.45), + 4: 6.34 (was max(5, 4.34) = 5:
  // tool z 11.91, 3.46 cm over the ball's top on the cube).
  Assert.equal(Up.z, 13.25);
  Assert.ok(Up.z - (S7Cube.top_z_cm + S7Ball.size_cm.height) >= 4.8, 'the tool 4.8 cm or more over the stack top (cube top + ball)');
  Assert.deepEqual([Up.x, Up.y, Up.pitch_auto], [Release.x, Release.y, true]);
  // Back: at the same height, toward the pan axis, its distance from the cube centre along that way past the cube's half
  // span (6.31 / 2) + 2: ready's flight no longer starts over the stack (live: it dipped 3.9 cm there).
  Assert.equal(Back.z, Up.z);
  const Pan = S7Cube.reach.pan_axis_cm, Dx = Pan.x - Release.x, Dy = Pan.y - Release.y, L = Math.hypot(Dx, Dy);
  const Past = ((Back.x - S7Cube.center_cm.x) * Dx + (Back.y - S7Cube.center_cm.y) * Dy) / L;
  Assert.ok(Past >= 6.31 / 2 + 2 - 0.02, `${Past}`);
  Assert.ok(Math.abs(Math.hypot(Back.x - Release.x, Back.y - Release.y) - Q.RetreatCm(Release, S7Cube, S7Ball, Pan)) < 0.02);
  Assert.ok(Math.abs(((Back.x - Release.x) * Dy - (Back.y - Release.y) * Dx) / L) < 0.02, 'straight toward the pan axis');
  Assert.deepEqual(Ready, { pose: 'ready' });
  Assert.equal(Calls[1].released, true, 'the jaws close on the way to ready, not at Home over the basket rim');
  Assert.ok(H.Events.some(E => E.Kind === 'placed' && /straight up 6\.34 cm, back \d+\.\d\d cm toward the base, ready/.test(E.Note)));
});

Test('stack run 2026-12-17 (2): a refused back-off falls back to straight up and ready (nothing moved), never staying over the stack', async () => {
  const Refused = { ok: false, refused: { index: 1, reason: 'waypoint 1: IK target is unreachable at this wrist angle; no reachable wrist angle was found near it' }, results: [] };
  const H = Harness([S7Look, S7Route, Done('stacked')], { Points: [S7Ball, S7Cube], Routes: [S7Part, Refused, R6Ok] });
  const Out = await Q.RunClancyQuick("stack the paper ball on the rubix cube", H.Deps);
  Assert.equal(Out.Ended, 'done', Out.Summary);
  const Calls = H.Bridge.Calls.filter(C => C.Kind === 'route').map(C => C.Request);
  Assert.equal(Calls[1].waypoints.length, 3);
  Assert.deepEqual(Calls[2].waypoints, [Calls[1].waypoints[0], { pose: 'ready' }], 'the same lift, then ready');
  Assert.equal(Calls[2].released, true);
  Assert.ok(H.Events.some(E => E.Kind === 'placed' && /the back-off was refused/.test(E.Note)));
  // RetreatCm: at least AwayCm; a stack behind the tool (farther from the base) needs less.
  Assert.equal(Q.RetreatCm({ x: 0, y: 40 }, null, null, { x: 0, y: 0 }), Q.AfterReleaseRules.AwayCm);
  Assert.equal(Q.RetreatCm({ x: 0, y: 30 }, { ...S7Cube, center_cm: { x: 0, y: 28, z: 0 } }, null, { x: 0, y: 0 }), Math.round((2 + 6.31 / 2 + 2) * 100) / 100);
});

// ---------- stack runs 2026-12-17 19:46:26-19:48:07 and 19:48:55-19:50:02 UTC (main's run reports) ----------
// 9 refusals in 4 items, all "unreachable at this wrist angle" at hovers, lifts, carries and a release; the 19:49:15 item
// ended "failed" on its 4th. Run 10 item 2's plan 1 as placed (19:49:22.862): its hover refused at -64.5 ("wrist -46.5 deg
// reaches this point").
const R10Placed = [{ x: -3.96, y: 33.46, z: 13.01, pitch: -64.5, jaws: 5.81 }, { x: -3.96, y: 33.46, z: 0.03, pitch: -64.5 }, { action: 'close', grip: 'normal' },
  { x: -3.96, y: 33.46, z: 13.01, pitch: -64.5 }, { x: 8.83, y: 27.64, z: 13.01, pitch: -64.5 }, { x: 8.83, y: 27.64, z: 7.6, pitch: -64.5 }, { action: 'open', jaws: 6 }];

Test('stack runs 2026-12-17 19:46-19:50 (1): every move but the grasp goes pitch_auto (the bridge takes the nearest pitch that reaches); the grasp keeps its pitch', () => {
  const Out = Q.TravelPitchAuto(R10Placed);
  Assert.equal(Out.length, R10Placed.length);
  Assert.deepEqual(Out.map(W => ('x' in W ? W.pitch_auto === true : null)), [true, false, null, true, true, true, null]);
  Assert.deepEqual(Out[1], R10Placed[1], 'the grasp exactly as placed');
  Assert.deepEqual(Out.map(W => ('x' in W ? [W.x, W.y, W.z, W.pitch] : W)), R10Placed.map(W => ('x' in W ? [W.x, W.y, W.z, W.pitch] : W)), 'nothing else changed');
  // A close straight after an action (a jaw open) still finds its grasp move; a close with no move before it has none.
  Assert.equal(Q.TravelPitchAuto([R10Placed[0], { action: 'open', jaws: 6 }, { action: 'close', grip: 'normal' }])[0].pitch_auto, undefined);
  Assert.deepEqual(Q.TravelPitchAuto([{ action: 'close', grip: 'gentle' }, { pose: 'ready' }]), [{ action: 'close', grip: 'gentle' }, { pose: 'ready' }]);
  // A pose between the move and the close: that move is no grasp.
  Assert.equal(Q.TravelPitchAuto([R10Placed[0], { pose: 'ready' }, { action: 'close', grip: 'normal' }])[0].pitch_auto, true);
});

Test('stack runs 2026-12-17 19:46-19:50 (2): the route sent to the bridge has the travel moves pitch_auto, and the after-release route (and its fallback) runs at AfterReleaseRules.SpeedPercent', async () => {
  const H = Harness([S7Look, S7Route, Done('stacked')], { Points: [S7Ball, S7Cube], Routes: [S7Part, R6Ok] });
  const Out = await Q.RunClancyQuick("stack the paper ball on the rubix cube", H.Deps);
  Assert.equal(Out.Ended, 'done', Out.Summary);
  const Calls = H.Bridge.Calls.filter(C => C.Kind === 'route').map(C => C.Request);
  const Moves = Calls[0].waypoints.map((W, I) => [W, I]).filter(([W]) => 'x' in W);
  const Close = Calls[0].waypoints.findIndex(W => 'action' in W && W.action === 'close');
  for (const [W, I] of Moves) Assert.equal(W.pitch_auto === true, I !== Close - 1, `waypoint ${I}`);
  Assert.equal(Calls[0].speed_percent, undefined, 'the pick and place at the full speed');
  Assert.equal(Q.AfterReleaseRules.SpeedPercent, 40);
  Assert.equal(Calls[1].speed_percent, 40);
  Assert.equal(Calls[1].released, true);
  // The refused back-off's fallback too.
  const Refused = { ok: false, refused: { index: 1, reason: 'waypoint 1: IK target is unreachable at this wrist angle' }, results: [] };
  const H2 = Harness([S7Look, S7Route, Done('stacked')], { Points: [S7Ball, S7Cube], Routes: [S7Part, Refused, R6Ok] });
  await Q.RunClancyQuick("stack the paper ball on the rubix cube", H2.Deps);
  const Calls2 = H2.Bridge.Calls.filter(C => C.Kind === 'route').map(C => C.Request);
  Assert.deepEqual([Calls2[1].speed_percent, Calls2[2].speed_percent], [40, 40]);
});
