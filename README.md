# Clancy

Control stack for a 6-joint **SO-101 / LeRobot SO-100** robotic arm. A browser UI
drives the arm either by hand (per-joint sliders, XYZ target) or by chatting with
a local AI model that plans the arm's moves.

> **Safety warning:** In the default mode (Base Clancy), the AI moves the arm on its own, without waiting for approval. Collision and contact checks at most warn about or score the risk of a move, and most do not block it, so the arm can hit its basket, its body, the other arm, or you. Some collision and contact tests currently fail. Keep people clear, start at low speed, and stay within reach of the emergency stop.


## Clancy picking things up

Clancy is the white robot in the grey hoodie. Click a picture to open its video (real time, no sound).

[![Clancy closes its gripper on a yellow tape measure and lifts it off the table](docs/media/grabs/clancy-grabs-tape-measure-preview.gif)](docs/media/grabs/clancy-grabs-tape-measure.mp4)

Clancy picks a tape measure up off the table and holds it in front of its chest (21 s).

| A puzzle cube (video, 29 s) | Holding the tape measure |
| --- | --- |
| [![Clancy holds a puzzle cube in its gripper](docs/media/grabs/clancy-holding-puzzle-cube.jpg)](docs/media/grabs/clancy-grabs-puzzle-cube.mp4) | ![Clancy holding the tape measure in front of its hoodie](docs/media/grabs/clancy-holding-tape-measure.jpg) |

Footage: Julia Fedorin (the two videos above and their pictures)

## Clearing a desk

Both clips are from Clancy's own camera, shortened and played at 4x speed.

| Candy wrapper into the basket | Crumpled paper into the basket |
| --- | --- |
| ![Clancy picks up a red candy wrapper and drops it in its basket](docs/media/tasks/wrapper-into-basket-4x.gif) | ![Clancy picks up crumpled paper and drops it in its basket](docs/media/tasks/paper-into-basket-4x.gif) |
| Cut together from two recordings. | The $20 bill and the snack bar stay on the desk. |

## How it sees

An Orbbec Gemini 335L depth camera on the mast gives a color picture plus the distance to the surfaces in it.

![Depth colors over a desk, with the positions of a keyboard, phone, pill bottle and gripper](docs/media/vision/depth-map-of-desk.jpg)

The AI model boxes the objects in the picture, and the bridge turns the depth inside each box into a position and size. Below is one measured desk as a point cloud, with a 3D model of Clancy beside it. Click it to see the model replay a recorded grab (13 s).

[![Point cloud of a desk with labelled boxes around the measured objects and a model of Clancy beside it](docs/media/vision/point-cloud-with-measured-objects.jpg)](docs/media/vision/grab-replayed-in-point-cloud.mp4)

## How it moves

The AI model replies with a target for the gripper, and inverse kinematics works out the joint angles that reach it. These two show the same target: X 34, Y 22, Z 9 cm, wrist pitch -30 degrees.

| The AI's reply | Inverse kinematics |
| --- | --- |
| ![Terminal drawing with a JSON reply that gives a target position for the arm](docs/media/motion/qwen-reply-to-arm-target.gif) | ![3D model of the arm moving its gripper to the typed target](docs/media/motion/inverse-kinematics-target.gif) |
| A drawn terminal, not a screen recording. The JSON is a real reply from `qwen3.8:27b`, run locally on a shortened version of the app's prompt, with one repeated field left out. | An animation that uses the web app's own kinematics code and Target panel. |

Manual mode in the web app shows the arm's joints, gripper position and target. Here it is replaying recorded poses, with no arm connected.

![Web app with a 3D view of Clancy, six joint sliders, the current position and the target](docs/media/motion/web-app-manual-mode.jpg)

## The hardware

| Clancy raising an arm | The CAD model |
| --- | --- |
| ![Clancy raising one arm and opening its soft gripper](docs/media/hardware/clancy-waving.gif) | ![Turntable of the CAD model: cart, mast, camera and two arms](docs/media/hardware/clancy-cad-turntable.gif) |

<img src="docs/media/hardware/clancy-arm-and-camera-mast.jpg" width="440" alt="The arm and the depth camera on its printed mast">

An earlier build, with tape on the original SO-101 jaws.

The soft gripper has flexible TPU fingers on PLA sockets and opens to 110 mm between the fingertips. `Cad/PrepareSoftGripper.py` builds its parts, and a simple beam model (`Cad/SoftFingerFrame.py`) helped choose the thickness of the finger walls.

| Soft gripper CAD | Beam model of one finger gripping 50, 100 and 10 mm objects |
| --- | --- |
| ![CAD render of the soft gripper, open](docs/media/hardware/soft-gripper-cad.jpg) | ![Three plots of a finger bending around round objects](docs/media/hardware/soft-finger-load-model.jpg) |

![Stock SO-101 gripper, the larger gripper, and the two overlaid](docs/media/hardware/large-gripper-vs-stock.jpg)

An earlier design with larger, stiff jaws: the stock SO-101 gripper (left), the larger one (middle), and both overlaid (right).

The arms are based on [SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100) by TheRobotStudio, and the cart, mast and camera head on [XLeRobot](https://github.com/Vector-Wangel/XLeRobot) by Vector-Wangel. Both are Apache 2.0 (see [NOTICE](NOTICE)).

## About this public repository

Clancy is a whole XLeRobot: an SO-101 arm on a cart with an Orbbec depth camera, driven by a local Ollama vision model
through the web app and the Python bridge below. This repository is code only, apart from the
pictures and clips in `docs/media`. Other images, recorded and measured data
(camera calibration, servo backups, recorded poses and replay fixtures) and the generated display meshes are left out.
The collision surfaces and a home pose are included, so the app builds and the bridge starts from a fresh clone. Before
using it on your own arm:

1. **Set your own Home.** `back end/home_preset.json` is the home pose of the arm this was built on, in raw servo
   steps. It is not a pose for your arm: put your arm in its home pose and press **Set Home** (which rewrites the file)
   before you ever press **Home**.
2. **Calibrate your camera** (`back end/camera_calibration.json`) with the app's calibration.
3. **Rebuild the display meshes** for the 3D view with the scripts in `Cad/` (see `Cad/ReadMe.md`), from the
   repository root: `pip install -r Cad/Requirements.txt`, then `python Cad/FetchSources.py` (downloads the pinned
   SO-ARM100 files to `~/Downloads/SO101Cad`), `python Cad/PrepareGuiAssets.py` (`SO101Parts.glb`), and with a clone of
   [Vector-Wangel/XLeRobot](https://github.com/Vector-Wangel/XLeRobot) at `../Clancy Misc/XLeRobot-main`,
   `python Cad/PrepareXLeRobotAssets.py` (`XLeRobotBody.glb`).

The replay tests that read recorded frames (`back end/TestFixtures/`, `back end/captures/`) report them missing.

---

## What's here

```
SO101-Inverse-Kinematics-GUI/
├── RunAllTests.py            every test suite, offline, one command (see Testing)
├── AI Controlled WebApp/     ← the app you actually run (React + Vite)
│   ├── src/App.tsx            UI, AI conversation loop, bridge connection
│   ├── src/components/        ArmCanvas (3D view), ServoPanel (sliders)
│   ├── src/lib/robotModel.ts  browser-side kinematics + frame conversions
│   ├── scripts/run-app.ps1    one-command launcher (bridge + web app)
│   ├── UiTestLib.mjs          the browser suites' own test server (5191-5199) and firewall
│   └── docs/HOW_IT_WORKS.txt  the deep, top-to-bottom walkthrough
│
└── back end/                 ← Python, talks to the hardware
    ├── bridge_server.py       FastAPI + WebSocket bridge (port 8000)
    ├── feetech_simple.py      Feetech STS3215 serial driver
    ├── ArmPorts.py            which serial port is which arm, by USB serial (Arms.json)
    ├── SurveyArm.py           read-only survey of the second arm's servo bus
    ├── Arms/left/             the second arm's own Home, limits and zero pose (once saved)
    ├── TwoArmMotion.py        both arms moving at once: routes' swept volumes certified apart, the timeline
    ├── BottleDemo.py          the two-arm bottle demo's plan: where the bottle goes, every pose of both arms
    ├── BottleDemoRun.py       runs that plan through the bridge's checked moves (Motion, Open the bottle)
    ├── MountCalibration.py    the left arm's mount from touches (Settings, Left arm setup; the demo needs it)
    ├── RecordedAlignment.py   tests only: replays judged on the CAD alignment they were recorded with
    ├── arm_geometry.py        forward kinematics + IK entry point
    ├── CadKinematics.py       CAD-based FK and exact position/pitch IK
    ├── BasketCollision.py     cart, mast, body and rearward checks; route planner
    ├── RouteCheckPool.py      the route's collision checks in worker processes, side by side
    ├── calibration.py         camera pixel → table plane mapping
    ├── OrbbecCamera.py        Orbbec Gemini 335L service: color + aligned depth
    ├── DepthGeometry.py       depth → 3D objects, depth-aware camera pose fit
    ├── object_locator.py      VLM object grounding via Ollama
    ├── OllamaOptions.json     num_ctx / num_batch / keep_alive every Ollama call shares
    ├── MotorProtection.md     what trips servo protection, and the grasp hold
    ├── SessionRecorder.py     session video while an AI task runs (its own process, port 8002)
    ├── CaptureState.py        beside each captures/<date>/*_<kind>.jpg, a .json: every arm's joints and tool point then
    ├── DiskSpace.py           warns (GET /health "disk", the log) when the drive runs low; deletes nothing
    ├── Prune.py               the only deleter, by hand: old video, dataset episodes, rotated logs; never selfcal/
    ├── VideoRetention.py      which files are video, and the old-video pass Prune.py runs (nothing runs it by itself)
    ├── KeepVideo.py           marks video Prune.py must never delete (around the servo faults, or times you name)
    ├── LogRotation.py         logs rolled over at a size, every old one kept (bridge, recorder, camera SDK)
    ├── DatasetRecorder.py     training data: every AI task, jog and hand-guided move as an episode (see Training data)
    ├── DatasetBridge.py       its hooks into the bridge: reads the arms and camera, /dataset/* routes
    ├── EpisodeOutcome.py      each episode's automatic outcome label (success, failure, ...), no human labels
    ├── LeRobotExport.py       episodes → a LeRobotDataset v3.0 (SmolVLA, ACT, ...)
    ├── SpatialGrounding.py    the Qwen + Spatial framework's pointing stage (POST /spatial/point), read only
    ├── SkillPolicy.py         the interface a learned skill (VLA) would sit behind; none is built
    ├── training/              pointer fine-tuning and evaluation with no hand labels (its README: plan, downloads to approve)
    ├── datasets/<date>/       the episodes, kept for good (git-ignored)
    ├── SessionLog.py          records the bridge's own model calls (grounding)
    ├── ReviewRecording.py     look back: timeline, frame at a time, contact sheet
    ├── ScanBus.py             servo bus diagnostic + ID fixer (duplicate-ID symptoms, --set-id)
    ├── SelfCalibration.py     automatic camera calibration from a marker on the gripper
    ├── TestSelfCalibration.py synthetic end-to-end tests for it (no hardware)
    ├── RecordedCaptures.py    where the replay tests find recordings; a missing one fails them
    ├── TestFixtures/          the few recorded frames a replay keeps in git
    ├── Depth Server.py        UniDepth depth estimate for webcams (port 8001)
    ├── test_bridge_home.py    Home-path regression tests
    ├── captures/<date>/       archive: the frames the AI saw (.jpg) and, per AI task, a clip of
    │                          the live view (.webm + sidecar .json with the prompt); all kept for good
    └── recorded_poses/        archived pose captures from the old desktop GUI
```

Two earlier frontends (a pygame desktop GUI and a manual-only web app) were
removed once the AI web app superseded them. They are in git history if needed.

---

## Running it

```powershell
npm install --prefix "AI Controlled WebApp"
```

```powershell
npm run dev --prefix "AI Controlled WebApp"
```

That starts the Python bridge and the web app together and opens
<http://127.0.0.1:5181>. `Ctrl+C` stops both.

Web app only, no hardware:

```powershell
npm run dev:web --prefix "AI Controlled WebApp"
```

It serves <http://127.0.0.1:5181> too (`server.port` in `vite.config.ts`, with
`strictPort`: when 5181 is taken it stops instead of moving to another port,
whose page the bridge would refuse).

### Prerequisites

| Need | Notes |
|---|---|
| Node.js 18+ | `npm install` in `AI Controlled WebApp` |
| Python 3.12+ 64-bit | `python -m pip install -r "back end\requirements.txt"` |
| Ollama | a vision-capable model pulled. The app tries `muse-glimmer-1.5:30b-q4_K` first (`"model"` in `back end/OllamaOptions.json`; it needs Ollama 0.40.25 or newer), then the largest installed model with vision. In the 2026-10-01 replay of 20 recorded check-ins qwen3.8:27b copied the app's NEXT STEP exactly 93% of the time against qwen3.6's 71% (about 3.8 s against 1.7 s a call, 16 against 22 GiB of VRAM) |
| Orbbec Gemini 335L | optional depth camera; `pyorbbecsdk2` is in `requirements.txt`. Use a USB 3 port: on USB 2 it runs at 15 fps |
| SO-101 arm | optional — without it the app runs in local preview mode |

The launcher searches for an interpreter that has the backend packages and caches
the winner in `.backend-python.txt`, so it only pays that search once. 32-bit
interpreters are skipped (numpy and opencv wheels want 64-bit).

### Ports

| Service | Address | Configured in |
|---|---|---|
| Web app | `127.0.0.1:5181` (listens on every interface) | `server.port` in `vite.config.ts` (`scripts/run-app.ps1` passes `--port 5181` too) |
| Python bridge | `127.0.0.1:8000` (listens on every interface) | `WS_URL` / `API_URL` in `src/App.tsx` |
| Ollama | `127.0.0.1:11434` | `OLLAMA_BASE_URL`, proxied in `vite.config.ts` |
| Depth camera | served by the bridge, `127.0.0.1:8000/depthcam/*` | `SO101_DEPTH_CAMERA=0` leaves it closed |
| Depth server (webcams only) | `127.0.0.1:8001` | `DEPTH_BASE_URL`, proxied in `vite.config.ts` |
| Session recorder | `127.0.0.1:8002` (this PC only) | started by `vite.config.ts` (`SO101_RECORDER_URL`; `SO101_RECORDER=0` turns it off) |

The browser reaches Ollama and the depth server through Vite proxies so it never
hits a CORS wall.

### Which serial port is which arm

Both arms' servo bus boards (CH343 USB serial adapters) share one USB hub since
2026-11-17, and Windows numbers their COM ports as it likes. The bridge tells
them apart by each adapter's USB serial number (`back end/Arms.json`,
`back end/ArmPorts.py`), never by COM number or list order:

- the page connects by itself only the port the bridge identifies as the right
  arm's adapter (USB serial 5AE6083452), and the bridge refuses any other
  automatic connect, so an unknown port never connects by itself;
- another arm's port is refused for the right arm even on a Connect click: its
  home, limits and zero pose never drive another arm;
- a Connect click on a port no arm claims still connects (a replaced adapter has
  a new serial until `Arms.json` is updated);
- `GET /ports` lists the right arm's port first; `GET /ports?detail=1` gives every
  port's USB serial and arm. To see them:

```powershell
python "back end\ArmPorts.py"
```

### The second arm (left)

The second arm (`left` in `Arms.json`) has its own controller in the bridge
(`SecondArmController` in `bridge_server.py`): its own serial bus and 30 Hz control
loop, its own protection, faults and trips, and its own files in
`back end/Arms/left/` (`home_preset.json`, `gui_limits.json`, `CadAlignment.json`).
The right arm is unchanged while the left is not connected. Two arms are the
page's default (Aaran, 2026-11-17), whenever the bridge drives the left arm
(`two_arm_version` in the state; an older bridge would run its commands on the
right arm, so the page then shows one arm, as before). There is no separate left
arm panel:

- **Connect and Disconnect** (top bar) cover both arms. The left arm joins the right
  arm's connect (`"with_primary"`) only once its setup is done, and the bridge
  checks that again (`SecondArmController.ConnectRefusal`). By itself, as the
  page's automatic connect, only on this PC and never after a Disconnect; a
  Connect click sends it as explicit. Until it is set up, Connect connects the
  right arm alone. Like the right arm, connecting energises it where it stands.
- **Joints** has a **Left | Right** switch: the left side shows the left arm's
  sliders and readouts (its own limits and arcs), and each slider is a checked
  joint move of that arm. Its gate, if any, is said above them.
- **Motion** has a **Both | Left | Right** switch (Both by default): Hold/Coast and
  Home act on the arms it picks (Coast only when every one of them holds). A Home
  for both whose left arm is refused only because the right one is moving is sent
  again once neither moves. Set Home saves one arm's Home (the right one's under
  Both). **Stop and hold** always stops every arm. Send, the AI and its targeting
  stay the right arm's (the left is checked against them).
- **Its setup** is in Settings, Calibration, **Left arm setup** (one time): its checks
  (servos surveyed clean, zero pose, mount, Home) and the steps that clear them:
  Connect left arm (its own, explicit), Hold/Coast, Show the CAD zero pose, Record
  zero pose, Confirm mount, Set Home. Until it is ready its top-bar lamp says
  **SETUP** and Motion shows one line ("Left arm needs setup: servo survey, zero
  pose, mount"); both open the setup. Its last servo survey is kept in
  `Arms/left/Survey.json`, so its setup is known before it connects again.
- **Its lamp** (**LEFT**) sits beside the right arm's (**RIGHT**) in the top bar
  (SETUP, OFFLINE, MISSING 1-3, HOLD, COAST, RUN, FAULT, TRIP). The 3D view draws
  it on its Left mount: posed live from its joint readouts while it is connected
  with a recorded zero pose and fresh feedback (`urdf_deg` in its state), else at
  rest, see-through grey and labelled with why (not connected, missing servos 1-3,
  no zero pose yet, feedback not fresh).
- **What it does:** joint moves, Home, Hold/Coast, Stop, Clear fault, Set Home,
  Record zero pose. Cartesian moves, the camera, calibration and hand guiding are
  the right arm's.
- **Before anything moves it** (every motion path checks this, not only the
  panel's commands, through `MotionStartRefusal`):
  - its zero pose is recorded (support it, Coast, pose it as the CAD reference,
    Record zero pose);
  - its mount is confirmed (Confirm mount, kept in `Arms/left/Mount.json`);
  - its servos' survey at connect passes:
    - every one of IDs 1-6 answers, or the connect itself fails, naming the
      missing IDs, before anything is written;
    - every Position Correction (register 31) reads 0, as on the right arm since
      2026-09-12;
    - every servo's own angle-limit window (registers 9/11) is cleared (0..4095)
      or holds its whole slider arc. The bridge refuses rather than guesses.

  Home also needs its own saved Home. Until all of this holds, its setup and the
  Joints panel say what its moves wait for.
- **Its limits** are the right arm's carried over through the two zero poses, the
  pan mirrored for the other mount (`MapArmLimits`), until it has its own
  `gui_limits.json` (a slider's right-click menu sets them). This is a default to
  check.
- **The two arms and each other** (while `ContactRefusals` is `False`, see
  [Safety](#safety), a route is refused only for meeting an arm that is moving, not
  one that stands still): each arm's routes are checked against the other
  arm's CAD link boxes where it stands, on its own mount (`CollisionModel.json`
  Mounts; the left mount is the CAD's, `MountVerified` false until confirmed).
  Each box is checked as it lies (oriented) and within its axis-aligned bound, both
  grown by the tolerance below: the bound of a slanted gripper alone is several
  times its size (`BasketCollision.OtherArmOverlap`, 2026-11-18).
  - **Both arms can move at once** (`Arms.json` `"Motion": "concurrent"`;
    `"one-at-a-time"` is the fallback, where a move waits until the other arm
    stands still). `TwoArmMotion.py` has the details:
    - **Swept volumes, not poses.** Each route's monitor keeps every joint inside
      its stage's box (start to goal, waypoint reach, tracking allowance), so a
      moving arm can only be inside the boxes of the stages it has left
      (`RouteEnvelopes`, plus the hold margin).
    - **Starting beside a moving arm.** A route may start beside the other arm's
      route only when each of its stage boxes is certified apart from each of
      those, link box by link box, by subdivision (`RouteClash`). Out of budget
      counts as a clash: refused, never assumed clear. This runs off the motor
      lock after planning, and the dispatch starts only the very route that was
      checked, beside the very route it was checked against.
    - **What holds both arms.** Either arm falling far behind its timeline (each
      stage's expected time from its travel and speed; generous: 3x plus 3 s),
      either route ending other than as planned (a hold, a fault, a stop, a
      route exit), torque going off, stale feedback or a disconnect.
    - **What never moves alongside.** An arm that is planning, about to resume a
      held route, or moving without a checked route (a calibration, a stream).
  - With the other arm standing still, as before: a route that planned while it
    moved does not start, and a running route stops, holding, when it moves more
    than `PeerToleranceRaw` (24 steps; the bottle demo's left arm beside the right's
    jaws: 10 on the arm joints, `PeerTolerances`), is connected, loses feedback, its
    torque goes off or it latches a fault.
  - While a connected arm has no recorded zero pose, neither arm moves.
  - Hand guiding (and its calibration) runs only with one arm connected, and the
    left arm does not connect while the right is being guided (Aaran's to decide).
    Guiding both at once is not a small change: the left arm needs its own
    hand-guiding calibration first, and a guided arm has no route to certify the
    other against.
- **Emergency stop** (the top bar's, the socket's or `POST /emergency-stop`, and
  the bridge's own shutdown) coasts and disconnects both arms. **Stop and hold**
  that names no arm (the Motion panel's) stops both; a stop with `"arm": "left"`
  stops the left arm only.
- **The USB hub dropping out:** each arm handles its own link as the right arm
  always has (a moving arm's coast is latched and sent when its link returns; a
  holding arm keeps holding), and an arm moving beside one whose feedback went
  stale stops. A link is reopened only on the arm's own adapter, found by USB
  serial: a hub that comes back with the COM numbers swapped never puts one arm's
  controller on the other's adapter, nor sends it the other arm's coast.

Over the socket or `POST /motion`, a command for the left arm adds `"arm": "left"`;
its status replies carry `"arm"` too. To see the left arm's servos without moving
anything (every packet a ping or a read):

```powershell
python "back end\SurveyArm.py" left
```

On 2026-11-17 no servo answered on its adapter (COM3) at any baud rate: its servo
power or bus cable was off, so its IDs, offsets and limits are still to be read.

The web app and the bridge listen on every interface so a phone or laptop can
open Clancy, but only this PC uses them freely: any other device needs the
remote password, and a web page from any other site is refused outright (see
[Using Clancy from another device](#using-clancy-from-another-device)).

### The bottle demo (both arms open a water bottle)

The right arm picks a small bottle up off the desk and holds it up, tilted, to
the left arm; the left unscrews the cap and lifts it off; the right stands the
bottle back. `BottleDemo.py` plans it (where the bottle goes, every pose of both
arms), `BottleDemoRun.py` runs it, one checked move at a time, through the same
`SendJointMotion` every other move uses.

- **The bottle:** about 16 cm tall with its cap, 6 cm across, a standard 28 mm cap
  (`StandingBottle` in `BottleDemo.py`: measure yours and change it; the plan is
  made again). The right holds it 6.5 cm up from its bottom, so on a shorter one
  its jaws are in the way of the left's twist (14 and 12 cm: no plan the bridge
  passes), and an 18 cm one meets the basket held up. Open it once
  by hand and screw it back finger-tight (a factory seal takes more twist than the
  jaws' friction holds), and fill it half or less: it is held tilted about 40 deg.
  Empty for the first runs.
- **Before it runs** (the Motion strip says what is missing): both arms connected,
  holding, fault-free, zero poses recorded, the left arm's setup done, and its
  mount **touch-calibrated** (Settings, Left arm setup, Touch calibration): hold
  the two fixed (taped) fingertips together, Record touch, at 4 or more places
  spread over 6 cm or more, then Save. The fit says how far the mount sits from
  its CAD place; recording either zero pose again makes it stale.
- **Motion, Bottle demo:** **Show where the bottle goes** plans (up to two
  minutes the first time), folds the left arm out of the way (the right arm's
  Home mirrored, its wrist up) and brings the right's open jaws to where the
  bottle stands; stand it there against the fixed finger. **Open the bottle**
  runs the rest (and the placing too, if it was not done). Asking the AI to
  "open the water bottle" presses it.
- **The sequence:** the right's jaws go in round the bottle 6.5 cm up its side,
  close, lift it 3 cm, hold it up (cap at about (-22, 22, 12) cm in the right
  arm's frame, the left wrist 50 deg down); the left comes down the cap's axis,
  then ratchets: close, both arms squeeze, twist 150 deg about the cap's axis,
  squeeze off, open, back off the cap 0.6 cm and up 0.5, turn back, in again; at
  most 6 twists (where round the cap the twist starts follows the wrist roll's
  limits in `gui_limits.json`: on the live arm's roll window it starts from the
  other side than on the committed one), until the cap rides up its thread or
  the twist stops
  meeting resistance. It lifts the cap 2 cm up the axis and folds back holding it;
  the right puts the bottle down and lets go.
- **The squeeze** (only while the cap turns): torque limit 780 of 1000 and the
  goal 120 steps past the jaws, at most 15 s, only below 50 C; any Stop, coast or
  trip ends it. Not the full 1000: the servo's own overload cuts out above 80% for
  2 s, which would drop the bottle mid-twist.
- **Safety:** every move is a planned route. Contact with the basket, body, desk,
  bottle or a standing other arm does not block it while `ContactRefusals` is `False`
  (see [Safety](#safety)). Beside the right's jaws the left is checked
  against the right grown by 10 steps on its arm joints instead of 24
  (`DemoPeerToleranceRaw`), and the left's move stops if the right settles further.
  **Stop and hold** and the emergency stop end the demo at once; while it runs,
  other motion commands are refused. The plan is put to the bridge's own planners
  on the CAD models in `TestBottleDemoRun.py` (`PlanTests`).

### Faster conversation with Nimble

Nimble routing is off by default (`router_enabled` is `false` in
`back end/OllamaOptions.json`); the rule classifier below then picks the route. When it
is on, Nimble decides what each new prompt sends the main AI, using
Ollama's typed `/v1/systemone` decision endpoint (a `choice` question with three
options):

| Route | The main AI gets | Skipped |
|---|---|---|
| `text` | the prompt | camera frame, `/locate`, depth map, arm-settling wait, task |
| `camera` | the prompt and one colour camera frame | `/locate` measurements, depth map, camera check, arm-settling wait, task |
| `camera_depth` | the full task path: frame, `/locate` measured positions, depth map, task state | nothing |

The `text` and `camera` replies are plain answers: they cannot create motion
proposals or write the robot's notepad, so they also work during a latched
fault. A safety floor comes first and can only add inputs: task check-ins,
answers to the AI's question, a task or arm motion still under way, anything
acting on an object (grasp, place, touch...), motion words, gripper/joint/wrist
state and coordinates always get `camera_depth` without asking Nimble; scene
words (camera, desk, see, look...) get at least `camera`. Nimble only lowers the
inputs when it is at least 90% sure. The AI panel shows the route, who chose it
(Nimble, safety rule, rules or fallback) and how long it took, for example
`Prompt + camera (Nimble, 180 ms): ...` or `Prompt only (rules, 0 ms): ...`.

Nimble needs Ollama 0.35 or newer, and the default main model needs
[Ollama 0.40.25 or newer](https://ollama.com/download/windows). Install
the [Nimble decision model](https://ollama.com/library/nimble):

```powershell
ollama pull nimble
```

The dev server warms the router when it starts and whenever Ollama comes back
up, and AI mode warms it again; its status appears below the prompt. While
Nimble cannot answer (still loading, missing, older Ollama, malformed answers,
router errors or answers slower than `router_timeout_ms`, 800 ms, at most 1500),
a rule classifier routes instead of waiting, never below the safety floor: clear
general questions, explanations, writing and greetings with no scene, arm,
object, colour or position words get `text` ("what is inverse kinematics?"),
clear scene questions without positions or sizes get `camera` ("what's on the
desk?"), and everything else falls back to `camera_depth`, the path every prompt
took before routing. An uncertain Nimble answer keeps more inputs. The app does
not silently substitute another model.

GPU memory (measured with the earlier default model): on the 32 GB RTX 5090, qwen3.8:27b ran at `num_ctx` 32768 (since
2026-11-10; 65536 before). Recorded prompts never passed 10526 tokens, and a
check-in's worst case with every revision is about 17100, so 32768 fits them with
room to spare while leaving about 1.4 GiB of VRAM free beside Nimble against
0.45 GiB at 65536 (measured 2026-11-01), enough that another GPU program does not
push the model out of VRAM. 65536 is the largest size that still fits; 98304 and
up are at least 2.4x slower, and 196608 and up spill to the CPU. Check-ins reuse
Ollama's prompt cache through a prefix warm-up (`AI Controlled WebApp/README.md`,
Model calls). Nimble stays
loaded for `router_keep_alive` (2 hours; every decision renews it, and while
someone has used the page in the last 15 minutes the page warms it again 5
minutes before it would unload or as soon as Ollama dropped it), so it unloads
at most about 2 h 15 min after the page was last used. Close the tab, or set it
shorter (for example `"30m"`), to free those 9.5 GB sooner for games; it is never
pinned. The dev server's own start-up warm-up uses `router_startup_keep_alive`
(30 minutes), so a dev server nobody opens frees it again (`SO101_ROUTER_WARMUP=0`
turns that warm-up off). To keep
Ollama from evicting the main model to make room, the router does not load
Nimble while the loaded models (`/api/ps`) plus 1.1 x Nimble's size would exceed
`router_vram_budget_gb` (29; 0 turns the check off); it then falls back to
`camera_depth`. If `ollama ps` still shows the main model being reloaded, lower the
budget or set `router_enabled` to false.

`back end/OllamaOptions.json` controls `router_enabled`, `router_model`,
`router_timeout_ms`, `router_warmup_timeout_ms`, `router_keep_alive`,
`router_startup_keep_alive` and `router_vram_budget_gb`.
`capture_countdown_seconds` now defaults to zero, removing the former fixed
three-second scene-arrangement delay. Set it to three to restore that delay.
The arm must still settle before a physical task captures its scene. The main
AI and grounding model already use `think: false`; their shared context and
batch settings remain unchanged.

Routing requests, answers and elapsed time are included in the session log and
shown as `ROUTER ASK` / `ROUTER SAID` by `ReviewRecording.py timeline`; each
decision is a `prompt_route` event (route, source, reason, floor, Nimble's
choice and probabilities, time, what was sent), shown as `PROMPT_ROUTE`.
The motion controller also calculates synchronized speeds once per control
dispatch instead of repeatedly for individual joints. This reduces CPU work
while preserving the exact motor commands, braking bounds and physical speed
limits. See `Cad/MotionSpeed.md` for the measured simulation result and the
remaining limits on physical travel speed.

---

## How the pieces talk

```
browser  ──WebSocket :8000──►  bridge_server.py  ──USB serial 1 Mbit──►  6× STS3215
   │   ◄─HTTP /depthcam/*──────────── │ ◄──USB── Orbbec Gemini 335L (color + depth)
   │                                  └── arm_geometry.py (FK/IK)
   │                                      calibration.py  (pixel → cm)
   │                                      object_locator.py (VLM grounding)
   │
   ├──HTTP /ollama──────────►  Ollama :11434       (motion proposals, vision)
   └──HTTP /depth-server────►  Depth Server :8001  (metric depth, optional)
```

The bridge streams full arm state to the browser at 30 Hz and accepts commands on
the same socket: `connect`, `disconnect`, `move_servo`, `toggle_torque`,
`go_home`, `set_home`, `set_servo_limits`, `set_gui_angle`, `set_target`,
`send_ik`, `toggle_elbow`, `set_motion_speed`, `stop_motion`, plus a top-level
`emergency_stop`; `POST /motion` takes the same commands over HTTP. A page on
another device first sends `{"type": "auth", "password": ...}` and gets
`{"type": "access", "ok": ...}` before any state. `connect` with
`"explicit": true` is a Connect click: the only connect the bridge runs from
another device, or after someone disconnected the arm on purpose.

---

## Depth camera (Orbbec Gemini 335L)

The bridge owns the camera (`OrbbecCamera.py`): 1280x720 color with depth
aligned to it in software, at the fastest rate both streams share (30 fps on
USB 3, 15 fps on USB 2). It reconnects by itself after an unplug. The browser
shows it by pulling `/depthcam/frame.jpg` into a canvas, so every capture knows
its frame number; Settings › Camera source picks Auto (depth camera whenever it
streams), Depth camera or Webcam. A webcam never opens the Orbbec.

The layers button on the live view (or Settings › Depth overlay) draws the
depth over the video, blue near to red far, from `/depthcam/overlay.png`. It is
a separate layer: captures for the AI and calibration never include it.

Settings › Depth camera view and Webcam view say where each camera looks from.
"Behind the arm" (the Orbbec on the robot's head, looking forward) sends images
as seen; "Facing the arm" flips them, so in both cases image-left is the arm's
left (+X) and the AI is told which way near and far run. Recalibrate after
moving a camera.

What Qwen gets for each capture:

- The color frame plus the measured depth for that frame (a 3-frame median,
  turbo colormap, black = no reading).
- `MEASURED OBJECT POSITIONS`: Qwen boxes the objects on its native 0-1000 grid,
  and `DepthGeometry.MeasureBox` turns the depth inside each box into the
  object's centre X/Y, base Z, top Z, height and footprint in the AI's frame.
  The table height is measured in a ring around each box, so thin objects (a
  keyboard) still stand out. Objects with no depth fall back to the table-plane
  mapping.

Positions need a calibration made with this camera. Run the one-button
automatic calibration with the camera looking at the arm: at every pose it
records the tip tape's pixel and its 3D point from depth, and the solver keeps
the camera's factory intrinsics fixed and fits only its pose and the tape
offset (`pinhole_depth_v1`). `GET /depthcam/check` later compares the table
plane the camera sees with the calibrated one, which catches a bumped camera.

Where the poses go matters as much as how well they fit. The planner fills the
far desk (`PreferredYRangeCm`, Y 32-40, 12 of 24 poses; the plan spans Y 26-37)
and then covers the rest, giving each wrist pitch at least a quarter: at a single
pitch the tape offset's height and the camera's height trade off exactly, the
residuals cannot see it, and every measured height comes out wrong (the
2026-09-28 14:19 fit did this: 0.17 cm fit, yet the desk read 4 deg tilted and
4 cm off). The solver now refuses a fit whose gripper tilt barely varied.
Nothing limits a pose's shoulder load any more: the `MaximumShoulderLoadKgCm`
cap was removed on 2026-10-03 (446462d). A fixed 3.8 kg cm cap once kept every
pose within Y 26, so the desk was extrapolated. A camera facing the
arm keeps its own plan (`CalibrationSampling.Facing`). The behind-camera plan now
spans display X -14.9..+22.1, the desk where objects sit (the 2026-09-28 22:43
run covered X -34.9..-2.9).

A fit stores the hull of its tips (`observed_tip_hull_cm`), and `/locate` calls
a depth-measured object outside the calibrated area (`extrapolated`) when it
lies more than 10 cm outside that hull (`TipRegionMarginCm`; held-out tips came
back within 0.1-1.3 cm up to 10 cm out), with the distance in
`outside_calibration_cm`. The old test compared the desk contact with the pixels
of the elevated tape and flagged every object of 2026-09-29. Fits without a hull
keep it.

The desk measured through this calibration and by touching it with the tip is
at Z -2.3 (from -2.7 at Y 30 to -1.9 at Y 40: it rises about 4 deg away from the
robot in the arm's frame). `TableZCm` holds that value; depth measurements use
the desk measured around each object, so the slope does not bias them.

After camera alignment passes, depth can measure a local level support under
the task object without an entry in `back end/DeclaredSurfaces.json`. The support
height and observed extent travel with that capture as `support_geometry`.
Declared surfaces remain optional hints and still have to agree with depth.
This removes the requirement to enter each platform or shelf into a desk map;
it does not remove the camera-to-arm registration or the arm's reach limits.

`SceneGeometry.py` extracts occupied boxes and volumes whose complete projected
footprints are seen clear by depth. Shelf sides, back walls and an observed
overhead board become obstacles. Missing depth and space behind an object stay
unknown. The task object's measured envelope is kept separately for grasp
contact and carried-object checks. The bridge stamps an immutable, short-lived
scene identity; a new capture or a changed camera registration revokes previous
motion approvals. Tests use rendered depth scenes and fake motors, never the
physical arm. Generalized shelf pickup still needs physical validation.

```powershell
python "back end\TestDepthCamera.py"
```

covers all of this on ray-cast scenes with the real factory intrinsics: object
measurement from two viewpoints, thin objects and basket floors, the depth
calibration recovering the camera to under 8 mm, a wrong depth scale rejected,
the camera service (pinning, unplug and reconnect) and the bridge endpoints.

### Camera check and the AI task loop

About 1 degree of camera rotation moves every measured position about 1 cm at
desk range, so `/locate` checks the camera against its calibration before Qwen
is asked anything. Since 2026-10-31 (Aaran's change, so the robot can work from
the old desk, a shelf or anywhere else the cart stands) the check never looks at
the desk: it asks the robot's own witnesses, which ride the cart with the camera.
A capture that fails the check stops a task that needs positions; the one
exception, a camera assumed where it was calibrated when the tape cannot judge,
still runs but is never treated as checked:

- **Camera gate** (`CameraDrift.CheckCapture`, then `back end/RobotReference.py`).
  The desk in view is not compared with the calibration's. A calibration with no
  check baseline blocks (`camera_not_verified`); so does a capture with no depth
  frame, or a check that itself raises (`camera_check_failed`). Otherwise the
  red tip tape on the gripper, read through every joint and at any wrist roll,
  and the basket's front rim decide. The tape within 0.75 cm of where the arm
  puts it, and the rim (when it can be judged) within 3 deg / 2 cm of the
  calibration's frames, makes the capture **verified**. The rim decides when it
  reads fine: it verifies the camera alone, and a tape that is off or cannot judge
  does not overrule it (in sunlight the arm's red wire read as the tape 11 cm off,
  a false stop of every task). The rim past its limit, or the tape past its limit
  with the rim unable to judge, makes the camera **moved** (`camera_moved`) and
  the task stops (recalibrate). With neither able to judge (arm moving, torque
  off, jaw not as at calibration, the rim covered) the capture passes as
  **assumed**, with a one-line warning saying why (Aaran's decision,
  2026-10-06/07). An assumed capture is not a checked one: its measurements keep their
  `[UNRELIABLE]` tag (`scene_checked` false on the bridge, `sceneChecked` false
  in the app). The
  scene tripwire is gone (it compared objects' supports with the calibrated
  desk); the basket rim is now a witness of the gate itself, not a tripwire
  beside it.
- **Weaker than the desk check.** With no arm pose (arm disconnected or torque
  off) the tape cannot judge, and a camera turned 1-5 deg was blocked in only 14
  of 24 test cases; the other 10 passed as assumed. The desk used to block all
  24. With no tape offset in the calibration and no rim, a 2 deg turn passes as
  assumed. A camera that moved while the arm is not read is therefore caught
  less often than before.
- **A real move can go unnoticed.** Because the rim alone can verify, and it
  catches some moves and not others, a camera that really moved may pass. Its
  limits are 3 deg / 2 cm (a still camera read 0.76 cm with the arm over the rim).
  If grabs start landing off target, lock the camera head and recalibrate.
- **Calibration still needs a desk in view** (`SelfCalibration._DriftBaseline`);
  that has not changed.
- **Measuring.** An object is measured on the desk where the desk holds it,
  exactly as before; if that measurement is withheld, it is measured on the
  level surface found around it (a shelf, a cabinet top, the bin floor or a
  declared surface; `object_locator.measure`). A cart moved against the desk
  needs no re-measure, and `/locate` no longer re-measures or saves the desk
  after a cart move or records basket rims from live captures (only the
  calibration's own frames and the records already saved are used). Checked on
  the recorded boxes: `TestDeskMeasureGolden` finds all 5336 cases of 703 boxes
  equal to the old code. Two planner changes came with it: the task reach
  assumed free when the camera is verified went from 8 to 10 cm
  (`SceneGeometry.TaskReachCm`), and a held object may start within the margin
  of any solid but may not come nearer it (`CarriedObjectPathReason`).
- **Grabbing off a shelf (Aaran, 2026-11-01: "Loosen all restrictions", the arm
  may touch things).** An object measured on a surface off the desk is planned
  as a side entry first (`GraspPlan.ts` `SideApproach`): the gripper slides in
  level along its fingers from a pregrasp point in open air, closes, rises 1.2
  cm and draws straight back, the wrist held near level. From above, the hover
  and the 6 cm lift ran out of reach and the jaw came down among the books. The
  search wants the jaws 3 cm around the object (`SideStraddleCm`): the camera
  sees its near face, so its true centre stands farther in, and a real close 1.5
  cm past the measured centre squeezed the pill bottle out past the fixed jaw.
  Only what the camera actually saw stops the arm now: observed 1 cm cells are
  not padded (`ObstaclePadCm`), specks and cells only guessed solid are dropped
  (`SpeckMinPoints`, `HiddenIsSolid`), space it did not see counts as free
  (`UnobservedIsFree`), points over the cart above its rim are the robot's own
  wires (`OverCart`), the bridge's rough link boxes are taken 1.5 cm in against
  the scene (`SceneBoxInsetCm`), the run-time guard keeps no margin to scene
  cells, and while holding on a side entry the gripper's own parts are not
  stopped by them. A plan stays across check-ins unless the object moved. These
  are real trades: the arm can now brush or knock things the camera missed.
- **Measuring off the desk.** Every level surface recorded so far, the old desk
  and the cabinet alike, rises 5 degrees with Y in the display frame (its Z is not
  vertical), so a surface found with no desk is read along the calibrated desk's
  slope (`DepthGeometry._SupportCandidates`). On that path an object is parted
  from what stands behind it at a 1 cm depth step (`SeamNoDeskCm`), diagonals and
  flying pixels included; points beside and behind what stands nearest the camera
  are left out (`_OwnPoints`); where the camera cannot see the top (out of the
  image, or level with it) the centre comes from the near face, as deep as the
  object is wide (`_NearFace`, wrong on a wide flat object seen face on). One
  measured side holds an object unless it is the near one, what the arm hides of
  its base is not held against it (`_ArmHidesBase`), and the highest of several
  surfaces is taken. Objects seen past the arm have the whole arm masked, its link
  boxes and silhouette (`SceneGeometry.RobotMask`), unless the gripper is out at
  the object (`GRIPPER_AT_OBJECT_CM`), and a grown box that came out over twice as
  wide took in its surroundings and is dropped (`DEPTH_GROW_MAX_SIZE`: a real
  bottle read 3.3 x 3.1 cm, then 12.6 x 18.2 cm grown, and was refused as too wide).
  With a desk in view `MeasureBox` itself is unchanged (`TestDeskMeasureGolden`),
  open tops apart.
- **Open tops.** An object's centre is the median of its top band, which on an
  open top the camera looks into (a tube, a cup, the cup holder) is the rim it
  sees: an arc, a radius from the axis. A black tube 6.5 cm across, its near wall
  without depth, came out 2.8-3.1 cm behind its axis and 6.6 x 3.4 cm, and the
  arm came down on its far rim. Where the band is a thin arc at the object's edge
  the centre is that arc's circle's (`DepthGeometry._RimCircle`, the `OpenTop`
  notes): the radius is half the object's width across the arc, not the arc's own
  curvature (the depth's edges smear outward and flatten it), `size_cm` is at
  least the diameter, `bounds_cm` take in the whole circle, and the object says
  `"centre_method": "rim_circle"` with `rim_radius_cm`. A filled top, a straight
  edge, the near side's arc (a ball, a bag, a box) and a top seen from under 25
  degrees keep the median, and which support holds the object is still judged on
  the footprint the depth shows. The width reads short where the rim's sides are
  hidden, and the centre is then that much toward the arc (`TestOpenTopRim`).
- **Holding.** The scene's task object reaches no further than its measured footprint
  allows (`SceneGeometry.TaskBounds`: real 3.3 cm bottles came out 13 cm long), and
  once holding, scene cells stop neither the gripper nor the held box
  (`BasketCollision.HoldingBox`; the basket, the body and the rest of the arm still
  do). Before this the bridge would have refused to carry the bottle away at the
  start of its retreat or lift ("Coast and move the arm clear by hand"). Near the
  basket on a low surface a side entry's retreat can still be refused
  ("held object could contact the basket"), with the object already in the jaws.
- **How this was checked (no arm).** Real frames: 93 recorded frames the
  code of their day measured, 91 still measure, 5 of them over 1 cm off
  (mostly a different model box). 59 first looks from Home on those days plan
  46; the refusals are objects too wide for the jaw or against the basket, and
  5 out of reach. 21 real frames at the bottle's spot on the cabinet all plan a side
  entry, jaws 3.0 cm or more past its centre, needing 14-17 degrees of friction at a pad, and
  every real plan of the eight days passes the bridge's route check (78 of 78). Simulated: random scenes rendered
  through the live calibration with stereo noise, holes and flying pixels, through the
  real measuring, planner and route check. A plan counts as good if it enters clean of
  the object where it truly stands, with the jaws at least 1 cm past its true centre.
  Desks (parked up to 3 cm off the calibrated height): 98 of 117 good, pill
  bottle sized objects 40 of 48. Shelves with a pill bottle sized object: 42
  of 49 on tops under Z 15, 14 of 27 above (the rest mostly out of reach or
  jammed against books). Wider objects plan too, but the jaw's own limit (5 cm) is
  not in that count, so those numbers mean less. None of this closes on anything.
- **Not shown yet.** The whole grab of the pill bottle has not been completed on
  the arm. On 2026-11-01 the arm ran the task from Home to the grasp point on the
  cabinet with the bottle between its open jaws (40 cm from the pan axis), and a
  real close with an earlier shallow plan squeezed it out; the deep plan that
  followed has been dry-run on the arm with no bottle there (slide in, close,
  rise, retreat, Home, no fault), and its steps pass the app's guard and the
  bridge's route check offline, but it has not closed on a real bottle. At 15:17
  Aaran's run reached the grasp point with the bottle between the open jaws, and
  stopped there: asked only to copy the close, the model wrote `[stale]` where JSON
  needs a value (copied from the history's marker), and the reply read as no motion.
  Now a side entry's close, rise and retreat run from the plan with the object
  hidden, no model call (`AppBlocker` in `App.tsx`), the history marks a stale target
  `null`, and a reply like that is repaired (`RepairReplyJson`). Grabbing
  off the old desk has been checked on recorded measurements only, not run on the
  arm since this change.
- **What a block looks like.** A confirmed camera movement stops the task
  before any model call, and a red banner in the AI panel gives the bridge's
  sentence, for example *The gripper tip is 1.3 cm from where the calibration
  at 15:04 puts it, so the camera moved on the robot: recalibrate (Automatic
  calibration).* (or, for the rim, that the basket's front rim looks so many deg
  off). Lock the head (tilt, pan and the camera screw), run Automatic
  calibration and send the task again; the banner clears on the next capture
  that passes. Home, jog and the other manual controls keep working. A task
  that acts on an object also stops when the calibration has no check
  reference, `/locate` fails or the bridge does not answer, instead of guessing
  positions from the image; with the webcam, such tasks need the depth camera.
  Descriptions, relative jogs and gripper commands still run, told that no
  positions were measured.
- **Moving the cart.** The arm, camera and basket ride one cart, so rolling it
  changes only what is in view, and the camera check does not care: the tape
  and rim move with the camera. Nothing is re-measured and no recalibration is
  needed. A roll of the camera about its own line of sight up to about 2 deg is
  not seen by the tape (the rim sees it when it can be judged; see
  `back end/CameraDrift.py`). The old desk-path functions (`_DeskCapture` and
  the cart-move re-measure) are still in `CameraDrift.py` but the gate no
  longer reaches them.
- **Check-in timing.** After an approved move, the next check-in waits for the
  bridge to start it (its motion epoch advances past the one at send), then for
  fresh state with the arm still and 0.3 s from the start. While the bridge
  plans a route it sends the app no state, and the old wait fired on that
  frozen state before the arm had moved. A move not started within 25 s, not
  settled within the bridge's budget for the whole route, or refused by the
  bridge stops the task with the reason (a refusal of something else, such as
  Home pressed meanwhile, does not). Gripper steps get a check-in too, and each
  check-in says how far the last motion actually moved the tip. Approve refuses
  a relative move if the tip has moved more than 1 cm since it was proposed;
  the approval box shows the move from the live tip.
- **No-op rule.** A proposal within 0.5 cm and 2 deg of the target the bridge
  is holding, or within 1 cm and 2 deg of the live tip, with no slider changing,
  would not move the arm: it is not offered, not sent and not counted, and the
  AI gets one corrective turn. A second no-op, the same target twice in a row,
  a rejected target asked for again at a later check-in, or the last of the 8
  motions ends the task with the reason in the chat. The arm runs one move at a
  time, so a proposal changes the tip or one slider, never both; a slider
  restated where it already is is ignored.
- **Chained motion, opening on the way.** A `gripper_before` that opens the
  jaws runs as ONE bridge motion with its tip move: `send_ik` carries
  `gripper_raw`, the bridge plans the arm's route with the jaws already open,
  blends the opening in from where they are (done halfway through the arm's
  route time, or later when the gripper's own speed ceiling needs it, at the
  latest on arrival) and certifies every stage again with the moving jaw's
  swing in its box; if that does not certify, the same route opens the gripper
  in place first. The app also checks the moving jaw at every opening along
  the way against measured objects. A close or a narrowing stays two motions
  (closing while the tip rises would lift before the jaws hold anything), and
  its tip move waits until the jaws hold still. The bridge lets the gripper
  creep up to its 8-step goal tolerance while a route plans (2026-10-03 14:46:
  3 steps of creep refused the tip move after an open). An older bridge
  (no `gripper_with_tip_version` in its state) gets the two motions.
- **Task object.** The object a task names is tracked across check-ins: whether
  this frame detected it, where it was last measured, and whether the right arm
  can grasp it (the app's own IK and basket model); that verdict is repeated
  while the object is hidden under the gripper. Measured out of reach, the task
  stops and asks you to move it closer; that advice is given only when the
  camera check passed. Lost more than 8 cm from the gripper, the task stops,
  unless the gripper has closed since (it may be carrying it). `/locate` is sent
  the task's object: the bridge's strict query for it says which measurement
  it is, and a renamed or misspelt object is still found
  (`src/lib/TaskObject.ts`).
- **On a platform or a shelf.** A measured local support uses its own height
  and extent (`lib/AiTableFloor.ts`, `lib/AiMeasurements.ts`) rather than an
  assumed desk height. A registered scene is required for a newly measured
  support. Platforms can use an overhead approach. Shelves with a measured
  overhead board use a side pregrasp, advance, close-only step, a small release
  from the support, and withdrawal at the same wrist pitch. The planner checks
  the gripper and held object against occupied geometry and observed free
  space throughout those legs, not just their endpoints. The release is
  1.2 cm so it exceeds the live no-op tolerance. Unknown clearance, unreachable
  poses or an obstructed withdrawal refuse the grasp. A fresh capture after
  closing can retain the held object's envelope while remeasuring the support,
  obstacles and free space; it never reuses old empty-space observations.
  `TestObservedGrasp.mjs` exercises side entry, release, withdrawal and refusal
  on synthetic scene bounds. It is not evidence of a successful physical pickup.
- **[UNRELIABLE] measurements.** An object more than 10 cm outside the
  calibration tips ("11.2 cm outside the camera-calibrated area"), one the
  samples disagreed on, one only the task query found, or a coarse box the
  bridge did not zoom-refine (it refines only the task object's boxes) is
  tagged [UNRELIABLE]. A target_cm that descends onto it is refused; a hover
  3 cm above its top is not, and the descent is a relative step.
- **Snap.** A target the arm cannot reach exactly is moved to the nearest one
  it can: the wrist alone first (up to 180 deg), then the tip (up to 3 cm, at
  most 0.5 cm lower, never below the floor or across the basket rim). The
  approval card and the next check-in say what was asked and where the arm
  goes instead; anything further is refused with the nearest possible target.
- **Still arm, time limits, endings.** A task reads the arm's pose only after
  300 ms without motion (waiting up to 10 s). A model call has 120 s and
  `/locate` 60 s. The first bridge refusal of an approved move goes back to the
  model with the bridge's reason; a second one ends the task. Every ending
  aborts the call in flight, leaves nothing to approve, says why and records a
  `task_end`.
- **Model calls.** The app and the bridge call Ollama's native `/api/chat` with
  thinking off and the same `num_ctx`, `num_batch` and `keep_alive`
  (`back end/OllamaOptions.json`), so neither makes Ollama reload the model for
  the other; the page loads the model once when AI mode opens.

These are checked by `TestAiTaskSafety.mjs`, `TestAiTargetSnap.mjs`, `TestAiTableFloor.mjs` and the browser suite
`TestAiTaskSafetyUi.mjs` (each serves the app itself on 5191-5199), with every other suite by `python RunAllTests.py`
(see [Testing](#testing)).

---

## Session recording

Everything is recorded per day in `back end/captures/YYYY-MM-DD/recording/`,
so a session can be looked back on:

| File | What | Written by |
|---|---|---|
| `video/HHMMSS_mmm_depthcam.mp4` + `.frames.jsonl` | the depth camera's color stream while an AI task runs, from 5 s before it to 10 s after it, H.264 in segments of at most 10 minutes, with every frame's exact time (`HHMMSS_mmm-1_...` when another segment started in the same millisecond; `HHMMSS_depthcam` before 2026-10-08) | `SessionRecorder.py`, its own process |
| `video/HHMMSS_mmm_webcam.mp4` + `.frames.jsonl` | the same from the webcam that films the demo area (`ReviewRecording.py frame --camera webcam`) | `SessionRecorder.py` |
| `recorder_events.jsonl` | each task the recorder was told of, and when and why each camera's recording started and stopped | `SessionRecorder.py` |
| `ai.jsonl` | every model request and reply through the `/ollama` proxy (warm-ups marked `preload`), and the app's events: prompts, how each reply was read, snaps, approvals, blocks, bridge refusals, task-object binds, bridge faults, errors, camera-check failures, no-op proposals and one `task_end` per task with its reason and source | the dev server (`scripts/SessionLog.ts`) |
| `grounding.jsonl` | the bridge's object-detection calls (the task query too, with token counts) and `/locate` results | `SessionLog.py` |
| `bridge_events.jsonl` | the bridge's motion faults, protection trips, motion aborts, grasp holds and control delays the arm held still through | `bridge_server.py` |
| `route_timing.jsonl` | how each completed route went, stage by stage | `bridge_server.py` |
| `images/` | every image sent to the model (color frames and depth maps), stored once | both logs |
| `depth/` | each `/locate`'s raw depth, as a 16-bit PNG | `SessionLog.py` |

The day folder itself keeps the photos the AI saw (`*_vision.jpg`) and, per task, a
clip of the page's live view (`HHMMSS_mmm_task.webm` + `.json` with the prompt and
how the task ended): the depth camera's colour view when that is the source, the
webcam otherwise.

Requests the app cancels (Manual mode, Disconnect) are recorded too, marked
`aborted`, with an `ai_stopped` event giving the reason. Each new task starts
the model with a fresh conversation, so an earlier task's positions are not
reused.

**When video is recorded** (Aaran, 2026-10-08): only while an AI task runs. The
page tells the dev server when a task starts and ends, and every 15 s that it
still runs (`POST /session-log/recording`, behind the same access rule as the rest
of `/session-log`); the dev server passes that on to the recorder on
`127.0.0.1:8002`, which takes it from programs on this PC only. Between tasks both
cameras are still read, but only their last 5 s are kept, in memory, so a
recording starts 5 s before its task; it ends 10 s after the task. A task whose
page goes quiet (closed, crashed, the dev server stopped) stops recording 3
minutes after its last word; one that never ends is cut at 60 minutes. Before
2026-10-08 the recorder ran around the clock: 56 GB on 2026-10-05, a day with no
task.

**How much:** while a task runs, about 2 to 5 GB an hour of task time: the depth
camera 1.0 to 3.8 GB/h (median 1.9), the webcam up to 1.7 GB/h (measured on the
2026-10-04..06 segments). A typical task of 30 s to 3 minutes, with the 15 s
around it, is about 25 to 270 MB. Recording pauses (nothing is deleted for it)
while the drive has less than 20 GB free.

**Kept for good** (Aaran, 2026-11-17: everything is training data now). Nothing
is deleted by itself any more: not the video, the per-task clips, the training
datasets (`back end/datasets/`, see Training data) or the rotated logs. Until
then the recorder deleted video older than 7 days when it started and every hour
(`back end/VideoRetention.py`); recorder `task-video-v3` runs no such pass, and
the dev server replaces an older recorder by itself (the version check below).

What stands in for it is a warning: once the drive the captures are on has less
than 50 GB free (`SO101_DISK_WARN_GB`), the bridge's `GET /health` carries
`"disk": {"low": true, "warning": ...}` (and `free_gb`, `total_gb` always), the
recorder's `127.0.0.1:8002/health` the same, and a `WARNING Low disk space` line
goes to the bridge's `api-error.log` (and the recorder's log) when it first goes
low, every 30 minutes while it stays low, and once when it recovers
(`back end/DiskSpace.py`).

Room is made by hand, and only by hand, with `back end/Prune.py`. With no
arguments it shows what there is (size of the captures, the video, the
calibration archives, the datasets, the rotated logs) and deletes nothing;
`--older-than DAYS` lists what is older, of `--what video,datasets,logs`
(default `video`), and `--delete` deletes that and logs every file in
`captures/prune.log`. It never deletes `selfcal/` or `desk_remeasure/` (any path
with either folder in it is refused), the text logs above, `images/` and
`depth/`, the AI's photos, a live log, or anything outside `captures`, `datasets`
and the log folders; links and junctions are not followed.

```powershell
python "back end\Prune.py"
```

```powershell
python "back end\Prune.py" --older-than 60 --what video
```

Video is pruned by `VideoRetention.py`'s rules: the recorder's segments with
their frame indexes and the per-task clips with their sidecars, once both the
time in the name and the last write are older than asked. Video you want to
keep through any prune is kept by name: `captures/video_keep.txt` lists it, one
path relative to `captures` per line (a glob allowed, `#` for a comment).
`back end/KeepVideo.py` fills it: with no arguments it lists the video around
every servo fault and protection trip the bridge recorded
(`bridge_events.jsonl`; 10 minutes before to 2 after, both cameras), `--write`
adds it to the list, and `--at "2026-10-03 10:00"` names a moment of your own.
It copies, moves and deletes nothing. Moving video into a folder that is not a
day (`captures/keep/`) keeps it too. A dataset episode with a file named `KEEP`
in its folder is kept the same way.

```powershell
python "back end\KeepVideo.py" --write
```

The dev server starts the recorder with itself and on every page load; a second
copy exits. When the running recorder reports another version than
`back end/RecorderVersion.json` (or none, like the around-the-clock recorder
before 2026-10-08), the dev server starts the current one with `--replace-older`,
which stops the old one first. `SO101_RECORDER=0` turns the recorder off.
Automated test browsers are kept out of the record and of the recording.

**Logs:** the bridge's `AI Controlled WebApp/api-output.log` no longer gets the
camera frame and status polls or `/health` (some twenty lines a second: 337 MB in
26 h before). Every launcher rolls the earlier log over to
`api-output.<YYYYMMDD-HHMMSS>.log` (past 20 MB, or every start for the PowerShell
launchers) and keeps every one of them, whole (`back end/LogRotation.py`; until
2026-11-17 only three were kept and a big one was cut to its last 20 MB). The
camera SDK's `back end/Log/OrbbecSDK.log.txt` is rolled over the same way past
10 MB when the bridge first opens the camera. Old rotated logs go only with
`Prune.py --what logs`.

```powershell
python "back end\ReviewRecording.py" timeline --from 13:08 --to 13:12
```

```powershell
python "back end\ReviewRecording.py" sheet --from 13:09:40 --to 13:10:30 --every 5
```

`timeline` lists prompts, model traffic (with token counts and model loads),
measurements, snaps, approvals, task ends, bridge events, the recorder's tasks and
recordings and video segments in order; `frame --at 13:09:47` and `sheet` pull
video frames by time.
`back end\TestSessionRecording.py` covers the recorder (including a bridge
restart), the logs and the review tool; `TestTaskRecording.py` the recording
around tasks (and that its supervisor deletes nothing), `TestVideoRetention.py` the
old-video pass, `TestPrune.py` the manual prune (never `selfcal/`) and the disk
warning, `TestLogRotation.py` and `TestBridgeRecordingFiles.py` the logs and
capture names.

---

## Training data

Every session is recorded as training data, by itself (Aaran, 2026-11-17: no
data collection by hand and nothing to label). The bridge's recorder
(`back end/DatasetRecorder.py`, wired in by `DatasetBridge.py`) writes an
**episode** for each AI task (the page's start signal to its end), each stretch
of manual motion (a jog, a slider, Home: until 3 s still) and each hand-guided
move. It runs in its own two threads: a sampler reads the arms' last positions
and goals and the camera's newest frame at 10 Hz, a writer encodes. The 30 Hz
control loop never calls into it, and past 4 s of frames in flight a frame is
dropped and counted rather than waited for (`TestDatasetRecorder.py` checks a
30 Hz loop beside a writer encoding flat out stays on time).

Each episode is a folder `back end/datasets/<YYYY-MM-DD>/<HHMMSS_mmm>_<kind>/`
(git-ignored), schema `clancy-episode-v1`:

| File | What |
|---|---|
| `episode.json` | kind, task, AI framework (`base` or `spatial`), times, both arms' servo ranges, camera intrinsics and pose, counts and drops, the automatic outcome, any optional thumbs |
| `frames.parquet` | one row per 10 Hz tick: both arms' present, goal and command positions (raw servo steps), grasp hold, torque, motion, and which colour and depth frame goes with it (`frames.jsonl` while it records) |
| `rgb.mp4` | the depth camera's colour view, 640x360 H.264 |
| `depth.mkv` | its aligned depth, 320x180, 16-bit millimetres, lossless, 5 fps |
| `events.jsonl` | the app's events meanwhile: prompts, replies raw and parsed, the grasp plan and choice, retries and their reasons, the task end, bridge faults |
| `model_calls.jsonl` | every model request and reply in the episode (`ai.jsonl`, `grounding.jsonl`, `spatial.jsonl`), with their images (hard links, no extra space) |

**Outcome labels are automatic** (`back end/EpisodeOutcome.py`, rules
`auto-label-v1`): the app finishing the grasp (lift done, jaws holding) is a
strong success; the grasp retry giving up, a servo fault, an E-stop, a timeout,
a camera gate or a refused move is a strong failure; the AI saying it is done is
a weak success; a stop, a new task or Manual mode is `interrupted`; manual and
hand-guided motion is `demo`. Settings > Training data shows the last episode's
label; the Good and Bad buttons and the note there are optional extras kept
beside it, never asked for, and nothing reads them.

**How much:** about 0.4 GB per hour of episode (measured on the 2026-11-14
depth-camera video and real `/locate` depth: colour 0.09 GB/h, depth 0.31 GB/h,
rows 0.02 GB/h; more with a lot of motion, perhaps 1 GB/h). The session video
above, 2 to 5 GB per hour of task, is separate. Below 10 GB free the frames
pause (events are still kept) and Settings says so.

Settings > Training data turns it off and on (kept in
`back end/datasets/settings.json`; on by default) and shows the episodes and
their size on disk. `SO101_DATASETS=0` keeps a bridge from recording at all;
the test suites never record (only a bridge run by uvicorn does). Episodes go
only by hand: `Prune.py --what datasets --older-than DAYS --delete` (a `KEEP`
file in an episode keeps it).

**For LeRobot** (SmolVLA, ACT and the rest): `back end/LeRobotExport.py` writes
the episodes as a LeRobotDataset v3.0: `meta/info.json`, `stats.json`,
`tasks.parquet`, `meta/episodes/`, `data/`, `videos/observation.images.front/`,
state and action for both arms (12 values, `right.shoulder_pan.pos` ...) in
lerobot's SO-101 units (`--units m100`, the default: each joint's range as -100
to 100, the gripper 0 to 100), with the outcome, framework and source episode
as extra `clancy/*` columns, depth beside it with `--depth`. The lerobot
package is not installed on this PC, so the format is written to its
specification and checked by `TestLeRobotExport.py`, not yet by lerobot itself.

```powershell
python "back end\LeRobotExport.py" --kinds ai_task --outcomes success
```

**Training on it** (`back end/training/README.md`): `ExportPointingSft.py` turns the
recorded measurements into a fine-tuning set for a pointing model, labelled by
the record alone (tiers from "a strong success confirmed it" down to "the
locator's own label"); `EvalPointing.py` compares Base Qwen and Qwen + Spatial
on a fixed test set of held-out days (task success, retries, pointing error in
cm through the recorded depth); `PointingReward.py` is the reward for tuning by
reinforcement, from depth masks and automatic outcomes; QLoRA recipes for the
RTX 5090 and the Ollama import are there too. Nothing there downloads or installs
anything: its README lists what would be needed, for approval.

```powershell
python "back end\training\EvalPointing.py"
```

### AI framework: Base Clancy, Clancy Quick, Clancy Dual, Clancy + Spatial, Clancy + SmolVLA or Clancy + π0.5

Settings > AI framework (and the picker under the AI tab's task box) picks how
an AI task runs (kept in this browser; the task log says which one each task ran
on, and so does its training-data episode). The stored values are `base`,
`quick`, `dual`, `spatial`, `skills` and `pi05`:

- **Base Clancy** (the default): the task loop, one move at a time. It finds objects
  the way Clancy Quick does and runs every move without approval.
- **Clancy Quick** (`quick`): the model points at one item at a time, the bridge
  measures it, and the model writes the arm's whole route, which runs without approval.
- **Clancy Dual** (`dual`): the model plans one task for both arms, and the bridge runs
  both arms' routes at once, without approval.
- **Clancy + SmolVLA** (`skills`) and **Clancy + π0.5** (`pi05`): the Qwen +
  Skills pipeline (`back end/SkillRunner.py`). The bridge runs the task: Qwen
  picks each skill and points at its target, a learned skill policy proposes
  short action chunks, a gate checks each one, and only the arms' own checked
  commands move anything; any doubt hands the task back to Base. The two differ
  only in the skill policy (SmolVLA, or Physical Intelligence's π0.5), each with
  its own policy server and its own typed sign-off; without the sign-off a run is
  dry, and π0.5 only runs dry until a fine-tuned checkpoint exists. See
  `back end/training/README.md`, section 8.
  **Split reach** (Settings > AI framework, on by default for both, with a
  standoff of 2 cm that can be set from 1 to 6; `back end/SkillReach.py`):
  before a pick, place or push whose target Qwen and the depth camera placed in
  3D, the bridge's own IK takes the hand to a pre-pose that standoff from where
  contact begins (above the grasp spot, above the place spot, or behind the
  object along the push), and the policy starts from there. The pre-pose is
  planned by the bridge and sent as the arm's ordinary tip move (`send_ik`, with
  every check and the throttle's speed); out of reach or refused, the task goes
  back to Base, and a dry run only plans and shows it. The strip in the Motion
  panel shows the two phases, "Reaching (IK)" then "Policy", and each skill's
  times (planning, reach, settle, chunks) are kept in
  `captures/<date>/recording/skills.jsonl` (kind `skill_phases`) and in the
  episode's events.
- **Clancy + Spatial**: after the bridge measures the objects (`/locate`), a
  pointing stage asks a vision model for one point on the task's object and one
  where the gripper should close, in strict JSON on the locator's 0-1000 grid with
  a confidence each (`back end/SpatialGrounding.py`, `POST /spatial/point`). The
  bridge lifts both to 3D with the same depth frame `/locate` measured. Then
  (`src/lib/SpatialGrounding.ts`): if the locator picked a task object and the
  point lies on it (within 3 cm of its footprint), it is **verified**; if the
  locator picked none and the point lies on one measured object (within 4 cm),
  that object becomes the task object (**seeded**, read as a desk object); a
  confidence below 0.5, no depth at the point, a point off the locator's pick or
  on nothing, or any failure **falls back** to Base and the log says why. It runs
  only on a depth-camera capture with a verified camera and a task that names an
  object. It never invents a position: the task object is always one the bridge
  measured, and the GRASP PLAN, reach, collision routes and motor protection
  check everything after it as in Base. The grasp point is checked against the
  object and kept in the record, not used to move the plan.

The pointing model is the task's own model unless Settings > AI framework >
Pointing model names another (for example a pointer fine-tuned on Clancy's own
episodes, see `back end/training/README.md`). Every call is kept in
`captures/<date>/recording/spatial.jsonl` (prompt, image, raw reply, result,
depth) and in the episode. `back end/SkillPolicy.py` is where a learned skill
plugs in, under the same rule: it only proposes, its gate (`CheckChunk`) comes
first, and the bridge's own checks still decide; `GET /spatial/skills` lists the
skills and which are ready. Tests: `TestSpatialGrounding.py`,
`TestSpatialGrounding.mjs`, `TestSpatialGroundingUi.mjs`, and for the skills
frameworks `TestSkills.py`, `TestSkills.mjs`, `TestSkillsUi.mjs`,
`TestAiFrameworkPickerUi.mjs`.

---

## Motion control

Every move (slider drag, IK send, Home) is planned as a route (contact does not
block it at present, see [Safety](#safety)) and runs
through one closed-loop velocity follower. A straight line in joint space, chopped
into legs by the planner, is flown at one steady speed through its waypoints; a joint
ahead of the others eases off gently, and stops only at the edge of its checked room.
Moving joints are synchronized: the
joint with the longest time to go runs at the throttle's cruise speed and the
others are slowed to arrive with it, so the arm follows the checked straight
line between waypoints. Intermediate waypoints are passed without stopping; the
slow-down zone applies once at the route end, where every joint is parked in
position mode. Because a loaded joint can overshoot a waypoint it flies past,
each route edge is checked that far past the waypoint, a joint that runs ahead
is eased off, and near a waypoint no joint goes faster than it can stop inside
that checked overshoot. Where the overshoot cannot be checked (next to an
obstacle), the arm passes that waypoint slowly instead. In open space a straight
move is a single edge, so the arm cruises. Details: `Cad/BasketAvoidance.md`,
Execution.

Targets are clamped to each joint's configured limits. **Measured positions are
not** — a hand-posed joint can legitimately sit outside its limits, and the
controller has to see where it is. Nothing drives it back in on its own: only a
commanded move (its slider, or Home) does, planned
like any other. The state reports such a joint
(`servos.<name>.outside_limits`), and Hold and a limit change say so in their
status. Narrowing a limit past a joint that is holding leaves it holding where
it is (it used to drive the joint into the new range, 150 steps in the audit's
reproduction). A joint outside its arc is read on the side of what it is held
to or routed from: in the middle of its excluded window two raws a step apart
used to read a turn apart, so a wrist roll hand-turned there and held coasted
the whole arm on a step of jitter (2026-10-08; hold-v4).

Homing shares the follower but is capped at a lower speed, since it drives every
joint at once. Home brings all six joints to their saved values, the wrist roll
and the gripper included (until 2026-10-12 it left the roll where it was). The
arm and the roll go on one checked route. The gripper opens on the way, as a tip
move's opening does, but closes only once the arm has arrived: the route's last
stage moves nothing but the jaws, so a jaw stopped by something becomes a grasp
hold instead of a stall trip that coasts the arm (Home used to close the jaws
mid-route). A gripper holding an object (a grasp hold: a close that something
stopped) is left as it is, neither opened nor closed further, and the status
says "Home: gripper left holding the object". Stop, Hold and Coast before the
close cancel it. Set Home saves all six, so save it again if the roll or the
jaws were somewhere you do not want Home to bring them back to.

**Hold** (the torque toggle) points every joint at where it physically is, arms
the motion profile, and only then energises — so it locks the arm where it
stands and is safe to press after hand-posing a coasted arm, also with a joint
outside its slider limits (until 2026-10-07 Hold drove such a joint to its limit
at up to 160 steps/s, unchecked). The page sends which button it showed
(`toggle_torque` with `enable`), so Hold pressed while holding stops a motion and
holds instead of coasting. Holding where it is includes the grip: a stop that
holds (Stop and hold, Hold pressed while moving, a route stopped by a changed
scene) re-applies a grasp's 8-step squeeze instead of letting it go; Coast and
the emergency stop release it. Stop and hold goes over HTTP (`POST /motion`)
when the bridge socket is down, and a `POST /motion` move that arrived before a
Stop is cancelled by it, as a queued socket command is.

### Hand guiding

**Hand guide** (Manual mode, the Motion panel's sixth button) lets you move the arm by hand: the shoulder, elbow and
wrist carry their own weight, so they stay where you leave them, and the base (pan), the wrist roll and the gripper go
limp like Coast, with a little help in the direction you move them on slow, steady moves (about 30 % less force in the
simulation; quick moves feel exactly like Coast). It works from this PC or any device with the arm password. The design,
its numbers and its simulation are `docs/HandGuide.md`; the code is `back end/HandGuide.py` (the law),
`back end/GuideBus.py` (the bus), `back end/HandGuideCalibration.py` (the calibration) and the bridge's `HandGuide*`
methods.

- **First, calibrate it once** (the button reads **Calibrate guiding** until then; again from Settings, Hand guiding):
  about 2 minutes, the shoulder, elbow and wrist sweeping slowly through a stretch of their range (each excursion checked
  against the basket and the cart before anything moves). The wrist roll and the gripper stay still and keep what the last
  calibration has for them, or built-in values with no friction assist. Keep clear with a hand ready. It saves `back end/hand_guide_calibration.json` only
  if every check passes, and the button says why when not. A changed servo setting or zero pose asks for it again.
- **Start**: with the arm holding still, press **Hand guide** and keep your hands off for 2 s while it checks that it
  carries the arm. Refused, with the reason, if the servo supply reads under 8.5 V (or the servos disagree by 0.5 V),
  a servo is at 50 C, the arm moves or is outside its slider range, or the calibration does not fit.
- **Stop**: **Hold here** (the same button), Stop and hold, or Hold: the arm holds exactly where it is.
- **Anything going wrong makes the whole arm go limp** (a servo not answering or restarting, the USB cable, a servo at
  55 C, the supply under 7 V, the control loop pausing, the model check, a fall, too fast), and so does the
  **Emergency stop**, which says "the arm drops" while guiding. **Keep a hand on or under the arm.**
- The page that started it keeps it going: if it closes, or a phone's screen sleeps, for 3 s the arm holds where it is.
  A gripper holding an object keeps its grip. Moves, Home, Set Home, limit edits, camera captures and AI tasks wait for
  Hold here; switching to AI mode holds first.

```powershell
python "back end\TestHandGuideLaw.py"          # the law on the offline plant (--full: all 323 scenarios)
python "back end\TestHandGuideCalibration.py"  # the calibration on the plant
python "back end\TestHandGuideBridge.py"       # the bridge on the fake servo bus
python "back end\TestGuideBus.py"              # the transport and the Present_Load sign
node "AI Controlled WebApp\TestHandGuide.mjs"  # the page's button, strip and gate
```

`GET /servo/dump` (this PC, or with the arm password) returns every servo's registers 0..70, read only, for the first
hardware session's register check (docs/HandGuide.md 9, S1).

`back end/test_bridge_home.py` covers this against a simulated motor bus, and
`back end/TestHomeRollAndGripper.py` Home's wrist roll and gripper (the opening on the way, the close after arrival, a
held object, a stop before the close) on the servo model with the real planner:

```powershell
python "back end\test_bridge_home.py"
python "back end\TestHomeRollAndGripper.py"
```

---

## Safety

- **In the default mode (Base Clancy) the AI moves the arm on its own**, without
  approval, and so do Clancy Quick and Clancy Dual. In Clancy + Spatial each proposal
  waits for you to click Approve or Block, unless Auto-approve is on. The SmolVLA and
  π0.5 modes run their own moves only after your typed sign-off.
- Proposals are re-checked against the app's own IK before they are sent;
  unreachable targets are sent back to the model to revise, up to 4 times.
- **Most contact does not block a move at present.** `ContactRefusals` in
  `back end/RouteRunner.py` is `False`, so the bridge does not refuse or stop a move
  for contact with the cart, mast, camera head, a standing other arm or measured
  obstacles, or for the rearward limit. Clancy Quick and Clancy Dual routes get a
  contact risk score; in Base Clancy the page only logs a warning. The contact,
  obstacle and rearward rules in the rest of this README apply as written only when
  it is `True`. Joint limits, reach, motor protection and the stops always apply.
- With it `True`, every target pose and every route is checked against the CAD surfaces of the
  cart, mast and camera head, including tracking error and independent joint
  progress. The collision model has no height floor: manual targets outside
  the basket are allowed where the whole arm clears (AI targets have the desk
  floor below).
- The top tray's front wall sits in the model where the head depth camera sees
  it (rim at display Y 22.1-23.3, 2.39 cm nearer the robot than the CAD;
  `FrontWallCorrection` in `back end/BasketSurface.json`).
- With `ContactRefusals` `True`, no reach may put any part of the arm behind display
  Y -30 (the rearward limit). There is no centre-of-mass or tipping check: it was replaced by that
  limit on 2026-09-28 (`back end/TestRearwardLimit.py` asserts its masses and
  footprint are gone). Details: `Cad/BasketAvoidance.md`.
- Stop and hold, Hold/Coast, disconnect and Emergency Shutoff run ahead of any
  command still queued or planning: a route still being planned is cancelled
  at its next check instead of starting and then stopping, and commands sent
  before the stop never run. Set Home, a joint-limit change, a current-angle
  override and Home itself wait until the arm has stopped.
- A route checked against a measured scene stops and holds (torque on) when that
  scene changes or expires mid-route, or the configuration changes; until
  2026-10-07 these coasted every joint, dropping the arm. A scene that would
  expire before the route can finish is refused at the start, and `/locate`
  refuses while such a route runs. Home and manual moves are never bound to a
  measured scene.
- An arm parked inside an obstacle's margin, or lying on the basket rim after a
  coast, can still be moved: the first leg may not come any nearer (or press more
  than 3 mm further in) than the arm already is. Deeper overlap is refused.
- Grasps approach via a checked overhead waypoint or a measured shelf's checked
  side pregrasp, then close before lifting or withdrawing.
- The desk itself is not in the collision model, so AI targets, and the
  gripper's lowest point in their pose, may not go more than 1 cm below the
  table surface (`TableZCm` in `WorkspaceFrame.json`, -2.3 cm, measured
  2026-09-28) anywhere outside the top tray's open top (`BasketTrayBoundsCm`:
  Y less than 23.3); such proposals are refused and sent back to the model, except in
  Base Clancy, where they only warn. The
  whole cart's bounds reach Y 29.1 over the desk, and once the tray's wall moved
  they exempted low desk targets in front of it, so they are not used for this.
  A task on a measured support uses its local floor and occupied geometry.
  The bridge receives the scene identity, not client-supplied obstacles, and
  checks full CAD arm sweeps against the registered obstacles on every route,
  including detours. The gripper and carried object must also stay in observed
  free space or the permitted target-contact envelope. Unknown space elsewhere
  along the arm is not independently certified clear; observed obstacles are
  still checked against the full arm. Scene contact cannot use the basket's
  start-overlap relief. Missing, stale or superseded scene identities refuse
  dispatch, and scene invalidation stops an active route.
  The robot is left out of its own scene: the cart, basket and mast, and the
  arm where it stood for the capture, with every point within 2 cm of its CAD
  link boxes (its own points lie up to about 2 cm outside them: calibration and
  CAD error). A real board that close to the arm is left out too. Where the
  wrist and the gripper stood is "known" space (taken as free for the gripper)
  only 0.5 cm around their boxes, as axis-aligned boxes: enough for the arm to
  leave its own place, while the space cut out beyond that is unknown, not free
  (`SceneGeometry.KnownArmMarginCm`; until 2026-10-08 it was the whole 2 cm, and
  a board 0.5 to 1.9 cm beside the gripper was cut out and declared free). Still
  open: a board within 2 cm of the forearm or upper arm is invisible to their
  checks, and the boxes of turned parts still declare some free space around
  the gripper (PROGRESS.md, audit 1 IM1).
- Protection coasts the arm on lost feedback, a fault bit or heat, so a false
  alarm drops it. Three causes found and fixed on 2026-09-28:
  - Connect closes the servos' EEPROM lock, as Hold does. Its Goal_Position seed
    switches torque on, and with the lock open every Operating_Mode change is an
    EEPROM write whose status packet takes 20-40 ms, past the SDK's 34 ms
    timeout, so the first route after a connect tripped "motion write failed".
  - Position, status and temperature reads retry once: a single dropped packet
    is not a lost servo, and a silent one still trips.
  - An over-limit temperature is re-read before coasting (a lone 83 C byte on a
    28 C servo once dropped the arm); contradicted reads show in
    `state.protection.glitches`.

  A gripper that closes on an object is held there with a bounded 8-step
  squeeze instead of tripping the stall check, which coasted the arm on a grasp
  (`back end/MotorProtection.md`, Grasp hold).

  A control frame over 750 ms late trips only while something moves; an arm
  holding still through it is read again and goes on holding (2026-10-04 23:11 UTC, 16:11 local:
  a 1.56 s delay with nothing moving coasted and dropped the arm;
  `back end/MotorProtection.md`, Delayed control frames). Every frame 300 ms
  late or long is recorded as `control_stall` with what it waited for (the motor
  lock and who held it, the frame's own steps, or the CPU), and the running
  bridge writes every thread's stack to `control_stalls.log` beside
  `bridge_events.jsonl` when a frame is 0.5 s overdue.

  `GET /bus/stats` counts servo transactions, failures and slow replies.
- Motion profiles are capped in firmware terms on every write (acceleration 51,
  Hold profile speed 200 — 20% of full scale; route speeds at each joint's 100%
  ceiling, at most 1750 steps/s, see `Cad/MotionSpeed.md`).
- **Emergency Shutoff** cuts torque, disconnects, and closes the socket.

### Using Clancy from another device

The bridge (port 8000) and the web app (port 5181) listen on every interface,
so a phone or laptop on the LAN or on Tailscale can open Clancy. Who may do
what (`back end/RemoteAccess.py`, and `scripts/RemoteAccess.ts` for the web
app's own routes):

- **This PC needs nothing.** Clancy opened at `http://127.0.0.1:5181` or
  `http://localhost:5181` works exactly as before: no password, and the arm
  connects by itself when the bridge comes up. Opening the PC's LAN address on
  the PC itself counts as another device.
- **Any other device needs the remote password**, for everything except
  `GET /health`: commands, the arm's state, the depth camera's pictures of the
  room, the notepad, the serial ports, and the web app's model, session-log and
  bridge-launch routes. With no password set, other devices get nothing.
  Without it, the web app gives another device only the page itself (its
  scripts, styles, fonts and robot models), so the page can ask for the
  password; none of the web app's other files. Vite's "open in editor" route,
  which starts an editor on this PC, answers only this PC's own Clancy page.
- **A web page from any other site is refused**, password or not: the bridge
  and the web app's routes take browser requests only from Clancy's own page,
  so a page you happen to have open cannot drive the arm through
  `ws://127.0.0.1:8000`. To the bridge, Clancy's page is the one on port 5181
  (or 5180) of the address it asked; `SO101_DASHBOARD_PORTS` (comma-separated)
  on the bridge adds others, for example Vite's default 5173 from
  `npm run dev:web`.
- **Nothing connects the arm or turns its torque on by itself from another
  device.** Opening Clancy there shows the arm, but only its Connect button
  connects it (connecting energises the servos where the arm is).
- **A deliberate disconnect holds everywhere.** After Disconnect or a page's
  Emergency stop, from any device, no page connects the arm again by itself,
  this PC's included, until someone presses Connect. The bridge keeps this in
  `back end/ConnectIntent.json`, so a restarted bridge still knows. Stopping
  the launcher with `Ctrl+C` is not a deliberate disconnect: the next start
  connects as it always did.

Set the password on this PC, in the `back end` folder:

```powershell
python SetRemotePassword.py --generate
```

That makes a strong one (`abcd-efgh-jkmn-pqrs`), stores it and prints it once.
`python SetRemotePassword.py` asks for your own instead (at least 10
characters, typed twice). `--status` says whether one is set; `--off` removes
it, and other devices are refused again. Only a salted scrypt hash is kept, in
`back end/RemotePassword.json`, which is git-ignored and never committed. The
bridge and the web app read it again on their next request: no restart. After
a new password, every device is asked for it at its next request.

Use the phone:

1. Open `http://<the PC's address>:5181`: its LAN address (for example
   `http://192.168.1.20:5181`) or its Tailscale address (for example
   `http://100.101.102.103:5181`). Use the address, not the PC's name: the web
   app refuses host names it does not know.
2. Enter the password in the **Arm password** card. The browser keeps it, so
   this is once per device; Settings, **Forget the arm password** removes it.
   "Not now" leaves a **Locked** button in the top bar.
3. Press **Connect** when you want the arm on. Emergency stop, Stop and hold,
   Hold/Coast and Disconnect work from the phone too.

Five different wrong passwords from one device lock it out for 10 minutes (the
right one too, meanwhile); the same wrong one sent again counts once. Refused
devices are written to the bridge's error log and to `bridge_events.jsonl` as
`remote_access`. A program on another device puts the password in an
`X-Clancy-Password` header, on HTTP and on the `/ws` handshake alike.
Requests that come through a proxy (they carry `X-Forwarded-For` or the like)
are never this PC and share one lockout, whatever address they claim; the
launchers start the bridge with `--no-proxy-headers`, so the address it sees is
the real one.

On the wire: other devices talk to the PC over plain HTTP, and the page sends
the password with every request it makes to the PC. Over Tailscale (the 100.x
addresses) that traffic is encrypted by WireGuard. On a plain LAN or Wi-Fi it
is not: anyone who can watch that network can read the password (and the camera
pictures) and use it. So prefer the PC's Tailscale address on other devices,
set a password only if you use one, and on a network you do not trust run
`python SetRemotePassword.py --off` (other devices then get nothing) or set a
new password afterwards. The web app takes the password off every request
before passing it on, so its `/ollama` and `/depth-server` proxies never
forward it to Ollama or the depth server, which may be another host.

---

## Testing

```powershell
python RunAllTests.py
```

runs every suite offline, one at a time (about an hour): `tsc` on the app and on
`vite.config.ts` + `scripts/`, every node suite in `AI Controlled WebApp`
(`Test*.mjs`), every browser suite (the Playwright ones, in headless Edge),
every `back end/Test*.py` and `test_bridge_home.py`, and the two CAD checks in
`Cad/` (with `Cad/.venv`'s Python, see `Cad/ReadMe.md`; they never rewrite the
reports in `Downloads/SO101Cad`). `--lanes py,cad,node,ui` picks lanes,
`--only TestSafety.py,TestGraspPlan.mjs` picks suites, `--parallel` runs the
Python and node lanes side by side. Logs and a summary table go to
`back end/TestArtifacts/RunAllTests/<tag>/` (`Summary.md`); each suite is
**pass**, **fail**, **timeout**, **recording missing** (below) or **not set up**
(a CAD check without `Cad/.venv`). A failure is **known** when every check that
failed is one `KnownFailures` in `RunAllTests.py` lists for that suite by name
(today TestSelfCalibration's two table mappings, the two 2026-09-28 replays
below and TestLiveJointLimits' wrist roll window, which the committed
`gui_limits.json` still has around the roll's zero pose, each with why and who
decides): those do not fail the run, a new failing
check in the same suite does. A browser suite that fails is run once more and,
passing then, is reported **flaky** (both logs kept). The run's exit code is 0
when every suite passed, was known or was flaky.

Nothing real is touched: the depth camera, the session recorder and Ollama's
autostart are off, every service URL points at a closed port, session records go
to `back end/TestArtifacts`, and `TestRouteCheckPool` starts 2 workers
(`SO101_TEST_ROUTE_WORKERS`). Each browser suite serves this checkout on its own
port, the first free one of 5191-5199, without `vite.config.ts` (whose plugin
starts the recorder, Ollama and the bridge) and with its cache in `dist/`
(`AI Controlled WebApp/UiTestLib.mjs`); its browser maps the live ports
(5180/5181, 8000-8002, 11434) to a closed port and uses a fake camera, so a test
can never reach the running app, the arm or a camera. `CadTestUrl` points a suite
at a test server of your own instead; a live port is refused.

**Replays of recorded data.** Some suites replay real recordings from
`back end/captures`, which git does not keep (`back end/RecordedCaptures.py`
finds them: `SO101_REAL_CAPTURES`, else this checkout's, else, in a git worktree,
the main checkout's). A replay whose recording is missing fails with
`RECORDING MISSING: <what>: <path>` instead of skipping (the 2026-09-13..10-02
recordings were deleted on 2026-10-03 and their replays then skipped silently for
days); `SO101_MISSING_RECORDINGS=skip` makes them skips on a machine that never
had them. The cart-move replays keep their two frames in git
(`back end/TestFixtures/CartMoved-2026-10-03`). Two replays fail this way now:
the 2026-09-28 droop captures (`TestCartMove`) and that day's failed-task
captures (`TestDepthCamera`) are gone; restore them, or retire those two tests.

**Timing.** A test that bounds a wall-clock time takes the fastest of a few runs
and scales its bound with how busy the PC is (`back end/LoadScale.py`; the node
suites scale by the cost of one IK solve), so a loaded PC does not fail it. The
browser suites give the 3D view's first load 2 minutes (`CadReadyMs`),
`TestNoScroll` measures each layout on a settled frame, and `TestTargetSnapUi`
retries a release whose half-second budget a busy PC made it miss (three tries).

## Configuration files

| File | Holds |
|---|---|
| `back end/Arms.json` | which arm each servo bus adapter drives, by USB serial number, and which arm is the primary one (the only one that connects by itself) |
| `back end/arm_geometry.json` | measured segment lengths and joint signs |
| `back end/home_preset.json` | the saved home pose, raw steps per motor |
| `back end/servo_offset_zeroing_backup.json` | the servos' Position Correction (reg 31) values before they were zeroed on 2026-09-12, plus the measurements that showed velocity mode ignores that register |
| `back end/servo_eeprom_limits_backup.json` | the servos' burned angle limits before they were cleared on 2026-09-11 (pan, elbow), for restoring |
| `back end/gui_limits.json` | per-joint travel limits and target reach caps |
| `back end/CollisionModel.json` | arm link envelopes, cart, top tray (`BasketTrayBoundsCm`) and mast bounds, the rearward limit and the tracking allowances (generated by `Cad/PrepareCollisionModel.py`) |
| `back end/RemotePassword.json` | the remote password's salted scrypt hash (`SetRemotePassword.py`): other devices need that password. Machine-local and git-ignored, never committed |
| `back end/ConnectIntent.json` | whether the arm was disconnected on purpose, kept by the bridge until an explicit Connect. Machine-local and git-ignored |
| `back end/hand_guide_calibration.json` | hand guiding's calibration (Calibrate guiding): the fitted gravity model, each joint's friction and velocity slope, whether torque-off floats, and the servo settings and zero pose it was made with. Per-arm data, like `CadAlignment.json` |
| `back end/RecorderVersion.json` | the session recorder's version, which the dev server requires the running recorder to report (`version` in `127.0.0.1:8002/health`), replacing an older one; bump it with every recorder change |
| `back end/BridgeVersion.json` | the bridge's code version, which the page and `RestartBridge.ps1` require the running bridge to report (`bridge_version`); bump it with every bridge change the page relies on |
| `back end/BasketSurface.json` | the cart and basket surfaces collisions are checked against, with the top tray's front wall moved to where the depth camera sees it (`FrontWallCorrection`) |
| `back end/OllamaOptions.json` | `num_ctx`, `num_batch`, `keep_alive` and the message layout every Ollama call sends, the app's and the bridge's alike |
| `back end/camera_calibration.json` | probe points and homography, or the automatic camera model (`pinhole_depth_v1` for the depth camera) |
| `back end/camera_calibration.cart-desk-2026-10-02.bak.json` | the calibration the 2026-10-02..10-06 recordings were taken with (the 2026-10-02 21:09 fit, its desk re-measured 2026-10-03), for the replay tests: a new calibration does not change what they replay |
| `back end/DeclaredSurfaces.json` | Optional support hints: a platform (`Kind` `platform`) or shelf (`shelf`, `BoardAboveZCm`), with `TopZCm` and `XRangeCm` / `YRangeCm` in the display frame. Depth can discover a local support without an entry; declared hints must still agree with measured depth. The bridge re-reads changes; the web app reloads with the file |
| `AI Controlled WebApp/src/lib/ReachEnvelope.json` | the right arm's tip reach with the cart parked, per tip height and wrist pitch, with and without the basket and body (`node TestReachEnvelope.mjs` checks it against the IK; `--write` saves it again) |
| `back end/qwen_notepad.md` | the AI's notes, kept across sessions until **Reset AI context** empties it. The file is tracked in git and the running app rewrites it |

`camera_intrinsics.json` is optional. Without it, clicked pixels are not
undistorted before fitting, which costs accuracy near the frame edges. Generate
it with `back end/calibrate_intrinsics.py`.
