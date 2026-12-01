# Training Clancy's models without collecting data by hand

Aaran, 2026-11-17: "I don't want to do any data collection on my end. The entire point of me using an LLM is to not
do data collection." So nothing here needs teleoperation, demonstrations or labels. Training data comes from three
places, in this order:

1. **Open datasets**: pointing and spatial question answering, plus public SO-100/SO-101 LeRobot datasets for VLA work.
2. **Clancy's own autonomous runs**, labelled automatically (self-supervised): every AI task is recorded as it
   happens (`DatasetRecorder.py`), and `EpisodeOutcome.py` labels how it ended from what the app and bridge already
   detect (the grasp retry, the task's end, faults).
3. **Synthetic data**: the objects the locator measures in depth, under their own labels (the `self_label` tier
   below). Rendering the CAD scene is planned, not built (step 7).

Nothing in this folder downloads, installs or trains anything by itself. What each step needs is listed at the
end, for approval. Everything below runs on the PC Rig (RTX 5090, 32 GB).

| Step | Script | Runs now? |
|---|---|---|
| 1. Open data: catalog and converters | `OpenDatasets.py` | the catalog yes; converters once a dataset is downloaded |
| 1b. The approved downloads, with size caps | `FetchOpenData.py` | yes (2026-11-18: PixMo-Points sample, RoboPoint slice, OpenSpaces) |
| 2. Clancy's pointing examples → SFT set | `ExportPointingSft.py` (`ClancyData.py`) | yes |
| 2b. Spatial questions from Clancy's depth measurements | `SpatialQa.py` | yes |
| 2c. Motion questions from Clancy's joint frames (forward kinematics) | `MotionQa.py` | yes |
| 3. QLoRA fine-tune of the pointer | `recipes/pointer_27b_qlora.yaml` + `TrainCapped.py` (run 2026-11-18), `recipes/pointer_8b_qlora.yaml`, `TrainPointerUnsloth.py` | yes (27B) |
| 4. Reward tuning (GRPO) | `PointingReward.py` | the reward yes; training needs installs |
| 5. Evaluation: Base vs Spatial | `EvalPointing.py` | yes |
| 6. Into Ollama and the app | `ImportTo27b.ps1` (`MergeLora.py`, `ConvertQwen35Gguf.py`, `CheckQwen35Gguf.py`) for the 27B; `ImportToOllama.ps1`, `recipes/merge_8b.yaml` for the 8B; `Modelfile.template` | after step 3 |
| 7. Synthetic scenes | (plan) | no |
| 8. A learned skill (VLA): Qwen + Skills | `TrainSmolVla.py`, `ScoreVla.py`, `SkillPolicy.py`, `SkillRunner.py` | yes, in `TrainingCache\venv-vla` |

`TestTraining.py` (in `back end/`) covers steps 1, 2, 4, 5 and 6 on a made-up session record, with no network and no model.

## 2. Clancy's pointing examples

`ClancyData.py` reads the session record (`captures/<day>/recording`). Each `/locate` gives the measured objects
with their boxes, which one the task query picked, the depth frame and the image. The app's events give each
task and its automatic outcome. Each example is an image, a phrase and a point, with a tier saying how far the
label can be trusted:

| Tier | What | 2026-11-17 count |
|---|---|---|
| `verified_success` | the task object the locator measured, in a task that ended in a strong success (the app finished the grasp, holding it) | 8 |
| `task_match_depth` | the locator's own task pick, measured in depth, in a task that did not end in a doubting failure (closed on nothing, lift empty) | 191 |
| `self_label` | every other object measured in depth, under its own label ("point at the mug") | 1,422 |
| `absent_by_locator` | the task object the locator did not find (answer: null). Off by default: the weakest | 100 |

The point is the box's centre on the 0-1000 grid that the Qwen + Spatial stage uses. The test set is fixed by
date: every fifth calendar day (`ClancyData.Split`). On the recordings up to 2026-11-17 that is 10-25, 10-30 and
11-14. A day never changes sides as days are added.

```powershell
python "back end\training\ExportPointingSft.py"
```

That writes `back end/datasets/sft/pointing-<time>/` (git-ignored): `train.jsonl` and `test.jsonl` with the
stage's exact prompt (`SpatialGrounding.Prompt`) and its strict JSON answer, the same in LLaMA-Factory's ShareGPT
layout, a `dataset_info.json`, and `summary.json`. Self labels are capped at half the training set
(`--self-label-share`), so the pointer doesn't just learn the locator's naming. Converted open-dataset rows mix
in with `--mix rows.jsonl`. On 2026-11-17: 352 training rows (6 verified, 170 task picks, 176 self labels) and
267 test rows.

**Honest limits.** Most labels come from the locator itself, the thing the pointer is meant to check. A pointer
trained only on them learns to agree with the locator, including its mistakes. That is why the tiers exist, and
why the open datasets come first. The `verified_success` tier is the only one a physical success confirmed, and
it grows only as Clancy completes more grasps (2 strong successes in 159 recorded tasks so far).

## 2b. Spatial questions from Clancy's own measurements

Aaran, 2026-11-18: the fine-tune should give "much better spatial reasoning", not only points. `SpatialQa.py` turns
every recorded `/locate` into questions the locator's depth measurements already answer, in the robot's frame
(+X the arm's left, +Y farther, +Z up): how far apart two objects are, the free gap between them, which is farther
left or closer to the robot, which is taller, how tall, how far from the base, within N cm of the base or not,
left or right side, which object is nearest another, and where an object is (x, y, z). Comparisons keep a margin,
labels must be unique in the frame, robot parts are never named, and the answer is one line of JSON
(`{"answer": ...}`). The split is `ClancyData.Split`, the pointing set's.

```powershell
python "back end\training\SpatialQa.py" export --out <folder>                       # train.jsonl, test.jsonl
python "back end\training\ExportPointingSft.py" --mix <folder>\train.jsonl ...      # into the SFT set
python "back end\training\SpatialQa.py" eval --rows <folder>\test.jsonl --replay qwen3.8:27b
```

On the recordings up to 2026-11-18: 1,952 training rows and a held-out 148 on the three test days. `Score` marks
a number right within 3 cm or 25%, a position within 5 cm on the desk, a name or word when it matches.

**Not there yet.** Questions about the gripper come from `MotionQa.py` (2c), which works the tool point out from the
recorded joints. Reach is asked as "within N cm of the base", not as the arm's true reach (that comes from the app's
IK). Free space is the gap between two objects' measured bounds, not a check that nothing unmeasured stands there.

## 2c. Motion questions from Clancy's own joint frames

Aaran, 2026-11-18: use the robot's recorded motion the way VLA data is used, but as Qwen questions. `MotionQa.py`
reads each route's 30 Hz joint frames (`route_timing.jsonl`), works out the gripper's tool point with the bridge's own
forward kinematics (an unconnected `BridgeController`: no serial port, no thread), and projects it into the image with
the saved camera model (`camera_calibration.json`). Days before 2026-11-07 use the stock gripper's tool point, later
ones the soft gripper's; only data after the camera model's fit (2026-10-14) is used. Frames come from the recorded
depth-camera video at the frame's time, from still frames between routes, and from the /locate captures.

| kind | question | answer |
|---|---|---|
| `gripper_point` | where is the gripper's tool point | `{"answer": [x, y]}` on the 0-1000 grid |
| `gripper_path` | where will it be over the next 2 s (5 points, 0.4 s apart) | a list of 5 points |
| `next_step` | what does the arm do next (move, lower, lift, close, open) | a step, from the gripper's open/close events and the tool point's motion |
| `task_done`, `progress` | did it succeed / how far through is it | from the automatic outcome labels |
| `gripper_distance`, `gripper_nearer` | how far is the gripper from an object / which object is farther from it | from the tool point and the measured objects |

```powershell
python "back end\training\MotionQa.py" export --out <folder> --frames <folder>      # train.jsonl, test.jsonl
python "back end\training\MotionQa.py" preview --day 2026-11-14 --route 0 --out <png>  # draw the projected arm to check it
python "back end\training\SpatialQa.py" eval --rows <folder>\test.jsonl --replay <model>  # scored with MotionQa.Score
```

On the recordings up to 2026-11-18: 932 training and 274 test rows (test days 10-25, 10-30, 11-14). Checked by
drawing the projected arm on 25 video frames and 14 captures: the point lands at the end of the jaws within about
10-20 px (the calibration's own holdout error is 7.7 px). Still frames and captures assume the arm did not move
between routes. The points do not use the pointing stage's JSON, because that prompt says never to point at the
gripper.

## 3. QLoRA fine-tune of the pointer

With LLaMA-Factory (command line, YAML):

```powershell
llamafactory-cli train "back end\training\recipes\pointer_8b_qlora.yaml"
```

- `pointer_8b_qlora.yaml`: Qwen3-VL-8B-Instruct loaded 4-bit (bitsandbytes), LoRA rank 16 on the language layers
  with the vision tower frozen, images up to about 853x480, batch 2 x 8 accumulation, 3 epochs. Expect 14-20 GB of
  VRAM, and well under an hour for a few thousand rows.
- `pointer_27b_qlora.yaml`: the 27B task model itself (Aaran chose it on 2026-11-18: "27B (qwen3.8)", the biggest
  that fits). Its original weights are `Qwen/Qwen3.8-27B` on Hugging Face (Apache-2.0, not gated, 55.6 GB, vision
  included), because Ollama's GGUF cannot be trained: fill `<BASE_27B>` with the repo or its local folder. It needs
  LLaMA-Factory from GitHub main (template `qwen3_8`) and transformers 5.8 or newer. Stop Ollama and the AI tasks
  while it trains. Start it through `TrainCapped.py` (below), not `llamafactory-cli` directly.

### The 27B run on 2026-11-18 (round 1)

```powershell
$env:HF_DATASETS_CACHE = "C:\Users\Aaran\.cache\hfds"   # the default path is too long for Windows
python "back end\training\TrainCapped.py" <filled pointer_27b_qlora.yaml> 0.82
```

- Data (`ExportPointingSft.py --repeat 2 --mix ...`, 4,536 rows): Clancy's pointing rows twice (704), spatial QA
  (1,200 of `SpatialQa.py`'s 1,952), motion questions (all 932 of `MotionQa.py`'s), RoboPoint 800, PixMo-Points
  600 (at most 3 instances, 15% with none), OpenSpaces 300 (`OpenDatasets.py sample` picks them, spread over images).
- QLoRA 4-bit, LoRA rank 16 on 496 language-model modules (116.7M parameters, 0.42%), vision frozen, batch 1 x 8,
  LR 1e-4 constant after 5 warmup steps. 12 s per step (about 1.5 s per sample), 23-25 GB of VRAM under the cap.
- Windows issues found on the first launches: the datasets cache path over 260 characters (fixed by
  `HF_DATASETS_CACHE`); the Trainer's gradient checkpointing call clashes with LLaMA-Factory's patch on transformers
  5.17 (`gradient_checkpointing: false` in the recipe; LLaMA-Factory still turns it on); and PyTorch's cache growing
  past the card, which Windows pages to system RAM, three times slower (`TrainCapped.py` caps it).
- `TrainPointerUnsloth.py` does the same with Unsloth (Python instead of YAML).

Fill `<EXPORT>` with the export folder. The key names follow LLaMA-Factory's examples as of late 2025: check them
against the installed version.

## 4. Reward tuning (GRPO): rewards from depth and outcomes, no human labels

`PointingReward.Score(reply, row, depth, intrinsics)` scores a pointing reply:

- **format**: the reply must be the stage's strict JSON. If not, the reward is -1.
- **presence**: +1 for a point when the object is there, or for null when it is not.
- **on object**: +1 when the point is inside the object's depth mask (`ObjectMask`: the box's pixels standing at
  least 1 cm above the surface ring around it).
- **distance**: up to -1 by the 3D distance in cm through the recorded depth (-1 at 10 cm).
- **grasp**: +0.25 when the grasp spot is on the object too.

The tier weights each row (a confirmed success counts most, self labels least). `PointingReward.TrlReward` is the
adapter for TRL's `GRPOTrainer` (`reward_funcs=[TrlReward]`, with the export's columns in the dataset). This suits
reinforcement better than SFT: the reward never says where the "right" pixel is, only whether the point lands on
what depth says is an object. So the pointer can do better than the locator's boxes. Run it after step 3, starting
from the SFT adapter.

## 5. Evaluation: Base Qwen vs Qwen + Spatial

```powershell
python "back end\training\EvalPointing.py"
```

It reads the session record and writes `back end/datasets/eval/eval-<time>.json`:

- **Tasks**, by the framework they ran on: count, strong successes, success rate among settled tasks, failed grasp
  attempts per task, model calls per task, minutes per task.
- **Pointing on the fixed test set**:
  - Base: the locator's task match rate. The locator is where the labels come from, so it is not scored against itself.
  - Qwen + Spatial: its own recorded calls, scored by how often the point is on the object and its error in cm,
    with both points lifted through the recorded depth.
  - `--replay <model>`: runs any pointing model on the test set now. It loads that model in Ollama, so only use it
    while Clancy is idle.

On the recordings up to 2026-11-17 (all Base so far):

| framework | tasks | strong successes | success of settled | retries / task | model calls / task | min / task |
|---|---|---|---|---|---|---|
| base | 159 | 2 | 0.224 | 0.006 | 1.66 | 2.78 |

| pointer (test set) | examples | found | on object | error cm |
|---|---|---|---|---|
| base (locator) | 45 check-ins | task match 0.511 | reference | reference |
| spatial (recorded) | 0 | no Qwen + Spatial runs yet | | |

The test set holds 23 task examples (2 verified, 21 task picks) on 3 days. The Spatial column fills in as Qwen +
Spatial tasks run (or with `--replay qwen3.8:27b` when Clancy is idle). `--tiers verified_success,task_match_depth,self_label`
adds every other object the locator measured on the test days (267 in all): larger, but labelled by the locator.

### Round 1 of the 27B (2026-11-18): qwen3.8:27b against clancy-pointer:27b

Same held-out sets, same code, both through Ollama (temperature 0, thinking off, the stage's JSON mode):

| set | metric | qwen3.8:27b | clancy-pointer:27b |
|---|---|---|---|
| pointing, 23 task examples | found / on object | 0.826 / 0.739 | 1.0 / 0.826 |
| | error cm, median (mean) | 0.24 (2.44) | 0.18 (4.62) |
| pointing, 267 with self labels | found / on object | 0.633 / 0.614 | 1.0 / 0.876 |
| | error cm, median (mean) | 0.49 (1.23) | 0.29 (5.03) |
| spatial QA (`SpatialQa.py`), 148 | accuracy | 0.446 | 0.601 |
| | number error cm, median | 11.0 | 5.0 |
| motion QA (`MotionQa.py`), 274 | accuracy | 0.558 | 0.748 |

By kind, the biggest gains were 3D position (`locate3d` 0.0 to 0.69), distance from the base (`range` 0.15 to 0.69),
height (0.14 to 0.43), left/right of each other (0.38 to 0.62), the gripper's distance to an object (0.18 to 0.68,
median error 12.0 to 3.7 cm) and the gripper point (0.53 to 0.75). A few went down: which is closer to the robot
(0.94 to 0.88), which object is nearest another (0.30 to 0.20), which is farther from the gripper (0.85 to 0.81) and
the next step (0.75 to 0.63, 16 examples).

Read with care: the pointing labels come from the locator, so "on object" partly measures agreement with it; the
pointer now answers every test example (none of them is absent), and the misses it used to skip raise the mean error;
the test sets are small (23 task examples: one is 4.3 points). Absent objects (null) were not tested.
The full table is `TrainingCache\eval\compare-baseline-tuned.md`.

## 6. Into Ollama and the app

### The 27B: `ImportTo27b.ps1`

```powershell
powershell -ExecutionPolicy Bypass -File "back end\training\ImportTo27b.ps1" -Adapter TrainingCache\runs\<run>\checkpoint-N [-SkipCreate] [-Force]
```

All on the CPU (the GPU can stay busy), about 11 minutes measured plus `ollama create`, about 110 GB of disk at the peak:
1. `MergeLora.py` merges the adapter into the BF16 base shard by shard (numpy only, never the whole 55 GB in memory).
2. `ConvertQwen35Gguf.py` runs llama.cpp's converter (`TrainingCache\llama.cpp`) with qwen35's tensor fusion turned
   off, so the layout matches the qwen3.8:27b blob Ollama already serves (current llama.cpp fuses `attn_qkv` with
   `attn_gate` and `ssm_beta` with `ssm_alpha`; Ollama 0.40.3's blob keeps them apart).
3. `llama-quantize` to Q4_K_M (Ollama 0.40.3 can't quantize a GGUF on create, and it rejects `ADAPTER` outright).
4. `CheckQwen35Gguf.py` compares it with the qwen3.8:27b blob (architecture, 866 tensor names and shapes, type mix).
5. A Modelfile with the new GGUF plus the projector blob qwen3.8:27b already uses (vision was frozen in training),
   qwen3.8's `RENDERER`/`PARSER`, and `ollama create clancy-pointer:27b` (refused if the name exists, unless `-Force`).

Done on 2026-11-18 for `runs\pointer-27b-r1\checkpoint-600`: 908 s with `-SkipCreate` (merge 171 s, convert 480 s,
quantize 226 s; 16.8 GB Q4_K_M), then `ollama create` in 44 s. To use it: **Settings > AI framework > Qwen + Spatial >
Pointing model: `clancy-pointer:27b`** (Base Qwen stays the default framework).

### The 8B

```powershell
powershell -File "back end\training\ImportToOllama.ps1" -Export <export folder>
```

This merges the LoRA into its base (`recipes/merge_8b.yaml`) and creates `clancy-pointer:8b`. There are two routes:
- Ollama imports the merged safetensors directly (`ollama create --quantize q4_K_M`). Check first that the
  installed Ollama converts Qwen3-VL.
- With `-Route gguf`, llama.cpp converts the language model and the vision projector (mmproj) and quantizes to Q4_K_M.

Both use `Modelfile.template` (temperature 0, the stage's limits). The script then runs the evaluation on the
fixed test set. Then pick it in the app: **Settings > AI framework > Qwen + Spatial > Pointing model:
`clancy-pointer:8b`**.

## 7. Synthetic data (planned)

- **Depth-mask examples** already exist as the `self_label` tier: every object the locator measured in depth,
  under its own label. Augmenting them is cheap and needs nothing new: crops, brightness changes, and mirroring
  with the point mirrored.
- **Rendered scenes**: the CAD model in `Cad/` plus the calibrated camera pose can render the desk with objects at
  known poses, giving exact points, masks and depth for free. It needs object meshes and a renderer: an
  `OpenDatasets`-style generator writing the same rows. Not built: worth it only if steps 2-5 show the pointer
  starving for variety.

## 8. A learned skill (VLA): the Qwen + Skills framework

Aaran, 2026-11-18: "another architecture with Qwen that has much better spatial reasoning and a VLA model that can do
simple tasks and interface faster with the AI while still drawing on qwen intelligence", and "experiment about small
VLA". Settings > AI framework > **Qwen + Skills** (off by default; Base Qwen stays the default). Since 2026-11-21 the
app names the frameworks after Clancy: Base Clancy, Clancy + Spatial, and this one twice, once per skill policy:
**Clancy + SmolVLA** (what "Qwen + Skills" below means; its stored value is still `skills`) and **Clancy + π0.5** (the
section "π0.5 as the second skill policy" further down). The pipeline:

- **System 2, slow** (`SkillPlanner.py`): Qwen looks once per subtask, names the next skill (pick, place, push, open or
  close the jaws, hand over, or "planner") and the arm, and points at the target on the 0-1000 grid; the depth lifts
  it to 3D. `clancy-pointer:27b` is asked when Ollama has it. Anything unsure hands the task back to Base.
- **System 1, fast** (`SkillPolicy.VlaSkill` -> `SkillPolicyServer.py`): the fine-tuned SmolVLA proposes one chunk
  of 30 Hz actions per look (24 of its 50 run, about 0.8 s, then it looks again).
- **The gate and the bridge** (`SkillPolicy.CheckChunk`, `SkillRunner.py`): the chunk smoothed first (a 5-action
  moving average: the policy's actions wobble 4-13 degrees apiece, the recorded ones 0-4), then every goal inside the
  arm's own limits, small steps (20 degrees for the first goal, the open data's leader lead; 5.3 after: a chunk is cut
  before a later jump), at most 35 degrees of travel per chunk (longer ones are cut), the tool point inside
  `SkillWorkspace.json`'s box, a confident policy (its samples agree) on input like its training data. Then only the
  arm's own checked commands: a waypoint route (`SendJointMotion`, certified against the basket, body, floor and the
  other arm; motor protection, the route monitor) at a 12% speed cap, and `move_servo` for the jaws. A failing chunk
  is dropped and the task goes back to Base. Stop, Hold, Coast, disconnect and the emergency stop end a run.
- **Split reach** (`SkillReach.py`, `SkillRunner.Reach`; Settings > AI framework, on by default for both skills
  frameworks, standoff 2 cm, 1 to 6): before a pick, place or push with a 3D target, the bridge's own IK takes the hand
  to a pre-pose that standoff from where contact begins, and the policy's chunks start from there. No retraining. The
  simulation it comes from (`sim/VlaTargetBench/RESULTS.md` on branch `worktree-agent-aef810de7f9e6b5cb`): an
  unchanged no-target policy from about 9% to 85-90%, the real SmolVLA from 54% to 86-88%, 7.5 s a skill (5.5 s with
  a 2 cm standoff and no stop before the first chunk). On the arm: the pre-pose is planned by the bridge
  (`PrePlanIk`) and sent as its ordinary tip move (`send_ik`: every check, the throttle's speed, not the skills' 12%);
  its tool point must lie in the skill workspace; out of reach or refused, the task goes back to Base and nothing is
  forced; the policy's first look follows the reach at once when it ended as planned at the pre-pose, else after a
  0.3 s settle; a dry run plans and shows it. The standoff counts from the hand's lowest (or leading) point, by the
  bridge's own collision boxes, not from the tool point as in the simulation. Each skill's times (planning, reach,
  settle, hand-off, looks, chunks) go to `recording/skills.jsonl` (kind `skill_phases`) and the episode's events,
  to set beside the simulation's.
- **Sign-off**: without Aaran's typed sign-off for the running checkpoint (Settings, this PC only), skill runs are dry:
  Qwen plans, the policy proposes, every check runs, nothing moves.

| Step | Script (venv) | What |
|---|---|---|
| Install | `InstallVla.ps1` | `TrainingCache\venv-vla`: torch 2.11 cu128, lerobot 0.7.0 (+dataset, smolvla, evo1 extras) |
| Data | `DownloadVlaData.py` | open, ungated SO-100/SO-101 LeRobot sets into `TrainingCache\vla\datasets` (license and gate checked again first) |
| Clancy's data | `ClancyToLeRobot.py` | the session record's routes + depth-camera frames as LeRobot episodes (held out by day) |
| Units | `FitUnits.py` | Clancy's IK degrees <-> LeRobot SO-101 units (`back end/SkillUnits.json`) |
| Train | `TrainSmolVla.py`, `StartSmolVlaRun.ps1` | the fine-tune, detached, resumable, `TrainingCache\vla\STATUS.md` |
| Score | `ScoreVla.py` | held-out action error vs standing still, a gripper-event proxy, the gate's pass rate, latency, VRAM |
| Latency | `MeasureSkillLatency.py` | Base's recorded decision times against the skill loop's |
| Serve | `back end/SkillPolicyServer.py` | the policy on 127.0.0.1:8766 for the bridge |

**Results (2026-11-18, run `smolvla-20261118-121915`, checkpoint `009503`).** 9,503 steps in 63 minutes at batch 32
(10.2 GB of GPU, 12 data workers), the open sets plus Clancy's routes, loss (moving average) 0.12. Held out: every 20th
episode of each open set and Clancy's test days, 160 frames per set, the scene camera only (Clancy's case). Each cell:
action error in the policy's units over the 24 actions that run (about 1 degree each, the wrist roll 1.7; smoothed in
brackets) / share of chunks the gate passes / actions it lets run / gripper events called right.

| held-out set (scene camera only) | still MAE | base model | fine-tuned, 10 steps | fine-tuned, 5 steps |
|---|---|---|---|---|
| DmitryStrog__so101_pnp_merged_500 | 6.3 | 20.5 (20.2) / 0.47 / 3.2 / 0.46 of 28 | 5.4 (5.3) beats still / 0.99 / 21.7 / 0.75 of 28 | 5.0 (4.9) beats still / 0.99 / 22.0 / 0.64 of 28 |
| IlyaGusev__so101_pick_gum | 10.5 | 23.5 (23.3) / 0.54 / 3.0 / 0.38 of 64 | 8.7 (8.5) beats still / 0.94 / 17.6 / 0.73 of 64 | 8.2 (8.1) beats still / 0.94 / 17.7 / 0.70 of 64 |
| clancy__routes | 2.2 | 16.4 (16.2) / 0.65 / 5.4 / 0.33 of 6 | 3.3 (3.2) / 1.00 / 24.0 / 0.17 of 6 | 3.1 (3.0) / 1.00 / 24.0 / 0.33 of 6 |
| kmg0620__so101_bomb_pick_place_v1 | 6.7 | 19.3 (19.1) / 0.57 / 3.7 / 0.44 of 18 | 11.7 (11.5) / 0.73 / 12.7 / 0.78 of 18 | 9.6 (9.5) / 0.77 / 14.0 / 0.89 of 18 |
| lerobot__svla_so100_pickplace | 5.4 | 14.8 (14.7) / 0.86 / 8.0 / 0.41 of 17 | 3.4 (3.3) beats still / 1.00 / 22.1 / 0.71 of 17 | 3.2 (3.1) beats still / 1.00 / 22.1 / 0.82 of 17 |
| lerobot__svla_so100_sorting | 6.1 | 15.2 (15.1) / 0.79 / 10.3 / 0.30 of 10 | 3.7 (3.5) beats still / 1.00 / 22.3 / 0.80 of 10 | 3.5 (3.4) beats still / 1.00 / 22.1 / 0.60 of 10 |
| lerobot__svla_so100_stacking | 5.1 | 16.6 (16.4) / 0.74 / 5.2 / 0.29 of 7 | 3.7 (3.6) beats still / 1.00 / 22.8 / 0.71 of 7 | 3.5 (3.4) beats still / 0.99 / 22.6 / 0.71 of 7 |
| lerobot__svla_so101_pickplace | 9.1 | 18.2 (18.1) / 0.76 / 8.0 / 0.10 of 19 | 4.4 (4.2) beats still / 0.89 / 16.2 / 0.84 of 19 | 4.2 (4.1) beats still / 0.93 / 16.4 / 0.90 of 19 |

- Fine-tuned: beats standing still on 6 of 8 held-out sets (base: 0); open-set error 5.8 units (5.3 at 5 denoising
  steps) against 18.3. Not on `kmg0620` (fast, cluttered) or Clancy's own routes (slow planner moves: standing still is
  already 2.2 there). Learning curve: 8.0 at step 1,275 and 6.1 at 4,333 (48 frames per set), 5.8 at 9,503 (160).
- 5 denoising steps beat 10 on error and time, so `StartSkillPolicyServer.ps1` serves 5 (`-NumSteps 10` for the other);
  the confidence calibration beside the checkpoint is the 5-step one (spread p95 0.198; 0.217 at 10).
- Latency: the same network as the base model, measured alone this morning: 247 ms per chunk at 10 steps, 157 ms at 5
  (1 sample; 3 samples add about 10 ms), 2.2 GB of GPU. After the run the 27B fine-tune shared the GPU (100% busy):
  463 ms at 10 steps, 209 ms at 5, 706 ms round trip through the server. The gate takes 0.2 ms and the route
  certification 3.7 ms (p50). Base Qwen decides one step in 6.7 s (p50 from the session record: the router, Qwen and the
  planner's route); Qwen + Skills asks Qwen once per subtask (3.6 s) and then decides each 0.8 s chunk in about 0.2 s.
- At Home the folded elbow sits at its limit (-96.2 degrees) and the policy's actions ask for 0.1-1.4 degrees past it:
  the gate refuses those chunks (it never clamps). Start a skill from a working pose above the desk.

**Honest limits.**
- The open data is single-arm pick and place filmed from above with a wrist camera; Clancy has one depth camera
  behind and above the desk, no wrist camera, and two arms. Training drops the wrist and side cameras at random so one
  scene camera is normal input, and shifts and recolours that view, but the viewpoint gap stays.
- Clancy's own episodes are the planner's routes (smooth, certified, no corrections), mostly not successes: they are
  mainly held-out data, plus a small share of training for the camera and joint units.
- The units map's signs and rest pose check out against the open data (Home maps to their rest pose); the shoulder
  pan's and wrist roll's zero and every scale are estimates (`FitUnits.py`). `SkillUnits.json` is a frozen fit: the
  bridge reads it and never refits. Do not rerun `FitUnits.py --write` against the live `gui_limits.json` (its wrist
  roll limits changed on 2026-11-18): the roll's zero would move 179 degrees, from Home's roll at -51 units (the two
  SO-101 sets rest at -50 and -55) to +53, and the policy would see a roll it never trained on.
- The grounded target goes to the policy only as words ("Pick up the red cup."); the open data has no targets, so the
  policy barely uses it. `unscrew_cap` and `hand_over` stay unavailable (no data).
- The open data's leader arm runs ahead of its follower (the lead: p50 3-6 degrees, p99 12-29), and two of the sets
  move fast: 33-41% of the recorded chunks of `svla_so101_pickplace` and `so101_pick_gum` jump more than 5.3 degrees
  between actions (the slow sets: under 5%). A first-step lead past 20 degrees is refused (0-8% of the open data's
  frames; the task goes back to Base); a later jump cuts the chunk before it, so the arm runs the smooth part and looks
  again. `ScoreVla.py` reports both (`gate_step_pass`, `gate_kept_actions_mean`, and `recorded_gate_step_pass` for the
  data itself). The moves themselves run at the 12% speed cap whatever the chunk's timing says.

**Trying it on Clancy (Aaran, with a hand on Stop).** Nothing here has moved hardware yet.
1. Merge the branch, then restart the bridge (disconnect; check the new pid) so it loads the skill code.
2. Start the policy: `powershell -NoProfile -ExecutionPolicy Bypass -File "back end\StartSkillPolicyServer.ps1"`
   (the newest trained run; `-Checkpoint <run folder>` for another). Settings > AI framework > Clancy + SmolVLA should
   say "Skill policy server (SmolVLA): ready." (For π0.5: `-Policy pi05`, and Clancy + π0.5.)
3. Pick Clancy + SmolVLA. Move the arm to a working pose above the desk first (at Home the folded elbow sits at its limit
   and the policy's first chunks are refused). Dry run first (not signed off): one cup in the right arm's reach, in the
   depth camera's view,
   "pick up the cup". Watch the skills strip: Qwen's skill and target, the chunk count, then the outcome (the gate's
   refusal and why, or the hand-back reason) marked "dry run: nothing moved". The bridge logs Qwen's decisions to the
   session's `skills.jsonl`.
4. If the plan and the chunks look right: hand on Stop, throttle low, type "I have a hand on Stop", Sign off, and run
   the same task. Expect short, slow moves (12% speed cap), a look every chunk, and hand-backs to Base when the policy
   is unsure, the input is unlike its training data, or the gate refuses. Watch the wrist roll and the shoulder pan
   first: their zeros are estimates.
5. Press Stop once mid-chunk to see it end the run. Afterwards: Withdraw sign-off, then
   `StartSkillPolicyServer.ps1 -Stop`. A new checkpoint needs a new sign-off.

**A second small VLA (Aaran: "or also 0.5 or something like that").** lerobot 0.7.0 ships Evo-1 (`policies/evo1`):
InternVL3-1B (its language model is Qwen2.5-0.5B) plus a flow-matching action head, about 0.8B in all, the same
LeRobot data and chunk interface as SmolVLA. Not run this round, because neither weight source passed the
open-license rule on 2026-11-18: `OpenGVLab/InternVL3-1B-hf` (the native-transformers copy Evo-1 loads) is tagged
license "other" (the Qwen license), and `MINT-SJTU/Evo1_SO100` has no license tag. How it would run once Aaran accepts
that license (or the Apache-2.0 `OpenGVLab/InternVL3-1B` is converted to the `-hf` layout): `TrainSmolVla.py`'s data
and loop with `Evo1Config` (stage 1: the action head only, VLM frozen, `image_resolution` 448), the same
`SkillPolicyServer.py` behind a `--kind evo1` switch, and `ScoreVla.py` on the same held-out frames for the comparison
(action error, the gripper-event proxy, the gate's pass rate, latency, VRAM).

### π0.5 as the second skill policy: "Clancy + π0.5" (2026-11-21)

Aaran, 2026-11-21: π0.5 (Physical Intelligence's pi05) beside SmolVLA, and the framework setting a choice of four:
**Base Clancy**, **Clancy + Spatial**, **Clancy + SmolVLA** (the stored value `skills`, which always meant SmolVLA, so
a saved choice keeps its meaning) and **Clancy + π0.5** (`pi05`). The last two are the same Qwen + Skills pipeline:
System 2, the gate, the route certification, the speed cap and the dry runs are one code path, and only the policy
server System 1 asks differs (`SkillPolicy.Policies`; the page sends `policy` with every start, and the bridge refuses
a name it does not know).

- **Which π0.5.** LeRobot's own port (`lerobot.policies.pi05`), which the lerobot 0.7.0 in `venv-vla` already ships;
  not openpi (Ubuntu only, and its PyTorch port trains no LoRA). Its `pi` extra asks for the same transformers pin as
  SmolVLA's, so nothing conflicts and there is no second venv: `InstallPi05.ps1` adds peft, scipy, sentencepiece and
  protobuf to `venv-vla` with every package already there held at its version (`-OwnVenv` builds `venv-pi05` instead,
  should a later lerobot disagree).
- **Its own server and its own sign-off.** `SkillPolicyServer.py --policy pi05` on 127.0.0.1:8767 (SmolVLA stays on
  8766; both can run at once). `/health` says `"model": "pi05"`; the bridge refuses a server that reports another
  policy on a policy's port, and the server refuses a checkpoint of the other policy. The sign-off is per policy and
  per checkpoint: SmolVLA's fingerprint is its checkpoint hash as before, π0.5's is `pi05:<hash>` (the base weights'
  hash with the adapter's), each in its own git-ignored file (`SkillSignOff.json`, `SkillSignOffPi05.json`). Signing
  off one never signs off the other.
- **Not trained yet means dry runs only.** Until a fine-tuned run exists the π0.5 server loads the base checkpoint and
  says `"trained": false`; so does a smoke test's checkpoint. The bridge takes no sign-off for such a checkpoint, the
  app says "not trained yet" and offers none, and a run only plans, proposes and checks. (The base's chunks do not
  pass the gate anyway: its three samples disagree and its first goal jumps, so the task goes back to Base.)
- **The fine-tune** (`TrainPi05.py`, `StartPi05Run.ps1`): LoRA on the same data as SmolVLA through SmolVLA's own data
  code (the same units, chunks of 50 at 30 fps, held-out split and sampling). The scene camera takes π0.5's base view
  and a wrist camera its left-wrist view (masked at random in training; Clancy has none); the state goes into the
  prompt as π0.5 does it; state and action are normalized by quantiles taken from every frame of the open sets (their
  `stats.json` carry none). The adapter is openpi's low-memory recipe for the action expert: rank 32 on every
  attention and MLP weight of its 18 layers, and the four small action and time projections trained in full, 16.0M
  parameters in all; `--lora-vlm` adds PaliGemma's language model. The 4B base stays frozen in bfloat16. A checkpoint
  is the adapter alone (about 64 MB); to serve it the adapter is added to the float32 base weights and rounded once.
- **Memory.** openpi's own numbers: over 8 GB to run, over 22.5 GB for its LoRA (which also trains the vision tower and
  adapts PaliGemma), over 70 GB for a full fine-tune, which a 32 GB card cannot do. Measured here: 8.9 GB to serve
  (bfloat16), and to train the expert's LoRA with gradient checkpointing 9.4 GB at batch 2 and 10.9 GB at batch 8, so
  it runs beside Ollama.
  `StartPi05Run.ps1` reads `nvidia-smi` first and does not start when too little is free; it names who holds the GPU
  and never closes anything.

| Step | Script (venv) | What |
|---|---|---|
| Install | `InstallPi05.ps1` | the `pi` extra and peft into `venv-vla`, then `DownloadPi05.py` |
| Download | `DownloadPi05.py` | `lerobot/pi05_base` (sha256 checked) and the PaliGemma tokenizer, written as a local tokenizer folder and checked against SentencePiece on 3,000 prompts |
| Train | `TrainPi05.py`, `StartPi05Run.ps1` | the LoRA fine-tune, detached, resumable, `TrainingCache\vla\STATUS-pi05.md` |
| Serve | `back end/StartSkillPolicyServer.ps1 -Policy pi05` | the newest π0.5 run (not a smoke test), else the base checkpoint, on 127.0.0.1:8767 |
| Check | `CheckPi05.py masks`, `merge <run>`, `dry` | what the unit tests cannot (torch, the GPU, a running server): the per-sample camera mask, a merged checkpoint against its adapter served apart, and a running π0.5 server through the bridge's skill code on a fake motor bus (it must send nothing) |

**Smoke test (2026-11-21, run `pi05-20261121-152705-smoke`).** 200 steps at batch 2 in 1.5 minutes once loaded
(about 2.2 steps/s with 2 data workers), all eight usable sets, loss (moving average) 0.17 at step 50 and 0.11 at step
200, 9.4 GB of GPU at its peak with Ollama holding 9 GB beside it. Its checkpoint loads in the server
(`"trained": false`, "a smoke test's") and a dry run through the bridge's skill code on a fake motor bus proposes, is
gated and sends nothing. Loading takes about 90 s (14.5 GB of base weights). The base checkpoint's chunk takes 0.25 s
for 3 samples on an idle GPU (0.33 s through the server). A fine-tuned checkpoint is served with its adapter merged
into the weights, as fast as the base; left apart, peft's layers took 0.88 s a chunk. Merged and apart agree to 1.5
units on average (4.0 at most) on the same input and noise, which is bfloat16 rounding. The run resumes from its
checkpoint (`--resume`, 200 to 240 steps). At batch 8 with 12 data workers (run `pi05-20261121-154827-smoke`, 60
steps): 10.9 GB and 0.8 steps/s while another job kept the GPU 70 to 95% busy, so a 240-minute run is at least about
11,000 steps of 8; expect more on a free GPU.

**Not done yet.** No full run (it waits for Aaran's go: several hours of GPU). `ScoreVla.py` does not know π0.5, so
there is no held-out score and no confidence calibration for it (the server uses the default spread of 0.25).
Nothing has moved hardware and nothing is signed off.

**The full run, when Aaran says go:**
`powershell -NoProfile -ExecutionPolicy Bypass -File "back end\training\StartPi05Run.ps1" -Minutes 240 -Batch 8`,
then `StartSkillPolicyServer.ps1 -Policy pi05` and the same dry run first as for SmolVLA above.

## π0.5 downloads (2026-11-21: NOT open licenses, so they are Aaran's to accept or delete)

π0.5 is built on PaliGemma, so its weights exist only under Google's **Gemma Terms of Use**, which is not an
open-source license like the Apache-2.0 everything else here carries (the rule on 2026-11-18 was open licenses only,
which is why Evo-1 was not fetched). They were downloaded because the task named π0.5 and its base checkpoint; nothing
logged in, clicked through a license or used a token. If the Gemma terms are not acceptable, delete the two folders
(`TrainingCache\vla\models\lerobot__pi05_base` and `google__paligemma_tokenizer`): Clancy + π0.5 then says its policy
server is not ready, and everything else is untouched.

| What | License | Size | Note |
|---|---|---|---|
| lerobot/pi05_base | gemma (Gemma Terms of Use) | 14.47 GB | the base checkpoint, not gated; sha256 checked against Hugging Face's |
| PaliGemma tokenizer (`tokenizer.model`) | Gemma Terms of Use | 4.3 MB | from Google's public bucket `storage.googleapis.com/big_vision/paligemma_tokenizer.model`, where openpi itself fetches it; the Hugging Face copy (`google/paligemma-3b-pt-224`) is gated behind a license click and a login, which nothing here did |
| pip into `venv-vla`: peft 0.22.0, scipy 1.18.1, sentencepiece 0.2.3, protobuf 7.36.2 | Apache-2.0, BSD-3, Apache-2.0, BSD-3 | about 45 MB | every package already installed held at its version (`pip check` clean, SmolVLA still imports) |

## VLA downloads (done 2026-11-18, approved by Aaran: open licenses, ungated, no login)

Into `TrainingCache\vla\` (git-ignored); `DownloadVlaData.py` checked each repo's license tag and gate on the Hugging
Face API first and wrote `datasets\MANIFEST.json`.

| What | License | Size | Note |
|---|---|---|---|
| lerobot/smolvla_base | apache-2.0 | 0.91 GB | the model fine-tuned |
| HuggingFaceTB/SmolVLM2-500M-Video-Instruct (config, tokenizer, processor only) | apache-2.0 | <0.01 GB | SmolVLA builds its language part from it; its weights are inside smolvla_base |
| lerobot/svla_so101_pickplace | apache-2.0 | 0.09 GB | 50 episodes, cameras up + side |
| lerobot/svla_so100_pickplace | apache-2.0 | 0.47 GB | 50 episodes, top + wrist |
| lerobot/svla_so100_stacking | apache-2.0 | 0.59 GB | 56 episodes, top + wrist |
| lerobot/svla_so100_sorting | apache-2.0 | 0.83 GB | 52 episodes, top + wrist |
| SO-101-robot-learning/so101_pick_place | apache-2.0 | 0.34 GB | its metadata lists 0 episodes: unusable, left out |
| kmg0620/so101_bomb_pick_place_v1 | apache-2.0 | 1.60 GB | 103 episodes, overhead + wrist (its record.log left out) |
| IlyaGusev/so101_pick_gum | apache-2.0 | 1.11 GB | overhead + wrist |
| DmitryStrog/so101_pnp_merged_500 | apache-2.0 | 13.89 GB | 521 episodes, up + wrist |

Looked at and NOT downloaded: MINT-SJTU/Evo1_SO100 (no license tag), OpenGVLab/InternVL3-1B-hf (license "other": the
Qwen license; Evo-1's language-vision part), the gated and unlicensed sets listed in the handoff.

## Downloads and installs awaiting approval

Nothing below has been downloaded or installed. Sizes and licenses are as each page stated them on 2026-11-17.
"Not measured" means the page didn't say.

| What | Kind | Source | License | Size | For |
|---|---|---|---|---|---|
| lerobot | pip package | https://github.com/huggingface/lerobot | Apache-2.0 | ~0.5 GB with its dependencies (torch 2.11 is already installed) | checking `LeRobotExport.py` output with `LeRobotDataset`; SmolVLA training |
| transformers, peft, trl, accelerate, bitsandbytes, qwen-vl-utils, datasets | pip packages | PyPI | Apache-2.0 / MIT | ~1 GB together | steps 3 and 4 (transformers recent enough for Qwen3-VL) |
| LLaMA-Factory (`llamafactory`) | pip package | https://github.com/hiyouga/LLaMA-Factory | Apache-2.0 | ~0.5 GB with dependencies | step 3, YAML route |
| Unsloth | pip package (alternative) | https://github.com/unslothai/unsloth | Apache-2.0 | ~0.5 GB plus a Windows Triton build | step 3, Python route |
| llama.cpp | source or release build | https://github.com/ggml-org/llama.cpp | MIT | ~0.3 GB | step 6, GGUF route only |
| Qwen3-VL-8B-Instruct | model | https://huggingface.co/Qwen/Qwen3-VL-8B-Instruct | Apache-2.0 | 9B params, ~18 GB BF16 | step 3 base (Qwen2.5-VL-7B-Instruct as fallback) |
| the 27B task model's original weights | model | Hugging Face repo of the model behind `qwen3.8:27b` | per its card | ~55 GB BF16 | only for `pointer_27b_qlora.yaml` |
| RoboPoint | dataset | https://huggingface.co/datasets/wentao-yuan/robopoint-data | Apache-2.0 | 291 GB in all; the JSON plus the object/region-reference image parts only | step 1, pointing |
| PixMo-Points | dataset | https://huggingface.co/datasets/allenai/pixmo-points | ODC-BY-1.0 | 198 MB parquet (2.38M rows); images fetched from their URLs (tens of GB) | step 1, pointing and negatives |
| RefSpatial | dataset (gated) | https://huggingface.co/datasets/BAAI/RefSpatial | accept on the page; read it there | not measured (gated); 2D part only | step 1, spatial pointing |
| OpenSpaces | dataset | https://huggingface.co/datasets/remyxai/OpenSpaces | Apache-2.0 | 10.3k rows, small (not measured) | step 1, spatial QA |
| svla_so101_pickplace | LeRobot dataset | https://huggingface.co/datasets/lerobot/svla_so101_pickplace | Apache-2.0 | 86.1 MB, 50 episodes | step 8 |
| SmolVLA base | model | https://huggingface.co/lerobot/smolvla_base | Apache-2.0 | 0.5B params, ~1-2 GB | step 8 |

The cheapest useful start: the pip packages, Qwen3-VL-8B-Instruct (18 GB), PixMo-Points' parquet (198 MB) with a
few thousand of its images, and RoboPoint's annotation JSON with its object-reference images. `OpenDatasets.py`
prints this catalog with the download commands.
