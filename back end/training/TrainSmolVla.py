"""Fine-tunes SmolVLA (lerobot/smolvla_base, Apache-2.0, about 450M parameters) for the Qwen + Skills framework's
System 1 (SkillPolicy.VlaSkill), on the open SO-100/SO-101 LeRobot datasets in TrainingCache\\vla\\datasets
(DownloadVlaData.py) plus the training days of Clancy's own routes (ClancyToLeRobot.py). Nothing here was collected by
hand (Aaran, 2026-11-17).

Runs in TrainingCache\\venv-vla (lerobot 0.7.0, torch 2.11 cu128), never in the bridge's Python, and offline
(HF_HUB_OFFLINE: every model and dataset is a local folder).

- Several datasets in one run: each one's cameras go onto SmolVLA's three image inputs by kind (camera1 the scene view
  from above, the one Clancy has; camera2 the wrist; camera3 a side view). Missing ones are masked, and in training
  camera2 and camera3 are masked at random (DropCamera) so a single scene camera, Clancy's case, is normal input.
- Sampling weights each dataset by the square root of its size, so the 500-episode set does not drown the others.
- Held out: every 20th episode of each open dataset (EpisodeHeldOut) and Clancy's test days (ClancyData.Split).
- 6 joints in LeRobot SO-101 units, chunks of 50 actions at 30 fps, expert-only training (the vision-language part
  frozen, as SmolVLA's own fine-tuning recipe), bf16 autocast, AdamW, warmup then cosine.
- Stops at --minutes or --steps, whichever first; checkpoints every --checkpoint-minutes and at the end
  (<run>\\checkpoints\\<step>\\pretrained_model + training_state.pt, <run>\\LAST.txt), resumable with --resume <run>;
  STATUS.md (TrainingCache\\vla\\STATUS.md) says the state, step, loss, rate, ETA and the resume command every minute.

  <venv-vla>\\python.exe TrainSmolVla.py --minutes 85 --batch 32                  a full run
  <venv-vla>\\python.exe TrainSmolVla.py --resume <run folder> --minutes 60       carry on
  <venv-vla>\\python.exe TrainSmolVla.py --smoke                                  2 steps, batch 2, under 3 GB of GPU
"""
from __future__ import annotations

import argparse
import json
import math
import os
import random
import sys
import time
import traceback
from pathlib import Path

os.environ.setdefault("HF_HUB_OFFLINE", "1")
os.environ.setdefault("TRANSFORMERS_OFFLINE", "1")
os.environ.setdefault("HF_HUB_DISABLE_TELEMETRY", "1")

Here = Path(__file__).resolve().parent
# The checkout's TrainingCache (git-ignored): beside the repo's root, also when this runs from a worktree inside it.
Cache = Path(os.environ.get("SO101_TRAINING_CACHE") or next(
    (Parent / "TrainingCache" for Parent in Here.parents if (Parent / "TrainingCache" / "vla" / "datasets").is_dir()), Here.parents[2] / "TrainingCache"))
Vla = Cache / "vla"
sys.path.insert(0, str(Here))

Slots = ("camera1", "camera2", "camera3")
ChunkSize = 50
Fps = 30
Height, Width = 480, 640
DropCamera = 0.5
EpisodeEvery = 20


VideoBackend = os.environ.get("SO101_VLA_VIDEO_BACKEND", "pyav")   # or "torchcodec"

def SlotOf(Name: str) -> str:
    Name = Name.lower()
    if "wrist" in Name or "hand" in Name or "gripper" in Name:
        return "camera2"
    if "side" in Name or "front" in Name:
        return "camera3"
    return "camera1"


def EpisodeHeldOut(Index: int) -> bool:
    return Index % EpisodeEvery == 7


def ClancySplit(Folder: Path) -> dict[int, str]:
    Path_ = Folder / "meta" / "clancy_split.json"
    if not Path_.exists():
        return {}
    return {int(Key): Value.get("split", "train") for Key, Value in json.loads(Path_.read_text(encoding="utf-8")).items()}


def Episodes(Folder: Path) -> list[int]:
    Info = json.loads((Folder / "meta" / "info.json").read_text(encoding="utf-8"))
    Total = int(Info.get("total_episodes") or 0)
    if Total:
        return list(range(Total))
    import pyarrow.parquet as pq
    Out = []
    for File in sorted((Folder / "meta" / "episodes").rglob("*.parquet")):
        Out += [int(Value) for Value in pq.read_table(File, columns=["episode_index"]).column("episode_index").to_pylist()]
    return sorted(set(Out))


class Source:
    """One LeRobot dataset with its cameras on SmolVLA's slots (a picklable torch Dataset for DataLoader workers)."""

    def __init__(Self, Folder: Path, Split: str, Train: bool):
        import torch.utils.data  # noqa: F401
        from lerobot.datasets.lerobot_dataset import LeRobotDataset
        Self.Name, Self.Train = Folder.name, Train
        Info = json.loads((Folder / "meta" / "info.json").read_text(encoding="utf-8"))
        Cameras = [Key for Key, Feature in Info["features"].items() if Key.startswith("observation.images.")
                   and Feature.get("dtype") in ("video", "image")]
        Self.Map: dict[str, str] = {}
        for Key in Cameras:
            Self.Map.setdefault(SlotOf(Key.rsplit(".", 1)[1]), Key)
        if "camera1" not in Self.Map and Self.Map:   # no scene camera: the side view stands in, else the wrist
            Self.Map["camera1"] = Self.Map.pop("camera3" if "camera3" in Self.Map else "camera2")
        Clancy = ClancySplit(Folder)
        All = Episodes(Folder)
        if Clancy:
            Chosen = [Index for Index in All if (Clancy.get(Index, "train") == "test") == (Split == "test")]
        else:
            Chosen = [Index for Index in All if EpisodeHeldOut(Index) == (Split == "test")]
        Self.Episodes = Chosen
        Self.Data = LeRobotDataset(Folder.name, root=Folder, episodes=Chosen,
                                   delta_timestamps={"action": [Step / Fps for Step in range(ChunkSize)]},
                                   video_backend=VideoBackend, return_uint8=True, tolerance_s=0.02)
        Self.Frames = len(Self.Data)

    def __len__(Self) -> int:
        return Self.Frames

    def __getitem__(Self, Index: int) -> dict:
        import torch
        import torch.nn.functional as F
        for Attempt in range(4):
            try:
                Item = Self.Data[Index]
                break
            except Exception as Exc:   # a frame that will not decode (2026-11-18: pyav "Invalid argument" once): another one
                if Attempt == 3:
                    raise
                print(f"{Self.Name} frame {Index}: {type(Exc).__name__}: {str(Exc)[:160]}; another frame instead", flush=True)
                Index = random.randrange(Self.Frames)
        Out = {"observation.state": Item["observation.state"].float(), "action": Item["action"].float(),
               "action_is_pad": Item["action_is_pad"], "task": Item["task"], "source": Self.Name}
        for Slot in Slots:
            Key = Self.Map.get(Slot)
            Keep = Key is not None and Key in Item
            if Keep and Self.Train and Slot != "camera1" and random.random() < DropCamera:
                Keep = False
            if Keep:
                Image = Item[Key]
                if Image.dtype != torch.uint8:
                    Image = (Image.clamp(0, 1) * 255).to(torch.uint8)
                if tuple(Image.shape[-2:]) != (Height, Width):
                    Image = F.interpolate(Image[None].float(), size=(Height, Width), mode="bilinear", align_corners=False)[0].round().clamp(0, 255).to(torch.uint8)
            else:
                Image = torch.zeros(3, Height, Width, dtype=torch.uint8)
            Out[f"observation.images.{Slot}"] = Image
            Out[f"observation.images.{Slot}_padding_mask"] = torch.tensor(bool(Keep))
        return Out


def Sources(Split: str, Train: bool, Only: list[str] | None, Log) -> list[Source]:
    Out = []
    for Folder in sorted((Vla / "datasets").iterdir()):
        if not (Folder / "meta" / "info.json").exists() or (Only and Folder.name not in Only):
            continue
        try:
            Each = Source(Folder, Split, Train)
            if len(Each):
                Out.append(Each)
                Log(f"{Split} {Folder.name}: {len(Each.Episodes)} episodes, {len(Each)} frames, cameras {Each.Map}")
            else:
                Log(f"{Split} {Folder.name}: no frames, left out")
        except Exception as Exc:  # one broken download must not stop the run
            Log(f"{Split} {Folder.name}: left out ({type(Exc).__name__}: {Exc})")
    return Out


def CombinedStats(Folders: list[Path]) -> dict:
    """observation.state and action mean/std/min/max over the datasets (each weighted by its frames)."""
    import numpy as np
    import torch
    Out = {}
    for Key in ("observation.state", "action"):
        Rows = []
        for Folder in Folders:
            Stats = json.loads((Folder / "meta" / "stats.json").read_text(encoding="utf-8")).get(Key)
            Info = json.loads((Folder / "meta" / "info.json").read_text(encoding="utf-8"))
            if Stats:
                Rows.append((float(Info.get("total_frames") or Stats.get("count", [1])[0] or 1), Stats))
        Weights = np.array([Row[0] for Row in Rows])
        Weights = Weights / Weights.sum()
        Mean = sum(W * np.array(Row["mean"]) for W, (_, Row) in zip(Weights, Rows))
        Second = sum(W * (np.array(Row["std"]) ** 2 + np.array(Row["mean"]) ** 2) for W, (_, Row) in zip(Weights, Rows))
        Std = np.sqrt(np.maximum(Second - Mean ** 2, 1e-6))
        Out[Key] = {"mean": torch.tensor(Mean, dtype=torch.float32), "std": torch.tensor(Std, dtype=torch.float32),
                    "min": torch.tensor(np.min([Row["min"] for _, Row in Rows], 0), dtype=torch.float32),
                    "max": torch.tensor(np.max([Row["max"] for _, Row in Rows], 0), dtype=torch.float32)}
    return Out


def LoadPolicy(Path_: Path, Device: str, Stats: dict | None, NumSteps: int | None = None):
    """SmolVLA from a folder (the base or a checkpoint's pretrained_model) with its processors; the vision-language
    part's tokenizer and config from the local SmolVLM2 folder."""
    from lerobot.configs.policies import PreTrainedConfig
    from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy
    from lerobot.policies.smolvla.processor_smolvla import make_smolvla_pre_post_processors
    Config = PreTrainedConfig.from_pretrained(str(Path_))
    Config.vlm_model_name = str(Vla / "models" / "HuggingFaceTB__SmolVLM2-500M-Video-Instruct")
    Config.load_vlm_weights = False   # every weight comes from the SmolVLA checkpoint itself
    Config.device = Device
    if NumSteps:
        Config.num_steps = int(NumSteps)   # flow-matching denoising steps at inference (10 by default): fewer is faster
    Policy = SmolVLAPolicy.from_pretrained(str(Path_), config=Config)
    Policy.to(Device)
    if Stats is None:
        Stats = TorchStats(json.loads((Path_ / "clancy_stats.json").read_text(encoding="utf-8")))
    Pre, Post = make_smolvla_pre_post_processors(Policy.config, dataset_stats=Stats)
    return Policy, Pre, Post, Stats


def TorchStats(Stats: dict) -> dict:
    import torch
    return {Key: {Name: torch.tensor(Value, dtype=torch.float32) for Name, Value in Each.items()} for Key, Each in Stats.items()}


def PlainStats(Stats: dict) -> dict:
    return {Key: {Name: [float(V) for V in Value.tolist()] for Name, Value in Each.items()} for Key, Each in Stats.items()}


def Augment(Batch: dict, Generator) -> None:
    """Brightness, contrast and a small shift of the scene camera, on the GPU, in place (the camera gap to Clancy)."""
    import torch
    Image = Batch["observation.images.camera1"]
    Size = Image.shape[0]
    Gain = 1 + (torch.rand(Size, 1, 1, 1, device=Image.device, generator=Generator) - 0.5) * 0.4
    Bias = (torch.rand(Size, 1, 1, 1, device=Image.device, generator=Generator) - 0.5) * 0.2
    Mean = Image.mean(dim=(1, 2, 3), keepdim=True)
    Image = ((Image - Mean) * Gain + Mean + Bias).clamp(0, 1)
    Dx, Dy = random.randint(-24, 24), random.randint(-24, 24)
    Batch["observation.images.camera1"] = torch.roll(Image, shifts=(Dy, Dx), dims=(2, 3))


def ToDevice(Batch: dict, Device: str) -> dict:
    import torch
    Out = {}
    for Key, Value in Batch.items():
        if isinstance(Value, torch.Tensor):
            Value = Value.to(Device, non_blocking=True)
            if Key.startswith("observation.images.") and not Key.endswith("_padding_mask"):
                Value = Value.float() / 255.0
        Out[Key] = Value
    return Out


class Status:
    def __init__(Self, Path_: Path, Run: Path, Python: str):
        Self.Path, Self.Run, Self.Python = Path_, Run, Python
        Self.Last = 0.0

    def Write(Self, **Fields) -> None:
        Lines = [f"# SmolVLA fine-tune status ({time.strftime('%Y-%m-%d %H:%M:%S')})", ""]
        for Key, Value in Fields.items():
            Lines.append(f"- **{Key}**: {Value}")
        Lines += ["", f"- **run folder**: `{Self.Run}`", f"- **log**: `{Self.Run / 'train.log'}`",
                  f"- **resume**: `\"{Self.Python}\" \"{Here / 'TrainSmolVla.py'}\" --resume \"{Self.Run}\" --minutes <minutes>`", ""]
        Self.Path.write_text("\n".join(Lines), encoding="utf-8")
        Self.Last = time.time()


def SaveCheckpoint(Run: Path, Step: int, Policy, Pre, Post, Optimizer, Scheduler, Stats, Extra: dict, Log) -> Path:
    import torch
    Folder = Run / "checkpoints" / f"{Step:06d}"
    Model = Folder / "pretrained_model"
    Model.mkdir(parents=True, exist_ok=True)
    Policy.save_pretrained(Model)
    Pre.save_pretrained(Model)
    Post.save_pretrained(Model)
    (Model / "clancy_stats.json").write_text(json.dumps(PlainStats(Stats)), encoding="utf-8")
    torch.save({"optimizer": Optimizer.state_dict(), "scheduler": Scheduler.state_dict(), "step": Step, **Extra,
                "python_rng": random.getstate(), "torch_rng": torch.get_rng_state()}, Folder / "training_state.pt")
    (Run / "LAST.txt").write_text(str(Folder), encoding="utf-8")
    Log(f"checkpoint {Folder}")
    return Folder


def Main() -> int:
    Parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    Parser.add_argument("--base", default=str(Vla / "models" / "lerobot__smolvla_base"))
    Parser.add_argument("--run", default="", help="the run folder (default runs\\smolvla-<time>)")
    Parser.add_argument("--resume", default="", help="a run folder to carry on from its LAST checkpoint")
    Parser.add_argument("--minutes", type=float, default=85.0)
    Parser.add_argument("--steps", type=int, default=None, help="the schedule's length (default 20000, or the resumed run's; the run may stop sooner)")
    Parser.add_argument("--batch", type=int, default=32)
    Parser.add_argument("--workers", type=int, default=16)
    Parser.add_argument("--lr", type=float, default=1e-4)
    Parser.add_argument("--warmup", type=int, default=500)
    Parser.add_argument("--checkpoint-minutes", type=float, default=20.0)
    Parser.add_argument("--only", nargs="*", default=None, help="dataset folder names to use (default all)")
    Parser.add_argument("--clancy-weight", type=float, default=0.5, help="Clancy's routes' share against an open set of its size")
    Parser.add_argument("--smoke", action="store_true", help="2 steps at batch 2 under 3 GB of GPU: checks the pipeline")
    Parser.add_argument("--vram-gb", type=float, default=0.0, help="cap this process's GPU memory (0: no cap)")
    Args = Parser.parse_args()

    import torch
    if Args.smoke:
        Args.batch, Args.workers, Args.minutes, Args.steps, Args.vram_gb = 2, 2, 4.0, Args.steps or 2, Args.vram_gb or 3.0
    Device = "cuda" if torch.cuda.is_available() else "cpu"
    if Args.vram_gb and Device == "cuda":
        Total = torch.cuda.get_device_properties(0).total_memory / 1024 ** 3
        torch.cuda.set_per_process_memory_fraction(min(1.0, Args.vram_gb / Total))
    Run = Path(Args.resume or Args.run or (Vla / "runs" / f"smolvla-{time.strftime('%Y%m%d-%H%M%S')}{'-smoke' if Args.smoke else ''}"))
    Run.mkdir(parents=True, exist_ok=True)
    LogFile = open(Run / "train.log", "a", encoding="utf-8")

    def Log(Text: str) -> None:
        Line = f"{time.strftime('%H:%M:%S')} {Text}"
        print(Line, flush=True)
        LogFile.write(Line + "\n")
        LogFile.flush()

    StatusFile = Status(Vla / ("STATUS-smoke.md" if Args.smoke else "STATUS.md"), Run, sys.executable)
    Started = time.time()
    try:
        Log(f"start: {vars(Args)}")
        StatusFile.Write(state="loading data")
        Train = Sources("train", True, Args.only, Log)
        if not Train:
            raise RuntimeError("no training data in " + str(Vla / "datasets"))
        Stats = CombinedStats([Vla / "datasets" / Each.Name for Each in Train if Each.Name != "clancy__routes"])
        Concat = torch.utils.data.ConcatDataset(Train)
        Weights = []
        for Each in Train:
            Share = math.sqrt(len(Each)) * (Args.clancy_weight if Each.Name == "clancy__routes" else 1.0)
            Weights += [Share / len(Each)] * len(Each)
        Sampler = torch.utils.data.WeightedRandomSampler(Weights, num_samples=10 ** 8, replacement=True)
        Loader = torch.utils.data.DataLoader(Concat, batch_size=Args.batch, sampler=Sampler, num_workers=Args.workers,
                                             pin_memory=Device == "cuda", persistent_workers=Args.workers > 0,
                                             prefetch_factor=4 if Args.workers else None, drop_last=True)
        Resume = None
        if Args.resume:
            Last = Path((Run / "LAST.txt").read_text(encoding="utf-8").strip())
            Resume = torch.load(Last / "training_state.pt", weights_only=False)
            Policy, Pre, Post, Stats = LoadPolicy(Last / "pretrained_model", Device, None)
            Log(f"resumed from {Last} at step {Resume['step']}")
        else:
            Policy, Pre, Post, _ = LoadPolicy(Path(Args.base), Device, Stats)
        Policy.train()
        Parameters = [Each for Each in Policy.parameters() if Each.requires_grad]
        Log(f"policy: {sum(Each.numel() for Each in Policy.parameters()) / 1e6:.0f}M parameters, "
            f"{sum(Each.numel() for Each in Parameters) / 1e6:.0f}M trained")
        Optimizer = torch.optim.AdamW(Parameters, lr=Args.lr, betas=(0.9, 0.95), eps=1e-8, weight_decay=1e-10)
        Total = Args.steps or (Resume["total"] if Resume else 20000)
        Warmup = Args.warmup
        # The learning rate decays with the steps or with the time budget, whichever is further along: the run is
        # cut by the clock (Aaran's GPU window), and its rate is only known once it runs. A resumed run's budget is
        # what it trained before plus --minutes.
        Clock = {"trained_s": float(Resume.get("trained_s", 0.0)) if Resume else 0.0, "since": time.time()}
        Clock["budget_s"] = Clock["trained_s"] + Args.minutes * 60

        def Trained() -> float:
            return Clock["trained_s"] + time.time() - Clock["since"]

        def Schedule(Step: int) -> float:
            if Step < Warmup:
                return (Step + 1) / Warmup
            Progress = min(1.0, max((Step - Warmup) / max(1, Total - Warmup), Trained() / Clock["budget_s"]))
            Floor = 2.5e-6 / Args.lr
            return Floor + (1 - Floor) * 0.5 * (1 + math.cos(math.pi * Progress))
        Scheduler = torch.optim.lr_scheduler.LambdaLR(Optimizer, Schedule)
        Step = 0
        Ema = None
        if Resume:
            Optimizer.load_state_dict(Resume["optimizer"])
            Scheduler.load_state_dict(Resume["scheduler"])
            Step, Ema = int(Resume["step"]), Resume.get("loss_ema")
            random.setstate(Resume["python_rng"])
        Generator = torch.Generator(device=Device).manual_seed(1234 + Step)
        Deadline = Started + Args.minutes * 60
        NextCheckpoint = time.time() + Args.checkpoint_minutes * 60
        Seen, RateStart, RateSteps = 0, time.time(), 0
        LastCheckpoint = "none yet"
        Strikes = 0
        for Batch in Loader:
            try:
                Batch = ToDevice(Batch, Device)
                Augment(Batch, Generator)
                Sources_ = Batch.pop("source")
                Batch = Pre(Batch)
                with torch.autocast(device_type="cuda", dtype=torch.bfloat16, enabled=Device == "cuda"):
                    Loss, Output = Policy(Batch)
                Loss.backward()
                Norm = torch.nn.utils.clip_grad_norm_(Parameters, 10.0)
                Optimizer.step()
            except (torch.OutOfMemoryError, getattr(torch, "AcceleratorError", torch.OutOfMemoryError)) as Exc:
                # 2026-11-18 12:14: a CUDA allocation failed at step 1400 while this run held a steady 10 GB of 32 (a
                # spike from another process, most likely): skip the batch and go on; three in a row is a real failure.
                if "out of memory" not in str(Exc).lower():
                    raise
                Strikes += 1
                Batch = Loss = Output = None
                Optimizer.zero_grad(set_to_none=True)
                torch.cuda.empty_cache()
                Log(f"step {Step + 1}: out of GPU memory, batch skipped ({Strikes} in a row): {str(Exc).splitlines()[0]}")
                if Strikes >= 3:
                    raise
                time.sleep(5)
                continue
            Strikes = 0
            Optimizer.zero_grad(set_to_none=True)
            Scheduler.step()
            Step += 1
            RateSteps += 1
            Seen += Args.batch
            Value = float(Loss.detach())
            Ema = Value if Ema is None else 0.98 * Ema + 0.02 * Value
            if Step % 25 == 0 or Args.smoke:
                Rate = RateSteps / max(1e-6, time.time() - RateStart)
                Memory = torch.cuda.max_memory_allocated() / 1024 ** 3 if Device == "cuda" else 0.0
                Log(f"step {Step}/{Total} loss {Value:.4f} ema {Ema:.4f} lr {Scheduler.get_last_lr()[0]:.2e} grad {float(Norm):.2f} "
                    f"{Rate:.2f} it/s gpu {Memory:.1f} GB sources {sorted(set(Sources_))[:3]}")
            if time.time() - StatusFile.Last > 60 or Step == 1:
                Rate = RateSteps / max(1e-6, time.time() - RateStart)
                Left = min(Deadline - time.time(), (Total - Step) / max(1e-6, Rate))
                StatusFile.Write(state="training", step=f"{Step} of {Total}", loss=f"{Value:.4f} (moving average {Ema:.4f})",
                                 rate=f"{Rate:.2f} steps/s, batch {Args.batch}", started=time.strftime("%H:%M", time.localtime(Started)),
                                 eta=time.strftime("%H:%M", time.localtime(time.time() + max(0, Left))),
                                 last_checkpoint=LastCheckpoint, gpu_peak=f"{torch.cuda.max_memory_allocated() / 1024 ** 3:.1f} GB" if Device == "cuda" else "cpu")
            if Step >= Total or time.time() >= Deadline or time.time() >= NextCheckpoint:
                if not Args.smoke or Step >= Total:
                    LastCheckpoint = str(SaveCheckpoint(Run, Step, Policy, Pre, Post, Optimizer, Scheduler, Stats,
                                                        {"total": Total, "loss_ema": Ema, "trained_s": Trained()}, Log))
                NextCheckpoint = time.time() + Args.checkpoint_minutes * 60
                if Step >= Total or time.time() >= Deadline:
                    break
        Why = "the schedule ended" if Step >= Total else "the time ran out"
        Log(f"done at step {Step}: {Why}")
        StatusFile.Write(state=f"finished ({Why})", step=f"{Step} of {Total}", loss=f"moving average {Ema:.4f}",
                         started=time.strftime("%H:%M", time.localtime(Started)), ended=time.strftime("%H:%M"),
                         last_checkpoint=LastCheckpoint)
        return 0
    except Exception as Exc:
        Log("FAILED: " + "".join(traceback.format_exception(Exc)))
        Saved = "none"
        Here_ = locals()
        if Here_.get("Step") and all(Name in Here_ for Name in ("Policy", "Optimizer", "Scheduler", "Total")):
            try:   # keep what the run learned (best effort: the GPU may be in a bad state)
                Saved = str(SaveCheckpoint(Run, Step, Policy, Pre, Post, Optimizer, Scheduler, Stats,
                                           {"total": Total, "loss_ema": Ema, "trained_s": Trained()}, Log))
            except Exception as Again:
                Log(f"no checkpoint after the failure: {type(Again).__name__}: {Again}")
        StatusFile.Write(state=f"FAILED: {type(Exc).__name__}: {Exc}", hint="see the log; resume from the last checkpoint",
                         last_checkpoint=Saved)
        return 1


if __name__ == "__main__":
    sys.exit(Main())
