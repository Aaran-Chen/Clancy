"""Fine-tunes pi0.5 (Physical Intelligence's pi05 in LeRobot's port, lerobot/pi05_base, about 4B parameters) with LoRA for
the Qwen + Skills framework's System 1 as the SECOND skill policy ("Clancy + π0.5"; SmolVLA is the first,
TrainSmolVla.py), on the same data SmolVLA trains on: the open SO-100/SO-101 LeRobot datasets in
TrainingCache\\vla\\datasets (DownloadVlaData.py) plus the training days of Clancy's own routes (ClancyToLeRobot.py).
Nothing here was collected or labelled by hand (Aaran, 2026-11-17).

Runs in TrainingCache\\venv-vla (lerobot 0.7.0 with its "pi" extra and peft: InstallPi05.ps1), never in the bridge's
Python, and offline (every model and dataset is a local folder; DownloadPi05.py fetched the base and the tokenizer).

The data side is SmolVLA's own code (TrainSmolVla.Source, Sources, CombinedStats, Augment): the same image, state and
action mapping and units (6 joints in LeRobot SO-101 units, which SkillPolicy.ToPolicy/FromPolicy turn into Clancy's raw
steps and back), the same held-out split, the same sampling. What differs is the policy:

- Cameras: pi0.5 was pre-trained with a base view and two wrist views. camera1 (the scene view, the one Clancy has)
  takes the base view's place and camera2 (a wrist view, where a dataset has one) the left wrist's; the right wrist is
  left out (a masked image changes nothing in pi0.5's attention or positions, so leaving it out is the same thing with
  256 fewer tokens). A dataset's side view is not used. In training camera2 is masked at random (DropCamera) so one scene
  camera, Clancy's case, is normal input; ClancyPi05 masks a camera per sample.
- Normalization: pi0.5 normalizes state and action by quantiles (q01, q99). The open sets' stats.json carry none, so
  DatasetStats takes them from every frame's state and action (the parquet files), pooled.
- The state goes into the prompt (discretized, as pi0.5 does it) and the words are the dataset's task, as SmolVLA's.
- LoRA (peft), as openpi's own low-memory recipe: rank 32 on every attention and MLP weight of the action expert, and
  the four small action and time projections trained in full (LoraTargets, Projections); --lora-vlm adds PaliGemma's
  language model the same way (much more memory). The vision tower stays frozen.
  The base weights are frozen and stored in bfloat16 (about 8 GB), the adapter in float32; gradient checkpointing is on.
  A checkpoint is the adapter alone (tens of MB) with the base's folder and hash beside it (clancy_training.json). To
  serve it, LoadPolicy adds the adapter to the float32 base weights and rounds once (MergeAdapter): as fast as the base.
- A full fine-tune does not fit 32 GB (openpi: over 70 GB); LoRA is what does (openpi: over 22.5 GB for theirs).

Stops at --minutes or --steps, whichever first; checkpoints every --checkpoint-minutes and at the end
(<run>\\checkpoints\\<step>\\pretrained_model + training_state.pt, <run>\\LAST.txt), resumable with --resume <run>;
TrainingCache\\vla\\STATUS-pi05.md says the state, step, loss, rate, ETA and the resume command every minute.

  <venv-vla>\\python.exe TrainPi05.py --minutes 240 --batch 8                 a full run
  <venv-vla>\\python.exe TrainPi05.py --resume <run folder> --minutes 60      carry on
  <venv-vla>\\python.exe TrainPi05.py --smoke                                 200 steps at batch 2: checks the pipeline

A smoke run's checkpoint says so (clancy_training.json "smoke"): the policy server reports it as not trained, like the
base checkpoint, and the bridge then refuses a sign-off for it (dry runs only).
"""
from __future__ import annotations

import argparse
import hashlib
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
sys.path.insert(0, str(Here))

import TrainSmolVla as Shared  # noqa: E402  (the data side: datasets, camera slots, split, sampling, augmentation)

Cache, Vla = Shared.Cache, Shared.Vla
# pi0.5's image inputs, in its pre-training order: the base view, then the left wrist's.
Slots = ("camera1", "camera2")
ChunkSize, Fps, Height, Width = Shared.ChunkSize, Shared.Fps, Shared.Height, Shared.Width
BaseFolder = Vla / "models" / "lerobot__pi05_base"
TokenizerFolder = Vla / "models" / "google__paligemma_tokenizer"
TrainingNote = "clancy_training.json"
BaseNote = "the π0.5 base checkpoint (lerobot/pi05_base) is not fine-tuned on SO-101 data yet"
# What the base checkpoint carries that this model has no place for, and may: the heads of the two language models
# (pi0.5 reads actions through action_out_proj, never through them). Anything else missing or left over is an error.
Unused = ("model.paligemma_with_expert.gemma_expert.lm_head.weight", "model.paligemma_with_expert.paligemma.lm_head.weight")


def FileSha(Path_: Path) -> str:
    Hash = hashlib.sha256()
    with open(Path_, "rb") as File:
        while Block := File.read(1 << 22):
            Hash.update(Block)
    return Hash.hexdigest()


# --- what a checkpoint folder is

def Training(Path_: Path) -> dict | None:
    """A fine-tuned checkpoint's note (the base it was trained from, its step, whether it was a smoke run), or None for
    the base checkpoint's own folder."""
    Note = Path(Path_) / TrainingNote
    return json.loads(Note.read_text(encoding="utf-8")) if Note.exists() else None


def BaseOf(Path_: Path) -> Path:
    Info = Training(Path_)
    return Path(Info["base"]) if Info else Path(Path_)


def Trained(Path_: Path) -> tuple[bool, str]:
    """(a fine-tuned checkpoint, why not): the policy server's /health "trained" and "note". The base checkpoint and a
    smoke run's are not: the bridge signs neither off, so they only run dry."""
    Info = Training(Path_)
    if Info is None:
        return False, BaseNote
    if Info.get("smoke"):
        return False, f"this π0.5 checkpoint is a smoke test's ({Info.get('step')} steps), not a trained policy"
    return True, ""


def CheckpointSha(Path_: Path) -> str:
    """What a sign-off is tied to: the base weights' hash, and for a fine-tuned checkpoint the adapter's with it."""
    Path_ = Path(Path_)
    Base = FileSha(BaseOf(Path_) / "model.safetensors")
    if Training(Path_) is None:
        return Base[:16]
    return hashlib.sha256(f"{Base}:{FileSha(Path_ / 'adapter_model.safetensors')}".encode("ascii")).hexdigest()[:16]


# --- statistics: SmolVLA's, plus the quantiles pi0.5 normalizes by

def Columns(Folder: Path) -> dict:
    """Every frame's observation.state and action of one dataset (its data parquet files), each a (frames, 6) array."""
    import numpy as np
    import pyarrow.parquet as pq
    Out = {"observation.state": [], "action": []}
    for File in sorted((Folder / "data").rglob("*.parquet")):
        Table = pq.read_table(File, columns=list(Out))
        for Key, Rows in Out.items():
            Column = Table.column(Key).combine_chunks()
            Rows.append(np.asarray(Column.flatten().to_numpy(zero_copy_only=False), dtype=np.float32).reshape(len(Column), -1))
    return {Key: np.concatenate(Rows) if Rows else np.zeros((0, 6), np.float32) for Key, Rows in Out.items()}


def DatasetStats(Folders: list[Path]) -> dict:
    """mean, std, min and max as SmolVLA's (TrainSmolVla.CombinedStats: each dataset weighted by its frames), and q01 and
    q99 over every frame of the datasets pooled, which is the same weighting."""
    import numpy as np
    import torch
    Stats = Shared.CombinedStats(Folders)
    Pooled = [Columns(Folder) for Folder in Folders]
    for Key in ("observation.state", "action"):
        Rows = np.concatenate([Each[Key] for Each in Pooled])
        if not len(Rows):
            raise RuntimeError(f"no {Key} rows in {[Folder.name for Folder in Folders]}")
        for Name, Share in (("q01", 0.01), ("q99", 0.99)):
            Stats[Key][Name] = torch.tensor(np.quantile(Rows, Share, axis=0), dtype=torch.float32)
    return Stats


def OpenFolders(Only: list[str] | None = None) -> list[Path]:
    """The open datasets the statistics come from (not Clancy's routes, as in TrainSmolVla.Main)."""
    return [Folder for Folder in sorted((Vla / "datasets").iterdir())
            if (Folder / "meta" / "info.json").exists() and (Folder / "meta" / "stats.json").exists()
            and Folder.name != "clancy__routes" and (not Only or Folder.name in Only)]


# --- the policy

def MakeConfig(Base: Path, Device: str, NumSteps: int | None = None, Dtype: str = "bfloat16", Checkpointing: bool = False):
    """pi0.5's configuration from the base folder, with Clancy's features: two cameras (Slots), 6 joints in and out,
    chunks of 50, the tokenizer's local folder in place of the gated repo name."""
    import torch
    import lerobot.policies.pi05.configuration_pi05  # noqa: F401  (registers the "pi05" configuration)
    from lerobot.configs import FeatureType, PolicyFeature, PreTrainedConfig
    if not (TokenizerFolder / "tokenizer.json").exists():
        raise FileNotFoundError(f"no PaliGemma tokenizer in {TokenizerFolder}: run InstallPi05.ps1 (DownloadPi05.py)")
    Config = PreTrainedConfig.from_pretrained(str(Base))
    Features = {f"observation.images.{Slot}": PolicyFeature(type=FeatureType.VISUAL, shape=(3, 224, 224)) for Slot in Slots}
    Features["observation.state"] = PolicyFeature(type=FeatureType.STATE, shape=(6,))
    Config.input_features = Features
    Config.output_features = {"action": PolicyFeature(type=FeatureType.ACTION, shape=(6,))}
    Config.device = Device
    Config.dtype = torch.bfloat16 if Dtype == "bfloat16" and Device == "cuda" else torch.float32
    Config.text_tokenizer_name = str(TokenizerFolder)
    Config.chunk_size = Config.n_action_steps = ChunkSize
    Config.gradient_checkpointing = bool(Checkpointing)
    Config.push_to_hub = False
    Config.pretrained_path = Path(Base)
    if NumSteps:
        Config.num_inference_steps = int(NumSteps)   # flow-matching denoising steps at inference (10 by default)
    return Config


def PolicyClass():
    import torch
    from lerobot.policies.pi05.modeling_pi05 import PI05Policy

    class ClancyPi05(PI05Policy):
        """pi0.5 with a camera masked per sample: where a batch carries observation.images.<slot>_padding_mask (True
        where that sample has the camera, as TrainSmolVla.Source and the policy server send it), a sample without it
        gets pi0.5's empty image (-1) and a False image mask. LeRobot's own masks a camera for a whole batch only."""

        def _preprocess_images(self, batch):
            Images, Masks = super()._preprocess_images(batch)
            Present = [Key for Key in self.config.image_features if Key in batch]
            for Index, Key in enumerate(Present):
                Keep = batch.get(f"{Key}_padding_mask")
                if Keep is None or Images[Index].ndim != 4:
                    continue
                Keep = Keep.to(Images[Index].device).bool().reshape(-1)
                Images[Index] = torch.where(Keep[:, None, None, None], Images[Index], torch.full_like(Images[Index], -1.0))
                Masks[Index] = Masks[Index] & Keep
            return Images, Masks

    return ClancyPi05


def LoadWeights(Policy, File: Path, Keep: set[str] | None = None) -> dict:
    """The base checkpoint's weights into Policy, every one accounted for (LeRobot's own loader prints a warning and goes
    on with random weights when it cannot load; this raises). Returns the float32 weights of the modules named in Keep
    (MergeAdapter adds a LoRA adapter to them exactly, before they are rounded to the model's bfloat16)."""
    from safetensors.torch import load_file
    State = Policy._convert_openpi_state_dict(load_file(str(File)))
    Missing, Unexpected = Policy.load_state_dict(State, strict=False)
    Left = [Key for Key in Unexpected if Key not in Unused]
    if Missing or Left:
        raise RuntimeError(f"{File}: {len(Missing)} weights missing ({list(Missing)[:4]}) and {len(Left)} with no place ({Left[:4]})")
    return {Name: State[f"{Name}.weight"] for Name in Keep or ()}


def AdaptedModules(Path_: Path) -> set[str]:
    """The names of the modules a checkpoint's LoRA adapter adapts (from its adapter_model.safetensors)."""
    from safetensors import safe_open
    Prefix, Suffix = "base_model.model.", ".lora_A.weight"
    with safe_open(str(Path(Path_) / "adapter_model.safetensors"), "pt") as File:
        return {Key[len(Prefix):-len(Suffix)] for Key in File.keys() if Key.startswith(Prefix) and Key.endswith(Suffix)}


def MergeAdapter(Peft, Exact: dict):
    """The policy with its LoRA adapter merged into its weights, for inference: each adapted weight becomes the float32
    base weight (Exact, from the base checkpoint) plus the adapter's update, rounded ONCE to the model's bfloat16, and
    the adapter's own layers are taken out again (the projections trained in full take their places).

    Why not serve the adapter as it is: peft's layers cost about 0.5 s a chunk in Python alone (126 of them, ten
    denoising steps: 0.88 s a chunk against the base's 0.33 s, 2026-11-21). Why not peft's own merge: it adds the update
    to the weight already rounded to bfloat16, a second rounding."""
    import torch
    from peft.tuners.lora import LoraLayer
    from peft.utils import ModulesToSaveWrapper
    Left, Full = dict(Exact), 0
    with torch.no_grad():
        for Name, Module in Peft.base_model.model.named_modules():
            if isinstance(Module, ModulesToSaveWrapper):
                # A projection trained in full: peft's unload puts the ORIGINAL module back (2026-11-21: the merged
                # policy's actions were 20 units off the unmerged one's until this), so the original takes the trained
                # copy's weights first.
                Module.original_module.load_state_dict(Module.modules_to_save[Module.active_adapters[0]].state_dict())
                Full += 1
            if not isinstance(Module, LoraLayer):
                continue
            if Name not in Left:
                raise RuntimeError(f"the adapter adapts {Name}, which the base checkpoint's weights were not kept for")
            Base = Module.get_base_layer()
            Delta = Module.get_delta_weight(Module.active_adapters[0])
            Base.weight.copy_((Left.pop(Name).to(Delta.device, torch.float32) + Delta.float()).to(Base.weight.dtype))
    if Left:
        raise RuntimeError(f"{len(Left)} adapted weights were not merged ({sorted(Left)[:3]})")
    Wanted = len((Peft.peft_config[Peft.active_adapter].modules_to_save or []))
    if Full != Wanted:
        raise RuntimeError(f"{Full} of the adapter's {Wanted} fully trained modules were found")
    return Peft.unload()


# What the fine-tune adapts, as openpi's own low-memory recipe does it (its "gemma_300m_lora" action expert and
# "gemma_2b_lora" PaliGemma: LoRA on every attention and MLP weight of the language models, everything else of theirs
# frozen, the small action-side projections trained in full):
#   ExpertTargets   LoRA on the action expert's 18 layers (about 0.44M parameters per rank).
#   VlmTargets      the same on PaliGemma's language model, only with --lora-vlm (much more GPU memory: the gradient
#                   then runs through the 2B model).
#   Projections     action_in_proj, action_out_proj, time_mlp_in, time_mlp_out: trained in full (2.2M parameters, kept
#                   in float32 by pi0.5 itself). A new arm's actions enter and leave through them, and action_in_proj is
#                   32 wide, so a rank-16 adapter there (LeRobot's default) could not even reach every direction.
# The vision tower stays frozen (openpi trains it; it does not fit beside Ollama on this GPU).
Layer = r"(self_attn\.(q|k|v|o)_proj|mlp\.(gate|up|down)_proj)"
ExpertTargets = rf".*\.gemma_expert\.model\.layers\.\d+\.{Layer}"
VlmTargets = rf".*\.paligemma\.model\.language_model\.layers\.\d+\.{Layer}"
Projections = ["action_in_proj", "action_out_proj", "time_mlp_in", "time_mlp_out"]


def LoraTargets(Vlm: bool) -> str:
    """The modules LoRA adapts, as a pattern over their names (peft matches it against the whole name)."""
    return rf"({ExpertTargets}|{VlmTargets})" if Vlm else ExpertTargets


def LoadPolicy(Path_: Path, Device: str, Stats: dict | None, NumSteps: int | None = None, Dtype: str = "bfloat16",
               Checkpointing: bool = False, Trainable: bool = False, Merge: bool = True):
    """pi0.5 from the base folder, or from a fine-tuned checkpoint's pretrained_model (the base it names, then its LoRA
    adapter), with its processors. For inference the adapter is merged into the weights (MergeAdapter); Trainable (a
    resumed run) or Merge off keeps it apart, as it was trained. Stats: the normalization statistics; None reads the
    checkpoint's clancy_stats.json, or, for the base folder, takes them from the open datasets."""
    Path_ = Path(Path_)
    Info = Training(Path_)
    Base = BaseOf(Path_)
    if not (Base / "model.safetensors").exists():
        raise FileNotFoundError(f"no π0.5 base checkpoint at {Base}: run InstallPi05.ps1 (DownloadPi05.py)")
    from lerobot.policies.pi05.processor_pi05 import make_pi05_pre_post_processors
    Config = MakeConfig(Base, Device, NumSteps, Dtype, Checkpointing)
    Policy = PolicyClass()(Config)
    Merging = Info is not None and Merge and not Trainable
    Exact = LoadWeights(Policy, Base / "model.safetensors", AdaptedModules(Path_) if Merging else None)
    if Info is not None:
        from peft import PeftModel
        Policy = PeftModel.from_pretrained(Policy, str(Path_), is_trainable=Trainable)
        if Merging:
            Policy = MergeAdapter(Policy, Exact)
    Policy.to(Device)
    if Stats is None:
        Saved = Path_ / "clancy_stats.json"
        Stats = Shared.TorchStats(json.loads(Saved.read_text(encoding="utf-8"))) if Saved.exists() else DatasetStats(OpenFolders())
    Pre, Post = make_pi05_pre_post_processors(Config, dataset_stats=Stats)
    return Policy, Pre, Post, Stats


def Inner(Policy):
    """The pi0.5 policy itself, out of its LoRA wrapper when it has one."""
    return Policy.get_base_model() if hasattr(Policy, "get_base_model") else Policy


class Status(Shared.Status):
    def Write(Self, **Fields) -> None:
        Lines = [f"# π0.5 LoRA fine-tune status ({time.strftime('%Y-%m-%d %H:%M:%S')})", ""]
        for Key, Value in Fields.items():
            Lines.append(f"- **{Key}**: {Value}")
        Lines += ["", f"- **run folder**: `{Self.Run}`", f"- **log**: `{Self.Run / 'train.log'}`",
                  f"- **resume**: `\"{Self.Python}\" \"{Here / 'TrainPi05.py'}\" --resume \"{Self.Run}\" --minutes <minutes>`", ""]
        Self.Path.write_text("\n".join(Lines), encoding="utf-8")
        Self.Last = time.time()


def SaveCheckpoint(Run: Path, Step: int, Policy, Optimizer, Scheduler, Stats, Note: dict, Extra: dict, Log) -> Path:
    import torch
    Folder = Run / "checkpoints" / f"{Step:06d}"
    Model = Folder / "pretrained_model"
    Model.mkdir(parents=True, exist_ok=True)
    Policy.save_pretrained(str(Model))                       # the LoRA adapter alone
    Inner(Policy).config._save_pretrained(Model)             # config.json: what the policy server looks for in a checkpoint
    (Model / "clancy_stats.json").write_text(json.dumps(Shared.PlainStats(Stats)), encoding="utf-8")
    (Model / TrainingNote).write_text(json.dumps({**Note, "step": Step, "saved": time.strftime("%Y-%m-%dT%H:%M:%S")}, indent=1), encoding="utf-8")
    torch.save({"optimizer": Optimizer.state_dict(), "scheduler": Scheduler.state_dict(), "step": Step, **Extra,
                "python_rng": random.getstate(), "torch_rng": torch.get_rng_state()}, Folder / "training_state.pt")
    (Run / "LAST.txt").write_text(str(Folder), encoding="utf-8")
    Log(f"checkpoint {Folder}")
    return Folder


def Main() -> int:
    Parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    Parser.add_argument("--base", default=str(BaseFolder))
    Parser.add_argument("--run", default="", help="the run folder (default runs\\pi05-<time>)")
    Parser.add_argument("--resume", default="", help="a run folder to carry on from its LAST checkpoint")
    Parser.add_argument("--minutes", type=float, default=240.0)
    Parser.add_argument("--steps", type=int, default=None, help="the schedule's length (default 20000, or the resumed run's; the run may stop sooner)")
    Parser.add_argument("--batch", type=int, default=None, help="default 8 (2 with --smoke)")
    Parser.add_argument("--workers", type=int, default=None, help="default 12 (2 with --smoke)")
    Parser.add_argument("--lr", type=float, default=5e-5)
    Parser.add_argument("--warmup", type=int, default=300)
    Parser.add_argument("--rank", type=int, default=32, help="the LoRA rank (its alpha is the same; openpi's action expert LoRA is 32)")
    Parser.add_argument("--lora-vlm", action="store_true", help="adapt PaliGemma's language model too (more GPU memory)")
    Parser.add_argument("--no-checkpointing", action="store_true", help="no gradient checkpointing (faster, more GPU memory)")
    Parser.add_argument("--checkpoint-minutes", type=float, default=20.0)
    Parser.add_argument("--only", nargs="*", default=None, help="dataset folder names to use (default all)")
    Parser.add_argument("--clancy-weight", type=float, default=0.5, help="Clancy's routes' share against an open set of its size")
    Parser.add_argument("--smoke", action="store_true", help="200 steps at batch 2 (or --steps, --batch): checks the pipeline; its checkpoint is not a trained policy")
    Parser.add_argument("--vram-gb", type=float, default=0.0, help="cap this process's GPU memory (0: no cap)")
    Args = Parser.parse_args()

    import torch
    if Args.smoke:
        # A smoke run's checkpoint is marked as one whatever its batch (--smoke --batch 8 measures a full run's memory).
        Args.minutes, Args.steps, Args.warmup = min(Args.minutes, 30.0), Args.steps or 200, 20
    Args.batch = Args.batch or (2 if Args.smoke else 8)
    Args.workers = (2 if Args.smoke else 12) if Args.workers is None else Args.workers
    Device = "cuda" if torch.cuda.is_available() else "cpu"
    if Args.vram_gb and Device == "cuda":
        Total = torch.cuda.get_device_properties(0).total_memory / 1024 ** 3
        torch.cuda.set_per_process_memory_fraction(min(1.0, Args.vram_gb / Total))
    Run = Path(Args.resume or Args.run or (Vla / "runs" / f"pi05-{time.strftime('%Y%m%d-%H%M%S')}{'-smoke' if Args.smoke else ''}"))
    Run.mkdir(parents=True, exist_ok=True)
    LogFile = open(Run / "train.log", "a", encoding="utf-8")

    def Log(Text: str) -> None:
        Line = f"{time.strftime('%H:%M:%S')} {Text}"
        print(Line, flush=True)
        LogFile.write(Line + "\n")
        LogFile.flush()

    StatusFile = Status(Vla / ("STATUS-pi05-smoke.md" if Args.smoke else "STATUS-pi05.md"), Run, sys.executable)
    Started = time.time()
    try:
        Log(f"start: {vars(Args)}")
        if Device == "cuda":
            Free, Whole = torch.cuda.mem_get_info()
            Log(f"GPU memory free before loading: {Free / 1024 ** 3:.1f} of {Whole / 1024 ** 3:.1f} GB")
        StatusFile.Write(state="loading data")
        Train = Shared.Sources("train", True, Args.only, Log)
        if not Train:
            raise RuntimeError("no training data in " + str(Vla / "datasets"))
        Stats = DatasetStats([Vla / "datasets" / Each.Name for Each in Train if Each.Name != "clancy__routes"])
        Log("quantiles: state q01 " + str([round(float(V), 1) for V in Stats["observation.state"]["q01"]])
            + " q99 " + str([round(float(V), 1) for V in Stats["observation.state"]["q99"]]))
        Concat = torch.utils.data.ConcatDataset(Train)
        Weights = []
        for Each in Train:
            Share = math.sqrt(len(Each)) * (Args.clancy_weight if Each.Name == "clancy__routes" else 1.0)
            Weights += [Share / len(Each)] * len(Each)
        Sampler = torch.utils.data.WeightedRandomSampler(Weights, num_samples=10 ** 8, replacement=True)
        Loader = torch.utils.data.DataLoader(Concat, batch_size=Args.batch, sampler=Sampler, num_workers=Args.workers,
                                             pin_memory=Device == "cuda", persistent_workers=Args.workers > 0,
                                             prefetch_factor=4 if Args.workers else None, drop_last=True)
        StatusFile.Write(state="loading π0.5 (the base is 14.5 GB on disk)")
        Resume = None
        if Args.resume:
            Last = Path((Run / "LAST.txt").read_text(encoding="utf-8").strip())
            Resume = torch.load(Last / "training_state.pt", weights_only=False)
            Policy, Pre, Post, Stats = LoadPolicy(Last / "pretrained_model", Device, None, Checkpointing=not Args.no_checkpointing, Trainable=True)
            Note = Training(Last / "pretrained_model")
            Log(f"resumed from {Last} at step {Resume['step']}")
        else:
            from peft import LoraConfig
            Base = Path(Args.base)
            Policy, Pre, Post, _ = LoadPolicy(Base, Device, Stats, Checkpointing=not Args.no_checkpointing)
            Policy = Policy.wrap_with_peft(peft_config=LoraConfig(r=Args.rank, lora_alpha=Args.rank, lora_dropout=0.0,
                                                                  target_modules=LoraTargets(Args.lora_vlm), modules_to_save=list(Projections)))
            Note = {"policy": "pi05", "base": str(Base), "base_sha": FileSha(Base / "model.safetensors")[:16], "smoke": bool(Args.smoke),
                    "lora": {"rank": Args.rank, "vlm": bool(Args.lora_vlm), "full": list(Projections)}, "datasets": [Each.Name for Each in Train]}
        Policy.train()
        Parameters = [Each for Each in Policy.parameters() if Each.requires_grad]
        Log(f"policy: {sum(Each.numel() for Each in Policy.parameters()) / 1e6:.0f}M parameters, "
            f"{sum(Each.numel() for Each in Parameters) / 1e6:.2f}M trained (LoRA rank {Note['lora']['rank']}"
            f"{', PaliGemma too' if Note['lora']['vlm'] else ''})")
        if not Parameters:
            raise RuntimeError("the LoRA adapter has no trainable parameters")
        Optimizer = torch.optim.AdamW(Parameters, lr=Args.lr, betas=(0.9, 0.95), eps=1e-8, weight_decay=0.0)
        Total = Args.steps or (Resume["total"] if Resume else 20000)
        Warmup = Args.warmup
        # As TrainSmolVla: the learning rate decays with the steps or with the time budget, whichever is further along.
        Clock = {"trained_s": float(Resume.get("trained_s", 0.0)) if Resume else 0.0, "since": time.time()}
        Clock["budget_s"] = Clock["trained_s"] + Args.minutes * 60

        def TrainedFor() -> float:
            return Clock["trained_s"] + time.time() - Clock["since"]

        def Schedule(Step: int) -> float:
            if Step < Warmup:
                return (Step + 1) / Warmup
            Progress = min(1.0, max((Step - Warmup) / max(1, Total - Warmup), TrainedFor() / Clock["budget_s"]))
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
        RateStart, RateSteps = time.time(), 0
        LastCheckpoint = "none yet"
        Strikes = 0
        StatusFile.Write(state="starting the data workers")
        for Batch in Loader:
            try:
                Batch = Shared.ToDevice(Batch, Device)
                Shared.Augment(Batch, Generator)
                Sources_ = Batch.pop("source")
                for Key in [Key for Key in Batch if Key.startswith("observation.images.") and Key.split(".")[2].split("_")[0] not in Slots]:
                    Batch.pop(Key)   # a side view (camera3): pi0.5 has no place for it
                Batch = Pre(Batch)
                Loss, Output = Policy(Batch)
                Loss.backward()
                Norm = torch.nn.utils.clip_grad_norm_(Parameters, 1.0)
                Optimizer.step()
            except (torch.OutOfMemoryError, getattr(torch, "AcceleratorError", torch.OutOfMemoryError)) as Exc:
                # As TrainSmolVla: one allocation that fails (another program's spike) skips the batch; three in a row is real.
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
            Value = float(Loss.detach())
            if not math.isfinite(Value):
                raise RuntimeError(f"the loss is {Value} at step {Step}")
            Ema = Value if Ema is None else 0.98 * Ema + 0.02 * Value
            if Step % 25 == 0 or (Args.smoke and Step <= 5):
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
                LastCheckpoint = str(SaveCheckpoint(Run, Step, Policy, Optimizer, Scheduler, Stats, Note,
                                                    {"total": Total, "loss_ema": Ema, "trained_s": TrainedFor()}, Log))
                NextCheckpoint = time.time() + Args.checkpoint_minutes * 60
                if Step >= Total or time.time() >= Deadline:
                    break
        Why = "the schedule ended" if Step >= Total else "the time ran out"
        Log(f"done at step {Step}: {Why}")
        StatusFile.Write(state=f"finished ({Why})", step=f"{Step} of {Total}", loss=f"moving average {Ema:.4f}",
                         started=time.strftime("%H:%M", time.localtime(Started)), ended=time.strftime("%H:%M"),
                         last_checkpoint=LastCheckpoint,
                         gpu_peak=f"{torch.cuda.max_memory_allocated() / 1024 ** 3:.1f} GB" if Device == "cuda" else "cpu")
        return 0
    except Exception as Exc:
        Log("FAILED: " + "".join(traceback.format_exception(Exc)))
        Saved = "none"
        Here_ = locals()
        if Here_.get("Step") and all(Name in Here_ for Name in ("Policy", "Optimizer", "Scheduler", "Total", "Note")):
            try:   # keep what the run learned (best effort: the GPU may be in a bad state)
                Saved = str(SaveCheckpoint(Run, Step, Policy, Optimizer, Scheduler, Stats, Note,
                                           {"total": Total, "loss_ema": Ema, "trained_s": TrainedFor()}, Log))
            except Exception as Again:
                Log(f"no checkpoint after the failure: {type(Again).__name__}: {Again}")
        StatusFile.Write(state=f"FAILED: {type(Exc).__name__}: {Exc}", hint="see the log; resume from the last checkpoint",
                         last_checkpoint=Saved)
        return 1


if __name__ == "__main__":
    sys.exit(Main())
