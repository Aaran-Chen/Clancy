"""QLoRA fine-tune of Qwen4-35B-A3B (qwen4_moe) on Clancy's mix, with Unsloth on Windows (one RTX 5090).

Why this shape:
  * LLaMA-Factory has no Qwen4 support yet (pinned to transformers 5.17); transformers 5.26 has qwen4_moe, and Unsloth
    2026.12.3 patches it: routed experts quantized to bitsandbytes NF4 as stacked tensors (grouped GEMM), the 20B
    n-gram (PLE) table left frozen and memory-mapped from the safetensors (UNSLOTH_FROZEN_TABLE=disk), never on the GPU.
  * LoRA only on 2D projections that MergeLoraIntoGguf.py can fold back into Ollama's GGUF: full-attention q/k/v/o,
    linear-attention in_proj_qkv / in_proj_z / out_proj, and the shared expert's gate/up/down. Routed experts,
    router, PLE, hyper-connections and the vision tower stay frozen.
  * Prompts are rendered by Qwen's own reference encoder (encoding_qwen4.py, reasoning effort "off", what Ollama's
    qwen4 renderer sends with think=false); the loss is on the assistant reply and its <|im_end|> only. Each image's
    single pad is expanded by Qwen4VLProcessor in token space.

A plain loop (batch 1, gradient accumulation), so checkpoints and resume are simple:
  checkpoint-N/ = adapter + optimizer + scheduler + rng + the data position; the newest one is resumed automatically.
Each optimizer step appends a line to <out>/steps.jsonl (loss, lr, seconds, tokens, peak GB).

  python TrainQwen4.py --out <run dir> [--checkins] [--cutoff 2048] [--probe 6] [--max-steps N]
"""
from __future__ import annotations

import os

os.environ.setdefault("UNSLOTH_FROZEN_TABLE", "disk")
os.environ.setdefault("USE_HUB_KERNELS", "NO")   # no binary kernels fetched from the Hub: torch fallbacks / Unsloth's own
os.environ.setdefault("PYTORCH_CUDA_ALLOC_CONF", "expandable_segments:True")

import argparse
import hashlib
import json
import math
import random
import shutil
import sys
import time
from pathlib import Path

Cache = Path(__file__).resolve().parents[2] / "TrainingCache"
Base = Cache / "models" / "Qwen4-35B-A3B"
Targets = r".*language_model\.layers\.\d+\.(self_attn\.(q_proj|k_proj|v_proj|o_proj)|linear_attn\.(in_proj_qkv|in_proj_z|out_proj)|mlp\.shared_expert\.(gate_proj|up_proj|down_proj))"
Ignore = -100


def Log(Text):
    print(time.strftime("[%Y-%m-%d %H:%M:%S] ") + str(Text), flush=True)


def ReadJsonl(Path_):
    return [json.loads(Line) for Line in Path(Path_).read_text(encoding="utf-8").splitlines() if Line.strip()]


class Encoder:
    """messages -> model inputs + labels (assistant reply only), via Qwen's encoder and processor."""

    def __init__(self, Processor, MaxPixels, HistoryLoss=False):
        sys.path.insert(0, str(Base))
        from encoding_qwen4 import Qwen4ChatEncoder
        self.Processor = Processor
        self.Chat = Qwen4ChatEncoder(Processor.tokenizer)
        self.Pad = Processor.image_token_id
        self.MaxPixels = MaxPixels
        # 2026-12-04: loss on the final reply only. A recorded check-in's earlier assistant turns are context, some of
        # them replies the app rejected ("target_cm": null): trained on (and multiplied by synthetic copies), they
        # taught clancy-qwen4-r1 and the first clancy-qwen4-vision to send target_cm null.
        self.HistoryLoss = HistoryLoss

    def __call__(self, Row):
        """The app's "split" layout (OllamaOptions.json message_layout; object_locator._chat_messages): every content
        part is its own message of the same role, text as plain content, an image alone. Single-question rows put the
        question first and the image after it, as _chat_messages does; check-ins keep their recorded order."""
        from PIL import Image
        Images = []
        Messages = []
        for Message in Row["messages"]:
            Content = Message["content"]
            if not isinstance(Content, list):
                Messages.append({"role": Message["role"], "content": Content})
                continue
            if Row.get("kind") != "checkin":
                Content = [P for P in Content if P["type"] == "text"] + [P for P in Content if P["type"] == "image"]
            for Part in Content:
                if Part["type"] == "image":
                    Images.append(Image.open(Part["image"]).convert("RGB"))
                    Messages.append({"role": Message["role"], "content": [{"type": "image"}]})
                else:
                    Messages.append({"role": Message["role"], "content": Part["text"]})
        Ids, Labels = self.Chat.render_tokens_and_labels(Messages, None, reasoning_effort="off")
        Inputs = self.Processor(input_ids=Ids, images=Images or None, return_tensors="pt",
                                images_kwargs={"size": {"longest_edge": self.MaxPixels, "shortest_edge": 65536}})
        Expanded = Inputs["input_ids"][0].tolist()
        Full, J = [], 0
        for Id, Label in zip(Ids, Labels):
            if Id == self.Pad:
                while J < len(Expanded) and Expanded[J] == self.Pad:
                    Full.append(Ignore)
                    J += 1
            else:
                if Expanded[J] != Id:
                    raise ValueError("expanded ids do not line up with the rendered ids")
                Full.append(Label)
                J += 1
        if J != len(Expanded):
            raise ValueError("expanded ids longer than the rendered ids")
        if not self.HistoryLoss:
            Runs, Inside = [], False
            for I, Label in enumerate(Full):
                if Label != Ignore:
                    if not Inside:
                        Runs.append([I, I])
                    Runs[-1][1], Inside = I, True
                else:
                    Inside = False
            for Start, End in Runs[:-1]:
                Full[Start:End + 1] = [Ignore] * (End + 1 - Start)
        import torch
        Inputs["labels"] = torch.tensor([Full])
        return Inputs


def Lengths(Rows, Enc, Cache_):
    """Token length per row (cached on disk: rendering images costs time)."""
    Known = json.loads(Cache_.read_text()) if Cache_.exists() else {}
    Out = []
    for Index, Row in enumerate(Rows):
        # The whole row's hash: rows that share their first 400 characters (one prompt, many images) are not one row.
        Key = Row.get("key") or hashlib.sha1(json.dumps(Row["messages"]).encode()).hexdigest()
        if Key not in Known:
            Known[Key] = int(Enc(Row)["input_ids"].shape[1])
        Out.append(Known[Key])
        if Index % 1000 == 999:
            Cache_.write_text(json.dumps(Known))
    Cache_.write_text(json.dumps(Known))
    return Out


def Main():
    Parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    Parser.add_argument("--out", type=Path, required=True)
    Parser.add_argument("--data", type=Path, default=Cache / "exports" / "qwen4-r1")
    Parser.add_argument("--checkins", action="store_true", help="add the long check-ins (needs a cutoff that fits them)")
    Parser.add_argument("--cutoff", type=int, default=2048)
    Parser.add_argument("--max-pixels", type=int, default=16777216, help="the processor default, which matches Ollama's token counts")
    Parser.add_argument("--rank", type=int, default=16)
    Parser.add_argument("--alpha", type=int, default=32)
    Parser.add_argument("--dropout", type=float, default=0.0, help="PEFT's ParamWrapper refuses dropout; 0 is Unsloth's default")
    Parser.add_argument("--lr", type=float, default=1e-4)
    Parser.add_argument("--warmup", type=int, default=20)
    Parser.add_argument("--accum", type=int, default=8)
    Parser.add_argument("--epochs", type=float, default=1.0)
    Parser.add_argument("--save-every", type=int, default=40)
    Parser.add_argument("--keep", type=int, default=8)
    Parser.add_argument("--probe", type=int, default=0, help="run this many optimizer steps on the longest rows, then report memory")
    Parser.add_argument("--max-steps", type=int, default=0)
    Parser.add_argument("--seed", type=int, default=0)
    Parser.add_argument("--history-loss", action="store_true", help="also train earlier assistant turns (the r1 behaviour)")
    Args = Parser.parse_args()
    Args.out.mkdir(parents=True, exist_ok=True)

    import torch
    from unsloth import FastVisionModel

    Log(f"loading {Base} (4-bit, frozen table {os.environ['UNSLOTH_FROZEN_TABLE']})")
    Started = time.time()
    Model, Processor = FastVisionModel.from_pretrained(str(Base), load_in_4bit=True, dtype=torch.bfloat16,
                                                       max_seq_length=Args.cutoff, trust_remote_code=True,
                                                       use_gradient_checkpointing="unsloth")
    Log(f"loaded in {time.time() - Started:.0f} s, {torch.cuda.memory_allocated() / 2**30:.1f} GiB allocated")
    Model = FastVisionModel.get_peft_model(Model, r=Args.rank, lora_alpha=Args.alpha, lora_dropout=Args.dropout,
                                           target_modules=Targets, target_parameters=[],   # [] = no fused routed-expert LoRA (Unsloth adds it otherwise)
                                           finetune_vision_layers=False,
                                           use_gradient_checkpointing="unsloth", random_state=Args.seed)
    Trainable = [(Name, P) for Name, P in Model.named_parameters() if P.requires_grad]
    Log(f"trainable: {sum(P.numel() for _, P in Trainable) / 1e6:.1f} M params in {len(Trainable)} tensors, e.g. {Trainable[0][0]}")
    Bad = [Name for Name, _ in Trainable if "lora_" not in Name or ".experts." in Name or "visual" in Name]
    if Bad:
        raise SystemExit(f"unexpected trainable tensors: {Bad[:5]}")
    FastVisionModel.for_training(Model)
    Enc = Encoder(Processor, Args.max_pixels, Args.history_loss)

    Rows = ReadJsonl(Args.data / "short.jsonl")
    if Args.checkins:
        Rows += ReadJsonl(Args.data / "checkins.jsonl")
    Size = Lengths(Rows, Enc, Args.data / f"lengths-{Args.max_pixels}.json")
    Keep = [I for I, N in enumerate(Size) if N <= Args.cutoff]
    Log(f"{len(Rows)} rows, {len(Keep)} fit the cutoff {Args.cutoff} (longest {max(Size)}, median {sorted(Size)[len(Size) // 2]})")
    if Args.probe:
        Order = sorted(Keep, key=lambda I: -Size[I])[: Args.probe * Args.accum]
    else:
        Order = list(Keep)
        random.Random(Args.seed).shuffle(Order)
        Order = Order * int(math.ceil(Args.epochs))
        Order = Order[: int(len(Keep) * Args.epochs)]
    Total = len(Order) // Args.accum
    if Args.max_steps:
        Total = min(Total, Args.max_steps)
    Log(f"{Total} optimizer steps of {Args.accum} rows")

    Params = [P for _, P in Trainable]
    Optimizer = torch.optim.AdamW(Params, lr=Args.lr, weight_decay=0.0, betas=(0.9, 0.999))
    Schedule = torch.optim.lr_scheduler.LambdaLR(Optimizer, lambda S: min(1.0, (S + 1) / Args.warmup) * 0.5 * (1 + math.cos(math.pi * min(S, Total) / max(Total, 1))))
    Step = 0
    Checkpoints = sorted(Args.out.glob("checkpoint-*"), key=lambda P: int(P.name.split("-")[1]))
    if Checkpoints and not Args.probe:
        Last = Checkpoints[-1]
        from peft import set_peft_model_state_dict
        from safetensors.torch import load_file
        set_peft_model_state_dict(Model, load_file(str(Last / "adapter_model.safetensors")))
        State = torch.load(Last / "trainer_state.pt", weights_only=False)
        Optimizer.load_state_dict(State["optimizer"])
        Schedule.load_state_dict(State["scheduler"])
        Step = State["step"]
        if State.get("order") != Order[:50]:
            raise SystemExit("the data order differs from the checkpoint's: same --seed/--epochs/--checkins needed to resume")
        Log(f"resumed from {Last} at step {Step}")
    Steps = open(Args.out / "steps.jsonl", "a", encoding="utf-8")
    Model.train()
    Peak = 0.0
    while Step < Total:
        torch.cuda.reset_peak_memory_stats()
        T0 = time.time()
        Losses, Tokens, Trained = [], 0, 0
        Skipped = 0
        for Index in Order[Step * Args.accum:(Step + 1) * Args.accum]:
            Batch = {K: V.to("cuda") if hasattr(V, "to") else V for K, V in Enc(Rows[Index]).items()}
            try:
                Out = Model(**Batch)
                Loss = Out.loss / Args.accum
                Loss.backward()
            except torch.cuda.OutOfMemoryError:
                if Args.probe:
                    raise
                Out = Loss = None
                Skipped += 1
                Log(f"OOM on row {Index} ({int(Batch['input_ids'].shape[1])} tokens): skipped")
                del Batch
                torch.cuda.empty_cache()
                continue
            Losses.append(float(Out.loss))
            Tokens += int(Batch["input_ids"].shape[1])
            Trained += int((Batch["labels"] != Ignore).sum())
            del Out, Loss, Batch
        if not Losses:
            Losses = [float("nan")]
        Norm = float(torch.nn.utils.clip_grad_norm_(Params, 1.0))
        Optimizer.step()
        Schedule.step()
        Optimizer.zero_grad(set_to_none=True)
        Step += 1
        Gb = torch.cuda.max_memory_allocated() / 2**30
        Peak = max(Peak, Gb)
        Record = {"step": Step, "of": Total, "loss": round(sum(Losses) / len(Losses), 4), "lr": Schedule.get_last_lr()[0],
                  "grad_norm": round(Norm, 3), "seconds": round(time.time() - T0, 2), "tokens": Tokens, "trained_tokens": Trained,
                  "peak_gib": round(Gb, 2), "skipped": Skipped, "time": time.strftime("%Y-%m-%dT%H:%M:%S")}
        Steps.write(json.dumps(Record) + "\n")
        Steps.flush()
        Log(json.dumps(Record))
        if not math.isfinite(Record["loss"]):
            raise SystemExit("loss is not finite")
        if not Args.probe and (Step % Args.save_every == 0 or Step == Total):
            Dir = Args.out / f"checkpoint-{Step}"
            Model.save_pretrained(str(Dir))
            torch.save({"optimizer": Optimizer.state_dict(), "scheduler": Schedule.state_dict(), "step": Step, "order": Order[:50]}, Dir / "trainer_state.pt")
            Log(f"saved {Dir}")
            Old = sorted(Args.out.glob("checkpoint-*"), key=lambda P: int(P.name.split("-")[1]))[:-Args.keep]
            for P in Old:
                shutil.rmtree(P, ignore_errors=True)
    if Args.probe:
        Result = {"probe_steps": Step, "rows_per_step": Args.accum, "cutoff": Args.cutoff, "longest_tokens": max(Size[I] for I in Order),
                  "peak_gib": round(Peak, 2), "card_gib": round(torch.cuda.get_device_properties(0).total_memory / 2**30, 1)}
        (Args.out / "probe.json").write_text(json.dumps(Result, indent=2))
        Log(f"PROBE {json.dumps(Result)}")
    Log("done")


if __name__ == "__main__":
    Main()
