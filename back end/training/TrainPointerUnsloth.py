"""The pointer's QLoRA fine-tune with Unsloth instead of LLaMA-Factory (training/README.md, step 3). NOT RUN: it needs
unsloth, trl, transformers, peft, bitsandbytes and the base model, none installed (awaiting Aaran's approval). Unsloth
runs on Windows natively in recent releases; WSL2 is the fallback if its Triton kernels will not build.

  python TrainPointerUnsloth.py --export <ExportPointingSft folder> [--model unsloth/Qwen2.5-VL-7B-Instruct-bnb-4bit]
                                [--steps 600] [--out <folder>]

Written to Unsloth's vision fine-tuning notebooks as of late 2025 (FastVisionModel, UnslothVisionDataCollator, TRL's
SFTTrainer); check the names against the installed versions. It saves the LoRA adapter, and a merged 16-bit copy that
ImportToOllama.ps1 can take (pass that folder as runs\\pointer-8b-merged).
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path


def Rows(File: Path):
    from PIL import Image
    for Line in File.read_text(encoding="utf-8").splitlines():
        Row = json.loads(Line)
        yield {"messages": [
            {"role": "user", "content": [{"type": "image", "image": Image.open(Row["image"]).convert("RGB")}, {"type": "text", "text": Row["prompt"]}]},
            {"role": "assistant", "content": [{"type": "text", "text": Row["answer"]}]}]}


def Main(Arguments: list[str] | None = None) -> int:
    Parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    Parser.add_argument("--export", type=Path, required=True)
    Parser.add_argument("--model", default="unsloth/Qwen2.5-VL-7B-Instruct-bnb-4bit")
    Parser.add_argument("--steps", type=int, default=600)
    Parser.add_argument("--out", type=Path, default=None)
    Args = Parser.parse_args(Arguments)
    Out = Args.out or Args.export / "runs" / "pointer-unsloth"

    from unsloth import FastVisionModel  # noqa: E402  (first: it patches transformers)
    from unsloth.trainer import UnslothVisionDataCollator
    from trl import SFTConfig, SFTTrainer

    Model, Tokenizer = FastVisionModel.from_pretrained(Args.model, load_in_4bit=True, use_gradient_checkpointing="unsloth")
    Model = FastVisionModel.get_peft_model(Model, finetune_vision_layers=False, finetune_language_layers=True,
                                           finetune_attention_modules=True, finetune_mlp_modules=True,
                                           r=16, lora_alpha=32, lora_dropout=0.05, bias="none", random_state=0)
    FastVisionModel.for_training(Model)
    Train = list(Rows(Args.export / "train.jsonl"))
    Trainer = SFTTrainer(
        model=Model, tokenizer=Tokenizer, data_collator=UnslothVisionDataCollator(Model, Tokenizer), train_dataset=Train,
        args=SFTConfig(per_device_train_batch_size=2, gradient_accumulation_steps=8, warmup_steps=20, max_steps=Args.steps,
                       learning_rate=1e-4, bf16=True, optim="adamw_8bit", logging_steps=10, output_dir=str(Out), report_to="none",
                       remove_unused_columns=False, dataset_text_field="", dataset_kwargs={"skip_prepare_dataset": True},
                       max_seq_length=2048, seed=0))
    Trainer.train()
    Model.save_pretrained(str(Out / "adapter"))
    Tokenizer.save_pretrained(str(Out / "adapter"))
    Model.save_pretrained_merged(str(Out / "merged"), Tokenizer, save_method="merged_16bit")
    print(f"Saved the adapter and a merged copy in {Out}")
    return 0


if __name__ == "__main__":
    sys.exit(Main())
