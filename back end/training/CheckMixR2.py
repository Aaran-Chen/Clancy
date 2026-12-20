"""CPU-only check of a round-2 recipe's data: LLaMA-Factory's own loading, template and image processing for every row
(no model, no GPU), so a bad row or a template mismatch shows up before hours of GPU time. Reports token lengths and how
many rows the cutoff truncates. The datasets cache it fills is the one training reuses.

  <TrainingCache>/venv/Scripts/python.exe CheckMixR2.py <recipe.yaml> [--workers 4]
"""

from __future__ import annotations

import argparse
import json
import os
import sys

os.environ.setdefault("HF_HUB_OFFLINE", "1")
os.environ.setdefault("HF_DATASETS_CACHE", r"C:\Users\Aaran\.cache\hfds")


def Main() -> int:
    Parser = argparse.ArgumentParser()
    Parser.add_argument("recipe")
    Parser.add_argument("--workers", type=int, default=4)
    Args = Parser.parse_args()
    import yaml
    from llamafactory.data import get_dataset, get_template_and_fix_tokenizer
    from llamafactory.hparams import get_train_args
    from llamafactory.model import load_tokenizer
    Config = yaml.safe_load(open(Args.recipe, encoding="utf-8"))
    Config.update(preprocessing_num_workers=Args.workers, output_dir=os.path.join(os.environ.get("TEMP", "."), "checkmix-r2"), overwrite_output_dir=True)
    Config.pop("adapter_name_or_path", None)
    ModelArgs, DataArgs, TrainingArgs, FinetuningArgs, _ = get_train_args(Config)
    TokenizerModule = load_tokenizer(ModelArgs)
    Template = get_template_and_fix_tokenizer(TokenizerModule["tokenizer"], DataArgs)
    Module = get_dataset(Template, ModelArgs, DataArgs, TrainingArgs, stage="sft", **TokenizerModule)
    Train = Module["train_dataset"]
    Lengths = sorted(len(Ids) for Ids in Train["input_ids"])
    Labelled = [sum(1 for Label in Labels if Label != -100) for Labels in Train["labels"]]
    Report = {"recipe": Args.recipe, "rows": len(Lengths), "tokens_median": Lengths[len(Lengths) // 2], "tokens_p99": Lengths[int(len(Lengths) * 0.99)],
              "tokens_max": Lengths[-1], "at_cutoff": sum(1 for Length in Lengths if Length >= DataArgs.cutoff_len), "cutoff_len": DataArgs.cutoff_len,
              "no_labels": sum(1 for Count in Labelled if Count == 0), "tokens_total": sum(Lengths)}
    print(json.dumps(Report, indent=2), flush=True)
    return 0 if Report["no_labels"] == 0 else 1


if __name__ == "__main__":
    sys.exit(Main())
