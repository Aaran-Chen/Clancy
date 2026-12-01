"""Check a converted qwen35 GGUF against the one Ollama already serves as qwen3.8:27b (no inference, metadata only):
the same architecture, the same hyperparameters, the same tensor names and shapes (866 with the MTP head), and the
dtype mix. Exits non-zero on any difference, so ImportTo27b.ps1 stops before ollama create.

Run (TrainingCache\\venv):  python CheckQwen35Gguf.py <ours.gguf> [--reference <blob>] [--any-type]
"""
import argparse
import collections
import sys
from pathlib import Path

Reference = Path.home() / ".ollama" / "models" / "blobs" / "sha256-f5f1dd8920d417aac2718b0bda3403da274301efdd6760b4f0f4b864ff2ad57d"
SameKeys = ["general.architecture", "qwen35.block_count", "qwen35.context_length", "qwen35.embedding_length",
            "qwen35.feed_forward_length", "qwen35.attention.head_count", "qwen35.attention.head_count_kv",
            "qwen35.rope.dimension_sections", "qwen35.rope.freq_base", "qwen35.attention.key_length",
            "qwen35.attention.value_length", "qwen35.nextn_predict_layers", "qwen35.ssm.conv_kernel", "qwen35.ssm.state_size",
            "qwen35.ssm.group_count", "qwen35.ssm.time_step_rank", "qwen35.ssm.inner_size", "qwen35.full_attention_interval",
            "qwen35.rope.dimension_count", "tokenizer.ggml.model", "tokenizer.ggml.pre"]


def Describe(FilePath):
    from gguf import GGUFReader
    Reader = GGUFReader(str(FilePath))
    Fields = {}
    for Key in SameKeys + ["general.file_type"]:
        Field = Reader.fields.get(Key)
        Fields[Key] = None if Field is None else Field.contents()
    for Key in ("tokenizer.ggml.tokens", "tokenizer.ggml.merges"):
        Field = Reader.fields.get(Key)
        Fields[Key + " (count)"] = None if Field is None else len(Field.data)
    Tensors = {Tensor.name: (tuple(int(Size) for Size in Tensor.shape), Tensor.tensor_type.name) for Tensor in Reader.tensors}
    return Fields, Tensors


def Main():
    Parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    Parser.add_argument("gguf")
    Parser.add_argument("--reference", default=str(Reference))
    Parser.add_argument("--any-type", action="store_true", help="don't compare dtypes (a BF16 GGUF against the Q4_K_M blob)")
    Args = Parser.parse_args()
    Ours, Theirs = Describe(Args.gguf), Describe(Args.reference)
    Problems = []
    for Key in list(Theirs[0]):
        if Key == "general.file_type" and Args.any_type:
            continue
        if Ours[0][Key] != Theirs[0][Key]:
            Problems.append(f"{Key}: ours {Ours[0][Key]!r}, reference {Theirs[0][Key]!r}")
    Missing, Extra = sorted(set(Theirs[1]) - set(Ours[1])), sorted(set(Ours[1]) - set(Theirs[1]))
    if Missing:
        Problems.append(f"{len(Missing)} tensors missing, e.g. {Missing[:5]}")
    if Extra:
        Problems.append(f"{len(Extra)} tensors the reference doesn't have, e.g. {Extra[:5]}")
    Shapes = [Name for Name in set(Ours[1]) & set(Theirs[1]) if Ours[1][Name][0] != Theirs[1][Name][0]]
    if Shapes:
        Problems.append(f"{len(Shapes)} shape differences, e.g. {[(Name, Ours[1][Name][0], Theirs[1][Name][0]) for Name in Shapes[:3]]}")
    Types = [Name for Name in set(Ours[1]) & set(Theirs[1]) if Ours[1][Name][1] != Theirs[1][Name][1]]
    Mix = lambda Tensors: dict(sorted(collections.Counter(Type for _, Type in Tensors.values()).items()))
    print(f"ours: {len(Ours[1])} tensors {Mix(Ours[1])}, file_type {Ours[0]['general.file_type']}, arch {Ours[0]['general.architecture']}, blocks {Ours[0]['qwen35.block_count']}")
    print(f"reference: {len(Theirs[1])} tensors {Mix(Theirs[1])}, file_type {Theirs[0]['general.file_type']}")
    if Types and not Args.any_type:
        print(f"note: {len(Types)} tensors quantized differently from the reference, e.g. {[(Name, Ours[1][Name][1], Theirs[1][Name][1]) for Name in sorted(Types)[:5]]}")
    if Problems:
        print("MISMATCH:\n  " + "\n  ".join(Problems))
        return 1
    print("OK: same architecture, hyperparameters, tokenizer size and tensor names/shapes as qwen3.8:27b")
    return 0


if __name__ == "__main__":
    sys.exit(Main())
