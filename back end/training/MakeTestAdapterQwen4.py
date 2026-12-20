"""A tiny synthetic PEFT LoRA adapter for Qwen4-35B-A3B (qwen4_moe), to test the route back into Ollama before any
real training: convert it with llama.cpp's convert_lora_to_gguf.py, put it on qwen4:35b-a3b-q4_K_M with ADAPTER in a
Modelfile, and check that (zero) the reply is unchanged and (noise) the reply changes.

  python MakeTestAdapterQwen4.py --config <folder with config.json> --out <folder> --mode zero|noise [--targets ...]

Targets are the 2D Linear layers the real run trains (fused routed experts are never targeted). Weights are written
with numpy only, in the layout PEFT saves (base_model.model.<module>.lora_A/B.weight).
"""
import argparse
import json
import struct
from pathlib import Path

import numpy as np

Linear = {  # leaf -> (parent, out, in) from config numbers
    "q_proj": ("self_attn", None, None), "k_proj": ("self_attn", None, None), "v_proj": ("self_attn", None, None),
    "o_proj": ("self_attn", None, None),
    "in_proj_qkv": ("linear_attn", None, None), "in_proj_z": ("linear_attn", None, None),
    "out_proj": ("linear_attn", None, None),
    "gate_proj": ("mlp.shared_expert", None, None), "up_proj": ("mlp.shared_expert", None, None),
    "down_proj": ("mlp.shared_expert", None, None),
}


def Shapes(Text):
    H = Text["hidden_size"]
    Heads, Kv, Hd = Text["num_attention_heads"], Text["num_key_value_heads"], Text["head_dim"]
    Lk, Lv = Text["linear_num_key_heads"] * Text["linear_key_head_dim"], Text["linear_num_value_heads"] * Text["linear_value_head_dim"]
    S = Text["shared_expert_intermediate_size"]
    return {"q_proj": (Heads * Hd * 2, H), "k_proj": (Kv * Hd, H), "v_proj": (Kv * Hd, H), "o_proj": (H, Heads * Hd),
            "in_proj_qkv": (2 * Lk + Lv, H), "in_proj_z": (Lv, H), "out_proj": (H, Lv),
            "gate_proj": (S, H), "up_proj": (S, H), "down_proj": (H, S)}


def WriteSafetensors(Path_, Tensors):
    Header, Offset, Blobs = {}, 0, []
    for Name, Array in Tensors.items():
        Raw = Array.astype(np.float32).tobytes()
        Header[Name] = {"dtype": "F32", "shape": list(Array.shape), "data_offsets": [Offset, Offset + len(Raw)]}
        Offset += len(Raw)
        Blobs.append(Raw)
    Head = json.dumps(Header).encode()
    Head += b" " * (-len(Head) % 8)
    with open(Path_, "wb") as File:
        File.write(struct.pack("<Q", len(Head)))
        File.write(Head)
        for Blob in Blobs:
            File.write(Blob)


def Main():
    Parser = argparse.ArgumentParser()
    Parser.add_argument("--config", type=Path, required=True)
    Parser.add_argument("--out", type=Path, required=True)
    Parser.add_argument("--mode", choices=["zero", "noise"], required=True)
    Parser.add_argument("--rank", type=int, default=8)
    Parser.add_argument("--targets", nargs="*", default=list(Linear))
    Args = Parser.parse_args()
    Config = json.loads((Args.config / "config.json").read_text())
    Text = Config["text_config"]
    Shape = Shapes(Text)
    Rng = np.random.default_rng(0)
    Tensors = {}
    for Layer, Kind in enumerate(Text["layer_types"]):
        for Leaf in Args.targets:
            Parent = Linear[Leaf][0]
            if Parent == "self_attn" and Kind != "full_attention" or Parent == "linear_attn" and Kind != "linear_attention":
                continue
            Out, In = Shape[Leaf]
            Name = f"base_model.model.model.language_model.layers.{Layer}.{Parent}.{Leaf}"
            Tensors[Name + ".lora_A.weight"] = Rng.standard_normal((Args.rank, In)).astype(np.float32) / np.sqrt(In)
            B = np.zeros((Out, Args.rank), np.float32) if Args.mode == "zero" else Rng.standard_normal((Out, Args.rank)).astype(np.float32) * 0.5
            Tensors[Name + ".lora_B.weight"] = B
    Args.out.mkdir(parents=True, exist_ok=True)
    WriteSafetensors(Args.out / "adapter_model.safetensors", Tensors)
    (Args.out / "adapter_config.json").write_text(json.dumps({
        "peft_type": "LORA", "task_type": "CAUSAL_LM", "r": Args.rank, "lora_alpha": Args.rank, "lora_dropout": 0.0,
        "target_modules": Args.targets, "bias": "none", "fan_in_fan_out": False, "use_rslora": False, "use_dora": False,
        "base_model_name_or_path": "Qwen/Qwen4-35B-A3B", "inference_mode": True, "modules_to_save": None,
    }, indent=2))
    print(f"{len(Tensors)} tensors -> {Args.out}")


if __name__ == "__main__":
    Main()
