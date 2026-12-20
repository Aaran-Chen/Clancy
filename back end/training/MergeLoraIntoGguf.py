"""Merge a llama.cpp LoRA GGUF into a quantized base GGUF, tensor by tensor, without the BF16 detour.

Ollama 0.40.21 refuses ADAPTER ("LoRA adapters are no longer supported"), and the full HF merge -> convert -> quantize
route for Qwen4-35B-A3B would write a ~114 GB BF16 GGUF (the n-gram table alone is 41 GB). The LoRA only touches a
few 2D projections, so this copies the base GGUF (Ollama's own qwen4:35b-a3b-q4_K_M blob) byte for byte and rewrites
just the tensors the adapter changes:

    W' = dequant(W) + (alpha / r) * B @ A          written back as Q8_0 (or --type), every other tensor untouched

The adapter must come from llama.cpp's convert_lora_to_gguf.py, so its tensors already carry the GGUF names, the
row/column order (the linear-attention V-head reorder) and orientation the base uses. One special case: the base
stores a linear-attention layer's in_proj_qkv and in_proj_z as one tensor, attn_qkv_gate = [attn_qkv ; attn_gate]
(rows), while the LoRA converter writes the two halves separately; their deltas are stacked the same way.

  python MergeLoraIntoGguf.py --base <base.gguf> --lora <lora.gguf> --out <merged.gguf> [--type Q8_0] [--scale 1.0]

Needs llama.cpp's gguf-py (a version that knows qwen4exp) on PYTHONPATH.
"""
import argparse
import sys
import time
from pathlib import Path

import numpy as np
import gguf
from gguf import quants

Merged = {"attn_qkv_gate": ("attn_qkv", "attn_gate")}


def Log(Text):
    print(time.strftime("[%H:%M:%S] ") + Text, flush=True)


def LoraDeltas(Reader):
    """{base tensor name: float32 delta (rows=out, cols=in)} from a LoRA GGUF."""
    Alpha = Reader.get_field(gguf.Keys.Adapter.LORA_ALPHA)
    Alpha = float(Alpha.contents()) if Alpha else None
    Parts = {}
    for Tensor in Reader.tensors:
        Name = Tensor.name
        if not Name.endswith((".lora_a", ".lora_b")):
            raise ValueError(f"not a LoRA tensor: {Name}")
        Base, Side = Name.rsplit(".", 1)
        Parts.setdefault(Base, {})[Side] = np.asarray(Tensor.data, dtype=np.float32)
    Out = {}
    for Base, Pair in Parts.items():
        A, B = Pair["lora_a"], Pair["lora_b"]   # numpy order: A (r, in), B (out, r)
        Rank = A.shape[0]
        Scale = (Alpha / Rank) if Alpha else 1.0
        Out[Base] = (B @ A) * Scale
    return Out, Alpha


def Main():
    Parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    Parser.add_argument("--base", type=Path, required=True)
    Parser.add_argument("--lora", type=Path, required=True)
    Parser.add_argument("--out", type=Path, required=True)
    Parser.add_argument("--type", default="Q8_0", help="type for the rewritten tensors (Q8_0, BF16, F16, F32)")
    Parser.add_argument("--scale", type=float, default=1.0, help="multiplies the adapter (1.0 = as trained)")
    Parser.add_argument("--name", default=None, help="general.name for the new file")
    Args = Parser.parse_args()
    OutType = gguf.GGMLQuantizationType[Args.type]

    Log(f"reading LoRA {Args.lora}")
    Deltas, Alpha = LoraDeltas(gguf.GGUFReader(Args.lora))
    Log(f"{len(Deltas)} LoRA pairs, alpha {Alpha}")

    Base = gguf.GGUFReader(Args.base)
    Names = {T.name for T in Base.tensors}
    # Fold the split halves into the merged base tensors.
    for Joined, (First, Second) in Merged.items():
        for Tensor in Base.tensors:
            if not Tensor.name.endswith(f".{Joined}.weight"):
                continue
            Prefix = Tensor.name[: -len(f"{Joined}.weight")]
            Halves = [Deltas.pop(Prefix + Part + ".weight", None) for Part in (First, Second)]
            if all(H is None for H in Halves):
                continue
            Rows = Tensor.shape[1] if len(Tensor.shape) > 1 else None   # gguf shape is (ne0=in, ne1=out)
            Cols = int(Tensor.shape[0])
            Full = []
            Sizes = []
            for H in Halves:
                Sizes.append(None if H is None else H.shape[0])
            Known = sum(S for S in Sizes if S)
            for H, S in zip(Halves, Sizes):
                Full.append(H if H is not None else np.zeros((int(Rows) - Known, Cols), np.float32))
            Delta = np.concatenate(Full, axis=0)
            if Delta.shape != (int(Rows), Cols):
                raise ValueError(f"{Tensor.name}: stacked delta {Delta.shape} vs base {(int(Rows), Cols)}")
            Deltas[Tensor.name] = Delta
    Missing = [N for N in Deltas if N not in Names]
    if Missing:
        raise ValueError(f"adapter tensors with no base tensor: {Missing[:10]} ({len(Missing)})")

    Replace = {}
    Started = time.time()
    for Tensor in Base.tensors:
        if Tensor.name not in Deltas:
            continue
        Weight = quants.dequantize(Tensor.data, Tensor.tensor_type).astype(np.float32)
        Delta = Deltas[Tensor.name] * Args.scale
        if Weight.shape != Delta.shape:
            raise ValueError(f"{Tensor.name}: base {Weight.shape} vs delta {Delta.shape}")
        New = Weight + Delta
        if OutType == gguf.GGMLQuantizationType.F32:
            Data = New
        elif OutType == gguf.GGMLQuantizationType.F16:
            Data = New.astype(np.float16)
        else:
            Data = quants.quantize(New, OutType)
        Replace[Tensor.name] = Data
        Rel = float(np.linalg.norm(Delta) / max(np.linalg.norm(Weight), 1e-12))
        if len(Replace) <= 3 or len(Replace) % 50 == 0:
            Log(f"{Tensor.name} {Tensor.tensor_type.name} -> {Args.type}, |dW|/|W| = {Rel:.4f}")
    Log(f"{len(Replace)} tensors rewritten in {time.time() - Started:.0f} s")

    Arch = Base.get_field(gguf.Keys.General.ARCHITECTURE).contents()
    Writer = gguf.GGUFWriter(Args.out, Arch, endianess=Base.endianess)
    for Field in Base.fields.values():
        if Field.name == gguf.Keys.General.ARCHITECTURE or Field.name.startswith("GGUF."):
            continue
        Type = Field.types[0]
        Sub = Field.types[-1] if Type == gguf.GGUFValueType.ARRAY else None
        Value = Field.contents()
        if Field.name == gguf.Keys.General.NAME and Args.name:
            Value = Args.name
        Writer.add_key_value(Field.name, Value, Type, sub_type=Sub)
    for Tensor in Base.tensors:
        if Tensor.name in Replace:
            Data = Replace[Tensor.name]
            Writer.add_tensor_info(Tensor.name, Data.shape, Data.dtype, Data.nbytes,
                                   None if OutType in (gguf.GGMLQuantizationType.F32, gguf.GGMLQuantizationType.F16) else OutType)
        else:
            Writer.add_tensor_info(Tensor.name, Tensor.data.shape, Tensor.data.dtype, Tensor.data.nbytes, Tensor.tensor_type)
    Writer.write_header_to_file()
    Writer.write_kv_data_to_file()
    Writer.write_ti_data_to_file()
    Done = 0
    for Tensor in Base.tensors:
        Writer.write_tensor_data(Replace.get(Tensor.name, Tensor.data), tensor_endianess=Base.endianess)
        Done += 1
        if Done % 200 == 0:
            Log(f"wrote {Done}/{len(Base.tensors)} tensors")
    Writer.close()
    Log(f"done: {Args.out} ({Args.out.stat().st_size / 1e9:.1f} GB)")
    return 0


if __name__ == "__main__":
    sys.exit(Main())
