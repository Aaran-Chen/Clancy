"""Merge a PEFT LoRA adapter into a BF16 safetensors base, shard by shard, on the CPU, into a full Hugging Face folder.

Each base shard is streamed: tensors the adapter does not touch are copied byte for byte, and each tensor a LoRA module
targets gets W += scale * B @ A in float32, then is rounded back to its own dtype (bf16 round to nearest even, like
torch's .to(torch.bfloat16)). Only one shard's merged tensors are ever in memory, never the whole model. The shard
names, the index, the configs, the tokenizer and the preprocessor files come across unchanged (the shard headers too:
a merged tensor keeps its dtype and shape, so every offset stays the same). A shard with nothing to merge is hard
linked (copied when the disk refuses a link).

The safetensors files are read and written here with numpy alone (the format is a JSON header and raw bytes), so this
needs no torch and no safetensors package and runs on the system Python as well as TrainingCache\\venv.

Scale: lora_alpha / r (alpha / sqrt(r) with use_rslora; rank_pattern / alpha_pattern override per module).
Fails loudly when an adapter module finds no base weight, when shapes disagree, on DoRA, or on a tensor it cannot place.
Adapter tensors that are not LoRA (modules_to_save, e.g. a trained lm_head) replace the base tensor of the same name and
shape, and are reported.

Run:  python MergeLora.py --base <HF folder> --adapter <adapter folder> --out <new folder> [--workers 4]
"""
import argparse
import json
import math
import os
import re
import shutil
import struct
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

Prefix = "base_model.model."
NumpyTypes = {"F32": np.float32, "F16": np.float16, "F64": np.float64, "I64": np.int64, "I32": np.int32,
              "I16": np.int16, "I8": np.int8, "U8": np.uint8, "BOOL": np.bool_}
ChunkBytes = 64 << 20


# ---- safetensors, numpy only -------------------------------------------------------------------------------------

def ReadHeader(FilePath):
    """The header dict and the byte offset the data starts at."""
    with open(FilePath, "rb") as File:
        Size = struct.unpack("<Q", File.read(8))[0]
        Header = json.loads(File.read(Size))
    return Header, 8 + Size


def ToFloat32(Raw, Dtype, Shape):
    """Raw tensor bytes as a float32 array (bf16 widened by putting its 16 bits on top of a float32)."""
    if Dtype == "BF16":
        return (np.frombuffer(Raw, np.uint16).astype(np.uint32) << 16).view(np.float32).reshape(Shape)
    if Dtype in ("F32", "F16", "F64"):
        return np.frombuffer(Raw, NumpyTypes[Dtype]).astype(np.float32).reshape(Shape)
    raise ValueError(f"can't do float math on dtype {Dtype}")


def FromFloat32(Array, Dtype):
    """A float32 array back to raw bytes of the given dtype (bf16: round to nearest even, NaN kept a NaN)."""
    Array = np.ascontiguousarray(Array, np.float32)
    if Dtype == "BF16":
        Bits = Array.view(np.uint32)
        Rounded = ((Bits + (np.uint32(0x7FFF) + ((Bits >> 16) & np.uint32(1)))) >> 16).astype(np.uint16)
        Nan = np.isnan(Array)
        if Nan.any():
            Rounded[Nan] = ((Bits[Nan] >> 16) | np.uint32(0x40)).astype(np.uint16)
        return Rounded.tobytes()
    return Array.astype(NumpyTypes[Dtype]).tobytes()


def ReadTensors(FilePath):
    """Every tensor of a (small) safetensors file as float32 numpy arrays, plus its dtypes."""
    Header, Start = ReadHeader(FilePath)
    Tensors, Dtypes = {}, {}
    with open(FilePath, "rb") as File:
        for Name, Info in Header.items():
            if Name == "__metadata__":
                continue
            Begin, End = Info["data_offsets"]
            File.seek(Start + Begin)
            Tensors[Name] = ToFloat32(File.read(End - Begin), Info["dtype"], Info["shape"])
            Dtypes[Name] = Info["dtype"]
    return Tensors, Dtypes


def WriteTensors(FilePath, Tensors, Dtype="BF16", Metadata=None):
    """Write float32 numpy arrays as one safetensors file (used by the test to make a base and an adapter)."""
    Header, Blobs, Offset = {}, [], 0
    for Name, Array in Tensors.items():
        Raw = FromFloat32(Array, Dtype)
        Header[Name] = {"dtype": Dtype, "shape": list(Array.shape), "data_offsets": [Offset, Offset + len(Raw)]}
        Blobs.append(Raw)
        Offset += len(Raw)
    if Metadata:
        Header["__metadata__"] = Metadata
    Encoded = json.dumps(Header, separators=(",", ":")).encode()
    Encoded += b" " * (-len(Encoded) % 8)
    with open(FilePath, "wb") as File:
        File.write(struct.pack("<Q", len(Encoded)) + Encoded)
        for Raw in Blobs:
            File.write(Raw)


# ---- the adapter -------------------------------------------------------------------------------------------------

def PatternValue(Patterns, Module, Default):
    """peft's rank_pattern / alpha_pattern: the first key that matches the module's name (full or by suffix)."""
    for Key, Value in (Patterns or {}).items():
        if re.fullmatch(Key, Module) or re.match(rf"(.*\.)?{Key}$", Module):
            return Value
    return Default


def PlanAdapter(AdapterDir, BaseKeys):
    """What the adapter does to which base tensor: {base key: ("lora", A, B, scale) or ("embedding", A, B, scale)
    or ("replace", tensor)}, plus a report. Raises on anything it can't place."""
    AdapterDir = Path(AdapterDir)
    Config = json.loads((AdapterDir / "adapter_config.json").read_text(encoding="utf-8"))
    if Config.get("use_dora"):
        raise SystemExit("DoRA adapters are not handled by this merge")
    if Config.get("peft_type", "LORA") != "LORA":
        raise SystemExit(f"not a LoRA adapter: peft_type {Config.get('peft_type')}")
    File = AdapterDir / "adapter_model.safetensors"
    if not File.is_file():
        raise SystemExit(f"no {File} (a .bin adapter is not handled: save it as safetensors)")
    Tensors, Dtypes = ReadTensors(File)
    Rank, Alpha = Config["r"], Config["lora_alpha"]
    Modules, Other = {}, {}
    Pattern = re.compile(r"^(?P<module>.+)\.(?P<kind>lora_A|lora_B|lora_embedding_A|lora_embedding_B)(?:\.[^.]+)?\.weight$|"
                         r"^(?P<module2>.+)\.(?P<kind2>lora_embedding_A|lora_embedding_B)(?:\.[^.]+)?$")
    for Name, Tensor in Tensors.items():
        if not Name.startswith(Prefix):
            raise SystemExit(f"adapter tensor {Name} doesn't start with {Prefix}")
        Short = Name[len(Prefix):]
        Match = Pattern.match(Short)
        if Match:
            Module = Match.group("module") or Match.group("module2")
            Kind = Match.group("kind") or Match.group("kind2")
            Modules.setdefault(Module, {})[Kind] = Tensor
        elif "lora_magnitude_vector" in Short:
            raise SystemExit(f"DoRA tensor {Name}: not handled")
        else:
            Other[re.sub(r"\.modules_to_save\.[^.]+\.", ".", Short)] = Tensor
    Plan, Report = {}, {"rank": Rank, "alpha": Alpha, "rslora": bool(Config.get("use_rslora")), "adapter_dtypes": sorted(set(Dtypes.values())),
                        "lora_modules": 0, "embedding_modules": 0, "replaced": [], "targets": sorted(set(
                            re.sub(r"\.\d+\.", ".N.", Module).split(".")[-1] for Module in Modules))}
    for Module, Parts in sorted(Modules.items()):
        Key = Module + ".weight"
        if Key not in BaseKeys:
            raise SystemExit(f"adapter module {Module} finds no base weight {Key}")
        R = PatternValue(Config.get("rank_pattern"), Module, Rank)
        A_ = PatternValue(Config.get("alpha_pattern"), Module, Alpha)
        Scale = A_ / math.sqrt(R) if Config.get("use_rslora") else A_ / R
        if "lora_A" in Parts and "lora_B" in Parts:
            A, B = Parts["lora_A"], Parts["lora_B"]
            if A.ndim != 2 or B.ndim != 2 or A.shape[0] != B.shape[1]:
                raise SystemExit(f"{Module}: lora_A {A.shape} and lora_B {B.shape} don't make a product (conv LoRA isn't handled)")
            Plan[Key] = ("lora", A, B, Scale)
            Report["lora_modules"] += 1
        elif "lora_embedding_A" in Parts and "lora_embedding_B" in Parts:
            Plan[Key] = ("embedding", Parts["lora_embedding_A"], Parts["lora_embedding_B"], Scale)
            Report["embedding_modules"] += 1
        else:
            raise SystemExit(f"{Module}: only one half of the LoRA pair ({sorted(Parts)})")
    for Key, Tensor in sorted(Other.items()):
        if Key not in BaseKeys:
            raise SystemExit(f"adapter tensor {Prefix}{Key} (not LoRA) finds no base tensor {Key}")
        if Key in Plan:
            raise SystemExit(f"{Key} is both LoRA-merged and replaced")
        Plan[Key] = ("replace", Tensor)
        Report["replaced"].append(Key)
    return Plan, Report


def Delta(Entry):
    Kind = Entry[0]
    if Kind == "lora":
        _, A, B, Scale = Entry
        return (B @ A) * np.float32(Scale)
    _, A, B, Scale = Entry       # peft's Embedding: delta = (B @ A).T, A is [r, vocab], B is [hidden, r]
    return (B @ A).T * np.float32(Scale)


# ---- one shard ---------------------------------------------------------------------------------------------------

def CopyRange(Source, Target, Count):
    while Count:
        Chunk = Source.read(min(Count, ChunkBytes))
        if not Chunk:
            raise IOError("shard ended early")
        Target.write(Chunk)
        Count -= len(Chunk)


def MergeShard(Job):
    """Write one merged shard: the same header, untouched tensors copied, planned ones merged. Returns its counts."""
    Source, Target, Plan = Job
    Header, Start = ReadHeader(Source)
    Names = sorted((Name for Name in Header if Name != "__metadata__"), key=lambda Name: Header[Name]["data_offsets"][0])
    Mine = [Name for Name in Names if Name in Plan]
    Partial = Path(str(Target) + ".partial")
    Done = {"shard": Path(Source).name, "merged": 0, "replaced": 0, "max_delta": 0.0, "linked": False}
    if not Mine:
        try:
            os.link(Source, Target)
            Done["linked"] = True
        except OSError:
            shutil.copyfile(Source, Partial)
            os.replace(Partial, Target)
        return Done
    with open(Source, "rb") as In, open(Partial, "wb") as Out:
        CopyRange(In, Out, Start)                      # the header bytes, verbatim
        Position = 0
        for Name in Names:
            Info = Header[Name]
            Begin, End = Info["data_offsets"]
            if Begin != Position:
                raise IOError(f"{Source}: gap or overlap before {Name}")
            Entry = Plan.get(Name)
            if Entry is None:
                CopyRange(In, Out, End - Begin)
            else:
                Raw = In.read(End - Begin)
                Weight = ToFloat32(Raw, Info["dtype"], Info["shape"])
                if Entry[0] == "replace":
                    New = Entry[1]
                    Done["replaced"] += 1
                else:
                    Change = Delta(Entry)
                    New = Weight + Change
                    Done["merged"] += 1
                    Done["max_delta"] = max(Done["max_delta"], float(np.abs(Change).max()))
                if tuple(New.shape) != tuple(Info["shape"]):
                    raise SystemExit(f"{Name}: base shape {Info['shape']}, adapter makes {list(New.shape)}")
                Bytes = FromFloat32(New, Info["dtype"])
                if len(Bytes) != End - Begin:
                    raise SystemExit(f"{Name}: merged size {len(Bytes)} != {End - Begin}")
                Out.write(Bytes)
            Position = End
    os.replace(Partial, Target)
    return Done


# ---- the folder --------------------------------------------------------------------------------------------------

def Merge(BaseDir, AdapterDir, OutDir, Workers=2, Log=print):
    BaseDir, OutDir = Path(BaseDir), Path(OutDir)
    Started = time.time()
    IndexFile = BaseDir / "model.safetensors.index.json"
    if IndexFile.is_file():
        WeightMap = json.loads(IndexFile.read_text(encoding="utf-8"))["weight_map"]
    else:
        Single = BaseDir / "model.safetensors"
        WeightMap = {Name: Single.name for Name in ReadHeader(Single)[0] if Name != "__metadata__"}
    Plan, Report = PlanAdapter(AdapterDir, set(WeightMap))
    Shapes = {}
    for Shard in sorted(set(WeightMap.values())):
        Header = ReadHeader(BaseDir / Shard)[0]
        for Key in Plan:
            if WeightMap[Key] == Shard:
                Shapes[Key] = Header[Key]["shape"]
                if Header[Key]["dtype"] not in ("BF16", "F16", "F32"):
                    raise SystemExit(f"{Key}: base dtype {Header[Key]['dtype']} can't take a merge")
    for Key, Entry in Plan.items():   # every shape checked before anything is written
        if Entry[0] == "replace":
            Want = list(Entry[1].shape)
        elif Entry[0] == "lora":
            Want = [Entry[2].shape[0], Entry[1].shape[1]]
        else:
            Want = [Entry[1].shape[1], Entry[2].shape[0]]
        if Want != list(Shapes[Key]):
            raise SystemExit(f"{Key}: base shape {Shapes[Key]}, adapter makes {Want}")
    Log(f"adapter: {Report['lora_modules']} LoRA modules, {Report['embedding_modules']} embedding LoRA, "
        f"{len(Report['replaced'])} replaced tensors, r={Report['rank']} alpha={Report['alpha']} rslora={Report['rslora']}, targets {Report['targets']}")
    if Report["replaced"]:
        Log(f"adapter tensors that aren't LoRA (they replace the base): {Report['replaced']}")
    OutDir.mkdir(parents=True, exist_ok=True)
    Shards = sorted(set(WeightMap.values()))
    for Item in BaseDir.iterdir():      # configs, tokenizer, index, preprocessor, chat template, licence
        if Item.is_file() and Item.name not in Shards:
            shutil.copy2(Item, OutDir / Item.name)
    Jobs = [(str(BaseDir / Shard), str(OutDir / Shard), {Key: Plan[Key] for Key in Plan if WeightMap[Key] == Shard}) for Shard in Shards]
    Results = []
    if Workers > 1:
        with ProcessPoolExecutor(Workers) as Pool:
            for Done in Pool.map(MergeShard, Jobs):
                Results.append(Done)
                Log(f"  {Done['shard']}: merged {Done['merged']}, replaced {Done['replaced']}{' (linked)' if Done['linked'] else ''}  [{time.time() - Started:.0f} s]")
    else:
        for Job in Jobs:
            Done = MergeShard(Job)
            Results.append(Done)
            Log(f"  {Done['shard']}: merged {Done['merged']}, replaced {Done['replaced']}{' (linked)' if Done['linked'] else ''}  [{time.time() - Started:.0f} s]")
    Merged = sum(Done["merged"] for Done in Results)
    Replaced = sum(Done["replaced"] for Done in Results)
    if Merged != Report["lora_modules"] + Report["embedding_modules"] or Replaced != len(Report["replaced"]):
        raise SystemExit(f"merged {Merged} / replaced {Replaced}, planned {Report['lora_modules'] + Report['embedding_modules']} / {len(Report['replaced'])}")
    Summary = {"merged": Merged, "replaced": Replaced, "shards": len(Shards), "linked_shards": sum(Done["linked"] for Done in Results),
               "max_abs_delta": max([Done["max_delta"] for Done in Results] or [0.0]), "seconds": round(time.time() - Started, 1),
               "targets": Report["targets"], "rank": Report["rank"], "alpha": Report["alpha"], "adapter": str(AdapterDir)}
    (OutDir / "merge_report.json").write_text(json.dumps(Summary, indent=1), encoding="utf-8")
    Log(f"merged {Merged} LoRA modules into {OutDir} ({Replaced} tensors replaced) in {Summary['seconds']} s; largest |delta| {Summary['max_abs_delta']:.3g}")
    return Summary


def Main():
    Parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    Parser.add_argument("--base", required=True)
    Parser.add_argument("--adapter", required=True)
    Parser.add_argument("--out", required=True)
    Parser.add_argument("--workers", type=int, default=2, help="shards merged at once (each holds ~1 GB at most)")
    Args = Parser.parse_args()
    if Path(Args.out).resolve() == Path(Args.base).resolve():
        raise SystemExit("--out must not be the base folder")
    Merge(Args.base, Args.adapter, Args.out, Args.workers)


if __name__ == "__main__":
    sys.exit(Main())
