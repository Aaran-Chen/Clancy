"""Downloads what the pi0.5 skill policy (Physical Intelligence's pi05, LeRobot's port: lerobot.policies.pi05) needs,
into TrainingCache\\vla\\models (Aaran asked for pi0.5 beside SmolVLA on 2026-11-21):

  lerobot/pi05_base             the base checkpoint (config.json, model.safetensors about 14.5 GB, 4B parameters in
                                float32). NOT gated, no login, no token. License tag: gemma (Google's Gemma Terms of
                                Use: not an open-source license like SmolVLA's Apache-2.0; it is the only form pi0.5's
                                weights come in, since the model is built on PaliGemma).
  the PaliGemma tokenizer       tokenizer.model (4.3 MB, a SentencePiece vocabulary), from Google's public bucket
                                https://storage.googleapis.com/big_vision/paligemma_tokenizer.model: the file and the
                                place openpi itself downloads it from (no login). The Hugging Face copy
                                (google/paligemma-3b-pt-224) is gated behind a licence click and a token, which nothing
                                here does. Byte for byte the same size as that repo's tokenizer.model (4264023).

The tokenizer is then written as a local Hugging Face tokenizer folder (google__paligemma_tokenizer), which
TrainPi05.LoadPolicy points lerobot at instead of the gated repo name, and checked against SentencePiece itself.

The big file resumes where it stopped (HTTP Range) and is checked against the sha256 Hugging Face lists for it.

  <venv-vla>\\python.exe DownloadPi05.py [--cache <TrainingCache>] [--list] [--tokenizer-only]
"""
from __future__ import annotations

import argparse
import base64
import hashlib
import json
import os
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path

Here = Path(__file__).resolve().parent
sys.path.insert(0, str(Here))

import DownloadVlaData  # noqa: E402  (its Get, Info and License: the same checks as the SmolVLA downloads)

Repo = "lerobot/pi05_base"
RepoFolder = "lerobot__pi05_base"
RepoLicenses = {"gemma"}          # what this repo is known to carry; anything else is refused until someone looks
LeaveOut = (".eval_results/*", ".gitattributes")
TokenizerUrl = "https://storage.googleapis.com/big_vision/paligemma_tokenizer.model"
TokenizerFolder = "google__paligemma_tokenizer"
TokenizerBytes = 4264023
Agent = DownloadVlaData.Agent


def DefaultCache() -> Path:
    """The checkout's TrainingCache, also when this runs from a worktree inside the checkout."""
    Named = os.environ.get("SO101_TRAINING_CACHE")
    if Named:
        return Path(Named)
    return next((Parent / "TrainingCache" for Parent in Here.parents if (Parent / "TrainingCache" / "vla").is_dir()),
                Here.parents[1] / "TrainingCache")


def FileSha256(Path_: Path) -> str:
    Hash = hashlib.sha256()
    with open(Path_, "rb") as File:
        while Block := File.read(1 << 22):
            Hash.update(Block)
    return Hash.hexdigest()


def FetchResumable(Url: str, Target: Path, Size: int, Say=print) -> int:
    """Url into Target (Size bytes), carrying on from Target.part when a try breaks. Returns the bytes fetched."""
    if Target.exists() and Target.stat().st_size == Size:
        return 0
    Target.parent.mkdir(parents=True, exist_ok=True)
    Part = Target.with_name(Target.name + ".part")
    Got, Last = 0, time.time()
    for Try in range(12):
        Have = Part.stat().st_size if Part.exists() else 0
        if Have > Size:
            Part.unlink()
            Have = 0
        if Have == Size:
            break
        try:
            Request = urllib.request.Request(Url, headers={**Agent, "Range": f"bytes={Have}-"})
            with urllib.request.urlopen(Request, timeout=120) as Reply:
                if Have and Reply.status != 206:   # the server sent the whole file again: start over
                    Have = 0
                with open(Part, "ab" if Have else "wb") as Out:
                    while Chunk := Reply.read(1 << 22):
                        Out.write(Chunk)
                        Got += len(Chunk)
                        if time.time() - Last > 30:
                            Last = time.time()
                            Say(f"  {Target.name}: {(Have + Got) / 1e9:.2f} of {Size / 1e9:.2f} GB")
        except (urllib.error.URLError, OSError, TimeoutError) as Exc:
            Say(f"  {Target.name}: try {Try + 1} broke ({type(Exc).__name__}: {Exc}); carrying on from where it stopped")
            time.sleep(3 + 5 * Try)
    if not Part.exists() or Part.stat().st_size != Size:
        raise IOError(f"{Target.name}: {Part.stat().st_size if Part.exists() else 0} bytes, expected {Size}")
    os.replace(Part, Target)
    return Got


def Checkpoint(Models: Path, ListOnly: bool) -> bool:
    """lerobot/pi05_base into Models\\lerobot__pi05_base, each large file checked against Hugging Face's sha256."""
    Meta = json.loads(DownloadVlaData.Get(f"{DownloadVlaData.Endpoint}/api/models/{Repo}?blobs=true")[0])
    Lic, Gated = DownloadVlaData.License(Meta), Meta.get("gated", False)
    from fnmatch import fnmatch
    Items = [Each for Each in Meta.get("siblings", []) if not any(fnmatch(Each["rfilename"], Pattern) for Pattern in LeaveOut)]
    Bytes = sum(int(Each.get("size") or 0) for Each in Items)
    print(f"{Repo}: license {Lic or '(none)'}, gated {Gated}, {len(Items)} files, {Bytes / 1e9:.2f} GB", flush=True)
    if Gated not in (False, None) or Meta.get("private") or Meta.get("disabled"):
        print("  REFUSED: gated or private (nothing here logs in or accepts terms)", flush=True)
        return False
    if Lic not in RepoLicenses:
        print(f"  REFUSED: license {Lic or '(none)'} is not the one this script was written for ({sorted(RepoLicenses)})", flush=True)
        return False
    if ListOnly:
        return True
    Folder = Models / RepoFolder
    Started = time.time()
    New = 0
    for Each in Items:
        Name, Size = Each["rfilename"], int(Each.get("size") or 0)
        Target = Folder / Name
        Url = f"{DownloadVlaData.Endpoint}/{Repo}/resolve/{Meta.get('sha') or 'main'}/{urllib.parse.quote(Name)}"
        Wanted = (Each.get("lfs") or {}).get("sha256")
        if Wanted:
            New += FetchResumable(Url, Target, Size, lambda Text: print(Text, flush=True))
            Noted = Target.with_name(Target.name + ".sha256")
            if not (Noted.exists() and Noted.read_text(encoding="ascii").split()[:2] == [Wanted, str(Size)]):
                print(f"  checking {Name} against its sha256", flush=True)
                Got = FileSha256(Target)
                if Got != Wanted:
                    raise IOError(f"{Name}: sha256 {Got}, Hugging Face lists {Wanted}: delete it and run this again")
                Noted.write_text(f"{Wanted} {Size}\n", encoding="ascii")
        elif not Target.exists():
            Target.parent.mkdir(parents=True, exist_ok=True)
            Target.write_bytes(DownloadVlaData.Get(Url)[0])
            New += Target.stat().st_size
    Manifest = Models / "PI05-MANIFEST.json"
    Known = json.loads(Manifest.read_text(encoding="utf-8")) if Manifest.exists() else {}
    Known[Repo] = {"kind": "model", "license": Lic, "gated": Gated, "sha": Meta.get("sha", ""), "files": len(Items), "bytes": Bytes,
                   "folder": str(Folder), "left_out": list(LeaveOut), "url": f"{DownloadVlaData.Endpoint}/{Repo}",
                   "finished": time.strftime("%Y-%m-%dT%H:%M:%S")}
    Manifest.write_text(json.dumps(Known, indent=1), encoding="utf-8")
    print(f"  done: {New / 1e9:.2f} GB new in {time.time() - Started:.0f} s, in {Folder}", flush=True)
    return True


def Tokenizer(Models: Path, ListOnly: bool) -> bool:
    """The PaliGemma SentencePiece vocabulary from Google's public bucket, then as a Hugging Face tokenizer folder."""
    Request = urllib.request.Request(TokenizerUrl, headers=Agent, method="HEAD")
    with urllib.request.urlopen(Request, timeout=60) as Reply:
        Size = int(Reply.headers.get("Content-Length") or 0)
        Md5 = next((Value.split("=", 1)[1] for Value in (Reply.headers.get_all("x-goog-hash") or []) if Value.startswith("md5=")), "")
    print(f"{TokenizerUrl}: public (no login), {Size} bytes, license: Gemma Terms of Use (PaliGemma's tokenizer)", flush=True)
    if Size != TokenizerBytes:
        print(f"  REFUSED: {Size} bytes, not the {TokenizerBytes} of PaliGemma's tokenizer.model", flush=True)
        return False
    if ListOnly:
        return True
    Folder = Models / TokenizerFolder
    Model = Folder / "tokenizer.model"
    FetchResumable(TokenizerUrl, Model, Size, lambda Text: print(Text, flush=True))
    if Md5 and base64.b64encode(hashlib.md5(Model.read_bytes()).digest()).decode("ascii") != Md5:
        raise IOError(f"{Model}: its md5 is not the bucket's ({Md5}): delete it and run this again")
    Problems = BuildTokenizer(Folder)
    Manifest = Models / "PI05-MANIFEST.json"
    Known = json.loads(Manifest.read_text(encoding="utf-8")) if Manifest.exists() else {}
    Known["paligemma_tokenizer"] = {"kind": "tokenizer", "license": "gemma", "gated": False, "bytes": Size, "md5_base64": Md5,
                                    "folder": str(Folder), "url": TokenizerUrl, "checked": not Problems, "problems": Problems,
                                    "finished": time.strftime("%Y-%m-%dT%H:%M:%S")}
    Manifest.write_text(json.dumps(Known, indent=1), encoding="utf-8")
    print(f"  tokenizer folder {Folder}: {'checked against SentencePiece' if not Problems else 'PROBLEMS: ' + '; '.join(Problems)}", flush=True)
    return not Problems


# What pi0.5 is asked (lerobot's Pi05PrepareStateTokenizerProcessorStep, openpi's PaligemmaTokenizer): the checks below
# tokenize these with SentencePiece itself and with the folder's Hugging Face tokenizer, and the ids must be the same.
Prompts = ("Task: pick up the red candy wrapper, State: 12 200 31 255 0 128;\nAction: ",
           "Task: Pick up the cup (outlined in green) at X 10.6, Y 33.2, Z -2.0 cm., State: 127 127 127 127 127 127;\nAction: ",
           "Task: place the object in the basket;\nAction: ")


def BuildTokenizer(Folder: Path) -> list[str]:
    """Folder\\tokenizer.model as a tokenizer AutoTokenizer.from_pretrained(Folder) loads (needs transformers,
    sentencepiece and protobuf: venv-vla after InstallPi05.ps1). Returns what does not match SentencePiece's own ids
    ([]: all good).

    transformers 5 reads the SentencePiece vocabulary into a tokenizers BPE model (GemmaTokenizer.from_pretrained on a
    folder with only tokenizer.model; on 2026-11-21 GemmaTokenizer(vocab_file=...) made an EMPTY tokenizer instead, which
    the check below caught). That model puts no <bos> first; pi0.5 was trained with one (openpi encodes with
    add_bos=True), so a post-processor adds it. Checked on pi0.5's own prompts and 3000 made-up ones: every id the same
    as SentencePiece's. (A prompt that spells out a control token, like "<eos>", is the one known difference: Hugging
    Face tokenizers read it as the token, SentencePiece as text. No task says that.)"""
    os.environ.setdefault("HF_HUB_OFFLINE", "1")
    os.environ.setdefault("TRANSFORMERS_OFFLINE", "1")
    import random
    import sentencepiece
    from tokenizers import processors
    from transformers import AutoTokenizer, GemmaTokenizer
    Model = Folder / "tokenizer.model"
    Pieces = sentencepiece.SentencePieceProcessor(model_file=str(Model))
    for Name in ("tokenizer.json", "tokenizer_config.json", "special_tokens_map.json", "added_tokens.json", "chat_template.jinja"):
        (Folder / Name).unlink(missing_ok=True)   # written here on an earlier run: made again from tokenizer.model
    Made = GemmaTokenizer.from_pretrained(str(Folder))
    Made.backend_tokenizer.post_processor = processors.TemplateProcessing(
        single="<bos> $A", pair="<bos> $A $B", special_tokens=[("<bos>", Pieces.bos_id())])
    Made.save_pretrained(str(Folder))
    Loaded = AutoTokenizer.from_pretrained(str(Folder))
    Problems = []
    if len(Pieces) != 257152 or len(Loaded) != 257152:
        Problems.append(f"{len(Pieces)} pieces and {len(Loaded)} tokens, PaliGemma has 257152")
    if (Loaded.pad_token_id, Loaded.bos_token_id) != (Pieces.pad_id(), Pieces.bos_id()):
        Problems.append(f"pad {Loaded.pad_token_id} and bos {Loaded.bos_token_id}, SentencePiece's are {Pieces.pad_id()} and {Pieces.bos_id()}")
    Random = random.Random(1)
    Words = ("pick up the red candy wrapper cup basket place push object block tape measure (outlined in green) at X Y Z cm. , ; : - _ "
             "12 200 31 255 0 128 3.5 -2.0 Task State Action \n naïve café 你好 <loc0012> <seg012> é ü \t").split(" ")
    Made_ = []
    for Number in range(3000):
        Text = " ".join(Random.choice(Words) for _ in range(Random.randint(1, 30)))
        Made_.append(f"Task: {Text}, State: {' '.join(str(Random.randint(0, 255)) for _ in range(6))};\nAction: " if Number % 3 == 0 else Text)
    Differ = 0
    for Text in (*Prompts, *Made_):
        Want = [Pieces.bos_id()] + Pieces.encode(Text)
        Got = Loaded(Text, max_length=200, padding="max_length", truncation=True, padding_side="right")
        Ids = [Id for Id, Mask in zip(Got["input_ids"], Got["attention_mask"]) if Mask]
        if Ids != Want[:200]:
            Differ += 1
            if Differ <= 3:
                Problems.append(f"ids differ for {Text[:40]!r}: {Ids[:12]} against SentencePiece's {Want[:12]}")
    if Differ > 3:
        Problems.append(f"{Differ} of {len(Prompts) + len(Made_)} prompts differ in all")
    return Problems


def Main() -> int:
    Parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    Parser.add_argument("--cache", default=str(DefaultCache()))
    Parser.add_argument("--list", action="store_true", help="only check the licenses, the gate and the sizes")
    Parser.add_argument("--tokenizer-only", action="store_true")
    Args = Parser.parse_args()
    Models = Path(Args.cache) / "vla" / "models"
    Ok = True
    if not Args.tokenizer_only:
        Ok = Checkpoint(Models, Args.list) and Ok
    Ok = Tokenizer(Models, Args.list) and Ok
    print("finished" if Ok else "finished WITH PROBLEMS", flush=True)
    return 0 if Ok else 1


if __name__ == "__main__":
    sys.exit(Main())
