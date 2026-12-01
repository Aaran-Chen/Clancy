"""Downloads the open models and LeRobot datasets the VLA skill trains on, into TrainingCache\\vla\\ (Aaran approved
these on 2026-11-18: smolvla_base, svla_so101_pickplace and other open SO-100/SO-101 LeRobot sets, up to 100 GB in
all, open licenses only, never gated, no terms accepted, no login, no token).

Standard library only (it runs on any Python; nothing is installed). Before each repo it asks the Hugging Face API
again for the license tag and the gate, and refuses the repo unless the license is an open one and it is not gated.
Files already there at the right size are skipped, so a second run resumes. A manifest (repo, license, files, bytes)
is written beside the downloads.

  python DownloadVlaData.py [--cache <TrainingCache>] [--set first|more|all] [--list]
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
import urllib.parse
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from fnmatch import fnmatch
from pathlib import Path

Endpoint = "https://huggingface.co"
OpenLicenses = {"apache-2.0", "mit", "cc-by-4.0", "cc0-1.0", "bsd-3-clause", "bsd-2-clause"}
CapBytes = 100 * 1024 ** 3
Agent = {"User-Agent": "clancy-vla-download/1.0"}

# (kind, repo, which set, files to leave out). The first set is the handoff's "yes" rows (about 5.9 GB); "more"
# adds the larger SO-101 pick-and-place set for variety (still far under the cap).
Repos = [
    ("model", "lerobot/smolvla_base", "first", []),
    # SmolVLA builds its vision-language part from this repo's config, tokenizer and processor; its weights are
    # already inside smolvla_base, so they are left out.
    ("model", "HuggingFaceTB/SmolVLM2-500M-Video-Instruct", "first", ["*.safetensors", "*.bin", "onnx/*", "*.gguf", "*.pt"]),
    ("dataset", "lerobot/svla_so101_pickplace", "first", []),
    ("dataset", "lerobot/svla_so100_pickplace", "first", []),
    ("dataset", "lerobot/svla_so100_stacking", "first", []),
    ("dataset", "lerobot/svla_so100_sorting", "first", []),
    ("dataset", "SO-101-robot-learning/so101_pick_place", "first", []),
    ("dataset", "kmg0620/so101_bomb_pick_place_v1", "first", []),
    ("dataset", "IlyaGusev/so101_pick_gum", "first", []),
    ("dataset", "DmitryStrog/so101_pnp_merged_500", "more", []),
]


def Get(Url: str) -> tuple[bytes, dict[str, str]]:
    for Try in range(6):
        try:
            with urllib.request.urlopen(urllib.request.Request(Url, headers=Agent), timeout=60) as Reply:
                return Reply.read(), dict(Reply.headers)
        except Exception as Error:  # noqa: BLE001 (network: retry, then give up loudly)
            if Try == 5:
                raise
            time.sleep(2 + 3 * Try)
    raise RuntimeError("unreachable")


def Info(Kind: str, Repo: str) -> dict:
    Path_ = f"/api/{'datasets' if Kind == 'dataset' else 'models'}/{Repo}"
    return json.loads(Get(Endpoint + Path_)[0])


def Files(Kind: str, Repo: str) -> list[dict]:
    Url = f"{Endpoint}/api/{'datasets' if Kind == 'dataset' else 'models'}/{Repo}/tree/main?recursive=true&expand=false"
    Out = []
    while Url:
        Body, Headers = Get(Url)
        Out += [Item for Item in json.loads(Body) if Item.get("type") == "file"]
        Link = Headers.get("Link") or Headers.get("link") or ""
        Url = ""
        for Part in Link.split(","):
            if 'rel="next"' in Part:
                Url = Part.split(";")[0].strip().strip("<>")
    return Out


def License(Meta: dict) -> str:
    Card = Meta.get("cardData") or {}
    Value = Card.get("license") or ""
    if not Value:
        Value = next((Tag.split(":", 1)[1] for Tag in Meta.get("tags", []) if Tag.startswith("license:")), "")
    return str(Value).lower()


def Fetch(Kind: str, Repo: str, Item: dict, Folder: Path) -> int:
    Target = Folder / Item["path"]
    Size = int(Item.get("size") or 0)
    if Target.exists() and (Target.stat().st_size == Size or not Item.get("lfs")):
        return 0
    Target.parent.mkdir(parents=True, exist_ok=True)
    Prefix = f"{Endpoint}/datasets/{Repo}" if Kind == "dataset" else f"{Endpoint}/{Repo}"
    Url = f"{Prefix}/resolve/main/{urllib.parse.quote(Item['path'])}"
    Part = Target.with_name(Target.name + ".part")
    for Try in range(6):
        try:
            with urllib.request.urlopen(urllib.request.Request(Url, headers=Agent), timeout=120) as Reply, open(Part, "wb") as Out:
                while Chunk := Reply.read(1 << 20):
                    Out.write(Chunk)
            # A large (LFS) file must come whole; a small text file in git may be served with other line ends.
            if Size and Part.stat().st_size != Size and Item.get("lfs"):
                raise IOError(f"{Item['path']}: {Part.stat().st_size} bytes, expected {Size}")
            os.replace(Part, Target)
            return Size
        except Exception:  # noqa: BLE001
            if Try == 5:
                raise
            time.sleep(3 + 5 * Try)
    return 0


def Main() -> int:
    Parser = argparse.ArgumentParser()
    Parser.add_argument("--cache", default=str(Path(__file__).resolve().parents[2] / "TrainingCache"))
    Parser.add_argument("--set", default="first", choices=["first", "more", "all"])
    Parser.add_argument("--list", action="store_true", help="only check licenses, gates and sizes")
    Parser.add_argument("--workers", type=int, default=8)
    Args = Parser.parse_args()
    Vla = Path(Args.cache) / "vla"
    ManifestPath = Vla / "datasets" / "MANIFEST.json"
    Manifest = json.loads(ManifestPath.read_text(encoding="utf-8")) if ManifestPath.exists() else {}
    Chosen = [Row for Row in Repos if Args.set == "all" or Row[2] == Args.set]
    Total = sum(int(Entry.get("bytes", 0)) for Entry in Manifest.values())
    for Kind, Repo, _, Leave in Chosen:
        Meta = Info(Kind, Repo)
        Lic, Gated = License(Meta), Meta.get("gated", False)
        # Logs a dataset author left beside the data are not data (one changed size under us, 2026-11-18).
        Items = [Item for Item in Files(Kind, Repo) if not any(fnmatch(Item["path"], Pattern) for Pattern in [*Leave, "*.log"])]
        Bytes = sum(int(Item.get("size") or 0) for Item in Items)
        print(f"{Repo}: license {Lic or '(none)'}, gated {Gated}, {len(Items)} files, {Bytes / 1e9:.2f} GB", flush=True)
        if Gated not in (False, None) or Meta.get("private") or Meta.get("disabled"):
            print(f"  REFUSED: gated or private", flush=True)
            continue
        if Lic not in OpenLicenses:
            print(f"  REFUSED: license {Lic or '(none)'} is not on the open list", flush=True)
            continue
        if Args.list:
            continue
        Before = int(Manifest.get(Repo, {}).get("bytes", 0))
        if Total - Before + Bytes > CapBytes:
            print(f"  REFUSED: would pass the {CapBytes / 1024 ** 3:.0f} GB cap", flush=True)
            continue
        Folder = Vla / ("datasets" if Kind == "dataset" else "models") / Repo.replace("/", "__")
        Start = time.time()
        with ThreadPoolExecutor(Args.workers) as Pool:
            Got = sum(Pool.map(lambda Item: Fetch(Kind, Repo, Item, Folder), Items))
        Total += Bytes - Before
        Manifest[Repo] = {"kind": Kind, "license": Lic, "gated": Gated, "sha": Meta.get("sha", ""), "files": len(Items),
                          "bytes": Bytes, "folder": str(Folder), "left_out": Leave,
                          "url": f"{Endpoint}/{'datasets/' if Kind == 'dataset' else ''}{Repo}",
                          "finished": time.strftime("%Y-%m-%dT%H:%M:%S")}
        ManifestPath.parent.mkdir(parents=True, exist_ok=True)
        ManifestPath.write_text(json.dumps(Manifest, indent=1), encoding="utf-8")
        print(f"  done: {Got / 1e9:.2f} GB new in {time.time() - Start:.0f} s ({Total / 1e9:.2f} GB in all)", flush=True)
    print("finished", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(Main())
