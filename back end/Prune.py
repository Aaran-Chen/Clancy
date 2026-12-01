"""Make room by hand: the only thing that ever deletes recordings, datasets or old logs (Aaran, 2026-11-17).

Nothing is deleted automatically any more: the session video, the per-task clips, the training datasets and every
rotated log are kept (VideoRetention.py no longer runs by itself, LogRotation.py keeps every old log). When the drive
runs low the bridge warns (DiskSpace.py: GET /health "disk", and the log) and this is how you choose what goes.

  python Prune.py                                  what there is: size per kind, nothing deleted
  python Prune.py --older-than 60                  lists what is older than 60 days, of --what (default: video)
  python Prune.py --older-than 60 --delete         deletes that, and logs every file in captures/prune.log
      --what video,datasets,logs                   which kinds (any of them, comma separated)
      [--captures <folder>] [--datasets <folder>]  (default: back end/captures, back end/datasets)

The kinds:
  video     the session recorder's segments and frame indexes and the page's per-task clips with their sidecars, by
            VideoRetention.py's rules (old by both the time in the name and the last write; the video
            captures/video_keep.txt names is kept, see KeepVideo.py)
  datasets  whole training-data episodes, datasets/YYYY-MM-DD/<episode>/ (DatasetRecorder.py), old by both the day and
            the last write of every file in it; an episode with a file named KEEP in it is kept; exports (LeRobot
            folders, JSONL) outside the day folders are never looked at
  logs      rotated logs only (name.<YYYYMMDD-HHMMSS>.log, name.<n>.log, OrbbecSDK.log.<...>.txt), never a live one:
            the bridge's in AI Controlled WebApp/, the recorder's in captures/, the camera SDK's in back end/Log/

Never deleted, whatever is asked: selfcal/ and desk_remeasure/ (any path with either folder in it is refused, the
calibration archives Aaran keeps for good), the text logs (ai.jsonl, grounding.jsonl, bridge_events.jsonl, ...), the
images/ and depth/ they point into, the AI's photos, the calibration files, and anything outside the folders above.
Links and junctions are never followed.
"""

from __future__ import annotations

import argparse
import datetime
import os
import re
import sys
import time
from pathlib import Path
from typing import Any, Callable

import VideoRetention

BackendRoot = Path(__file__).resolve().parent
AppRoot = BackendRoot.parent / "AI Controlled WebApp"
Kinds = ("video", "datasets", "logs")
ProtectedFolders = frozenset({"selfcal", "desk_remeasure"})
LogName = "prune.log"
KeepMarker = "KEEP"
DayName = re.compile(r"^\d{4}-\d{2}-\d{2}$")
RotatedLog = re.compile(r"^.+\.(?:\d{8}-\d{6}(?:-\d+)?|\d{1,4})\.(?:log|txt)$")


def DefaultCaptures() -> Path:
    return Path(os.environ.get("SO101_CAPTURES_ROOT") or BackendRoot / "captures")


def DefaultDatasets() -> Path:
    return Path(os.environ.get("SO101_DATASETS_ROOT") or BackendRoot / "datasets")


def Protected(Path_: Path) -> bool:
    """Whether a path is in a calibration archive (selfcal/, desk_remeasure/): never deleted, by any kind."""
    return any(Part.lower() in ProtectedFolders for Part in Path(Path_).parts)


def _Plain(Entry: os.DirEntry) -> bool:
    if Entry.is_symlink():
        return False
    IsJunction = getattr(Entry, "is_junction", None)
    return not (IsJunction() if IsJunction else os.path.isjunction(Entry.path))


def _Entries(Folder: Path) -> list[os.DirEntry]:
    try:
        with os.scandir(Folder) as Entries:
            return [Entry for Entry in Entries if _Plain(Entry)]
    except OSError:
        return []


def _TreeFiles(Folder: Path) -> list[Path]:
    """Every file under Folder, no link or junction followed."""
    Files, Stack = [], [Path(Folder)]
    while Stack:
        for Entry in _Entries(Stack.pop()):
            if Entry.is_dir(follow_symlinks=False):
                Stack.append(Path(Entry.path))
            elif Entry.is_file(follow_symlinks=False):
                Files.append(Path(Entry.path))
    return Files


def Size(Folder: Path) -> int:
    Total = 0
    for File in _TreeFiles(Folder):
        try:
            Total += File.stat(follow_symlinks=False).st_size
        except OSError:
            pass
    return Total


def DayStart(Name: str) -> float | None:
    try:
        return datetime.datetime.strptime(Name, "%Y-%m-%d").timestamp()
    except ValueError:
        return None


def DatasetEpisodes(Datasets: Path) -> list[dict[str, Any]]:
    """Every recorded episode: {"folder", "day_start", "last_write", "bytes", "kept"}."""
    Found = []
    for Day in _Entries(Path(Datasets)):
        Start = DayStart(Day.name) if DayName.match(Day.name) and Day.is_dir(follow_symlinks=False) else None
        if Start is None:
            continue
        for Episode in _Entries(Path(Day.path)):
            if not Episode.is_dir(follow_symlinks=False) or Protected(Path(Episode.path)):
                continue
            Files = _TreeFiles(Path(Episode.path))
            Stats = []
            for File in Files:
                try:
                    Stats.append(File.stat(follow_symlinks=False))
                except OSError:
                    pass
            Found.append({"folder": Path(Episode.path), "day_start": Start, "files": Files,
                          "last_write": max((Stat.st_mtime for Stat in Stats), default=Start),
                          "bytes": sum(Stat.st_size for Stat in Stats),
                          "kept": (Path(Episode.path) / KeepMarker).exists()})
    return sorted(Found, key=lambda Item: (Item["day_start"], str(Item["folder"])))


def LogFolders(Captures: Path) -> list[Path]:
    return [AppRoot, Path(Captures), BackendRoot / "Log"]


def RotatedLogs(Captures: Path) -> list[Path]:
    """Rotated logs only (LogRotation's archives, old numbered ones, the SDK's): never a log a program still writes."""
    Logs = []
    for Folder in LogFolders(Captures):
        for Entry in _Entries(Folder):
            if Entry.is_file(follow_symlinks=False) and RotatedLog.match(Entry.name) and not Protected(Path(Entry.path)):
                Logs.append(Path(Entry.path))
    return sorted(Logs)


def Stamp(When: float) -> str:
    return time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(When))


def Plan(Captures: Path, Datasets: Path, What: tuple[str, ...], Days: float, Now: float) -> dict[str, Any]:
    """What a prune of What older than Days would delete: {"video": RunRetention's listing, "datasets": [episodes],
    "logs": [paths], "bytes": {kind: n}}. Deletes nothing."""
    Cutoff = Now - Days * 86400.0
    Result: dict[str, Any] = {"cutoff": Cutoff, "bytes": {}}
    if "video" in What:
        Listing = VideoRetention.RunRetention(Captures, Now=Now, Days=Days, Delete=False)
        Listing["deleted"] = [Item for Item in Listing["deleted"] if not Protected(Path(Item))]
        Result["video"], Result["bytes"]["video"] = Listing, Listing["bytes"]
    if "datasets" in What:
        Old = [Episode for Episode in DatasetEpisodes(Datasets)
               if not Episode["kept"] and Episode["day_start"] + 86400.0 <= Cutoff and Episode["last_write"] < Cutoff]
        Result["datasets"], Result["bytes"]["datasets"] = Old, sum(Episode["bytes"] for Episode in Old)
    if "logs" in What:
        Old = []
        for Log in RotatedLogs(Captures):
            try:
                if Log.stat().st_mtime < Cutoff:
                    Old.append(Log)
            except OSError:
                pass
        Result["logs"] = Old
        Result["bytes"]["logs"] = sum(Log.stat().st_size for Log in Old if Log.exists())
    return Result


def _RemoveEpisode(Episode: dict[str, Any], Lines: list[str], Errors: list[str], Now: float) -> None:
    Folder = Episode["folder"]
    if Protected(Folder):
        return
    for File in Episode["files"]:
        try:
            File.unlink()
        except OSError as Exc:
            Errors.append(f"{File}: {Exc}")
    # Empty folders, deepest first; one that still holds something (a file that could not go) stays.
    for Current, Folders, _ in sorted(os.walk(Folder, topdown=False), key=lambda Item: -len(Item[0])):
        try:
            os.rmdir(Current)
        except OSError:
            pass
    Lines.append(f"{Stamp(Now)}  deleted episode {Folder} ({Episode['bytes'] / 1e6:.1f} MB, last written {Stamp(Episode['last_write'])})")


def Prune(Captures: Path, Datasets: Path, What: tuple[str, ...], Days: float, Delete: bool = False,
          Now: float | None = None, Say: Callable[[str], None] = print) -> dict[str, Any]:
    """Lists (or, with Delete, deletes) What older than Days. Returns the Plan plus "errors" and "deleted" counts."""
    Now = time.time() if Now is None else Now
    Result = Plan(Captures, Datasets, What, Days, Now)
    Errors: list[str] = []
    Lines: list[str] = []
    if "video" in What:
        if Delete:
            Done = VideoRetention.RunRetention(Captures, Now=Now, Days=Days, Delete=True)
            Errors += Done["errors"]
            Lines += [f"{Stamp(Now)}  deleted video {Item}" for Item in Done["deleted"]]
        for Item in Result["video"]["deleted"]:
            Say(f"{'deleted' if Delete else 'would delete'} video {Item}")
    if "datasets" in What:
        for Episode in Result["datasets"]:
            Say(f"{'deleted' if Delete else 'would delete'} episode {Episode['folder']} ({Episode['bytes'] / 1e6:.1f} MB)")
            if Delete:
                _RemoveEpisode(Episode, Lines, Errors, Now)
    if "logs" in What:
        for Log in Result["logs"]:
            Say(f"{'deleted' if Delete else 'would delete'} log {Log}")
            if Delete and not Protected(Log):
                try:
                    Log.unlink()
                    Lines.append(f"{Stamp(Now)}  deleted log {Log}")
                except OSError as Exc:
                    Errors.append(f"{Log}: {Exc}")
    if Delete and (Lines or Errors):
        Lines.append(f"{Stamp(Now)}  prune by hand: {', '.join(What)} older than {Days:g} days, "
                     f"{sum(Result['bytes'].values()) / 1e9:.2f} GB; {len(Errors)} could not be deleted")
        try:
            Path(Captures).mkdir(parents=True, exist_ok=True)
            with open(Path(Captures) / LogName, "a", encoding="utf-8") as File:
                File.write("".join(Line + "\n" for Line in Lines + [f"{Stamp(Now)}  could not delete {Error}" for Error in Errors]))
        except OSError as Exc:
            Errors.append(f"{LogName}: {Exc}")
    Result["errors"] = Errors
    return Result


def Usage(Captures: Path, Datasets: Path) -> dict[str, float]:
    """Sizes in GB: the whole captures folder, its video, selfcal (kept for good), the datasets, the rotated logs."""
    Video = sum(File.stat().st_size for Unit in VideoRetention.VideoUnits(Captures) for File in Unit["files"] if File.exists())
    SelfCal = sum(Size(Path(Day.path) / Name) for Day in _Entries(Path(Captures)) if Day.is_dir(follow_symlinks=False)
                  for Name in ProtectedFolders if (Path(Day.path) / Name).is_dir()) + sum(
        Size(Path(Captures) / Name) for Name in ProtectedFolders if (Path(Captures) / Name).is_dir())
    Logs = sum(Log.stat().st_size for Log in RotatedLogs(Captures) if Log.exists())
    return {"captures_gb": round(Size(Captures) / 1e9, 3), "video_gb": round(Video / 1e9, 3),
            "calibration_archives_gb": round(SelfCal / 1e9, 3), "datasets_gb": round(Size(Datasets) / 1e9, 3),
            "rotated_logs_gb": round(Logs / 1e9, 3)}


def Main(Arguments: list[str] | None = None) -> int:
    Parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    Parser.add_argument("--older-than", type=float, default=None, metavar="DAYS", help="only what is older than this")
    Parser.add_argument("--what", default="video", help=f"comma separated, of {', '.join(Kinds)} (default: video)")
    Parser.add_argument("--delete", action="store_true", help="delete (without it, only list)")
    Parser.add_argument("--captures", type=Path, default=None)
    Parser.add_argument("--datasets", type=Path, default=None)
    Args = Parser.parse_args(Arguments)
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    Captures, Datasets = Args.captures or DefaultCaptures(), Args.datasets or DefaultDatasets()
    What = tuple(Item.strip() for Item in Args.what.split(",") if Item.strip())
    Unknown = [Item for Item in What if Item not in Kinds]
    if Unknown:
        Parser.error(f"unknown --what {', '.join(Unknown)} (choose from {', '.join(Kinds)})")
    for Key, Value in Usage(Captures, Datasets).items():
        print(f"{Key}: {Value}")
    if Args.older_than is None:
        if Args.delete:
            Parser.error("--delete needs --older-than DAYS: nothing is deleted by a default age")
        print("Nothing deleted. Add --older-than DAYS to list what is older, then --delete to delete it.")
        return 0
    Result = Prune(Captures, Datasets, What, Args.older_than, Args.delete)
    Verb = "deleted" if Args.delete else "would delete"
    print(f"{Verb} {sum(Result['bytes'].values()) / 1e9:.2f} GB ({', '.join(f'{Kind} {Bytes / 1e9:.2f}' for Kind, Bytes in Result['bytes'].items())}) "
          f"older than {Stamp(Result['cutoff'])}" + ("" if Args.delete else "; add --delete to delete it"))
    for Error in Result["errors"]:
        print(f"  could not delete {Error}")
    return 1 if Result["errors"] else 0


if __name__ == "__main__":
    raise SystemExit(Main())
