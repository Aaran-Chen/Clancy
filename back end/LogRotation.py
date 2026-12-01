"""Logs rolled over at a size, every old one kept: nothing is ever deleted or cut (Aaran, 2026-11-17).

RotateLog(Log, CapBytes): once Log is larger than CapBytes (or, with Always, once it is not empty), it is renamed to
name.<YYYYMMDD-HHMMSS>.log (the time it was rotated; "-1", "-2" when that name is taken) and the program that opens
Log next starts a fresh one. The old ones all stay. Until 2026-11-17 only the last three were kept and a log over the
cap was cut to its newest lines (audit 2 M4: a 337 MB bridge access log); the access log no longer gets the polls
that made it grow (bridge_server.RoutinePollFilter), and low disk space is warned about instead (DiskSpace.py).
Old logs are removed only by hand: `python Prune.py --what logs --older-than <days> --delete`.

The stamp goes before the extension, as the Orbbec SDK names its own (OrbbecSDK.log.txt -> OrbbecSDK.log.<stamp>.txt),
so .log files stay .log. Logs rotated before 2026-11-17 are named name.1.log, name.2.log, ... and are left as they are.

Run it before a program opens the log for writing: Windows cannot rename a log another process holds open, and
RotateLog then leaves everything as it was and says so ("busy").

  python LogRotation.py <log> [<log> ...] [--cap-mb 20] [--always]
      the launchers, before they start the bridge. --always rotates any log that is not empty, whatever its size: for
      the PowerShell launchers, whose Start-Process empties the log it writes to. (--keep is still accepted, and
      ignored: every old log is kept.)
"""

from __future__ import annotations

import argparse
import os
import sys
import time
from pathlib import Path


def RotatedName(Log: Path, Number: int) -> Path:
    """name.log -> name.<Number>.log: how logs were numbered before 2026-11-17 (still found beside the new ones)."""
    return Log.with_name(f"{Log.stem}.{Number}{Log.suffix}")


def ArchiveName(Log: Path, When: float | None = None) -> Path:
    """name.log -> name.<YYYYMMDD-HHMMSS>.log, or name.<stamp>-<n>.log when that is taken (never an existing file)."""
    Stamp = time.strftime("%Y%m%d-%H%M%S", time.localtime(time.time() if When is None else When))
    for Count in range(10000):
        Candidate = Log.with_name(f"{Log.stem}.{Stamp}{f'-{Count}' if Count else ''}{Log.suffix}")
        if not Candidate.exists():
            return Candidate
    raise OSError(f"no free archive name for {Log.name} at {Stamp}")


def RotateLog(Log: Path | str, CapBytes: int, Keep: int | None = None, Always: bool = False,
              When: float | None = None) -> str:
    """Rotate Log when it is over CapBytes (or, with Always, when it is not empty). Returns what happened: "missing",
    "kept" (small enough), "rotated" (renamed whole to ArchiveName) or "busy: <why>" (another process holds it open;
    nothing changed). Keep is ignored (every rotated log is kept). Never deletes anything, never raises."""
    del Keep  # kept for the callers that still pass it: nothing is deleted any more
    Log = Path(Log)
    try:
        Size = Log.stat().st_size
    except FileNotFoundError:
        return "missing"
    except OSError as Exc:
        return f"busy: {Exc}"
    if Size == 0 or (Size <= CapBytes and not Always):
        return "kept"
    try:
        os.rename(Log, ArchiveName(Log, When))  # rename, not replace: an archive is never overwritten
    except OSError as Exc:
        return f"busy: {Exc}"
    return "rotated"


def Main(Arguments: list[str] | None = None) -> int:
    Parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    Parser.add_argument("logs", nargs="+", type=Path)
    Parser.add_argument("--cap-mb", type=float, default=20.0)
    Parser.add_argument("--keep", type=int, default=None, help="ignored: every old log is kept (accepted for old launchers)")
    Parser.add_argument("--always", action="store_true", help="rotate any log that is not empty, whatever its size")
    Args = Parser.parse_args(Arguments)
    for Log in Args.logs:
        Result = RotateLog(Log, int(Args.cap_mb * 1e6), Always=Args.always)
        if Result not in ("missing", "kept"):
            print(f"{Log}: {Result}", file=sys.stderr if Result.startswith("busy") else sys.stdout)
    return 0


if __name__ == "__main__":
    raise SystemExit(Main())
