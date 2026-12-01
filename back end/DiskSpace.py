"""Low disk space is warned about and never acted on: nothing is deleted to make room (Aaran, 2026-11-17).

Recordings, captures, logs and the training datasets are all kept for good now (no 7-day video retention, no log
count cap). What stands in for the deletion is a warning: once the drive the captures and datasets live on has less
than WarnBelowBytes free, the bridge's GET /health says so ("disk": {"low": true, "warning": ...}), and a line goes to
the log when it first goes low, again every RepeatWarningS while it stays low, and once when it recovers. Room is
made by hand, and only by hand: `python Prune.py` (it lists by default, and never touches selfcal/).

The session recorder still pauses its video (and the dataset writer its frames) below their own, lower floors, so a
full drive never stops the arm; that is not a deletion either.

  SO101_DISK_WARN_GB    the threshold in GB (default 50)

  python DiskSpace.py [<folder>]   prints the status of the drive a folder is on (default: back end/captures)
"""

from __future__ import annotations

import datetime
import json
import os
import shutil
import sys
import threading
import time
from pathlib import Path
from typing import Any, Callable

BackendRoot = Path(__file__).resolve().parent
WarnBelowBytes = float(os.environ.get("SO101_DISK_WARN_GB", "50")) * 1e9
CheckEveryS = 60.0
RepeatWarningS = 1800.0


def DefaultFolder() -> Path:
    """The captures folder (SO101_CAPTURES_ROOT points tests elsewhere); the datasets sit beside it on the same drive."""
    return Path(os.environ.get("SO101_CAPTURES_ROOT") or BackendRoot / "captures")


def _Existing(Folder: Path) -> Path:
    """Folder, or its nearest parent that exists (a captures folder not made yet is on its parent's drive)."""
    Folder = Path(Folder).resolve()
    while not Folder.exists() and Folder.parent != Folder:
        Folder = Folder.parent
    return Folder


def Check(Folder: Path | str | None = None, WarnBelow: float = WarnBelowBytes,
          Usage: Callable[[Path], Any] = shutil.disk_usage) -> dict[str, Any]:
    """The drive Folder is on: {"path", "free_gb", "total_gb", "used_fraction", "warn_below_gb", "low", "warning",
    "deletes": False}. "low" is True below WarnBelow bytes free. Never raises: an unreadable drive reports "error"."""
    Where = _Existing(Path(Folder) if Folder else DefaultFolder())
    Report: dict[str, Any] = {"path": str(Where), "warn_below_gb": round(WarnBelow / 1e9, 1), "low": False,
                              "warning": None, "deletes": False}
    try:
        Totals = Usage(Where)
    except OSError as Exc:
        return {**Report, "error": f"{type(Exc).__name__}: {Exc}"}
    Free, Total = float(Totals.free), float(Totals.total)
    Report.update(free_gb=round(Free / 1e9, 2), total_gb=round(Total / 1e9, 2),
                  used_fraction=round(1.0 - Free / Total, 4) if Total > 0 else None)
    if Free < WarnBelow:
        Report["low"] = True
        Report["warning"] = (f"Low disk space: {Free / 1e9:.1f} GB free on {Where.anchor or Where} (warns below "
                             f"{WarnBelow / 1e9:.0f} GB). Nothing is deleted automatically: make room by hand "
                             f"(python \"back end\\Prune.py\" lists what could go).")
    return Report


class Watch:
    """A cached Check that logs: Status() re-checks at most every Every seconds, says when the drive first goes low,
    every Repeat seconds while it stays low, and when it recovers. Thread-safe and quick (one disk_usage call)."""

    def __init__(Self, Folder: Path | str | None = None, WarnBelow: float = WarnBelowBytes, Every: float = CheckEveryS,
                 Repeat: float = RepeatWarningS, Say: Callable[[str], None] | None = None,
                 Usage: Callable[[Path], Any] = shutil.disk_usage):
        Self.Folder, Self.WarnBelow, Self.Every, Self.Repeat = Folder, WarnBelow, Every, Repeat
        Self.Say = Say or (lambda Line: print(Line, file=sys.stderr, flush=True))
        Self.Usage = Usage
        Self.Lock = threading.Lock()
        Self.Last: dict[str, Any] | None = None
        Self.CheckedAt = -1e18
        Self.WarnedAt: float | None = None
        Self.Warnings = 0
        Self.Thread: threading.Thread | None = None
        Self.Stopped = threading.Event()

    def Status(Self, Now: float | None = None) -> dict[str, Any]:
        Now = time.time() if Now is None else Now
        with Self.Lock:
            if Self.Last is not None and Now - Self.CheckedAt < Self.Every:
                return dict(Self.Last)
            Report = Check(Self.Folder, Self.WarnBelow, Self.Usage)
            Stamp = datetime.datetime.fromtimestamp(Now).strftime("%Y-%m-%d %H:%M:%S")
            if Report["low"]:
                if Self.WarnedAt is None or Now - Self.WarnedAt >= Self.Repeat:
                    Self.WarnedAt = Now
                    Self.Warnings += 1
                    Self.Say(f"{Stamp} WARNING {Report['warning']}")
            elif Self.WarnedAt is not None:
                Self.WarnedAt = None
                Self.Say(f"{Stamp} disk space recovered: {Report.get('free_gb')} GB free on {Report['path']}")
            Report["checked_at"] = Stamp
            Report["warnings_logged"] = Self.Warnings
            Self.Last, Self.CheckedAt = Report, Now
            return dict(Report)

    def Start(Self) -> "Watch":
        """Check every Every seconds in a daemon thread, so the log gets its line even when nothing asks /health."""
        if Self.Thread is None:
            def Run() -> None:
                while not Self.Stopped.is_set():
                    try:
                        Self.Status()
                    except Exception:  # a warning must never take anything down
                        pass
                    Self.Stopped.wait(Self.Every)
            Self.Thread = threading.Thread(target=Run, name="DiskSpaceWatch", daemon=True)
            Self.Thread.start()
        return Self

    def Stop(Self) -> None:
        Self.Stopped.set()


def Main(Arguments: list[str] | None = None) -> int:
    Arguments = sys.argv[1:] if Arguments is None else Arguments
    print(json.dumps(Check(Path(Arguments[0]) if Arguments else None), indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(Main())
