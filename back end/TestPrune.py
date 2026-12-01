"""Nothing is deleted by itself (2026-11-17), only by hand (Prune.py), and selfcal/ never; low disk space is warned
about instead (DiskSpace.py).

Everything happens in a scratch folder (TestArtifacts/Prune, git-ignored), never in back end/captures or datasets; the
log folders Prune looks in are pointed there too.

Run:  python TestPrune.py
"""
import hashlib
import io
import os
import shutil
import time
import unittest
from collections import namedtuple
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path
from unittest.mock import patch

Scratch = Path(__file__).resolve().parent / "TestArtifacts" / "Prune"
Captures = Scratch / "captures"
Datasets = Scratch / "datasets"
AppLogs = Scratch / "app"
SdkLogs = Scratch / "Log"
os.environ["SO101_CAPTURES_ROOT"] = str(Captures)
os.environ["SO101_DATASETS_ROOT"] = str(Datasets)

import DiskSpace  # noqa: E402
import Prune  # noqa: E402

Now = time.mktime((2026, 11, 17, 12, 0, 0, 0, 0, -1))
Old = Now - 90 * 86400
Young = Now - 2 * 86400
Day = lambda When: time.strftime("%Y-%m-%d", time.localtime(When))  # noqa: E731
Clock = lambda When: time.strftime("%H%M%S", time.localtime(When))  # noqa: E731


def Make(Path_: Path, When: float, Content: bytes = b"x" * 100) -> Path:
    Path_.parent.mkdir(parents=True, exist_ok=True)
    Path_.write_bytes(Content)
    os.utime(Path_, (When, When))
    return Path_


def Snapshot(Folder: Path = Scratch) -> dict[str, str]:
    Files = {}
    for Current, _, Names in os.walk(Folder):
        for Name in Names:
            File = Path(Current) / Name
            Files[File.relative_to(Scratch).as_posix()] = hashlib.sha1(File.read_bytes()).hexdigest()
    return Files


def Build() -> None:
    shutil.rmtree(Scratch, ignore_errors=True)
    D, C = Day(Old), Clock(Old)
    # Video: an old segment pair and clip pair, a young segment.
    for Name in (f"{C}_100_depthcam.mp4", f"{C}_100_depthcam.frames.jsonl"):
        Make(Captures / D / "recording" / "video" / Name, Old)
    for Name in (f"{C}_101_task.webm", f"{C}_101_task.json"):
        Make(Captures / D / Name, Old)
    Make(Captures / Day(Young) / "recording" / "video" / f"{Clock(Young)}_100_depthcam.mp4", Young)
    # Kept for good: calibration archives with video-like and log-like names in them, the text logs.
    for Relative in (f"{D}/selfcal/runs/20260819-093000/camera_calibration.json", f"{D}/selfcal/{C}_102_task.webm",
                     f"{D}/selfcal/runs/x/api-output.1.log", "selfcal/global.json", f"{D}/desk_remeasure/{C}_103_task.json",
                     f"{D}/recording/ai.jsonl", f"{D}/recording/images/ab.jpg", f"{D}/recording/depth/ab.png"):
        Make(Captures / Relative, Old)
    # Datasets: an old episode, an old one marked KEEP, a young one, a calibration-named folder, an export.
    for Name in ("episode.json", "frames.jsonl", "rgb.mp4", "depth.mkv"):
        Make(Datasets / D / f"{C}_000_ai_task" / Name, Old)
        Make(Datasets / D / f"{C}_001_manual" / Name, Old)
        Make(Datasets / Day(Young) / f"{Clock(Young)}_000_ai_task" / Name, Young)
    Make(Datasets / D / f"{C}_001_manual" / Prune.KeepMarker, Old)
    Make(Datasets / D / "selfcal" / "episode.json", Old)
    Make(Datasets / "lerobot" / "clancy" / "meta" / "info.json", Old)
    Make(Datasets / "exports" / "pointing.jsonl", Old)
    # Logs: live ones, rotated old ones (new stamped names and the numbered ones from before), a rotated young one.
    for Folder in (AppLogs, Captures, SdkLogs):
        Make(Folder / "api-output.log", Old)
    Make(AppLogs / "api-output.20260801-101500.log", Old)
    Make(AppLogs / "api-error.2.log", Old)
    Make(AppLogs / "api-output.20261116-101500.log", Young)
    Make(Captures / "recorder-output.20260801-101500-1.log", Old)
    Make(SdkLogs / "OrbbecSDK.log.3.txt", Old)
    Make(SdkLogs / "OrbbecSDK.log.txt", Old)


class PruneTests(unittest.TestCase):
    def setUp(Self):
        Build()
        Self.Patch = patch.object(Prune, "LogFolders", lambda _Captures: [AppLogs, Captures, SdkLogs])
        Self.Patch.start()

    def tearDown(Self):
        Self.Patch.stop()
        shutil.rmtree(Scratch, ignore_errors=True)

    def Run(Self, *Arguments: str) -> tuple[int, str]:
        Out = io.StringIO()
        with redirect_stdout(Out), redirect_stderr(io.StringIO()):
            try:
                Code = Prune.Main(list(Arguments))
            except SystemExit as Exit:
                Code = Exit.code
        return Code, Out.getvalue()

    def TestWithoutAnAgeNothingIsDeleted(Self):
        Before = Snapshot()
        Code, Out = Self.Run()
        Self.assertEqual(Code, 0)
        Self.assertIn("Nothing deleted", Out)
        Self.assertIn("datasets_gb", Out)
        Code, _ = Self.Run("--delete", "--what", "video,datasets,logs")
        Self.assertNotEqual(Code, 0, "--delete needs --older-than")
        Code, Out = Self.Run("--older-than", "30", "--what", "video,datasets,logs")
        Self.assertEqual(Code, 0)
        Self.assertIn("add --delete", Out)
        Self.assertEqual(Snapshot(), Before, "listing and refusals change nothing")

    def TestAPruneDeletesOnlyWhatWasAskedAndNeverSelfcal(Self):
        Before = Snapshot()
        Kept = {Key: Value for Key, Value in Before.items() if "selfcal" in Key or "desk_remeasure" in Key}
        Self.assertGreaterEqual(len(Kept), 6)
        Code, _ = Self.Run("--older-than", "30", "--what", "datasets", "--delete")
        Self.assertEqual(Code, 0)
        After = Snapshot()
        D, C = Day(Old), Clock(Old)
        Self.assertFalse((Datasets / D / f"{C}_000_ai_task").exists(), "the old episode went, folder and all")
        Self.assertTrue((Datasets / D / f"{C}_001_manual" / "rgb.mp4").is_file(), "an episode marked KEEP stays")
        Self.assertTrue((Datasets / Day(Young) / f"{Clock(Young)}_000_ai_task" / "rgb.mp4").is_file())
        Self.assertTrue((Datasets / D / "selfcal" / "episode.json").is_file(), "a selfcal folder is never an episode to delete")
        Self.assertTrue((Datasets / "lerobot" / "clancy" / "meta" / "info.json").is_file(), "exports are never looked at")
        Gone = set(Before) - set(After)
        Self.assertEqual(Gone, {f"datasets/{D}/{C}_000_ai_task/{Name}" for Name in ("episode.json", "frames.jsonl", "rgb.mp4", "depth.mkv")})
        Self.assertIn("deleted episode", (Captures / Prune.LogName).read_text(encoding="utf-8"))
        # Everything, a year and more back: still no calibration archive is touched.
        Code, _ = Self.Run("--older-than", "0", "--what", "video,datasets,logs", "--delete")
        Self.assertEqual(Code, 0)
        Final = Snapshot()
        Self.assertEqual({Key: Final.get(Key) for Key in Kept}, Kept, "selfcal/ and desk_remeasure/ are never deleted")
        for Live in ("app/api-output.log", "captures/api-output.log", "Log/api-output.log", "Log/OrbbecSDK.log.txt",
                     f"captures/{D}/recording/ai.jsonl", f"captures/{D}/recording/images/ab.jpg"):
            Self.assertIn(Live, Final, f"{Live}: never deleted (a live log, or the text logs)")

    def TestOldVideoAndRotatedLogsGoOnlyWhenAsked(Self):
        D, C = Day(Old), Clock(Old)
        Code, Out = Self.Run("--older-than", "30", "--what", "video,logs", "--delete")
        Self.assertEqual(Code, 0, Out)
        Self.assertFalse((Captures / D / "recording" / "video" / f"{C}_100_depthcam.mp4").exists())
        Self.assertFalse((Captures / D / f"{C}_101_task.webm").exists())
        Self.assertTrue((Captures / Day(Young) / "recording" / "video" / f"{Clock(Young)}_100_depthcam.mp4").is_file())
        for Gone in (AppLogs / "api-output.20260801-101500.log", AppLogs / "api-error.2.log",
                     Captures / "recorder-output.20260801-101500-1.log", SdkLogs / "OrbbecSDK.log.3.txt"):
            Self.assertFalse(Gone.exists(), Gone)
        Self.assertTrue((AppLogs / "api-output.20261116-101500.log").is_file(), "a young rotated log stays")
        Self.assertTrue((Datasets / D / f"{C}_000_ai_task" / "rgb.mp4").is_file(), "datasets were not asked for")

    def TestProtectedPaths(Self):
        Self.assertTrue(Prune.Protected(Path("captures/2026-10-01/selfcal/runs/x.jpg")))
        Self.assertTrue(Prune.Protected(Path("C:/x/SelfCal/y")))
        Self.assertTrue(Prune.Protected(Path("captures/desk_remeasure/a.json")))
        Self.assertFalse(Prune.Protected(Path("captures/2026-10-01/recording/video/a.mp4")))


class DiskSpaceTests(unittest.TestCase):
    Totals = namedtuple("Totals", "total used free")

    def TestLowIsBelowTheThresholdAndNothingIsDeleted(Self):
        Plenty = DiskSpace.Check(Scratch, 50e9, lambda _: Self.Totals(2e12, 1e12, 1e12))
        Self.assertEqual((Plenty["low"], Plenty["warning"], Plenty["deletes"]), (False, None, False))
        Self.assertEqual((Plenty["free_gb"], Plenty["total_gb"], Plenty["used_fraction"]), (1000.0, 2000.0, 0.5))
        Low = DiskSpace.Check(Scratch, 50e9, lambda _: Self.Totals(2e12, 1.99e12, 10e9))
        Self.assertTrue(Low["low"])
        Self.assertIn("10.0 GB free", Low["warning"])
        Self.assertIn("Prune.py", Low["warning"])
        Self.assertIn("error", DiskSpace.Check(Scratch, 50e9, lambda _: (_ for _ in ()).throw(OSError("gone"))))

    def TestAFolderNotMadeYetIsOnItsParentsDrive(Self):
        Report = DiskSpace.Check(Scratch / "no" / "such" / "folder")
        Self.assertTrue(Path(Report["path"]).exists())
        Self.assertGreater(Report["total_gb"], 0)

    def TestTheWatchCachesAndLogsOnceThenRepeatsAndRecovers(Self):
        Lines, Free = [], [10e9]
        Watch = DiskSpace.Watch(Scratch, WarnBelow=50e9, Every=60, Repeat=1800, Say=Lines.append,
                                Usage=lambda _: Self.Totals(2e12, 2e12 - Free[0], Free[0]))
        Self.assertTrue(Watch.Status(1000.0)["low"])
        Free[0] = 100e9
        Self.assertTrue(Watch.Status(1030.0)["low"], "cached for Every seconds")
        Free[0] = 10e9
        Watch.Status(1100.0)
        Self.assertEqual(len(Lines), 1, "once per Repeat while it stays low")
        Watch.Status(3000.0)
        Self.assertEqual(len(Lines), 2)
        Free[0] = 100e9
        Self.assertFalse(Watch.Status(3100.0)["low"])
        Self.assertIn("recovered", Lines[-1])
        Self.assertEqual(Watch.Status(3200.0)["warnings_logged"], 2)

    def TestTheBridgeHealthReportsTheDrive(Self):
        Source = (Path(__file__).resolve().parent / "bridge_server.py").read_text(encoding="utf-8")
        Self.assertIn('"disk": DiskWatch.Status()', Source, "GET /health carries the disk status")
        Self.assertIn("DiskWatch.Start()", Source, "the bridge logs a low drive even with no /health poll")


def load_tests(Loader, Tests, Pattern):
    """`python -m unittest TestPrune` runs the Test* methods too (unittest names this hook)."""
    Prefixed = unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return unittest.TestSuite(Prefixed.loadTestsFromTestCase(Case) for Case in (PruneTests, DiskSpaceTests))


if __name__ == "__main__":
    Loader = unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    Result = unittest.TextTestRunner(verbosity=2).run(unittest.TestSuite(Loader.loadTestsFromTestCase(Case) for Case in (PruneTests, DiskSpaceTests)))
    raise SystemExit(not Result.wasSuccessful())
