"""Logs rolled over, never deleted (LogRotation.py, 2026-11-17): rotation, every old log kept whole, the names, and a
log held open elsewhere.

All in a scratch folder (TestArtifacts/LogRotation, git-ignored).

Run:  python TestLogRotation.py
"""
import shutil
import time
import unittest
from pathlib import Path

import LogRotation

Scratch = Path(__file__).resolve().parent / "TestArtifacts" / "LogRotation"
When = time.mktime((2026, 11, 17, 10, 15, 0, 0, 0, -1))


def Lines(Count: int, Tag: str) -> bytes:
    return b"".join(f"{Tag} line {Index:06d}\n".encode() for Index in range(Count))


class RotationTests(unittest.TestCase):
    def setUp(Self):
        shutil.rmtree(Scratch, ignore_errors=True)
        Scratch.mkdir(parents=True)
        Self.Log = Scratch / "api-output.log"

    def tearDown(Self):
        shutil.rmtree(Scratch, ignore_errors=True)

    def TestALogUnderTheCapStays(Self):
        Self.Log.write_bytes(Lines(10, "a"))
        Self.assertEqual(LogRotation.RotateLog(Self.Log, 10_000, 3), "kept")
        Self.assertEqual(Self.Log.read_bytes(), Lines(10, "a"))
        Self.assertEqual(LogRotation.RotateLog(Scratch / "none.log", 10, 3), "missing")

    def TestEveryOldLogIsKeptWhateverKeepSays(Self):
        for Generation in range(5):
            # One launch each, under the cap: kept whole, as the PowerShell launchers do (Always). Keep 3 is ignored.
            Self.Log.write_bytes(Lines(100, f"g{Generation}"))
            Self.assertEqual(LogRotation.RotateLog(Self.Log, 1_000_000, 3, Always=True, When=When), "rotated")
            Self.assertFalse(Self.Log.exists())
        Names = sorted(Path_.name for Path_ in Scratch.iterdir())
        Self.assertEqual(Names, ["api-output.20261117-101500-1.log", "api-output.20261117-101500-2.log",
                                 "api-output.20261117-101500-3.log", "api-output.20261117-101500-4.log",
                                 "api-output.20261117-101500.log"], "five launches, five logs: none deleted")
        Contents = sorted((Scratch / Name).read_bytes() for Name in Names)
        Self.assertEqual(Contents, sorted(Lines(100, f"g{Generation}") for Generation in range(5)))

    def TestABigLogIsKeptWholeNeverCut(Self):
        Big = Lines(20_000, "poll")  # ~330 kB, the 337 MB access log in small
        Self.Log.write_bytes(Big)
        Self.assertEqual(LogRotation.RotateLog(Self.Log, 50_000, 3, When=When), "rotated")
        Self.assertEqual((Scratch / "api-output.20261117-101500.log").read_bytes(), Big, "every line kept")
        Self.assertFalse(Self.Log.exists())
        Self.assertFalse(any(Path_.name.endswith((".rotating", ".tmp")) for Path_ in Scratch.iterdir()))

    def TestAlwaysRotatesAnyLogThatIsNotEmpty(Self):
        Self.Log.write_bytes(b"")
        Self.assertEqual(LogRotation.RotateLog(Self.Log, 1_000, 3, Always=True), "kept", "an empty log is left alone")
        Self.Log.write_bytes(Lines(2, "small"))
        Self.assertEqual(LogRotation.RotateLog(Self.Log, 1_000, 3), "kept")
        Self.assertEqual(LogRotation.RotateLog(Self.Log, 1_000, 3, Always=True, When=When), "rotated")
        Self.assertEqual((Scratch / "api-output.20261117-101500.log").read_bytes(), Lines(2, "small"))

    def TestTheSdkLogKeepsItsOwnNamingAndOldNumberedLogsStay(Self):
        Sdk = Scratch / "OrbbecSDK.log.txt"
        Sdk.write_bytes(Lines(500, "sdk"))
        (Scratch / "OrbbecSDK.log.3.txt").write_bytes(b"from before 2026-11-17")
        Self.assertEqual(LogRotation.RotateLog(Sdk, 1_000, 3, When=When), "rotated")
        Self.assertEqual((Scratch / "OrbbecSDK.log.20261117-101500.txt").read_bytes(), Lines(500, "sdk"))
        Self.assertEqual((Scratch / "OrbbecSDK.log.3.txt").read_bytes(), b"from before 2026-11-17", "never touched")
        Self.assertEqual(LogRotation.RotatedName(Scratch / "api-error.log", 2).name, "api-error.2.log")

    def TestALogHeldOpenElsewhereIsLeftExactlyAsItWas(Self):
        Self.Log.write_bytes(Lines(500, "live"))
        (Scratch / "api-output.1.log").write_bytes(b"one")
        with open(Self.Log, "ab"):  # Windows: an open file cannot be renamed
            Result = LogRotation.RotateLog(Self.Log, 1_000, 3)
        Self.assertTrue(Result.startswith("busy"), Result)
        Self.assertEqual(Self.Log.read_bytes(), Lines(500, "live"))
        Self.assertEqual(sorted(Path_.name for Path_ in Scratch.iterdir()), ["api-output.1.log", "api-output.log"])

    def TestTheCommandLine(Self):
        Self.Log.write_bytes(Lines(3000, "cli"))
        Error = Scratch / "api-error.log"
        Error.write_bytes(b"a short error log\n")
        Self.assertEqual(LogRotation.Main([str(Self.Log), str(Error), "--cap-mb", "0.01", "--keep", "2"]), 0)
        Archived = [Path_ for Path_ in Scratch.iterdir() if Path_.name.startswith("api-output.") and Path_ != Self.Log]
        Self.assertEqual(len(Archived), 1)
        Self.assertEqual(Archived[0].read_bytes(), Lines(3000, "cli"), "over the cap: rotated whole")
        Self.assertTrue(Error.is_file(), "under the cap: kept as it is")
        Self.assertEqual(LogRotation.Main([str(Error), "--always"]), 0)
        Self.assertFalse(Error.exists())
        Self.assertEqual([Path_.read_bytes() for Path_ in Scratch.glob("api-error.*.log")], [b"a short error log\n"])


def load_tests(Loader, Tests, Pattern):
    """`python -m unittest TestLogRotation` runs the Test* methods too (unittest names this hook)."""
    Prefixed = unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return Prefixed.loadTestsFromTestCase(RotationTests)


if __name__ == "__main__":
    Loader = unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    Result = unittest.TextTestRunner(verbosity=2).run(Loader.loadTestsFromTestCase(RotationTests))
    raise SystemExit(not Result.wasSuccessful())
