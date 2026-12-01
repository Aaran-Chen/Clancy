"""training/ClancyToLeRobot.py's first stage on made-up routes: a route's frame times (its row is written when it ends),
the 30 fps grid, action = next state, the nearest depth-camera frame within 0.1 s, the trim to the stretch with video,
the task's words, and the policy units of Clancy's Home (shoulder_lift about -97, elbow_flex about +99). No video, no
lerobot, no hardware: the bridge only does unit math (SO101_DEPTH_CAMERA=0, SO101_RECORDER=0, no port).

Run:  python TestClancyToLeRobot.py      (the system Python)
"""
import json
import os
import sys
import tempfile
import unittest
from pathlib import Path

os.environ.setdefault("SO101_DEPTH_CAMERA", "0")
os.environ.setdefault("SO101_RECORDER", "0")
Here = Path(__file__).resolve().parent
sys.path.insert(0, str(Here / "training"))

import ClancyToLeRobot as Convert  # noqa: E402

Home = {"shoulder_pan": 3476, "shoulder_lift": 3192, "elbow_flex": 2687, "wrist_flex": 855, "wrist_roll": 1529, "gripper": 701}


def MadeUpRoute(End=1000.0, Run=1.0, Rate=32.0, Joints=None, Raw=None):
    """A route_timing row as the bridge writes it: t at the end, frames in seconds from the start."""
    Joints = Joints or list(Convert.Joints)
    Count = int(Run * Rate) + 1
    Frames = []
    for Index in range(Count):
        Seconds = round(Index / Rate, 3)
        Positions = [(Raw or {}).get(Joint, 2000 + 10 * Index + Number) for Number, Joint in enumerate(Joints)]
        Frames.append([Seconds, 0, Positions, [0] * 6])
    return {"kind": "route_timing", "t": End, "run_s": Run, "joints": Joints, "frames": Frames}


def Segment(Start, End, Rate=15.0, File="a.mp4"):
    Count = int((End - Start) * Rate) + 1
    Times = [Start + Index / Rate for Index in range(Count)]
    return {"file": File, "t": Times, "i": list(range(Count)), "pts_ms": [round((T - Start) * 1000) for T in Times]}


class ClancyToLeRobotTests(unittest.TestCase):
    def TestFrameWallTimeIsRouteEndMinusRunPlusSeconds(Self):
        Route = MadeUpRoute(End=1000.0, Run=1.0)
        Times, Raws = Convert.RouteFrames(Route)
        Self.assertAlmostEqual(Times[0], 999.0)
        Self.assertAlmostEqual(Times[-1], 1000.0)
        Self.assertEqual(Raws[0]["shoulder_pan"], 2000)

    def TestJointOrderComesFromTheRow(Self):
        Order = list(reversed(Convert.Joints))
        Route = MadeUpRoute(Joints=Order)
        _, Raws = Convert.RouteFrames(Route)
        Self.assertEqual(Raws[0]["gripper"], 2000)
        Self.assertEqual(Raws[0]["shoulder_pan"], 2005)

    def TestRepeatedFrameTimeIsDropped(Self):
        Route = MadeUpRoute()
        Route["frames"].insert(1, list(Route["frames"][0]))
        Times, _ = Convert.RouteFrames(Route)
        Self.assertEqual(len(Times), len(set(Times)))

    def TestResampleOnAnExactThirtyHertzGrid(Self):
        Grid, Values = Convert.Resample([10.0, 10.5, 11.0], [[0.0], [5.0], [30.0]], 30)
        Self.assertEqual(len(Grid), 31)
        for Index, When in enumerate(Grid):
            Self.assertAlmostEqual(When, 10.0 + Index / 30)
        Self.assertAlmostEqual(Values[0][0], 0.0)
        Self.assertAlmostEqual(Values[15][0], 5.0)       # 10.5 s
        Self.assertAlmostEqual(Values[3][0], 1.0)        # 10.1 s: a fifth of the way to 5
        Self.assertAlmostEqual(Values[-1][0], 30.0)

    def TestActionIsTheNextStateAndTheLastRepeats(Self):
        Self.assertEqual(Convert.Actions([[1.0], [2.0], [3.0]]), [[2.0], [3.0], [3.0]])
        Self.assertEqual(Convert.Actions([]), [])

    def TestNearestVideoFrameWithinATenthOfASecond(Self):
        Segments = [Segment(100.0, 101.0, File="a.mp4"), Segment(101.5, 102.0, File="b.mp4")]
        Match = Convert.NearestFrame(Segments, 100.07)
        Self.assertEqual((Match["segment"], Match["i"]), (0, 1))   # 100.0667 is nearer than 100.1333
        Self.assertLess(Match["gap"], 0.01)
        Self.assertIsNone(Convert.NearestFrame(Segments, 101.25))   # 0.25 s from either segment
        Self.assertEqual(Convert.NearestFrame(Segments, 101.45)["segment"], 1)
        Self.assertEqual(Convert.NearestFrame(Segments, 101.45)["i"], 0)
        Self.assertIsNone(Convert.NearestFrame(Segments, 99.85))

    def TestLongestRunOfMatches(Self):
        Self.assertEqual(Convert.LongestRun([None, 1, 1, None, 1, 1, 1, None]), (4, 7))
        Self.assertEqual(Convert.LongestRun([1, 1]), (0, 2))
        Self.assertEqual(Convert.LongestRun([None]), (0, 0))

    def TestEpisodeIsTrimmedToTheStretchWithVideo(Self):
        Route = MadeUpRoute(End=1002.0, Run=2.0)          # 1000.0 .. 1002.0
        Segments = [Segment(1000.5, 1003.0)]
        Episode = Convert.BuildEpisode(Route, Segments, lambda Raw: [Raw[Joint] / 10 for Joint in Convert.Joints])
        Self.assertIsNotNone(Episode)
        Self.assertEqual(Episode["grid_frames"], 61)
        First = Episode["times"][0]
        Self.assertGreaterEqual(First, 1000.4 - 1e-6)     # nothing more than 0.1 s before the video starts
        Self.assertEqual(len(Episode["times"]), len(Episode["state"]))
        Self.assertEqual(len(Episode["state"]), len(Episode["action"]))
        Self.assertEqual(Episode["action"][0], Episode["state"][1])
        Self.assertEqual(Episode["action"][-1], Episode["state"][-1])
        for When, Video in zip(Episode["times"], Episode["video"]):
            File, Index, _, Gap = Video
            Self.assertEqual(File, "a.mp4")
            Self.assertLessEqual(Gap, Convert.MaxVideoGapS)
            Self.assertAlmostEqual(Segments[0]["t"][Index], When, delta=Convert.MaxVideoGapS)

    def TestRouteWithoutVideoIsSkipped(Self):
        Route = MadeUpRoute(End=1002.0, Run=2.0)
        Self.assertIsNone(Convert.BuildEpisode(Route, [Segment(2000.0, 2001.0)], lambda Raw: [0.0] * 6))

    def TestTaskWordsFromRecorderEvents(Self):
        with tempfile.TemporaryDirectory() as Folder:
            Day = Path(Folder) / "2026-11-14"
            (Day / "recording").mkdir(parents=True)
            Events = [{"t": 100.0, "kind": "task_start", "task_id": "a", "task": "grab the can"},
                      {"t": 150.0, "kind": "task_end", "task_id": "a", "task": "grab the can"},
                      {"t": 200.0, "kind": "task_start", "task_id": "b", "task": "grab the tube thing"}]
            (Day / "recording" / "recorder_events.jsonl").write_text("\n".join(json.dumps(E) for E in Events), encoding="utf-8")
            Windows = Convert.RecorderTasks(Day)
        Self.assertEqual(Convert.TaskFor(120.0, Windows), "grab the can")
        Self.assertEqual(Convert.TaskFor(151.5, Windows), "grab the can")    # 2 s of slack
        Self.assertIsNone(Convert.TaskFor(170.0, Windows))
        Self.assertEqual(Convert.TaskFor(5000.0, Windows), "grab the tube thing")  # never ended: still running

    def TestHomeInPolicyUnits(Self):
        import bridge_server as Bridge
        import SkillPolicy
        Arm = Bridge.BridgeController()
        Table = SkillPolicy.LoadUnits()
        Route = MadeUpRoute(Raw=Home)
        Episode = Convert.BuildEpisode(Route, [Segment(998.0, 1001.0)], lambda Raw: SkillPolicy.ToPolicy(Arm, Raw, Table))
        State = Episode["state"][0]
        Self.assertAlmostEqual(State[1], -97, delta=3)     # shoulder_lift folded down
        Self.assertAlmostEqual(State[2], 99, delta=3)      # elbow_flex folded
        Self.assertTrue(0 <= State[5] <= 100)              # gripper share of its travel
        Self.assertTrue(all(-100.5 <= Value <= 100.5 for Value in State[:5]))


if __name__ == "__main__":
    Loader = unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    Result = unittest.TextTestRunner(verbosity=2).run(Loader.loadTestsFromTestCase(ClancyToLeRobotTests))
    raise SystemExit(not Result.wasSuccessful())
