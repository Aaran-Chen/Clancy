"""ReviewRecording.py outcomes: how every recorded AI task ended, by cause, across days (2026-11-18).

The audit of that day (.claude/Improvements-2026-11-18.md) counted the 139 task ends of 2026-10-03..11-17 by hand: 11
approved motions not sent, 20 camera gates, 10 bridge faults, 2 of the app's own grasps. Here the rules give each end
one cause (synthetic records in TestArtifacts), and on the real recordings (read only, RecordedCaptures: in a git
worktree, the main checkout's) they give those very counts.

Run:  python TestReviewOutcomes.py
"""
import json
import os
import shutil
import unittest
from pathlib import Path
from unittest.mock import patch

import RecordedCaptures as RC
import ReviewRecording as Review

Scratch = Path(__file__).resolve().parent / "TestArtifacts" / "ReviewOutcomes"


def End(Source, Reason, Task="grab the can", T=1794366680.0):
    return {"kind": "app", "type": "task_end", "source": Source, "reason": Reason, "task": Task, "step": 1, "t": T}


class OutcomeTests(unittest.TestCase):
    def TestEachEndGetsOneCause(Self):
        Cases = [
            (End("app_done", "the app finished the grasp: the GRASP PLAN's lift is done with the jaws holding the bag."), ("success", "the app finished the grasp (jaws holding)")),
            (End("model_done", "the AI reported the task done."), ("success", "the model said it is done")),
            (End("model_ask", "the AI asked for input.", Task="hi"), ("chat", "a greeting, no task")),
            (End("model_ask", "the AI asked for input.", Task="Yo!"), ("chat", "a greeting, no task")),
            (End("model_ask", "the AI asked for input.", Task="hi, grab the can"), ("unknown", "the model asked")),
            (End("app", "the approved motion could not be sent: the arm's torque is off, so it is coasting (press Hold to turn it on)."), ("failure", "approved motion not sent")),
            (End("app", "the approved motion could not be sent: the bridge or arm is not ready."), ("failure", "approved motion not sent")),
            (End("app", "the pill bottle measured at X 10.1, Y 32.7 is not graspable by this gripper: ... the lower arm link could contact the basket."), ("failure", "not graspable: basket in the way")),
            (End("app", "the cloth measured at X 0.2, Y 34.2 is not graspable by this gripper: it measured 8.4 x 4.7 cm"), ("failure", "not graspable: the jaws do not hold it")),
            (End("app", "the white pill bottle measured at X 10.3, Y 38.4 is out of the right arm's reach (45.1 cm from its shoulder)."), ("failure", "out of the arm's reach")),
            (End("app", "the AI proposed X 1.9, Y 28.9, Z 11.5, wrist -21.3 again, the same target as its previous motion."), ("failure", "the same target proposed twice")),
            (End("app", "the pill bottle is in view but the camera could not measure it (no level surface)"), ("failure", "in view but not measured")),
            (End("camera_gate", "Camera moved 3.5 deg / 5.6 cm since calibration"), ("failure", "camera gate")),
            (End("motion_fault", "the bridge reported a motion fault: shoulder_pan left the checked basket route."), ("failure", "bridge motion fault")),
            (End("timeout", "the model (qwen3.8:27b) did not answer within 120 s."), ("failure", "timed out")),
            (End("stop_task", "Stop task was pressed."), ("interrupted", "interrupted (Stop, Manual, new task, reset, disconnect, configuration)")),
            (End("app", "something new the app says"), ("failure", "other app stop")),
            (End("brand_new_source", "?"), ("other", "source brand_new_source")),
            (End(None, None, None), ("other", "source none")),
        ]
        for Record, Expected in Cases:
            with Self.subTest(source=Record["source"], reason=str(Record["reason"])[:40], task=Record["task"]):
                Self.assertEqual(Review.OutcomeOf(Record["source"], Record["reason"], Record["task"]), Expected)

    def TestTheReportReadsEveryDayInTheSpan(Self):
        shutil.rmtree(Scratch, ignore_errors=True)
        Days = {"2026-11-01": [End("app_done", "done"), End("app", "the approved motion could not be sent: x."), End("stop_task", "Stop")],
                "2026-11-02": [End("model_done", "done"), End("model_ask", "asked", Task="hi")],
                "2026-11-03": [End("camera_gate", "moved")]}
        for Day, Records in Days.items():
            Folder = Scratch / Day / "recording"
            Folder.mkdir(parents=True)
            Lines = [json.dumps(Record) for Record in Records] + ['{"type": "task_end", "cut short']  # a crash's last line
            (Folder / "ai.jsonl").write_text("\n".join(Lines) + "\n", encoding="utf-8")
        (Scratch / "not-a-day").mkdir()
        with patch.dict(os.environ, {"SO101_CAPTURES_ROOT": str(Scratch)}):
            Ends = Review.TaskEnds()
            Self.assertEqual([End_["date"] for End_ in Ends], ["2026-11-01"] * 3 + ["2026-11-02"] * 2 + ["2026-11-03"])
            Self.assertEqual(len(Review.TaskEnds("2026-11-02", "2026-11-02")), 2)
            Report = Review.OutcomeReport(Ends)
        Self.assertIn("6 task ends, 2026-11-01 to 2026-11-03", Report)
        Self.assertIn("finished (success or failure): 4; success 2 (50%), of them the app's own grasp (strong) 1", Report)
        Self.assertIn("chat 1", Report)
        Self.assertEqual(Review.OutcomeReport([]), "No AI task ended in that span.")

    def TestTheRecordedTasksGiveTheAuditsCounts(Self):
        """2026-10-03..11-17 (read only): 139 ends; 11 approved motions not sent, 20 camera gates, 10 bridge faults, 2 of
        the app's own grasps, 9 the model's word, 4 greetings."""
        Root = RC.Root()
        RC.Need(Root / "2026-10-03" / "recording" / "ai.jsonl", Root / "2026-11-14" / "recording" / "ai.jsonl",
                What="the AI task records of 2026-10-03..11-17")
        with patch.dict(os.environ, {"SO101_CAPTURES_ROOT": str(Root)}):
            Ends = Review.TaskEnds("2026-10-03", "2026-11-17")
        Causes = {}
        for Each in Ends:
            Causes[Each["cause"]] = Causes.get(Each["cause"], 0) + 1
        Self.assertEqual(len(Ends), 139)
        Self.assertEqual((Causes["approved motion not sent"], Causes["camera gate"], Causes["bridge motion fault"],
                          Causes["the app finished the grasp (jaws holding)"], Causes["the model said it is done"],
                          Causes["a greeting, no task"]), (11, 20, 10, 2, 9, 4))
        Self.assertNotIn("other", {Each["kind"] for Each in Ends}, "every recorded source has a rule")


def load_tests(Loader, Tests, Pattern):
    """`python -m unittest TestReviewOutcomes` runs the Test* methods too (unittest names this hook)."""
    Prefixed = unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return Prefixed.loadTestsFromTestCase(OutcomeTests)


if __name__ == "__main__":
    Loader = unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    Result = unittest.TextTestRunner(verbosity=2).run(Loader.loadTestsFromTestCase(OutcomeTests))
    raise SystemExit(not Result.wasSuccessful())
