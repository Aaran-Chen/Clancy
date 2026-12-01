"""The Qwen + Spatial pointing stage, the bridge's half (SpatialGrounding.py), and the skill interface (SkillPolicy.py):
the strict reply, the lift to 3D with the capture's own depth (mirrored or not), the AI frame only with this camera's
calibration, every failure an answer and none a crash, the session record, the route, and that the route never
touches a servo, the measured scene or the locator. A fake camera and a fake model; no Ollama, no hardware.

Run:  python TestSpatialGrounding.py
"""
import base64
import json
import os
import shutil
import unittest
import urllib.error
from pathlib import Path

Scratch = Path(__file__).resolve().parent / "TestArtifacts" / "SpatialGrounding"
os.environ["SO101_CAPTURES_ROOT"] = str(Scratch / "captures")

import cv2  # noqa: E402
import numpy as np  # noqa: E402

import SkillPolicy  # noqa: E402
import SpatialGrounding  # noqa: E402

Width, Height = 1280, 720
Intrinsics = {"fx": 900.0, "fy": 900.0, "cx": 640.0, "cy": 360.0, "width": Width, "height": Height}
Model = {"type": "pinhole_depth_v1", "image_size": [Width, Height], "rvec": [0.0, 0.0, 0.0], "tvec": [0.0, 0.0, 0.0]}
# The desk 80 cm away, a block 60 cm away over native pixels x 600-700, y 300-400.
Depth = np.full((Height, Width), 800, dtype=np.uint16)
Depth[300:400, 600:700] = 600
Image = "data:image/jpeg;base64," + base64.b64encode(cv2.imencode(".jpg", np.zeros((Height, Width, 3), np.uint8))[1].tobytes()).decode()


class Camera:
    def __init__(Self, Pin=True):
        Self.Pin = Pin

    def Depth(Self, Seq=None):
        return {"seq": Seq, "time": 0.0, "depth_mm": Depth, "frames": 1} if Self.Pin else None

    def Intrinsics(Self):
        return dict(Intrinsics)


def Reply(Target=(507, 486, 0.9), Grasp=(507, 470, 0.8)):
    def Point(Value):
        return None if Value is None else {"point": [Value[0], Value[1]], "confidence": Value[2]}
    return json.dumps({"target": Point(Target), "grasp": Point(Grasp)})


class Calls:
    def __init__(Self, Content):
        Self.Content, Self.Seen = Content, []

    def __call__(Self, ModelName, Prompt, Picture):
        Self.Seen.append((ModelName, Prompt, Picture))
        if isinstance(Self.Content, Exception):
            raise Self.Content
        return Self.Content, {"eval_count": 30}


def Ask(Chat, **Payload):
    Body = {"image": Image, "depth_seq": 41, "mirrored": False, "phrase": "the green block", "label": "green block", **Payload}
    return SpatialGrounding.Point(Body, Camera(), lambda: Model, Chat=Chat)


class ReplyTests(unittest.TestCase):
    def TestTheStrictShape(Self):
        Parsed = SpatialGrounding.ParseReply(Reply())
        Self.assertEqual(Parsed["target"], {"grid": [507.0, 486.0], "confidence": 0.9})
        Self.assertEqual(Parsed["grasp"], {"grid": [507.0, 470.0], "confidence": 0.8})
        # Fences or a word around it are tolerated, as the locator's replies are; the shape is not.
        Self.assertEqual(SpatialGrounding.ParseReply("```json\n" + Reply() + "\n```")["target"]["grid"], [507.0, 486.0])
        Self.assertEqual(SpatialGrounding.ParseReply(Reply(Target=None, Grasp=None)), {"target": None, "grasp": None})
        Self.assertIsNone(SpatialGrounding.ParseReply(Reply(Target=None))["grasp"], "a grasp spot without a target means nothing")
        for Bad in ("I think it is at the left", '{"grasp": null}', Reply(Target=(1200, 10, 0.9)), Reply(Target=(10, 10, 1.5)),
                    Reply(Target=(10, 10, True)), '{"target": {"point": ["5", 6], "confidence": 0.5}}', '{"target": [500, 500]}',
                    '{"target": {"point": [500], "confidence": 0.5}}'):
            with Self.assertRaises(SpatialGrounding.ReplyError, msg=Bad):
                SpatialGrounding.ParseReply(Bad)

    def TestThePromptAsksForStrictJsonOnTheLocatorsGrid(Self):
        Prompt = SpatialGrounding.Prompt("the green block")
        Self.assertIn("The user asked for: the green block.", Prompt)
        Self.assertIn("0-1000 grid", Prompt)
        Self.assertIn('{"target": null, "grasp": null}', Prompt)


class PointTests(unittest.TestCase):
    def setUp(Self):
        shutil.rmtree(Scratch, ignore_errors=True)

    def tearDown(Self):
        shutil.rmtree(Scratch, ignore_errors=True)

    def TestThePointIsLiftedWithTheCapturesDepth(Self):
        Chat = Calls(Reply())
        Result = Ask(Chat)
        Self.assertTrue(Result["ok"], Result)
        Self.assertEqual((Result["found"], Result["seq"], Result["model"]), (True, 41, SpatialGrounding.DefaultModel))
        Target = Result["target"]
        Self.assertEqual(Target["pixel"], [649.0, 349.9])
        Self.assertAlmostEqual(Target["depth_cm"], 60.0, places=1)
        # The identity pose: the AI frame is the camera frame here.
        Self.assertAlmostEqual(Target["display_cm"]["z"], 60.0, places=1)
        Self.assertAlmostEqual(Target["display_cm"]["x"], (648.5 - 640) / 900 * 60, places=1)
        Self.assertIsNone(Target["lift_error"])
        Self.assertAlmostEqual(Result["grasp"]["depth_cm"], 60.0, places=1)
        # One model call, with the image and the task's words.
        [(ModelName, Prompt, Picture)] = Chat.Seen
        Self.assertEqual((ModelName, Picture), (SpatialGrounding.DefaultModel, Image))
        Self.assertIn("the green block", Prompt)
        Self.assertEqual(Ask(Calls(Reply()), model="clancy-pointer:7b")["model"], "clancy-pointer:7b")

    def TestAMirroredCaptureLiftsWhereTheMirroredPixelIs(Self):
        # Capture x 630 of a mirrored view is native 649.5: on the block. Unmirrored, x 630 is still on it, x 400 is the desk.
        Grid = 630 / Width * 1000
        Self.assertAlmostEqual(Ask(Calls(Reply(Target=(Grid, 486, 0.9))), mirrored=True)["target"]["depth_cm"], 60.0, places=1)
        Mirrored = Ask(Calls(Reply(Target=(1000 - 400 / Width * 1000, 486, 0.9))), mirrored=True)["target"]
        Plain = Ask(Calls(Reply(Target=(1000 - 400 / Width * 1000, 486, 0.9))), mirrored=False)["target"]
        Self.assertAlmostEqual(Mirrored["depth_cm"], 80.0, places=1, msg="mirrored: native x 400, the desk")
        Self.assertAlmostEqual(Plain["depth_cm"], 80.0, places=1, msg="not mirrored: native x 880, the desk")
        Self.assertAlmostEqual(Mirrored["display_cm"]["x"], -Plain["display_cm"]["x"], delta=0.2)  # about cx 640, pixel centres at n + 0.5

    def TestNoPositionInTheAiFrameWithoutThisCamerasCalibration(Self):
        for Saved in (None, {**Model, "type": "pinhole_selfcal_v1"}, {**Model, "image_size": [640, 480]}):
            Result = SpatialGrounding.Point({"image": Image, "depth_seq": 3, "phrase": "block"}, Camera(), lambda: Saved, Chat=Calls(Reply()), Log=False)
            Self.assertTrue(Result["ok"])
            Self.assertIsNone(Result["target"]["display_cm"])
            Self.assertIn("not this depth camera's", Result["target"]["lift_error"])
            Self.assertAlmostEqual(Result["target"]["depth_cm"], 60.0, places=1)

    def TestEveryFailureIsAnAnswer(Self):
        Chat = Calls(Reply())
        Self.assertEqual(SpatialGrounding.Point({"image": Image, "depth_seq": 3, "phrase": "block"}, Camera(Pin=False), lambda: Model, Chat=Chat)["error_code"], "no_depth")
        Self.assertEqual(Chat.Seen, [], "no depth: no model call")
        for Bad in ({"image": "nope"}, {"depth_seq": True}, {"depth_seq": 0}, {"phrase": "x" * 81}, {"phrase": " "},
                    {"model": "two words"}, {"label": 7}):
            Self.assertEqual(Ask(Calls(Reply()), **Bad)["error_code"], "bad_request", Bad)
        Self.assertEqual(SpatialGrounding.Point([], Camera(), lambda: Model)["error_code"], "bad_request")
        Self.assertEqual(Ask(Calls(urllib.error.URLError("refused")))["error_code"], "model_failed")
        Self.assertEqual(Ask(Calls(TimeoutError("timed out")))["error_code"], "model_failed")
        Self.assertEqual(Ask(Calls("It is the green thing on the left."))["error_code"], "unreadable_reply")
        Off = Ask(Calls(Reply(Target=(999.9, 999.9, 0.9))))
        Self.assertTrue(Off["ok"])
        Self.assertTrue(Off["target"]["depth_cm"] is not None or Off["target"]["lift_error"])
        Missing = Ask(Calls(Reply(Target=None, Grasp=None)))
        Self.assertEqual((Missing["ok"], Missing["found"], Missing["target"], Missing["grasp"]), (True, False, None, None))

    def TestEveryCallIsInTheSessionRecord(Self):
        Ask(Calls(Reply()))
        Ask(Calls("no json"))
        [Day] = (Scratch / "captures").iterdir()
        Records = [json.loads(Line) for Line in (Day / "recording" / "spatial.jsonl").read_text(encoding="utf-8").splitlines()]
        Self.assertEqual([Record["kind"] for Record in Records], ["spatial_point", "spatial_point"])
        First = Records[0]
        Self.assertEqual(First["reply"], Reply())
        Self.assertEqual(First["task_object"], {"phrase": "the green block", "label": "green block"})
        Self.assertTrue((Day / "recording" / First["image"]["image_file"]).is_file(), "the image is kept beside it")
        Self.assertTrue((Day / "recording" / First["depth_file"]).is_file(), "the depth it lifted with too")
        Self.assertEqual(First["result"]["target"]["pixel"], [649.0, 349.9])
        Self.assertEqual(Records[1]["result"]["error_code"], "unreadable_reply")


class BridgeTests(unittest.TestCase):
    def TestTheRoutesAndWhatTheyNeverTouch(Self):
        from fastapi import FastAPI
        from fastapi.testclient import TestClient
        App = FastAPI()
        SpatialGrounding.Install(App, Camera(), lambda: Model)
        Client = TestClient(App)
        Self.assertEqual(Client.post("/spatial/point", json={"image": "x"}).json()["error_code"], "bad_request")
        Skills = Client.get("/spatial/skills").json()
        Names = [Skill["name"] for Skill in Skills["skills"]]
        Self.assertEqual(Names, ["pick", "place", "push", "open_gripper", "close_gripper", "hand_over", "unscrew_cap"])
        Self.assertFalse(Skills["skills"][Names.index("unscrew_cap")]["ready"])
        Self.assertFalse(Skills["skills"][Names.index("hand_over")]["ready"])
        Source = (Path(__file__).resolve().parent / "SpatialGrounding.py").read_text(encoding="utf-8")
        for Word in ("controller", "SceneSafety", "locate_objects", "send_", "torque", "Goal"):
            Self.assertNotIn(Word, Source.split('"""', 2)[2], f"SpatialGrounding.py must not reach {Word}")
        Bridge = (Path(__file__).resolve().parent / "bridge_server.py").read_text(encoding="utf-8")
        Self.assertEqual(Bridge.count("SpatialGrounding"), 3, "one import, one Install and its comment")
        Self.assertIn("SpatialGrounding.Install(app, depth_camera, calibration.camera_model)", Bridge)


class SkillTests(unittest.TestCase):
    Limits = {"right": {Joint: (1000, 3000) for Joint in SkillPolicy.Joints}}
    Present = {"right": {Joint: 2000 for Joint in SkillPolicy.Joints}}

    def TestNoSkillIsBuiltAndNoneProposes(Self):
        Skill = SkillPolicy.Skills["unscrew_cap"]
        Ready, Why = Skill.Ready()
        Self.assertFalse(Ready)
        Self.assertIn("SmolVLA", Skill.Model)
        Self.assertIn("lerobot", Why)
        with Self.assertRaises(RuntimeError):
            Skill.Propose(SkillPolicy.Observation(np.zeros((2, 2, 3), np.uint8), None, Self.Present, "unscrew the cap", 0.0))

    def TestTheProposalGate(Self):
        Check = lambda Goals, **Options: SkillPolicy.CheckProposal(
            SkillPolicy.SkillProposal("unscrew_cap", Options.pop("Arm", "right"), Goals, **Options), Self.Limits, Self.Present)
        Self.assertEqual(Check([{"wrist_roll": 2040}, {"wrist_roll": 2080}]), [])
        Self.assertEqual(Check([{"wrist_roll": 2040}], Arm="left"), ['unknown arm "left"'])
        Self.assertEqual(Check([]), ["no goals"])
        Self.assertIn("outside 1000..3000", Check([{"gripper": 3100}])[0])
        Self.assertIn("jumps 200 steps", Check([{"wrist_roll": 2200}])[0])
        Self.assertIn("jumps", Check([{"wrist_roll": 2050}, {"wrist_roll": 2150}])[0], "each step from the one before")
        Self.assertIn("unknown joints", Check([{"elbow": 2000}])[0])
        Self.assertIn("goals in one chunk", Check([{"wrist_roll": 2000}] * 51)[0])
        Self.assertIn("Hz", Check([{"wrist_roll": 2000}], Hz=100.0)[0])
        Self.assertIn("outside", Check([{"gripper": 2000.5}])[0], "whole steps only")


Cases = [ReplyTests, PointTests, BridgeTests, SkillTests]


def load_tests(Loader, Tests, Pattern):
    """`python -m unittest TestSpatialGrounding` runs the Test* methods too (unittest names this hook)."""
    Prefixed = unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return unittest.TestSuite(Prefixed.loadTestsFromTestCase(Case) for Case in Cases)


if __name__ == "__main__":
    Loader = unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    Result = unittest.TextTestRunner(verbosity=2).run(unittest.TestSuite(Loader.loadTestsFromTestCase(Case) for Case in Cases))
    raise SystemExit(not Result.wasSuccessful())
