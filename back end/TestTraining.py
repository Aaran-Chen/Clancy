"""The training and evaluation scripts (back end/training): pointing examples from a made-up session record with no
person labelling anything, the SFT export in the stage's own words, the reward from depth, the evaluation of Base
against Qwen + Spatial, and the open-dataset converters on tiny local stand-ins. Nothing is downloaded or trained,
and no model is called (the replay gets a fake one).

Run:  python TestTraining.py
"""
import base64
import json
import os
import shutil
import sys
import unittest
from pathlib import Path

Here = Path(__file__).resolve().parent
Scratch = Here / "TestArtifacts" / "Training"
os.environ["SO101_CAPTURES_ROOT"] = str(Scratch / "captures")
os.environ["SO101_DATASETS_ROOT"] = str(Scratch / "datasets")
sys.path.insert(0, str(Here / "training"))

import cv2  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

import ClancyData  # noqa: E402
import EvalPointing  # noqa: E402
import ExportPointingSft  # noqa: E402
import FetchOpenData  # noqa: E402
import OpenDatasets  # noqa: E402
import PointingReward  # noqa: E402
import SpatialGrounding  # noqa: E402
import SpatialQa  # noqa: E402

Width, Height = 1280, 720
Intrinsics = {"fx": 609.7, "fy": 609.7, "cx": 640.0, "cy": 360.0, "dist": None, "width": Width, "height": Height}
# The block's box (capture 0..1): x 0.45-0.55, y 0.40-0.55; it stands 15 cm above an 80 cm desk.
Box = [0.45, 0.40, 0.55, 0.55]
TrainDay, TestDay = "2026-10-03", "2026-10-25"   # ClancyData.Split: 10-25 is a test day


def Picture():
    Image = np.full((Height, Width, 3), 120, np.uint8)
    cv2.rectangle(Image, (int(Box[0] * Width), int(Box[1] * Height)), (int(Box[2] * Width), int(Box[3] * Height)), (30, 160, 30), -1)
    return cv2.imencode(".jpg", Image)[1].tobytes()


def Depth():
    Depth_ = np.full((Height, Width), 800, np.uint16)
    Depth_[int(Box[1] * Height):int(Box[3] * Height), int(Box[0] * Width):int(Box[2] * Width)] = 650
    return Depth_


def Day(Name, Outcome="app_done", Failure=None, Spatial=None):
    """One recorded day: a task "grab the green block", its /locate (the block is the task match, a mug and the
    robot arm beside it), the image and depth, and how the task ended."""
    Recording = Scratch / "captures" / Name / "recording"
    (Recording / "images").mkdir(parents=True)
    (Recording / "depth").mkdir()
    (Recording / "images" / "a1.jpg").write_bytes(Picture())
    cv2.imwrite(str(Recording / "depth" / "d1.png"), Depth())
    T = 1_800_000_000.0
    Object = lambda Label, Box_, Match: {"label": Label, "x": 1.0, "y": 30.0, "z": -2.0, "top_z": 13.0, "size_cm": [4, 4], "method": "depth",
                                          "box": Box_, "task_match": Match}
    Grounding = [
        {"kind": "single_call", "t": T + 1, "image": {"image_file": "images/a1.jpg"}, "image_size": [Width, Height],
         "task_object": {"phrase": "green block", "label": "green block"}},
        {"kind": "locate", "t": T + 2, "ok": True, "depth": True, "image_size": [Width, Height], "depth_seq": 41, "depth_file": "depth/d1.png",
         "task_object": {"phrase": "green block", "label": "green block"},
         "objects": [Object("green block", Box, True), Object("mug", [0.7, 0.4, 0.8, 0.6], False),
                     Object("white robotic arm", [0.1, 0.1, 0.3, 0.3], False)]},
    ]
    Events = [{"kind": "app", "type": "prompt", "t": T, "task": "grab the green block", "task_step": 1, "prompt": "grab the green block"},
              {"kind": "app", "type": "ai_framework", "t": T + 0.1, "framework": "spatial" if Spatial else "base"},
              {"kind": "app", "type": "vision", "t": T + 2.1, "depth_seq": 41, "mirrored": False},
              {"kind": "app", "type": "reply", "t": T + 5}]
    if Failure:  # as the session record keeps it: the app's "kind" renamed event_kind
        Events.append({"kind": "app", "type": "grasp_retry", "t": T + 30, "phase": "failed", "event_kind": Failure})
    Events.append({"kind": "app", "type": "task_end", "t": T + 60, "source": Outcome, "task": "grab the green block"})
    (Recording / "grounding.jsonl").write_text("".join(json.dumps(Record) + "\n" for Record in Grounding), encoding="utf-8")
    (Recording / "ai.jsonl").write_text("".join(json.dumps(Record) + "\n" for Record in Events), encoding="utf-8")
    if Spatial:
        (Recording / "spatial.jsonl").write_text(json.dumps({"kind": "spatial_point", "depth_seq": 41, "result": Spatial}) + "\n", encoding="utf-8")
    return Recording


class TrainingTests(unittest.TestCase):
    def setUp(Self):
        shutil.rmtree(Scratch, ignore_errors=True)
        Day(TrainDay)
        Day(TestDay, Spatial={"ok": True, "target": {"grid": [500, 470], "confidence": 0.9}, "duration_ms": 2000})
        (Scratch / "camera_calibration.json").write_text(json.dumps({"camera_model": {"type": "pinhole_depth_v1", "fx": 609.7, "fy": 609.7,
                                                                                       "cx": 640.0, "cy": 360.0, "image_size": [Width, Height]}}), encoding="utf-8")

    def tearDown(Self):
        shutil.rmtree(Scratch, ignore_errors=True)

    def TestExamplesAreLabelledByTheRecordAlone(Self):
        Self.assertEqual(ClancyData.Split(TestDay), "test")
        Self.assertEqual(ClancyData.Split(TrainDay), "train")
        Examples = ClancyData.Collect(Scratch / "captures", ClancyData.Tiers)
        Task = [Example for Example in Examples if Example.Tier == "verified_success"]
        Self.assertEqual(len(Task), 2, "the app finished the grasp on both days: a strong automatic success")
        Self.assertEqual((Task[0].Phrase, Task[0].Label, Task[0].Point, Task[0].DepthSeq), ("green block", "green block", [500, 475], 41))
        Self.assertTrue(Path(Task[0].Image).is_file())
        Self.assertEqual({Example.Phrase for Example in Examples if Example.Tier == "self_label"}, {"mug"}, "never the robot's own parts")
        # A task that closed on nothing doubts its object: no task example; its other objects stay self labels.
        shutil.rmtree(Scratch / "captures" / TrainDay)
        Day(TrainDay, Outcome="stop_task", Failure="closed_on_nothing")
        Again = ClancyData.Collect(Scratch / "captures", ClancyData.Tiers)
        Self.assertEqual([Example.Day for Example in Again if Example.Tier in ("verified_success", "task_match_depth")], [TestDay])
        # The recorded depth lifts the point: the block's top 65 cm away.
        Intrinsics_ = ClancyData.Intrinsics(Scratch / "captures")
        Self.assertEqual(Intrinsics_["fx"], 609.7)
        Lifted = ClancyData.Lift(Task[0].DepthFile, Task[0].Point, False, Intrinsics_)
        Self.assertAlmostEqual(Lifted[2], 65.0, places=1)

    def TestTheSftExportAsksWhatTheStageAsks(Self):
        Out = Scratch / "datasets" / "sft" / "one"
        Summary = ExportPointingSft.Export(Out, Scratch / "captures", SelfShare=1.0)
        Self.assertEqual((Summary["train"], Summary["test"], Summary["test_days"]), (2, 2, [TestDay]))
        Rows = [json.loads(Line) for Line in (Out / "train.jsonl").read_text(encoding="utf-8").splitlines()]
        Task = next(Row for Row in Rows if Row["tier"] == "verified_success")
        Self.assertEqual(Task["prompt"], SpatialGrounding.Prompt("green block"))
        Self.assertEqual(SpatialGrounding.ParseReply(Task["answer"])["target"], {"grid": [500.0, 475.0], "confidence": 1.0})
        Share = json.loads((Out / "llamafactory" / "clancy_pointing_train.json").read_text(encoding="utf-8"))
        Self.assertTrue(all(Item["messages"][0]["content"].startswith("<image>") and len(Item["images"]) == 1 for Item in Share))
        Info = json.loads((Out / "llamafactory" / "dataset_info.json").read_text(encoding="utf-8"))
        Self.assertEqual(Info["clancy_pointing_train"]["formatting"], "sharegpt")
        with Self.assertRaises(FileExistsError):
            ExportPointingSft.Export(Out, Scratch / "captures")
        # Self labels are capped against the task rows; open-dataset rows mix in.
        Mixed = Scratch / "rows.jsonl"
        Mixed.write_text(json.dumps(OpenDatasets.PointRow("x.jpg", "cup", (0.5, 0.5), "robopoint")) + "\n", encoding="utf-8")
        Two = ExportPointingSft.Export(Scratch / "datasets" / "sft" / "two", Scratch / "captures", SelfShare=0.0, Mix=[Mixed])
        Self.assertEqual((Two["train"], Two["mixed_rows"]), (2, 1), "one task row, no self label, one mixed row")

    def TestTheRewardComesFromDepthAndTheLabel(Self):
        Row = {"point": [500, 475], "box": Box, "mirrored": False, "tier": "verified_success"}
        Reply = lambda X, Y, Grasp=None: json.dumps({"target": {"point": [X, Y], "confidence": 0.9},
                                                     "grasp": None if Grasp is None else {"point": Grasp, "confidence": 0.8}})
        Mask = PointingReward.ObjectMask(Depth(), Box, False)
        Self.assertTrue(Mask[int(0.47 * Height), int(0.5 * Width)])
        Self.assertFalse(Mask[int(0.2 * Height), int(0.2 * Width)])
        Self.assertTrue(PointingReward.ObjectMask(Depth()[:, ::-1].copy(), Box, True)[int(0.47 * Height), int(0.5 * Width)], "a mirrored capture")
        Best = PointingReward.Score(Reply(500, 475, [500, 470]), Row, Depth(), Intrinsics)
        Self.assertEqual(Best["parts"]["on_object"], 1.0)
        Self.assertEqual(Best["parts"]["grasp"], 0.25)
        Self.assertAlmostEqual(Best["distance_cm"], 0.0, places=1)
        Off = PointingReward.Score(Reply(200, 200), Row, Depth(), Intrinsics)
        Self.assertLess(Off["reward"], Best["reward"] - 1.5)
        Self.assertEqual(PointingReward.Score("it is there", Row)["reward"], -1.0)
        Self.assertEqual(PointingReward.Score(json.dumps({"target": None, "grasp": None}), {**Row, "point": None})["parts"]["presence"], 1.0)
        Self.assertEqual(PointingReward.Score(json.dumps({"target": None, "grasp": None}), Row)["parts"]["presence"], -1.0)
        Self.assertEqual(PointingReward.Score(Reply(500, 475), Row)["parts"]["on_object"], 1.0, "no depth: the box")
        # TRL's call: completions and the rows' columns as lists.
        Rewards = PointingReward.TrlReward(["p", "p"], [Reply(500, 475), "nonsense"], point=[[500, 475]] * 2, box=[Box] * 2,
                                           tier=["self_label"] * 2, mirrored=[False] * 2)
        Self.assertEqual(len(Rewards), 2)
        Self.assertGreater(Rewards[0], 0)
        Self.assertEqual(Rewards[1], -0.5)

    def TestTheEvaluationRunsOnTheRecord(Self):
        Report = EvalPointing.Evaluate(Scratch / "captures", Say=lambda Line: None)
        Self.assertEqual(Report["tasks"]["base"]["tasks"], 1)
        Self.assertEqual(Report["tasks"]["spatial"]["success_strong"], 1)
        Self.assertEqual(Report["test_set"]["days"], [TestDay])
        Self.assertEqual(Report["pointing"]["base"]["task_match_rate"], 1.0)
        Recorded = Report["pointing"]["spatial_recorded"]
        Self.assertEqual((Recorded["examples"], Recorded["hit_rate"]), (1, 1.0))
        Self.assertLess(Recorded["error_cm_median"], 1.0)
        # A replay with a fake model: one point off the block (on the desk, 12 cm beside it in depth).
        Fake = lambda Model, Prompt, Image: (json.dumps({"target": {"point": [800, 475], "confidence": 0.7}, "grasp": None}), {})
        Replayed = EvalPointing.Evaluate(Scratch / "captures", "fake", Chat=Fake, Say=lambda Line: None)["pointing"]["replay:fake"]
        Self.assertEqual(Replayed["hit_rate"], 0.0)
        Self.assertGreater(Replayed["error_cm_median"], 10.0)
        Self.assertIn("| spatial_recorded | 1 |", EvalPointing.Table(Report))
        Self.assertEqual(EvalPointing.Main(["--captures", str(Scratch / "captures"), "--out", str(Scratch / "eval.json")]), 0)
        Self.assertTrue((Scratch / "eval.json").is_file())

    def TestOpenDatasetConvertersReadLocalCopiesOnly(Self):
        Source = (Here / "training" / "OpenDatasets.py").read_text(encoding="utf-8")
        for Word in ("urllib", "requests", "huggingface_hub", "snapshot_download", "http.client", "socket"):
            Self.assertNotIn(Word, Source.split('"""', 2)[2], f"OpenDatasets.py must not reach the network ({Word})")
        for Entry in OpenDatasets.Catalog:
            Self.assertTrue(all(Entry.get(Key) for Key in ("name", "repo", "url", "license", "size", "for", "download")), Entry["name"])
            Self.assertTrue(Entry["url"].startswith("https://huggingface.co/"))
        # RoboPoint: LLaVA-style rows, points normalized 0-1; the point nearest the points' middle is kept.
        Robo = Scratch / "robopoint"
        (Robo / "images").mkdir(parents=True)
        (Robo / "images" / "r1.jpg").write_bytes(Picture())
        (Robo / "robopoint_1432k.json").write_text(json.dumps([
            {"id": "a", "image": "r1.jpg", "conversations": [
                {"from": "human", "value": "<image>\nLocate several points on the green block. Your answer should be formatted as a list of tuples."},
                {"from": "gpt", "value": "[(0.48, 0.45), (0.50, 0.47), (0.52, 0.49)]"}]},
            {"id": "b", "image": "missing.jpg", "conversations": [{"from": "human", "value": "x"}, {"from": "gpt", "value": "[(0.1, 0.1)]"}]}]), encoding="utf-8")
        [Row] = list(OpenDatasets.RoboPoint(Robo))
        Self.assertEqual((Row["phrase"], Row["point"]), ("Locate several points on the green block", [500, 470]))
        Self.assertEqual(Row["prompt"], SpatialGrounding.Prompt(Row["phrase"]))
        # PixMo-Points: percent points, and a count of 0 is a null target.
        Pix = Scratch / "pixmo"
        (Pix / "images").mkdir(parents=True)
        (Pix / "images" / "abc.jpg").write_bytes(Picture())
        pd.DataFrame([{"image_url": "u", "image_sha256": "abc", "points": [{"x": 50.0, "y": 47.0}], "count": 1, "label": "green block", "collection_method": "pointing"},
                      {"image_url": "u", "image_sha256": "abc", "points": [], "count": 0, "label": "zebra", "collection_method": "pointing"},
                      {"image_url": "u", "image_sha256": "gone", "points": [], "count": 0, "label": "x", "collection_method": "pointing"}]).to_parquet(Pix / "train.parquet")
        Pixmo = list(OpenDatasets.PixmoPoints(Pix))
        Self.assertEqual([(Row["phrase"], Row["point"]) for Row in Pixmo], [("green block", [500, 470]), ("zebra", None)])
        Self.assertIsNone(json.loads(Pixmo[1]["answer"])["target"])
        # RefSpatial, read generically.
        Ref = Scratch / "refspatial" / "2D"
        Ref.mkdir(parents=True)
        (Ref / "i.jpg").write_bytes(Picture())
        (Ref / "a.json").write_text(json.dumps([{"image": "i.jpg", "prompt": "the free space left of the block", "answer": "[(0.30, 0.50)]"}]), encoding="utf-8")
        self_rows = list(OpenDatasets.RefSpatial(Scratch / "refspatial"))
        Self.assertEqual([(Row["phrase"], Row["point"]) for Row in self_rows], [("the free space left of the block", [300, 500])])
        # OpenSpaces: spatial QA rows with their images written out.
        Spaces = Scratch / "openspaces"
        Spaces.mkdir()
        pd.DataFrame([{"images": [{"bytes": Picture(), "path": None}], "messages": [
            {"role": "user", "content": [{"type": "image", "text": None}, {"type": "text", "text": "Is the block left of the mug?"}]},
            {"role": "assistant", "content": [{"type": "text", "text": "Yes."}]}]}]).to_parquet(Spaces / "train.parquet")
        [Qa] = list(OpenDatasets.OpenSpaces(Spaces, Scratch / "openspaces-out"))
        Self.assertEqual(Qa["messages"][0]["content"], "<image>Is the block left of the mug?")
        Self.assertTrue(Path(Qa["images"][0]).is_file())
        # The catalog prints; a converter writes rows.
        Self.assertEqual(OpenDatasets.Main([]), 0)
        Self.assertEqual(OpenDatasets.Main(["robopoint", str(Robo), str(Scratch / "robo.jsonl")]), 0)

    def TestTheRecipesAndTheImportAreConsistent(Self):
        Recipes = Here / "training" / "recipes"
        Eight = (Recipes / "pointer_8b_qlora.yaml").read_text(encoding="utf-8")
        for Key in ("quantization_bit: 4", "template: qwen3_vl", "dataset: clancy_pointing_train", "eval_dataset: clancy_pointing_test",
                    "dataset_dir: <EXPORT>/llamafactory"):
            Self.assertIn(Key, Eight)
        Big = (Recipes / "pointer_27b_qlora.yaml").read_text(encoding="utf-8")
        for Key in ("model_name_or_path: <BASE_27B>", "Qwen/Qwen3.8-27B", "template: qwen3_8", "enable_thinking: false", "quantization_bit: 4",
                    "dataset_dir: <EXPORT>/llamafactory"):
            Self.assertIn(Key, Big)
        Self.assertIn("adapter_name_or_path: <EXPORT>/runs/pointer-8b-qlora", (Recipes / "merge_8b.yaml").read_text(encoding="utf-8"))
        Import = (Here / "training" / "ImportToOllama.ps1").read_text(encoding="utf-8")
        Self.assertIn("ollama create $Name", Import)
        Self.assertIn("EvalPointing.py", Import)
        Info = ExportPointingSft.DatasetInfo()
        Self.assertEqual(sorted(Info), ["clancy_pointing_test", "clancy_pointing_train"])


class SpatialQaTests(unittest.TestCase):
    """SpatialQa.py: questions from the locator's depth measurements, their scorer, and the date split."""

    def setUp(Self):
        shutil.rmtree(Scratch, ignore_errors=True)

    def tearDown(Self):
        shutil.rmtree(Scratch, ignore_errors=True)

    def TestQuestionsComeFromTheMeasurementsAlone(Self):
        import random
        Thing = lambda Label, X, Y, Height, **More: {"label": Label, "x": X, "y": Y, "z": 0.0, "top_z": Height, "height_cm": Height, "method": "depth",
                                                      "bounds_cm": {"min": [X - 3, Y - 3, 0], "max": [X + 3, Y + 3, Height]}, **More}
        Locate = {"objects": [Thing("mug", 20.0, 30.0, 10.0), Thing("block", -10.0, 30.0, 4.0), Thing("can", -12.0, 45.0, 12.0),
                              Thing("cup", 0.0, 20.0, 5.0), Thing("cup", 5.0, 25.0, 5.0),                        # two cups: neither is named
                              Thing("white robotic arm", 0.0, 10.0, 20.0), Thing("far box", 40.0, 80.0, 9.0, outside_calibration_cm=90.0),
                              {"label": "shadow", "x": 1.0, "y": 2.0, "z": 0.0, "method": "vlm"}]}
        Objects = SpatialQa._Usable(Locate)
        Self.assertEqual([Object_["label"] for Object_ in Objects], ["mug", "block", "can"])
        Items = SpatialQa.Questions(Objects, random.Random(0))
        Find = lambda Kind, *Words: next(Item for Item in Items if Item["kind"] == Kind and all(Word in Item["question"] for Word in Words))
        Self.assertEqual(Find("distance", "mug", "block")["want"], 30.0)
        Self.assertEqual(Find("gap", "mug", "block")["want"], 24.0, "edge to edge: 30 cm between centres, 3 cm of each object")
        Left = Find("left_of", "mug", "block")
        Self.assertEqual(Left["want"], "mug" if "left" in Left["question"] else "block", "+X is the robot's left")
        Near = Find("nearer", "block", "can")
        Self.assertEqual(Near["want"], "block" if "closer" in Near["question"] else "can", "+Y is farther")
        Self.assertEqual(Find("taller", "mug", "block")["want"], "mug")
        Self.assertFalse(any(Item["kind"] == "taller" and "mug" in Item["question"] and "can" in Item["question"] for Item in Items), "2 cm apart: inside the margin")
        Self.assertEqual(Find("height", "can")["want"], 12.0)
        Self.assertAlmostEqual(Find("range", "mug")["want"], 36.1, places=1)
        Self.assertEqual(Find("side", "mug")["want"], "left")
        Self.assertEqual(Find("side", "block")["want"], "right")
        Self.assertEqual(Find("locate3d", "can")["want"], {"x": -12, "y": 45, "z": 12})
        Self.assertEqual(Find("nearest", "the can")["want"], "block")
        Within = Find("within", "mug")
        Limit = int(Within["question"].split("within ")[1].split(" cm")[0])
        Self.assertEqual(Within["want"], "yes" if 36.06 < Limit else "no")
        Picked = SpatialQa._Pick(Items, 6, random.Random(0))
        Self.assertEqual(len({Item["kind"] for Item in Picked}), 6, "kinds in turn before any repeats")

    def TestRepliesAreScoredAgainstTheMeasurement(Self):
        Row = lambda Kind, Want: {"kind": Kind, "want": Want}
        Reply = lambda Value: json.dumps({"answer": Value})
        Self.assertTrue(SpatialQa.Score(Reply(7), Row("distance", 5.0))["correct"], "within 3 cm")
        Self.assertFalse(SpatialQa.Score(Reply(9), Row("distance", 5.0))["correct"])
        Self.assertFalse(SpatialQa.Score(Reply(40), Row("distance", 30.0))["correct"], "10 cm off 30 cm: more than 25%")
        Self.assertTrue(SpatialQa.Score(Reply(72), Row("range", 60.0))["correct"], "within 25%")
        Self.assertEqual(SpatialQa.Score(Reply("31 cm"), Row("gap", 30.0)), {"valid": True, "correct": True, "error_cm": 1.0})
        Self.assertTrue(SpatialQa.Score('```json\n{"answer": "The Mug"}\n```', Row("taller", "mug"))["correct"])
        Self.assertFalse(SpatialQa.Score(Reply("block"), Row("taller", "mug"))["correct"])
        Self.assertTrue(SpatialQa.Score(Reply("yes"), Row("within", "yes"))["correct"])
        Self.assertTrue(SpatialQa.Score(Reply({"x": -10, "y": 42, "z": 3}), Row("locate3d", {"x": -12, "y": 45, "z": 12}))["correct"], "3.6 cm off on the desk")
        Self.assertFalse(SpatialQa.Score(Reply({"x": 12, "y": 45, "z": 12}), Row("locate3d", {"x": -12, "y": 45, "z": 12}))["correct"])
        for Bad in ("it is about 30 cm", Reply(True), Reply(None), json.dumps({"reply": 30}), Reply({"x": 1})):
            Self.assertEqual(SpatialQa.Score(Bad, Row("distance" if "x" not in Bad else "locate3d", 30.0 if "x" not in Bad else {"x": 1, "y": 2, "z": 3})),
                             {"valid": False, "correct": False}, Bad)
        Scores = [{"kind": "distance", "valid": True, "correct": True, "error_cm": 1.0, "ms": 2000}, {"kind": "taller", "valid": False, "correct": False}]
        Report = SpatialQa.Summary(Scores)
        Self.assertEqual((Report["examples"], Report["accuracy"], Report["valid_json_rate"], Report["by_kind"]["distance"]["accuracy"]), (2, 0.5, 0.5, 1.0))

    def TestTheExportSplitsByDayAndTheReplayScores(Self):
        Day(TrainDay)
        Day(TestDay)
        Report = SpatialQa.Export(Scratch / "qa", Scratch / "captures", PerFrame=8, TestPerFrame=2)
        Self.assertEqual((Report["train"]["days"], Report["test"]["days"], Report["test"]["rows"]), ([TrainDay], [TestDay], 2))
        Rows = [json.loads(Line) for Line in (Scratch / "qa" / "train.jsonl").read_text(encoding="utf-8").splitlines()]
        Self.assertTrue(Rows and all(Row["source"] == "clancy-spatial-qa" and Path(Row["image"]).is_file() for Row in Rows))
        Self.assertFalse(any("robotic arm" in Row["question"] for Row in Rows), "never the robot's own parts")
        Self.assertTrue(all(Row["prompt"].endswith(SpatialQa.Formats[Row["form"]]) and "Question: " + Row["question"] in Row["prompt"] for Row in Rows))
        Self.assertTrue(all(SpatialQa.Score(Row["answer"], Row)["correct"] for Row in Rows), "the written answer is the right answer")
        Self.assertTrue({"image", "prompt", "answer"} <= set(Rows[0]), "ExportPointingSft --mix takes these rows")
        Mixed = ExportPointingSft.Export(Scratch / "datasets" / "sft" / "mixed", Scratch / "captures", Mix=[Scratch / "qa" / "train.jsonl"])
        Self.assertEqual(Mixed["mixed_rows"], len(Rows))
        Test = [json.loads(Line) for Line in (Scratch / "qa" / "test.jsonl").read_text(encoding="utf-8").splitlines()]
        Right = lambda Model, Prompt, Image: (next(Row["answer"] for Row in Test if Row["prompt"] == Prompt), {})
        Self.assertEqual(SpatialQa.Summary(SpatialQa.Replay("fake", Test, Right, Say=lambda Line: None))["accuracy"], 1.0)
        Wrong = lambda Model, Prompt, Image: ("no idea", {})
        Self.assertEqual(SpatialQa.Summary(SpatialQa.Replay("fake", Test, Wrong, Say=lambda Line: None))["valid_json_rate"], 0.0)


class FetchTests(unittest.TestCase):
    """FetchOpenData.py's checks, on local files (file: URLs): nothing here reaches the network."""

    def setUp(Self):
        shutil.rmtree(Scratch, ignore_errors=True)
        Scratch.mkdir(parents=True)

    def tearDown(Self):
        shutil.rmtree(Scratch, ignore_errors=True)

    def TestALinkedImageMustMatchItsHash(Self):
        import hashlib
        Source = Scratch / "linked.jpg"
        Source.write_bytes(Picture())
        Sha = hashlib.sha256(Source.read_bytes()).hexdigest()
        Out = Scratch / "images"
        Out.mkdir()
        Self.assertEqual(FetchOpenData._FetchImage(Source.as_uri(), Sha, Out)[0], "ok")
        Self.assertEqual((Out / f"{Sha}.jpg").read_bytes(), Source.read_bytes())
        Self.assertEqual(FetchOpenData._FetchImage(Source.as_uri(), "0" * 64, Out), ("mismatch", 0))
        Self.assertEqual(FetchOpenData._FetchImage((Scratch / "gone.jpg").as_uri(), Sha, Out), ("dead", 0))
        Text = Scratch / "page.html"
        Text.write_bytes(b"<html>not an image</html>")
        Self.assertEqual(FetchOpenData._FetchImage(Text.as_uri(), hashlib.sha256(Text.read_bytes()).hexdigest(), Out), ("not_image", 0))

    def TestTheStartOfAnArchiveUnpacksOnlyImagesInsideTheFolder(Self):
        import io
        import tarfile
        Archive = Scratch / "part.tar.gz"
        with tarfile.open(Archive, "w:gz") as Tar:
            def Add(Name, Data):
                Info = tarfile.TarInfo(Name)
                Info.size = len(Data)
                Tar.addfile(Info, io.BytesIO(Data))
            Add("object_ref/a.jpg", Picture())
            Add("object_ref/notes.txt", b"not an image")
            Add("../escape.jpg", Picture())
            Add("object_ref/b.png", os.urandom(300_000))
        Out = Scratch / "unpacked"
        Result = FetchOpenData._UnpackStart(Archive.as_uri(), Out, 10**9, Say=lambda Line: None)
        Self.assertEqual(Result["files"], 2)
        Self.assertEqual(sorted(str(File.relative_to(Out)).replace("\\", "/") for File in Out.rglob("*.*")), ["object_ref/a.jpg", "object_ref/b.png"])
        Self.assertFalse((Scratch / "escape.jpg").exists(), "a path that leaves the folder is never written")
        # Cut short (what a byte range of a 37 GB part is): the whole files before the cut are kept, the run ends cleanly.
        Cut = Scratch / "cut.tar.gz"
        Cut.write_bytes(Archive.read_bytes()[:Archive.stat().st_size - 150_000])
        Short = FetchOpenData._UnpackStart(Cut.as_uri(), Scratch / "short", 10**9, Say=lambda Line: None)
        Self.assertEqual(Short["files"], 1)
        Self.assertTrue((Scratch / "short" / "object_ref" / "a.jpg").is_file())


class MotionQaTests(unittest.TestCase):
    """MotionQa.py: rows from recorded motion, labelled by the bridge's own forward kinematics and the saved camera model,
    on a made-up day (two routes, a short video, a /locate capture). No servo, camera or model is used."""

    MotionDay = "2026-11-13"            # a training day, after the soft gripper and the camera model's fit
    Pose = [3245, 664, 1182, 1241, 1528, 1293]   # a recorded pose (2026-11-14) whose tool point the camera sees

    def setUp(Self):
        shutil.rmtree(Scratch, ignore_errors=True)
        import MotionQa
        Self.MotionQa = MotionQa
        Self.Recording = Day(Self.MotionDay)  # a task from T to T + 60, its capture at T + 1 and /locate at T + 2
        Model = json.loads((Here / "camera_calibration.json").read_text(encoding="utf-8"))["camera_model"]
        (Scratch / "camera_calibration.json").write_text(json.dumps({"camera_model": Model}), encoding="utf-8")
        T = 1_800_000_000.0
        Swing = [[round(0.03 * Step, 3), 0, [Self.Pose[0] + 3 * Step, *Self.Pose[1:]], [0] * 6] for Step in range(61)]
        Swung = Swing[-1][2]
        Open = [[round(0.03 * Step, 3), 0, [*Swung[:5], Swung[5] + 20 * Step], [0] * 6] for Step in range(21)]
        Route = lambda End, Frames: {"kind": "route_timing", "t": End, "run_s": Frames[-1][0], "calibration": False, "joints": list(MotionQa.Joints), "frames": Frames}
        (Self.Recording / "route_timing.jsonl").write_text(json.dumps(Route(T - 1.0, Swing)) + "\n" + json.dumps(Route(T - 0.2, Open)) + "\n", encoding="utf-8")
        (Self.Recording / "video").mkdir()
        Writer = cv2.VideoWriter(str(Self.Recording / "video" / "000000_000_depthcam.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 30, (Width, Height))
        Stamps = []
        for Index in range(150):  # T - 4 to T + 1, 30 frames a second
            Writer.write(np.full((Height, Width, 3), Index % 250, np.uint8))
            Stamps.append({"i": Index, "t": T - 4 + Index / 30, "pts_ms": round(Index * 1000 / 30)})
        Writer.release()
        (Self.Recording / "video" / "000000_000_depthcam.frames.jsonl").write_text("".join(json.dumps(Stamp) + "\n" for Stamp in Stamps), encoding="utf-8")
        Self.Opened = [*Swung[:5], Swung[5] + 400]

    def tearDown(Self):
        shutil.rmtree(Scratch, ignore_errors=True)

    def TestMotionRowsAreLabelledByKinematics(Self):
        MotionQa = Self.MotionQa
        Report = MotionQa.Export(Scratch / "motion", Scratch / "captures")
        Rows = [json.loads(Line) for Line in (Scratch / "motion" / "train.jsonl").read_text(encoding="utf-8").splitlines()]
        Kinds = {Kind: [Row for Row in Rows if Row["kind"] == Kind] for Kind in MotionQa.Kinds}
        Self.assertEqual(Report["train"]["days"], [Self.MotionDay])
        Self.assertTrue(all(Row["source"] == "clancy-motion" and Path(Row["image"]).is_file() and {"image", "prompt", "answer"} <= set(Row) for Row in Rows))
        Self.assertEqual([Row["want"] for Row in Kinds["next_step"]], ["move across the desk", "open the gripper"], "the pan swings, then the jaws open")
        Self.assertIn("Its steps so far: move across the desk.", Kinds["next_step"][1]["prompt"])
        Arm, Model = MotionQa.Arm(), MotionQa.CameraModel(Scratch / "captures")
        Expect = lambda Raw: MotionQa.ToGrid(MotionQa.Project([Arm.Tool(Raw)], Model)[0], (Width, Height))
        Start = Expect(Self.Pose)
        Self.assertTrue(Start and all(0 < Value < 1000 for Value in Start), "this pose's tool point is in view")
        Points = {Row["id"]: Row["want"] for Row in Kinds["gripper_point"]}
        Self.assertEqual(Points[f"{Self.MotionDay}-r0-p0"], Start, "the first frame of the first route: its first recorded pose")
        Self.assertEqual(Kinds["gripper_point"][-1]["want"], Expect(Self.Opened), "the capture after both routes: the end pose (opening the jaws leaves the tool point)")
        Self.assertTrue(Kinds["gripper_path"] and all(len(Row["want"]) == MotionQa.PathSteps for Row in Kinds["gripper_path"]))
        Self.assertNotEqual(Kinds["gripper_path"][0]["want"][0], Kinds["gripper_path"][0]["want"][-1], "the pan moves the tool point")
        Self.assertEqual(len(Kinds["gripper_distance"]), 2, "the block and the mug, never the robotic arm")
        Self.assertTrue(all(MotionQa.Score(Row["answer"], Row)["correct"] for Row in Rows), "every written answer scores right")
        # A check-in that saw the arm elsewhere between the route and the capture: that capture's rows are left out.
        Moved = {"kind": "model", "t": 1_800_000_000.0 + 1.5, "request": {"messages": [{"content": ", ".join(
            f"{Name}: present_raw {Value + (200 if Name == 'shoulder_pan' else 0)}" for Name, Value in zip(MotionQa.Joints, Self.Opened))}]}}
        with open(Self.Recording / "ai.jsonl", "a", encoding="utf-8") as File:
            File.write(json.dumps(Moved) + "\n")
        Again = MotionQa.Export(Scratch / "motion2", Scratch / "captures")
        Self.assertNotIn("gripper_distance", Again["train"]["by_kind"])

    def TestMotionRepliesAreScored(Self):
        Score = Self.MotionQa.Score
        Reply = lambda Value: json.dumps({"answer": Value})
        Point = {"form": "point", "want": [500, 400], "kind": "gripper_point"}
        Self.assertTrue(Score(Reply([520, 420]), Point)["correct"])
        Self.assertFalse(Score(Reply([600, 400]), Point)["correct"])
        Self.assertEqual(Score("no idea", Point), {"valid": False, "correct": False})
        Path_ = {"form": "path", "want": [[500, 400], [510, 400], [520, 400], [530, 400], [540, 400]], "kind": "gripper_path"}
        Self.assertTrue(Score(Reply([[500, 410], [510, 410], [520, 410], [530, 410], [540, 410]]), Path_)["correct"])
        Self.assertFalse(Score(Reply([[500, 400]] * 4), Path_)["valid"], "five points asked for")
        Self.assertTrue(Score(Reply(0.6), {"form": "fraction", "want": 0.5, "kind": "progress"})["correct"])
        Self.assertTrue(Score(Reply("lift"), {"form": "choice", "want": "lift", "kind": "next_step"})["correct"])
        Self.assertTrue(Score(Reply(12), {"form": "number", "want": 10.0, "kind": "gripper_distance"})["correct"])


class MergeLoraTests(unittest.TestCase):
    """MergeLora.py: a made-up two-shard BF16 base with the 27B's key names and a made-up PEFT adapter (rank 2, alpha 4,
    a linear-attention projection, an MLP projection and a modules_to_save lm_head). The merged weight must equal
    bf16(W + (alpha / r) * B @ A), untouched tensors must come across byte for byte, and a module with no base weight
    or the wrong shape must stop the merge. numpy only (no safetensors package); torch checks the bf16 rounding when
    it's installed."""

    def setUp(Self):
        shutil.rmtree(Scratch, ignore_errors=True)
        import MergeLora
        Self.MergeLora = MergeLora
        Random = np.random.default_rng(7)
        Layer = "model.language_model.layers.0."
        Self.Base = {"shard1": {Layer + "linear_attn.in_proj_qkv.weight": Random.normal(0, 0.02, (12, 8)).astype(np.float32),
                                Layer + "input_layernorm.weight": np.ones(8, np.float32)},
                     "shard2": {Layer + "mlp.down_proj.weight": Random.normal(0, 0.02, (8, 6)).astype(np.float32),
                                "lm_head.weight": Random.normal(0, 0.02, (10, 8)).astype(np.float32),
                                "model.visual.blocks.0.attn.qkv.weight": Random.normal(0, 0.02, (6, 4)).astype(np.float32)}}
        Self.BaseDir, Self.AdapterDir, Self.OutDir = Scratch / "base", Scratch / "adapter", Scratch / "merged"
        Self.BaseDir.mkdir(parents=True)
        WeightMap = {}
        for Index, (Shard, Tensors) in enumerate(Self.Base.items(), 1):
            Name = f"model-0000{Index}-of-00002.safetensors"
            MergeLora.WriteTensors(Self.BaseDir / Name, Tensors, "BF16", {"format": "pt"})
            WeightMap.update({Key: Name for Key in Tensors})
        (Self.BaseDir / "model.safetensors.index.json").write_text(json.dumps({"metadata": {}, "weight_map": WeightMap}), encoding="utf-8")
        (Self.BaseDir / "config.json").write_text('{"model_type": "qwen3_5"}', encoding="utf-8")
        (Self.BaseDir / "preprocessor_config.json").write_text("{}", encoding="utf-8")
        Self.Lora = {"linear_attn.in_proj_qkv": (Random.normal(0, 1, (2, 8)), Random.normal(0, 1, (12, 2))),
                     "mlp.down_proj": (Random.normal(0, 1, (2, 6)), Random.normal(0, 1, (8, 2)))}
        Self.Head = Random.normal(0, 0.02, (10, 8)).astype(np.float32)
        Self.WriteAdapter()

    def tearDown(Self):
        shutil.rmtree(Scratch, ignore_errors=True)

    def WriteAdapter(Self, Extra=None, Lora=None):
        Self.AdapterDir.mkdir(parents=True, exist_ok=True)
        Tensors = {}
        for Module, (A, B) in (Lora or Self.Lora).items():
            Tensors[f"base_model.model.model.language_model.layers.0.{Module}.lora_A.weight"] = A.astype(np.float32)
            Tensors[f"base_model.model.model.language_model.layers.0.{Module}.lora_B.weight"] = B.astype(np.float32)
        Tensors["base_model.model.lm_head.weight"] = Self.Head
        Tensors.update(Extra or {})
        Self.MergeLora.WriteTensors(Self.AdapterDir / "adapter_model.safetensors", Tensors, "F32")
        (Self.AdapterDir / "adapter_config.json").write_text(json.dumps({"peft_type": "LORA", "r": 2, "lora_alpha": 4, "use_rslora": False}), encoding="utf-8")

    def Expected(Self, Weight, A, B):
        """bf16(W + 2 * B @ A), the rounding done by torch when it's here, else by the round-to-nearest-even bit trick."""
        Base = Self.MergeLora.ToFloat32(Self.MergeLora.FromFloat32(Weight, "BF16"), "BF16", Weight.shape)
        Sum = Base + 2.0 * (B.astype(np.float32) @ A.astype(np.float32))
        try:
            import torch
            return torch.from_numpy(Sum).to(torch.bfloat16).to(torch.float32).numpy()
        except ImportError:
            return Self.MergeLora.ToFloat32(Self.MergeLora.FromFloat32(Sum, "BF16"), "BF16", Sum.shape)

    def TestMergedWeightEqualsTheMath(Self):
        MergeLora = Self.MergeLora
        Summary = MergeLora.Merge(Self.BaseDir, Self.AdapterDir, Self.OutDir, Workers=1, Log=lambda *_: None)
        Self.assertEqual((Summary["merged"], Summary["replaced"]), (2, 1))
        Merged = {}
        for Index in (1, 2):
            Merged.update(MergeLora.ReadTensors(Self.OutDir / f"model-0000{Index}-of-00002.safetensors")[0])
        Layer = "model.language_model.layers.0."
        for Module, (A, B) in Self.Lora.items():
            Key = Layer + Module + ".weight"
            Weight = Self.Base["shard1" if "qkv" in Module else "shard2"][Key]
            np.testing.assert_array_equal(Merged[Key], Self.Expected(Weight, A, B), Module)
        np.testing.assert_array_equal(Merged["lm_head.weight"], MergeLora.ToFloat32(MergeLora.FromFloat32(Self.Head, "BF16"), "BF16", (10, 8)), "modules_to_save replaces the base")
        for Name in ("model-00001-of-00002.safetensors", "model-00002-of-00002.safetensors"):
            Self.assertEqual(MergeLora.ReadHeader(Self.OutDir / Name)[0], MergeLora.ReadHeader(Self.BaseDir / Name)[0], "the same header, offsets and all")
        Untouched = lambda Folder: (Folder / "model-00002-of-00002.safetensors").read_bytes()
        Header, Start = MergeLora.ReadHeader(Self.BaseDir / "model-00002-of-00002.safetensors")
        Begin, End = Header["model.visual.blocks.0.attn.qkv.weight"]["data_offsets"]
        Self.assertEqual(Untouched(Self.OutDir)[Start + Begin:Start + End], Untouched(Self.BaseDir)[Start + Begin:Start + End], "the vision tower comes across byte for byte")
        for Name in ("config.json", "preprocessor_config.json", "model.safetensors.index.json"):
            Self.assertTrue((Self.OutDir / Name).is_file(), Name)

    def TestBf16RoundsToNearestEven(Self):
        MergeLora = Self.MergeLora
        Values = np.array([1.0, 1.0 + 2 ** -8, 1.0 + 3 * 2 ** -8, -2.5, 3.0e38, 1e-40, np.inf], np.float32)
        Back = MergeLora.ToFloat32(MergeLora.FromFloat32(Values, "BF16"), "BF16", Values.shape)
        np.testing.assert_array_equal(Back[:4], np.array([1.0, 1.0, 1.0 + 2 ** -6, -2.5], np.float32), "ties go to the even mantissa")
        Self.assertTrue(np.isinf(Back[6]) and np.isnan(MergeLora.ToFloat32(MergeLora.FromFloat32(np.array([np.nan], np.float32), "BF16"), "BF16", (1,))[0]))

    def TestAModuleWithNoBaseWeightStopsTheMerge(Self):
        Self.WriteAdapter(Lora={**Self.Lora, "self_attn.q_proj": (np.ones((2, 8)), np.ones((8, 2)))})
        with Self.assertRaises(SystemExit) as Raised:
            Self.MergeLora.Merge(Self.BaseDir, Self.AdapterDir, Self.OutDir, Workers=1, Log=lambda *_: None)
        Self.assertIn("finds no base weight", str(Raised.exception))
        Self.assertFalse(Self.OutDir.exists(), "nothing written")

    def TestAShapeMismatchStopsTheMerge(Self):
        Self.WriteAdapter(Lora={**Self.Lora, "mlp.down_proj": (np.ones((2, 7)), np.ones((8, 2)))})
        with Self.assertRaises(SystemExit) as Raised:
            Self.MergeLora.Merge(Self.BaseDir, Self.AdapterDir, Self.OutDir, Workers=1, Log=lambda *_: None)
        Self.assertIn("base shape", str(Raised.exception))


Cases = [TrainingTests, SpatialQaTests, FetchTests, MotionQaTests, MergeLoraTests]


def load_tests(Loader, Tests, Pattern):
    """`python -m unittest TestTraining` runs the Test* methods too (unittest names this hook)."""
    Prefixed = unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return unittest.TestSuite(Prefixed.loadTestsFromTestCase(Case) for Case in Cases)


if __name__ == "__main__":
    Loader = unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    Result = unittest.TextTestRunner(verbosity=2).run(unittest.TestSuite(Loader.loadTestsFromTestCase(Case) for Case in Cases))
    raise SystemExit(not Result.wasSuccessful())
