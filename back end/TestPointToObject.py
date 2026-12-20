"""PointToObject (POST /point_to_object): a synthetic box on a plane, and hand-checked points on a recorded frame.

The recorded frame is 2026-12-04 08:00:06 (recording/grounding.jsonl's locate with depth_file 346abb33...), taken with
the 2026-11-19 21:38 calibration (TestFixtures/PointToObject-2026-12-04/camera_model.json). /locate measured, on that
frame: the blue puzzle piece at X 15.4 Y 56.7 top 2.3 (6.4 x 7.5 cm), the earbud case at X 6.6 Y 36.7 top 3.4, the sponge
at X -1.9 Y 34.8, and the orange cloth and crumpled paper in the basket.

  python TestPointToObject.py
"""
from __future__ import annotations

import json
import math
import time
import unittest

import cv2
import numpy as np

import PointToObject as P
import RecordedCaptures as RC

# Synthetic camera: 60 cm over the table (Z 0) at X 0, Y 40, looking straight down; image up is display +Y.
Width, Height, F = 1280, 720, 600.0
Intrinsics = {"fx": F, "fy": F, "cx": Width / 2 - 0.5, "cy": Height / 2 - 0.5, "dist": [0.0] * 5, "width": Width, "height": Height}
Model = {"type": "pinhole_depth_v1", "image_size": [Width, Height], "rvec": [math.pi, 0.0, 0.0], "tvec": [0.0, 40.0, 60.0],
         "mirror_x": False, "table_z": 0.0, **{K: Intrinsics[K] for K in ("fx", "fy", "cx", "cy", "dist")}}
CameraHeight, CameraY = 60.0, 40.0


def Pixel(X: float, Y: float, Z: float = 0.0) -> tuple[float, float]:
    D = CameraHeight - Z
    return Intrinsics["cx"] + F * X / D, Intrinsics["cy"] - F * (Y - CameraY) / D


def Scene(Boxes=(), Flat=()) -> tuple[np.ndarray, np.ndarray]:
    """Depth (mm) and colour of boxes (X0, X1, Y0, Y1, height) and flat sheets (X0, X1, Y0, Y1) on a brown table."""
    Us, Vs = np.meshgrid(np.arange(Width, dtype=np.float64), np.arange(Height, dtype=np.float64))
    Rx, Ry = (Us - Intrinsics["cx"]) / F, (Vs - Intrinsics["cy"]) / F
    Depth = np.full((Height, Width), CameraHeight)
    Bgr = np.zeros((Height, Width, 3), np.uint8)
    Bgr[:] = (60, 110, 160)
    for X0, X1, Y0, Y1, H in Boxes:
        D = CameraHeight - H
        X, Y = Rx * D, CameraY - Ry * D
        Top = (X >= X0) & (X <= X1) & (Y >= Y0) & (Y <= Y1)
        Depth[Top] = np.minimum(Depth[Top], D)
        Bgr[Top] = (200, 60, 40)
    for X0, X1, Y0, Y1 in Flat:
        X, Y = Rx * CameraHeight, CameraY - Ry * CameraHeight
        Bgr[(X >= X0) & (X <= X1) & (Y >= Y0) & (Y <= Y1)] = (245, 245, 245)
    return np.round(Depth * 10).astype(np.uint16), Bgr


class Synthetic(unittest.TestCase):
    Box = (2.0, 8.0, 43.0, 47.0, 5.0)  # 6 x 4 x 5 cm, centre X 5 Y 45

    @classmethod
    def setUpClass(Cls):
        Cls.Depth, Cls.Bgr = Scene([Cls.Box], [(-15.0, -7.0, 50.0, 56.0)])

    def CheckBox(Self, R):
        Self.assertTrue(R["ok"], R["reason"])
        Self.assertEqual(R["reason"], "raised")
        Self.assertAlmostEqual(R["center_cm"]["x"], 5.0, delta=0.4)
        Self.assertAlmostEqual(R["center_cm"]["y"], 45.0, delta=0.4)
        Self.assertAlmostEqual(R["center_cm"]["z"], 2.5, delta=0.4)
        Self.assertAlmostEqual(R["top_z_cm"], 5.0, delta=0.3)
        Self.assertAlmostEqual(R["size_cm"]["height"], 5.0, delta=0.3)
        Self.assertAlmostEqual(R["size_cm"]["width"], 4.0, delta=0.6)
        Self.assertAlmostEqual(R["size_cm"]["length"], 6.0, delta=0.6)
        Self.assertFalse(R["in_basket"])
        Self.assertTrue(3 <= len(R["outline"]) <= P.MaxOutline)

    def test_centre_point(Self):
        Self.CheckBox(P.Measure(Self.Depth, Intrinsics, Model, *Pixel(5.0, 45.0, 5.0), Bgr=Self.Bgr))

    def test_snaps_from_beside_the_box(Self):
        U, V = Pixel(8.0, 45.0, 5.0)
        Self.CheckBox(P.Measure(Self.Depth, Intrinsics, Model, U + 15, V, Bgr=Self.Bgr))

    def test_scaled_and_mirrored_request(Self):
        U, V = Pixel(5.0, 45.0, 5.0)
        R = P.Measure(Self.Depth, Intrinsics, Model, (Width - 1 - U) / 2, V / 2, 640, 360, Mirrored=True, Bgr=Self.Bgr)
        Self.CheckBox(R)
        # The outline comes back in the request's (half-size, mirrored) pixels.
        Us = [Point[0] for Point in R["outline"]]
        Self.assertAlmostEqual(np.mean(Us), (Width - 1 - U) / 2, delta=6)

    def test_bare_table_misses(Self):
        R = P.Measure(Self.Depth, Intrinsics, Model, *Pixel(20.0, 60.0), Bgr=Self.Bgr)
        Self.assertFalse(R["ok"])
        Self.assertIn("nothing raised", R["reason"])

    def test_flat_sheet(Self):
        R = P.Measure(Self.Depth, Intrinsics, Model, *Pixel(-11.0, 53.0), Bgr=Self.Bgr)
        Self.assertTrue(R["ok"], R["reason"])
        Self.assertEqual(R["reason"], "flat")
        Self.assertAlmostEqual(R["center_cm"]["x"], -11.0, delta=0.5)
        Self.assertAlmostEqual(R["center_cm"]["y"], 53.0, delta=0.5)
        Self.assertEqual(R["size_cm"]["height"], 0.0)
        Self.assertAlmostEqual(R["size_cm"]["length"], 8.0, delta=0.8)

    def test_basket(Self):
        R = P.Measure(Self.Depth, Intrinsics, Model, *Pixel(0.0, 10.0))
        Self.assertTrue(R["in_basket"])
        Self.assertFalse(R["ok"])
        Self.assertEqual(R["reason"], "in basket")

    def test_outside_image(Self):
        Self.assertFalse(P.Measure(Self.Depth, Intrinsics, Model, 5000, 10)["ok"])

    def test_latency(Self):
        P.Measure(Self.Depth, Intrinsics, Model, *Pixel(5.0, 45.0, 5.0), Bgr=Self.Bgr)
        Started = time.perf_counter()
        for _ in range(10):
            P.Measure(Self.Depth, Intrinsics, Model, *Pixel(5.0, 45.0, 5.0), Bgr=Self.Bgr)
        Self.assertLess((time.perf_counter() - Started) / 10 * 1000, 100.0)

    def test_handle_with_fake_camera(Self):
        Jpeg = cv2.imencode(".jpg", Self.Bgr)[1].tobytes()

        class Camera:
            def Intrinsics(_): return Intrinsics
            def Depth(_, Seq=None): return {"seq": 7, "time": 123.5, "depth_mm": Self.Depth}
            def Jpeg(_, Seq): return Jpeg
        R = P.Handle({"u": Pixel(5.0, 45.0, 5.0)[0], "v": Pixel(5.0, 45.0, 5.0)[1]}, Camera(), Model)
        Self.CheckBox(R)
        Self.assertEqual((R["frame_time"], R["seq"], R["arm"]), (123.5, 7, "right"))
        Self.assertFalse(P.Handle({"u": "x", "v": 1}, Camera(), Model)["ok"])
        Self.assertFalse(P.Handle({"u": 1, "v": 1}, Camera(), None)["ok"])


class SplitAtNecks(unittest.TestCase):
    """SPLIT AT NECKS (2026-12-14): an object whose region runs on along a thin raised strip it touches (the basket's
    rim in front of the desk's edge) is measured by itself."""

    def test_box_on_a_long_strip(Self):
        # 6 x 6 x 6 cm box at X 0 Y 40 touching a 1 cm wide, 40 cm long strip of the same height in front of it.
        Depth, Bgr = Scene([(-3.0, 3.0, 37.0, 43.0, 6.0), (-20.0, 20.0, 36.0, 37.0, 6.0)])
        R = P.Measure(Depth, Intrinsics, Model, *Pixel(0.0, 40.0, 6.0), Bgr=Bgr)
        Self.assertTrue(R["ok"], R["reason"])
        Self.assertIsNotNone(R["split_cm"])
        Self.assertAlmostEqual(R["center_cm"]["x"], 0.0, delta=0.5)
        Self.assertAlmostEqual(R["center_cm"]["y"], 40.0, delta=0.6)
        Self.assertLess(R["size_cm"]["length"], 8.0)

    def test_box_with_a_short_strip(Self):
        # The strip 20 cm long: the region (about 20 cm) was "ok" but measured box and strip together.
        Depth, Bgr = Scene([(-3.0, 3.0, 37.0, 43.0, 6.0), (-10.0, 10.0, 36.0, 37.0, 6.0)])
        R = P.Measure(Depth, Intrinsics, Model, *Pixel(0.0, 40.0, 6.0), Bgr=Bgr)
        Self.assertTrue(R["ok"], R["reason"])
        Self.assertLess(R["size_cm"]["length"], 8.0)
        Self.assertAlmostEqual(R["center_cm"]["y"], 40.0, delta=0.6)

    def test_big_book_stays_whole(Self):
        Depth, Bgr = Scene([(-10.0, 10.0, 33.0, 47.0, 3.0)])
        R = P.Measure(Depth, Intrinsics, Model, *Pixel(0.0, 40.0, 3.0), Bgr=Bgr)
        Self.assertTrue(R["ok"], R["reason"])
        Self.assertIsNone(R["split_cm"])
        Self.assertAlmostEqual(R["size_cm"]["length"], 20.0, delta=2.0)  # the footprint trims 3 % a side

    def test_old_capture_falls_back_to_the_newest_depth(Self):
        Depth, Bgr = Scene([(2.0, 8.0, 43.0, 47.0, 5.0)])
        Jpeg = cv2.imencode(".jpg", Bgr)[1].tobytes()

        class Camera:
            def Intrinsics(_): return Intrinsics
            def Depth(_, Seq=None): return None if Seq is not None else {"seq": 120, "time": 9.0, "depth_mm": Depth}
            def Jpeg(_, Seq): return Jpeg
            def Status(_): return {"fps": 30.0}
        U, V = Pixel(5.0, 45.0, 5.0)
        R = P.Handle({"u": U, "v": V, "seq": 60}, Camera(), Model)
        Self.assertTrue(R["ok"], R["reason"])
        Self.assertEqual((R["seq"], R["depth_fallback_from_seq"]), (120, 60))
        # Far older than DepthFallbackMaxS: still "no depth frame".
        Self.assertFalse(P.Handle({"u": U, "v": V, "seq": 1}, type("Slow", (Camera,), {"Status": lambda _: {"fps": 1.0}})(), Model)["ok"])


class Recorded20261214(unittest.TestCase):
    """2026-12-14 04:08:28 locate frame (recording/grounding.jsonl, depth 5bc7f0bd...), the scene of the failed stacking
    runs at 04:09-04:13 UTC: the paper ball and the 7x7 Rubik's cube on the desk's front edge, the basket's rim in front.
    Both measured as one 10.6 x 37.8 cm region then ("not one object"). Calibration and intrinsics as live that day
    (TestFixtures/PointToObject-2026-12-14)."""
    Folder = RC.Day("2026-12-14") / "recording"
    DepthFile = Folder / "depth" / "5bc7f0bdfee2d0e3008fb173a23410e037e96190.png"
    ImageFile = Folder / "images" / "1d9f2730dc0283c5df5fc3092271be90ad06175f.jpg"

    @classmethod
    def setUpClass(Cls):
        RC.Need(Cls.DepthFile, Cls.ImageFile, What="the 2026-12-14 04:08:28 locate frame")
        Cls.Model = json.loads(RC.Fixture("PointToObject-2026-12-14", "camera_model.json").read_text(encoding="utf-8"))
        Cls.Intrinsics = json.loads(RC.Fixture("PointToObject-2026-12-14", "intrinsics.json").read_text(encoding="utf-8"))
        Cls.Depth = cv2.imread(str(Cls.DepthFile), cv2.IMREAD_UNCHANGED)
        Cls.Bgr = cv2.imread(str(Cls.ImageFile))

    def At(Self, U, V):
        return P.Measure(Self.Depth, Self.Intrinsics, Self.Model, U, V, Bgr=Self.Bgr)

    def test_paper_ball(Self):
        for U, V in ((706.6, 383.8), (709.1, 385.2), (700.2, 374.4)):  # the run's pixels
            R = Self.At(U, V)
            Self.assertTrue(R["ok"], R["reason"])
            Self.assertLess(R["size_cm"]["length"], 7.0)
            Self.assertAlmostEqual(R["size_cm"]["height"], 4.5, delta=1.5)
            Self.assertAlmostEqual(R["center_cm"]["x"], -10.3, delta=1.5)
            Self.assertAlmostEqual(R["center_cm"]["y"], 31.3, delta=1.5)

    def test_rubiks_cube(Self):
        for U, V in ((546.6, 429.1), (546.6, 424.8), (540.2, 424.8), (546.6, 410.4)):
            R = Self.At(U, V)
            Self.assertTrue(R["ok"], R["reason"])
            Self.assertAlmostEqual(R["size_cm"]["width"], 6.5, delta=1.2)
            Self.assertAlmostEqual(R["size_cm"]["length"], 6.5, delta=1.5)
            Self.assertAlmostEqual(R["size_cm"]["height"], 7.0, delta=0.8)
            Self.assertAlmostEqual(R["center_cm"]["x"], 4.0, delta=1.0)
            Self.assertAlmostEqual(R["center_cm"]["y"], 26.8, delta=1.2)

    def test_ball_and_cube_apart(Self):
        Ball, Cube = Self.At(706.6, 383.8), Self.At(546.6, 429.1)
        Self.assertGreater(math.hypot(Ball["center_cm"]["x"] - Cube["center_cm"]["x"], Ball["center_cm"]["y"] - Cube["center_cm"]["y"]), 10.0)


class Recorded(unittest.TestCase):
    Folder = RC.Day("2026-12-04") / "recording"
    DepthFile = Folder / "depth" / "346abb3309099b1c2d42e073a0e39c40b5c7a583.png"
    ImageFile = Folder / "images" / "61b4d50febe86f98ef10de8c4513f817f332207d.jpg"

    @classmethod
    def setUpClass(Cls):
        RC.Need(Cls.DepthFile, Cls.ImageFile, What="the 2026-12-04 08:00:06 locate frame")
        Cls.Model = json.loads(RC.Fixture("PointToObject-2026-12-04", "camera_model.json").read_text(encoding="utf-8"))
        Cls.Intrinsics = {K: Cls.Model[K] for K in ("fx", "fy", "cx", "cy", "dist")} | {"width": 1280, "height": 720}
        Cls.Depth = cv2.imread(str(Cls.DepthFile), cv2.IMREAD_UNCHANGED)
        Cls.Bgr = cv2.imread(str(Cls.ImageFile))

    def At(Self, U, V):
        return P.Measure(Self.Depth, Self.Intrinsics, Self.Model, U, V, Bgr=Self.Bgr)

    def test_blue_puzzle_piece(Self):
        R = Self.At(426, 232)
        Self.assertTrue(R["ok"], R["reason"])
        Self.assertAlmostEqual(R["center_cm"]["x"], 15.4, delta=1.0)
        Self.assertAlmostEqual(R["center_cm"]["y"], 56.7, delta=1.0)
        Self.assertAlmostEqual(R["top_z_cm"], 2.3, delta=0.7)
        Self.assertAlmostEqual(R["size_cm"]["length"], 7.5, delta=1.5)

    def test_earbud_case(Self):
        R = Self.At(517, 346)
        Self.assertTrue(R["ok"], R["reason"])
        Self.assertAlmostEqual(R["center_cm"]["x"], 6.6, delta=1.0)
        Self.assertAlmostEqual(R["center_cm"]["y"], 38.5, delta=2.5)
        Self.assertLess(R["size_cm"]["length"], 8.0)

    def test_sponge(Self):
        R = Self.At(612, 375)
        Self.assertTrue(R["ok"], R["reason"])
        Self.assertAlmostEqual(R["center_cm"]["x"], -1.9, delta=1.0)
        Self.assertAlmostEqual(R["center_cm"]["y"], 34.5, delta=1.5)

    def test_bare_table(Self):
        for U, V in ((250, 330), (300, 300)):
            R = Self.At(U, V)
            Self.assertFalse(R["ok"], (U, V))
            Self.assertFalse(R["in_basket"])

    def test_basket_items(Self):
        for U, V in ((640, 619), (790, 620)):  # the orange cloth, the crumpled paper
            R = Self.At(U, V)
            Self.assertTrue(R["in_basket"], (U, V))
            Self.assertFalse(R["ok"])

    def test_latency(Self):
        Self.At(426, 232)
        Started = time.perf_counter()
        for U, V in ((426, 232), (517, 346), (612, 375), (250, 330)) * 5:
            Self.At(U, V)
        Self.assertLess((time.perf_counter() - Started) / 20 * 1000, 100.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
