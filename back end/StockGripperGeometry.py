"""The stock SO-101 gripper's geometry, for tests that replay data recorded while the arm wore it. Tests only.

Since b6329b9 (2026-11-07) the arm wears the soft TPU gripper: CadModel.json's tool point (gripper_frame_joint) sits
2.5 cm further out and CollisionModel.json's gripper_link and moving-jaw boxes are larger. Captures, tape detections
and self-calibration sessions recorded before then were taken with the stock jaws, so a replay of them is judged
against the geometry they were recorded with: TestFixtures/StockGripperGeometry-11496b1 holds 11496b1's CadModel.json
and CollisionModel.json, byte for byte (`git show 11496b1:"back end/CadModel.json"`).

    with StockGripperGeometry.Active():      # or, in a TestCase: Self.enterContext(StockGripperGeometry.Active())
        ...                                  # CadKinematics and BasketCollision use the stock gripper here

Only the two files' contents change, in place, for the duration: CadKinematics.Model and its gripper_frame_joint
origin (the array CadKinematics.ToolOrigin is), BasketCollision.Model (CollisionWorld reads ArmBoxes when it is
built, so build worlds and controllers inside). Everything is restored on exit. Live code never imports this.
Route check workers load the live files in their own processes, so this refuses to run while they are up.
"""
from contextlib import contextmanager
import json as Json
from pathlib import Path
from unittest.mock import patch as Patch

import numpy as Np
import BasketCollision as Collision
import CadKinematics as Cad
import RouteCheckPool

Folder = Path(__file__).resolve().parent / "TestFixtures" / "StockGripperGeometry-11496b1"
StockCad = Json.loads((Folder / "CadModel.json").read_text())
StockCollision = Json.loads((Folder / "CollisionModel.json").read_text())
StockOrigins = {Joint["Name"]: Np.array(Joint["Origin"]) for Joint in StockCad["Joints"]}


@contextmanager
def Active():
    if RouteCheckPool.Running() is not None:
        raise RuntimeError("Route check workers are running with the live (soft gripper) geometry; stop them first")
    # Only the tool origin is patched into CadKinematics' derived tables: every other joint must be the live one.
    for Joint in Cad.OrderedJoints:
        if Joint["Name"] != "gripper_frame_joint" and not Np.array_equal(StockOrigins[Joint["Name"]], Cad.Origins[Joint["Name"]]):
            raise RuntimeError(f"{Joint['Name']} differs from the stock snapshot: StockGripperGeometry patches only the tool point")
    Tool = Cad.Origins["gripper_frame_joint"]
    Live = Tool.copy()
    with Patch.dict(Cad.Model, StockCad), Patch.dict(Collision.Model, StockCollision):
        Tool[...] = StockOrigins["gripper_frame_joint"]
        try:
            yield
        finally:
            Tool[...] = Live
