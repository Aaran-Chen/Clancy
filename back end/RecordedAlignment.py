"""The CAD alignment (the arm's zero pose) a recording was made with, for tests that replay it. Tests only.

d2bbaa3 (2026-11-10) committed CAD alignment v6, recorded on the arm: the zero pose moved by up to 67 steps (elbow,
5.9 deg) and the wrist roll's by 2062 steps (181 deg: v4 read the roll half a turn round). Its commit message already
said the geometry-pinned tests "were recorded on the older alignment ... and need re-pinning". A replay of servo steps
recorded under v4 (everything up to 2026-11-07, when v5 was taken with the soft gripper) puts the arm, its tape and its
link boxes where they were not when read through v6: the 2026-10-02 calibration's tips come out centimetres from
where they were recorded (4.3 cm, the first TestRobotReference compared), the camera gate then reads the tape as not visible, and the replays of
the camera check, the desk mask and the tape fit fail. They are judged against the alignment
they were recorded with, as StockGripperGeometry does for the gripper: TestFixtures/CadAlignment-v4-0f36327 holds
0f36327's CadAlignment.json (`git show 0f36327:"back end/CadAlignment.json"`), the one live from 2026-09-30.

    with RecordedAlignment.Active():         # or, in a TestCase: Self.enterContext(RecordedAlignment.Active())
        ...                                  # every BridgeController built here reads the arm through v4

Only controllers built inside see it (bridge_server.load_arm_geometry is patched for the duration); the module's own
controller keeps the live alignment. Live code never imports this.
"""
from contextlib import contextmanager
import copy
import json as Json
from pathlib import Path
from unittest.mock import patch as Patch

import arm_geometry
import bridge_server as Bridge

Fixtures = Path(__file__).resolve().parent / "TestFixtures"
Versions = {4: Fixtures / "CadAlignment-v4-0f36327" / "CadAlignment.json"}


def Alignment(Version: int = 4) -> dict:
    return Json.loads(Versions[Version].read_text(encoding="utf-8"))


@contextmanager
def Active(Version: int = 4):
    Pinned = Alignment(Version)
    Live = arm_geometry.load_arm_geometry

    def Load(path=arm_geometry.DEFAULT_ARM_GEOMETRY):
        Geometry = Live(path)
        if "CadAlignment" in Geometry:
            Geometry["CadAlignment"] = copy.deepcopy(Pinned)
        return Geometry
    with Patch.object(Bridge, "load_arm_geometry", Load):
        yield Pinned
