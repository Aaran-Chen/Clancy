"""The gripper's load reading (bridge_server.SampleGripperLoad), a hint for the model whether the jaws hold something
(Aaran 2026-12-04: "use pressure sensing on the gripper ... it should be a strong suggestion to the AI"). Fake motors only.

Run:  python TestGripperLoad.py
"""
import unittest

import bridge_server as Bridge
from TestSafety import MakeController


class GripperLoad(unittest.TestCase):
    def test_reads_magnitude_in_percent_about_four_times_a_second(self):
        Controller, Bus = MakeController()
        Bus.registers[("Present_Load", "gripper")] = 1024 + 380  # 38.0%, closing direction (sign bit)
        Controller.GripperLoadAt = 0.0
        Controller.SampleGripperLoad()
        self.assertEqual(Controller.GripperLoad["percent"], 38.0)
        self.assertEqual(Controller.GripperLoad["raw"], 1404)
        # Read again only after GRIPPER_LOAD_EVERY_S.
        Bus.registers[("Present_Load", "gripper")] = 60
        Controller.SampleGripperLoad()
        self.assertEqual(Controller.GripperLoad["percent"], 38.0)
        Controller.GripperLoadAt -= Bridge.GRIPPER_LOAD_EVERY_S
        Controller.SampleGripperLoad()
        self.assertEqual(Controller.GripperLoad["percent"], 6.0)

    def test_out_of_range_is_skipped_and_state_reports_it(self):
        Controller, Bus = MakeController()
        Bus.registers[("Present_Load", "gripper")] = 120
        Controller.GripperLoadAt = 0.0
        Controller.SampleGripperLoad()
        Bus.registers[("Present_Load", "gripper")] = 1023 + 2048
        Controller.GripperLoadAt = 0.0
        Controller.SampleGripperLoad()
        self.assertEqual(Controller.GripperLoad["percent"], 12.0)
        self.assertEqual(Controller.state_snapshot()["gripper_load"]["percent"], 12.0)

    def test_no_reading_without_torque(self):
        Controller, Bus = MakeController()
        Controller.torque_enabled = False
        Controller.GripperLoad, Controller.GripperLoadAt = None, 0.0
        Controller.SampleGripperLoad()
        self.assertIsNone(Controller.GripperLoad)


if __name__ == "__main__":
    unittest.main()
