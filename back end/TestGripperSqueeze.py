"""A close on an object pushing the still arm a little does not stop the close (bridge_server.ReanchorSqueezeDrift,
GRIPPER_SQUEEZE_DRIFT_RAW). Fake motors only.

2026-12-04, the crushed cup (captures/2026-12-04/recording/bridge_events.jsonl): the gripper-only close sent to raw 595
(Q12 00:10:00) and 1015 (Q13 00:12:36) met the cup at about 1082-1091, the squeeze pushed shoulder_pan from 3735 to 3715
(Q12) and from 3747 to 3725 (Q13), and the route monitor stopped the close: "shoulder_pan left the checked basket route"
(allowed track 1568..1600, read 1563). Aaran: "it was literally fully wrapped around the cup like 2 times".

Run:  python TestGripperSqueeze.py
"""
import unittest

import bridge_server as Bridge
from TestSafety import MakeController


def Read(Controller, Bus, **Raw):
    for Name, Value in Raw.items():
        Bus.position[Name] = Value
    Controller.refresh()


def Close(Pan, GripFrom=1711, GripTo=1015):
    """Q13's arm (pan 3747, lift 475, elbow 2338, wrist 3866, roll 1526) with the jaws open, closing to GripTo."""
    Controller, Bus = MakeController()
    Events = []
    Controller.EventSink = Events.append
    Read(Controller, Bus, shoulder_pan=Pan, gripper=GripFrom)
    for Name in Controller.servos:
        Controller.servos[Name].target_raw = Controller.servos[Name].present_raw
    Ok, Text = Controller.move_servo("gripper", GripTo)
    assert Ok, Text
    return Controller, Bus, Events


class GripperSqueeze(unittest.TestCase):
    def test_q13_squeeze_is_reanchored_not_stopped(self):
        Controller, Bus, Events = Close(3747)
        Route = Controller.MotionRoute
        self.assertTrue(Controller.RouteGripperOnly(Route))
        # The jaws meet the cup at 1091 and the pan is pushed to 3725 (22 steps), as at 00:12:36.
        Read(Controller, Bus, shoulder_pan=3725, gripper=1091)
        Controller.CheckMotionRoute()
        self.assertIs(Controller.MotionRoute, Route, "the close carries on")
        self.assertIsNone(Controller.MotionFault)
        self.assertEqual(Controller.servos["shoulder_pan"].target_raw, 3725, "the hold re-anchors where the squeeze put it")
        self.assertEqual(Route["Path"][-1]["shoulder_pan"], 3725)

    def test_q12_numbers(self):
        Controller, Bus, _ = Close(3735, GripTo=595)
        Read(Controller, Bus, shoulder_pan=3715, gripper=1082)
        Controller.CheckMotionRoute()
        self.assertIsNotNone(Controller.MotionRoute)
        self.assertIsNone(Controller.MotionFault)

    def test_small_drift_left_alone(self):
        Controller, Bus, _ = Close(3747)
        Read(Controller, Bus, shoulder_pan=3743)
        self.assertEqual(Controller.ReanchorSqueezeDrift(Controller.MotionRoute), [])
        self.assertEqual(Controller.servos["shoulder_pan"].target_raw, 3747)

    def test_large_or_growing_drift_still_stops(self):
        Controller, Bus, _ = Close(3747)
        Read(Controller, Bus, shoulder_pan=3725, gripper=1091)
        Controller.CheckMotionRoute()
        Route = Controller.MotionRoute
        self.assertIsNotNone(Route)
        # Pushed on, 60 steps from where the close started: past GRIPPER_SQUEEZE_DRIFT_RAW, the monitor stops it.
        Read(Controller, Bus, shoulder_pan=3747 - Bridge.GRIPPER_SQUEEZE_DRIFT_RAW - 20, gripper=1080)
        self.assertEqual(Controller.ReanchorSqueezeDrift(Route), [])
        Controller.CheckMotionRoute()
        Stopped = Controller.MotionRoute is None or Controller.MotionFault is not None
        self.assertTrue(Stopped, "a drift past the squeeze limit still stops the route")

    def test_arm_motion_is_unchanged(self):
        Controller, Bus = MakeController()
        Route = {"Origin": {**{N: S.present_raw for N, S in Controller.servos.items()}},
                 "Path": [{**{N: S.present_raw for N, S in Controller.servos.items()}, "shoulder_pan": Controller.servos["shoulder_pan"].present_raw - 200}],
                 "Start": {N: S.present_raw for N, S in Controller.servos.items()}}
        self.assertFalse(Controller.RouteGripperOnly(Route), "a route that moves an arm joint is no squeeze")



class OpeningIsNoSqueeze(unittest.TestCase):
    def test_an_opening_is_checked_as_before(self):
        Controller, Bus = MakeController()
        Read(Controller, Bus, gripper=701)
        Ok, Text = Controller.move_servo("gripper", 1711)
        self.assertTrue(Ok, Text)
        self.assertFalse(Controller.RouteGripperOnly(Controller.MotionRoute))



if __name__ == "__main__":
    unittest.main()
