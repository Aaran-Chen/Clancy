"""The joint-limits file on this machine (gui_limits.json) is sane against the CAD alignment (CadAlignment.json): checked on
whichever files are there, the live machine's own included. Offline, no hardware.

Every joint's slider arc must hold its zero pose and reach no more than 180 deg from it either way: its excluded window
holds the joint's URDF 180 deg (zero + 2048 steps). Then:
- its joint angles run inside -180..180 and contain 0, so an angle normalised to -180..180 is placed where it means, not
  clamped at an arc end (an angle "given the other way round");
- hand guiding reads the arc as one interval and may start (HandGuideReady refuses an arc across the URDF's 180 deg).

2026-11-17: CAD alignment v6 (2026-11-10) put the wrist roll's zero (raw 526) inside the committed excluded window
(375..570), its angles ran -346.7..-4.0 and hand guiding refused; the live machine's gui_limits.json already had the window
moved opposite the zero (2446..2616: angles -168.8..+176.3), not yet committed. This fails on the committed file until it is.

Run:  python TestLiveJointLimits.py
"""
import os
import unittest

os.environ.setdefault("SO101_DEPTH_CAMERA", "0")
os.environ.setdefault("SO101_RECORDER", "0")

import bridge_server as Bridge  # noqa: E402
import HandGuide  # noqa: E402

Names = Bridge.MOTOR_NAMES
Resolution = Bridge.RESOLUTION


def AngleRange(Controller, Name):
    """The joint's angles at its arc's two ends, low first."""
    Servo = Controller.servos[Name]
    return tuple(sorted(Controller._ik_angle_from_track(Servo, Track) for Track in (0, Controller._arc_span(Servo))))


def HalfTurnExcluded(Controller, Name):
    """Whether the joint's URDF 180 deg (its zero + 2048) lies in its excluded window, and its zero on its arc."""
    Servo, Zero = Controller.servos[Name], Controller._ik_zero_raw(Name)
    return Controller._contains_raw(Servo, Zero) and not Controller._contains_raw(Servo, (Zero + Resolution // 2) % Resolution)


def HandGuideReads(Controller, Name):
    """Whether hand guiding reads the joint's whole arc inside its one interval (HandGuideLimits), as HandGuideReady asks."""
    Reference = Controller.HandGuideReferenceRaw()
    Low, High = Controller.HandGuideLimits(Reference)[Name]
    Servo = Controller.servos[Name]
    Step = -1 if Servo.arc_inverted else 1
    for Along in range(0, Controller._arc_span(Servo) + 1, 7):
        Raw = (Servo.range_min + Step * Along) % Resolution
        Mine = ((Raw - Reference[Name] + 2048) % Resolution - 2048) * HandGuide.STEP_RAD
        if not Low - 0.01 <= Mine <= High + 0.01:
            return False
    return True


class LiveLimitTests(unittest.TestCase):
    def setUp(Self):
        Self.Controller = Bridge.BridgeController()  # this machine's gui_limits.json and CadAlignment.json

    def TestEveryJointsArcHoldsItsZeroAndStaysWithinAHalfTurn(Self):
        Bad = {}
        for Name in Names:
            Low, High = AngleRange(Self.Controller, Name)
            if not (HalfTurnExcluded(Self.Controller, Name) and -180.0 <= Low <= 0.0 <= High <= 180.0):
                Servo = Self.Controller.servos[Name]
                Bad[Name] = (f"slider {Servo.range_min}..{Servo.range_max}{' inverted' if Servo.arc_inverted else ''}, zero "
                             f"{Self.Controller._ik_zero_raw(Name)}: angles {Low:.1f}..{High:.1f} deg")
        Self.assertEqual(Bad, {}, "move each window opposite its joint's zero (gui_limits.json), or record the zero again")

    def TestAnglesWithinTheArcComeBackAsThemselves(Self):
        for Name in Names:
            Servo = Self.Controller.servos[Name]
            Low, High = AngleRange(Self.Controller, Name)
            for Degrees in range(-180, 180, 3):
                if not Low + 0.2 <= Degrees <= High - 0.2:
                    continue
                Raw = Self.Controller._ik_raw_from_angle(Servo, Degrees)
                Self.assertAlmostEqual(Self.Controller._ik_angle_from_raw(Servo, Raw), Degrees, delta=0.1,
                                       msg=f"{Name} {Degrees} deg went to raw {Raw}")

    def TestHandGuidingReadsEveryArc(Self):
        Self.assertEqual([Name for Name in Names if not HandGuideReads(Self.Controller, Name)], [])


class RuleTests(unittest.TestCase):
    """The rule itself, on windows set here (the files do not decide): hand guiding reads an arc exactly when the joint's
    half turn is in its excluded window."""

    def TestHandGuidingReadsAnArcExactlyWhenItsHalfTurnIsExcluded(Self):
        Controller = Bridge.BridgeController()
        Zero, Servo = Controller._ik_zero_raw("wrist_roll"), Controller.servos["wrist_roll"]
        for Centre in range(0, Resolution, 128):  # a 197-step window anywhere round the turn, either way round
            for Inverted in (True, False):
                Low, High = (Zero + Centre - 99) % Resolution, (Zero + Centre + 99) % Resolution
                Servo.range_min, Servo.range_max, Servo.arc_inverted = (Low, High, True) if Inverted else (High, Low, False)
                with Self.subTest(centre=Centre, inverted=Inverted):
                    Self.assertEqual(HandGuideReads(Controller, "wrist_roll"), HalfTurnExcluded(Controller, "wrist_roll"))
        # The two windows of 2026-11-17 against alignment v6's zero (526): the committed one, and the live machine's.
        for (Low, High), Reads in (((374, 571), False), ((2446, 2616), True)):
            Servo.range_min, Servo.range_max, Servo.arc_inverted = Low, High, True
            Controller.arm_geometry["CadAlignment"]["ReferenceRaw"]["wrist_roll"] = 526
            Self.assertEqual((HandGuideReads(Controller, "wrist_roll"), HalfTurnExcluded(Controller, "wrist_roll")), (Reads, Reads))


Cases = (LiveLimitTests, RuleTests)


def load_tests(Loader, Tests, Pattern):
    Prefixed = unittest.TestLoader()
    Prefixed.testMethodPrefix = "Test"
    return unittest.TestSuite(Prefixed.loadTestsFromTestCase(Case) for Case in Cases)


if __name__ == "__main__":
    Loader = unittest.TestLoader()
    Loader.testMethodPrefix = "Test"
    Result = unittest.TextTestRunner(verbosity=2).run(unittest.TestSuite(Loader.loadTestsFromTestCase(Case) for Case in Cases))
    raise SystemExit(not Result.wasSuccessful())
