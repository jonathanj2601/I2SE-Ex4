"""Boundary tests run with stdlib unittest before third-party installation."""
import math
import unittest

from racecar.models import DriveCommand, FrameStamp, SafetyState


class CommandContractTests(unittest.TestCase):
    def test_invalid_numeric_commands_are_rejected(self):
        for steering, throttle in [(math.nan, 0), (math.inf, 0), (1.01, 0),
                                   (0, -.01), (0, 1.01), (0, math.nan)]:
            with self.subTest(steering=steering, throttle=throttle):
                with self.assertRaises(ValueError):
                    DriveCommand(steering, throttle, 10, 20)

    def test_expiration_is_exclusive_and_future_command_is_not_valid(self):
        command = DriveCommand(.1, .2, 100, 200, 3)
        self.assertFalse(command.is_valid_at(99))
        self.assertTrue(command.is_valid_at(100))
        self.assertTrue(command.is_valid_at(199))
        self.assertFalse(command.is_valid_at(200))

    def test_neutral_has_no_forward_or_steering_request(self):
        command = DriveCommand.neutral(123)
        self.assertEqual((command.steering, command.throttle), (0, 0))
        self.assertTrue(command.is_valid_at(123))

    def test_invalid_lifetime_is_rejected(self):
        for created, expires in [(-1, 2), (10, 10), (11, 10)]:
            with self.assertRaises(ValueError):
                DriveCommand(0, 0, created, expires)

    def test_unknown_pts_is_valid_but_nonfinite_pts_is_not(self):
        self.assertIsNone(FrameStamp(0, None, 1).pts_s)
        self.assertEqual(FrameStamp(1, -.04, 2).pts_s, -.04)
        with self.assertRaises(ValueError):
            FrameStamp(0, math.nan, 1)

    def test_state_contract_includes_disarmed_and_latched_fault(self):
        self.assertEqual(SafetyState.DISARMED.value, "disarmed")
        self.assertEqual(SafetyState.FAULT.value, "fault")


if __name__ == "__main__":
    unittest.main()
