#!/usr/bin/env python3
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from verify_px4_avoidance import SmokeFlight, segment_intersects_cylinder


class SmokeFlightTest(unittest.TestCase):
    def setUp(self):
        self.center = (0.0, 0.0, 40.0)
        self.flight = SmokeFlight(self.center, 12.0, 80.0, (140.0, 0.0, 22.0))

    def test_lateral_bypass_and_target_approach(self):
        self.flight.set_offboard(True)
        for position in ((-100, 0, 22), (-50, 0, 22), (-20, 18, 22),
                         (0, 18, 22), (20, 18, 22), (70, 0, 22)):
            self.flight.observe(position)
        self.assertIsNone(self.flight.passed)
        self.flight.observe((95, 0, 22))
        self.assertTrue(self.flight.passed)
        self.assertEqual(self.flight.crossing, (0, 18, 22))
        self.assertGreater(self.flight.minimum_clearance, 5.0)

    def test_swept_collision_between_clear_samples(self):
        self.flight.set_offboard(True)
        self.flight.observe((-20, 0, 22))
        self.flight.observe((20, 0, 22))
        self.assertFalse(self.flight.passed)
        self.assertIn("swept", self.flight.reason)

    def test_finite_cylinder_caps(self):
        check = segment_intersects_cylinder
        self.assertFalse(check((-20, 0, 82), (20, 0, 82), self.center, 12.0, 80.0))
        self.assertTrue(check((0, 0, 82), (0, 0, 78), self.center, 12.0, 80.0))
        self.assertFalse(check((-20, 0, 22), (-15, 0, 90), self.center, 12.0, 80.0))

    def test_rising_over_the_obstacle_is_not_a_lateral_bypass(self):
        self.flight.set_offboard(True)
        for position in ((-100, 0, 22), (-50, 0, 95), (1, 0, 95)):
            self.flight.observe(position)
        self.assertFalse(self.flight.passed)
        self.assertIn("lateral", self.flight.reason)

    def test_waits_for_offboard_and_fails_on_mode_loss(self):
        self.flight.observe((140, 0, 22))
        self.assertIsNone(self.flight.passed)
        self.flight.set_offboard(True)
        self.flight.observe((-100, 0, 22))
        self.flight.set_offboard(False)
        self.assertFalse(self.flight.passed)
        self.assertIn("OFFBOARD", self.flight.reason)

    def test_rejects_unobstructed_approach(self):
        self.flight.set_offboard(True)
        self.flight.observe((-100, 60, 22))
        self.assertFalse(self.flight.passed)
        self.assertIn("direct", self.flight.reason)


if __name__ == "__main__":
    unittest.main()
