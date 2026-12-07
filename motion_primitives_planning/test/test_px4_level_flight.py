import sys
import math
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

from geometry_msgs.msg import Point

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from px4_level_flight_test import (
    DecelerationSequence, FlightResponseTest, LevelFlightTest, StableAirspeed, response_step,
)


class LevelFlightMeasurementTest(unittest.TestCase):
    def test_reports_only_after_a_stable_full_window(self):
        window = StableAirspeed()
        for second in range(10):
            self.assertIsNone(window.add(second, 22.0, 62.3, True))
        self.assertEqual(window.add(10, 22.0, 62.3, True), (22.0, 22.0, 22.0))

    def test_rejects_acceleration_and_resets_when_no_longer_level(self):
        window = StableAirspeed()
        for second in range(11):
            self.assertIsNone(window.add(second, 19.0 + second * 0.2, 60.0, True))
        self.assertIsNone(window.add(11, 21.0, 60.0, False))
        for second in range(12, 22):
            self.assertIsNone(window.add(second, 21.0, 60.0, True))
        self.assertEqual(window.add(22, 21.0, 60.0, True), (21.0, 21.0, 21.0))

    def test_rejects_slow_altitude_drift_at_constant_airspeed(self):
        window = StableAirspeed()
        for second in range(11):
            self.assertIsNone(window.add(second, 22.0, 60.0 + second * 0.2, True))

    def test_generates_reference_without_an_external_message(self):
        node = LevelFlightTest.__new__(LevelFlightTest)
        node.offset = (0.0, 0.0, 0.0)
        node.ground_height = 0.0
        node.heading = None
        node.demo_target_speed = 15.5
        node.measuring = False
        node.last_reference_time = None
        node.height_integral = 0.0
        self.assertEqual(node.flight_reference({}, 10, Point(z=60), (0, 0, 0, 1), (20, 0, 0)),
                         (0.0, 0.0, 15.5))

    def test_measurement_uses_the_configured_throttle_limit(self):
        node = LevelFlightTest.__new__(LevelFlightTest)
        node.controller = SimpleNamespace(command=Mock(return_value=(0.0, 0.1, 0.24)),
                                          limits=SimpleNamespace(throttle_max=0.55))
        node.measuring = False
        self.assertEqual(node.flight_command((0, 0, 15.5), 0, 15.5, 0.05), (0.0, 0.1, 0.24))
        node.measuring = True
        self.assertEqual(node.flight_command((0, 0, 15.5), 0, 15.5, 0.05), (0.0, 0.1, 0.55))


class FlightResponseTestSequence(unittest.TestCase):
    def test_flight_path_steps_scale_with_airspeed_and_keep_the_trim_offset(self):
        limits = SimpleNamespace(roll_max=math.radians(35), sink_rate=2.7, climb_rate=8.0)
        ref = response_step(60.0, -0.10, 30, 12, limits)
        self.assertAlmostEqual(ref[0], math.radians(30))
        self.assertAlmostEqual(ref[1] + 0.10, math.asin(8.0 / 60.0))
        self.assertEqual(response_step(60.0, -0.10, 0, 0, limits), (0.0, -0.10, 60.0))

    def test_exercises_both_axes_and_ends_with_level_reference(self):
        program = FlightResponseTest.maneuvers
        axis_commands = [(roll, climb) for _, _, roll, climb in program]
        self.assertTrue(any(roll > 0 and climb == 0 for roll, climb in axis_commands))
        self.assertTrue(any(roll < 0 and climb == 0 for roll, climb in axis_commands))
        self.assertTrue(any(climb > 0 and roll == 0 for roll, climb in axis_commands))
        self.assertTrue(any(climb < 0 and roll == 0 for roll, climb in axis_commands))
        self.assertTrue(any(roll != 0 and climb != 0 for roll, climb in axis_commands))
        self.assertEqual(axis_commands[-1], (0, 0))
        self.assertTrue(all(duration >= 2 for _, duration, _, _ in program))
        self.assertLessEqual(max(abs(roll) for roll, _ in axis_commands), 35)
        self.assertLessEqual(max(math.sin(math.radians(climb)) * 30 for _, climb in axis_commands), 8)
        self.assertGreaterEqual(min(math.sin(math.radians(climb)) * 30 for _, climb in axis_commands), -2.7)


class DecelerationSequenceTest(unittest.TestCase):
    def test_repeats_the_step_only_after_reaching_and_holding_each_speed(self):
        sequence = DecelerationSequence(50.0, 40.0)
        self.assertEqual(sequence.target, 50.0)
        self.assertIsNone(sequence.update(0.0, True))
        self.assertIsNone(sequence.update(2.0, False))
        self.assertIsNone(sequence.update(3.0, True))
        self.assertEqual(sequence.update(6.0, True), 'decelerate')
        self.assertEqual(sequence.target, 40.0)
        self.assertIsNone(sequence.update(9.0, False))
        self.assertIsNone(sequence.update(10.0, True))
        self.assertEqual(sequence.update(13.0, True), 'recover')
        self.assertEqual(sequence.target, 50.0)
        self.assertIsNone(sequence.update(14.0, True))
        self.assertEqual(sequence.update(17.0, True), 'decelerate')
        self.assertEqual(sequence.target, 40.0)
        self.assertIsNone(sequence.update(18.0, True))
        self.assertEqual(sequence.update(21.0, True), 'complete')


if __name__ == "__main__":
    unittest.main()
