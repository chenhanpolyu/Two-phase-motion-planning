import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from fit_px4_deceleration import DT, Samples, airspeed_rate, fit_speed_model, sustained_target


class FitPx4DecelerationTest(unittest.TestCase):
    def test_fits_speed_dependent_thrust_and_drag_on_a_held_out_step(self):
        known = np.array([-5.2, -2.0, -.7, 19.0, -2.0])
        time = np.arange(0, 8, DT)
        throttle = .05 + .20 * (1 + np.sin(time * 1.1))
        path = .016 * np.sin(time * .7)
        def flight(initial):
            speed = np.full_like(time, initial)
            for i in range(len(speed) - 1):
                speed[i + 1] = speed[i] + DT * airspeed_rate(speed[i], throttle[i], path[i], known)
            return Samples(time, speed, throttle, path, np.zeros_like(time), np.zeros((len(time), 2)))
        model = fit_speed_model([flight(speed) for speed in (25., 35., 45., 55.)])
        held = flight(50.)
        predicted = airspeed_rate(held.speed[:-1], held.throttle[:-1], held.path[:-1], model)
        np.testing.assert_allclose(predicted, np.diff(held.speed) / DT, atol=.03)

    def test_target_crossing_must_be_sustained(self):
        time = np.arange(0, 4, DT)
        airspeed = np.full_like(time, 49.)
        airspeed[5:8] = 40.5
        airspeed[30:] = 40.6
        self.assertEqual(sustained_target(time, airspeed, 40.), 30)
        self.assertIsNone(sustained_target(time, np.full_like(time, 41.), 40.))


if __name__ == '__main__':
    unittest.main()
