import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from fit_px4_response import fit_response, replay_response


class FitPx4ResponseTest(unittest.TestCase):
    def test_recovers_a_known_response_and_predicts_a_different_maneuver(self):
        time = np.arange(0.0, 25.0, .02)
        command = np.column_stack((
            .45 * np.sin(time * 1.3) + .1 * np.cos(time * 2),
            .13 * np.sin(time * 1.7) - .12,
        ))
        known = dict(pitch_tau=.32, roll_tau=.45, path_tau=.10,
                     equilibrium_attack_deg=-5., bank_attack_deg=8.)
        state = replay_response([0., -.12, -.04], command, known)
        result = fit_response(state[:850], command[:850])
        for key, value in known.items():
            self.assertAlmostEqual(result[key], value, delta=.10 if key.endswith('deg') else .025)
        held = replay_response(state[850], command[850:], result)
        self.assertLess(np.sqrt(np.mean((held - state[850:]) ** 2)), .015)


if __name__ == '__main__':
    unittest.main()
