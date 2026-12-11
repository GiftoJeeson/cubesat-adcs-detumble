import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "sim"))

from detumble_sim import random_start, run_detumble


class TestDetumbleLoop(unittest.TestCase):
    """Short closed-loop smoke tests. The full study is in sim/detumble_study.py."""

    def test_controller_reduces_the_spin_within_five_minutes(self):
        q0, w0, phase = random_start(0)

        result = run_detumble(q0, w0, phase, duration_s=300.0)
        self.assertAlmostEqual(result["rate_dps"][0], 5.0, delta=1e-3)
        self.assertLess(result["rate_dps"][-1], 4.0)

    def test_without_control_the_spin_does_not_change(self):
        q0, w0, phase = random_start(0)
        result = run_detumble(q0, w0, phase, duration_s=300.0, gain=0.0)
        self.assertAlmostEqual(result["rate_dps"][-1], result["rate_dps"][0], delta=0.05)

    def test_random_start_is_repeatable_and_has_the_requested_spin(self):
        a = random_start(3)
        b = random_start(3)
        for x, y in zip(a, b):
            np.testing.assert_array_equal(x, y)
        self.assertAlmostEqual(float(np.linalg.norm(a[1])), 5.0, places=9)



if __name__ == "__main__":
    unittest.main()