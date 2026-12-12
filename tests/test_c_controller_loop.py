import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "sim"))

from c_controller import CBdotController
from detumble_sim import random_start, run_detumble

EXE = os.path.join("sim", "bdot_host.exe")


@unittest.skipUnless(os.path.exists(EXE), "build sim/bdot_host.exe first")
class TestCControllerInTheLoop(unittest.TestCase):

    def test_c_controller_gives_the_same_spin_history_as_python(self):
        q0, w0, phase = random_start(6)
        python_result = run_detumble(q0, w0, phase, duration_s=300.0)

        controller = CBdotController()
        try:
            c_result = run_detumble(q0, w0, phase, duration_s=300.0, controller=controller)
        finally:
            controller.close()

        difference = np.max(np.abs(python_result["rate_dps"] - c_result["rate_dps"]))
        self.assertLess(difference, 0.01)
        self.assertEqual(controller.rejected, 0)


if __name__ == "__main__":

    unittest.main()