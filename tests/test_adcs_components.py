import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "sim"))

from actuators import COIL_TAU_S, coil_step, saturate
from bdot_controller import BdotController
from sensors import Magnetometer

B0 = np.array([20e-6, 10e-6, -15e-6])     # a plausible field, about 27 microtesla


class TestMagnetometer(unittest.TestCase):

    def test_without_noise_and_coil_the_reading_is_exact(self):
        mag = Magnetometer(noise_t=0.0, coil_coupling=0.0)
        np.testing.assert_allclose(mag.read(B0, np.zeros(3)), B0, atol=1e-18)

    def test_noise_has_the_requested_standard_deviation(self):
        mag = Magnetometer(noise_t=30e-9, coil_coupling=0.0, seed=7)
        errors = np.array([mag.read(B0, np.zeros(3)) - B0 for _ in range(20000)])
        self.assertAlmostEqual(errors.std() / 30e-9, 1.0, delta=0.03)
        self.assertLess(abs(errors.mean()), 2e-9)

    def test_same_seed_gives_the_same_readings(self):
        a = Magnetometer(seed=3).read(B0, np.zeros(3))
        b = Magnetometer(seed=3).read(B0, np.zeros(3))
        np.testing.assert_array_equal(a, b)

    def test_a_full_scale_coil_disturbs_the_reading_by_about_10_microtesla(self):

        mag = Magnetometer(noise_t=0.0, coil_coupling=2e-4)
        error = mag.read(B0, np.array([0.05, 0.0, 0.0])) - B0
        np.testing.assert_allclose(error, [10e-6, 0.0, 0.0], atol=1e-12)


class TestCoil(unittest.TestCase):
    def test_coil_current_dies_away_within_one_20_ms_step(self):
        m_end, m_avg = coil_step(np.array([0.05, 0.0, 0.0]), np.zeros(3), dt=0.02)
        self.assertLess(m_end[0] / 0.05, 0.005)          # less than 0.5 % left
        self.assertTrue(m_end[0] < m_avg[0] < 0.05)      # the average lies in between

    def test_coil_reaches_the_command(self):
        m_end, _ = coil_step(np.zeros(3), np.array([0.0, 0.03, 0.0]), dt=10 * COIL_TAU_S)
        np.testing.assert_allclose(m_end, [0.0, 0.03, 0.0], rtol=1e-4, atol=1e-6)

    def test_zero_stays_zero_when_nothing_is_commanded(self):

        m_end, m_avg = coil_step(np.zeros(3), np.zeros(3), dt=0.02)
        np.testing.assert_array_equal(m_end, np.zeros(3))
        np.testing.assert_array_equal(m_avg, np.zeros(3))

    def test_saturation_limits_the_peak_and_keeps_the_direction(self):
        m = np.array([0.4, -0.2, 0.1])
        limited = saturate(m, 0.05)
        self.assertAlmostEqual(np.max(np.abs(limited)), 0.05, places=12)
        np.testing.assert_allclose(limited / limited[0], m / m[0], rtol=1e-12)

    def test_saturation_leaves_small_commands_alone(self):
        m = np.array([0.01, -0.02, 0.0])
        np.testing.assert_array_equal(saturate(m, 0.05), m)


class TestBdotController(unittest.TestCase):

    def test_first_sample_gives_zero_command(self):
        controller = BdotController()
        np.testing.assert_array_equal(controller.update(B0), np.zeros(3))

    def test_constant_field_gives_zero_command(self):
        controller = BdotController()
        for _ in range(5):
            command = controller.update(B0)
        np.testing.assert_allclose(command, np.zeros(3), atol=1e-15)

    def test_command_opposes_the_change_of_the_field(self):
        controller = BdotController(gain=3e4, filter_alpha=0.3, period_s=0.1)
        controller.update(B0)
        command = controller.update(B0 + np.array([1e-7, 0.0, 0.0]))
        # raw rate 1e-6 T/s, filtered 0.3e-6 T/s, command -3e4 * 0.3e-6 = -0.009 A m^2
        np.testing.assert_allclose(command, [-0.009, 0.0, 0.0], rtol=1e-9, atol=1e-12)


    def test_command_never_exceeds_the_limit(self):
        controller = BdotController(m_max=0.05)
        controller.update(B0)
        command = controller.update(B0 + np.array([5e-6, -3e-6, 1e-6]))
        self.assertLessEqual(np.max(np.abs(command)), 0.05 + 1e-15)

    def test_implausible_field_strength_gives_zero_command(self):
        controller = BdotController()
        controller.update(B0)
        np.testing.assert_array_equal(controller.update(np.array([1e-3, 0.0, 0.0])), np.zeros(3))
        np.testing.assert_array_equal(controller.update(np.array([1e-9, 0.0, 0.0])), np.zeros(3))
        np.testing.assert_array_equal(controller.update(np.array([np.nan, 0.0, 0.0])), np.zeros(3))

    def test_stale_data_gives_zero_command(self):
        controller = BdotController()

        controller.update(B0)
        command = controller.update(B0 + np.array([1e-7, 0.0, 0.0]), age_s=0.6)
        np.testing.assert_array_equal(command, np.zeros(3))

    def test_after_bad_data_the_controller_starts_fresh(self):
        controller = BdotController()
        controller.update(B0)
        controller.update(B0, age_s=1.0)                       # stale: resets the memory
        command = controller.update(B0 + np.array([1e-7, 0.0, 0.0]))
        np.testing.assert_array_equal(command, np.zeros(3))    # counts as a first sample


if __name__ == "__main__":
    unittest.main()