import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "sim"))

from magnetic_field import dipole_field
from orbit import MU_EARTH, R_EARTH, CircularOrbit


class TestOrbit(unittest.TestCase):
    def test_period_at_400_km_is_about_92_minutes(self):
        orbit = CircularOrbit(altitude_m=400e3)
        self.assertTrue(92.0 < orbit.period / 60.0 < 93.0)


    def test_radius_and_speed_stay_constant(self):
        orbit = CircularOrbit(altitude_m=500e3, inclination_deg=51.6, raan_deg=40.0, phase_deg=10.0)
        expected_speed = np.sqrt(MU_EARTH / orbit.radius)
        for t in np.linspace(0.0, orbit.period, 25):
            r, v = orbit.state(t)
            self.assertAlmostEqual(np.linalg.norm(r), orbit.radius, delta=1e-3)
            self.assertAlmostEqual(np.linalg.norm(v), expected_speed, delta=1e-6)

    def test_velocity_is_perpendicular_to_position(self):
        orbit = CircularOrbit(raan_deg=25.0)
        for t in np.linspace(0.0, orbit.period, 25):
            r, v = orbit.state(t)
            self.assertAlmostEqual(np.dot(r, v) / (np.linalg.norm(r) * np.linalg.norm(v)), 0.0, places=12)

    def test_orbit_closes_after_one_period(self):

        orbit = CircularOrbit(raan_deg=70.0, phase_deg=33.0)
        r0, _ = orbit.state(0.0)
        r1, _ = orbit.state(orbit.period)
        np.testing.assert_allclose(r0, r1, atol=1e-3)

    def test_highest_point_reaches_radius_times_sin_inclination(self):
        orbit = CircularOrbit(inclination_deg=51.6)
        r, _ = orbit.state(orbit.period / 4.0)
        self.assertAlmostEqual(r[2], orbit.radius * np.sin(np.radians(51.6)), delta=1e-3)

    def test_velocity_matches_the_slope_of_the_position(self):
        orbit = CircularOrbit(raan_deg=15.0, phase_deg=5.0)
        t, h = 1234.5, 0.01
        r_plus, _ = orbit.state(t + h)
        r_minus, _ = orbit.state(t - h)
        _, v = orbit.state(t)

        np.testing.assert_allclose((r_plus - r_minus) / (2 * h), v, rtol=1e-6)


class TestMagneticField(unittest.TestCase):
    def test_equator_field_at_earth_surface_is_about_31_microtesla(self):
        b = dipole_field(np.array([R_EARTH, 0.0, 0.0]))
        self.assertTrue(30e-6 < np.linalg.norm(b) < 32e-6)

    def test_field_points_north_at_the_equator(self):
        b = dipole_field(np.array([R_EARTH + 500e3, 0.0, 0.0]))
        self.assertGreater(b[2], 0.0)
        self.assertAlmostEqual(b[0], 0.0, places=15)

    def test_field_at_the_pole_is_twice_the_equator_field(self):
        r = R_EARTH + 500e3
        equator = np.linalg.norm(dipole_field(np.array([r, 0.0, 0.0])))

        pole = np.linalg.norm(dipole_field(np.array([0.0, 0.0, r])))
        self.assertAlmostEqual(pole / equator, 2.0, places=9)

    def test_field_falls_with_the_cube_of_the_distance(self):
        r1 = np.array([7000e3, 1000e3, 2000e3])
        b1 = np.linalg.norm(dipole_field(r1))
        b2 = np.linalg.norm(dipole_field(2.0 * r1))
        self.assertAlmostEqual(b1 / b2, 8.0, places=9)

    def test_field_strength_along_a_51_6_degree_orbit_stays_in_range(self):
        orbit = CircularOrbit(altitude_m=500e3, inclination_deg=51.6)
        strengths = [np.linalg.norm(dipole_field(orbit.state(t)[0]))
                     for t in np.linspace(0.0, orbit.period, 400)]
        self.assertTrue(23e-6 < min(strengths) < 26e-6)
        self.assertTrue(40e-6 < max(strengths) < 43e-6)



if __name__ == "__main__":
    unittest.main()