import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "sim"))

from quat import dcm_body_to_inertial, dcm_inertial_to_body, from_axis_angle, multiply
from rigid_body import step_rk4

INERTIA = np.diag([0.0022, 0.0025, 0.0020])
IDENTITY_Q = np.array([1.0, 0.0, 0.0, 0.0])


def propagate(q, w, seconds, dt=0.01):

    """Run the torque-free rigid body for `seconds` and return the final state."""
    torque = np.zeros(3)
    for _ in range(int(round(seconds / dt))):
        q, w = step_rk4(q, w, torque, INERTIA, dt)
    return q, w


def angular_momentum_inertial(q, w):
    return dcm_body_to_inertial(q) @ (INERTIA @ w)


def kinetic_energy(w):
    return 0.5 * w @ (INERTIA @ w)


class TestQuaternion(unittest.TestCase):

    def test_identity_quaternion_changes_nothing(self):
        q = from_axis_angle([1, 2, 3], 0.7)
        np.testing.assert_allclose(multiply(IDENTITY_Q, q), q, atol=1e-12)

    def test_quarter_turn_about_z_moves_x_axis_to_y_axis(self):
        q = from_axis_angle([0, 0, 1], np.pi / 2)
        x_body = np.array([1.0, 0.0, 0.0])
        np.testing.assert_allclose(dcm_body_to_inertial(q) @ x_body, [0, 1, 0], atol=1e-12)

    def test_inertial_to_body_is_the_inverse(self):
        q = from_axis_angle([1, -2, 0.5], 1.1)
        product = dcm_inertial_to_body(q) @ dcm_body_to_inertial(q)
        np.testing.assert_allclose(product, np.eye(3), atol=1e-12)

    def test_rotation_matrix_is_orthonormal_with_determinant_one(self):
        r = dcm_body_to_inertial(from_axis_angle([0.3, 0.4, 0.5], 2.0))

        np.testing.assert_allclose(r.T @ r, np.eye(3), atol=1e-12)
        self.assertAlmostEqual(np.linalg.det(r), 1.0, places=12)


class TestRigidBody(unittest.TestCase):
    def test_spin_about_a_principal_axis_stays_constant(self):
        w0 = np.array([0.0, 0.0, 0.1])
        q, w = propagate(IDENTITY_Q, w0, seconds=10.0)
        np.testing.assert_allclose(w, w0, atol=1e-12)
        expected = from_axis_angle([0, 0, 1], 0.1 * 10.0)   # 1 rad about z
        np.testing.assert_allclose(q, expected, atol=1e-9)

    def test_torque_free_motion_conserves_momentum_and_energy(self):
        w0 = np.radians([4.0, -3.0, 2.0])
        q0 = from_axis_angle([1, 1, 0], 0.4)
        h0 = angular_momentum_inertial(q0, w0)

        e0 = kinetic_energy(w0)

        q, w = propagate(q0, w0, seconds=100.0)

        np.testing.assert_allclose(angular_momentum_inertial(q, w), h0, rtol=1e-6)
        self.assertAlmostEqual(kinetic_energy(w) / e0, 1.0, places=6)
        self.assertAlmostEqual(np.linalg.norm(q), 1.0, places=12)


if __name__ == "__main__":
    unittest.main()