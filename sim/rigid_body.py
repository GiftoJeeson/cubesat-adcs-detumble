import numpy as np

from quat import multiply, normalize


def derivative(q, w, torque, inertia, inertia_inv):
    """Rate of change of the attitude quaternion and the angular rate.

    q        attitude quaternion [w, x, y, z]
    w        angular rate in the body frame, rad/s
    torque   external torque in the body frame, N m
    inertia  3x3 inertia matrix, kg m^2
    """
    q_dot = 0.5 * multiply(q, np.array([0.0, w[0], w[1], w[2]]))
    w_dot = inertia_inv @ (torque - np.cross(w, inertia @ w))
    return q_dot, w_dot



def step_rk4(q, w, torque, inertia, dt, inertia_inv=None):
    """Advance the state by dt seconds with a 4th-order Runge-Kutta step.

    The torque is held constant during the step.
    """
    if inertia_inv is None:
        inertia_inv = np.linalg.inv(inertia)

    k1q, k1w = derivative(q, w, torque, inertia, inertia_inv)
    k2q, k2w = derivative(q + 0.5 * dt * k1q, w + 0.5 * dt * k1w, torque, inertia, inertia_inv)
    k3q, k3w = derivative(q + 0.5 * dt * k2q, w + 0.5 * dt * k2w, torque, inertia, inertia_inv)
    k4q, k4w = derivative(q + dt * k3q, w + dt * k3w, torque, inertia, inertia_inv)

    q_new = q + dt / 6.0 * (k1q + 2 * k2q + 2 * k3q + k4q)
    w_new = w + dt / 6.0 * (k1w + 2 * k2w + 2 * k3w + k4w)

    return normalize(q_new), w_new