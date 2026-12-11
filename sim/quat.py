import numpy as np

# Conventions used in this project
#   - A quaternion is stored as [w, x, y, z] (scalar part first).
#   - A quaternion q describes the attitude of the satellite: it rotates a
#     vector written in the BODY frame into the INERTIAL frame.
#   - Angular rate w is written in the BODY frame, in rad/s.


def normalize(q):
    """Scale a quaternion to length 1."""
    return q / np.linalg.norm(q)


def multiply(a, b):
    """Hamilton product a * b of two quaternions [w, x, y, z]."""

    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    ])


def from_axis_angle(axis, angle):
    """Quaternion for a rotation of `angle` radians about `axis`."""
    axis = np.asarray(axis, dtype=float)
    axis = axis / np.linalg.norm(axis)
    half = 0.5 * angle
    return np.array([np.cos(half), *(np.sin(half) * axis)])



def dcm_body_to_inertial(q):
    """3x3 matrix that turns a body-frame vector into an inertial-frame vector."""
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def dcm_inertial_to_body(q):
    """3x3 matrix that turns an inertial-frame vector into a body-frame vector."""
    return dcm_body_to_inertial(q).T