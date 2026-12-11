import numpy as np

MU0_OVER_4PI = 1e-7                              # T m / A
EARTH_DIPOLE = np.array([0.0, 0.0, -7.94e22])    # A m^2, simplified: along the rotation axis, pointing south


def dipole_field(r, dipole=EARTH_DIPOLE):
    """Magnetic field (tesla) of a point dipole at position r (metres), inertial frame."""
    distance = np.linalg.norm(r)
    r_hat = r / distance
    return MU0_OVER_4PI * (3.0 * np.dot(dipole, r_hat) * r_hat - dipole) / distance ** 3