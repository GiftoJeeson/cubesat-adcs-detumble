import numpy as np

MU_EARTH = 3.986004418e14   # Earth's gravity constant, m^3/s^2
R_EARTH = 6371e3            # mean Earth radius, m


class CircularOrbit:
    """A circular orbit around Earth, written in the inertial frame.

    The z axis points along Earth's rotation axis. Angles are given in degrees.
    """

    def __init__(self, altitude_m=500e3, inclination_deg=51.6, raan_deg=0.0, phase_deg=0.0):
        self.radius = R_EARTH + altitude_m
        self.inclination = np.radians(inclination_deg)
        self.raan = np.radians(raan_deg)
        self.phase0 = np.radians(phase_deg)
        self.mean_motion = np.sqrt(MU_EARTH / self.radius ** 3)   # rad/s
        self.period = 2.0 * np.pi / self.mean_motion              # s

    def state(self, t):
        """Position (m) and velocity (m/s) at time t seconds, inertial frame."""
        u = self.phase0 + self.mean_motion * t        # angle travelled along the orbit
        cu, su = np.cos(u), np.sin(u)
        co, so = np.cos(self.raan), np.sin(self.raan)
        ci, si = np.cos(self.inclination), np.sin(self.inclination)

        r = self.radius * np.array([
            co * cu - so * su * ci,
            so * cu + co * su * ci,
            su * si,
        ])
        v = self.radius * self.mean_motion * np.array([
            -co * su - so * cu * ci,
            -so * su + co * cu * ci,
            cu * si,
        ])
        return r, v