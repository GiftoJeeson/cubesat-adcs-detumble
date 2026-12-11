import numpy as np

from actuators import saturate

B_MIN_T = 10e-6      # smallest field strength we accept as plausible, tesla
B_MAX_T = 80e-6      # largest field strength we accept as plausible, tesla
MAX_AGE_S = 0.5      # oldest magnetometer data we accept, seconds


class BdotController:
    """B-dot detumbling: command a dipole opposite to the rate of change of the field."""

    def __init__(self, gain=3e4, filter_alpha=0.3, period_s=0.1, m_max=0.05):
        self.gain = gain                    # A m^2 per (T/s)
        self.alpha = filter_alpha           # 1 = no filtering, smaller = more filtering
        self.period_s = period_s            # time between magnetometer samples

        self.m_max = m_max                  # largest dipole per axis, A m^2
        self.reset()

    def reset(self):
        self.prev_b = None
        self.bdot_filtered = np.zeros(3)

    def update(self, b_meas, age_s=0.0):
        """Return the dipole command (A m^2, body frame) for this frame."""
        strength = np.linalg.norm(b_meas)
        if age_s > MAX_AGE_S or not (B_MIN_T <= strength <= B_MAX_T):
            self.reset()
            return np.zeros(3)

        if self.prev_b is None:
            self.prev_b = b_meas.copy()

            return np.zeros(3)

        bdot = (b_meas - self.prev_b) / self.period_s
        self.prev_b = b_meas.copy()
        self.bdot_filtered = self.alpha * bdot + (1.0 - self.alpha) * self.bdot_filtered
        return saturate(-self.gain * self.bdot_filtered, self.m_max)