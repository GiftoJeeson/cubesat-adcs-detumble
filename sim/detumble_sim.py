import numpy as np

from actuators import coil_step
from bdot_controller import BdotController
from magnetic_field import dipole_field
from orbit import CircularOrbit
from quat import dcm_inertial_to_body, normalize
from rigid_body import step_rk4
from sensors import Magnetometer

INERTIA = np.diag([0.0022, 0.0025, 0.0020])    # kg m^2, illustrative 1U-like values
INERTIA_INV = np.linalg.inv(INERTIA)
FRAME_S = 0.1                                   # control period
SUBSTEP_S = 0.02                                # physics step (5 per frame)
SUBSTEPS = int(round(FRAME_S / SUBSTEP_S))


def random_start(seed, spin_dps=5.0):
    """A repeatable random starting condition: attitude, spin vector and orbit phase."""
    rng = np.random.default_rng(seed)
    axis = rng.normal(size=3)
    axis = axis / np.linalg.norm(axis)
    q0 = normalize(rng.normal(size=4))
    phase_deg = rng.uniform(0.0, 360.0)
    return q0, spin_dps * axis, phase_deg


def run_detumble(q0, w0_dps, phase_deg=0.0, duration_s=1800.0, settle_substeps=1,
                 gain=3e4, seed=1, log_every_s=10.0, controller=None):
    """Closed-loop detumbling simulation. Returns a dictionary of logged arrays.

    settle_substeps is how many 20 ms steps at the start of each frame the coils
    stay off before the magnetometer is read (0 = read while the coil is still on).
    """
    orbit = CircularOrbit(altitude_m=500e3, inclination_deg=51.6, phase_deg=phase_deg)
    magnetometer = Magnetometer(seed=seed)
    if controller is None:
        controller = BdotController(gain=gain)

    q = np.array(q0, dtype=float)
    w = np.radians(np.array(w0_dps, dtype=float))
    m_cmd = np.zeros(3)
    m_actual = np.zeros(3)

    t = 0.0
    log_t, log_rate = [], []
    next_log = 0.0

    for _ in range(int(round(duration_s / FRAME_S))):
        b_inertial = dipole_field(orbit.state(t)[0])      # held constant within a frame

        for k in range(SUBSTEPS):
            b_body = dcm_inertial_to_body(q) @ b_inertial

            if k == 0 and settle_substeps > 0:
                m_cmd = np.zeros(3)                        # quiet window: coils off
            if k == settle_substeps:                       # end of the quiet window: measure
                m_cmd = controller.update(magnetometer.read(b_body, m_actual))

            m_actual, m_avg = coil_step(m_actual, m_cmd, SUBSTEP_S)
            torque = np.cross(m_avg, b_body)
            q, w = step_rk4(q, w, torque, INERTIA, SUBSTEP_S, INERTIA_INV)

            if t >= next_log:
                log_t.append(t)
                log_rate.append(np.degrees(np.linalg.norm(w)))
                next_log += log_every_s
            t += SUBSTEP_S

    return {"t": np.array(log_t), "rate_dps": np.array(log_rate)}


def time_below(result, threshold_dps=0.5):
    """First logged time (s) at which the rate is below the threshold, or None."""
    below = np.where(result["rate_dps"] < threshold_dps)[0]
    return float(result["t"][below[0]]) if below.size else None


def time_settled(result, threshold_dps=0.5):
    """Time (s) after which the rate stays below the threshold until the end, or None."""
    above = np.where(result["rate_dps"] >= threshold_dps)[0]
    if above.size == 0:
        return float(result["t"][0])
    last = above[-1]
    if last + 1 >= result["t"].size:
        return None
    return float(result["t"][last + 1])