import numpy as np

COIL_TAU_S = 0.003   # time constant of the coil current (L/R), seconds


def coil_step(m_actual, m_cmd, dt, tau=COIL_TAU_S):
    """Let the coil dipole move toward the command for dt seconds.

    The dipole follows a first-order response. Returns the dipole at the end of
    the step and the average dipole during the step (A m^2).
    """
    decay = np.exp(-dt / tau)
    m_end = m_cmd + (m_actual - m_cmd) * decay
    m_avg = m_cmd + (m_actual - m_cmd) * (tau / dt) * (1.0 - decay)
    return m_end, m_avg



def saturate(m, m_max):
    """Limit the largest component to m_max while keeping the direction."""
    peak = np.max(np.abs(m))
    if peak > m_max:
        return m * (m_max / peak)
    return m