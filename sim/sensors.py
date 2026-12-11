import numpy as np


class Magnetometer:
    """Three-axis magnetometer with random noise and leakage from the coils."""

    def __init__(self, noise_t=30e-9, coil_coupling=2e-4, seed=1):
        self.noise_t = noise_t                # standard deviation of the noise, tesla
        self.coil_coupling = coil_coupling    # tesla seen per A m^2 of coil dipole
        self.rng = np.random.default_rng(seed)

    def read(self, b_body, coil_dipole):
        """Measured field (tesla) for a true body-frame field and the present coil dipole."""
        noise = self.rng.normal(0.0, self.noise_t, 3)
        return b_body + self.coil_coupling * coil_dipole + noise