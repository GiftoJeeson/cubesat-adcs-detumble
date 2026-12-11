import numpy as np
import matplotlib.pyplot as plt

from magnetic_field import dipole_field
from orbit import CircularOrbit

orbit = CircularOrbit(altitude_m=500e3, inclination_deg=51.6)
ORBITS = 2
times = np.linspace(0.0, ORBITS * orbit.period, 1200)

field = np.array([dipole_field(orbit.state(t)[0]) for t in times]) * 1e6   # microtesla
strength = np.linalg.norm(field, axis=1)

print(f"Orbit period: {orbit.period / 60.0:.1f} min")
print(f"Field strength: min {strength.min():.1f} uT, max {strength.max():.1f} uT")


fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(9, 6))
for i, name in enumerate(["x", "y", "z"]):
    ax1.plot(times / 60.0, field[:, i], label=f"B_{name}")
ax1.set_ylabel("Field, inertial frame (uT)")
ax1.set_title("Simplified dipole field along a 500 km, 51.6 degree orbit")
ax1.grid(True)
ax1.legend()

ax2.plot(times / 60.0, strength, color="black")
ax2.set_ylabel("Field strength (uT)")
ax2.set_xlabel("Time (min)")
ax2.grid(True)

plt.tight_layout()
plt.savefig("docs/orbit_field.png", dpi=150)
plt.show()