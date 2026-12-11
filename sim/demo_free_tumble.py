import numpy as np
import matplotlib.pyplot as plt

from quat import dcm_body_to_inertial, from_axis_angle
from rigid_body import step_rk4

INERTIA = np.diag([0.0022, 0.0025, 0.0020])   # kg m^2, illustrative 1U-like values
DT = 0.01                                      # s
DURATION = 300.0                               # s

q = from_axis_angle([1, 1, 0], 0.4)
w = np.radians([4.0, -3.0, 2.0])               # initial spin, rad/s
torque = np.zeros(3)

times, rates = [], []
momentum_drift, energy_drift = [], []

h0 = dcm_body_to_inertial(q) @ (INERTIA @ w)
e0 = 0.5 * w @ (INERTIA @ w)

steps = int(round(DURATION / DT))
for k in range(steps + 1):
    if k % 10 == 0:                            # store one point every 0.1 s
        times.append(k * DT)
        rates.append(np.degrees(w))
        h = dcm_body_to_inertial(q) @ (INERTIA @ w)
        momentum_drift.append(np.linalg.norm(h - h0) / np.linalg.norm(h0))
        energy_drift.append(abs(0.5 * w @ (INERTIA @ w) - e0) / e0)
    q, w = step_rk4(q, w, torque, INERTIA, DT)

rates = np.array(rates)
print(f"Largest relative change in angular momentum: {max(momentum_drift):.2e}")
print(f"Largest relative change in kinetic energy:   {max(energy_drift):.2e}")


fig, ax = plt.subplots(figsize=(9, 4))
for i, name in enumerate(["x", "y", "z"]):
    ax.plot(times, rates[:, i], label=f"w_{name}")
ax.set_xlabel("Time (s)")
ax.set_ylabel("Angular rate in body frame (deg/s)")
ax.set_title("Torque-free tumbling of an asymmetric satellite")
ax.grid(True)
ax.legend()
plt.tight_layout()
plt.savefig("docs/free_tumble.png", dpi=150)
plt.show()