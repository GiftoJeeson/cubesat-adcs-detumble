import os

import numpy as np

from bdot_controller import BdotController
from quat import dcm_inertial_to_body, from_axis_angle

OUT = os.path.join(os.path.dirname(__file__), "..", "tests", "vectors", "bdot_vectors.csv")

rng = np.random.default_rng(42)
b_inertial = np.array([20e-6, 10e-6, -15e-6])
axis = np.array([1.0, 2.0, 0.5])
rate = np.radians(5.0)

rows = []                                  # (field in the body frame, age in seconds)



def spinning(frames, start_frame):
    for k in range(start_frame, start_frame + frames):
        q = from_axis_angle(axis, rate * 0.1 * k)
        b_body = dcm_inertial_to_body(q) @ b_inertial
        rows.append((b_body + rng.normal(0.0, 30e-9, 3), 0.0))


spinning(300, 0)                                           # normal operation
last = rows[-1][0].copy()
rows += [(last.copy(), 0.0)] * 5                           # constant field
rows += [(-last, 0.0), (-last, 0.0)]                       # sudden reversal: saturation
rows += [(last, 0.6), (last, 0.0), (last * 1.001, 0.0)]    # stale data, then good data
rows += [(np.array([1e-3, 0.0, 0.0]), 0.0),                # too strong
         (np.array([1e-9, 0.0, 0.0]), 0.0),                # too weak
         (last, 0.0), (last * 1.01, 0.0)]                  # good data again

spinning(200, 300)                                         # normal operation again

controller = BdotController()
os.makedirs(os.path.dirname(OUT), exist_ok=True)
with open(OUT, "w") as f:
    f.write("bx,by,bz,age_s,mx,my,mz\n")
    for b, age in rows:
        b32 = np.asarray(b, dtype=np.float32)              # exactly what the C code will read
        m = controller.update(b32.astype(np.float64), age)
        values = [*b32, np.float32(age), *m]
        f.write(",".join(f"{v:.9g}" for v in values) + "\n")

print(f"Wrote {len(rows)} rows to {os.path.normpath(OUT)}")