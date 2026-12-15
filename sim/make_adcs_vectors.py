import os

import numpy as np

import adcs_link as link

OUT = os.path.join(os.path.dirname(__file__), "..", "tests", "vectors", "adcs_frames.csv")

rng = np.random.default_rng(7)
rows = []

# Sensor frames: field components around 20 uT, plus awkward values
sensor_values = [(0.0, 0.0, 0.0), (1.0, -2.0, 0.5), (2.0e-5, 1.0e-5, -1.5e-5), (-8.0e-5, 8.0e-5, 0.0)]
for _ in range(40):
    sensor_values.append(tuple(rng.normal(0.0, 3e-5, 3)))
for seq, b in zip([0, 1, 255, 256, 65535] + list(rng.integers(0, 65536, 39)), sensor_values):

    b32 = np.asarray(b, dtype=np.float32)
    frame = link.encode_sensor(int(seq), [float(x) for x in b32])
    rows.append(("S", int(seq), *[float(x) for x in b32], 0, 0, 0, frame.hex()))

# Command frames: dipole commands, status, overrun count and jitter
for k in range(40):
    m = np.asarray(rng.uniform(-0.05, 0.05, 3), dtype=np.float32)
    seq = int(rng.integers(0, 65536))
    status = int(rng.integers(0, 3))
    overruns = int(rng.integers(0, 65536))
    jitter = int(rng.integers(0, 65536))
    frame = link.encode_command(seq, [float(x) for x in m], status, overruns, jitter)
    rows.append(("C", seq, *[float(x) for x in m], status, overruns, jitter, frame.hex()))

os.makedirs(os.path.dirname(OUT), exist_ok=True)
with open(OUT, "w") as f:

    f.write("kind,seq,v1,v2,v3,status,overruns,jitter_ms,hex\n")
    for kind, seq, v1, v2, v3, status, overruns, jitter, hexframe in rows:
        f.write(f"{kind},{seq},{v1:.9g},{v2:.9g},{v3:.9g},{status},{overruns},{jitter},{hexframe}\n")

print(f"Wrote {len(rows)} frames to {os.path.normpath(OUT)}")