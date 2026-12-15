"""Closed-loop detumbling with the firmware in Renode as the controller, against the Python one.

Start Renode with the firmware first (a fresh start, so the counters begin at zero).
Usage: python sim/compare_firmware_python.py [seed] [duration_s]
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from detumble_sim import random_start, run_detumble   # noqa: E402
from firmware_controller import FirmwareController    # noqa: E402

AGREE_DPS = 0.01              # largest spin-rate difference we accept, deg/s


def main():
    seed = int(sys.argv[1]) if len(sys.argv) > 1 else 0
    duration_s = float(sys.argv[2]) if len(sys.argv) > 2 else 600.0

    q0, w0_dps, phase_deg = random_start(seed)
    python_result = run_detumble(q0, w0_dps, phase_deg, duration_s=duration_s)

    controller = FirmwareController()
    firmware_result = run_detumble(q0, w0_dps, phase_deg, duration_s=duration_s, controller=controller)
    controller.close()

    difference = float(np.max(np.abs(python_result["rate_dps"] - firmware_result["rate_dps"])))
    print(f"seed {seed}, {duration_s:.0f} simulated seconds")
    print(f"Final rate: Python {python_result['rate_dps'][-1]:.3f} deg/s, "
          f"firmware {firmware_result['rate_dps'][-1]:.3f} deg/s")
    print(f"Largest difference: {difference:.4f} deg/s (limit {AGREE_DPS})")
    print(f"Firmware: overruns {controller.overruns}, max jitter {controller.max_jitter_ms} ms, "
          f"bad-data replies {controller.rejected}, stalls {controller.stalls}")
    ok = difference <= AGREE_DPS and controller.stalls == 0
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
