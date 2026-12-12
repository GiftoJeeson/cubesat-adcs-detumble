import concurrent.futures

import numpy as np

from c_controller import CBdotController
from detumble_sim import random_start, run_detumble, time_settled

SEEDS = range(8)
DURATION_S = 5400.0           # 90 simulated minutes
AGREE_DPS = 0.01              # largest spin-rate difference we accept, deg/s


def run_pair(seed):
    q0, w0_dps, phase_deg = random_start(seed)
    python_result = run_detumble(q0, w0_dps, phase_deg, duration_s=DURATION_S)
    c_controller = CBdotController()

    c_result = run_detumble(q0, w0_dps, phase_deg, duration_s=DURATION_S, controller=c_controller)
    c_controller.close()
    return seed, python_result, c_result, c_controller.rejected


def minutes(value):
    return "never" if value is None else f"{value / 60.0:.1f}"


if __name__ == "__main__":
    with concurrent.futures.ProcessPoolExecutor() as pool:
        pairs = list(pool.map(run_pair, SEEDS))

    print("seed  python (min)  C (min)  largest difference  rejected samples")
    worst = 0.0
    for seed, python_result, c_result, rejected in pairs:

        difference = float(np.max(np.abs(python_result["rate_dps"] - c_result["rate_dps"])))
        worst = max(worst, difference)
        print(f"{seed:4d}  {minutes(time_settled(python_result)):>12}  {minutes(time_settled(c_result)):>7}"
              f"  {difference:12.4f} deg/s  {rejected:10d}")

    verdict = "PASS" if worst <= AGREE_DPS else "FAIL"
    print(f"Largest difference over all cases: {worst:.4f} deg/s (limit {AGREE_DPS}): {verdict}")