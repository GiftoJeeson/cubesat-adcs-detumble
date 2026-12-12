import concurrent.futures

import matplotlib.pyplot as plt

from detumble_sim import random_start, run_detumble, time_settled

SEEDS = range(8)              # eight random starting conditions
DURATION_S = 3 * 3600.0       # three simulated hours
THRESHOLD_DPS = 0.5
LIMIT_MIN = 90.0              # draft requirement ADCS-05


def run_case(seed):
    q0, w0_dps, phase_deg = random_start(seed)
    result = run_detumble(q0, w0_dps, phase_deg, duration_s=DURATION_S)
    return seed, phase_deg, result



if __name__ == "__main__":
    with concurrent.futures.ProcessPoolExecutor() as pool:
        cases = list(pool.map(run_case, SEEDS))

    print("seed  orbit phase  time below 0.5 deg/s  final rate")
    times_min = []
    fig, ax = plt.subplots(figsize=(9, 5))
    for seed, phase_deg, result in cases:
        settled_s = time_settled(result, THRESHOLD_DPS)
        if settled_s is None:
            text = "never"
            times_min.append(None)
        else:
            text = f"{settled_s / 60.0:6.1f} min"

            times_min.append(settled_s / 60.0)
        print(f"{seed:4d}  {phase_deg:8.0f} deg  {text:>18}  {result['rate_dps'][-1]:6.2f} deg/s")
        ax.semilogy(result["t"] / 60.0, result["rate_dps"], label=f"seed {seed}")0

    ax.axhline(THRESHOLD_DPS, color="black", linestyle="--")
    ax.axvline(LIMIT_MIN, color="red", linestyle="--")
    ax.set_xlabel("Time (min)")
    ax.set_ylabel("Angular rate (deg/s)")
    ax.set_title("B-dot detumbling from 5 deg/s, eight random starting conditions")
    ax.grid(True, which="both", alpha=0.4)
    ax.legend(ncol=2)
    plt.tight_layout()
    plt.savefig("docs/detumble_study.png", dpi=150)

    if all(t is not None for t in times_min):
        worst = max(times_min)

        verdict = "PASS" if worst <= LIMIT_MIN else "FAIL"
        print(f"Worst case: {worst:.1f} min (limit {LIMIT_MIN:.0f} min): {verdict}")
    else:
        print("At least one case never stayed below the threshold: FAIL")
    plt.show()