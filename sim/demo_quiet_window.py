import concurrent.futures

import matplotlib.pyplot as plt

from detumble_sim import random_start, run_detumble, time_settled

SEED = 6
DURATION_S = 3600.0


def run_variant(settle_substeps):
    q0, w0_dps, phase_deg = random_start(SEED)
    return run_detumble(q0, w0_dps, phase_deg, duration_s=DURATION_S,
                        settle_substeps=settle_substeps)



if __name__ == "__main__":
    with concurrent.futures.ProcessPoolExecutor() as pool:
        quiet, noisy = pool.map(run_variant, [1, 0])

    for name, result in (("20 ms quiet window", quiet), ("measure with coil on", noisy)):
        settled = time_settled(result)
        text = "never" if settled is None else f"{settled / 60.0:.1f} min"
        print(f"{name:22s}: below 0.5 deg/s after {text}, rate at 60 min {result['rate_dps'][-1]:.2f} deg/s")

    fig, ax = plt.subplots(figsize=(9, 4.5))
    ax.semilogy(quiet["t"] / 60.0, quiet["rate_dps"], label="coils off 20 ms before each reading")
    ax.semilogy(noisy["t"] / 60.0, noisy["rate_dps"], label="reading taken while the coil is on")
    ax.axhline(0.5, color="black", linestyle="--")
    ax.set_xlabel("Time (min)")
    ax.set_ylabel("Angular rate (deg/s)")
    ax.set_title("Why the magnetometer needs a quiet window")

    ax.grid(True, which="both", alpha=0.4)
    ax.legend()
    plt.tight_layout()
    plt.savefig("docs/quiet_window.png", dpi=150)
    plt.show()