"""Hardware-in-the-loop vs in-process: the same 2 m position step flown by the C controller
inside the simulator and by the firmware on the emulated STM32 over the bridge.

Usage:
  scripts/run_hil.sh -- --steps 6000 --start-x -2 --log hil_step.csv
  build/rel/sim/qsim_track cascaded step sim_step.csv
  python3 scripts/plot_hil_step.py hil_step.csv sim_step.csv out.png
"""
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def main():
    hil_path, sim_path = sys.argv[1], sys.argv[2]
    out = sys.argv[3] if len(sys.argv) > 3 else "hil_vs_sim_step.png"
    h = np.genfromtxt(hil_path, delimiter=",", names=True)
    s = np.genfromtxt(sim_path, delimiter=",", names=True)
    hx = h["x"] + 2.0  # HIL starts 2 m short of the firmware's hold point: the same step

    fig, ax = plt.subplots(1, 3, figsize=(16, 4.6))
    ax[0].plot(s["t"], s["x"], lw=3, alpha=0.45, color="C0", label="C controller in the simulator")
    ax[0].plot(h["t"], hx, "--", lw=1.6, color="C3", label="firmware on emulated STM32 (HIL)")
    ax[0].axhline(2, color="k", ls=":", lw=1)
    ax[0].set_title("2 m position step: x")
    ax[0].set_ylabel("x [m]")
    ax[1].plot(s["t"], s["pitch"], lw=3, alpha=0.45, color="C0", label="simulator")
    ax[1].plot(h["t"], h["pitch"], "--", lw=1.6, color="C3", label="HIL firmware")
    ax[1].set_title("pitch: tilting to accelerate, then to brake")
    ax[1].set_ylabel("pitch [deg]")
    for i, c in enumerate(["C0", "C1", "C2", "C4"]):
        ax[2].plot(h["t"], h[f"w{i}"], lw=1.1, color=c, label=f"rotor {i}")
    ax[2].set_title("rotor speed commands from the firmware (HIL)")
    ax[2].set_ylabel("rad/s")
    for a in ax:
        a.set_xlabel("t [s]")
        a.grid(alpha=0.3)
        a.legend(fontsize=8)
        a.set_xlim(0, min(h["t"].max(), s["t"].max()))

    m = s["t"] <= h["t"].max()
    d = np.abs(np.interp(s["t"][m], h["t"], hx) - s["x"][m])
    fig.suptitle("Same flight, two ways: in-process C controller vs the firmware in Renode over the bridge "
                 f"(max difference in x: {100 * d.max():.1f} cm, RMS {100 * np.sqrt(np.mean(d**2)):.1f} cm)")
    fig.tight_layout()
    fig.savefig(out, dpi=105)
    print(f"wrote {out}: max |x_hil - x_sim| {100 * d.max():.2f} cm, rms {100 * np.sqrt(np.mean(d**2)):.2f} cm")


if __name__ == "__main__":
    main()
