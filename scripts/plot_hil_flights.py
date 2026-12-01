"""Hardware-in-the-loop flight suite: each scenario flown by the firmware on the emulated
STM32 (over the bridge, with the emulated sensors fed) against its in-process twin.

Usage: python3 scripts/plot_hil_flights.py LOG_DIR [out.png]
  LOG_DIR holds hover_noisy.csv, step_2m.csv and gust.csv (scripts/hil_suite.sh writes them).
"""
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HOLD = np.array([0.0, 0.0, 10.0])


def main():
    d = Path(sys.argv[1])
    out = sys.argv[2] if len(sys.argv) > 2 else str(d / "hil_flights.png")
    fig, ax = plt.subplots(2, 3, figsize=(16, 8))
    twin_style = dict(lw=3, alpha=0.4, color="C0", label="C controller in the simulator")
    hil_style = dict(ls="--", lw=1.5, color="C3", label="firmware on emulated STM32")

    h = np.genfromtxt(d / "step_2m.csv", delimiter=",", names=True)
    ax[0, 0].plot(h["t"], h["twin_x"] + 2, **twin_style)
    ax[0, 0].plot(h["t"], h["x"] + 2, **hil_style)
    ax[0, 0].axhline(2, color="k", ls=":", lw=1)
    ax[0, 0].set(title="step_2m: position x", ylabel="x [m] (from the start)")
    ax[1, 0].plot(h["t"], h["twin_pitch"], **twin_style)
    ax[1, 0].plot(h["t"], h["pitch"], **hil_style)
    ax[1, 0].set(title="step_2m: pitch", ylabel="pitch [deg]")

    g = np.genfromtxt(d / "gust.csv", delimiter=",", names=True)
    ax[0, 1].plot(g["t"], 100 * g["twin_y"], **twin_style)
    ax[0, 1].plot(g["t"], 100 * g["y"], **hil_style)
    w = ax[0, 1].twinx()
    w.fill_between(g["t"], g["wind_y"], color="0.5", alpha=0.15, lw=0)
    w.set_ylabel("side wind [m/s] (shaded)", color="0.4")
    ax[0, 1].set(title="gust: 6 m/s 1-cosine side gust", ylabel="y [cm]")
    ax[0, 1].set_zorder(w.get_zorder() + 1)
    ax[0, 1].patch.set_visible(False)
    ax[1, 1].plot(g["t"], 100 * np.abs(g["y"] - g["twin_y"]), color="C3", lw=1.2)
    ax[1, 1].set(title="gust: firmware vs in-process difference", ylabel="|y_hil - y_twin| [cm]")

    n = np.genfromtxt(d / "hover_noisy.csv", delimiter=",", names=True)
    for name, col in (("x", "C0"), ("y", "C1"), ("z", "C2")):
        off = HOLD["xyz".index(name)]
        ax[0, 2].plot(n["t"], 1000 * (n[name] - off), color=col, lw=1, label=f"{name} (firmware)")
    ax[0, 2].set(title="hover_noisy: full sensor noise, firmware", ylabel="position error [mm]")
    ax[1, 2].plot(n["t"], n["roll"], lw=1, label="roll (firmware)")
    ax[1, 2].plot(n["t"], n["pitch"], lw=1, label="pitch (firmware)")
    ax[1, 2].set(title="hover_noisy: attitude", ylabel="[deg]")

    for a in ax.flat:
        a.set_xlabel("t [s]")
        a.grid(alpha=0.3)
        if a.get_legend_handles_labels()[0]:
            a.legend(fontsize=8)
    fig.suptitle("Hardware-in-the-loop flights: the firmware (emulated STM32, real SPI/I2C drivers) "
                 "against the same C controller in the simulator")
    fig.tight_layout()
    fig.savefig(out, dpi=100)
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
