"""Full error-state EKF (IMU + GPS + barometer + magnetometer), Monte Carlo over sensor
realizations: error against the filter's own sigma, bias convergence, and NEES, with the
ablation that treats the GPS / barometer drifts as white noise.

Usage: python3 scripts/plot_ekf_run.py MODELLED.csv WHITE.csv [out.png]
  MODELLED.csv: qsim_ekf_run --runs 100 --csv MODELLED.csv
  WHITE.csv:    qsim_ekf_run --runs 100 --white-drifts --csv WHITE.csv
"""
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"
INK, MUTED, GRID = "#191919", "#666666", "#e6e6e6"


def style(ax, title, ylabel):
    ax.set_title(title, loc="left", fontsize=11, color=INK)
    ax.set_xlabel("time [s]", color=MUTED)
    ax.set_ylabel(ylabel, color=MUTED)
    ax.grid(True, color=GRID, lw=0.8)
    ax.tick_params(colors=MUTED)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color("#bbbbbb")


def pair(ax, t, d, key, col, name, scale=1.0):
    ax.plot(t, d[f"{key}_rms"] * scale, color=col, lw=2, label=f"{name}: actual (RMS of 100 runs)")
    ax.plot(t, d[f"{key}_sigma"] * scale, color=col, lw=2, ls="--", label=f"{name}: filter's sigma")


def main():
    d = np.genfromtxt(sys.argv[1], delimiter=",", names=True)
    w = np.genfromtxt(sys.argv[2], delimiter=",", names=True)
    out = sys.argv[3] if len(sys.argv) > 3 else "ekf_run.png"
    t, deg = d["t"], 180 / np.pi
    fig, ax = plt.subplots(2, 2, figsize=(13, 8.5))

    a = ax[0, 0]
    pair(a, t, d, "pos_h", BLUE, "horizontal")
    pair(a, t, d, "pos_v", ORANGE, "vertical")
    a.plot(w["t"], w["pos_h_sigma"], color=MUTED, lw=1.2, ls=":", label="horizontal sigma, drifts as white noise")
    a.set_ylim(0, 1.3)
    style(a, "Position: limited by the GPS's slow drift, and the filter knows it", "position error [m]")
    a.legend(fontsize=8, frameon=False, loc="upper right", ncol=1)

    a = ax[0, 1]
    pair(a, t, d, "tilt", BLUE, "tilt", deg)
    pair(a, t, d, "yaw", ORANGE, "yaw", deg)
    a.set_yscale("log")
    style(a, "Attitude (figure-8)", "attitude error [deg]")
    a.legend(fontsize=8, frameon=False, loc="upper right")

    a = ax[1, 0]
    pair(a, t, d, "bg", BLUE, "gyro bias", deg)
    a.set_yscale("log")
    a.set_yticks([0.01, 0.02, 0.05, 0.1, 0.2, 0.5])
    a.set_yticklabels(["0.01", "0.02", "0.05", "0.1", "0.2", "0.5"])
    a.minorticks_off()
    style(a, "Gyro bias estimation: 0.5 to 0.014 deg/s", "gyro bias error, 3D [deg/s]")
    a.legend(fontsize=8, frameon=False, loc="upper right")

    a = ax[1, 1]
    a.axhspan(d["band19_lo"][0], d["band19_hi"][0], color="#000000", alpha=0.08, lw=0)
    a.plot(t[1:], d["anees_full"][1:], color=BLUE, lw=2, label="drifts modelled (19 states)")
    a.plot(w["t"][1:], w["anees_full"][1:], color=ORANGE, lw=2, label="drifts as white noise (15 states)")
    a.axhline(19, color=BLUE, lw=0.8, ls=":")
    a.axhline(15, color=ORANGE, lw=0.8, ls=":")
    a.set_yscale("log")
    a.set_yticks([10, 15, 19, 30, 100, 300, 500])
    a.set_yticklabels(["10", "15", "19", "30", "100", "300", "500"])
    a.minorticks_off()
    a.text(31, 11.5, "95% band, 19 states, 100 runs", fontsize=8, color=MUTED)
    style(a, "NEES: consistent only with the drifts in the state", "average NEES")
    a.legend(fontsize=8, frameon=False, loc="center right")

    fig.tight_layout()
    fig.savefig(out, dpi=110)
    print(out)


if __name__ == "__main__":
    main()
