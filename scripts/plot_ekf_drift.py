"""Error-state EKF, prediction only: IMU dead reckoning drift against the filter's own
covariance and the closed-form budget, and the NEES consistency checks.

Usage: python3 scripts/plot_ekf_drift.py DEFAULT.csv LOWBIAS.csv [out.png]
  DEFAULT.csv:  qsim_ekf_drift --csv DEFAULT.csv                     (the IMU model as is)
  LOWBIAS.csv:  qsim_ekf_drift --gyro-bias 0.0005 --csv LOWBIAS.csv  (10x smaller gyro turn-on bias)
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
    ax.grid(True, which="major", color=GRID, lw=0.8)
    ax.tick_params(colors=MUTED)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color("#bbbbbb")


def main():
    d = np.genfromtxt(sys.argv[1], delimiter=",", names=True)
    lo = np.genfromtxt(sys.argv[2], delimiter=",", names=True)
    out = sys.argv[3] if len(sys.argv) > 3 else "ekf_drift.png"
    t, m = d["t"], d["t"] > 0
    deg = 180 / np.pi
    fig, ax = plt.subplots(2, 2, figsize=(13, 8.5))

    a = ax[0, 0]
    for key, col, name in (("pos_h", BLUE, "horizontal"), ("pos_v", ORANGE, "vertical")):
        a.plot(t[m], d[f"{key}_rms"][m], color=col, lw=2, label=f"{name}: actual (RMS of 100 runs)")
        a.plot(t[m], d[f"{key}_sigma"][m], color=col, lw=2, ls="--", label=f"{name}: filter's sigma")
        a.plot(t[m], d[f"{key}_closed_form"][m], color=INK, lw=1, ls=":", alpha=0.8)
    a.plot([], [], color=INK, lw=1, ls=":", label="closed-form budget (docs/ekf.md)")
    a.set_yscale("log")
    style(a, "Position drift, IMU only (hover, no updates)", "position error [m]")
    a.legend(fontsize=8, frameon=False, loc="lower right")

    a = ax[0, 1]
    for key, col, name in (("tilt", BLUE, "tilt (roll/pitch)"), ("yaw", ORANGE, "yaw")):
        a.plot(t, d[f"{key}_rms"] * deg, color=col, lw=2, label=f"{name}: actual")
        a.plot(t, d[f"{key}_sigma"] * deg, color=col, lw=2, ls="--", label=f"{name}: filter's sigma")
    style(a, "Attitude drift from the gyro biases", "attitude error [deg]")
    a.legend(fontsize=8, frameon=False, loc="upper left")

    a = ax[1, 0]
    a.axhspan(d["anees_lo"][0], d["anees_hi"][0], color="#000000", alpha=0.08, lw=0)
    a.text(0.5, d["anees_hi"][0] * 1.08, "95% band for 15 states, 100 runs", fontsize=8, color=MUTED)
    a.plot(lo["t"][m], lo["anees"][m], color=AQUA, lw=2, label="gyro turn-on bias 0.0005 rad/s (tilt error < 1.3 deg)")
    a.plot(t[m], d["anees"][m], color=BLUE, lw=2, label="gyro turn-on bias 0.005 rad/s (the IMU model; 12 deg by 30 s)")
    a.set_yscale("log")
    a.set_yticks([10, 15, 30, 100, 300])
    a.set_yticklabels(["10", "15", "30", "100", "300"])
    a.minorticks_off()
    style(a, "Full-state NEES: consistent while the linearization holds", "average NEES (15 states)")
    a.legend(fontsize=8, frameon=False, loc="upper left")

    a = ax[1, 1]
    a.axhspan(d["block_lo"][0], d["block_hi"][0], color="#000000", alpha=0.08, lw=0)
    a.text(0.5, d["block_lo"][0] - 0.25, "95% band for 3 states, 100 runs", fontsize=8, color=MUTED)
    for key, col, name in (("anees_pos", BLUE, "position"), ("anees_vel", ORANGE, "velocity"), ("anees_att", AQUA, "attitude")):
        a.plot(t[m], d[key][m], color=col, lw=2, label=name)
    a.set_ylim(1.5, 8)
    style(a, "Block NEES, IMU model as is", "average NEES (3 states)")
    a.legend(fontsize=8, frameon=False, loc="upper left")

    fig.tight_layout()
    fig.savefig(out, dpi=110)
    print(out)


if __name__ == "__main__":
    main()
