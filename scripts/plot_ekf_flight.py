"""Flight on the estimated state: one seed of the figure-8 flown by the cascaded C
controller on the error-state EKF, against the same seed flown on the true state.

Usage: python3 scripts/plot_ekf_flight.py TRACE.csv [out.png]
  TRACE.csv: qsim_ekf_flight --csv TRACE.csv  (the first seed's trace)
"""
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"
INK, MUTED, GRID = "#191919", "#666666", "#e6e6e6"


def style(ax, title, xlabel, ylabel):
    ax.set_title(title, loc="left", fontsize=11, color=INK)
    ax.set_xlabel(xlabel, color=MUTED)
    ax.set_ylabel(ylabel, color=MUTED)
    ax.grid(True, color=GRID, lw=0.8)
    ax.tick_params(colors=MUTED)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color("#bbbbbb")


def xyz(d, prefix):
    return np.stack([d[f"{prefix}x"], d[f"{prefix}y"], d[f"{prefix}z"]], axis=1)


def main():
    d = np.genfromtxt(sys.argv[1], delimiter=",", names=True)
    out = sys.argv[2] if len(sys.argv) > 2 else "ekf_flight.png"
    t = d["t"]
    truth, est, ref, tfb = xyz(d, ""), xyz(d, "est_"), xyz(d, "ref_"), xyz(d, "tfb_")
    off = xyz(d, "home_d")
    control = est - (ref + off)
    nav_rel = truth - (est - off)
    total = truth - ref
    fig, ax = plt.subplots(1, 2, figsize=(13, 4.8), gridspec_kw={"width_ratios": [1, 1.6]})

    a = ax[0]
    a.plot(ref[:, 0], ref[:, 1], color=INK, lw=1, ls=":", label="reference")
    a.plot(tfb[:, 0], tfb[:, 1], color=MUTED, lw=1.5, label="flown on the true state")
    a.plot(truth[:, 0], truth[:, 1], color=BLUE, lw=1.5, label="flown on the EKF: truth")
    a.set_aspect("equal")
    style(a, "Figure-8, 60 s, one seed (path from above)", "x [m]", "y [m]")
    a.legend(fontsize=8, frameon=False, loc="upper center", bbox_to_anchor=(0.5, -0.18), ncol=2)

    a = ax[1]
    h = lambda e: np.linalg.norm(e[:, :2], axis=1)
    a.plot(t, h(total), color=BLUE, lw=1.6, label="total: truth vs reference (from the launch point)")
    a.plot(t, h(nav_rel), color=ORANGE, lw=1.2, label="navigation: truth vs estimate (relative to home)")
    a.plot(t, h(control), color=AQUA, lw=1.2, label="control: estimate vs reference")
    a.plot(t, h(tfb - ref), color=MUTED, lw=1, ls="--", label="the same flight on the true state")
    style(a, "Horizontal error: the controller follows its belief; the belief carries the GPS drift", "time [s]",
          "error [m]")
    a.legend(fontsize=8, frameon=False, loc="upper left")

    fig.tight_layout()
    fig.savefig(out, dpi=110)
    print(out)


if __name__ == "__main__":
    main()
