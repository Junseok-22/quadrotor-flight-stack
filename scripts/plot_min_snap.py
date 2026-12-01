"""Minimum-snap figure-8: the planned path through its waypoints against the analytic
lemniscate, the vehicle flying it, and the speed profile against the limit.

Usage: python3 scripts/plot_min_snap.py TRACE.csv [out.png]
  TRACE.csv: qsim_min_snap --csv TRACE.csv
"""
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

BLUE, ORANGE = "#257de0", "#f47230"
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


def main():
    d = np.genfromtxt(sys.argv[1], delimiter=",", names=True)
    out = sys.argv[2] if len(sys.argv) > 2 else "min_snap.png"
    ph = 2 * np.pi * np.arange(8) / 8
    wx, wy = 2 * np.sin(ph), np.sin(2 * ph)
    fig, ax = plt.subplots(1, 2, figsize=(13, 4.8), gridspec_kw={"width_ratios": [1.3, 1]})
    a = ax[0]
    a.plot(d["lem_x"], d["lem_y"], color=MUTED, lw=1, ls=":", label="analytic lemniscate (the waypoints' source)")
    a.plot(d["ref_x"], d["ref_y"], color=ORANGE, lw=2, label="minimum-snap plan")
    a.plot(d["x"], d["y"], color=BLUE, lw=1, label="flown (cascaded controller, 3 laps)")
    a.plot(wx, wy, "o", color=INK, ms=6, label="waypoints")
    a.set_aspect("equal", adjustable="datalim")
    style(a, "Figure-8 through 8 waypoints, from above", "x [m]", "y [m]")
    a.legend(fontsize=8, frameon=False, loc="upper center", bbox_to_anchor=(0.5, -0.12), ncol=2)
    a = ax[1]
    lap = d["t"] <= d["t"][-1] / 3
    a.plot(d["t"][lap], np.abs(d["vx"][lap]), color=ORANGE, lw=2, label="|v x|")
    a.plot(d["t"][lap], np.abs(d["vy"][lap]), color=BLUE, lw=2, label="|v y|")
    a.axhline(1.6, color=MUTED, lw=1, ls="--", label="limit 1.6 m/s per axis")
    style(a, "Planned velocity along one lap: the limit binds", "time [s]", "[m/s]")
    a.legend(fontsize=8, frameon=False, loc="lower right")
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    print(out)


if __name__ == "__main__":
    main()
