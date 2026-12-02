"""Failures: the rotor-failure detector through a dead and a partly failed rotor, and the
EKF through a 10 s GPS outage and through a lock-out (an accelerometer bias jump during
an outage) and its recovery.

Usage: python3 scripts/plot_failures.py DIR [out.png]
  DIR: qsim_failures --log-dir DIR
"""
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

COLS = ["#257de0", "#f47230", "#00b894", "#f2a600"]
INK, MUTED, GRID = "#191919", "#666666", "#e6e6e6"
NAMES = ["front-left", "front-right", "rear-right", "rear-left"]


def style(ax, title, xlabel, ylabel):
    ax.set_title(title, loc="left", fontsize=10.5, color=INK)
    ax.set_xlabel(xlabel, color=MUTED)
    ax.set_ylabel(ylabel, color=MUTED)
    ax.grid(True, color=GRID, lw=0.8)
    ax.tick_params(colors=MUTED)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color("#bbbbbb")


def rotor(ax, d, title):
    t = 1e3 * d["t"]
    for i in range(4):
        ax.plot(t, d[f"s{i}"], color=COLS[i], lw=1.6, label=NAMES[i])
    ax.axhline(0.5, color=MUTED, lw=1, ls="--", label="threshold 0.5 N")
    ax.axvline(0, color=INK, lw=0.8, ls=":")
    det = t[np.argmax(d["failed"] >= 0)] if (d["failed"] >= 0).any() else None
    if det is not None:
        ax.axvline(det, color="#c0392b", lw=1.2)
        ax.text(det + 3, ax.get_ylim()[1] * 0.85 if ax.get_ylim()[1] > 0 else 1, f"declared at {det:.0f} ms",
                fontsize=8, color="#c0392b")
    ax.set_xlim(-100, 150)
    style(ax, title, "time from the failure [ms]", "thrust shortfall estimate [N]")
    ax.legend(fontsize=7.5, frameon=False, loc="upper left")


def nav(ax, d, title, outage, reset_note=False):
    """The drift of the estimate over the outage (navigation error relative to its value
    when the GPS went, horizontal) against the spread the filter added over it."""
    t = d["t"]
    i0 = np.argmax(t >= outage[0])
    drift = np.hypot(d["ex"] - d["ex"][i0], d["ey"] - d["ey"][i0])
    spread = np.sqrt(np.maximum(d["var_h"] - d["var_h"][i0], 0.0))
    ax.axvspan(*outage, color="#000000", alpha=0.07, lw=0)
    m = (t >= outage[0]) & (t <= outage[1] + 0.05)
    ax.fill_between(t[m], 0, 3 * spread[m], color=COLS[0], alpha=0.15, lw=0, label="3σ the filter added since the GPS went")
    ax.plot(t[t >= outage[0]], drift[t >= outage[0]], color=COLS[0], lw=1.5, label="drift of the estimate since then")
    ax.plot(t, d["total_err"], color=COLS[1], lw=1.0, label="truth vs reference")
    if reset_note and (d["resets"] > 0).any():
        tr = t[np.argmax(d["resets"] > 0)]
        ax.axvline(tr, color="#c0392b", lw=1.2)
        ax.text(tr + 0.3, ax.get_ylim()[1] * 0.9, "GPS reset", fontsize=8, color="#c0392b")
    ax.set_xlim(outage[0] - 5, outage[1] + 12)
    style(ax, title, "time [s] (shaded: no GPS)", "[m]")
    ax.legend(fontsize=7.5, frameon=False, loc="upper left")


def main():
    d = sys.argv[1]
    out = sys.argv[2] if len(sys.argv) > 2 else "failures.png"
    rd = np.genfromtxt(f"{d}/rotor_dead.csv", delimiter=",", names=True)
    rp = np.genfromtxt(f"{d}/rotor_partial.csv", delimiter=",", names=True)
    go = np.genfromtxt(f"{d}/gps_outage.csv", delimiter=",", names=True)
    gl = np.genfromtxt(f"{d}/gps_lockout.csv", delimiter=",", names=True)
    fig, ax = plt.subplots(2, 2, figsize=(13, 8.2))
    rotor(ax[0, 0], rd, "Rear-right rotor dead, hover")
    rotor(ax[0, 1], rp, "Front-right rotor at 70%, hover")
    nav(ax[1, 0], go, "GPS outage 10 s, hover: the drift stays inside the filter's 3σ", (20, 30))
    nav(ax[1, 1], gl, "Accelerometer bias jump during a 6 s outage: lock-out, reset", (20, 26), reset_note=True)
    fig.tight_layout()
    fig.savefig(out, dpi=105)
    print(out)


if __name__ == "__main__":
    main()
