"""Scenario suite plots: waypoint missions, throw recovery, gust, turbulence, steady wind.

Usage: python3 scripts/plot_scenarios.py LOG_DIR [out.png]
  LOG_DIR holds <scenario>_<controller>.csv written by
  `qsim_scenarios --log-dir LOG_DIR` (seed 1).
"""
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

CTRLS = [("cascaded", "cascaded PID", "C0"), ("geometric", "geometric SE(3)", "C1")]
BOX = np.array([[0, 0, 10], [10, 0, 10], [10, 10, 15], [0, 10, 5], [0, 0, 10]])


def load(d, scenario, ctrl):
    return np.genfromtxt(d / f"{scenario}_{ctrl}.csv", delimiter=",", names=True)


def wind_speed(g):
    return np.sqrt(g["wind_x"] ** 2 + g["wind_y"] ** 2 + g["wind_z"] ** 2)


def error_with_wind(ax, d, scenario, title):
    for c, label, color in CTRLS:
        g = load(d, scenario, c)
        ax.plot(g["t"], 100 * g["err"], color=color, lw=1.2, label=label)
    ax.set_title(title)
    ax.set_xlabel("t [s]")
    ax.set_ylabel("position error [cm]")
    w = ax.twinx()
    g = load(d, scenario, "cascaded")
    w.fill_between(g["t"], wind_speed(g), color="0.5", alpha=0.15, lw=0)
    w.set_ylabel("wind speed at vehicle [m/s]", color="0.4")
    w.set_ylim(bottom=0)
    ax.set_zorder(w.get_zorder() + 1)
    ax.patch.set_visible(False)


def main():
    d = Path(sys.argv[1])
    out = sys.argv[2] if len(sys.argv) > 2 else str(d / "scenarios.png")
    fig = plt.figure(figsize=(17, 10))

    ax = fig.add_subplot(2, 3, 1, projection="3d")
    for c, label, color in CTRLS:
        g = load(d, "waypoints_aggressive", c)
        ax.plot(g["x"], g["y"], g["z"], color=color, lw=1.3, label=label)
    ax.plot(*BOX.T, "k--", lw=0.8, alpha=0.5)
    ax.scatter(*BOX[1:].T, color="k", s=25, label="waypoints")
    ax.set_title("aggressive waypoint box, calm air\n(10 m hops, 5 m climbs, 90° yaw steps)")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_zlabel("z [m]")
    ax.legend(fontsize=8, loc="upper left")

    ax = fig.add_subplot(2, 3, 2)
    for c, label, color in CTRLS:
        g = load(d, "waypoints_wind_gust", c)
        ax.plot(g["x"], g["y"], color=color, lw=1.3, label=label)
    ax.plot(BOX[:, 0], BOX[:, 1], "k--", lw=0.8, alpha=0.5)
    ax.scatter(BOX[1:, 0], BOX[1:, 1], color="k", s=25)
    ax.annotate("", xy=(3, 2.5), xytext=(3, 6.0), arrowprops=dict(arrowstyle="->", color="0.4", lw=2))
    ax.text(3.3, 4.0, "5 m/s wind\n+ light turbulence", color="0.4", fontsize=8)
    ax.annotate("", xy=(8.8, 7.5), xytext=(6.3, 7.5), arrowprops=dict(arrowstyle="->", color="C3", lw=2))
    ax.text(6.0, 7.8, "8 m/s gust at t = 6 s", color="C3", fontsize=8)
    ax.set_title("waypoint box in wind with a mid-mission gust (top view)")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_aspect("equal")
    ax.legend(fontsize=8, loc="center", bbox_to_anchor=(0.55, 0.3))

    ax = fig.add_subplot(2, 3, 3)
    for c, label, color in CTRLS:
        g = load(d, "throw_recovery", c)
        ax.plot(g["t"], g["tilt"], color=color, lw=1.3, label=f"{label}: tilt")
    ax.set_title("throw: released at 120° tilt, tumbling at 8 rad/s")
    ax.set_xlabel("t [s]")
    ax.set_ylabel("tilt [deg]")
    ax.set_xlim(0, 6)
    a2 = ax.twinx()
    for c, label, color in CTRLS:
        g = load(d, "throw_recovery", c)
        a2.plot(g["t"], g["z"], color=color, lw=1.0, ls="--", label=f"{label}: altitude")
    a2.set_ylabel("altitude [m] (dashed)")
    ax.legend(fontsize=8, loc="center right")

    grid = [ax, fig.axes[1]]
    for i, (scenario, title) in enumerate([
            ("gust_1cos", "10 m/s 1-cosine side gust (shaded: wind speed)"),
            ("hover_turbulence_moderate", "hover in moderate Dryden turbulence, 5 m/s mean"),
            ("steady_wind_14ms", "steady 14 m/s wind ramped in (needs 0.75 g of integral)")]):
        a = fig.add_subplot(2, 3, 4 + i)
        error_with_wind(a, d, scenario, title)
        grid.append(a)
        if i == 0:
            a.legend(fontsize=8, loc="upper right")
    for a in grid:
        a.grid(True, alpha=0.3)
    fig.suptitle("Scenario suite (seed 1): C controllers in the nonlinear sim with sensor noise")
    fig.tight_layout()
    fig.savefig(out, dpi=105)
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
