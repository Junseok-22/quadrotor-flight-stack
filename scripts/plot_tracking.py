"""Tracking comparison: cascaded PID vs geometric SE(3) (with/without rate feed-forward).

Usage: python3 scripts/plot_tracking.py LOG_DIR [out.png]
  LOG_DIR holds {cascaded,geometric,geometric_noff}_{step,figure8,figure8_fast}.csv
  written by qsim_track. Prints a markdown metrics table.
"""
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

CTRLS = [("cascaded", "cascaded PID", "C0"), ("geometric", "geometric SE(3)", "C1"),
         ("geometric_noff", "geometric, no rate FF", "C2")]


def load(d, c, t):
    return np.genfromtxt(d / f"{c}_{t}.csv", delimiter=",", names=True)


def rms(x):
    return float(np.sqrt(np.mean(x**2)))


def step_metrics(d):
    x, t = d["x"] - d["x"][0], d["t"]
    target = d["xr"][-1] - d["x"][0]
    overshoot = 100.0 * (x.max() - target) / target
    outside = np.where(np.abs(x - target) > 0.05)[0]
    settle = t[outside[-1] + 1] if len(outside) else 0.0
    return overshoot, settle


def main():
    d = Path(sys.argv[1])
    out = sys.argv[2] if len(sys.argv) > 2 else str(d / "tracking_compare.png")
    fig, ax = plt.subplots(2, 3, figsize=(16, 9))
    rows = []
    for col, (traj, title) in enumerate([("figure8", "figure-8, 8 s lap (≤1.6 m/s, ~15° tilt)"),
                                         ("figure8_fast", "figure-8, 4.5 s lap (≤4 m/s, ~40° tilt)")]):
        ref = load(d, "cascaded", traj)
        ax[0, col].plot(ref["xr"], ref["yr"], "k", lw=3, alpha=0.35, label="reference")
        for c, label, color in CTRLS:
            g = load(d, c, traj)
            ax[0, col].plot(g["x"], g["y"], color=color, lw=1.2, label=label)
            ax[1, col].plot(g["t"], 100 * g["err"], color=color, lw=1.2,
                            label=f"{label}: RMS {100 * rms(g['err']):.1f} cm")
        ax[0, col].set_title(title)
        ax[0, col].set_aspect("equal")
        ax[0, col].set_xlabel("x [m]")
        ax[0, col].set_ylabel("y [m]")
        ax[1, col].set_xlabel("t [s]")
        ax[1, col].set_ylabel("position error [cm]")
        if traj == "figure8_fast":
            ax[1, col].set_ylim(0, 60)

    for c, label, color in CTRLS[:2]:
        s = load(d, c, "step")
        ax[0, 2].plot(s["t"], s["x"] - s["x"][0], color=color, lw=1.4, label=label)
    ax[0, 2].axhline(2.0, color="k", ls=":")
    ax[0, 2].set_title("2 m position step (x)")
    ax[0, 2].set_xlabel("t [s]")
    ax[0, 2].set_ylabel("x [m]")

    for c, label, _ in CTRLS:
        e8, e8f = load(d, c, "figure8")["err"], load(d, c, "figure8_fast")["err"]
        ov, st = step_metrics(load(d, c, "step"))
        rows.append((label, 100 * rms(e8), 100 * e8.max(), 100 * rms(e8f), 100 * e8f.max(), ov, st))

    a = ax[1, 2]
    a.axis("off")
    txt = ["controller            fig-8 RMS/max   fast RMS/max   step OS  settle",
           "                         [cm]            [cm]          [%]    [s]"]
    for r in rows:
        txt.append(f"{r[0]:<21s} {r[1]:5.1f}/{r[2]:<5.1f}    {r[3]:5.1f}/{r[4]:<5.1f}   {r[5]:5.1f}  {r[6]:4.2f}")
    a.text(0.0, 0.95, "\n".join(txt), family="monospace", fontsize=9, va="top")
    a.text(0.0, 0.45, "Same translational law (matched gains) in all three;\n"
           "they differ only in the attitude layer:\n"
           "  cascaded: attitude P (250 Hz) -> rate PID (1 kHz)\n"
           "  geometric: SO(3) PD torque law (1 kHz)\n"
           "  + body-rate/accel feed-forward from flatness", fontsize=9, va="top")

    for a in list(ax[0]) + list(ax[1, :2]):
        a.grid(True, alpha=0.3)
        a.legend(fontsize=8, loc="best")
    fig.suptitle("Position tracking: cascaded PID vs geometric SE(3) controller (C, in the nonlinear sim)")
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    print(f"wrote {out}\n")
    print("| Controller | Figure-8 RMS / max [cm] | Fast figure-8 RMS / max [cm] | 2 m step overshoot | 5 cm settling |")
    print("|---|---|---|---|---|")
    for r in rows:
        print(f"| {r[0]} | {r[1]:.1f} / {r[2]:.1f} | {r[3]:.1f} / {r[4]:.1f} | {r[5]:.1f}% | {r[6]:.2f} s |")


if __name__ == "__main__":
    main()
