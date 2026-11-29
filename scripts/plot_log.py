"""Plot a qsim CSV log: position, velocity, attitude, body rates, rotor speeds.

Usage: python3 scripts/plot_log.py log.csv [out.png] [--title TEXT]
"""
import argparse

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("out", nargs="?", help="output PNG (default: next to the CSV)")
    ap.add_argument("--title", default=None)
    args = ap.parse_args()

    d = np.genfromtxt(args.csv, delimiter=",", names=True)
    t = d["t"]
    panels = [
        ("position [m]", ["px", "py", "pz"]),
        ("velocity [m/s]", ["vx", "vy", "vz"]),
        ("attitude [deg]", ["roll", "pitch", "yaw"]),
        ("body rate [rad/s]", ["wx", "wy", "wz"]),
        ("rotor speed [rad/s]", ["rotor0", "rotor1", "rotor2", "rotor3"]),
    ]
    fig, axes = plt.subplots(len(panels), 1, sharex=True, figsize=(8, 11))
    for ax, (label, cols) in zip(axes, panels):
        for c in cols:
            ax.plot(t, d[c], label=c, linewidth=1.2)
        ax.set_ylabel(label)
        ax.grid(True, alpha=0.3)
        ax.legend(loc="right", fontsize=8, ncol=len(cols))
        ax.ticklabel_format(axis="y", useOffset=False)
    axes[-1].set_xlabel("t [s]")
    fig.suptitle(args.title or args.csv)
    fig.tight_layout()
    out = args.out or args.csv.rsplit(".", 1)[0] + ".png"
    fig.savefig(out, dpi=110)
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
