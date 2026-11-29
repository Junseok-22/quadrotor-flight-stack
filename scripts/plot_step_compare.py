"""Compare closed-loop sim attitude steps with the MATLAB design reference.

Usage: python3 scripts/plot_step_compare.py LOG_DIR [out.png]
  LOG_DIR must contain roll_step.csv, roll_step_noisy.csv, big_roll_step.csv, yaw_step.csv
  (written by qsim_closed_loop). The MATLAB reference is docs/control/roll_step_ref.csv.
"""
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parent.parent


def load(path):
    return np.genfromtxt(path, delimiter=",", names=True)


def main():
    d = Path(sys.argv[1])
    out = sys.argv[2] if len(sys.argv) > 2 else str(d / "step_compare.png")
    ref = load(ROOT / "docs/control/roll_step_ref.csv")
    ideal, noisy = load(d / "roll_step.csv"), load(d / "roll_step_noisy.csv")
    big, yaw = load(d / "big_roll_step.csv"), load(d / "yaw_step.csv")

    n = len(ref)
    err = ideal["roll"][:n] - ref["roll_deg"]
    rms, mx = np.sqrt(np.mean(err**2)), np.max(np.abs(err))
    print(f"roll step vs MATLAB: RMS {rms:.4f} deg, max {mx:.4f} deg")

    fig, ax = plt.subplots(2, 2, figsize=(13, 8))
    a = ax[0, 0]
    a.plot(ref["t"], ref["roll_deg"], "k", lw=2.5, label="MATLAB linear design")
    a.plot(ideal["t"], ideal["roll"], "C0--", lw=1.6, label="C controller + nonlinear sim")
    a.plot(noisy["t"], noisy["roll"], "C1", lw=0.9, alpha=0.8, label="… with sensor noise")
    a.set_title(f"10° roll step — sim vs design: RMS error {rms:.3f}°, max {mx:.3f}°")
    a.set_ylabel("roll [deg]")

    a = ax[1, 0]
    a.plot(ref["t"], ref["torque_x"], "k", lw=2.5, label="MATLAB")
    a.plot(ideal["t"], ideal["tx"], "C0--", lw=1.6, label="sim (ideal sensors)")
    a.plot(noisy["t"], noisy["tx"], "C1", lw=0.6, alpha=0.7, label="sim (noisy)")
    a.set_ylabel("roll torque cmd [N m]")
    a.set_xlabel("t [s]")
    a.set_title("Roll torque command")

    a = ax[0, 1]
    a.plot(big["t"], big["roll"], "C0", lw=1.6, label="roll")
    a.axhline(45, color="k", ls=":")
    a2 = a.twinx()
    a2.plot(big["t"], big["sp_wx"], "C2", lw=1.0, label="rate setpoint")
    a2.axhline(3.8, color="C2", ls=":", lw=0.8)
    a2.set_ylabel("roll rate setpoint [rad/s]", color="C2")
    a.set_ylabel("roll [deg]")
    a.set_title("45° roll step: rate setpoint limited to 220°/s")

    a = ax[1, 1]
    a.plot(yaw["t"], yaw["yaw"], "C0", lw=1.6, label="yaw")
    a.plot(yaw["t"], yaw["roll"], "C3", lw=1.0, label="roll")
    a.plot(yaw["t"], yaw["pitch"], "C4", lw=1.0, label="pitch")
    a.axhline(10, color="k", ls=":")
    a.set_ylabel("[deg]")
    a.set_xlabel("t [s]")
    a.set_title("10° yaw step")

    for a in ax.flat:
        a.grid(True, alpha=0.3)
        a.legend(fontsize=8, loc="lower right")
    fig.suptitle("C flight controller in the loop with the nonlinear simulator")
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
