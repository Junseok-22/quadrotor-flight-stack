"""Plot qsim_sensors output: each sensor against ground truth.

Usage: python3 scripts/plot_sensors.py LOG_DIR [out.png]
"""
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def load(d, name):
    return np.genfromtxt(d / f"{name}.csv", delimiter=",", names=True)


def quat_rotate_inv(qw, qx, qy, qz, v):
    """Rotate world vector v (3,) into body frame for each quaternion (N,)."""
    # R^T v with R from unit quaternion (Hamilton, body->world).
    r = np.empty((len(qw), 3, 3))
    r[:, 0, 0] = 1 - 2 * (qy**2 + qz**2)
    r[:, 0, 1] = 2 * (qx * qy - qz * qw)
    r[:, 0, 2] = 2 * (qx * qz + qy * qw)
    r[:, 1, 0] = 2 * (qx * qy + qz * qw)
    r[:, 1, 1] = 1 - 2 * (qx**2 + qz**2)
    r[:, 1, 2] = 2 * (qy * qz - qx * qw)
    r[:, 2, 0] = 2 * (qx * qz - qy * qw)
    r[:, 2, 1] = 2 * (qy * qz + qx * qw)
    r[:, 2, 2] = 1 - 2 * (qx**2 + qy**2)
    return np.einsum("nji,j->ni", r, v)


def main():
    d = Path(sys.argv[1])
    out = sys.argv[2] if len(sys.argv) > 2 else str(d / "sensors.png")
    tr, imu, baro, mag, gps = (load(d, n) for n in ("truth", "imu", "baro", "mag", "gps"))

    fig, ax = plt.subplots(3, 2, figsize=(13, 10))
    noisy = dict(linewidth=0.6, alpha=0.6)
    true = dict(color="k", linewidth=1.4)

    a = ax[0, 0]
    a.plot(imu["t"], imu["gz"], label="gyro z", **noisy)
    a.plot(tr["t"], tr["wz"], label="truth", **true)
    a.set_ylabel("yaw rate [rad/s]")
    a.set_title("Gyro (1 kHz)")

    a = ax[0, 1]
    a.plot(imu["t"], imu["az"], label="accel z", **noisy)
    a.plot(tr["t"], tr["fz"], label="truth specific force", **true)
    a.set_ylabel("[m/s²]")
    a.set_title("Accelerometer z (1 kHz)")

    a = ax[1, 0]
    a.plot(baro["t"], baro["alt"], ".", markersize=2, label="baro altitude")
    a.plot(tr["t"], tr["pz"], label="truth z", **true)
    a.set_ylabel("altitude [m]")
    a.set_title("Barometer (50 Hz)")

    a = ax[1, 1]
    a.plot(gps["t_arrival"], gps["pz"], "o-", markersize=3, label="GPS z (at arrival)")
    a.plot(tr["t"], tr["pz"], label="truth z", **true)
    a.set_ylabel("altitude [m]")
    a.set_title("GPS (10 Hz, 100 ms latency, correlated error)")

    a = ax[2, 0]
    a.plot(gps["t_arrival"], gps["vz"], "o", markersize=3, label="GPS vz")
    a.plot(tr["t"], tr["vz"], label="truth vz", **true)
    a.set_ylabel("[m/s]")
    a.set_title("GPS velocity z")

    a = ax[2, 1]
    field_w = np.array([0.0, 22.0, -42.0])
    mb = quat_rotate_inv(tr["qw"], tr["qx"], tr["qy"], tr["qz"], field_w)
    for i, c in enumerate("xy"):
        a.plot(mag["t"], mag["m" + c], **noisy, label=f"mag {c}")
        a.plot(tr["t"], mb[:, i], **true, label="truth" if i == 0 else None)
    a.set_ylabel("[µT]")
    a.set_title("Magnetometer x/y (100 Hz)")

    for a in ax.flat:
        a.grid(True, alpha=0.3)
        a.legend(fontsize=8, loc="best")
    for a in ax[-1]:
        a.set_xlabel("t [s]")
    fig.suptitle("Sensor models vs. truth: climb, brake, yaw turn")
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
