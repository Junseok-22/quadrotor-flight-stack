"""Ground-station dashboard rendered from a recorded flight (MCAP bag of the qr_ground
topics): the panels of config/foxglove_layout.json, as a still image.

Usage (with ROS 2 sourced): python3 scripts/plot_bag_dashboard.py BAG_DIR [out.png]
  BAG_DIR: scripts/record_flight.sh BAG_DIR ...
"""
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import rosbag2_py
from matplotlib.patches import Ellipse
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

BLUE, ORANGE, AQUA, YELLOW = "#257de0", "#f47230", "#00b894", "#f2a600"
INK, MUTED, GRID = "#191919", "#666666", "#e6e6e6"
WANT = ["/qr/estimate/odom", "/qr/truth/pose", "/qr/reference", "/qr/setpoint", "/qr/error", "/qr/sigma",
        "/qr/bias/gyro", "/qr/motors", "/diagnostics"]


def read(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    out = {k: [] for k in WANT}
    while r.has_next():
        topic, data, t_ns = r.read_next()[:3]
        if topic in out:
            out[topic].append((t_ns * 1e-9, deserialize_message(data, get_message(types[topic]))))
    return out


def style(ax, title, xlabel="time [s]", ylabel=""):
    ax.set_title(title, loc="left", fontsize=10.5, color=INK)
    ax.set_xlabel(xlabel, color=MUTED, fontsize=9)
    ax.set_ylabel(ylabel, color=MUTED, fontsize=9)
    ax.grid(True, color=GRID, lw=0.8)
    ax.tick_params(colors=MUTED, labelsize=8)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color("#bbbbbb")


def main():
    bag = sys.argv[1]
    out = sys.argv[2] if len(sys.argv) > 2 else "dashboard.png"
    d = read(bag)
    t0 = d["/qr/estimate/odom"][0][0]
    T = lambda topic: np.array([t - t0 for t, _ in d[topic]])
    odom = d["/qr/estimate/odom"]
    est = np.array([[m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z] for _, m in odom])
    cov = np.array([[m.pose.covariance[0], m.pose.covariance[7], m.pose.covariance[14]] for _, m in odom])
    truth = np.array([[m.pose.position.x, m.pose.position.y, m.pose.position.z] for _, m in d["/qr/truth/pose"]])
    sp = np.array([[m.point.x, m.point.y, m.point.z] for _, m in d["/qr/setpoint"]])
    err = np.array([[m.vector.x, m.vector.y, m.vector.z] for _, m in d["/qr/error"]])
    sig = np.array([[m.vector.x, m.vector.y, m.vector.z] for _, m in d["/qr/sigma"]])
    bg = np.degrees(np.array([[m.vector.x, m.vector.y, m.vector.z] for _, m in d["/qr/bias/gyro"]]))
    mot = np.array([list(m.data) for _, m in d["/qr/motors"]])
    diag = d["/diagnostics"][max(0, len(d["/diagnostics"]) - 4)][1]  # late in the flight, a full 1 s window

    fig = plt.figure(figsize=(15, 8.6))
    fig.patch.set_facecolor("white")
    gs = fig.add_gridspec(3, 3, width_ratios=[1.35, 1, 1], hspace=0.55, wspace=0.28)
    fig.suptitle(f"qr_ground — {len(odom)} TELEM messages over {T('/qr/estimate/odom')[-1]:.0f} s, recorded from the "
                 "/qr/* topics (MCAP)", x=0.01, ha="left", fontsize=12, color=INK)

    a = fig.add_subplot(gs[:, 0])
    a.plot(truth[:, 0], truth[:, 1], color=MUTED, lw=1.2, label="truth (/qr/truth/pose)")
    a.plot(est[:, 0], est[:, 1], color=BLUE, lw=1.2, label="estimate (/qr/estimate/odom)")
    a.plot(sp[:, 0], sp[:, 1], color=ORANGE, lw=0.8, ls="--", label="setpoint, relative to home (/qr/setpoint)")
    p, c = est[-1], cov[-1]
    a.add_patch(Ellipse((p[0], p[1]), 6 * np.sqrt(c[0]), 6 * np.sqrt(c[1]), fc=BLUE, alpha=0.12, ec=BLUE, lw=1,
                        label="3-sigma position (now)"))
    a.plot(*p[:2], "o", color=BLUE, ms=7)
    a.plot(*truth[-1, :2], "o", color=MUTED, ms=6)
    a.set_aspect("equal", adjustable="datalim")
    style(a, "Map, from above (the 3D panel)", "x east [m]", "y north [m]")
    a.legend(fontsize=8, frameon=False, loc="upper center", bbox_to_anchor=(0.5, -0.09), ncol=2)

    a = fig.add_subplot(gs[0, 1])
    te = T("/qr/error")
    for i, (col, name) in enumerate(((BLUE, "x"), (ORANGE, "y"), (AQUA, "z"))):
        a.plot(te, err[:, i], color=col, lw=1, label=name)
    ts = T("/qr/sigma")
    a.fill_between(ts, -3 * sig[:, 0], 3 * sig[:, 0], color=BLUE, alpha=0.08, lw=0, label="±3σ x")
    style(a, "Estimate − truth (/qr/error)", ylabel="[m]")
    a.legend(fontsize=7, frameon=False, ncol=4, loc="lower left")

    a = fig.add_subplot(gs[0, 2])
    a.plot(ts, sig[:, 0], color=BLUE, lw=1.4, label="x")
    a.plot(ts, sig[:, 2], color=AQUA, lw=1.4, label="z")
    style(a, "Position 1σ (/qr/sigma)", ylabel="[m]")
    a.legend(fontsize=7, frameon=False)

    a = fig.add_subplot(gs[1, 1])
    tb = T("/qr/bias/gyro")
    for i, (col, name) in enumerate(((BLUE, "x"), (ORANGE, "y"), (AQUA, "z"))):
        a.plot(tb, bg[:, i], color=col, lw=1.2, label=name)
    style(a, "Gyro bias estimate (/qr/bias/gyro)", ylabel="[deg/s]")
    a.legend(fontsize=7, frameon=False, ncol=3)

    a = fig.add_subplot(gs[1, 2])
    tm = T("/qr/motors")
    for i, (col, name) in enumerate(((BLUE, "FL"), (ORANGE, "FR"), (AQUA, "RR"), (YELLOW, "RL"))):
        a.plot(tm, mot[:, i], color=col, lw=0.9, label=name)
    style(a, "Rotor commands (/qr/motors)", ylabel="[rad/s]")
    a.legend(fontsize=7, frameon=False, ncol=4)

    a = fig.add_subplot(gs[2, 1])
    a.plot(T("/qr/estimate/odom"), est[:, 2], color=BLUE, lw=1.2, label="estimate")
    tt = np.array([t - t0 for t, _ in d["/qr/truth/pose"]])
    a.plot(tt, truth[:, 2], color=MUTED, lw=1.2, label="truth")
    style(a, "Altitude", ylabel="z [m]")
    a.legend(fontsize=7, frameon=False)

    a = fig.add_subplot(gs[2, 2])
    a.axis("off")
    a.set_title("Diagnostics (/diagnostics)", loc="left", fontsize=10.5, color=INK)
    levels = {0: "OK", 1: "WARN", 2: "ERROR", 3: "STALE"}
    lines = []
    for st in diag.status:
        lvl = int.from_bytes(st.level, "little") if isinstance(st.level, (bytes, bytearray)) else int(st.level)
        lines.append(f"[{levels.get(lvl, lvl)}] {st.name}: {st.message}")
        lines += [f"    {kv.key}: {kv.value}" for kv in st.values]
    a.text(0.0, 1.0, "\n".join(lines), va="top", ha="left", family="monospace", fontsize=7.4, color=INK,
           transform=a.transAxes)

    fig.savefig(out, dpi=105, bbox_inches="tight")
    print(out)


if __name__ == "__main__":
    main()
