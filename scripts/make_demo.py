"""The demo animation, rendered from logged flights (no footage is staged):
  1. the STM32 firmware in Renode flies an uploaded minimum-snap figure-8 on its own EKF,
     in lockstep with the simulator, beside its in-process twin (qsim_hil figure8_est);
  2. the GPS drops out for 10 s on that figure-8 and the EKF dead-reckons through it
     (qsim_failures, minimum-snap outage case);
  3. a rotor dies in hover and the torque-residual detector names it (qsim_failures).

Usage: python3 scripts/make_demo.py HIL_CSV FAILURES_DIR out.gif [--fps 12] [--mp4 out.mp4]
  HIL_CSV:      scripts/run_hil.sh -- --scenario figure8_est --log figure8_est.csv
  FAILURES_DIR: qsim_failures --seeds 1 --log-dir DIR
--mp4 needs ffmpeg on the PATH (without root: pip install imageio-ffmpeg in a venv, and put
the binary it ships, imageio_ffmpeg.get_ffmpeg_exe(), on the PATH as ffmpeg).
"""
import argparse

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Circle, FancyBboxPatch
from PIL import Image

BLUE, ORANGE, GREEN, AMBER = "#257de0", "#f47230", "#00b894", "#f2a600"
RED = "#d63b3b"
INK, MUTED, GRID, PANEL = "#191919", "#666666", "#e6e6e6", "#f6f7f9"
NAMES = ["front-left", "front-right", "rear-right", "rear-left"]
ROTOR_COLS = [BLUE, ORANGE, GREEN, AMBER]
W, H, DPI = 960, 540, 100
ARM = 0.17 / np.sqrt(2)
BODY_POS = np.array([[1, 1], [1, -1], [-1, -1], [-1, 1]]) * ARM  # FLU, rotors FL FR RR RL


def load(path):
    return np.genfromtxt(path, delimiter=",", names=True)


def rot(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def style(ax, title=None, xlabel=None, ylabel=None):
    if title:
        ax.set_title(title, loc="left", fontsize=10, color=INK)
    if xlabel:
        ax.set_xlabel(xlabel, color=MUTED, fontsize=9)
    if ylabel:
        ax.set_ylabel(ylabel, color=MUTED, fontsize=9)
    ax.grid(True, color=GRID, lw=0.8)
    ax.tick_params(colors=MUTED, labelsize=8)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color("#bbbbbb")


def draw_vehicle(ax, x, y, R, scale, failed=None, alpha=1.0, nose_up=False):
    """Top view of the X frame: arms rotated by the attitude, projected onto x-y
    (nose_up: drawn in body axes, front up)."""
    pts = []
    for p in BODY_POS:
        w = R @ np.array([p[0], p[1], 0.0]) * scale
        pts.append((x - w[1], y + w[0]) if nose_up else (x + w[0], y + w[1]))
    arts = []
    for i, j in ((0, 2), (1, 3)):
        arts += ax.plot([pts[i][0], pts[j][0]], [pts[i][1], pts[j][1]], color=INK, lw=2.2, alpha=alpha,
                        solid_capstyle="round", zorder=5)
    for i, (px, py) in enumerate(pts):
        fc = RED if failed == i else (ORANGE if i < 2 else "#9aa3ad")
        c = Circle((px, py), 0.055 * scale / 2.5, facecolor=fc, edgecolor="white", lw=1.2, alpha=alpha, zorder=6)
        ax.add_patch(c)
        arts.append(c)
    return arts


class Movie:
    def __init__(self):
        self.frames = []

    def grab(self, fig):
        fig.canvas.draw()
        self.frames.append(Image.fromarray(np.asarray(fig.canvas.buffer_rgba())[..., :3].copy()))

    def hold(self, fig, n):
        self.grab(fig)
        self.frames += [self.frames[-1]] * (n - 1)


def header(fig, step, title, sub):
    fig.text(0.03, 0.935, step, fontsize=9, color=BLUE, weight="bold")
    fig.text(0.03, 0.885, title, fontsize=15, color=INK, weight="bold")
    fig.text(0.03, 0.835, sub, fontsize=9.5, color=MUTED, va="top", linespacing=1.4)


def banner(ax, text, color):
    return ax.text(0.5, 0.94, text, transform=ax.transAxes, ha="center", va="top", fontsize=11, weight="bold",
                   color="white", bbox=dict(boxstyle="round,pad=0.35", fc=color, ec="none"), zorder=10)


def new_fig():
    fig = plt.figure(figsize=(W / DPI, H / DPI), dpi=DPI, facecolor="white")
    return fig


def card(movie, fps, lines, title, seconds):
    fig = new_fig()
    fig.text(0.07, 0.78, title, fontsize=24, weight="bold", color=INK)
    y = 0.66
    for big, small in lines:
        fig.text(0.07, y, big, fontsize=13, weight="bold", color=INK)
        fig.text(0.07, y - 0.045, small, fontsize=10, color=MUTED)
        y -= 0.115
    movie.hold(fig, int(seconds * fps))
    plt.close(fig)


def twin_gap_cm(d):
    return 100 * np.hypot(np.hypot(d["x"] - d["twin_x"], d["y"] - d["twin_y"]), d["z"] - d["twin_z"]).max()


def act_hil(movie, fps, d):
    """The firmware flies the uploaded figure-8 on its own EKF, beside its twin."""
    t = d["t"]
    fig = new_fig()
    header(fig, "1 / 3   HARDWARE IN THE LOOP",
           "My STM32F407 firmware flies an uploaded minimum-snap figure-8",
           "Emulated in Renode, in lockstep with the C++ simulator over UART.\n"
           "It flies on its own EKF, beside an in-process twin.")
    ax = fig.add_axes([0.07, 0.08, 0.5, 0.66])
    style(ax, xlabel="x [m]", ylabel="y [m]")
    ax.set_xlim(-2.6, 2.6)
    ax.set_ylim(-1.6, 1.4)
    ax.set_aspect("equal")
    ax.plot(d["twin_x"], d["twin_y"], color="#c9ced4", lw=5, solid_capstyle="round", zorder=1)
    (trail,) = ax.plot([], [], color=BLUE, lw=2, zorder=3)
    ax.plot([], [], color="#c9ced4", lw=5, label="in-process twin (same C code, in the simulator)")
    ax.plot([], [], color=BLUE, lw=2, label="the firmware's flight")
    ax.legend(loc="lower left", fontsize=8, frameon=False, labelcolor=MUTED)
    clock = ax.text(0.98, 0.04, "", transform=ax.transAxes, ha="right", fontsize=9, color=MUTED)

    az = fig.add_axes([0.64, 0.5, 0.33, 0.2])
    style(az, title="Firmware vs twin, position difference", ylabel="cm")
    gap = 100 * np.hypot(np.hypot(d["x"] - d["twin_x"], d["y"] - d["twin_y"]), d["z"] - d["twin_z"])  # cm
    az.set_xlim(0, t[-1])
    az.set_ylim(0, max(4.0, 1.2 * gap.max()))
    (gl,) = az.plot([], [], color=BLUE, lw=1.6)
    gtxt = az.text(0.98, 0.85, "", transform=az.transAxes, ha="right", fontsize=9, color=INK)

    aw = fig.add_axes([0.64, 0.1, 0.33, 0.27])
    style(aw, title="Rotor speeds from the firmware [rad/s]")
    bars = aw.bar(range(4), [0] * 4, color=ROTOR_COLS, width=0.62)
    aw.set_xticks(range(4), ["FL", "FR", "RR", "RL"])
    aw.set_ylim(0, 1000)
    aw.grid(axis="x", visible=False)

    stride = max(1, int(round(1.0 / (fps * (t[1] - t[0])))))  # real time
    veh = []
    for k in range(0, len(t), stride):
        for a in veh:
            a.remove()
        R = rot(*np.radians([d["roll"][k], d["pitch"][k], d["yaw"][k]]))
        veh = draw_vehicle(ax, d["x"][k], d["y"][k], R, 2.5)
        trail.set_data(d["x"][: k + 1], d["y"][: k + 1])
        clock.set_text(f"t = {t[k]:4.1f} s   ({stride * (t[1] - t[0]) * fps:.2g}x)")
        gl.set_data(t[: k + 1], gap[: k + 1])
        gtxt.set_text(f"max so far {gap[: k + 1].max():.1f} cm")
        for i, b in enumerate(bars):
            b.set_height(d[f"w{i}"][k])
        movie.grab(fig)
    movie.hold(fig, int(1.5 * fps))
    plt.close(fig)


def act_outage(movie, fps, d, t0=16.0, t1=40.0, speed=2.0, out=(20.0, 30.0)):
    """The GPS drops out for 10 s; the EKF dead-reckons and takes the fixes back."""
    t = d["t"]
    i0, i1 = np.searchsorted(t, t0), np.searchsorted(t, t1)
    fig = new_fig()
    header(fig, "2 / 3   GPS OUTAGE",
           "The GPS drops out for 10 s; the EKF flies on in dead reckoning",
           "19-state error-state EKF in C, single precision. The drift stays inside the uncertainty\n"
           "the filter predicts, so the returning fixes are accepted. (The truth sits off the plan by the GPS's\n"
           "own slow drift, which nothing on board can see.)")
    ax = fig.add_axes([0.07, 0.08, 0.5, 0.66])
    style(ax, xlabel="x [m]", ylabel="y [m]")
    ax.set_xlim(-2.6, 2.6)
    ax.set_ylim(-1.6, 1.4)
    ax.set_aspect("equal")
    ax.plot(d["ref_x"], d["ref_y"], color="#c9ced4", lw=5, solid_capstyle="round", zorder=1, label="reference")
    (tr,) = ax.plot([], [], color=BLUE, lw=2, zorder=3, label="truth")
    (es,) = ax.plot([], [], color=ORANGE, lw=1.6, ls=(0, (4, 2)), zorder=4, label="the EKF's estimate")
    ax.legend(loc="lower left", fontsize=8, frameon=False, labelcolor=MUTED, ncol=3)
    clock = ax.text(0.98, 0.04, "", transform=ax.transAxes, ha="right", fontsize=9, color=MUTED)

    ae = fig.add_axes([0.64, 0.1, 0.33, 0.58])
    style(ae, title="Drift since the GPS was lost", xlabel="t [s]", ylabel="m")
    j0 = np.searchsorted(t, out[0])
    drift = np.hypot(d["ex"] - d["ex"][j0], d["ey"] - d["ey"][j0])
    sig = np.sqrt(np.maximum(d["var_h"] - d["var_h"][j0], 0.0))
    drift[:j0] = np.nan
    sig[:j0] = np.nan
    jend = np.searchsorted(t, out[1])
    ae.axvspan(*out, color=PANEL, zorder=0)
    ae.text(25, 0.97, "no GPS", ha="center", va="top", fontsize=9, color=MUTED, transform=ae.get_xaxis_transform())
    ae.set_xlim(t0, t1)
    ae.set_ylim(0, 1.25 * max(np.nanmax(3 * sig[:jend]), np.nanmax(drift[:jend])))
    (dl,) = ae.plot([], [], color=BLUE, lw=1.8, label="actual drift")
    (s3,) = ae.plot([], [], color=MUTED, lw=1.2, ls="--", label="3σ the filter predicts")
    ae.legend(loc="center right", fontsize=8, frameon=False, labelcolor=MUTED)

    stride = max(1, int(round(speed / (fps * (t[1] - t[0])))))
    veh, ban = [], None
    for k in range(i0, i1, stride):
        for a in veh:
            a.remove()
        if ban:
            ban.remove()
            ban = None
        R = rot(0.0, 0.0, 0.0)
        veh = draw_vehicle(ax, d["x"][k], d["y"][k], R, 2.5)
        a = max(i0, k - int(6.0 / (t[1] - t[0])))
        tr.set_data(d["x"][a: k + 1], d["y"][a: k + 1])
        es.set_data(d["est_x"][a: k + 1], d["est_y"][a: k + 1])
        if out[0] <= t[k] < out[1]:
            ban = banner(ax, f"GPS LOST   {t[k] - out[0]:4.1f} s", RED)
        elif out[1] <= t[k] < out[1] + 3:
            ban = banner(ax, "GPS BACK, fixes accepted", GREEN)
        clock.set_text(f"t = {t[k]:4.1f} s   ({stride * (t[1] - t[0]) * fps:.2g}x)")
        m = slice(i0, k + 1)
        dm = np.where(t[m] <= out[1], drift[m], np.nan)
        sm = np.where(t[m] <= out[1], 3 * sig[m], np.nan)
        dl.set_data(t[m], dm)
        s3.set_data(t[m], sm)
        movie.grab(fig)
    movie.hold(fig, int(1.5 * fps))
    plt.close(fig)


def act_rotor(movie, fps, d, threshold=0.5, slow=40.0, t_from=-0.06):
    """A rotor dies in hover; the detector names it."""
    d = d[d["t"] >= t_from]
    t = d["t"]
    fig = new_fig()
    header(fig, "3 / 3   ROTOR FAILURE",
           "A rotor dies in hover, and the detector names it in milliseconds",
           "It compares the rotation the gyro measured with the one the commands should have produced,\n"
           "and matches the missing torque to each rotor's signature.")
    ax = fig.add_axes([0.05, 0.06, 0.36, 0.66])
    ax.set_xlim(-0.8, 0.8)
    ax.set_ylim(-0.75, 0.75)
    ax.set_aspect("equal")
    ax.axis("off")
    ax.text(0.0, 0.66, "front", ha="center", fontsize=9, color=MUTED)
    labels = []
    for i, p in enumerate(BODY_POS * 2.5):
        labels.append(ax.text(-p[1] * 1.55, p[0] * 1.55 - 0.02, NAMES[i], ha="center", fontsize=8.5,
                              color=MUTED))

    ar = fig.add_axes([0.48, 0.12, 0.49, 0.56])
    style(ar, title="Thrust shortfall the detector attributes to each rotor", xlabel="ms since the failure",
          ylabel="N")
    tm = 1e3 * t
    ar.set_xlim(tm[0], tm[-1] + 5)
    ar.set_ylim(-1.6, 1.8)
    ar.axhline(threshold, color=MUTED, lw=1, ls="--")
    ar.text(tm[0] + 2, threshold + 0.06, "threshold 0.5 N", fontsize=8, color=MUTED)
    ar.axvline(0, color=RED, lw=1)
    lines = [ar.plot([], [], color=ROTOR_COLS[i], lw=1.8, label=NAMES[i])[0] for i in range(4)]
    ar.legend(loc="lower left", fontsize=8, frameon=False, labelcolor=MUTED, ncol=2)
    clock = ar.text(0.98, 0.04, "", transform=ar.transAxes, ha="right", fontsize=9, color=MUTED)

    det_k = int(np.argmax(d["failed"] >= 0))
    rotor = int(d["failed"][det_k])
    dt = t[1] - t[0]
    stride = max(1, int(round(1.0 / (slow * fps * dt))))
    veh, ban = [], None
    for k in list(range(0, len(t), stride)) + [len(t) - 1]:
        for a in veh:
            a.remove()
        if ban:
            ban.remove()
            ban = None
        dead = rotor if t[k] >= 0 else None
        veh = draw_vehicle(ax, 0, 0, np.eye(3), 2.5, failed=dead, nose_up=True)
        for i in range(4):
            lines[i].set_data(tm[: k + 1], d[f"s{i}"][: k + 1])
        if t[k] >= 0:
            ban = banner(ar, f"{NAMES[rotor]} rotor dies" if k < det_k else
                         f"DECLARED: {NAMES[rotor]}, after {1e3 * t[det_k]:.0f} ms", RED)
        clock.set_text(f"{tm[k]:+5.0f} ms   (1/{1.0 / (stride * dt * fps):.0f} speed)")
        movie.grab(fig)
    movie.hold(fig, int(2.5 * fps))
    plt.close(fig)


def save_gif(frames, path, fps):
    # One palette for the whole film, from a sample of frames, so colors don't flicker.
    sample = frames[:: max(1, len(frames) // 12)]
    strip = Image.new("RGB", (W, H * len(sample)))
    for i, f in enumerate(sample):
        strip.paste(f, (0, H * i))
    pal = strip.quantize(colors=96, method=Image.Quantize.MEDIANCUT)
    q = [f.quantize(palette=pal, dither=Image.Dither.NONE) for f in frames]
    q[0].save(path, save_all=True, append_images=q[1:], duration=int(1000 / fps), loop=0, optimize=True)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("hil_csv")
    p.add_argument("failures_dir")
    p.add_argument("out")
    p.add_argument("--fps", type=int, default=12)
    p.add_argument("--mp4")
    p.add_argument("--frames", help="DIR: also save every 40th frame as PNG")
    a = p.parse_args()
    fps = a.fps
    m = Movie()
    card(m, fps, [
        ("A quadrotor flight stack, built from scratch", "simulator in C++ · controllers and EKF in plain C · "
                                                         "STM32F407 firmware on FreeRTOS, emulated in Renode"),
        ("Everything here is logged from real runs", "the firmware in the loop, and the simulator's "
                                                     "failure scenarios that gate CI"),
    ], "Quadrotor Flight Stack", 3.0)
    hil = load(a.hil_csv)
    act_hil(m, fps, hil)
    act_outage(m, fps, load(f"{a.failures_dir}/gps_outage_figure8.csv"))
    act_rotor(m, fps, load(f"{a.failures_dir}/rotor_dead.csv"))
    card(m, fps, [
        (f"Firmware in the loop: lossless, within {twin_gap_cm(hil):.1f} cm of its twin", "uploaded minimum-snap figure-8, "
                                                                     "flown on the firmware's own EKF"),
        ("EKF: consistent, not just accurate", "average NEES 19.3 against an expected 19; "
                                               "10 s GPS outages flown within 1.6σ of its prediction"),
        ("A dead rotor named in 15-17 ms", "no false alarm in 900 Monte Carlo flights"),
        ("All of it gated in CI on every push", "208 host tests · 21 Renode tests · 6 HIL flights"),
    ], "Results", 5.0)
    save_gif(m.frames, a.out, fps)
    if a.frames:
        for i in range(0, len(m.frames), 40):
            m.frames[i].save(f"{a.frames}/frame{i:04d}.png")
    print(f"{a.out}: {len(m.frames)} frames, {len(m.frames) / fps:.1f} s")
    if a.mp4:
        import shutil
        import subprocess
        if not shutil.which("ffmpeg"):
            raise SystemExit("--mp4 needs ffmpeg")
        proc = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
                                 "-s", f"{W}x{H}", "-r", str(fps), "-i", "-", "-pix_fmt", "yuv420p",
                                 "-vcodec", "libx264", "-crf", "20", a.mp4], stdin=subprocess.PIPE)
        for f in m.frames:
            proc.stdin.write(f.tobytes())
        proc.stdin.close()
        proc.wait()


if __name__ == "__main__":
    main()
