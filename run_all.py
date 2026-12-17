"""Run the whole design study and write every plot, the animation and summary.json to results/.

    python run_all.py            (about 2-3 minutes on 2 CPU cores)
    python run_all.py --no-video (skip the animation)
"""
from __future__ import annotations

import json
import subprocess
import sys
from multiprocessing import Pool
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.colors import Normalize  # noqa: E402
from mpl_toolkits.mplot3d.art3d import Line3DCollection  # noqa: E402
from scipy.optimize import minimize_scalar  # noqa: E402

from coaster import (REAL_COASTERS, Operation, Train, bank_turns, energy_budget,  # noqa: E402
                     g_forces, make_coaster, real_drop, simulate, smooth)

OUT = Path(__file__).parent / "results"
FT, MPH = 0.3048, 0.44704
BLUE, ORANGE, AQUA, RED, INK, INK2, GRID, AXIS = ("#257de0", "#f47230", "#00b894", "#d63031",
                                                  "#191919", "#666666", "#e7e7e7", "#c2c2c2")

# ------------------------------------------------------------------ requirements
# Design targets (mine), set inside the ASTM F2291 limits as summarized in the README.
REQ = {
    "max_vertical_g": 5.0,    # peak push into the seat (ASTM: about +6 g, only for brief peaks)
    "min_vertical_g": -1.0,   # strongest airtime (ASTM: about -2 g)
    "max_lateral_g": 0.5,     # sideways push (ASTM: about +/-1.5 g)
    "loop_min_g": 0.5,        # upside down at the top of the loop, still pressed into the seat
    "min_speed": 3.0,         # m/s on every crest, so the train can never stall
}
HARD = {"max_vertical_g": 6.0, "min_vertical_g": -2.0, "max_lateral_g": 1.5}
LIFTS = np.arange(40, 57, 1.0)                       # lift heights to try (m)
SHAPES = np.round(np.arange(0.0, 1.01, 0.1), 1)      # loop shapes: 0 = clothoid teardrop ... 1 = circle
SEATS = {"back": 0, "middle": 2, "front": 5}


def style():
    plt.rcParams.update({
        "figure.dpi": 110, "savefig.dpi": 150, "savefig.bbox": "tight", "font.size": 9.5,
        "axes.edgecolor": AXIS, "axes.labelcolor": INK2, "axes.titlecolor": INK,
        "axes.titlesize": 10.5, "axes.titleweight": "bold", "axes.titlelocation": "left",
        "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6,
        "axes.spines.top": False, "axes.spines.right": False,
        "xtick.color": INK2, "ytick.color": INK2, "legend.frameon": False, "legend.fontsize": 8.5,
    })


# ------------------------------------------------------------------ 1. calibration
def drop_speed(args):
    name, drop_ft, mph, angle, lift_mph, mu = args
    tr = real_drop(drop_ft * FT, angle)
    ride = simulate(tr, Train(mu=mu), Operation(chain_speed=lift_mph * MPH))
    return float(ride.v.max())


def calibrate(pool):
    """Find the one friction coefficient that best matches 7 real coasters' published top speeds."""
    published = np.array([c[2] * MPH for c in REAL_COASTERS])

    def predict(mu):
        return np.array(pool.map(drop_speed, [(*c, mu) for c in REAL_COASTERS]))

    def rms(mu):
        return float(np.sqrt(np.mean(((predict(mu) - published) / published) ** 2)))

    mu = float(minimize_scalar(rms, bounds=(0.0, 0.05), method="bounded", options={"xatol": 2e-4}).x)
    pred, pred0 = predict(mu), predict(0.0)
    rows = [{"name": c[0], "drop_ft": c[1], "published_mph": c[2], "predicted_mph": round(p / MPH, 1),
             "no_friction_mph": round(p0 / MPH, 1), "error_pct": round(100 * (p / MPH - c[2]) / c[2], 1)}
            for c, p, p0 in zip(REAL_COASTERS, pred, pred0)]
    return round(mu, 4), rows


# ------------------------------------------------------------------ 2. evaluate one design
def evaluate(lift, shape, mu, keep=False):
    tr = make_coaster(lift, shape)
    ride = simulate(tr, Train(mu=mu))
    res = {"lift_m": float(lift), "loop_shape": float(shape), "completed": bool(ride.completed)}
    if not ride.completed:
        return (res, tr, ride) if keep else res
    bank_turns(tr, ride)
    b0 = tr.span("brakes")[0]
    l0, l1 = tr.span("loop")
    vmax, vmin, lat, loop_min = -9.0, 9.0, 0.0, 9.0
    for car in range(ride.train.n_cars):
        g = g_forces(ride, car)
        gv, gl = smooth(g["vertical"], 0.01), smooth(g["lateral"], 0.01)
        m = (ride.s >= ride.s_free) & (ride.s < b0)
        vmax, vmin = max(vmax, gv[m].max()), min(vmin, gv[m].min())
        lat = max(lat, np.abs(gl[m]).max())
        ml = (g["s"] > l0) & (g["s"] < l1)
        loop_min = min(loop_min, gv[ml].min())
    ms = (ride.s > l0) & (ride.s < b0)
    res.update(max_vertical_g=float(vmax), min_vertical_g=float(vmin), max_lateral_g=float(lat),
               loop_min_g=float(loop_min), min_speed=float(ride.v[ms].min()), top_speed=float(ride.v.max()))
    res["margins_g"] = {
        "peak": REQ["max_vertical_g"] - vmax, "airtime": vmin - REQ["min_vertical_g"],
        "lateral": REQ["max_lateral_g"] - lat, "loop_top": loop_min - REQ["loop_min_g"]}
    res["worst_margin_g"] = float(min(res["margins_g"].values()))
    res["passes"] = bool(res["worst_margin_g"] >= 0 and res["min_speed"] >= REQ["min_speed"])
    res["passes_hard_limits"] = bool(vmax <= HARD["max_vertical_g"] and vmin >= HARD["min_vertical_g"]
                                     and lat <= HARD["max_lateral_g"])
    return (res, tr, ride) if keep else res


def _eval_job(args):
    return evaluate(*args)


# ------------------------------------------------------------------ plots
def plot_calibration(rows, mu):
    fig, ax = plt.subplots(figsize=(6.4, 4.2))
    pub = np.array([r["published_mph"] for r in rows])
    pred = np.array([r["predicted_mph"] for r in rows])
    nof = np.array([r["no_friction_mph"] for r in rows])
    lo, hi = 66, 100
    x = np.linspace(lo, hi, 2)
    ax.fill_between(x, x * 0.95, x * 1.05, color=GRID, alpha=0.8, lw=0, label="±5%")
    ax.plot(x, x, color=AXIS, lw=1)
    ax.scatter(pub, nof, s=28, facecolor="white", edgecolor=INK2, zorder=3, label="No friction or drag")
    ax.scatter(pub, pred, s=36, color=BLUE, zorder=4, label=f"Model (μ = {mu:.3f})")
    labels = {}
    for r, p in zip(rows, pred):
        key = (r["published_mph"], round(float(p)))
        labels.setdefault(key, [r["name"], float(p)])
        if labels[key][0] != r["name"]:
            labels[key][0] += " / " + r["name"]
    for (x, _), (name, y) in labels.items():
        ax.annotate(name, (x, y), xytext=(6, -3), textcoords="offset points", fontsize=7.5, color=INK2)
    ax.set_xlim(lo, hi), ax.set_ylim(lo, hi)
    ax.set_xlabel("Published top speed (mph)"), ax.set_ylabel("Predicted top speed (mph)")
    ax.set_title("Model vs. 7 real coasters' first drops")
    ax.legend(loc="upper left")
    fig.savefig(OUT / "calibration.png")
    plt.close(fig)


def plot_design_map(results, chosen):
    nL, nS = len(LIFTS), len(SHAPES)
    peak = np.full((nS, nL), np.nan)
    ok = np.zeros((nS, nL), bool)
    for r in results:
        i, j = int(np.argmin(abs(SHAPES - r["loop_shape"]))), int(np.argmin(abs(LIFTS - r["lift_m"])))
        if r["completed"]:
            peak[i, j] = r["max_vertical_g"]
            ok[i, j] = r["passes"]
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 4.3), gridspec_kw={"width_ratios": [1.15, 1]})
    im = a1.pcolormesh(LIFTS, SHAPES, peak, cmap="Blues", shading="nearest", vmin=3.5, vmax=8.5)
    a1.contourf(LIFTS, SHAPES, (~ok).astype(float), levels=[0.5, 1.5], colors="none", hatches=["////"])
    a1.contour(LIFTS, SHAPES, ok.astype(float), levels=[0.5], colors=INK, linewidths=1.4)
    a1.plot(chosen["lift_m"], chosen["loop_shape"], marker="*", ms=16, color=ORANGE, mec=INK, mew=0.8)
    a1.set_xlabel("Lift height (m)"), a1.set_ylabel("Loop shape  (0 = clothoid teardrop, 1 = circle)")
    a1.set_title("Design map: peak g, with failing designs hatched")
    a1.grid(False)
    cb = fig.colorbar(im, ax=a1, pad=0.02)
    cb.set_label("Peak vertical g (any seat)")

    box = [REQ["loop_min_g"], 2.2, 3.0, REQ["max_vertical_g"]]
    a2.add_patch(plt.Rectangle((box[0], box[2]), box[1] - box[0], box[3] - box[2], color=AQUA, alpha=0.12, lw=0))
    a2.text(box[0] + 0.05, box[2] + 0.1, "meets both\nloop targets", color=AQUA, fontsize=8.5, va="bottom")
    for shape, col in [(1.0, RED), (0.6, ORANGE), (0.3, BLUE), (0.0, INK)]:
        rs = sorted([r for r in results if r["completed"] and abs(r["loop_shape"] - shape) < 1e-6],
                    key=lambda r: r["lift_m"])
        x = [r["loop_min_g"] for r in rs]
        y = [r["max_vertical_g"] for r in rs]
        name = "circle" if shape == 1 else ("clothoid teardrop" if shape == 0 else f"shape {shape}")
        a2.plot(x, y, "-o", ms=3, color=col, label=name)
        a2.annotate(f"{rs[-1]['lift_m']:.0f} m", (x[-1], y[-1]), xytext=(4, 0), textcoords="offset points",
                    fontsize=7, color=col)
    a2.axhline(HARD["max_vertical_g"], color=RED, ls=":", lw=1)
    a2.text(2.15, HARD["max_vertical_g"] - 0.1, "ASTM brief-peak\nlimit, about 6 g", color=RED, fontsize=7.5,
            ha="right", va="top")
    a2.set_xlim(-1.0, 2.2), a2.set_ylim(3.0, 8.6)
    a2.set_xlabel("Lowest g in the loop (want ≥ +0.5: pressed into the seat upside down)")
    a2.set_ylabel("Peak g (want ≤ 5)")
    a2.set_title("Why the loop can't be a circle")
    a2.legend(loc="upper left", title="each line: lift 40 → 56 m", title_fontsize=7.5)
    fig.tight_layout()
    fig.savefig(OUT / "design_map.png")
    plt.close(fig)


def plot_loops(lift, chosen_shape, mu):
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 4.2), gridspec_kw={"width_ratios": [1, 1.5]})
    for shape, col, name in [(1.0, RED, "Circle"), (chosen_shape, BLUE, "Chosen clothoid loop")]:
        res, tr, ride = evaluate(lift, shape, mu, keep=True)
        m = tr.section("loop")
        P = tr.P[m]
        a1.plot(P[:, 0] - P[0, 0], P[:, 2], color=col, lw=2, label=name)
        g = g_forces(ride, SEATS["front"])
        gv = smooth(g["vertical"], 0.01)
        l0, l1 = tr.span("loop")
        sel = (g["s"] > l0 - 15) & (g["s"] < l1 + 15)
        a2.plot(g["s"][sel] - l0, gv[sel], color=col, lw=1.8,
                label=f"{name}: peak {gv[sel].max():.1f} g, top {gv[(g['s'] > l0) & (g['s'] < l1)].min():+.1f} g")
    a1.set_aspect("equal")
    a1.set_ylim(0, 40)
    a1.set_xlabel("Distance (m)"), a1.set_ylabel("Height (m)")
    a1.set_title("Same 30 m loop, two shapes")
    a1.legend(loc="upper left", fontsize=8, ncol=2)
    a2.axhline(REQ["max_vertical_g"], color=INK2, ls="--", lw=1)
    a2.axhline(REQ["loop_min_g"], color=INK2, ls="--", lw=1)
    a2.text(0.99, REQ["max_vertical_g"] + 0.1, "target: at most +5 g", fontsize=7.5, color=INK2,
            ha="right", transform=a2.get_yaxis_transform())
    a2.text(0.99, REQ["loop_min_g"] - 0.35, "target: at least +0.5 g in the loop", fontsize=7.5, color=INK2,
            ha="right", transform=a2.get_yaxis_transform())
    a2.set_xlabel("Distance from loop entry (m)"), a2.set_ylabel("Vertical g, front seat")
    a2.set_title(f"Front seat through the loop ({lift:.0f} m lift)")
    a2.set_ylim(0, 7.6)
    a2.legend(loc="upper right", fontsize=8)
    fig.tight_layout()
    fig.savefig(OUT / "loop_shapes.png")
    plt.close(fig)


def plot_ride(tr, ride, flat_lateral):
    fig, axs = plt.subplots(3, 1, figsize=(10, 7.6), sharex=True,
                            gridspec_kw={"height_ratios": [1, 1.4, 1]})
    t = ride.t
    sections = [("lift", "Lift"), ("drop", "Drop"), ("loop", "Loop"), ("hill", "Airtime hill"),
                ("turn", "Banked turn"), ("hop", "Hops"), ("brakes", "Brakes")]
    centre_tag = tr.tag[np.clip(np.searchsorted(tr.s, ride.s), 0, len(tr.s) - 1)]
    for ax in axs:
        for k, (tag, _) in enumerate(sections):
            m = centre_tag == tag
            if m.any() and k % 2 == 0:
                ax.axvspan(t[m][0], t[m][-1], color=GRID, alpha=0.45, lw=0)
    for tag, name in sections:
        m = centre_tag == tag
        if m.any():
            axs[0].text((t[m][0] + t[m][-1]) / 2, 1.02, name, transform=axs[0].get_xaxis_transform(),
                        ha="center", fontsize=7.5, color=INK2)
    axs[0].plot(t, ride.v * 3.6, color=INK, lw=1.4)
    axs[0].set_ylabel("Speed (km/h)")
    for seat, col in [("front", BLUE), ("back", ORANGE)]:
        g = g_forces(ride, SEATS[seat])
        axs[1].plot(t, smooth(g["vertical"], 0.01), color=col, lw=1.1, label=f"{seat} seat")
    axs[1].axhline(REQ["max_vertical_g"], color=INK2, ls="--", lw=0.9)
    axs[1].axhline(REQ["min_vertical_g"], color=INK2, ls="--", lw=0.9)
    axs[1].axhline(0, color=AXIS, lw=0.8)
    axs[1].set_ylabel("Vertical g")
    axs[1].legend(loc="upper right", ncol=2)
    g = g_forces(ride, SEATS["middle"])
    axs[2].plot(t, flat_lateral, color=RED, lw=1.1, label="if the turn were flat")
    axs[2].plot(t, smooth(g["lateral"], 0.01), color=BLUE, lw=1.3, label="banked turn (as designed)")
    axs[2].axhline(REQ["max_lateral_g"], color=INK2, ls="--", lw=0.9)
    axs[2].axhline(-REQ["max_lateral_g"], color=INK2, ls="--", lw=0.9)
    axs[2].set_ylabel("Sideways g")
    axs[2].set_xlabel("Time (s)")
    axs[2].legend(loc="upper left")
    axs[0].set_xlim(t[0], t[-1])
    fig.suptitle("The chosen design, start to finish", x=0.01, ha="left", fontweight="bold", fontsize=11)
    fig.tight_layout()
    fig.savefig(OUT / "ride_forces.png")
    plt.close(fig)


def speed_along_track(tr, ride):
    order = np.argsort(ride.s)
    return np.interp(tr.s, ride.s[order], ride.v[order])


SPEED_CMAP = matplotlib.colors.LinearSegmentedColormap.from_list(
    "speed", matplotlib.colormaps["plasma"](np.linspace(0.0, 0.82, 256)))


def draw_track(ax, tr, speed, lw=2.6):
    P = tr.P
    Q = P[::5]
    seg = np.stack([Q[:-1], Q[1:]], axis=1)
    lc = Line3DCollection(seg, cmap=SPEED_CMAP, norm=Normalize(0, speed.max() * 3.6), linewidths=lw,
                          capstyle="round")
    lc.set_array(speed[::5][:-1] * 3.6)
    ax.add_collection3d(lc)
    # support columns every 12 m where the track is above 4 m
    for i in range(0, len(P), 120):
        if P[i, 2] > 4 and tr.U[i, 2] > 0.3:
            ax.plot([P[i, 0]] * 2, [P[i, 1]] * 2, [0, P[i, 2] - 0.5], color="#b9b9b9", lw=0.6)
    lo, hi = P.min(axis=0), P.max(axis=0)
    ax.set_xlim(lo[0] - 5, hi[0] + 5), ax.set_ylim(lo[1] - 5, hi[1] + 5), ax.set_zlim(0, hi[2] + 3)
    ax.set_box_aspect((hi[0] - lo[0] + 10, hi[1] - lo[1] + 10, hi[2] + 3))
    ax.set_xlabel("x (m)", labelpad=18), ax.set_ylabel("y (m)", labelpad=6), ax.set_zlabel("z (m)", labelpad=2)
    ax.tick_params(labelsize=7)
    for pane in (ax.xaxis.pane, ax.yaxis.pane, ax.zaxis.pane):
        pane.set_facecolor("white"), pane.set_edgecolor(GRID)
    return lc


def plot_layout(tr, ride):
    speed = speed_along_track(tr, ride)
    fig = plt.figure(figsize=(11, 5.4))
    ax = fig.add_axes([-0.1, -0.42, 1.12, 1.85], projection="3d")   # big axes: the 3D box fills the figure
    lc = draw_track(ax, tr, speed)
    ax.view_init(elev=27, azim=-52)
    fig.text(0.01, 0.95, "Track layout, coloured by speed", fontsize=11, fontweight="bold", color=INK)
    cax = fig.add_axes([0.03, 0.86, 0.22, 0.025])
    cb = fig.colorbar(lc, cax=cax, orientation="horizontal")
    cb.set_label("Speed (km/h)", fontsize=8.5)
    with plt.rc_context({"savefig.bbox": "standard"}):   # the 3D axes is bigger than the figure on purpose
        fig.savefig(OUT / "layout.png")
    plt.close(fig)


def make_animation(tr, ride, path_mp4: Path, path_gif: Path | None, max_frames: int | None = None):
    """3D ride view plus live g-force readouts. Lift shown 8x fast, the rest 2.5x."""
    from matplotlib.animation import FFMpegWriter
    speed = speed_along_track(tr, ride)
    t = ride.t
    t_free = t[np.argmax(ride.s >= ride.s_free)]
    fps = 12
    frames_t = np.concatenate([np.arange(0, t_free, 8 / fps), np.arange(t_free, t[-1], 2.5 / fps)])
    gfront = smooth(g_forces(ride, SEATS["front"])["vertical"], 0.01)
    gback = smooth(g_forces(ride, SEATS["back"])["vertical"], 0.01)

    fig = plt.figure(figsize=(12, 5.4), facecolor="white")
    ax = fig.add_axes([-0.04, -0.28, 0.76, 1.5], projection="3d")   # big axes so the 3D box fills its panel
    draw_track(ax, tr, speed, lw=2.0)
    ax.view_init(elev=27, azim=-52)
    fig.text(0.01, 0.95, "Ride animation", fontsize=11, fontweight="bold", color=INK)
    train_line, = ax.plot([], [], [], color=INK, lw=6, solid_capstyle="round", zorder=10)
    front_dot, = ax.plot([], [], [], "o", color="white", mec=INK, mew=1.5, ms=7, zorder=11)
    a_g = fig.add_axes([0.765, 0.42, 0.22, 0.44], zorder=5)
    a_g.plot(t, gfront, color=BLUE, lw=0.9, label="front seat")
    a_g.plot(t, gback, color=ORANGE, lw=0.9, label="back seat")
    a_g.axhline(REQ["max_vertical_g"], color=INK2, ls="--", lw=0.8)
    a_g.axhline(REQ["min_vertical_g"], color=INK2, ls="--", lw=0.8)
    a_g.set_ylim(-1.5, 5.5), a_g.set_xlim(t[0], t[-1])
    a_g.set_xlabel("Time (s)", fontsize=8), a_g.set_title("Vertical g", fontsize=9.5)
    a_g.legend(loc="upper right", fontsize=7)
    cursor = a_g.axvline(0, color=INK, lw=1)
    txt = fig.text(0.765, 0.12, "", fontsize=11, color=INK, family="monospace", zorder=6)
    fig.text(0.765, 0.04, "Lift shown 8x speed, rest 2.5x", fontsize=7.5, color=INK2, zorder=6)

    def draw(tf):
        i = min(np.searchsorted(t, tf), len(t) - 1)
        sc = ride.s[i] + ride.train.offsets
        P = tr.at(sc, "P")
        train_line.set_data_3d(P[:, 0], P[:, 1], P[:, 2] + 0.6)
        front_dot.set_data_3d(P[-1:, 0], P[-1:, 1], P[-1:, 2] + 0.6)
        cursor.set_xdata([t[i], t[i]])
        txt.set_text(f"speed  {ride.v[i] * 3.6:5.1f} km/h\nfront  {gfront[i]:+5.2f} g\nback   {gback[i]:+5.2f} g")

    writer = FFMpegWriter(fps=fps, codec="libx264", bitrate=2400,
                          extra_args=["-pix_fmt", "yuv420p", "-preset", "veryfast"])
    if max_frames:
        frames_t = frames_t[:max_frames]
    with writer.saving(fig, str(path_mp4), dpi=110):
        for k, tf in enumerate(frames_t):
            if k % 4 == 0:
                ax.view_init(elev=27, azim=-52 + 10 * np.sin(2 * np.pi * k / len(frames_t)))
            draw(tf)
            writer.grab_frame()
    plt.close(fig)
    if path_gif is None:
        return
    # short preview GIF: from the top of the lift through the loop and airtime hill
    start = len(np.arange(0, t_free, 8 / fps)) / fps - 0.5
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-ss", f"{start:.2f}", "-t", "9", "-i", str(path_mp4),
                    "-vf", "fps=10,scale=720:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=96[p];"
                           "[b][p]paletteuse=dither=bayer:bayer_scale=4", str(path_gif)], check=True)


# ------------------------------------------------------------------ main
def main(video=True):
    OUT.mkdir(exist_ok=True)
    style()
    with Pool(2) as pool:
        mu, calib = calibrate(pool)
        print(f"fitted mu = {mu}")
        for r in calib:
            print(f"  {r['name']:<18} published {r['published_mph']} mph  model {r['predicted_mph']}  ({r['error_pct']:+.1f}%)")
        jobs = [(L, S, mu) for S in SHAPES for L in LIFTS]
        results = pool.map(_eval_job, jobs)

    passing = [r for r in results if r.get("passes")]
    # Most robust design: the biggest margin to its closest limit. Ties (within 0.01 g) go to
    # the smoother ride (lower peak g), then the lower, cheaper lift.
    chosen = max(passing, key=lambda r: (round(r["worst_margin_g"], 2), -r["max_vertical_g"], -r["lift_m"]))
    lift, shape = chosen["lift_m"], chosen["loop_shape"]
    print(f"{len(passing)} of {len(results)} designs pass; chosen lift {lift} m, loop shape {shape}, "
          f"worst margin {chosen['worst_margin_g']:.2f} g")

    # circle loop: lowest lift that keeps riders in their seats at the top, and what it costs at the entry
    circles = sorted([r for r in results if r["completed"] and r["loop_shape"] == 1.0 and r["loop_min_g"] >= REQ["loop_min_g"]],
                     key=lambda r: r["lift_m"])
    circle_best = circles[0] if circles else None

    # robustness: friction 25% lower / higher than the fitted value
    robust = {}
    for name, m in [("friction_-25pct", mu * 0.75), ("friction_+25pct", mu * 1.25)]:
        r = evaluate(lift, shape, m)
        robust[name] = {k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items() if k != "margins_g"}

    res, tr, ride = evaluate(lift, shape, mu, keep=True)
    # same ride with a flat turn, to show what banking does
    bank = tr.bank.copy()
    tr.bank[:] = 0.0
    flat_lat = smooth(g_forces(ride, SEATS["middle"])["lateral"], 0.01)
    tr.bank[:] = bank
    e = energy_budget(ride)
    e0 = e["height_and_speed"][0]
    turn = tr.section("turn")
    seat_rows = {}
    for seat, car in SEATS.items():
        g = g_forces(ride, car)
        gv = smooth(g["vertical"], 0.01)
        m = (ride.s >= ride.s_free) & (ride.s < tr.span("brakes")[0])
        seat_rows[seat] = {"max_vertical_g": round(float(gv[m].max()), 2),
                           "min_vertical_g": round(float(gv[m].min()), 2)}

    plot_calibration(calib, mu)
    plot_design_map(results, chosen)
    plot_loops(lift, shape, mu)
    plot_ride(tr, ride, flat_lat)
    plot_layout(tr, ride)

    def rnd(d):
        return {k: (round(v, 3) if isinstance(v, float) else (rnd(v) if isinstance(v, dict) else v)) for k, v in d.items()}

    summary = {
        "requirements": REQ, "astm_style_limits": HARD,
        "calibration": {"fitted_mu": mu, "coasters": calib,
                        "rms_error_pct": round(float(np.sqrt(np.mean([r["error_pct"] ** 2 for r in calib]))), 2)},
        "designs_tried": len(results), "designs_passing": len(passing),
        "chosen": rnd(chosen),
        "chosen_by_seat": seat_rows,
        "chosen_ride": {
            "track_length_m": round(tr.length, 1), "ride_time_s": round(float(ride.t[-1]), 1),
            "top_speed_kmh": round(float(ride.v.max() * 3.6), 1),
            "turn_bank_max_deg": round(float(np.degrees(np.abs(tr.bank[turn]).max())), 1),
            "turn_lateral_g_if_flat": round(float(np.abs(flat_lat).max()), 2),
            "energy_after_lift_to_wheels_pct": round(100 * float(e["wheels"][-1] / e0), 1),
            "energy_after_lift_to_air_pct": round(100 * float(e["air"][-1] / e0), 1),
            "energy_after_lift_to_brakes_pct": round(100 * float(e["brakes"][-1] / e0), 1),
        },
        "circle_loop_lowest_working_lift": rnd(circle_best) if circle_best else None,
        "robustness": robust,
        "sweep": [rnd(r) for r in results],
    }
    (OUT / "summary.json").write_text(json.dumps(summary, indent=1))
    print(json.dumps({k: v for k, v in summary.items() if k != "sweep"}, indent=1))

    if video:
        make_animation(tr, ride, OUT / "ride.mp4", OUT / "ride_preview.gif")


if __name__ == "__main__":
    main(video="--no-video" not in sys.argv)
