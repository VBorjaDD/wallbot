"""Day-0 demo: workspace analysis + both painting modes on a 4 x 2.5 m wall.

Run from the repo root::

    python -m wallbot.demo

Prints workspace statistics, a flat-mode coverage plan around a window
keep-out, and a mural-mode halftone plan of a built-in synthetic test image
(generated programmatically — no binary assets in the repo). If matplotlib is
installed (``pip install -e ".[viz]"``), saves a three-panel figure to
``out/demo.png``.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np

from . import kinematics as kin
from . import pathplan as pp

# --- Demo scenario: a typical living-room wall -----------------------------
WALL_W = 4.0  # anchor span [m]
WALL_H = 2.5  # wall height below anchors [m]
GONDOLA_MASS = 1.5  # kg, printed gondola + airbrush + hose share
T_MIN = 2.0  # N, below this the slack belt sags and sways
T_MAX = 60.0  # N, ~NEMA17 holding torque on a 20T GT2 pulley
SPEED = 0.05  # m/s (50 mm/s) painting/travel speed
DOT_TIME = 0.15  # s per airbrush dot (open-spray-close)

# Plot colors (validated palette; see docs of the dataviz tokens used).
_INK = "#0b0b0b"
_INK_2 = "#52514e"
_MUTED = "#898781"
_GRID = "#e1e0d9"
_BASE = "#c3c2b7"
_SURFACE = "#fcfcfb"
_BLUE = "#2a78d6"  # paint strokes
_BLUE_LIGHT = "#86b6ef"  # feasible region fill
_NEUTRAL = "#f0efec"  # infeasible region fill
_ORANGE = "#ec835a"  # keep-out (with hatch + direct label)


def synthetic_image(rows: int = 64, cols: int = 100) -> np.ndarray:
    """Synthetic grayscale landscape ("sun over hills") for the mural demo.

    Generated from smooth functions so the repo ships no binary assets.
    Returns brightness in [0, 1], shape (rows, cols).
    """
    yy, xx = np.mgrid[0.0:1.0:complex(0, rows), 0.0:1.0:complex(0, cols)]
    sky = 0.30 + 0.55 * xx  # brightens toward the right
    sun = 0.45 * np.exp(-(((xx - 0.72) ** 2 + (yy - 0.28) ** 2) / 0.012))
    img = sky + sun
    ridge = 0.62 + 0.10 * np.sin(2.0 * np.pi * (1.7 * xx + 0.13)) + 0.05 * np.sin(
        2.0 * np.pi * (3.3 * xx + 0.55)
    )
    hills = yy > ridge
    img[hills] = 0.16 + 0.10 * (yy[hills] - ridge[hills])
    return np.clip(img, 0.0, 1.0)


def _fmt_minutes(seconds: float) -> str:
    return f"{seconds / 60.0:.1f} min"


def main(save_plot: bool = True) -> None:
    rig = kin.Rig(width=WALL_W)

    # --- 1. Workspace ------------------------------------------------------
    ws = kin.workspace_grid(
        rig, height=WALL_H, mass=GONDOLA_MASS, t_min=T_MIN, t_max=T_MAX, pitch=0.02
    )
    corners = np.array([[0.05, WALL_H - 0.05], [WALL_W - 0.05, WALL_H - 0.05]])
    max_belt = float(kin.ik(corners, rig).max())
    print(f"wall: {WALL_W:.1f} x {WALL_H:.1f} m, gondola {GONDOLA_MASS:.1f} kg, "
          f"tension band [{T_MIN:.0f}, {T_MAX:.0f}] N")
    print(f"  usable workspace: {ws.fraction:.1%} of the wall")
    print(f"  infeasible strip below anchors at mid-span: {ws.top_margin() * 100:.0f} cm "
          f"(mount anchors above the paint zone)")
    print(f"  longest belt run to a bottom corner: {max_belt:.2f} m "
          f"(buy >= {int(np.ceil(2 * max_belt)) + 2} m of GT2)")

    # --- 2. Flat mode: wall with one window keep-out ------------------------
    region = pp.Rect(0.25, 0.30, 3.75, 2.35)
    window = pp.Rect(2.40, 0.70, 3.40, 1.90)
    tool_w = 0.15
    strokes = pp.plan_flat(region, tool_w, keepouts=[window])
    stats = pp.path_stats(strokes)
    cover = pp.coverage_fraction(strokes, region, tool_w, keepouts=[window], pitch=0.025)
    samples = pp.sample_strokes(strokes, step=0.01)
    ok = kin.feasible(samples, rig, GONDOLA_MASS, t_min=T_MIN, t_max=T_MAX)
    print(f"\nflat mode: region {region.width:.2f} x {region.height:.2f} m, "
          f"tool {tool_w * 1000:.0f} mm, 1 window keep-out")
    print(f"  strokes: {stats.n_strokes}, paint {stats.paint_length:.1f} m, "
          f"travel {stats.travel_length:.1f} m")
    print(f"  coverage of free area: {cover:.1%}")
    print(f"  est. time at {SPEED * 1000:.0f} mm/s: {_fmt_minutes(stats.duration(SPEED))}")
    print(f"  tension-feasible path samples: {int(ok.sum())}/{len(ok)}")

    # --- 3. Mural mode: synthetic image -> halftone dots --------------------
    img = synthetic_image()
    mural = pp.plan_mural(img, wall_width=1.20, pitch=0.012, origin=(0.50, 0.70))
    raster_pts = pp.dots_to_points(mural.dots, mural.pitch, mural.origin)
    raster_len = float(np.linalg.norm(np.diff(raster_pts, axis=0), axis=1).sum())
    mural_ok = kin.feasible(mural.points, rig, GONDOLA_MASS, t_min=T_MIN, t_max=T_MAX)
    mean_in = float(img.mean())
    mean_out = 1.0 - float(mural.dots.mean())
    print(f"\nmural mode: {mural.size[0]:.2f} x {mural.size[1]:.2f} m at "
          f"{mural.pitch * 1000:.0f} mm dot pitch")
    print(f"  dots: {mural.n_dots} ({mural.dots.mean():.1%} ink coverage)")
    print(f"  mean brightness: image {mean_in:.3f} -> halftone {mean_out:.3f}")
    print(f"  travel: {mural.travel_length:.1f} m ordered "
          f"(raster order: {raster_len:.1f} m, {raster_len / mural.travel_length:.1f}x more)")
    print(f"  est. time at {SPEED * 1000:.0f} mm/s + {DOT_TIME * 1000:.0f} ms/dot: "
          f"{_fmt_minutes(mural.duration(SPEED, DOT_TIME))}")
    print(f"  tension-feasible dots: {int(mural_ok.sum())}/{mural.n_dots}")

    # --- 4. Plot (optional) --------------------------------------------------
    if save_plot:
        _plot(ws, region, window, strokes, mural)


def _plot(ws, region, window, strokes, mural) -> None:
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib.colors import ListedColormap
        from matplotlib.lines import Line2D
        from matplotlib.patches import Patch, Rectangle
    except ImportError:
        print('\n(no matplotlib -> skipping plot; pip install -e ".[viz]")')
        return

    plt.rcParams.update({
        "figure.facecolor": _SURFACE,
        "axes.facecolor": _SURFACE,
        "axes.edgecolor": _BASE,
        "axes.labelcolor": _INK_2,
        "text.color": _INK,
        "xtick.color": _MUTED,
        "ytick.color": _MUTED,
        "font.size": 9,
        "axes.titlesize": 10,
    })

    fig, axes = plt.subplots(1, 3, figsize=(13.0, 4.0), layout="constrained")
    for ax in axes:
        ax.set_aspect("equal")
        ax.spines[["top", "right"]].set_visible(False)

    # Panel 1: workspace feasibility
    ax = axes[0]
    ax.imshow(ws.mask, cmap=ListedColormap([_NEUTRAL, _BLUE_LIGHT]),
              extent=ws.extent, interpolation="nearest", vmin=0, vmax=1)
    ax.plot([0, WALL_W], [0, 0], marker="v", color=_INK, linestyle="none", ms=7)
    ax.set_title(f"tension-feasible workspace ({ws.fraction:.0%} of wall)")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m], down")
    ax.legend(handles=[
        Patch(facecolor=_BLUE_LIGHT, label="feasible"),
        Patch(facecolor=_NEUTRAL, label="infeasible"),
        Line2D([], [], marker="v", color=_INK, linestyle="none", label="anchors"),
    ], loc="lower center", frameon=False, ncols=3, fontsize=8)

    # Panel 2: flat-mode plan
    ax = axes[1]
    prev_end = None
    for s in strokes:
        ax.plot(s[:, 0], s[:, 1], color=_BLUE, lw=1.0, solid_capstyle="round")
        if prev_end is not None:
            ax.plot([prev_end[0], s[0, 0]], [prev_end[1], s[0, 1]],
                    color=_MUTED, lw=0.8, ls=(0, (3, 3)))
        prev_end = s[-1]
    ax.add_patch(Rectangle((region.x0, region.y0), region.width, region.height,
                           fill=False, edgecolor=_GRID, lw=1.0))
    ax.add_patch(Rectangle((window.x0, window.y0), window.width, window.height,
                           facecolor="none", edgecolor=_ORANGE, lw=1.4, hatch="//"))
    ax.annotate("keep-out", (window.x0 + window.width / 2, window.y0 + window.height / 2),
                ha="center", va="center", color=_INK_2, fontsize=8,
                bbox=dict(boxstyle="round,pad=0.25", fc=_SURFACE, ec="none", alpha=0.9))
    ax.set_xlim(-0.1, WALL_W + 0.1)
    ax.set_ylim(WALL_H + 0.1, -0.1)
    ax.set_title("flat mode: boustrophedon + keep-out")
    ax.set_xlabel("x [m]")
    ax.legend(handles=[
        Line2D([], [], color=_BLUE, lw=1.2, label="paint"),
        Line2D([], [], color=_MUTED, lw=0.9, ls=(0, (3, 3)), label="travel"),
    ], loc="lower center", frameon=False, ncols=2, fontsize=8)

    # Panel 3: mural halftone preview
    ax = axes[2]
    ax.scatter(mural.points[:, 0], mural.points[:, 1], s=1.1, c=_INK, marker="o",
               linewidths=0)
    mw, mh = mural.size
    ax.add_patch(Rectangle(mural.origin, mw, mh, fill=False, edgecolor=_GRID, lw=1.0))
    ax.set_xlim(mural.origin[0] - 0.1, mural.origin[0] + mw + 0.1)
    ax.set_ylim(mural.origin[1] + mh + 0.1, mural.origin[1] - 0.1)
    ax.set_title(f"mural mode: {mural.n_dots} airbrush dots")
    ax.set_xlabel("x [m]")

    fig.suptitle("wallbot — day-0 planner output (4.0 x 2.5 m wall)", color=_INK)
    out = Path("out")
    out.mkdir(exist_ok=True)
    fig.savefig(out / "demo.png", dpi=160)
    plt.close(fig)
    print(f"\nplot saved to {out / 'demo.png'}")


if __name__ == "__main__":
    main()
