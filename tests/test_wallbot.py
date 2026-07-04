"""Tests for wallbot kinematics and path planning."""

import numpy as np
import pytest

from wallbot import kinematics as kin
from wallbot import pathplan as pp

RIG = kin.Rig(width=4.0)
WALL_H = 2.5
MASS = 1.5
T_MIN = 2.0
T_MAX = 60.0


# ---------------------------------------------------------------------------
# Kinematics
# ---------------------------------------------------------------------------


def test_ik_fk_roundtrip():
    rng = np.random.default_rng(0)
    pts = np.stack(
        [rng.uniform(0.05, 3.95, size=500), rng.uniform(0.05, WALL_H, size=500)],
        axis=-1,
    )
    back = kin.fk(kin.ik(pts, RIG), RIG)
    assert np.allclose(back, pts, atol=1e-9)


def test_fk_ik_roundtrip_lengths():
    rng = np.random.default_rng(1)
    pts = np.stack(
        [rng.uniform(0.1, 3.9, size=200), rng.uniform(0.1, WALL_H, size=200)],
        axis=-1,
    )
    lengths = kin.ik(pts, RIG)
    again = kin.ik(kin.fk(lengths, RIG), RIG)
    assert np.allclose(again, lengths, atol=1e-9)


def test_fk_rejects_impossible_lengths():
    with pytest.raises(ValueError):
        kin.fk([1.0, 1.0], RIG)  # L1 + L2 < W: circles cannot intersect


def test_jacobian_matches_finite_differences():
    eps = 1e-7
    for p in ([1.3, 0.9], [3.2, 2.1], [0.4, 0.2]):
        p = np.asarray(p)
        j = kin.jacobian(p, RIG)
        for k in range(2):
            dp = np.zeros(2)
            dp[k] = eps
            fd = (kin.ik(p + dp, RIG) - kin.ik(p - dp, RIG)) / (2 * eps)
            assert np.allclose(j[:, k], fd, atol=1e-6)


def test_tensions_satisfy_static_equilibrium():
    rng = np.random.default_rng(2)
    g = kin.STANDARD_GRAVITY
    pts = np.stack(
        [rng.uniform(0.2, 3.8, size=100), rng.uniform(0.1, WALL_H, size=100)],
        axis=-1,
    )
    t = kin.tensions(pts, RIG, MASS)
    x, y = pts[..., 0], pts[..., 1]
    ls = kin.ik(pts, RIG)
    u1 = np.stack([-x, -y], axis=-1) / ls[..., :1]
    u2 = np.stack([RIG.width - x, -y], axis=-1) / ls[..., 1:]
    residual = t[..., :1] * u1 + t[..., 1:] * u2 + np.array([0.0, MASS * g])
    assert np.allclose(residual, 0.0, atol=1e-9)
    assert np.all(t > 0.0)  # inside the span both belts pull


def test_workspace_flags_corners_infeasible_center_feasible():
    corners = np.array(
        [[0.0, 0.0], [RIG.width, 0.0], [0.0, WALL_H], [RIG.width, WALL_H]]
    )
    ok = kin.feasible(corners, RIG, MASS, t_min=T_MIN, t_max=T_MAX)
    assert not ok.any(), "wall corners must be tension-infeasible"
    assert kin.feasible([RIG.width / 2, WALL_H / 2], RIG, MASS, t_min=T_MIN, t_max=T_MAX)


def test_workspace_fraction_is_meaningful():
    ws = kin.workspace_grid(RIG, WALL_H, MASS, t_min=T_MIN, t_max=T_MAX, pitch=0.05)
    assert 0.5 < ws.fraction < 1.0  # usable, but not the whole wall
    assert 0.0 < ws.top_margin() < WALL_H


# ---------------------------------------------------------------------------
# Flat mode
# ---------------------------------------------------------------------------


REGION = pp.Rect(0.0, 0.0, 2.0, 1.5)
KEEPOUT = pp.Rect(0.8, 0.5, 1.3, 1.0)
TOOL_W = 0.1


def test_boustrophedon_covers_free_area():
    strokes = pp.plan_flat(REGION, TOOL_W, keepouts=[KEEPOUT])
    pitch = 0.05
    xs = np.arange(REGION.x0 + pitch / 2, REGION.x1, pitch)
    ys = np.arange(REGION.y0 + pitch / 2, REGION.y1, pitch)
    gx, gy = np.meshgrid(xs, ys)
    pts = np.stack([gx.ravel(), gy.ravel()], axis=-1)
    free = ~KEEPOUT.contains(pts)
    d = pp.min_dist_to_strokes(pts[free], strokes)
    assert np.all(d <= TOOL_W), (
        f"uncovered free points: worst distance {d.max():.4f} m > tool width"
    )
    # Stronger, square-footprint guarantee (w/sqrt(2) Euclidean bound).
    cover = pp.coverage_fraction(strokes, REGION, TOOL_W, keepouts=[KEEPOUT], pitch=pitch)
    assert cover >= 0.999


def test_boustrophedon_respects_keepout():
    strokes = pp.plan_flat(REGION, TOOL_W, keepouts=[KEEPOUT])
    samples = pp.sample_strokes(strokes, step=0.005)
    # No tool-centre sample may come closer than w/2 to the keep-out.
    forbidden = KEEPOUT.inflate(TOOL_W / 2 - 1e-9)
    assert not forbidden.contains(samples).any()


def test_boustrophedon_stays_inside_region():
    strokes = pp.plan_flat(REGION, TOOL_W, keepouts=[KEEPOUT])
    samples = pp.sample_strokes(strokes, step=0.005)
    core = pp.Rect(
        REGION.x0 + TOOL_W / 2 - 1e-9,
        REGION.y0 + TOOL_W / 2 - 1e-9,
        REGION.x1 - TOOL_W / 2 + 1e-9,
        REGION.y1 - TOOL_W / 2 + 1e-9,
    )
    assert core.contains(samples).all()


def test_plan_flat_without_keepouts_covers_everything():
    strokes = pp.plan_flat(REGION, TOOL_W)
    cover = pp.coverage_fraction(strokes, REGION, TOOL_W, pitch=0.05)
    assert cover == 1.0


def test_plan_flat_rejects_too_small_region():
    with pytest.raises(ValueError):
        pp.plan_flat(pp.Rect(0, 0, 0.05, 1.0), TOOL_W)


def test_path_stats_counts_paint_and_travel():
    strokes = [np.array([[0.0, 0.0], [1.0, 0.0]]), np.array([[1.0, 1.0], [0.0, 1.0]])]
    stats = pp.path_stats(strokes)
    assert stats.n_strokes == 2
    assert stats.paint_length == pytest.approx(2.0)
    assert stats.travel_length == pytest.approx(1.0)
    assert stats.duration(0.05) == pytest.approx(60.0)


# ---------------------------------------------------------------------------
# Mural mode
# ---------------------------------------------------------------------------


def test_dither_preserves_mean_brightness():
    gray = np.tile(np.linspace(0.05, 0.95, 64), (64, 1))
    dots = pp.dither_floyd_steinberg(gray)
    brightness = 1.0 - dots.mean()
    assert abs(brightness - gray.mean()) < 0.05


def test_dither_extremes():
    assert not pp.dither_floyd_steinberg(np.ones((16, 16))).any()  # white: no dots
    assert pp.dither_floyd_steinberg(np.zeros((16, 16))).all()  # black: all dots


def test_dots_to_points_geometry():
    dots = np.zeros((2, 3), dtype=bool)
    dots[1, 2] = True
    pts = pp.dots_to_points(dots, pitch=0.01, origin=(1.0, 2.0))
    assert pts.shape == (1, 2)
    assert pts[0] == pytest.approx([1.0 + 2.5 * 0.01, 2.0 + 1.5 * 0.01])


def test_order_dots_is_permutation_and_shortens_travel():
    rng = np.random.default_rng(3)
    pts = rng.uniform(0.0, 1.0, size=(300, 2))
    ordered = pp.order_dots(pts, start=(0.0, 0.0))
    # Same multiset of points.
    assert np.allclose(
        np.sort(pts.view(complex).ravel()), np.sort(ordered.view(complex).ravel())
    )
    raw = np.linalg.norm(np.diff(pts, axis=0), axis=1).sum()
    opt = np.linalg.norm(np.diff(ordered, axis=0), axis=1).sum()
    assert opt < raw


def test_plan_mural_end_to_end():
    gray = np.tile(np.linspace(0.2, 0.8, 50), (30, 1))
    plan = pp.plan_mural(gray, wall_width=0.5, pitch=0.01, origin=(0.5, 0.5))
    assert plan.dots.shape[1] == 50
    assert plan.n_dots == int(plan.dots.sum())
    assert plan.points.shape == (plan.n_dots, 2)
    # All dots inside the mural rectangle.
    w, h = plan.size
    box = pp.Rect(0.5, 0.5, 0.5 + w, 0.5 + h)
    assert box.contains(plan.points).all()
    assert plan.duration(0.05, 0.15) > 0.0


def test_to_grayscale_handles_rgb_and_int():
    rgb = np.zeros((4, 4, 3), dtype=np.uint8)
    rgb[..., :] = 255
    assert pp.to_grayscale(rgb) == pytest.approx(np.ones((4, 4)))
    assert pp.to_grayscale(np.full((4, 4), 128, dtype=np.uint8)) == pytest.approx(
        np.full((4, 4), 128 / 255)
    )
