"""Kinematics and statics of a two-cable vertical plotter ("polargraph") at wall scale.

Geometry
--------
Two anchors at the top of the wall each drive a toothed belt; the belts meet
at a hanging tool gondola::

    A = (0, 0)                      B = (W, 0)
      #--------------------------------#
       \\                             /
        \\  L1                       /  L2
         \\                         /
          \\                       /
           o  gondola  P = (x, y)
           |
           v  +y points DOWN the wall

Frame convention used everywhere in wallbot: origin at anchor A, +x toward
anchor B, +y pointing *down* the wall. Every reachable gondola position has
``y > 0``. Units: metres, kilograms, newtons, seconds.

Forward / inverse kinematics
----------------------------
Inverse (position -> belt lengths) is two Pythagorean relations::

    L1 = sqrt(x^2 + y^2)
    L2 = sqrt((x - W)^2 + y^2)

Forward (belt lengths -> position) is a circle-circle intersection; we take
the root below the anchor line::

    x = (L1^2 - L2^2 + W^2) / (2 W)
    y = +sqrt(L1^2 - x^2)

Differential kinematics
-----------------------
The Jacobian ``J = d[L1, L2]/d[x, y]`` has as rows the unit vectors from each
anchor to the gondola. Belt speed = ``J @ v``. Its determinant is

    det J = W * y / (L1 * L2)

so the mechanism is singular exactly on the anchor line (y = 0) and
manipulability degrades as the gondola approaches it.

Statics: why the usable workspace is smaller than the wall
----------------------------------------------------------
Belts can only *pull*. For a gondola of mass ``m`` in static equilibrium,
solving ``T1*u1 + T2*u2 + m*g*e_y = 0`` (u_i = unit vectors from gondola to
anchors) gives closed forms::

    T1 = m g L1 (W - x) / (W y)
    T2 = m g L2 x       / (W y)

Consequences:

* Near the *top* of the wall (y -> 0) both belts approach horizontal and the
  tensions blow up like 1/y: at mid-span ``T ~= m g / (2 sin(theta))`` where
  ``theta`` is the belt angle below horizontal. A tension ceiling ``t_max``
  therefore shaves a strip off the top of the wall of height roughly
  ``(W/2) * tan(asin(m g / (2 t_max)))``.
* Near the *sides* (x -> 0 or x -> W) the far belt goes slack (T -> 0). Below
  a tension floor ``t_min`` the slack belt sags, position authority is lost,
  and any disturbance makes the gondola swing — so side margins are also
  excluded.
* Outside the anchor span (x < 0 or x > W) one tension would have to be
  negative: statically impossible for pulling cables.

:func:`workspace_grid` samples the wall and reports the feasible fraction
under ``t_min <= T_i <= t_max``.

Belt sag and precision (why belts + tension floors are enough for paint)
------------------------------------------------------------------------
A GT2-6mm belt weighs ~8 g/m (w ~= 0.08 N/m). A belt span of length L under
tension T sags, and the resulting *length* error (arc minus chord) is
approximately ``w^2 L^3 / (24 T^2)``. For L = 4.7 m: ~0.3 mm at T = 10 N but
~3 mm at T = 3 N — the error grows like 1/T^2, which is the second reason for
enforcing a tension floor. Other error sources at wall scale: belt stretch
(GT2 steel/glass-core stretch is negligible at <60 N; rubber-core is not),
pulley run-out, and gondola sway (a control problem, not a kinematics one).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Union

import numpy as np

ArrayLike = Union[float, list, tuple, np.ndarray]

STANDARD_GRAVITY = 9.80665
"""Standard gravity [m/s^2]."""


@dataclass(frozen=True)
class Rig:
    """A two-anchor belt rig.

    Parameters
    ----------
    width:
        Horizontal distance W between the two anchor pulleys [m]. Anchor A is
        at (0, 0), anchor B at (W, 0).
    """

    width: float

    def __post_init__(self) -> None:
        if not self.width > 0.0:
            raise ValueError(f"rig width must be > 0, got {self.width}")

    @property
    def anchor_a(self) -> np.ndarray:
        """Position of anchor A, shape (2,)."""
        return np.zeros(2)

    @property
    def anchor_b(self) -> np.ndarray:
        """Position of anchor B, shape (2,)."""
        return np.array([self.width, 0.0])


def ik(points: ArrayLike, rig: Rig) -> np.ndarray:
    """Inverse kinematics: gondola position(s) -> belt lengths.

    Parameters
    ----------
    points:
        Gondola position(s), shape (..., 2) as (x, y) with y down.
    rig:
        The belt rig.

    Returns
    -------
    Belt lengths [L1, L2], shape (..., 2).
    """
    p = np.asarray(points, dtype=float)
    x, y = p[..., 0], p[..., 1]
    l1 = np.hypot(x, y)
    l2 = np.hypot(x - rig.width, y)
    return np.stack([l1, l2], axis=-1)


def fk(lengths: ArrayLike, rig: Rig, *, validate: bool = True) -> np.ndarray:
    """Forward kinematics: belt lengths -> gondola position (below-anchor root).

    Solves the circle-circle intersection::

        x = (L1^2 - L2^2 + W^2) / (2 W),   y = +sqrt(L1^2 - x^2)

    Parameters
    ----------
    lengths:
        Belt lengths [L1, L2], shape (..., 2).
    rig:
        The belt rig.
    validate:
        If True (default), raise ``ValueError`` when the two circles do not
        intersect (violated triangle inequality), instead of silently
        clamping.

    Returns
    -------
    Gondola position(s) (x, y), shape (..., 2), with y >= 0.
    """
    ls = np.asarray(lengths, dtype=float)
    l1, l2 = ls[..., 0], ls[..., 1]
    w = rig.width
    x = (l1**2 - l2**2 + w**2) / (2.0 * w)
    y_sq = l1**2 - x**2
    if validate and np.any(y_sq < -1e-9 * max(1.0, w**2)):
        raise ValueError(
            "infeasible belt lengths: no intersection below the anchor line "
            f"(need |L1 - L2| <= W <= L1 + L2 with W = {w})"
        )
    y = np.sqrt(np.maximum(y_sq, 0.0))
    return np.stack([x, y], axis=-1)


def jacobian(points: ArrayLike, rig: Rig) -> np.ndarray:
    """Jacobian J = d[L1, L2]/d[x, y] at the given position(s).

    Rows are the unit vectors from each anchor toward the gondola::

        J = [[ x / L1,      y / L1 ],
             [ (x - W) / L2, y / L2 ]]

    Belt speed for a Cartesian velocity v is ``J @ v``; a firmware feedrate
    planner uses this to cap Cartesian speed so that neither stepper exceeds
    its step rate. ``det J = W y / (L1 L2)``: singular on the anchor line.

    Returns
    -------
    Jacobian(s), shape (..., 2, 2).
    """
    p = np.asarray(points, dtype=float)
    x, y = p[..., 0], p[..., 1]
    ls = ik(p, rig)
    l1, l2 = ls[..., 0], ls[..., 1]
    row1 = np.stack([x / l1, y / l1], axis=-1)
    row2 = np.stack([(x - rig.width) / l2, y / l2], axis=-1)
    return np.stack([row1, row2], axis=-2)


def belt_rates(points: ArrayLike, velocities: ArrayLike, rig: Rig) -> np.ndarray:
    """Belt length rates [L1_dot, L2_dot] for Cartesian velocity(ies) ``v``.

    Thin convenience around :func:`jacobian`: ``ldot = J @ v``.

    Parameters
    ----------
    points:
        Gondola position(s), shape (..., 2).
    velocities:
        Cartesian velocity(ies) [m/s], shape (..., 2).

    Returns
    -------
    Belt rates [m/s], shape (..., 2). Positive = belt paying out.
    """
    j = jacobian(points, rig)
    v = np.asarray(velocities, dtype=float)
    return np.einsum("...ij,...j->...i", j, v)


def tensions(
    points: ArrayLike,
    rig: Rig,
    mass: float,
    g: float = STANDARD_GRAVITY,
) -> np.ndarray:
    """Static belt tensions holding a gondola of mass ``m`` at position(s) P.

    Closed form from planar force balance (see module docstring)::

        T1 = m g L1 (W - x) / (W y)
        T2 = m g L2 x       / (W y)

    Positions on or above the anchor line (y <= 0) are statically impossible
    for pulling cables and return ``inf``. Positions outside the anchor span
    (x < 0 or x > W) return a *negative* tension for one belt, meaning that
    belt would need to push — also impossible, and rejected by
    :func:`feasible`.

    Returns
    -------
    Tensions [T1, T2] in newtons, shape (..., 2).
    """
    if mass <= 0.0:
        raise ValueError(f"mass must be > 0, got {mass}")
    p = np.asarray(points, dtype=float)
    x, y = p[..., 0], p[..., 1]
    w = rig.width
    ls = ik(p, rig)
    l1, l2 = ls[..., 0], ls[..., 1]
    with np.errstate(divide="ignore", invalid="ignore"):
        t1 = mass * g * l1 * (w - x) / (w * y)
        t2 = mass * g * l2 * x / (w * y)
    t = np.stack([t1, t2], axis=-1)
    return np.where((y > 0.0)[..., None], t, np.inf)


def feasible(
    points: ArrayLike,
    rig: Rig,
    mass: float,
    t_min: float = 1.0,
    t_max: float = 60.0,
    g: float = STANDARD_GRAVITY,
) -> np.ndarray:
    """True where the gondola can be held with both tensions in [t_min, t_max].

    ``t_min > 0`` excludes the slack-belt side margins (sag, lost authority);
    ``t_max`` excludes the near-horizontal-belt strip along the top (tension
    blow-up, belt/motor limits). Motor sizing note: a 20-tooth GT2 pulley has
    r ~= 6.4 mm, so a typical NEMA17 holding torque of ~0.4 N*m supports belt
    tensions up to ~60 N — the default ceiling.

    Returns
    -------
    Boolean array, shape (...,).
    """
    t = tensions(points, rig, mass, g=g)
    ok_min = np.all(t >= t_min, axis=-1)
    ok_max = np.all(t <= t_max, axis=-1)
    return ok_min & ok_max


@dataclass(frozen=True)
class Workspace:
    """Sampled tension-feasibility map of a wall.

    Attributes
    ----------
    xs, ys:
        Sample coordinates (cell centres) [m]; ys increases downward.
    mask:
        Boolean feasibility grid, shape ``(len(ys), len(xs))``.
    """

    xs: np.ndarray
    ys: np.ndarray
    mask: np.ndarray

    @property
    def fraction(self) -> float:
        """Feasible fraction of the sampled wall area, in [0, 1]."""
        return float(self.mask.mean())

    @property
    def extent(self) -> tuple[float, float, float, float]:
        """(x0, x1, y1, y0) extent for ``matplotlib.imshow`` with y down."""
        return (0.0, float(self.xs[-1] + self.xs[0]), float(self.ys[-1] + self.ys[0]), 0.0)

    def top_margin(self) -> float:
        """Height of the infeasible strip below the anchor line at mid-span [m].

        This is the depth you must mount the anchors *above* the region you
        intend to paint (or accept an unpainted strip).
        """
        mid_col = len(self.xs) // 2
        col = self.mask[:, mid_col]
        idx = np.argmax(col)  # first feasible row
        if not col.any():
            return float(self.ys[-1])
        return float(self.ys[idx])


def workspace_grid(
    rig: Rig,
    height: float,
    mass: float,
    t_min: float = 1.0,
    t_max: float = 60.0,
    pitch: float = 0.02,
    g: float = STANDARD_GRAVITY,
) -> Workspace:
    """Sample tension feasibility over the wall rectangle [0, W] x [0, height].

    Parameters
    ----------
    rig:
        The belt rig (defines wall width = anchor span).
    height:
        Wall height below the anchor line [m].
    mass:
        Gondola mass [kg].
    t_min, t_max:
        Allowed belt tension band [N]; see :func:`feasible`.
    pitch:
        Grid pitch [m]; cells are sampled at their centres.

    Returns
    -------
    A :class:`Workspace` with the feasibility mask and derived stats.
    """
    if height <= 0.0 or pitch <= 0.0:
        raise ValueError("height and pitch must be > 0")
    xs = np.arange(pitch / 2.0, rig.width, pitch)
    ys = np.arange(pitch / 2.0, height, pitch)
    gx, gy = np.meshgrid(xs, ys)
    pts = np.stack([gx, gy], axis=-1)
    mask = feasible(pts, rig, mass, t_min=t_min, t_max=t_max, g=g)
    return Workspace(xs=xs, ys=ys, mask=mask)
