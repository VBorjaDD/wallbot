"""Path planning for wallbot's two painting modes.

Flat mode (uniform coverage)
----------------------------
:func:`plan_flat` fills an axis-aligned wall region with boustrophedon
(serpentine) passes of a tool of width ``w``, avoiding rectangular keep-out
zones (windows, outlets, the neighbour's mural).

Method: plan in *centre space* — the region deflated by w/2 (so paint stays
inside the region) with every keep-out inflated by w/2 (so paint stays out of
the keep-outs). Keep-out edges split centre space into horizontal bands; the
free x-intervals of each band form rectangular cells; each cell is filled
with horizontal passes spaced <= w, including passes on both band edges.

Guarantees and honest limitations:

* Every free point of the region (outside keep-outs) lies within w/2 in
  *Chebyshev* distance of the painted path — i.e. a square w x w tool
  footprint achieves full coverage. A circular spray footprint of diameter w
  under-covers cell corners by up to ~0.21 w; painters call missed spots
  "holidays" and fix them with edge cut-in, which is also the plan here.
* Cells overlap by up to one tool width at band seams. Intentional: paint
  seams beat holidays.
* Free slivers narrower than the tool (e.g. two windows < w apart) are
  skipped and reported nowhere — cut in by hand or replan with a narrower
  tool.
* Pass ordering is band-by-band serpentine with nearest-corner cell entry:
  reasonable, not globally optimal.

Mural mode (halftone painting)
------------------------------
Image -> grayscale (:func:`to_grayscale`) -> Floyd-Steinberg error-diffusion
dither (:func:`dither_floyd_steinberg`) -> physical dot positions
(:func:`dots_to_points`) -> greedy nearest-neighbour ordering
(:func:`order_dots`) to cut air-travel. :func:`plan_mural` chains the steps.

Pillow is optional: it is only needed to load image files or resample photos
nicely; every planner below runs on plain numpy arrays.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Optional, Sequence, Union

import numpy as np

try:  # optional dependency: only needed for image files / quality resampling
    from PIL import Image as _PILImage
except ImportError:  # pragma: no cover - exercised implicitly where absent
    _PILImage = None

ArrayLike = Union[float, list, tuple, np.ndarray]

_EPS = 1e-12


# ---------------------------------------------------------------------------
# Geometry primitives
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class Rect:
    """Axis-aligned rectangle (x0, y0) .. (x1, y1), y down, in metres."""

    x0: float
    y0: float
    x1: float
    y1: float

    def __post_init__(self) -> None:
        if self.x1 < self.x0 or self.y1 < self.y0:
            raise ValueError(f"malformed Rect: {self}")

    @property
    def width(self) -> float:
        return self.x1 - self.x0

    @property
    def height(self) -> float:
        return self.y1 - self.y0

    @property
    def area(self) -> float:
        return self.width * self.height

    def inflate(self, r: float) -> "Rect":
        """Grow (r > 0) or shrink (r < 0) by ``r`` on every side."""
        return Rect(self.x0 - r, self.y0 - r, self.x1 + r, self.y1 + r)

    def overlaps(self, other: "Rect") -> bool:
        """True if the two rectangles overlap with positive area."""
        return (
            self.x0 < other.x1 - _EPS
            and other.x0 < self.x1 - _EPS
            and self.y0 < other.y1 - _EPS
            and other.y0 < self.y1 - _EPS
        )

    def contains(self, points: ArrayLike) -> np.ndarray:
        """Boolean mask of points inside the rectangle (boundary inclusive)."""
        p = np.asarray(points, dtype=float)
        x, y = p[..., 0], p[..., 1]
        return (x >= self.x0) & (x <= self.x1) & (y >= self.y0) & (y <= self.y1)


def _merge_intervals(intervals: list[tuple[float, float]]) -> list[tuple[float, float]]:
    """Merge overlapping/touching 1-D intervals."""
    if not intervals:
        return []
    ivs = sorted(intervals)
    merged = [list(ivs[0])]
    for a, b in ivs[1:]:
        if a <= merged[-1][1] + _EPS:
            merged[-1][1] = max(merged[-1][1], b)
        else:
            merged.append([a, b])
    return [(a, b) for a, b in merged]


def _subtract_intervals(
    span: tuple[float, float], holes: list[tuple[float, float]]
) -> list[tuple[float, float]]:
    """Subtract merged ``holes`` from ``span``; drop negative-width leftovers."""
    a0, a1 = span
    free: list[tuple[float, float]] = []
    cursor = a0
    for h0, h1 in _merge_intervals(holes):
        if h1 <= a0 or h0 >= a1:
            continue
        if h0 > cursor + _EPS:
            free.append((cursor, min(h0, a1)))
        cursor = max(cursor, h1)
    if cursor < a1 - _EPS or cursor == a0:  # keep degenerate full span (width 0)
        if a1 >= cursor - _EPS:
            free.append((cursor, max(a1, cursor)))
    return [(f0, f1) for f0, f1 in free if f1 - f0 >= -_EPS]


# ---------------------------------------------------------------------------
# Flat mode: boustrophedon coverage
# ---------------------------------------------------------------------------


def plan_flat(
    region: Rect,
    tool_width: float,
    keepouts: Sequence[Rect] = (),
) -> list[np.ndarray]:
    """Plan boustrophedon coverage of ``region`` avoiding ``keepouts``.

    Parameters
    ----------
    region:
        Wall rectangle to paint, in rig coordinates (y down) [m].
    tool_width:
        Painted band width w of the tool (roller width / spray fan) [m].
    keepouts:
        Rectangles that must receive no paint. The tool *centre* keeps a
        margin of w/2 from them.

    Returns
    -------
    List of strokes. Each stroke is an ``(N, 2)`` array polyline traversed
    with the tool ON; between consecutive strokes the tool is OFF (travel
    move). Strokes are ordered for reasonable (not optimal) travel.
    """
    w = float(tool_width)
    if w <= 0.0:
        raise ValueError(f"tool_width must be > 0, got {tool_width}")
    if region.width < w - _EPS or region.height < w - _EPS:
        raise ValueError(
            f"region {region.width:.3f} x {region.height:.3f} m is narrower than "
            f"the tool ({w:.3f} m)"
        )

    half = w / 2.0
    core = Rect(region.x0 + half, region.y0 + half, region.x1 - half, region.y1 - half)

    # Keep-outs inflated by w/2 = obstacles for the tool centre.
    obstacles = [k.inflate(half) for k in keepouts]
    obstacles = [o for o in obstacles if o.overlaps(core.inflate(_EPS))]

    # Horizontal bands of centre space, split at every obstacle edge.
    breaks = {core.y0, core.y1}
    for o in obstacles:
        for yy in (o.y0, o.y1):
            if core.y0 < yy < core.y1:
                breaks.add(yy)
    ys_sorted = sorted(breaks)
    bands = [
        (b0, b1)
        for b0, b1 in zip(ys_sorted[:-1], ys_sorted[1:])
        if b1 - b0 > _EPS
    ]
    if not bands:  # region height == tool width: a single centre-line band
        bands = [(core.y0, core.y1)]

    # Cells: (free x-interval) x (band), each filled with passes spaced <= w,
    # passes on both band edges inclusive.
    cells: list[tuple[float, float, np.ndarray]] = []  # (fx0, fx1, pass_ys)
    band_of_cell: list[int] = []
    for bi, (b0, b1) in enumerate(bands):
        mid = 0.5 * (b0 + b1)
        holes = [(o.x0, o.x1) for o in obstacles if o.y0 <= mid <= o.y1]
        h = b1 - b0
        if h <= _EPS:
            pass_ys = np.array([mid])
        else:
            n = int(math.ceil(h / w - 1e-9)) + 1
            pass_ys = np.linspace(b0, b1, n)
        for fx0, fx1 in _subtract_intervals((core.x0, core.x1), holes):
            cells.append((fx0, fx1, pass_ys))
            band_of_cell.append(bi)

    # Order: bands top->bottom, serpentine cell order across bands,
    # nearest-corner entry into each cell.
    strokes: list[np.ndarray] = []
    cursor: Optional[np.ndarray] = None
    n_bands = len(bands)
    for bi in range(n_bands):
        idxs = [i for i, b in enumerate(band_of_cell) if b == bi]
        idxs.sort(key=lambda i: cells[i][0], reverse=bool(bi % 2))
        for i in idxs:
            fx0, fx1, pass_ys = cells[i]
            if cursor is None:
                start_left = True
            else:
                start_left = abs(cursor[0] - fx0) <= abs(cursor[0] - fx1)
            pts: list[tuple[float, float]] = []
            for k, y in enumerate(pass_ys):
                left_first = start_left == (k % 2 == 0)
                xa, xb = (fx0, fx1) if left_first else (fx1, fx0)
                pts.append((xa, float(y)))
                if fx1 - fx0 > _EPS:
                    pts.append((xb, float(y)))
            stroke = np.array(pts, dtype=float)
            # Collapse consecutive duplicate points (degenerate slivers).
            keep = np.ones(len(stroke), dtype=bool)
            keep[1:] = np.linalg.norm(np.diff(stroke, axis=0), axis=1) > _EPS
            stroke = stroke[keep]
            if len(stroke) == 0:
                continue
            strokes.append(stroke)
            cursor = stroke[-1]
    return strokes


@dataclass(frozen=True)
class PathStats:
    """Length bookkeeping for a stroke list."""

    n_strokes: int
    paint_length: float  # tool-on distance [m]
    travel_length: float  # tool-off distance between strokes [m]

    @property
    def total_length(self) -> float:
        return self.paint_length + self.travel_length

    def duration(self, speed: float) -> float:
        """Seconds to execute everything at constant ``speed`` [m/s]."""
        if speed <= 0.0:
            raise ValueError("speed must be > 0")
        return self.total_length / speed


def path_stats(strokes: Sequence[np.ndarray]) -> PathStats:
    """Compute paint/travel lengths of a stroke list (travel = stroke gaps)."""
    paint = 0.0
    travel = 0.0
    prev_end: Optional[np.ndarray] = None
    for s in strokes:
        if len(s) >= 2:
            paint += float(np.linalg.norm(np.diff(s, axis=0), axis=1).sum())
        if prev_end is not None:
            travel += float(np.linalg.norm(s[0] - prev_end))
        prev_end = s[-1]
    return PathStats(n_strokes=len(strokes), paint_length=paint, travel_length=travel)


def sample_strokes(strokes: Sequence[np.ndarray], step: float = 0.005) -> np.ndarray:
    """Densify strokes into points spaced <= ``step`` along each polyline.

    Useful for audits (keep-out clearance) and plotting.
    """
    if step <= 0.0:
        raise ValueError("step must be > 0")
    out: list[np.ndarray] = []
    for s in strokes:
        if len(s) == 1:
            out.append(s)
            continue
        for a, b in zip(s[:-1], s[1:]):
            seg = float(np.linalg.norm(b - a))
            n = max(int(math.ceil(seg / step)), 1)
            t = np.linspace(0.0, 1.0, n + 1)[:-1, None]
            out.append(a + t * (b - a))
        out.append(s[-1:])
    return np.concatenate(out, axis=0) if out else np.empty((0, 2))


def min_dist_to_strokes(points: ArrayLike, strokes: Sequence[np.ndarray]) -> np.ndarray:
    """Euclidean distance from each point to the nearest stroke *segment*."""
    p = np.asarray(points, dtype=float).reshape(-1, 2)
    best = np.full(len(p), np.inf)
    for s in strokes:
        if len(s) == 1:
            d = np.linalg.norm(p - s[0], axis=1)
            best = np.minimum(best, d)
            continue
        a, b = s[:-1], s[1:]  # (M, 2)
        ab = b - a
        denom = (ab**2).sum(axis=1)
        denom = np.where(denom < _EPS, 1.0, denom)
        # t: (N, M) clamped projection parameter of each point on each segment
        t = ((p[:, None, :] - a[None, :, :]) * ab[None, :, :]).sum(-1) / denom[None, :]
        t = np.clip(t, 0.0, 1.0)
        proj = a[None, :, :] + t[..., None] * ab[None, :, :]
        d = np.linalg.norm(p[:, None, :] - proj, axis=-1).min(axis=1)
        best = np.minimum(best, d)
    return best


def coverage_fraction(
    strokes: Sequence[np.ndarray],
    region: Rect,
    tool_width: float,
    keepouts: Sequence[Rect] = (),
    pitch: float = 0.02,
    radius: Optional[float] = None,
) -> float:
    """Fraction of free region points within ``radius`` of the painted path.

    Default radius is ``tool_width / sqrt(2)`` — the Euclidean distance that
    a square w x w footprint guarantees at cell corners. Points inside any
    keep-out are excluded from the requirement.
    """
    if radius is None:
        radius = tool_width / math.sqrt(2.0) * (1.0 + 1e-9)
    xs = np.arange(region.x0 + pitch / 2.0, region.x1, pitch)
    ys = np.arange(region.y0 + pitch / 2.0, region.y1, pitch)
    gx, gy = np.meshgrid(xs, ys)
    pts = np.stack([gx.ravel(), gy.ravel()], axis=-1)
    free = np.ones(len(pts), dtype=bool)
    for k in keepouts:
        free &= ~k.contains(pts)
    if not free.any():
        return 1.0
    d = min_dist_to_strokes(pts[free], strokes)
    return float((d <= radius).mean())


# ---------------------------------------------------------------------------
# Mural mode: image -> dots
# ---------------------------------------------------------------------------


def to_grayscale(image) -> np.ndarray:
    """Convert an image to a float grayscale array in [0, 1] (1 = white).

    Accepts:

    * 2-D numpy array — float assumed already in [0, 1] (clipped), integer
      assumed 0..255;
    * 3-D numpy array (H, W, 3|4) — Rec.709 luma, alpha ignored;
    * ``PIL.Image.Image`` — converted via Pillow if installed.
    """
    if _PILImage is not None and isinstance(image, _PILImage.Image):
        return np.asarray(image.convert("L"), dtype=float) / 255.0
    arr = np.asarray(image)
    if arr.ndim == 3:
        rgb = arr[..., :3].astype(float)
        if np.issubdtype(arr.dtype, np.integer):
            rgb = rgb / 255.0
        arr = 0.2126 * rgb[..., 0] + 0.7152 * rgb[..., 1] + 0.0722 * rgb[..., 2]
    elif np.issubdtype(arr.dtype, np.integer):
        arr = arr.astype(float) / 255.0
    else:
        arr = arr.astype(float)
    if arr.ndim != 2:
        raise ValueError(f"expected a 2-D or 3-D image, got shape {arr.shape}")
    return np.clip(arr, 0.0, 1.0)


def load_image(path: str) -> np.ndarray:
    """Load an image file as grayscale in [0, 1]. Requires Pillow."""
    if _PILImage is None:
        raise ImportError(
            "Pillow is required to load image files: pip install pillow "
            "(numpy-array inputs work without it)"
        )
    with _PILImage.open(path) as img:
        return to_grayscale(img)


def resample_gray(gray: np.ndarray, cols: int) -> np.ndarray:
    """Resize a grayscale array to ``cols`` columns, preserving aspect ratio.

    Uses Pillow (bilinear) when available, otherwise nearest-neighbour
    indexing — fine for synthetic images; prefer Pillow for photos.
    """
    gray = to_grayscale(gray)
    h, w = gray.shape
    if cols <= 0:
        raise ValueError("cols must be > 0")
    rows = max(1, round(cols * h / w))
    if (rows, cols) == (h, w):
        return gray
    if _PILImage is not None:
        img = _PILImage.fromarray((gray * 255.0).round().astype(np.uint8))
        img = img.resize((cols, rows), _PILImage.Resampling.BILINEAR)
        return np.asarray(img, dtype=float) / 255.0
    ri = np.minimum((np.arange(rows) + 0.5) * h / rows, h - 1).astype(int)
    ci = np.minimum((np.arange(cols) + 0.5) * w / cols, w - 1).astype(int)
    return gray[np.ix_(ri, ci)]


def dither_floyd_steinberg(gray: ArrayLike, serpentine: bool = True) -> np.ndarray:
    """Floyd-Steinberg error-diffusion dither to a binary dot map.

    Quantisation error is diffused to unprocessed neighbours with the classic
    7/16, 3/16, 5/16, 1/16 kernel; ``serpentine=True`` alternates scan
    direction per row (fewer directional artefacts). Error diffusion is
    conservative, so mean brightness is preserved up to edge truncation.

    Parameters
    ----------
    gray:
        (H, W) brightness in [0, 1], 1 = white.

    Returns
    -------
    (H, W) boolean array; ``True`` = paint a dot (dark pixel).
    """
    buf = to_grayscale(np.asarray(gray, dtype=float)).copy()
    h, w = buf.shape
    for row in range(h):
        reverse = serpentine and (row % 2 == 1)
        cols = range(w - 1, -1, -1) if reverse else range(w)
        sgn = -1 if reverse else 1
        for col in cols:
            old = buf[row, col]
            new = 1.0 if old >= 0.5 else 0.0
            buf[row, col] = new
            err = old - new
            if err == 0.0:
                continue
            nxt = col + sgn
            prv = col - sgn
            if 0 <= nxt < w:
                buf[row, nxt] += err * (7.0 / 16.0)
            if row + 1 < h:
                if 0 <= prv < w:
                    buf[row + 1, prv] += err * (3.0 / 16.0)
                buf[row + 1, col] += err * (5.0 / 16.0)
                if 0 <= nxt < w:
                    buf[row + 1, nxt] += err * (1.0 / 16.0)
    return buf < 0.5


def dots_to_points(
    dots: np.ndarray,
    pitch: float,
    origin: tuple[float, float] = (0.0, 0.0),
) -> np.ndarray:
    """Map a boolean dot grid to physical dot centres in rig coordinates.

    Image row 0 is the *top* of the mural; since rig y points down, rows map
    directly to +y — no vertical flip needed.

    Parameters
    ----------
    dots:
        (H, W) boolean array from :func:`dither_floyd_steinberg`.
    pitch:
        Physical dot spacing [m] (centre to centre).
    origin:
        Rig coordinates of the mural's top-left corner [m].

    Returns
    -------
    (N, 2) array of dot centres, in grid raster order.
    """
    rows, cols = np.nonzero(np.asarray(dots, dtype=bool))
    x = origin[0] + (cols + 0.5) * pitch
    y = origin[1] + (rows + 0.5) * pitch
    return np.stack([x, y], axis=-1)


def order_dots(points: ArrayLike, start: Optional[tuple[float, float]] = None) -> np.ndarray:
    """Greedy nearest-neighbour ordering of dots to cut travel distance.

    O(n^2); comfortable up to ~20k dots. Typically cuts travel by 2-4x versus
    raster order on sparse halftones. Not optimal (that would be TSP) — good
    enough to matter on a wall.

    Parameters
    ----------
    points:
        (N, 2) dot positions.
    start:
        Where the gondola starts; defaults to the first dot.

    Returns
    -------
    (N, 2) reordered copy of ``points``.
    """
    pts = np.asarray(points, dtype=float).reshape(-1, 2)
    n = len(pts)
    if n == 0:
        return pts.copy()
    idx = np.arange(n)
    alive = np.ones(n, dtype=bool)
    if start is None:
        cur = 0
    else:
        cur = int(np.argmin(((pts - np.asarray(start, dtype=float)) ** 2).sum(axis=1)))
    order = np.empty(n, dtype=int)
    for i in range(n):
        order[i] = cur
        alive[cur] = False
        if i == n - 1:
            break
        cand = idx[alive]
        d2 = ((pts[cand] - pts[cur]) ** 2).sum(axis=1)
        cur = int(cand[int(np.argmin(d2))])
    return pts[order]


@dataclass(frozen=True)
class MuralPlan:
    """A planned halftone mural."""

    points: np.ndarray  # (N, 2) ordered dot centres [m]
    dots: np.ndarray = field(repr=False)  # (H, W) bool dot grid
    pitch: float = 0.01  # dot spacing [m]
    origin: tuple[float, float] = (0.0, 0.0)

    @property
    def n_dots(self) -> int:
        return len(self.points)

    @property
    def size(self) -> tuple[float, float]:
        """(width, height) of the mural on the wall [m]."""
        h, w = self.dots.shape
        return (w * self.pitch, h * self.pitch)

    @property
    def travel_length(self) -> float:
        """Total gondola travel along the ordered dot sequence [m]."""
        if self.n_dots < 2:
            return 0.0
        return float(np.linalg.norm(np.diff(self.points, axis=0), axis=1).sum())

    def duration(self, travel_speed: float = 0.05, dot_time: float = 0.15) -> float:
        """Estimated seconds: travel at ``travel_speed`` + ``dot_time`` per dot."""
        return self.travel_length / travel_speed + self.n_dots * dot_time


def plan_mural(
    image,
    wall_width: float,
    pitch: float = 0.01,
    origin: tuple[float, float] = (0.0, 0.0),
    serpentine: bool = True,
) -> MuralPlan:
    """Plan an airbrush halftone mural from an image.

    Pipeline: grayscale -> resample to ``wall_width / pitch`` columns ->
    Floyd-Steinberg dither -> dot centres -> greedy nearest-neighbour order.

    Parameters
    ----------
    image:
        Anything :func:`to_grayscale` accepts.
    wall_width:
        Physical mural width on the wall [m].
    pitch:
        Dot spacing [m]. ~10-15 mm reads well from across a room;
        (wall_width / pitch) columns should stay under ~300 to keep the
        O(n^2) ordering snappy.
    origin:
        Rig coordinates of the mural's top-left corner [m].
    """
    if wall_width <= 0.0 or pitch <= 0.0:
        raise ValueError("wall_width and pitch must be > 0")
    gray = to_grayscale(image)
    cols = max(1, round(wall_width / pitch))
    gray = resample_gray(gray, cols)
    dots = dither_floyd_steinberg(gray, serpentine=serpentine)
    pts = dots_to_points(dots, pitch, origin)
    ordered = order_dots(pts, start=origin)
    return MuralPlan(points=ordered, dots=dots, pitch=pitch, origin=origin)
