"""wallbot — cable-driven wall-painting robot: kinematics and path planning.

Day-0 software scaffold for a polargraph-style vertical plotter scaled up to
paint walls. See README.md for the project story and ROADMAP.md for where
this is going.
"""

from .kinematics import (
    Rig,
    Workspace,
    belt_rates,
    feasible,
    fk,
    ik,
    jacobian,
    tensions,
    workspace_grid,
)
from .pathplan import (
    MuralPlan,
    PathStats,
    Rect,
    coverage_fraction,
    dither_floyd_steinberg,
    dots_to_points,
    load_image,
    min_dist_to_strokes,
    order_dots,
    path_stats,
    plan_flat,
    plan_mural,
    sample_strokes,
    to_grayscale,
)

__version__ = "0.1.0"

__all__ = [
    "Rig",
    "Workspace",
    "belt_rates",
    "feasible",
    "fk",
    "ik",
    "jacobian",
    "tensions",
    "workspace_grid",
    "MuralPlan",
    "PathStats",
    "Rect",
    "coverage_fraction",
    "dither_floyd_steinberg",
    "dots_to_points",
    "load_image",
    "min_dist_to_strokes",
    "order_dots",
    "path_stats",
    "plan_flat",
    "plan_mural",
    "sample_strokes",
    "to_grayscale",
    "__version__",
]
