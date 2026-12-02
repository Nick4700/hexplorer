"""Hexplorer M3 (Perception) laptop package."""

from .config import load_config
from .orientation import OrientationEstimator
from .pipeline import PerceptionPipeline
from .terrain import Terrain

__all__ = [
    "GoalMarker",
    "OrientationEstimator",
    "PerceptionPipeline",
    "Terrain",
    "load_config",
]


def __getattr__(name):
    if name == "GoalMarker":
        from .vision import GoalMarker

        return GoalMarker
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
