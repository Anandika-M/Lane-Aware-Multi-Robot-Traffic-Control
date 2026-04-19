import math
from utils.constants import COLOR_EDGE_LOW, COLOR_EDGE_MEDIUM, COLOR_EDGE_HIGH


def calculateDistance(x1: float, y1: float, x2: float, y2: float) -> float:
    """Euclidean distance between two 2-D points."""
    return math.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)


def interpolateColor(score: float) -> tuple:
    """
    Map a congestion score [0.0 – 1.0] to an RGB colour.
    0.0 → green, 0.5 → yellow, 1.0 → red.
    """
    score = max(0.0, min(1.0, score))
    if score <= 0.5:
        t = score * 2.0
        lo, hi = COLOR_EDGE_LOW, COLOR_EDGE_MEDIUM
    else:
        t = (score - 0.5) * 2.0
        lo, hi = COLOR_EDGE_MEDIUM, COLOR_EDGE_HIGH
    return tuple(int(lo[i] + (hi[i] - lo[i]) * t) for i in range(3))


def getInterpolatedPosition(
    startPos: tuple, endPos: tuple, progress: float
) -> tuple:
    """Linear interpolation between two (x, y) positions."""
    progress = max(0.0, min(1.0, progress))
    x = startPos[0] + (endPos[0] - startPos[0]) * progress
    y = startPos[1] + (endPos[1] - startPos[1]) * progress
    return (x, y)


def lerpColor(a: tuple, b: tuple, t: float) -> tuple:
    """Linearly interpolate between two RGB colours."""
    t = max(0.0, min(1.0, t))
    return tuple(int(a[i] + (b[i] - a[i]) * t) for i in range(3))
