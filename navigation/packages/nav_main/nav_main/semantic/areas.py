"""Point -> room / furniture lookup over the active map's areas JSON."""

from __future__ import annotations

import math

from .surfaces import Viewpoint
from .viewpoints import DEFAULT_PROBE_DISTANCE, target_of

# Not sublocations
NON_SUBLOCATION_KEYS = ("polygon", "safe_place", "start_pose")
DEFAULT_SUBLOCATION_DISTANCE = 1.5


def point_in_polygon(x: float, y: float, polygon) -> bool:
    """Ray casting: is (x, y) inside `polygon` (a list of [x, y] vertices)?"""
    if not polygon or len(polygon) < 3:
        return False
    inside = False
    n = len(polygon)
    p1x, p1y = polygon[0][0], polygon[0][1]
    for i in range(1, n + 1):
        p2x, p2y = polygon[i % n][0], polygon[i % n][1]
        if min(p1y, p2y) < y <= max(p1y, p2y) and x <= max(p1x, p2x):
            if p1y != p2y:
                xinters = (y - p1y) * (p2x - p1x) / (p2y - p1y) + p1x
                if p1x == p2x or x <= xinters:
                    inside = not inside
        p1x, p1y = p2x, p2y
    return inside


def areas_containing(areas_data: dict, x: float, y: float) -> list[str]:
    """Every area whose polygon contains (x, y).

    Areas without a polygon (waypoints) never match.
    """
    hits = []
    for name, data in (areas_data or {}).items():
        if not isinstance(data, dict):
            continue
        if point_in_polygon(x, y, data.get("polygon") or []):
            hits.append(name)
    return hits


def _furniture_position(pose, probe_distance: float = DEFAULT_PROBE_DISTANCE) -> tuple[float, float]:
    """Where the furniture of a tagged pose is; the pose itself if it has no heading."""
    x, y = float(pose[0]), float(pose[1])
    if len(pose) < 7:
        return x, y
    return target_of(Viewpoint("", "", x, y, float(pose[5]), float(pose[6])), probe_distance)


def nearest_sublocations(
    areas_data: dict,
    area: str,
    x: float,
    y: float,
    max_distance: float = DEFAULT_SUBLOCATION_DISTANCE,
    probe_distance: float = DEFAULT_PROBE_DISTANCE,
) -> tuple[list[str], list[float]]:
    """(names, distances) of `area`'s sublocations, nearest first, within range.

    Distances are to the furniture, not to the tagged pose: that pose is where the
    robot stands, about one standoff in front of it.
    """
    ranked = []
    for name, pose in (areas_data or {}).get(area, {}).items():
        if name in NON_SUBLOCATION_KEYS:
            continue
        if not isinstance(pose, (list, tuple)) or len(pose) < 2:
            continue
        try:
            furniture_x, furniture_y = _furniture_position(pose, probe_distance)
            distance = math.hypot(furniture_x - x, furniture_y - y)
        except (TypeError, ValueError):
            continue
        if distance <= max_distance:
            ranked.append((distance, name))
    ranked.sort()
    return [name for _, name in ranked], [float(d) for d, _ in ranked]


def area_for_point(
    areas_data: dict,
    x: float,
    y: float,
    max_distance: float = DEFAULT_SUBLOCATION_DISTANCE,
    probe_distance: float = DEFAULT_PROBE_DISTANCE,
) -> tuple[str, list[str], list[float], bool]:
    """(area, sublocations, distances, in_house) for a map-frame point.

    `area` is ``""`` when no polygon contains the point. Overlaps go to the nearest sublocation.
    """
    hits = areas_containing(areas_data, x, y)
    in_house = bool(hits)
    if not hits:
        return "", [], [], False
    if len(hits) > 1:
        hits.sort(
            key=lambda a: (nearest_sublocations(areas_data, a, x, y, float("inf"), probe_distance)[1] or [1e9])[0]
        )
    area = hits[0]
    names, distances = nearest_sublocations(areas_data, area, x, y, max_distance, probe_distance)
    return area, names, distances, in_house
