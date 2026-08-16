"""
Pure geometry: turns a polygon (a list of local-frame ``(x, y)`` vertices) into an
ordered list of waypoints a drone can fly to "cover" it. No ROS, no schema knowledge, no
I/O -- these are plain functions over tuples, trivially unit-testable.

This is the piece that lets :mod:`mission_planner.mission_compiler` turn a ``SCAN_AREA``
mission step into a real, flyable sequence of points (via
:func:`~mission_planner.waypoint_follower.follow_waypoints`) instead of only transmitting
the polygon's bounds -- see that module and ``ROADMAP.md`` for why this matters.

Both patterns here are deliberately simple:

- :func:`perimeter_waypoints` -- visit only the corners ("sadece köşeleri tara").
- :func:`lawnmower_waypoints` -- a boustrophedon (back-and-forth) scanline sweep across
  the polygon's bounding box, clipped to the polygon on each row ("tüm alanı tara").

Neither is obstacle-aware or guaranteed optimal, and :func:`lawnmower_waypoints` in
particular assumes a reasonably simple (non-self-intersecting) polygon -- on a highly
concave shape a single scanline row can legitimately cross the boundary more than twice,
and this implementation handles that (pairs intersections left-to-right, even-odd rule)
but does not attempt to detect or warn about pathological shapes. Good enough for typical
convex/near-convex survey areas drawn on the GCS map; a smarter/obstacle-aware coverage
algorithm is future work, not something to fake here.
"""
from __future__ import annotations

from typing import Sequence

__all__ = ["perimeter_waypoints", "lawnmower_waypoints"]

Point = tuple[float, float]

#: Tiny nudge used to pull the last scan row just inside the polygon's bounding box, so
#: a row that would otherwise land exactly on the top edge (and therefore find no
#: strictly-inside edge crossings, an off-by-one every scanline algorithm has to dodge)
#: still gets covered.
_EPSILON = 1e-6


def perimeter_waypoints(vertices: Sequence[Point]) -> list[Point]:
    """Return the polygon's vertices in the given order -- a tour of just the corners.

    :param vertices: at least 3 ``(x, y)`` points, in order around the polygon.
    """
    return [(float(x), float(y)) for x, y in vertices]


def lawnmower_waypoints(vertices: Sequence[Point], spacing_m: float) -> list[Point]:
    """Return a boustrophedon coverage path across the polygon's bounding box, clipped
    to the polygon on each row, rows ``spacing_m`` apart, alternating direction.

    :param vertices: at least 3 ``(x, y)`` points, in order around the polygon.
    :param spacing_m: distance between scan rows in meters; must be positive.
    :raises ValueError: if ``spacing_m`` is not positive or fewer than 3 vertices given.
    """
    if spacing_m <= 0.0:
        raise ValueError(f"spacing_m must be positive, got {spacing_m}")
    poly = [(float(x), float(y)) for x, y in vertices]
    if len(poly) < 3:
        raise ValueError(f"lawnmower_waypoints needs at least 3 vertices, got {len(poly)}")

    ys = [y for _, y in poly]
    min_y, max_y = min(ys), max(ys)

    row_ys: list[float] = []
    y = min_y
    while y < max_y - _EPSILON:
        row_ys.append(y)
        y += spacing_m
    row_ys.append(max_y - _EPSILON if max_y > min_y else max_y)

    n = len(poly)
    waypoints: list[Point] = []
    left_to_right = True
    for row_y in row_ys:
        crossings: list[float] = []
        for i in range(n):
            x1, y1 = poly[i]
            x2, y2 = poly[(i + 1) % n]
            if (y1 <= row_y < y2) or (y2 <= row_y < y1):
                t = (row_y - y1) / (y2 - y1)
                crossings.append(x1 + t * (x2 - x1))
        crossings.sort()

        row_points: list[Point] = []
        for i in range(0, len(crossings) - 1, 2):
            row_points.append((crossings[i], row_y))
            row_points.append((crossings[i + 1], row_y))
        if not row_points:
            continue

        if left_to_right:
            waypoints.extend(row_points)
        else:
            # Same segments, traversed right-to-left: walk the segment list backwards
            # and swap each segment's own endpoint order too.
            for i in range(len(row_points) - 2, -1, -2):
                waypoints.append(row_points[i + 1])
                waypoints.append(row_points[i])
        left_to_right = not left_to_right

    return waypoints
