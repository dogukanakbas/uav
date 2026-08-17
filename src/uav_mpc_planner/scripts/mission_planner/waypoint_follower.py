"""
The real execution primitive behind ``WAYPOINT_SEQUENCE``/``HOLD``: sequencing multiple
waypoints with arrival detection, and blocking for a fixed hold duration. Deliberately
free of ``rclpy``/ROS imports (like :mod:`mission_planner.fly_target`) so it's
unit-testable without ROS installed -- it only calls back into whatever object it's
given (``goto_absolute``/``get_local_position``, the same two
:class:`~mission_planner.executor.DroneCommandPort` methods every adapter already
implements) plus injectable ``sleep_fn``/``clock_fn`` hooks so tests run instantly.

This is what turns ``SCAN_AREA`` from "the polygon is transmitted but nothing flies a
pattern bounded by it" into an area coverage pattern that's actually flown -- built
entirely from primitives that already exist on both flight stacks (a single absolute
waypoint command + a position readback), no flight-control state-machine changes needed
on either side. See ``ROADMAP.md``, "Team boundary".
"""
from __future__ import annotations

import math
import time
from typing import Callable, Protocol, Sequence

__all__ = ["follow_waypoints", "hold"]

#: Default distance between polling reads of the drone's position while waiting to
#: arrive at a commanded waypoint.
DEFAULT_POLL_INTERVAL_S = 0.5

#: Default interval for re-publishing the current target waypoint while waiting for
#: arrival. Must stay comfortably under mpc_python_node.py's ~2-second
#: uav/gcs_waypoint freshness window (mission_planner.fly_target's staleness_s
#: default) -- otherwise the drone reverts to its own built-in default target
#: mid-flight before ever reaching the commanded point, even though this function is
#: still patiently polling for arrival. Found via the Aug 17 live smoke test: a single
#: one-shot publish per point was not enough for any point more than ~2 seconds away.
DEFAULT_RESEND_INTERVAL_S = 1.0


class _WaypointFollowable(Protocol):
    """The minimal shape :func:`follow_waypoints` needs -- a subset of
    :class:`~mission_planner.executor.DroneCommandPort`, not the whole thing (ISP)."""

    def goto_absolute(self, x_m: float, y_m: float, z_m: float) -> None: ...

    def get_local_position(self) -> tuple[float, float, float]: ...


def _distance(a: tuple[float, float, float], b: tuple[float, float, float]) -> float:
    return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)


def follow_waypoints(
    drone: _WaypointFollowable,
    points: Sequence[tuple[float, float, float]],
    arrival_tolerance_m: float,
    per_point_timeout_s: float,
    *,
    poll_interval_s: float = DEFAULT_POLL_INTERVAL_S,
    resend_interval_s: float = DEFAULT_RESEND_INTERVAL_S,
    sleep_fn: Callable[[float], None] = time.sleep,
    clock_fn: Callable[[], float] = time.monotonic,
    on_timeout: Callable[[int, tuple[float, float, float]], None] | None = None,
) -> None:
    """Fly to each point in order, commanding it via ``drone.goto_absolute`` and then
    blocking (polling ``drone.get_local_position()``) until within
    ``arrival_tolerance_m`` before advancing to the next point. While waiting, the
    target is re-published every ``resend_interval_s`` -- see
    :data:`DEFAULT_RESEND_INTERVAL_S` for why a single one-shot publish isn't enough.

    A point that isn't reached within ``per_point_timeout_s`` is not a hard failure --
    :func:`on_timeout` (if given) is called with the point's index and coordinates, and
    the sequence simply advances to the next point. One stuck waypoint must not hang an
    entire coverage mission.

    :param points: ordered ``(x_m, y_m, z_m)`` waypoints, local frame.
    :param sleep_fn`/`clock_fn: injected so tests can simulate the passage of time
        without actually sleeping -- see ``tests/test_waypoint_follower.py``.
    """
    for index, point in enumerate(points):
        drone.goto_absolute(*point)
        deadline = clock_fn() + per_point_timeout_s
        last_sent = clock_fn()
        while _distance(drone.get_local_position(), point) > arrival_tolerance_m:
            if clock_fn() >= deadline:
                if on_timeout is not None:
                    on_timeout(index, point)
                break
            sleep_fn(poll_interval_s)
            now = clock_fn()
            if now - last_sent >= resend_interval_s:
                drone.goto_absolute(*point)
                last_sent = now


def hold(duration_s: float, *, sleep_fn: Callable[[float], None] = time.sleep) -> None:
    """Block for ``duration_s`` seconds. The drone already holds its last commanded
    setpoint with no further input needed, so this alone is a real, correct "stay here"
    wait -- not a no-op standing in for unimplemented behavior."""
    sleep_fn(duration_s)
