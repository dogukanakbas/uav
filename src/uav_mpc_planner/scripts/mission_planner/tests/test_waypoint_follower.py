import unittest

from mission_planner.waypoint_follower import follow_waypoints, hold


class _ImmediateArrivalDrone:
    """Reports itself as already at whatever point was last commanded -- simulates a
    drone that "arrives" the instant it's told to go somewhere."""

    def __init__(self):
        self.goto_calls: list[tuple[float, float, float]] = []
        self._position = (0.0, 0.0, 0.0)

    def goto_absolute(self, x_m, y_m, z_m):
        self.goto_calls.append((x_m, y_m, z_m))
        self._position = (x_m, y_m, z_m)

    def get_local_position(self):
        return self._position


class _NeverArrivesDrone:
    """Never reports itself as within tolerance of the commanded point -- exercises the
    per-point timeout path."""

    def __init__(self):
        self.goto_calls: list[tuple[float, float, float]] = []

    def goto_absolute(self, x_m, y_m, z_m):
        self.goto_calls.append((x_m, y_m, z_m))

    def get_local_position(self):
        return (999.0, 999.0, 999.0)


class _FakeClock:
    """Advances by a fixed step every time it's read -- lets a real per_point_timeout_s
    deadline logic run to completion without a single real second passing in the test."""

    def __init__(self, step: float = 1.0):
        self._now = 0.0
        self._step = step

    def __call__(self) -> float:
        self._now += self._step
        return self._now


class FollowWaypointsTests(unittest.TestCase):
    def test_calls_goto_absolute_once_per_point_in_order(self):
        drone = _ImmediateArrivalDrone()
        points = [(1.0, 0.0, 5.0), (2.0, 0.0, 5.0), (3.0, 1.0, 5.0)]
        follow_waypoints(drone, points, arrival_tolerance_m=1.0, per_point_timeout_s=10.0, sleep_fn=lambda s: None)
        self.assertEqual(drone.goto_calls, points)

    def test_no_sleep_needed_when_already_at_each_point(self):
        drone = _ImmediateArrivalDrone()
        sleep_calls = []
        follow_waypoints(
            drone, [(1.0, 0.0, 5.0)], arrival_tolerance_m=1.0, per_point_timeout_s=10.0,
            sleep_fn=lambda s: sleep_calls.append(s),
        )
        self.assertEqual(sleep_calls, [])

    def test_timeout_path_advances_and_reports_via_on_timeout(self):
        drone = _NeverArrivesDrone()
        timed_out = []
        follow_waypoints(
            drone,
            [(1.0, 0.0, 5.0), (2.0, 0.0, 5.0)],
            arrival_tolerance_m=0.5,
            per_point_timeout_s=3.0,
            sleep_fn=lambda s: None,
            clock_fn=_FakeClock(step=1.0),
            on_timeout=lambda index, point: timed_out.append((index, point)),
        )
        # Both points get commanded (at least once each -- resends may add more, see
        # test_resends_target_periodically_while_waiting) even though neither is ever
        # "reached".
        self.assertGreaterEqual(len(drone.goto_calls), 2)
        self.assertEqual(timed_out, [(0, (1.0, 0.0, 5.0)), (1, (2.0, 0.0, 5.0))])

    def test_resends_target_periodically_while_waiting(self):
        # A point more than ~2 seconds away (mpc_python_node.py's gcs_waypoint
        # freshness window) needs to be re-published while follow_waypoints waits for
        # arrival -- a single one-shot publish per point isn't enough (found via the
        # Aug 17 live smoke test, see waypoint_follower.py's DEFAULT_RESEND_INTERVAL_S).
        drone = _NeverArrivesDrone()
        follow_waypoints(
            drone,
            [(1.0, 0.0, 5.0)],
            arrival_tolerance_m=0.5,
            per_point_timeout_s=10.0,
            resend_interval_s=2.0,
            sleep_fn=lambda s: None,
            clock_fn=_FakeClock(step=1.0),
        )
        self.assertGreater(len(drone.goto_calls), 1)
        self.assertTrue(all(call == (1.0, 0.0, 5.0) for call in drone.goto_calls))

    def test_on_timeout_not_called_when_point_is_reached(self):
        drone = _ImmediateArrivalDrone()
        timed_out = []
        follow_waypoints(
            drone, [(1.0, 0.0, 5.0)], arrival_tolerance_m=1.0, per_point_timeout_s=10.0,
            sleep_fn=lambda s: None, on_timeout=lambda index, point: timed_out.append((index, point)),
        )
        self.assertEqual(timed_out, [])


class HoldTests(unittest.TestCase):
    def test_hold_calls_injected_sleep_with_duration(self):
        calls = []
        hold(42.0, sleep_fn=lambda s: calls.append(s))
        self.assertEqual(calls, [42.0])


if __name__ == "__main__":
    unittest.main()
