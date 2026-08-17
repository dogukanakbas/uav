import unittest

from mission_planner.fly_target import select_fly_target

DEFAULT_TARGET = (20.0, 20.0, -5.0)


class SelectFlyTargetTests(unittest.TestCase):
    def test_no_mission_mode_uses_default_target(self):
        result = select_fly_target(
            mission_mode=None, gcs_waypoint_ned=(1.0, 2.0, -3.0), gcs_waypoint_time=100.0,
            default_target=DEFAULT_TARGET, now=100.5,
        )
        self.assertEqual(result, DEFAULT_TARGET)

    def test_unrecognized_mission_mode_uses_default_target(self):
        result = select_fly_target(
            mission_mode="KAMIKAZE", gcs_waypoint_ned=(1.0, 2.0, -3.0), gcs_waypoint_time=100.0,
            default_target=DEFAULT_TARGET, now=100.5,
        )
        self.assertEqual(result, DEFAULT_TARGET)

    def test_fresh_scan_waypoint_is_used(self):
        # SCAN_AREA's WAYPOINT_SEQUENCE streams waypoints while mission_mode="SCAN" (not
        # "GOTO") so yolo_target_tracker.py's SCAN->KAMIKAZE auto-escalation keeps
        # working during a coverage flight -- this must be honored too, not just GOTO.
        waypoint = (10.0, -5.0, -8.0)
        result = select_fly_target(
            mission_mode="SCAN", gcs_waypoint_ned=waypoint, gcs_waypoint_time=100.0,
            default_target=DEFAULT_TARGET, now=100.5, staleness_s=2.0,
        )
        self.assertEqual(result, waypoint)

    def test_stale_scan_waypoint_falls_back_to_default(self):
        waypoint = (10.0, -5.0, -8.0)
        result = select_fly_target(
            mission_mode="SCAN", gcs_waypoint_ned=waypoint, gcs_waypoint_time=100.0,
            default_target=DEFAULT_TARGET, now=105.0, staleness_s=2.0,
        )
        self.assertEqual(result, DEFAULT_TARGET)

    def test_no_waypoint_received_yet_uses_default_target(self):
        result = select_fly_target(
            mission_mode="GOTO", gcs_waypoint_ned=None, gcs_waypoint_time=None,
            default_target=DEFAULT_TARGET, now=100.5,
        )
        self.assertEqual(result, DEFAULT_TARGET)

    def test_fresh_goto_waypoint_is_used(self):
        waypoint = (10.0, -5.0, -8.0)
        result = select_fly_target(
            mission_mode="GOTO", gcs_waypoint_ned=waypoint, gcs_waypoint_time=100.0,
            default_target=DEFAULT_TARGET, now=100.5, staleness_s=2.0,
        )
        self.assertEqual(result, waypoint)

    def test_stale_goto_waypoint_falls_back_to_default(self):
        waypoint = (10.0, -5.0, -8.0)
        result = select_fly_target(
            mission_mode="GOTO", gcs_waypoint_ned=waypoint, gcs_waypoint_time=100.0,
            default_target=DEFAULT_TARGET, now=105.0, staleness_s=2.0,
        )
        self.assertEqual(result, DEFAULT_TARGET)

    def test_waypoint_exactly_at_staleness_boundary_is_still_fresh(self):
        # age == staleness_s is not yet "over" the bound (strict >), so it's still used.
        waypoint = (10.0, -5.0, -8.0)
        result = select_fly_target(
            mission_mode="GOTO", gcs_waypoint_ned=waypoint, gcs_waypoint_time=100.0,
            default_target=DEFAULT_TARGET, now=102.0, staleness_s=2.0,
        )
        self.assertEqual(result, waypoint)

    def test_waypoint_just_over_staleness_boundary_falls_back(self):
        waypoint = (10.0, -5.0, -8.0)
        result = select_fly_target(
            mission_mode="GOTO", gcs_waypoint_ned=waypoint, gcs_waypoint_time=100.0,
            default_target=DEFAULT_TARGET, now=102.001, staleness_s=2.0,
        )
        self.assertEqual(result, DEFAULT_TARGET)


if __name__ == "__main__":
    unittest.main()
