"""
Pure target-selection logic shared with `scripts/mpc_python_node.py` (the PX4-native
swarm stack's own control node). Lives here, not inline in that file, specifically so it
stays unit-testable without ROS installed: `mpc_python_node.py` imports `rclpy` and
`px4_msgs` unconditionally at module level, so nothing defined inside it can be imported
by the rclpy-free test suite this package otherwise maintains.
"""
from __future__ import annotations


#: Mission modes that accept a fresh uav/gcs_waypoint as the FLY-state target.
#: "GOTO" is a plain chat/map "go here" command. "SCAN" is included too because
#: mission_compiler.py's SCAN_AREA step sets mission_mode="SCAN" (not "GOTO") *before*
#: streaming its WAYPOINT_SEQUENCE waypoints -- deliberately, so
#: yolo_target_tracker.py's SCAN->KAMIKAZE auto-escalation (which checks
#: mission_mode == "SCAN") keeps working during a coverage flight. Without "SCAN" here,
#: a SCAN_AREA/WAYPOINT_SEQUENCE mission's waypoints were silently ignored -- found via
#: the Aug 17 live smoke test (see ROADMAP.md), not caught by unit tests since they only
#: exercise the DroneCommandPort call sequence, not this mission_mode gating semantic.
_WAYPOINT_ACCEPTING_MODES = ("GOTO", "SCAN")


def select_fly_target(mission_mode, gcs_waypoint_ned, gcs_waypoint_time, default_target, now, staleness_s=2.0):
    """Pick the FLY-state target for `mpc_python_node.py`: a fresh externally-commanded
    waypoint (from GCS chat, the map's click-to-waypoint UI, or a SCAN_AREA coverage
    flight, via `ros_bridge_px4_native.Px4NativeCommandAdapter` --
    ``mission_mode`` in :data:`_WAYPOINT_ACCEPTING_MODES` plus a recent
    ``gcs_waypoint_ned``) if one has arrived recently, otherwise the node's own built-in
    demo target.

    :param mission_mode: last value received on ``uav/mission_mode``, or ``None``.
    :param gcs_waypoint_ned: last waypoint received on ``uav/gcs_waypoint``, already
        converted to NED (matches `mpc_python_node.py`'s own `current_pos`/`target_pos`
        convention), or ``None`` if none has arrived yet.
    :param gcs_waypoint_time: ``time.time()``-style float timestamp of when
        ``gcs_waypoint_ned`` was received, or ``None``.
    :param default_target: fallback target (the node's built-in demo mission) when no
        fresh external command is available.
    :param now: ``time.time()``-style float for "now".
    :param staleness_s: how old ``gcs_waypoint_ned`` is allowed to be before falling back
        to ``default_target`` -- same "don't keep flying toward a stale command" spirit as
        `mpc_controller_node.cpp`'s `target_lost` hover behavior on the MAVROS stack.
    """
    if mission_mode not in _WAYPOINT_ACCEPTING_MODES or gcs_waypoint_ned is None or gcs_waypoint_time is None:
        return default_target
    if (now - gcs_waypoint_time) > staleness_s:
        return default_target
    return gcs_waypoint_ned
