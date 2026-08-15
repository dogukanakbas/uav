"""
Binds :class:`~mission_planner.executor.DroneCommandPort` to the PX4-native swarm stack
(`scripts/mpc_python_node.py`), the counterpart to `ros_bridge.py`'s
`GCSNodeCommandAdapter` for the MAVROS stack. Deliberately a separate file/class (SRP):
`ros_bridge.py` already scopes itself to MAVROS/`GCSServerNode` knowledge in its own
docstring, and this adapter knows a different set of conventions (PX4-native topic
names, NED coordinates, per-drone namespacing) and isn't tied to `GCSServerNode`'s shape
at all -- it only needs a plain `rclpy.Node` (for `create_publisher`/`get_clock`) plus a
target namespace string.

Like `ros_bridge.py`, this file needs real ROS message types importable and is therefore
excluded from the rclpy-free unit test suite -- see `mission_planner/README.md`.

Scope today (see ROADMAP.md / the plan this was built from): only `NAV_TO_POINT` does
anything real on this stack. `mpc_python_node.py` already arms and takes off on its own,
unprompted -- unlike the MAVROS stack, nobody needs to send it TAKEOFF/LAND/arm commands,
so those become clearly-logged no-ops here rather than pretending to support something
that isn't wired up. Extending them is future work (ROADMAP.md), not a silent limitation.
"""
from __future__ import annotations

from typing import TYPE_CHECKING

from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String

if TYPE_CHECKING:
    from rclpy.node import Node

__all__ = ["Px4NativeCommandAdapter"]


class Px4NativeCommandAdapter:
    """Publishes mission commands to one target drone's namespaced topics in the
    PX4-native swarm (e.g. ``/px4_1/uav/mission_mode``, ``/px4_1/uav/gcs_waypoint``),
    consumed by that drone's own `mpc_python_node.py` instance
    (`select_fly_target()`/`mission_mode_callback`/`gcs_waypoint_callback`).

    Constructed from the unnamespaced, shared `gcs_server_node` -- not from inside the
    target drone's own namespace -- so publishers use explicit absolute topic names
    rather than relative ones.
    """

    def __init__(self, node: "Node", target_namespace: str) -> None:
        self._node = node
        self._target_namespace = target_namespace
        self._mode_pub = node.create_publisher(String, f"/{target_namespace}/uav/mission_mode", 10)
        self._waypoint_pub = node.create_publisher(PoseStamped, f"/{target_namespace}/uav/gcs_waypoint", 10)

    def get_local_position(self) -> tuple[float, float, float]:
        # Not available from gcs_server_node for this stack yet (it only subscribes to
        # MAVROS telemetry topics) -- harmless because only NAV_TO_POINT (absolute, does
        # not need the current position) is registered as meaningful here; see
        # mission_planner/README.md's scope note for this adapter.
        self._node.get_logger().warning(
            f"Px4NativeCommandAdapter.get_local_position() has no data source for "
            f"'{self._target_namespace}' yet -- returning (0, 0, 0)."
        )
        return (0.0, 0.0, 0.0)

    def arm(self, value: bool) -> None:
        self._node.get_logger().info(
            f"arm({value}) ignored: '{self._target_namespace}' arms itself automatically "
            "on the PX4-native stack -- not supported as an external command yet."
        )

    def takeoff(self, altitude_m: float) -> None:
        self._node.get_logger().info(
            f"takeoff({altitude_m}) ignored: '{self._target_namespace}' takes off on its "
            "own automatically on the PX4-native stack -- not supported as an external "
            "command yet."
        )

    def set_flight_mode(self, custom_mode: str) -> None:
        self._node.get_logger().info(
            f"set_flight_mode({custom_mode!r}) ignored: the PX4-native stack's flight "
            "mode is managed by mpc_python_node.py's own state machine, not by an "
            "external MAVROS-style mode string."
        )

    def set_mission_mode(self, mode: str) -> None:
        msg = String()
        msg.data = mode
        self._mode_pub.publish(msg)

    def goto_relative(self, dx_m: float, dy_m: float, dz_m: float) -> None:
        raise NotImplementedError(
            "GOTO (relative) is not supported on the PX4-native stack yet -- it needs "
            "the drone's current position, which this adapter has no source for. Use "
            "NAV_TO_POINT (absolute, e.g. from the map) instead."
        )

    def goto_absolute(self, x_m: float, y_m: float, z_m: float) -> None:
        waypoint = PoseStamped()
        waypoint.header.stamp = self._node.get_clock().now().to_msg()
        waypoint.header.frame_id = "map"
        waypoint.pose.position.x = x_m
        waypoint.pose.position.y = y_m
        waypoint.pose.position.z = z_m
        self._waypoint_pub.publish(waypoint)
