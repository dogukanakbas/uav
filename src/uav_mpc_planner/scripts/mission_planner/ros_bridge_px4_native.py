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

Scope today (see ROADMAP.md / the plan this was built from): `NAV_TO_POINT`, `GOTO` (both
absolute and relative movement), and `DETECT_OBJECT` (real vision config, forwarded to
`webcam_yolo_node.py` via `yolo_target_tracker.py`) work. `SCAN_AREA`'s area bounds are
transmitted for real but not yet flown by anything on this stack -- same honest
"transmitted, not executed" note as `ros_bridge.py`. `mpc_python_node.py` already arms and
takes off on its own, unprompted -- unlike the MAVROS stack, nobody needs to send it
TAKEOFF/LAND/arm commands, so those stay clearly-logged no-ops here rather than
pretending to support something that isn't wired up. Extending them is future work
(ROADMAP.md), not a silent limitation.
"""
from __future__ import annotations

from typing import TYPE_CHECKING, Sequence

from geometry_msgs.msg import Point32, PolygonStamped, PoseStamped
from std_msgs.msg import String

from . import waypoint_follower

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
        self._detect_target_class_pub = node.create_publisher(
            String, f"/{target_namespace}/uav/detect_target_class", 10
        )
        self._scan_area_pub = node.create_publisher(PolygonStamped, f"/{target_namespace}/uav/scan_area", 10)
        self._last_position: tuple[float, float, float] | None = None
        node.create_subscription(
            PoseStamped, f"/{target_namespace}/uav/local_position", self._local_position_callback, 10
        )

    def _local_position_callback(self, msg: PoseStamped) -> None:
        self._last_position = (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z)

    def get_local_position(self) -> tuple[float, float, float]:
        if self._last_position is None:
            self._node.get_logger().warning(
                f"Px4NativeCommandAdapter: no uav/local_position received yet for "
                f"'{self._target_namespace}' -- returning (0, 0, 0). A relative GOTO sent "
                "right now would be computed from this fallback, not the drone's real "
                "position; wait for telemetry before commanding one."
            )
            return (0.0, 0.0, 0.0)
        return self._last_position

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
        x, y, z = self.get_local_position()
        self._publish_waypoint(x + dx_m, y + dy_m, z + dz_m)

    def goto_absolute(self, x_m: float, y_m: float, z_m: float) -> None:
        self._publish_waypoint(x_m, y_m, z_m)

    def start_detection(self, target_class: str) -> None:
        msg = String()
        msg.data = target_class
        self._detect_target_class_pub.publish(msg)

    def scan_area(self, vertices: Sequence[tuple[float, float]], altitude_m: float) -> None:
        polygon = PolygonStamped()
        polygon.header.stamp = self._node.get_clock().now().to_msg()
        polygon.header.frame_id = "map"
        polygon.polygon.points = [
            Point32(x=float(x), y=float(y), z=float(altitude_m)) for x, y in vertices
        ]
        self._scan_area_pub.publish(polygon)

    def goto_sequence(
        self, points: Sequence[tuple[float, float, float]], arrival_tolerance_m: float, per_point_timeout_s: float
    ) -> None:
        def _log_timeout(index: int, point: tuple[float, float, float]) -> None:
            self._node.get_logger().warning(
                f"goto_sequence({self._target_namespace}): waypoint {index} {point} not "
                f"reached within {per_point_timeout_s}s -- moving on to the next point."
            )

        waypoint_follower.follow_waypoints(
            self, points, arrival_tolerance_m, per_point_timeout_s, on_timeout=_log_timeout
        )

    def hold(self, duration_s: float) -> None:
        waypoint_follower.hold(duration_s)

    def _publish_waypoint(self, x: float, y: float, z: float) -> None:
        waypoint = PoseStamped()
        waypoint.header.stamp = self._node.get_clock().now().to_msg()
        waypoint.header.frame_id = "map"
        waypoint.pose.position.x = x
        waypoint.pose.position.y = y
        waypoint.pose.position.z = z
        self._waypoint_pub.publish(waypoint)
