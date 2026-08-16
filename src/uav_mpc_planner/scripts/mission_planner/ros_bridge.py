"""
The one module in this subpackage allowed to know about ``GCSServerNode``'s concrete
shape, and the only one that needs real ROS message types (``std_msgs``,
``geometry_msgs``) importable. Everything else in ``mission_planner/`` stays
ROS-ignorant on purpose (see the package docstring) -- this file is the adapter that
closes the gap between the generic :class:`~mission_planner.executor.DroneCommandPort`
Protocol and the actual publishers/services ``GCSServerNode`` already owns.

Note it does *not* import ``rclpy`` itself -- it only calls methods on whatever node
instance is handed to it and constructs plain ROS message objects, so importing this
module still doesn't require ``rclpy`` to be initialized (only ``std_msgs``/
``geometry_msgs`` to be importable, which is unavoidable for any code that touches
real ROS messages).
"""
from __future__ import annotations

from typing import TYPE_CHECKING, Sequence

from geometry_msgs.msg import Point32, PolygonStamped, PoseStamped
from std_msgs.msg import String

from . import waypoint_follower

if TYPE_CHECKING:
    from gcs_server_node import GCSServerNode

__all__ = ["GCSNodeCommandAdapter"]


class GCSNodeCommandAdapter:
    """Binds :class:`~mission_planner.executor.DroneCommandPort` to
    ``GCSServerNode``'s existing ``send_arm``/``send_takeoff``/``send_setmode``/
    ``mode_pub``/``waypoint_pub``/``telemetry`` plumbing.

    Preserves two behaviors of the pre-refactor ``handle_chat_command`` exactly,
    since dropping either would be a silent regression:
      * ``set_mission_mode`` also updates ``node.telemetry["mission"]`` -- the GCS
        web dashboard reads this field directly for the "MISSION" status chip.
      * ``goto_relative``/``goto_absolute`` stamp the waypoint with
        ``node.get_clock().now().to_msg()``, same as the original inline waypoint-publishing
        code. ``goto_absolute`` (map-click-driven missions, see ``manual_plan.py``) publishes
        the given coordinates as-is; ``goto_relative`` (chat-driven, e.g. "10 metre ileri")
        adds them to the drone's current position first.
    """

    def __init__(self, node: "GCSServerNode") -> None:
        self._node = node
        # Self-created (not pre-existing attributes on GCSServerNode like mode_pub/
        # waypoint_pub) -- newer capabilities own their publishers directly, same
        # pattern Px4NativeCommandAdapter already uses.
        self._detect_target_class_pub = node.create_publisher(String, "uav/detect_target_class", 10)
        self._scan_area_pub = node.create_publisher(PolygonStamped, "uav/scan_area", 10)

    def get_local_position(self) -> tuple[float, float, float]:
        telemetry = self._node.telemetry
        return telemetry["x"], telemetry["y"], telemetry["altitude"]

    def arm(self, value: bool) -> None:
        self._node.send_arm(value)

    def takeoff(self, altitude_m: float) -> None:
        self._node.send_takeoff(altitude_m)

    def set_flight_mode(self, custom_mode: str) -> None:
        self._node.send_setmode(custom_mode)

    def set_mission_mode(self, mode: str) -> None:
        msg = String()
        msg.data = mode
        self._node.mode_pub.publish(msg)
        self._node.telemetry["mission"] = mode

    def goto_relative(self, dx_m: float, dy_m: float, dz_m: float) -> None:
        x, y, altitude = self.get_local_position()
        self._publish_waypoint(x + dx_m, y + dy_m, altitude + dz_m)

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
                f"goto_sequence: waypoint {index} {point} not reached within "
                f"{per_point_timeout_s}s -- moving on to the next point."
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
        self._node.waypoint_pub.publish(waypoint)
