"""
Turns a validated :class:`~mission_planner.schema.MissionPlan` into calls against a
:class:`DroneCommandPort`. Deliberately has no idea where that port comes from --
:mod:`mission_planner.ros_bridge` is the only module that binds it to real ROS/MAVROS
calls; tests bind it to an in-memory recorder instead (dependency inversion + Liskov
substitutability at the same seam).

New instruction types are added via :meth:`PlanExecutor.register` (open/closed --
extending behaviour never means editing :meth:`PlanExecutor.execute`). This is the
extension point later project phases (object detection, object tracking, autonomous
navigation) are expected to use once ``DETECT_OBJECT``/``FOLLOW_OBJECT``/
``AUTONOMOUS_NAV`` get real implementations -- see ``README.md``.
"""
from __future__ import annotations

from typing import Any, Callable, Mapping, Protocol, Sequence

from .schema import Instruction, InstructionType, MissionPlan, RESERVED_TYPES

__all__ = [
    "DroneCommandPort",
    "InstructionHandler",
    "UnsupportedInstructionError",
    "ExecutionError",
    "PlanExecutor",
]


class DroneCommandPort(Protocol):
    """The minimal capability surface a plan executor needs from a drone/GCS node.

    Intentionally narrow (interface segregation) -- a handler can reach exactly these
    eleven operations, not a ``GCSServerNode``'s full surface (logger, raw ROS
    publishers/subscriptions, telemetry dict, ...). Any object with these methods
    satisfies this Protocol structurally; no explicit inheritance required, which is
    what lets both the real ROS adapter (``ros_bridge.GCSNodeCommandAdapter``) and a
    plain in-memory test fake serve as the same role.
    """

    def get_local_position(self) -> tuple[float, float, float]:
        """Return the drone's current (x, y, altitude) in meters."""

    def arm(self, value: bool) -> None:
        ...

    def takeoff(self, altitude_m: float) -> None:
        ...

    def set_flight_mode(self, custom_mode: str) -> None:
        """Set the underlying autopilot custom mode string, e.g. "OFFBOARD", "AUTO.LAND"."""

    def set_mission_mode(self, mode: str) -> None:
        """Publish on uav/mission_mode -- one of TRACK/KAMIKAZE/SCAN/GOTO, the
        vocabulary mpc_controller_node.cpp's mission_mode_ state machine understands."""

    def goto_relative(self, dx_m: float, dy_m: float, dz_m: float) -> None:
        """Command a body-relative waypoint offset from the drone's current position."""

    def goto_absolute(self, x_m: float, y_m: float, z_m: float) -> None:
        """Command an absolute local-frame waypoint (e.g. from a map click), unlike
        goto_relative this is not added to the drone's current position."""

    def start_detection(self, target_class: str) -> None:
        """Tell the vision pipeline what to look for (e.g. "person") -- real, working
        vision config, not a flight command."""

    def scan_area(self, vertices: Sequence[tuple[float, float]], altitude_m: float) -> None:
        """Record the area (local-frame polygon) a SCAN_AREA instruction should cover.
        Transmits the bounds for real, but does not itself fly a coverage pattern
        respecting them -- that's WAYPOINT_SEQUENCE's job (see mission_compiler.py,
        which compiles a SCAN_AREA mission step into this instruction followed by a
        WAYPOINT_SEQUENCE tracing the chosen pattern). Implementations should still also
        call set_mission_mode("SCAN") so the existing SCAN behavior/vision escalation
        engages."""

    def goto_sequence(
        self, points: Sequence[tuple[float, float, float]], arrival_tolerance_m: float, per_point_timeout_s: float
    ) -> None:
        """Fly to each point in order, waiting to arrive (within arrival_tolerance_m)
        before advancing, or per_point_timeout_s elapsing (logged and skipped, not a
        hard failure). The real execution primitive behind SCAN_AREA coverage patterns --
        see waypoint_follower.follow_waypoints, which implementations should delegate to."""

    def hold(self, duration_s: float) -> None:
        """Block for duration_s seconds, holding whatever position was last commanded.
        See waypoint_follower.hold."""


InstructionHandler = Callable[[DroneCommandPort, Mapping[str, Any]], str]


class UnsupportedInstructionError(RuntimeError):
    """Raised when a plan step's instruction type has no registered handler --
    either because it's one of the RESERVED_TYPES (a later-phase instruction that
    hasn't been implemented yet) or a genuinely unknown type. Never silently skipped:
    a flight command that can't be carried out must be reported, not swallowed."""


class ExecutionError(RuntimeError):
    """Raised when a registered handler itself fails while executing a step."""


def _handle_takeoff(drone: DroneCommandPort, params: Mapping[str, Any]) -> str:
    altitude_m = float(params["altitude_m"])
    drone.arm(True)
    drone.takeoff(altitude_m)
    drone.set_flight_mode("OFFBOARD")
    return f"TAKEOFF: arming and climbing to {altitude_m:.1f}m."


def _handle_land(drone: DroneCommandPort, params: Mapping[str, Any]) -> str:
    drone.set_flight_mode("AUTO.LAND")
    return "LAND: returning to auto-land."


def _handle_goto(drone: DroneCommandPort, params: Mapping[str, Any]) -> str:
    dx_m, dy_m, dz_m = float(params["dx_m"]), float(params["dy_m"]), float(params["dz_m"])
    drone.set_mission_mode("GOTO")
    drone.set_flight_mode("OFFBOARD")
    drone.goto_relative(dx_m, dy_m, dz_m)
    return f"GOTO: moving by (dx={dx_m:.1f}, dy={dy_m:.1f}, dz={dz_m:.1f})m."


def _handle_nav_to_point(drone: DroneCommandPort, params: Mapping[str, Any]) -> str:
    x_m, y_m, z_m = float(params["x_m"]), float(params["y_m"]), float(params["z_m"])
    drone.set_mission_mode("GOTO")
    drone.set_flight_mode("OFFBOARD")
    drone.goto_absolute(x_m, y_m, z_m)
    return f"NAV_TO_POINT: navigating to ({x_m:.1f}, {y_m:.1f}, {z_m:.1f})."


def _handle_scan(drone: DroneCommandPort, params: Mapping[str, Any]) -> str:
    drone.set_mission_mode("SCAN")
    drone.set_flight_mode("OFFBOARD")
    return "SCAN: search pattern engaged."


def _handle_scan_area(drone: DroneCommandPort, params: Mapping[str, Any]) -> str:
    vertices = [(float(v["x_m"]), float(v["y_m"])) for v in params["vertices"]]
    altitude_m = float(params["altitude_m"])
    drone.scan_area(vertices, altitude_m)
    drone.set_mission_mode("SCAN")
    drone.set_flight_mode("OFFBOARD")
    # Honest about the current limitation (see ROADMAP.md, "Team boundary"): the area is
    # recorded/transmitted for real, but no flight-control node flies a pattern bounded by
    # it yet -- today's SCAN behavior (fixed-radius, centered on the trigger point) is what
    # actually engages.
    return (
        f"SCAN_AREA: {len(vertices)} noktalı alan kaydedildi, ancak sınırlara uyan tarama "
        "deseni henüz uçuş kontrolüne bağlanmadı -- mevcut sabit yarıçaplı tarama devrede."
    )


def _handle_detect_object(drone: DroneCommandPort, params: Mapping[str, Any]) -> str:
    target_class = params["target_class"]
    drone.start_detection(target_class)
    return f"DETECT_OBJECT: aranan hedef sınıfı '{target_class}' olarak ayarlandı."


def _handle_hold(drone: DroneCommandPort, params: Mapping[str, Any]) -> str:
    duration_s = float(params["duration_s"])
    drone.hold(duration_s)
    return f"HOLD: {duration_s:.0f} saniye pozisyonda beklendi."


def _handle_waypoint_sequence(drone: DroneCommandPort, params: Mapping[str, Any]) -> str:
    points = [(float(p["x_m"]), float(p["y_m"]), float(p["z_m"])) for p in params["points"]]
    arrival_tolerance_m = float(params["arrival_tolerance_m"])
    per_point_timeout_s = float(params["per_point_timeout_s"])
    drone.goto_sequence(points, arrival_tolerance_m, per_point_timeout_s)
    return f"WAYPOINT_SEQUENCE: {len(points)} noktalı rota tamamlandı."


def _handle_track(drone: DroneCommandPort, params: Mapping[str, Any]) -> str:
    drone.set_mission_mode("TRACK")
    drone.set_flight_mode("OFFBOARD")
    return "TRACK: tracking mode engaged."


def _handle_kamikaze(drone: DroneCommandPort, params: Mapping[str, Any]) -> str:
    drone.set_mission_mode("KAMIKAZE")
    drone.set_flight_mode("OFFBOARD")
    return "KAMIKAZE: engaging target."


def _handle_clarify(drone: DroneCommandPort, params: Mapping[str, Any]) -> str:
    # No ROS effect on purpose -- plan.reply already carries the clarifying question.
    return ""


_DEFAULT_HANDLERS: dict[InstructionType, InstructionHandler] = {
    InstructionType.TAKEOFF: _handle_takeoff,
    InstructionType.LAND: _handle_land,
    InstructionType.GOTO: _handle_goto,
    InstructionType.NAV_TO_POINT: _handle_nav_to_point,
    InstructionType.SCAN: _handle_scan,
    InstructionType.SCAN_AREA: _handle_scan_area,
    InstructionType.TRACK: _handle_track,
    InstructionType.KAMIKAZE: _handle_kamikaze,
    InstructionType.DETECT_OBJECT: _handle_detect_object,
    InstructionType.HOLD: _handle_hold,
    InstructionType.WAYPOINT_SEQUENCE: _handle_waypoint_sequence,
    InstructionType.CLARIFY: _handle_clarify,
}


class PlanExecutor:
    """Runs a :class:`MissionPlan` step by step against a :class:`DroneCommandPort`.

    Stops at the first failing step -- a flight plan is not "best effort"; if step 2
    of 3 can't be carried out, steps 3+ (which may include arm/takeoff/mode changes)
    must not run silently after a partial failure.
    """

    def __init__(self, extra_handlers: Mapping[InstructionType, InstructionHandler] | None = None) -> None:
        self._handlers: dict[InstructionType, InstructionHandler] = dict(_DEFAULT_HANDLERS)
        if extra_handlers:
            self._handlers.update(extra_handlers)

    def register(self, instr_type: InstructionType, handler: InstructionHandler) -> None:
        """Register (or override) the handler for an instruction type. This is the
        open/closed extension point for later phases -- e.g. once object detection
        is implemented: ``executor.register(InstructionType.DETECT_OBJECT, handler)``."""
        self._handlers[instr_type] = handler

    def execute(self, plan: MissionPlan, drone: DroneCommandPort) -> list[str]:
        results: list[str] = []
        for step_index, instruction in enumerate(plan.instructions):
            handler = self._handlers.get(instruction.type)
            if handler is None:
                reason = "reserved for a later phase" if instruction.type in RESERVED_TYPES else "unknown"
                raise UnsupportedInstructionError(
                    f"step {step_index} ({instruction.type.value}): no executor handler registered ({reason})"
                )
            results.append(self._run_step(step_index, instruction, handler, drone))
        return [r for r in results if r]

    @staticmethod
    def _run_step(
        step_index: int,
        instruction: Instruction,
        handler: InstructionHandler,
        drone: DroneCommandPort,
    ) -> str:
        try:
            return handler(drone, instruction.params)
        except UnsupportedInstructionError:
            raise
        except Exception as exc:  # noqa: BLE001 - deliberately wraps any handler failure
            raise ExecutionError(f"step {step_index} ({instruction.type.value}) failed: {exc}") from exc
