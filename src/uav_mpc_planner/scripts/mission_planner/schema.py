"""
Plan wire format: the JSON shape produced by an :class:`~mission_planner.llm_provider.LLMProvider`
and consumed by :class:`~mission_planner.executor.PlanExecutor`.

    {
      "instructions": [{"type": "TAKEOFF", "params": {"altitude_m": 5.0}}],
      "reply": "Anlasildi komutanim, 5 metre irtifaya kalkis yapiyorum."
    }

This module has exactly one responsibility (SRP): turn an untrusted ``dict`` (usually
freshly ``json.loads``-ed from an LLM response) into a validated, immutable
:class:`MissionPlan`, or raise :class:`SchemaError` with a message precise enough to
debug a bad LLM/rule-based response. It performs no I/O and knows nothing about ROS,
mission execution, or how the plan was produced.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from numbers import Real
from typing import Any, Callable, Mapping


class InstructionType(str, Enum):
    """Drone instruction vocabulary understood by the plan format.

    Split into two groups on purpose (see README.md "Known rough edges" style):
    the ones :class:`~mission_planner.executor.PlanExecutor` actually has a handler
    for today, and the ones reserved for later project phases (object detection,
    object tracking, autonomous navigation) that are already valid to *plan* but not
    yet valid to *execute*.
    """

    # --- Implemented: PlanExecutor has a real handler for these ---
    TAKEOFF = "TAKEOFF"
    LAND = "LAND"
    GOTO = "GOTO"
    NAV_TO_POINT = "NAV_TO_POINT"
    SCAN = "SCAN"
    SCAN_AREA = "SCAN_AREA"
    TRACK = "TRACK"
    KAMIKAZE = "KAMIKAZE"
    DETECT_OBJECT = "DETECT_OBJECT"
    HOLD = "HOLD"  # block for a fixed duration, holding the last commanded position
    WAYPOINT_SEQUENCE = "WAYPOINT_SEQUENCE"  # fly an ordered list of points, waiting for
    # arrival between each -- the real execution primitive behind SCAN_AREA coverage
    # patterns, see mission_compiler.py and waypoint_follower.py.
    CLARIFY = "CLARIFY"  # pseudo-instruction: no ROS effect, `reply` asks the operator to rephrase

    # --- Reserved for later phases: schema-valid, executor raises UnsupportedInstructionError ---
    WAIT = "WAIT"
    RTL = "RTL"
    # Intended future params (not enforced yet, no validator below): {"target_class": str,
    # "area_vertices": [{"x_m": float, "y_m": float}, ...]} -- "follow this class, but never
    # outside this area." Documented now so Phase A's DETECT_OBJECT/SCAN_AREA plumbing has a
    # contract to build against without another schema redesign; not implemented because the
    # actual pursuit/geofence-enforcement flight behavior is flight-control work (see
    # ROADMAP.md, "Team boundary").
    FOLLOW_OBJECT = "FOLLOW_OBJECT"
    AUTONOMOUS_NAV = "AUTONOMOUS_NAV"


#: Instruction types PlanExecutor can currently carry out on the drone.
IMPLEMENTED_TYPES: frozenset[InstructionType] = frozenset(
    {
        InstructionType.TAKEOFF,
        InstructionType.LAND,
        InstructionType.GOTO,
        InstructionType.NAV_TO_POINT,
        InstructionType.SCAN,
        InstructionType.SCAN_AREA,
        InstructionType.TRACK,
        InstructionType.KAMIKAZE,
        InstructionType.DETECT_OBJECT,
        InstructionType.HOLD,
        InstructionType.WAYPOINT_SEQUENCE,
        InstructionType.CLARIFY,
    }
)

#: Instruction types that are valid *plan* vocabulary but have no executor handler
#: yet. Extension point for later phases -- see mission_planner/README.md.
RESERVED_TYPES: frozenset[InstructionType] = frozenset(InstructionType) - IMPLEMENTED_TYPES

# Sanity bounds. These exist to catch a hallucinating/misbehaving LLM before a
# command reaches the drone, not to encode real flight envelope limits (those live
# in config/mpc_params.yaml for the MPC stack).
MAX_TAKEOFF_ALTITUDE_M = 100.0
MAX_GOTO_DELTA_M = 500.0

#: Sanity bound for NAV_TO_POINT's *absolute* local-frame coordinates (map-click-driven
#: missions), as opposed to MAX_GOTO_DELTA_M which bounds a *relative* offset per command.
MAX_ABS_COORD_M = 1000.0

#: SCAN_AREA needs at least a triangle -- fewer points isn't an area.
MIN_SCAN_AREA_VERTICES = 3

#: HOLD's sanity ceiling -- 10 minutes, matching the longest hold anyone has actually
#: asked for so far. Not a real endurance limit, just a hallucinating-LLM/misclick guard
#: like the other bounds in this module.
MAX_HOLD_SECONDS = 600.0

#: WAYPOINT_SEQUENCE sanity ceiling -- guards against a coverage pattern generated from a
#: huge or misclicked polygon with very fine spacing turning into an unbounded flight
#: plan. mission_compiler.py enforces this after generating a pattern's points.
MAX_WAYPOINTS_PER_SEQUENCE = 150

#: Defaults mission_compiler.py uses when compiling a SCAN_AREA step's WAYPOINT_SEQUENCE
#: -- how close counts as "arrived," and how long to wait for one waypoint before giving
#: up on it and moving to the next (see waypoint_follower.follow_waypoints).
DEFAULT_ARRIVAL_TOLERANCE_M = 1.5
DEFAULT_PER_POINT_TIMEOUT_S = 30.0

#: Altitude used for a TAKEOFF instruction when the operator's command doesn't name
#: one explicitly (e.g. "kalkis yap" / "take off" with no number). Shared by
#: llm_provider.py (RuleBasedLLMProvider fills this in) and gcs_server_node.py (the
#: previous hardcoded call used 493.0m, almost certainly a typo for this).
DEFAULT_TAKEOFF_ALTITUDE_M = 5.0


class SchemaError(ValueError):
    """Raised when a raw dict does not conform to the plan wire format."""


@dataclass(frozen=True)
class Instruction:
    """One step of a :class:`MissionPlan`."""

    type: InstructionType
    params: Mapping[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class MissionPlan:
    """A validated, ordered sequence of :class:`Instruction`\\ s plus an
    operator-facing reply string, in whichever language the operator used."""

    instructions: tuple[Instruction, ...]
    reply: str


def _require_numeric(params: Mapping[str, Any], key: str) -> float:
    value = params.get(key)
    if not isinstance(value, Real) or isinstance(value, bool):
        raise SchemaError(f"params.{key} must be a number, got {value!r}")
    return float(value)


def _require_exact_keys(instr_type: InstructionType, params: Mapping[str, Any], expected: set[str]) -> None:
    actual = set(params.keys())
    if actual != expected:
        raise SchemaError(
            f"{instr_type.value} params must have exactly the keys {sorted(expected)}, got {sorted(actual)}"
        )


def _validate_takeoff(params: Mapping[str, Any]) -> None:
    _require_exact_keys(InstructionType.TAKEOFF, params, {"altitude_m"})
    altitude_m = _require_numeric(params, "altitude_m")
    if not (0.0 < altitude_m <= MAX_TAKEOFF_ALTITUDE_M):
        raise SchemaError(
            f"TAKEOFF params.altitude_m must be in (0, {MAX_TAKEOFF_ALTITUDE_M}], got {altitude_m}"
        )


def _validate_goto(params: Mapping[str, Any]) -> None:
    _require_exact_keys(InstructionType.GOTO, params, {"dx_m", "dy_m", "dz_m"})
    for key in ("dx_m", "dy_m", "dz_m"):
        value = _require_numeric(params, key)
        if abs(value) > MAX_GOTO_DELTA_M:
            raise SchemaError(f"GOTO params.{key} exceeds the {MAX_GOTO_DELTA_M}m sanity bound, got {value}")


def _validate_nav_to_point(params: Mapping[str, Any]) -> None:
    _require_exact_keys(InstructionType.NAV_TO_POINT, params, {"x_m", "y_m", "z_m"})
    for key in ("x_m", "y_m", "z_m"):
        value = _require_numeric(params, key)
        if abs(value) > MAX_ABS_COORD_M:
            raise SchemaError(
                f"NAV_TO_POINT params.{key} exceeds the {MAX_ABS_COORD_M}m sanity bound, got {value}"
            )


def _validate_detect_object(params: Mapping[str, Any]) -> None:
    _require_exact_keys(InstructionType.DETECT_OBJECT, params, {"target_class"})
    target_class = params.get("target_class")
    if not isinstance(target_class, str) or not target_class.strip():
        raise SchemaError(
            f"DETECT_OBJECT params.target_class must be a non-empty string, got {target_class!r}"
        )


def _validate_scan_area(params: Mapping[str, Any]) -> None:
    _require_exact_keys(InstructionType.SCAN_AREA, params, {"vertices", "altitude_m"})

    vertices = params.get("vertices")
    if not isinstance(vertices, list) or len(vertices) < MIN_SCAN_AREA_VERTICES:
        raise SchemaError(
            f"SCAN_AREA params.vertices must be a list of at least {MIN_SCAN_AREA_VERTICES} "
            f"points, got {vertices!r}"
        )
    for index, vertex in enumerate(vertices):
        if not isinstance(vertex, Mapping) or set(vertex.keys()) != {"x_m", "y_m"}:
            raise SchemaError(
                f"SCAN_AREA params.vertices[{index}] must be an object with exactly x_m/y_m, "
                f"got {vertex!r}"
            )
        for key in ("x_m", "y_m"):
            value = _require_numeric(vertex, key)
            if abs(value) > MAX_ABS_COORD_M:
                raise SchemaError(
                    f"SCAN_AREA params.vertices[{index}].{key} exceeds the {MAX_ABS_COORD_M}m "
                    f"sanity bound, got {value}"
                )

    altitude_m = _require_numeric(params, "altitude_m")
    if not (0.0 < altitude_m <= MAX_TAKEOFF_ALTITUDE_M):
        raise SchemaError(
            f"SCAN_AREA params.altitude_m must be in (0, {MAX_TAKEOFF_ALTITUDE_M}], got {altitude_m}"
        )


def _validate_hold(params: Mapping[str, Any]) -> None:
    _require_exact_keys(InstructionType.HOLD, params, {"duration_s"})
    duration_s = _require_numeric(params, "duration_s")
    if not (0.0 < duration_s <= MAX_HOLD_SECONDS):
        raise SchemaError(f"HOLD params.duration_s must be in (0, {MAX_HOLD_SECONDS}], got {duration_s}")


def _validate_waypoint_sequence(params: Mapping[str, Any]) -> None:
    _require_exact_keys(
        InstructionType.WAYPOINT_SEQUENCE, params, {"points", "arrival_tolerance_m", "per_point_timeout_s"}
    )

    points = params.get("points")
    if not isinstance(points, list) or not (2 <= len(points) <= MAX_WAYPOINTS_PER_SEQUENCE):
        raise SchemaError(
            f"WAYPOINT_SEQUENCE params.points must be a list of 2-{MAX_WAYPOINTS_PER_SEQUENCE} "
            f"points, got {points!r}"
        )
    for index, point in enumerate(points):
        if not isinstance(point, Mapping) or set(point.keys()) != {"x_m", "y_m", "z_m"}:
            raise SchemaError(
                f"WAYPOINT_SEQUENCE params.points[{index}] must be an object with exactly "
                f"x_m/y_m/z_m, got {point!r}"
            )
        for key in ("x_m", "y_m", "z_m"):
            value = _require_numeric(point, key)
            if abs(value) > MAX_ABS_COORD_M:
                raise SchemaError(
                    f"WAYPOINT_SEQUENCE params.points[{index}].{key} exceeds the "
                    f"{MAX_ABS_COORD_M}m sanity bound, got {value}"
                )

    arrival_tolerance_m = _require_numeric(params, "arrival_tolerance_m")
    if arrival_tolerance_m <= 0.0:
        raise SchemaError(
            f"WAYPOINT_SEQUENCE params.arrival_tolerance_m must be positive, got {arrival_tolerance_m}"
        )
    per_point_timeout_s = _require_numeric(params, "per_point_timeout_s")
    if per_point_timeout_s <= 0.0:
        raise SchemaError(
            f"WAYPOINT_SEQUENCE params.per_point_timeout_s must be positive, got {per_point_timeout_s}"
        )


def _validate_empty_params(instr_type: InstructionType) -> Callable[[Mapping[str, Any]], None]:
    def _validate(params: Mapping[str, Any]) -> None:
        _require_exact_keys(instr_type, params, set())

    return _validate


# Per-type structural validators. Only IMPLEMENTED_TYPES are validated strictly --
# RESERVED_TYPES are deliberately schema-permissive (any dict of params) since their
# real shape isn't decided until a future phase actually implements a handler for
# them; see README.md.
_PARAM_VALIDATORS: dict[InstructionType, Callable[[Mapping[str, Any]], None]] = {
    InstructionType.TAKEOFF: _validate_takeoff,
    InstructionType.LAND: _validate_empty_params(InstructionType.LAND),
    InstructionType.GOTO: _validate_goto,
    InstructionType.NAV_TO_POINT: _validate_nav_to_point,
    InstructionType.SCAN: _validate_empty_params(InstructionType.SCAN),
    InstructionType.SCAN_AREA: _validate_scan_area,
    InstructionType.TRACK: _validate_empty_params(InstructionType.TRACK),
    InstructionType.KAMIKAZE: _validate_empty_params(InstructionType.KAMIKAZE),
    InstructionType.DETECT_OBJECT: _validate_detect_object,
    InstructionType.HOLD: _validate_hold,
    InstructionType.WAYPOINT_SEQUENCE: _validate_waypoint_sequence,
    InstructionType.CLARIFY: _validate_empty_params(InstructionType.CLARIFY),
}


def _parse_instruction(raw: Any) -> Instruction:
    if not isinstance(raw, Mapping):
        raise SchemaError(f"each instruction must be an object, got {raw!r}")

    raw_type = raw.get("type")
    if not isinstance(raw_type, str):
        raise SchemaError(f"instruction.type must be a string, got {raw_type!r}")
    try:
        instr_type = InstructionType(raw_type.strip().upper())
    except ValueError as exc:
        known = ", ".join(sorted(t.value for t in InstructionType))
        raise SchemaError(f"unknown instruction type {raw_type!r}; known types: {known}") from exc

    raw_params = raw.get("params", {})
    if not isinstance(raw_params, Mapping):
        raise SchemaError(f"{instr_type.value} params must be an object, got {raw_params!r}")

    validator = _PARAM_VALIDATORS.get(instr_type)
    if validator is not None:
        validator(raw_params)

    return Instruction(type=instr_type, params=dict(raw_params))


def parse_plan(raw: Any) -> MissionPlan:
    """Validate a raw ``dict`` (typically ``json.loads``-ed) into a :class:`MissionPlan`.

    :raises SchemaError: if ``raw`` does not conform to the plan wire format.
    """
    if not isinstance(raw, Mapping):
        raise SchemaError(f"plan must be a JSON object, got {raw!r}")

    raw_instructions = raw.get("instructions")
    if not isinstance(raw_instructions, list) or len(raw_instructions) == 0:
        raise SchemaError("plan.instructions must be a non-empty list")

    reply = raw.get("reply")
    if not isinstance(reply, str) or not reply.strip():
        raise SchemaError("plan.reply must be a non-empty string")

    instructions = tuple(_parse_instruction(item) for item in raw_instructions)
    return MissionPlan(instructions=instructions, reply=reply)
