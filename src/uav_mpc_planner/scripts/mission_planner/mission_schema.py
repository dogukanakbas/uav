"""
The rich, operator/UI-facing "mission step" wire format -- what the GCS web map's
unified mission-builder panel sends (``{"type": "mission", "steps": [...]}``), one level
above :mod:`mission_planner.schema`'s flat instruction list.

A step describes *intent* ("hold here for 10 minutes and scan for a person", "smart-tour
this area looking for a drone"), not a flight primitive -- PX4 doesn't understand
"intent," only movement commands, so :mod:`mission_planner.mission_compiler` is what
translates a validated sequence of :class:`MissionStep`\\ s into the
:class:`~mission_planner.schema.MissionPlan` :class:`~mission_planner.executor.PlanExecutor`
already knows how to run. This module's only job (SRP, same split as ``schema.py``) is
validating shape -- it has no idea how a step gets carried out.

Wire format::

    {
      "steps": [
        {"kind": "GOTO_POINT", "params": {"x": 10.0, "y": 5.0, "z": 8.0, "action": "NAV_TO_POINT"}},
        {"kind": "HOLD", "params": {"duration_s": 600.0, "target_class": "person"}},
        {"kind": "SCAN_AREA", "params": {
            "vertices": [{"x": 0.0, "y": 0.0}, {"x": 20.0, "y": 0.0}, {"x": 20.0, "y": 20.0}],
            "altitude_m": 8.0, "pattern": "coverage", "spacing_m": 3.0,
            "target_class": "drone", "on_detect": "KAMIKAZE"
        }}
      ]
    }
"""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from numbers import Real
from typing import Any, Mapping

from .schema import (
    MAX_ABS_COORD_M,
    MAX_HOLD_SECONDS,
    MAX_TAKEOFF_ALTITUDE_M,
    MIN_SCAN_AREA_VERTICES,
    DEFAULT_TAKEOFF_ALTITUDE_M,
    SchemaError,
)

__all__ = ["StepType", "MissionStep", "parse_mission_steps"]


class StepType(str, Enum):
    """Mission step vocabulary. Each maps to one or more low-level
    :class:`~mission_planner.schema.InstructionType`\\ s -- see ``mission_compiler.py``."""

    GOTO_POINT = "GOTO_POINT"
    HOLD = "HOLD"
    SCAN_AREA = "SCAN_AREA"


#: Actions a GOTO_POINT step may carry -- identical vocabulary to what per-point actions
#: meant in the previous (now-superseded) manual_plan.py.
_RECOGNIZED_GOTO_ACTIONS = ("NAV_TO_POINT", "SCAN", "LAND", "TRACK", "KAMIKAZE")

#: SCAN_AREA coverage strategies -- "PERIMETER" tours only the drawn corners
#: (coverage_pattern.perimeter_waypoints), "COVERAGE" sweeps the whole area
#: (coverage_pattern.lawnmower_waypoints).
_RECOGNIZED_PATTERNS = ("PERIMETER", "COVERAGE")

#: What to do on detection during a SCAN_AREA step. "KAMIKAZE" relies on
#: yolo_target_tracker.py's already-real SCAN->KAMIKAZE auto-escalation -- no new
#: instruction needed. "FOLLOW" (bounded pursuit, abandon+resume-scan on leaving the
#: area) is reserved -- mission_compiler.py raises UnsupportedMissionStepError for it,
#: same "schema-valid, not yet executable" convention as schema.py's RESERVED_TYPES.
_RECOGNIZED_ON_DETECT = ("KAMIKAZE", "FOLLOW")

#: SCAN_AREA's coverage spacing floor -- guards against a pathologically fine spacing
#: (e.g. 0.01m) blowing WAYPOINT_SEQUENCE's point-count sanity bound.
MIN_COVERAGE_SPACING_M = 1.0

#: Sanity bound on how many steps one mission may contain.
MAX_STEPS_PER_MISSION = 20


class UnsupportedStepFieldError(SchemaError):
    """Raised for a step whose shape is otherwise schema-valid but whose specific field
    value is not implemented yet (e.g. ``on_detect: "FOLLOW"``)."""


@dataclass(frozen=True)
class MissionStep:
    """One validated, normalized (defaults filled in) step of an ordered mission."""

    kind: StepType
    params: Mapping[str, Any] = field(default_factory=dict)


def _require_numeric(params: Mapping[str, Any], key: str, default: float | None = None) -> float:
    if key not in params:
        if default is not None:
            return default
        raise SchemaError(f"params.{key} is required")
    value = params[key]
    if not isinstance(value, Real) or isinstance(value, bool):
        raise SchemaError(f"params.{key} must be a number, got {value!r}")
    return float(value)


def _require_allowed_keys(kind: StepType, params: Mapping[str, Any], allowed: set[str], required: set[str]) -> None:
    actual = set(params.keys())
    unknown = actual - allowed
    if unknown:
        raise SchemaError(f"{kind.value} params has unrecognized keys {sorted(unknown)}; allowed: {sorted(allowed)}")
    missing = required - actual
    if missing:
        raise SchemaError(f"{kind.value} params is missing required keys {sorted(missing)}")


def _parse_goto_point(params: Mapping[str, Any]) -> Mapping[str, Any]:
    _require_allowed_keys(StepType.GOTO_POINT, params, {"x", "y", "z", "action"}, {"x", "y"})
    x = _require_numeric(params, "x")
    y = _require_numeric(params, "y")
    z = _require_numeric(params, "z", default=DEFAULT_TAKEOFF_ALTITUDE_M)
    for label, value in (("x", x), ("y", y), ("z", z)):
        if abs(value) > MAX_ABS_COORD_M:
            raise SchemaError(f"GOTO_POINT params.{label} exceeds the {MAX_ABS_COORD_M}m sanity bound, got {value}")

    raw_action = params.get("action", "NAV_TO_POINT")
    action = raw_action.upper() if isinstance(raw_action, str) else raw_action
    if action not in _RECOGNIZED_GOTO_ACTIONS:
        raise SchemaError(
            f"GOTO_POINT params.action {raw_action!r} not recognized; expected one of {_RECOGNIZED_GOTO_ACTIONS}"
        )
    return {"x": x, "y": y, "z": z, "action": action}


def _parse_hold(params: Mapping[str, Any]) -> Mapping[str, Any]:
    _require_allowed_keys(StepType.HOLD, params, {"duration_s", "target_class"}, {"duration_s"})
    duration_s = _require_numeric(params, "duration_s")
    if not (0.0 < duration_s <= MAX_HOLD_SECONDS):
        raise SchemaError(f"HOLD params.duration_s must be in (0, {MAX_HOLD_SECONDS}], got {duration_s}")

    target_class = params.get("target_class")
    if target_class is not None and (not isinstance(target_class, str) or not target_class.strip()):
        raise SchemaError(f"HOLD params.target_class must be a non-empty string or absent, got {target_class!r}")
    return {"duration_s": duration_s, "target_class": target_class}


def _parse_scan_area(params: Mapping[str, Any]) -> Mapping[str, Any]:
    _require_allowed_keys(
        StepType.SCAN_AREA,
        params,
        {"vertices", "altitude_m", "pattern", "spacing_m", "target_class", "on_detect"},
        {"vertices", "altitude_m"},
    )

    vertices = params.get("vertices")
    if not isinstance(vertices, list) or len(vertices) < MIN_SCAN_AREA_VERTICES:
        raise SchemaError(
            f"SCAN_AREA params.vertices must be a list of at least {MIN_SCAN_AREA_VERTICES} points, "
            f"got {vertices!r}"
        )
    normalized_vertices = []
    for index, vertex in enumerate(vertices):
        if not isinstance(vertex, Mapping) or set(vertex.keys()) != {"x", "y"}:
            raise SchemaError(f"SCAN_AREA params.vertices[{index}] must be an object with exactly x/y, got {vertex!r}")
        x = _require_numeric(vertex, "x")
        y = _require_numeric(vertex, "y")
        for label, value in (("x", x), ("y", y)):
            if abs(value) > MAX_ABS_COORD_M:
                raise SchemaError(
                    f"SCAN_AREA params.vertices[{index}].{label} exceeds the {MAX_ABS_COORD_M}m sanity bound, "
                    f"got {value}"
                )
        normalized_vertices.append({"x": x, "y": y})

    altitude_m = _require_numeric(params, "altitude_m")
    if not (0.0 < altitude_m <= MAX_TAKEOFF_ALTITUDE_M):
        raise SchemaError(f"SCAN_AREA params.altitude_m must be in (0, {MAX_TAKEOFF_ALTITUDE_M}], got {altitude_m}")

    raw_pattern = params.get("pattern", "PERIMETER")
    pattern = raw_pattern.upper() if isinstance(raw_pattern, str) else raw_pattern
    if pattern not in _RECOGNIZED_PATTERNS:
        raise SchemaError(f"SCAN_AREA params.pattern {raw_pattern!r} not recognized; expected one of {_RECOGNIZED_PATTERNS}")

    spacing_m = None
    if pattern == "COVERAGE":
        if "spacing_m" not in params:
            raise SchemaError("SCAN_AREA params.spacing_m is required when pattern is 'coverage'")
        spacing_m = _require_numeric(params, "spacing_m")
        if spacing_m < MIN_COVERAGE_SPACING_M:
            raise SchemaError(
                f"SCAN_AREA params.spacing_m must be >= {MIN_COVERAGE_SPACING_M}m, got {spacing_m}"
            )

    target_class = params.get("target_class")
    if target_class is not None and (not isinstance(target_class, str) or not target_class.strip()):
        raise SchemaError(f"SCAN_AREA params.target_class must be a non-empty string or absent, got {target_class!r}")

    raw_on_detect = params.get("on_detect", "KAMIKAZE")
    on_detect = raw_on_detect.upper() if isinstance(raw_on_detect, str) else raw_on_detect
    if on_detect not in _RECOGNIZED_ON_DETECT:
        raise SchemaError(
            f"SCAN_AREA params.on_detect {raw_on_detect!r} not recognized; expected one of {_RECOGNIZED_ON_DETECT}"
        )

    return {
        "vertices": normalized_vertices,
        "altitude_m": altitude_m,
        "pattern": pattern,
        "spacing_m": spacing_m,
        "target_class": target_class,
        "on_detect": on_detect,
    }


_STEP_PARSERS = {
    StepType.GOTO_POINT: _parse_goto_point,
    StepType.HOLD: _parse_hold,
    StepType.SCAN_AREA: _parse_scan_area,
}


def _parse_step(raw: Any) -> MissionStep:
    if not isinstance(raw, Mapping):
        raise SchemaError(f"each mission step must be an object, got {raw!r}")

    raw_kind = raw.get("kind")
    if not isinstance(raw_kind, str):
        raise SchemaError(f"step.kind must be a string, got {raw_kind!r}")
    try:
        kind = StepType(raw_kind.strip().upper())
    except ValueError as exc:
        known = ", ".join(sorted(t.value for t in StepType))
        raise SchemaError(f"unknown step kind {raw_kind!r}; known kinds: {known}") from exc

    raw_params = raw.get("params", {})
    if not isinstance(raw_params, Mapping):
        raise SchemaError(f"{kind.value} params must be an object, got {raw_params!r}")

    normalized_params = _STEP_PARSERS[kind](raw_params)
    return MissionStep(kind=kind, params=normalized_params)


def parse_mission_steps(raw: Any) -> tuple[MissionStep, ...]:
    """Validate a raw ``list`` of step dicts into an ordered tuple of :class:`MissionStep`.

    :raises SchemaError: if ``raw`` is not a non-empty list of at most
        :data:`MAX_STEPS_PER_MISSION` valid steps.
    """
    if not isinstance(raw, list) or len(raw) == 0:
        raise SchemaError("mission.steps must be a non-empty list")
    if len(raw) > MAX_STEPS_PER_MISSION:
        raise SchemaError(f"mission.steps exceeds the {MAX_STEPS_PER_MISSION}-step sanity bound, got {len(raw)}")
    return tuple(_parse_step(item) for item in raw)
