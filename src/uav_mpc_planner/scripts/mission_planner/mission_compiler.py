"""
Turns a validated, ordered sequence of :class:`~mission_planner.mission_schema.MissionStep`
into a validated :class:`~mission_planner.schema.MissionPlan` -- the "PX4 doesn't
understand actions, it understands commands" translator this subsystem's design leans
on. Each step expands into one or more low-level
:class:`~mission_planner.schema.InstructionType` instructions,
:class:`~mission_planner.executor.PlanExecutor` already knows how to run unchanged.

Reuses :func:`mission_planner.schema.parse_plan` on its own output before returning --
defense in depth: a bug in this compiler that produces an invalid low-level plan is
caught immediately here, not later inside :class:`~mission_planner.executor.PlanExecutor`.
"""
from __future__ import annotations

from typing import Any, Sequence

from . import coverage_pattern
from .mission_schema import MissionStep, StepType
from .schema import (
    DEFAULT_ARRIVAL_TOLERANCE_M,
    DEFAULT_PER_POINT_TIMEOUT_S,
    MAX_WAYPOINTS_PER_SEQUENCE,
    MissionPlan,
    SchemaError,
    parse_plan,
)

__all__ = ["compile_mission", "UnsupportedMissionStepError"]


class UnsupportedMissionStepError(RuntimeError):
    """Raised for a step that is schema-valid but names a not-yet-implemented behavior
    (today: ``SCAN_AREA``'s ``on_detect: "FOLLOW"``, reserved bounded pursuit) --
    deliberately not silently downgraded to something that pretends to work."""


def _compile_goto_point(params: dict[str, Any]) -> dict[str, Any]:
    action = params["action"]
    if action == "NAV_TO_POINT":
        return {"type": "NAV_TO_POINT", "params": {"x_m": params["x"], "y_m": params["y"], "z_m": params["z"]}}
    return {"type": action, "params": {}}


def _compile_hold(params: dict[str, Any]) -> list[dict[str, Any]]:
    instructions: list[dict[str, Any]] = []
    if params["target_class"]:
        instructions.append({"type": "DETECT_OBJECT", "params": {"target_class": params["target_class"]}})
    instructions.append({"type": "SCAN", "params": {}})
    instructions.append({"type": "HOLD", "params": {"duration_s": params["duration_s"]}})
    return instructions


def _compile_scan_area(params: dict[str, Any], step_index: int) -> tuple[list[dict[str, Any]], str | None]:
    vertices_xy = [(v["x"], v["y"]) for v in params["vertices"]]
    altitude_m = params["altitude_m"]

    if params["pattern"] == "COVERAGE":
        points_xy = coverage_pattern.lawnmower_waypoints(vertices_xy, params["spacing_m"])
    else:
        points_xy = coverage_pattern.perimeter_waypoints(vertices_xy)

    if len(points_xy) < 2:
        raise SchemaError(
            f"step {step_index} (SCAN_AREA): generated coverage pattern has fewer than 2 "
            "points -- the area or spacing is too small"
        )
    if len(points_xy) > MAX_WAYPOINTS_PER_SEQUENCE:
        raise SchemaError(
            f"step {step_index} (SCAN_AREA): generated coverage pattern has {len(points_xy)} "
            f"points, exceeding the {MAX_WAYPOINTS_PER_SEQUENCE}-point sanity bound -- "
            "increase spacing_m or shrink the area"
        )

    on_detect = params["on_detect"]
    if on_detect == "FOLLOW":
        raise UnsupportedMissionStepError(
            f"step {step_index} (SCAN_AREA): on_detect='FOLLOW' is reserved -- bounded "
            "pursuit (follow, but abandon and resume scanning once the target leaves the "
            "area) isn't implemented yet. Use on_detect='KAMIKAZE' or omit it for now."
        )

    instructions: list[dict[str, Any]] = []
    if params["target_class"]:
        instructions.append({"type": "DETECT_OBJECT", "params": {"target_class": params["target_class"]}})
    instructions.append(
        {
            "type": "SCAN_AREA",
            "params": {
                "vertices": [{"x_m": x, "y_m": y} for x, y in vertices_xy],
                "altitude_m": altitude_m,
            },
        }
    )
    instructions.append(
        {
            "type": "WAYPOINT_SEQUENCE",
            "params": {
                "points": [{"x_m": x, "y_m": y, "z_m": altitude_m} for x, y in points_xy],
                "arrival_tolerance_m": DEFAULT_ARRIVAL_TOLERANCE_M,
                "per_point_timeout_s": DEFAULT_PER_POINT_TIMEOUT_S,
            },
        }
    )

    pattern_label = "tüm alan taraması" if params["pattern"] == "COVERAGE" else "köşe turu"
    note = (
        f"{len(points_xy)} noktalı {pattern_label} uçuşa aktarıldı; tespit anında "
        "mevcut SCAN->KAMIKAZE otomatik tırmanma davranışı devreye giriyor. / "
        f"{len(points_xy)}-point {pattern_label.replace('köşe turu', 'perimeter tour').replace('tüm alan taraması', 'full-coverage scan')} "
        "sent to flight; on detection the existing SCAN->KAMIKAZE auto-escalation engages."
    )
    return instructions, note


def _summarize_step(index: int, step: MissionStep) -> str:
    if step.kind == StepType.GOTO_POINT:
        p = step.params
        return f"{index + 1}. GOTO_POINT ({p['x']:.1f}, {p['y']:.1f}, {p['z']:.1f}) [{p['action']}]"
    if step.kind == StepType.HOLD:
        p = step.params
        target = f", hedef={p['target_class']}" if p["target_class"] else ""
        return f"{index + 1}. HOLD {p['duration_s']:.0f}sn{target}"
    if step.kind == StepType.SCAN_AREA:
        p = step.params
        target = f", hedef={p['target_class']}" if p["target_class"] else ""
        return f"{index + 1}. SCAN_AREA {len(p['vertices'])} köşe, {p['pattern']}{target}"
    raise AssertionError(f"unhandled step kind {step.kind}")  # exhaustive over StepType


def compile_mission(steps: Sequence[MissionStep]) -> MissionPlan:
    """Compile an ordered sequence of validated :class:`MissionStep`\\ s into a
    :class:`~mission_planner.schema.MissionPlan`.

    :raises mission_planner.schema.SchemaError: if compiling a step (e.g. a generated
        coverage pattern) produces something the low-level schema rejects.
    :raises UnsupportedMissionStepError: if a step names a reserved, not-yet-implemented
        behavior (today: ``SCAN_AREA``'s ``on_detect="FOLLOW"``).
    """
    instructions: list[dict[str, Any]] = []
    notes: list[str] = []
    summaries: list[str] = []

    for index, step in enumerate(steps):
        summaries.append(_summarize_step(index, step))
        if step.kind == StepType.GOTO_POINT:
            instructions.append(_compile_goto_point(dict(step.params)))
        elif step.kind == StepType.HOLD:
            instructions.extend(_compile_hold(dict(step.params)))
        elif step.kind == StepType.SCAN_AREA:
            step_instructions, note = _compile_scan_area(dict(step.params), index)
            instructions.extend(step_instructions)
            if note:
                notes.append(note)
        else:
            raise AssertionError(f"unhandled step kind {step.kind}")  # exhaustive over StepType

    reply = f"{len(steps)} adımlı görev planlandı: " + " | ".join(summaries)
    if notes:
        reply += " -- " + " ".join(notes)

    return parse_plan({"instructions": instructions, "reply": reply})
