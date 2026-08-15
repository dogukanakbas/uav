"""
Non-LLM plan construction path for structured (non-text) mission input -- today, the GCS web
map's click-to-waypoint UI (see ``gcs_web/app.js``, ``waypoint_mission`` WS messages).
Deliberately bypasses :class:`~mission_planner.llm_provider.LLMProvider` /
:class:`~mission_planner.planner.MissionPlanner` entirely: there is no free text to
interpret here, only already-structured points, so routing it through a text-in/text-out
interface would be pointless indirection.

Reuses :func:`mission_planner.schema.parse_plan` for validation so map-driven and
chat/LLM-driven plans are checked by the exact same rules before either ever reaches
:class:`~mission_planner.executor.PlanExecutor` -- manual (map) control and LLM/chat
control are two independent ways to produce the one validated plan type, neither a
special case of the other.
"""
from __future__ import annotations

from typing import Any, Mapping, Sequence

from .schema import DEFAULT_TAKEOFF_ALTITUDE_M, MissionPlan, SchemaError, parse_plan

__all__ = ["build_plan_from_points", "build_plan_from_area"]

#: Actions a map-clicked point may carry (see build_plan_from_points's `action` param
#: below). All map to already-implemented instruction types -- no new executor work
#: needed to support per-point actions, only this mapping.
_RECOGNIZED_POINT_ACTIONS = ("NAV_TO_POINT", "SCAN", "LAND", "TRACK", "KAMIKAZE")


def build_plan_from_points(points: Sequence[Mapping[str, Any]]) -> MissionPlan:
    """Turn an ordered list of map-clicked points into a validated :class:`MissionPlan`,
    one instruction per point, in the order given -- a multi-point route is just
    multiple instructions in one plan, no separate "route" concept needed.

    :param points: each item needs numeric ``x`` and ``y`` (local-frame meters, same
        frame as telemetry ``x``/``y``). ``z`` is optional and defaults to
        :data:`~mission_planner.schema.DEFAULT_TAKEOFF_ALTITUDE_M` for callers that don't
        know the drone's current altitude (only used when ``action`` is
        ``"NAV_TO_POINT"``). ``action`` is optional, defaults to ``"NAV_TO_POINT"``
        ("git buraya"); one of :data:`_RECOGNIZED_POINT_ACTIONS` -- e.g. a point can
        instead mean "tara burada" (``"SCAN"``) or "in buraya" (``"LAND"``).
    :raises SchemaError: if ``points`` is empty, any point is malformed, or names an
        unrecognized ``action`` -- the same exception type and the same validation rules
        (:func:`~mission_planner.schema.parse_plan`) the chat/LLM path uses, so callers
        only need to handle one error type regardless of which path produced the plan.
    """
    if not points:
        raise SchemaError("at least one point is required to build a waypoint mission")

    instructions = []
    for index, point in enumerate(points):
        try:
            x, y = point["x"], point["y"]
        except (KeyError, TypeError) as exc:
            raise SchemaError(f"point {index} must have numeric 'x' and 'y'") from exc
        z = point.get("z", DEFAULT_TAKEOFF_ALTITUDE_M)

        raw_action = point.get("action", "NAV_TO_POINT")
        action = raw_action.upper() if isinstance(raw_action, str) else raw_action
        if action not in _RECOGNIZED_POINT_ACTIONS:
            raise SchemaError(
                f"point {index} has unrecognized action {raw_action!r}; expected one of "
                f"{_RECOGNIZED_POINT_ACTIONS}"
            )

        params = {"x_m": x, "y_m": y, "z_m": z} if action == "NAV_TO_POINT" else {}
        instructions.append({"type": action, "params": params})

    count = len(instructions)
    reply = (
        f"{count} noktalık rota planlandı. / "
        f"Route with {count} point{'s' if count != 1 else ''} planned."
    )
    return parse_plan({"instructions": instructions, "reply": reply})


def build_plan_from_area(
    vertices: Sequence[Mapping[str, Any]], target_class: str, altitude_m: float
) -> MissionPlan:
    """Turn a map-drawn polygon plus a chosen detection target into a validated
    :class:`MissionPlan`: scan the area while watching for ``target_class``.

    See ``executor.py``'s ``_handle_scan_area``/``_handle_detect_object`` for what each
    step actually does today -- ``SCAN_AREA`` transmits the bounds for real but doesn't
    yet fly a coverage pattern respecting them (no flight-control consumer exists on
    either stack yet, see ``ROADMAP.md``); ``DETECT_OBJECT`` is real, working vision
    config.

    :param vertices: at least 3 ``{"x": .., "y": ..}`` points (local-frame meters) --
        schema.parse_plan() enforces the minimum, see ``MIN_SCAN_AREA_VERTICES``.
    :param target_class: what to look for while scanning, e.g. ``"person"``.
    :param altitude_m: altitude to scan at.
    :raises SchemaError: same validation rules as :func:`~mission_planner.schema.parse_plan`.
    """
    scan_vertices = []
    for index, vertex in enumerate(vertices):
        try:
            x, y = vertex["x"], vertex["y"]
        except (KeyError, TypeError) as exc:
            raise SchemaError(f"area vertex {index} must have numeric 'x' and 'y'") from exc
        scan_vertices.append({"x_m": x, "y_m": y})

    instructions = [
        {"type": "SCAN_AREA", "params": {"vertices": scan_vertices, "altitude_m": altitude_m}},
        {"type": "DETECT_OBJECT", "params": {"target_class": target_class}},
    ]
    reply = (
        f"{len(scan_vertices)} köşeli alan taranıyor, hedef: '{target_class}'. / "
        f"Scanning a {len(scan_vertices)}-vertex area, target: '{target_class}'."
    )
    return parse_plan({"instructions": instructions, "reply": reply})
