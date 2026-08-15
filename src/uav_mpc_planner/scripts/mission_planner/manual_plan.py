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

__all__ = ["build_plan_from_points"]


def build_plan_from_points(points: Sequence[Mapping[str, Any]]) -> MissionPlan:
    """Turn an ordered list of map-clicked points into a validated :class:`MissionPlan`
    of one ``NAV_TO_POINT`` instruction per point, in the order given -- a multi-point
    route is just multiple instructions in one plan, no separate "route" concept needed.

    :param points: each item needs numeric ``x`` and ``y`` (local-frame meters, same
        frame as telemetry ``x``/``y``). ``z`` is optional and defaults to
        :data:`~mission_planner.schema.DEFAULT_TAKEOFF_ALTITUDE_M` for callers that don't
        know the drone's current altitude.
    :raises SchemaError: if ``points`` is empty or any point is malformed -- the same
        exception type and the same validation rules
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
        instructions.append({"type": "NAV_TO_POINT", "params": {"x_m": x, "y_m": y, "z_m": z}})

    count = len(instructions)
    reply = (
        f"{count} noktalık rota planlandı. / "
        f"Route with {count} point{'s' if count != 1 else ''} planned."
    )
    return parse_plan({"instructions": instructions, "reply": reply})
