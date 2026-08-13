"""
Orchestrates "operator text in, validated MissionPlan out" -- the one place that
chains :class:`~mission_planner.llm_provider.LLMProvider` to
:func:`~mission_planner.schema.parse_plan`. Deliberately thin: any failure at any
stage (provider error, malformed JSON, schema violation) becomes a single
:class:`PlannerError` so callers (``gcs_server_node.py``) have exactly one exception
type to handle -- a flight command must never be silently dropped or partially
understood without the operator being told.
"""
from __future__ import annotations

import json

from .llm_provider import LLMProvider, LLMProviderError
from .schema import MissionPlan, SchemaError, parse_plan

__all__ = ["PlannerError", "MissionPlanner"]


class PlannerError(RuntimeError):
    """Raised when a command could not be turned into a valid MissionPlan, for any
    reason (provider failure, malformed JSON, or a schema violation)."""


def _strip_markdown_fence(text: str) -> str:
    """Defensive cleanup in case a provider wraps its JSON in ```json ... ``` fences.
    Cheap insurance, not the primary mechanism for getting clean JSON out of a real
    LLM provider -- that provider should ask the model to emit JSON directly."""
    stripped = text.strip()
    if stripped.startswith("```"):
        stripped = stripped.strip("`")
        if stripped.lower().startswith("json"):
            stripped = stripped[4:]
    return stripped.strip()


class MissionPlanner:
    """Constructor-injected with an :class:`LLMProvider` (dependency inversion) so it
    can be unit tested with a fake provider and swapped to a real LLM-backed one
    without any change to this class."""

    def __init__(self, provider: LLMProvider) -> None:
        self._provider = provider

    def build_plan(self, command_text: str) -> MissionPlan:
        try:
            raw_text = self._provider.generate_plan_json(command_text)
        except LLMProviderError as exc:
            raise PlannerError(f"LLM provider failed to produce a plan: {exc}") from exc

        cleaned = _strip_markdown_fence(raw_text)
        try:
            raw_plan = json.loads(cleaned)
        except json.JSONDecodeError as exc:
            raise PlannerError(f"provider response was not valid JSON: {exc}") from exc

        try:
            return parse_plan(raw_plan)
        except SchemaError as exc:
            raise PlannerError(f"provider response did not match the plan format: {exc}") from exc
