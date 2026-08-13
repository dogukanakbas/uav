import json
import unittest

from mission_planner.llm_provider import LLMProvider, LLMProviderError
from mission_planner.planner import MissionPlanner, PlannerError
from mission_planner.schema import InstructionType


class _FakeProvider(LLMProvider):
    """Returns a fixed canned response regardless of input -- lets the tests target
    MissionPlanner's parse/validate orchestration in isolation from any real
    command-understanding logic."""

    def __init__(self, response: str | None = None, error: Exception | None = None):
        self._response = response
        self._error = error

    def generate_plan_json(self, command_text: str) -> str:
        if self._error is not None:
            raise self._error
        assert self._response is not None
        return self._response


VALID_PLAN_JSON = json.dumps(
    {"instructions": [{"type": "TAKEOFF", "params": {"altitude_m": 5.0}}], "reply": "ok"}
)


class MissionPlannerTests(unittest.TestCase):
    def test_build_plan_success(self):
        planner = MissionPlanner(_FakeProvider(response=VALID_PLAN_JSON))
        plan = planner.build_plan("kalkis yap")
        self.assertEqual(plan.instructions[0].type, InstructionType.TAKEOFF)
        self.assertEqual(plan.reply, "ok")

    def test_build_plan_markdown_fenced_json_still_parses(self):
        fenced = f"```json\n{VALID_PLAN_JSON}\n```"
        planner = MissionPlanner(_FakeProvider(response=fenced))
        plan = planner.build_plan("kalkis yap")
        self.assertEqual(plan.instructions[0].type, InstructionType.TAKEOFF)

    def test_build_plan_malformed_json_raises_plannererror(self):
        planner = MissionPlanner(_FakeProvider(response="not json at all {"))
        with self.assertRaises(PlannerError):
            planner.build_plan("kalkis yap")

    def test_build_plan_unknown_instruction_type_raises_plannererror(self):
        bad = json.dumps({"instructions": [{"type": "FLY_TO_MOON", "params": {}}], "reply": "ok"})
        planner = MissionPlanner(_FakeProvider(response=bad))
        with self.assertRaises(PlannerError):
            planner.build_plan("kalkis yap")

    def test_build_plan_missing_required_param_raises_plannererror(self):
        bad = json.dumps({"instructions": [{"type": "TAKEOFF", "params": {}}], "reply": "ok"})
        planner = MissionPlanner(_FakeProvider(response=bad))
        with self.assertRaises(PlannerError):
            planner.build_plan("kalkis yap")

    def test_build_plan_provider_error_raises_plannererror(self):
        planner = MissionPlanner(_FakeProvider(error=LLMProviderError("network down")))
        with self.assertRaises(PlannerError):
            planner.build_plan("kalkis yap")


if __name__ == "__main__":
    unittest.main()
