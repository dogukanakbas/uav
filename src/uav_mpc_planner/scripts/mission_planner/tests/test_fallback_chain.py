import unittest

from mission_planner.llm_provider import FallbackChainLLMProvider, LLMProvider, LLMProviderError


class _ScriptedProvider(LLMProvider):
    def __init__(self, name: str, result: str | None = None, error: Exception | None = None):
        self.name = name
        self._result = result
        self._error = error
        self.calls = 0

    def generate_plan_json(self, command_text: str) -> str:
        self.calls += 1
        if self._error is not None:
            raise self._error
        assert self._result is not None
        return self._result


class FallbackChainLLMProviderTests(unittest.TestCase):
    def test_uses_first_provider_when_it_succeeds(self):
        first = _ScriptedProvider("first", result="FIRST_RESULT")
        second = _ScriptedProvider("second", result="SECOND_RESULT")
        chain = FallbackChainLLMProvider([first, second])

        result = chain.generate_plan_json("any command")

        self.assertEqual(result, "FIRST_RESULT")
        self.assertEqual(first.calls, 1)
        self.assertEqual(second.calls, 0)

    def test_falls_back_on_first_provider_error(self):
        first = _ScriptedProvider("first", error=LLMProviderError("boom"))
        second = _ScriptedProvider("second", result="SECOND_RESULT")
        chain = FallbackChainLLMProvider([first, second])

        result = chain.generate_plan_json("any command")

        self.assertEqual(result, "SECOND_RESULT")
        self.assertEqual(first.calls, 1)
        self.assertEqual(second.calls, 1)

    def test_raises_when_all_providers_fail(self):
        first = _ScriptedProvider("first", error=LLMProviderError("boom1"))
        second = _ScriptedProvider("second", error=LLMProviderError("boom2"))
        chain = FallbackChainLLMProvider([first, second])

        with self.assertRaises(LLMProviderError) as ctx:
            chain.generate_plan_json("any command")
        self.assertIn("boom2", str(ctx.exception))

    def test_requires_at_least_one_provider(self):
        with self.assertRaises(ValueError):
            FallbackChainLLMProvider([])


if __name__ == "__main__":
    unittest.main()
