import unittest

from mission_planner.prompt import build_system_prompt
from mission_planner.schema import InstructionType


class BuildSystemPromptTests(unittest.TestCase):
    def test_contains_every_instruction_type_name(self):
        prompt = build_system_prompt()
        for instr_type in InstructionType:
            self.assertIn(instr_type.value, prompt)

    def test_mentions_json_output_requirement(self):
        prompt = build_system_prompt()
        self.assertIn("JSON", prompt)
        self.assertIn("instructions", prompt)
        self.assertIn("reply", prompt)

    def test_contains_turkish_and_english_examples(self):
        prompt = build_system_prompt()
        self.assertIn("kalkis", prompt.lower())
        self.assertIn("forward", prompt.lower())

    def test_is_deterministic(self):
        self.assertEqual(build_system_prompt(), build_system_prompt())


if __name__ == "__main__":
    unittest.main()
