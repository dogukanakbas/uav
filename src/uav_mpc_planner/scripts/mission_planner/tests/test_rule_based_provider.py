import json
import unittest

from mission_planner.llm_provider import RuleBasedLLMProvider
from mission_planner.schema import DEFAULT_TAKEOFF_ALTITUDE_M


class RuleBasedProviderScenarioTests(unittest.TestCase):
    """Each scenario is a (command_text, expected_instruction_types, expected_params)
    triple. expected_params is checked as a subset of the first matching
    instruction's params."""

    def setUp(self):
        self.provider = RuleBasedLLMProvider()

    def _plan_for(self, text: str) -> dict:
        raw = json.loads(self.provider.generate_plan_json(text))
        self.assertIsInstance(raw.get("reply"), str)
        self.assertTrue(raw["reply"].strip(), f"empty reply for input {text!r}")
        return raw

    def test_turkish_takeoff(self):
        plan = self._plan_for("kalkis yap")
        self.assertEqual([i["type"] for i in plan["instructions"]], ["TAKEOFF"])
        self.assertEqual(plan["instructions"][0]["params"]["altitude_m"], DEFAULT_TAKEOFF_ALTITUDE_M)

    def test_english_takeoff(self):
        plan = self._plan_for("takeoff")
        self.assertEqual([i["type"] for i in plan["instructions"]], ["TAKEOFF"])

    def test_turkish_goto_forward(self):
        plan = self._plan_for("10 metre ileri git")
        goto = next(i for i in plan["instructions"] if i["type"] == "GOTO")
        self.assertEqual(goto["params"], {"dx_m": 10.0, "dy_m": 0.0, "dz_m": 0.0})

    def test_english_goto_forward_direction_before_number(self):
        plan = self._plan_for("go forward 10 meters")
        goto = next(i for i in plan["instructions"] if i["type"] == "GOTO")
        self.assertEqual(goto["params"]["dx_m"], 10.0)

    def test_turkish_goto_right_is_negative_y(self):
        plan = self._plan_for("5 metre saga")
        goto = next(i for i in plan["instructions"] if i["type"] == "GOTO")
        self.assertEqual(goto["params"]["dy_m"], -5.0)

    def test_turkish_scan(self):
        plan = self._plan_for("tara")
        self.assertEqual([i["type"] for i in plan["instructions"]], ["SCAN"])

    def test_english_scan(self):
        plan = self._plan_for("start scanning")
        self.assertEqual([i["type"] for i in plan["instructions"]], ["SCAN"])

    def test_turkish_kamikaze(self):
        plan = self._plan_for("kamikaze")
        self.assertEqual([i["type"] for i in plan["instructions"]], ["KAMIKAZE"])

    def test_english_attack(self):
        plan = self._plan_for("attack")
        self.assertEqual([i["type"] for i in plan["instructions"]], ["KAMIKAZE"])

    def test_turkish_track(self):
        plan = self._plan_for("takip et")
        self.assertEqual([i["type"] for i in plan["instructions"]], ["TRACK"])

    def test_english_track(self):
        plan = self._plan_for("track it")
        self.assertEqual([i["type"] for i in plan["instructions"]], ["TRACK"])

    def test_turkish_land(self):
        plan = self._plan_for("in")
        self.assertEqual([i["type"] for i in plan["instructions"]], ["LAND"])

    def test_english_land(self):
        plan = self._plan_for("land")
        self.assertEqual([i["type"] for i in plan["instructions"]], ["LAND"])

    def test_unrecognized_text_produces_clarify(self):
        plan = self._plan_for("asdkj qwrpoiu nonsense")
        self.assertEqual([i["type"] for i in plan["instructions"]], ["CLARIFY"])

    def test_empty_text_produces_clarify(self):
        plan = self._plan_for("   ")
        self.assertEqual([i["type"] for i in plan["instructions"]], ["CLARIFY"])

    def test_combined_takeoff_and_goto(self):
        plan = self._plan_for("kalkis yap ve 10 metre ileri git")
        types = [i["type"] for i in plan["instructions"]]
        self.assertEqual(types, ["TAKEOFF", "GOTO"])

    def test_wake_up_does_not_false_positive_as_altitude_change(self):
        # Regression: bare "up" used to collide with the "up" inside "wake up",
        # wrongly producing a GOTO dz_m altitude change nobody asked for.
        plan = self._plan_for("wake up, go ahead 10 meters")
        goto = next(i for i in plan["instructions"] if i["type"] == "GOTO")
        self.assertEqual(goto["params"], {"dx_m": 10.0, "dy_m": 0.0, "dz_m": 0.0})

    def test_english_climb(self):
        plan = self._plan_for("climb 5 meters")
        goto = next(i for i in plan["instructions"] if i["type"] == "GOTO")
        self.assertEqual(goto["params"]["dz_m"], 5.0)

    def test_english_descend(self):
        plan = self._plan_for("descend 5 meters")
        goto = next(i for i in plan["instructions"] if i["type"] == "GOTO")
        self.assertEqual(goto["params"]["dz_m"], -5.0)


if __name__ == "__main__":
    unittest.main()
