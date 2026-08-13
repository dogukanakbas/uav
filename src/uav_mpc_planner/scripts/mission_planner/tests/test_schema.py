import unittest

from mission_planner.schema import InstructionType, SchemaError, parse_plan


class ParsePlanValidTests(unittest.TestCase):
    def test_valid_takeoff_plan_parses(self):
        plan = parse_plan(
            {
                "instructions": [{"type": "TAKEOFF", "params": {"altitude_m": 5.0}}],
                "reply": "Kalkis yapiliyor.",
            }
        )
        self.assertEqual(len(plan.instructions), 1)
        self.assertEqual(plan.instructions[0].type, InstructionType.TAKEOFF)
        self.assertEqual(plan.instructions[0].params, {"altitude_m": 5.0})
        self.assertEqual(plan.reply, "Kalkis yapiliyor.")

    def test_valid_goto_plan_parses(self):
        plan = parse_plan(
            {
                "instructions": [{"type": "goto", "params": {"dx_m": 10.0, "dy_m": -5.0, "dz_m": 0.0}}],
                "reply": "Moving.",
            }
        )
        # instruction type strings are case-insensitive on the way in
        self.assertEqual(plan.instructions[0].type, InstructionType.GOTO)
        self.assertEqual(plan.instructions[0].params["dx_m"], 10.0)

    def test_multi_step_plan_preserves_order(self):
        plan = parse_plan(
            {
                "instructions": [
                    {"type": "TAKEOFF", "params": {"altitude_m": 5.0}},
                    {"type": "GOTO", "params": {"dx_m": 10.0, "dy_m": 0.0, "dz_m": 0.0}},
                ],
                "reply": "Taking off then moving.",
            }
        )
        self.assertEqual(
            [i.type for i in plan.instructions],
            [InstructionType.TAKEOFF, InstructionType.GOTO],
        )

    def test_reserved_type_is_schema_valid(self):
        # The schema layer doesn't know "not yet implemented" -- that's the
        # executor's concern, not validation's.
        plan = parse_plan({"instructions": [{"type": "WAIT", "params": {"seconds": 3}}], "reply": "ok"})
        self.assertEqual(plan.instructions[0].type, InstructionType.WAIT)


class ParsePlanRejectionTests(unittest.TestCase):
    def test_unknown_instruction_type_rejected(self):
        with self.assertRaises(SchemaError):
            parse_plan({"instructions": [{"type": "SELF_DESTRUCT", "params": {}}], "reply": "no"})

    def test_takeoff_missing_altitude_rejected(self):
        with self.assertRaises(SchemaError):
            parse_plan({"instructions": [{"type": "TAKEOFF", "params": {}}], "reply": "no"})

    def test_takeoff_negative_altitude_rejected(self):
        with self.assertRaises(SchemaError):
            parse_plan(
                {"instructions": [{"type": "TAKEOFF", "params": {"altitude_m": -5.0}}], "reply": "no"}
            )

    def test_takeoff_over_max_altitude_rejected(self):
        with self.assertRaises(SchemaError):
            parse_plan(
                {"instructions": [{"type": "TAKEOFF", "params": {"altitude_m": 1000.0}}], "reply": "no"}
            )

    def test_goto_missing_dz_key_rejected(self):
        with self.assertRaises(SchemaError):
            parse_plan(
                {
                    "instructions": [{"type": "GOTO", "params": {"dx_m": 1.0, "dy_m": 1.0}}],
                    "reply": "no",
                }
            )

    def test_goto_delta_over_sanity_bound_rejected(self):
        with self.assertRaises(SchemaError):
            parse_plan(
                {
                    "instructions": [
                        {"type": "GOTO", "params": {"dx_m": 9999.0, "dy_m": 0.0, "dz_m": 0.0}}
                    ],
                    "reply": "no",
                }
            )

    def test_land_rejects_unexpected_params(self):
        with self.assertRaises(SchemaError):
            parse_plan({"instructions": [{"type": "LAND", "params": {"speed": 1}}], "reply": "no"})

    def test_missing_reply_field_rejected(self):
        with self.assertRaises(SchemaError):
            parse_plan({"instructions": [{"type": "LAND", "params": {}}]})

    def test_empty_reply_field_rejected(self):
        with self.assertRaises(SchemaError):
            parse_plan({"instructions": [{"type": "LAND", "params": {}}], "reply": "   "})

    def test_empty_instructions_list_rejected(self):
        with self.assertRaises(SchemaError):
            parse_plan({"instructions": [], "reply": "ok"})

    def test_instructions_not_a_list_rejected(self):
        with self.assertRaises(SchemaError):
            parse_plan({"instructions": "TAKEOFF", "reply": "ok"})

    def test_top_level_not_an_object_rejected(self):
        with self.assertRaises(SchemaError):
            parse_plan(["TAKEOFF"])

    def test_instruction_not_an_object_rejected(self):
        with self.assertRaises(SchemaError):
            parse_plan({"instructions": ["TAKEOFF"], "reply": "ok"})


if __name__ == "__main__":
    unittest.main()
