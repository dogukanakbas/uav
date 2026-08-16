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

    def test_valid_nav_to_point_plan_parses(self):
        plan = parse_plan(
            {
                "instructions": [
                    {"type": "NAV_TO_POINT", "params": {"x_m": 12.5, "y_m": -3.0, "z_m": 5.0}}
                ],
                "reply": "Rota planlandı.",
            }
        )
        self.assertEqual(plan.instructions[0].type, InstructionType.NAV_TO_POINT)
        self.assertEqual(plan.instructions[0].params, {"x_m": 12.5, "y_m": -3.0, "z_m": 5.0})

    def test_multi_point_route_preserves_order(self):
        plan = parse_plan(
            {
                "instructions": [
                    {"type": "NAV_TO_POINT", "params": {"x_m": 1.0, "y_m": 0.0, "z_m": 5.0}},
                    {"type": "NAV_TO_POINT", "params": {"x_m": 2.0, "y_m": 0.0, "z_m": 5.0}},
                    {"type": "NAV_TO_POINT", "params": {"x_m": 3.0, "y_m": 0.0, "z_m": 5.0}},
                ],
                "reply": "3 noktalı rota planlandı.",
            }
        )
        self.assertEqual(
            [i.params["x_m"] for i in plan.instructions],
            [1.0, 2.0, 3.0],
        )

    def test_valid_detect_object_plan_parses(self):
        plan = parse_plan(
            {
                "instructions": [{"type": "DETECT_OBJECT", "params": {"target_class": "person"}}],
                "reply": "Hedef ayarlandı.",
            }
        )
        self.assertEqual(plan.instructions[0].type, InstructionType.DETECT_OBJECT)
        self.assertEqual(plan.instructions[0].params, {"target_class": "person"})

    def test_valid_scan_area_plan_parses(self):
        plan = parse_plan(
            {
                "instructions": [
                    {
                        "type": "SCAN_AREA",
                        "params": {
                            "vertices": [
                                {"x_m": 0.0, "y_m": 0.0},
                                {"x_m": 10.0, "y_m": 0.0},
                                {"x_m": 10.0, "y_m": 10.0},
                            ],
                            "altitude_m": 5.0,
                        },
                    }
                ],
                "reply": "Alan taranıyor.",
            }
        )
        self.assertEqual(plan.instructions[0].type, InstructionType.SCAN_AREA)
        self.assertEqual(len(plan.instructions[0].params["vertices"]), 3)

    def test_valid_hold_plan_parses(self):
        plan = parse_plan(
            {
                "instructions": [{"type": "HOLD", "params": {"duration_s": 30.0}}],
                "reply": "Beklemede.",
            }
        )
        self.assertEqual(plan.instructions[0].type, InstructionType.HOLD)
        self.assertEqual(plan.instructions[0].params, {"duration_s": 30.0})

    def test_valid_waypoint_sequence_plan_parses(self):
        plan = parse_plan(
            {
                "instructions": [
                    {
                        "type": "WAYPOINT_SEQUENCE",
                        "params": {
                            "points": [
                                {"x_m": 0.0, "y_m": 0.0, "z_m": 5.0},
                                {"x_m": 1.0, "y_m": 0.0, "z_m": 5.0},
                            ],
                            "arrival_tolerance_m": 1.5,
                            "per_point_timeout_s": 30.0,
                        },
                    }
                ],
                "reply": "Rota uçuluyor.",
            }
        )
        self.assertEqual(plan.instructions[0].type, InstructionType.WAYPOINT_SEQUENCE)
        self.assertEqual(len(plan.instructions[0].params["points"]), 2)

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

    def test_nav_to_point_missing_z_key_rejected(self):
        with self.assertRaises(SchemaError):
            parse_plan(
                {
                    "instructions": [
                        {"type": "NAV_TO_POINT", "params": {"x_m": 1.0, "y_m": 1.0}}
                    ],
                    "reply": "no",
                }
            )

    def test_nav_to_point_over_max_abs_coord_rejected(self):
        with self.assertRaises(SchemaError):
            parse_plan(
                {
                    "instructions": [
                        {
                            "type": "NAV_TO_POINT",
                            "params": {"x_m": 9999.0, "y_m": 0.0, "z_m": 5.0},
                        }
                    ],
                    "reply": "no",
                }
            )

    def test_detect_object_missing_target_class_rejected(self):
        with self.assertRaises(SchemaError):
            parse_plan({"instructions": [{"type": "DETECT_OBJECT", "params": {}}], "reply": "no"})

    def test_detect_object_empty_target_class_rejected(self):
        with self.assertRaises(SchemaError):
            parse_plan(
                {
                    "instructions": [{"type": "DETECT_OBJECT", "params": {"target_class": "   "}}],
                    "reply": "no",
                }
            )

    def test_scan_area_too_few_vertices_rejected(self):
        with self.assertRaises(SchemaError):
            parse_plan(
                {
                    "instructions": [
                        {
                            "type": "SCAN_AREA",
                            "params": {
                                "vertices": [{"x_m": 0.0, "y_m": 0.0}, {"x_m": 1.0, "y_m": 0.0}],
                                "altitude_m": 5.0,
                            },
                        }
                    ],
                    "reply": "no",
                }
            )

    def test_scan_area_missing_altitude_rejected(self):
        with self.assertRaises(SchemaError):
            parse_plan(
                {
                    "instructions": [
                        {
                            "type": "SCAN_AREA",
                            "params": {
                                "vertices": [
                                    {"x_m": 0.0, "y_m": 0.0},
                                    {"x_m": 1.0, "y_m": 0.0},
                                    {"x_m": 1.0, "y_m": 1.0},
                                ]
                            },
                        }
                    ],
                    "reply": "no",
                }
            )

    def test_hold_duration_out_of_bounds_rejected(self):
        with self.assertRaises(SchemaError):
            parse_plan({"instructions": [{"type": "HOLD", "params": {"duration_s": 0.0}}], "reply": "no"})

    def test_hold_duration_over_max_rejected(self):
        with self.assertRaises(SchemaError):
            parse_plan({"instructions": [{"type": "HOLD", "params": {"duration_s": 601.0}}], "reply": "no"})

    def test_waypoint_sequence_too_few_points_rejected(self):
        with self.assertRaises(SchemaError):
            parse_plan(
                {
                    "instructions": [
                        {
                            "type": "WAYPOINT_SEQUENCE",
                            "params": {
                                "points": [{"x_m": 0.0, "y_m": 0.0, "z_m": 5.0}],
                                "arrival_tolerance_m": 1.5,
                                "per_point_timeout_s": 30.0,
                            },
                        }
                    ],
                    "reply": "no",
                }
            )

    def test_waypoint_sequence_missing_timeout_rejected(self):
        with self.assertRaises(SchemaError):
            parse_plan(
                {
                    "instructions": [
                        {
                            "type": "WAYPOINT_SEQUENCE",
                            "params": {
                                "points": [
                                    {"x_m": 0.0, "y_m": 0.0, "z_m": 5.0},
                                    {"x_m": 1.0, "y_m": 0.0, "z_m": 5.0},
                                ],
                                "arrival_tolerance_m": 1.5,
                            },
                        }
                    ],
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
