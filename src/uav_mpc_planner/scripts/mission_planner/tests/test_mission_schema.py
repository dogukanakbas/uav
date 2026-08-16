import unittest

from mission_planner.mission_schema import MAX_STEPS_PER_MISSION, StepType, parse_mission_steps
from mission_planner.schema import SchemaError


class GotoPointStepTests(unittest.TestCase):
    def test_minimal_point_defaults_action_and_z(self):
        steps = parse_mission_steps([{"kind": "GOTO_POINT", "params": {"x": 1.0, "y": 2.0}}])
        self.assertEqual(steps[0].kind, StepType.GOTO_POINT)
        self.assertEqual(steps[0].params["action"], "NAV_TO_POINT")
        self.assertIn("z", steps[0].params)

    def test_recognized_action_accepted(self):
        steps = parse_mission_steps([{"kind": "GOTO_POINT", "params": {"x": 1.0, "y": 2.0, "action": "scan"}}])
        self.assertEqual(steps[0].params["action"], "SCAN")

    def test_unrecognized_action_rejected(self):
        with self.assertRaises(SchemaError):
            parse_mission_steps([{"kind": "GOTO_POINT", "params": {"x": 1.0, "y": 2.0, "action": "FLY_AWAY"}}])

    def test_missing_x_rejected(self):
        with self.assertRaises(SchemaError):
            parse_mission_steps([{"kind": "GOTO_POINT", "params": {"y": 2.0}}])

    def test_over_sanity_bound_rejected(self):
        with self.assertRaises(SchemaError):
            parse_mission_steps([{"kind": "GOTO_POINT", "params": {"x": 99999.0, "y": 0.0}}])


class HoldStepTests(unittest.TestCase):
    def test_minimal_hold_defaults_target_to_none(self):
        steps = parse_mission_steps([{"kind": "HOLD", "params": {"duration_s": 60.0}}])
        self.assertIsNone(steps[0].params["target_class"])

    def test_duration_out_of_bounds_rejected(self):
        with self.assertRaises(SchemaError):
            parse_mission_steps([{"kind": "HOLD", "params": {"duration_s": 0.0}}])

    def test_duration_over_max_rejected(self):
        with self.assertRaises(SchemaError):
            parse_mission_steps([{"kind": "HOLD", "params": {"duration_s": 601.0}}])

    def test_unrecognized_key_rejected(self):
        # rotate_deg was removed (deemed unnecessary) -- confirm it's rejected like any
        # other unknown key, not silently accepted/ignored.
        with self.assertRaises(SchemaError):
            parse_mission_steps([{"kind": "HOLD", "params": {"duration_s": 10.0, "rotate_deg": 90.0}}])

    def test_empty_target_class_rejected(self):
        with self.assertRaises(SchemaError):
            parse_mission_steps([{"kind": "HOLD", "params": {"duration_s": 10.0, "target_class": "  "}}])

    def test_valid_hold_with_target(self):
        steps = parse_mission_steps([{"kind": "HOLD", "params": {"duration_s": 600.0, "target_class": "person"}}])
        self.assertEqual(steps[0].params["target_class"], "person")


class ScanAreaStepTests(unittest.TestCase):
    def _vertices(self):
        return [{"x": 0.0, "y": 0.0}, {"x": 10.0, "y": 0.0}, {"x": 10.0, "y": 10.0}]

    def test_defaults_to_perimeter_pattern_no_target_kamikaze_on_detect(self):
        steps = parse_mission_steps(
            [{"kind": "SCAN_AREA", "params": {"vertices": self._vertices(), "altitude_m": 5.0}}]
        )
        p = steps[0].params
        self.assertEqual(p["pattern"], "PERIMETER")
        self.assertIsNone(p["spacing_m"])
        self.assertIsNone(p["target_class"])
        self.assertEqual(p["on_detect"], "KAMIKAZE")

    def test_too_few_vertices_rejected(self):
        with self.assertRaises(SchemaError):
            parse_mission_steps(
                [{"kind": "SCAN_AREA", "params": {"vertices": self._vertices()[:2], "altitude_m": 5.0}}]
            )

    def test_coverage_pattern_requires_spacing(self):
        with self.assertRaises(SchemaError):
            parse_mission_steps(
                [
                    {
                        "kind": "SCAN_AREA",
                        "params": {"vertices": self._vertices(), "altitude_m": 5.0, "pattern": "coverage"},
                    }
                ]
            )

    def test_coverage_pattern_with_spacing_accepted(self):
        steps = parse_mission_steps(
            [
                {
                    "kind": "SCAN_AREA",
                    "params": {
                        "vertices": self._vertices(), "altitude_m": 5.0, "pattern": "coverage", "spacing_m": 3.0,
                    },
                }
            ]
        )
        self.assertEqual(steps[0].params["pattern"], "COVERAGE")
        self.assertEqual(steps[0].params["spacing_m"], 3.0)

    def test_spacing_below_minimum_rejected(self):
        with self.assertRaises(SchemaError):
            parse_mission_steps(
                [
                    {
                        "kind": "SCAN_AREA",
                        "params": {
                            "vertices": self._vertices(), "altitude_m": 5.0, "pattern": "coverage", "spacing_m": 0.1,
                        },
                    }
                ]
            )

    def test_bad_pattern_rejected(self):
        with self.assertRaises(SchemaError):
            parse_mission_steps(
                [{"kind": "SCAN_AREA", "params": {"vertices": self._vertices(), "altitude_m": 5.0, "pattern": "ZIGZAG"}}]
            )

    def test_bad_on_detect_rejected(self):
        with self.assertRaises(SchemaError):
            parse_mission_steps(
                [
                    {
                        "kind": "SCAN_AREA",
                        "params": {"vertices": self._vertices(), "altitude_m": 5.0, "on_detect": "IGNORE"},
                    }
                ]
            )

    def test_follow_on_detect_is_schema_valid(self):
        # Reserved at the compiler level (UnsupportedMissionStepError), not the schema
        # level -- same "schema-valid, not yet executable" split as InstructionType.
        steps = parse_mission_steps(
            [{"kind": "SCAN_AREA", "params": {"vertices": self._vertices(), "altitude_m": 5.0, "on_detect": "follow"}}]
        )
        self.assertEqual(steps[0].params["on_detect"], "FOLLOW")


class MissionStepsListTests(unittest.TestCase):
    def test_empty_list_rejected(self):
        with self.assertRaises(SchemaError):
            parse_mission_steps([])

    def test_unknown_kind_rejected(self):
        with self.assertRaises(SchemaError):
            parse_mission_steps([{"kind": "TELEPORT", "params": {}}])

    def test_too_many_steps_rejected(self):
        steps = [{"kind": "GOTO_POINT", "params": {"x": 1.0, "y": 1.0}}] * (MAX_STEPS_PER_MISSION + 1)
        with self.assertRaises(SchemaError):
            parse_mission_steps(steps)

    def test_preserves_order(self):
        steps = parse_mission_steps(
            [
                {"kind": "GOTO_POINT", "params": {"x": 1.0, "y": 0.0}},
                {"kind": "HOLD", "params": {"duration_s": 10.0}},
                {"kind": "GOTO_POINT", "params": {"x": 2.0, "y": 0.0}},
            ]
        )
        self.assertEqual([s.kind for s in steps], [StepType.GOTO_POINT, StepType.HOLD, StepType.GOTO_POINT])


if __name__ == "__main__":
    unittest.main()
