import unittest

from mission_planner.manual_plan import build_plan_from_points
from mission_planner.schema import DEFAULT_TAKEOFF_ALTITUDE_M, InstructionType, SchemaError


class BuildPlanFromPointsTests(unittest.TestCase):
    def test_single_point_produces_one_instruction(self):
        plan = build_plan_from_points([{"x": 10.0, "y": 5.0, "z": 3.0}])
        self.assertEqual(len(plan.instructions), 1)
        self.assertEqual(plan.instructions[0].type, InstructionType.NAV_TO_POINT)
        self.assertEqual(plan.instructions[0].params, {"x_m": 10.0, "y_m": 5.0, "z_m": 3.0})

    def test_multiple_points_produce_ordered_instructions(self):
        points = [{"x": 1.0, "y": 0.0}, {"x": 2.0, "y": 1.0}, {"x": 3.0, "y": 2.0}]
        plan = build_plan_from_points(points)
        self.assertEqual(
            [(i.params["x_m"], i.params["y_m"]) for i in plan.instructions],
            [(1.0, 0.0), (2.0, 1.0), (3.0, 2.0)],
        )

    def test_missing_z_defaults_to_default_takeoff_altitude(self):
        plan = build_plan_from_points([{"x": 0.0, "y": 0.0}])
        self.assertEqual(plan.instructions[0].params["z_m"], DEFAULT_TAKEOFF_ALTITUDE_M)

    def test_reply_mentions_point_count(self):
        plan = build_plan_from_points([{"x": 0.0, "y": 0.0}, {"x": 1.0, "y": 1.0}])
        self.assertIn("2", plan.reply)

    def test_empty_points_list_rejected(self):
        with self.assertRaises(SchemaError):
            build_plan_from_points([])

    def test_point_missing_x_rejected(self):
        with self.assertRaises(SchemaError):
            build_plan_from_points([{"y": 1.0}])

    def test_point_over_sanity_bound_rejected(self):
        with self.assertRaises(SchemaError):
            build_plan_from_points([{"x": 99999.0, "y": 0.0}])


if __name__ == "__main__":
    unittest.main()
