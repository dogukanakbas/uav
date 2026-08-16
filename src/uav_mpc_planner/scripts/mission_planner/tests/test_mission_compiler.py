import unittest

from mission_planner.mission_compiler import UnsupportedMissionStepError, compile_mission
from mission_planner.mission_schema import parse_mission_steps
from mission_planner.schema import InstructionType, SchemaError


class GotoPointCompileTests(unittest.TestCase):
    def test_default_action_compiles_to_nav_to_point(self):
        steps = parse_mission_steps([{"kind": "GOTO_POINT", "params": {"x": 1.0, "y": 2.0, "z": 3.0}}])
        plan = compile_mission(steps)
        self.assertEqual(len(plan.instructions), 1)
        instr = plan.instructions[0]
        self.assertEqual(instr.type, InstructionType.NAV_TO_POINT)
        self.assertEqual(instr.params, {"x_m": 1.0, "y_m": 2.0, "z_m": 3.0})

    def test_scan_action_compiles_to_scan_with_no_params(self):
        steps = parse_mission_steps([{"kind": "GOTO_POINT", "params": {"x": 1.0, "y": 2.0, "action": "SCAN"}}])
        plan = compile_mission(steps)
        self.assertEqual(plan.instructions[0].type, InstructionType.SCAN)
        self.assertEqual(plan.instructions[0].params, {})


class HoldCompileTests(unittest.TestCase):
    def test_compiles_to_scan_then_hold(self):
        steps = parse_mission_steps([{"kind": "HOLD", "params": {"duration_s": 30.0}}])
        plan = compile_mission(steps)
        self.assertEqual([i.type for i in plan.instructions], [InstructionType.SCAN, InstructionType.HOLD])
        self.assertEqual(plan.instructions[1].params, {"duration_s": 30.0})

    def test_target_class_adds_detect_object_first(self):
        steps = parse_mission_steps([{"kind": "HOLD", "params": {"duration_s": 30.0, "target_class": "person"}}])
        plan = compile_mission(steps)
        self.assertEqual(
            [i.type for i in plan.instructions],
            [InstructionType.DETECT_OBJECT, InstructionType.SCAN, InstructionType.HOLD],
        )

    def test_hold_compiles_to_exactly_scan_then_hold_with_no_target(self):
        steps = parse_mission_steps([{"kind": "HOLD", "params": {"duration_s": 30.0}}])
        plan = compile_mission(steps)
        self.assertEqual(len(plan.instructions), 2)


class ScanAreaCompileTests(unittest.TestCase):
    def _vertices(self):
        return [{"x": 0.0, "y": 0.0}, {"x": 10.0, "y": 0.0}, {"x": 10.0, "y": 10.0}, {"x": 0.0, "y": 10.0}]

    def test_perimeter_compiles_to_scan_area_then_waypoint_sequence_over_vertices(self):
        steps = parse_mission_steps(
            [{"kind": "SCAN_AREA", "params": {"vertices": self._vertices(), "altitude_m": 5.0}}]
        )
        plan = compile_mission(steps)
        self.assertEqual(
            [i.type for i in plan.instructions], [InstructionType.SCAN_AREA, InstructionType.WAYPOINT_SEQUENCE]
        )
        waypoint_instr = plan.instructions[1]
        self.assertEqual(len(waypoint_instr.params["points"]), len(self._vertices()))

    def test_coverage_produces_more_waypoints_than_perimeter(self):
        perimeter_steps = parse_mission_steps(
            [{"kind": "SCAN_AREA", "params": {"vertices": self._vertices(), "altitude_m": 5.0}}]
        )
        coverage_steps = parse_mission_steps(
            [
                {
                    "kind": "SCAN_AREA",
                    "params": {
                        "vertices": self._vertices(), "altitude_m": 5.0, "pattern": "coverage", "spacing_m": 2.0,
                    },
                }
            ]
        )
        perimeter_points = compile_mission(perimeter_steps).instructions[1].params["points"]
        coverage_points = compile_mission(coverage_steps).instructions[1].params["points"]
        self.assertGreater(len(coverage_points), len(perimeter_points))

    def test_target_class_adds_detect_object_first(self):
        steps = parse_mission_steps(
            [{"kind": "SCAN_AREA", "params": {"vertices": self._vertices(), "altitude_m": 5.0, "target_class": "drone"}}]
        )
        plan = compile_mission(steps)
        self.assertEqual(
            [i.type for i in plan.instructions],
            [InstructionType.DETECT_OBJECT, InstructionType.SCAN_AREA, InstructionType.WAYPOINT_SEQUENCE],
        )

    def test_on_detect_follow_raises_unsupported(self):
        steps = parse_mission_steps(
            [{"kind": "SCAN_AREA", "params": {"vertices": self._vertices(), "altitude_m": 5.0, "on_detect": "FOLLOW"}}]
        )
        with self.assertRaises(UnsupportedMissionStepError):
            compile_mission(steps)

    def test_oversized_coverage_pattern_raises_schema_error(self):
        # A huge area with very fine spacing would blow MAX_WAYPOINTS_PER_SEQUENCE.
        huge_vertices = [{"x": 0.0, "y": 0.0}, {"x": 900.0, "y": 0.0}, {"x": 900.0, "y": 900.0}, {"x": 0.0, "y": 900.0}]
        steps = parse_mission_steps(
            [
                {
                    "kind": "SCAN_AREA",
                    "params": {"vertices": huge_vertices, "altitude_m": 5.0, "pattern": "coverage", "spacing_m": 1.0},
                }
            ]
        )
        with self.assertRaises(SchemaError):
            compile_mission(steps)


class MultiStepMissionCompileTests(unittest.TestCase):
    def test_mixed_steps_compile_in_order_and_reply_mentions_each(self):
        steps = parse_mission_steps(
            [
                {"kind": "GOTO_POINT", "params": {"x": 1.0, "y": 0.0}},
                {"kind": "HOLD", "params": {"duration_s": 600.0, "target_class": "person"}},
                {
                    "kind": "SCAN_AREA",
                    "params": {"vertices": [{"x": 0.0, "y": 0.0}, {"x": 5.0, "y": 0.0}, {"x": 5.0, "y": 5.0}], "altitude_m": 8.0},
                },
            ]
        )
        plan = compile_mission(steps)
        self.assertEqual(
            [i.type for i in plan.instructions],
            [
                InstructionType.NAV_TO_POINT,
                InstructionType.DETECT_OBJECT,
                InstructionType.SCAN,
                InstructionType.HOLD,
                InstructionType.SCAN_AREA,
                InstructionType.WAYPOINT_SEQUENCE,
            ],
        )
        self.assertIn("3 adım", plan.reply)


if __name__ == "__main__":
    unittest.main()
