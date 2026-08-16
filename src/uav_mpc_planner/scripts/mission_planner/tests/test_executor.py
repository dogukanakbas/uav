import unittest

from mission_planner.executor import ExecutionError, PlanExecutor, UnsupportedInstructionError
from mission_planner.schema import Instruction, InstructionType, MissionPlan


class _FakeDrone:
    """In-memory DroneCommandPort recorder -- satisfies the Protocol structurally,
    no inheritance needed. `fail_on` names a method that should raise instead of
    recording, to exercise the executor's stop-on-first-failure behavior."""

    def __init__(self, fail_on: str | None = None):
        self.calls: list[tuple[str, tuple]] = []
        self._fail_on = fail_on
        self._position = (1.0, 2.0, 3.0)

    def _record(self, name: str, *args):
        if self._fail_on == name:
            raise RuntimeError(f"simulated failure in {name}")
        self.calls.append((name, args))

    def get_local_position(self):
        return self._position

    def arm(self, value):
        self._record("arm", value)

    def takeoff(self, altitude_m):
        self._record("takeoff", altitude_m)

    def set_flight_mode(self, custom_mode):
        self._record("set_flight_mode", custom_mode)

    def set_mission_mode(self, mode):
        self._record("set_mission_mode", mode)

    def goto_relative(self, dx_m, dy_m, dz_m):
        self._record("goto_relative", dx_m, dy_m, dz_m)

    def goto_absolute(self, x_m, y_m, z_m):
        self._record("goto_absolute", x_m, y_m, z_m)

    def start_detection(self, target_class):
        self._record("start_detection", target_class)

    def scan_area(self, vertices, altitude_m):
        self._record("scan_area", vertices, altitude_m)

    def goto_sequence(self, points, arrival_tolerance_m, per_point_timeout_s):
        self._record("goto_sequence", points, arrival_tolerance_m, per_point_timeout_s)

    def hold(self, duration_s):
        self._record("hold", duration_s)


def _plan(*instructions: Instruction) -> MissionPlan:
    return MissionPlan(instructions=tuple(instructions), reply="test plan")


class PlanExecutorTests(unittest.TestCase):
    def test_takeoff_then_goto_records_correct_calls_in_order(self):
        drone = _FakeDrone()
        plan = _plan(
            Instruction(InstructionType.TAKEOFF, {"altitude_m": 5.0}),
            Instruction(InstructionType.GOTO, {"dx_m": 10.0, "dy_m": 0.0, "dz_m": 0.0}),
        )
        PlanExecutor().execute(plan, drone)

        call_names = [name for name, _ in drone.calls]
        self.assertEqual(
            call_names,
            ["arm", "takeoff", "set_flight_mode", "set_mission_mode", "set_flight_mode", "goto_relative"],
        )
        self.assertEqual(drone.calls[1], ("takeoff", (5.0,)))
        self.assertEqual(drone.calls[-1], ("goto_relative", (10.0, 0.0, 0.0)))

    def test_nav_to_point_calls_goto_absolute_not_relative(self):
        # The key behavioral difference from GOTO: the exact given coordinates are
        # passed through unchanged, never added to the drone's current position.
        drone = _FakeDrone()
        plan = _plan(Instruction(InstructionType.NAV_TO_POINT, {"x_m": 12.5, "y_m": -3.0, "z_m": 5.0}))
        PlanExecutor().execute(plan, drone)

        self.assertIn(("goto_absolute", (12.5, -3.0, 5.0)), drone.calls)
        self.assertNotIn("goto_relative", [name for name, _ in drone.calls])

    def test_multi_point_route_calls_goto_absolute_in_order(self):
        drone = _FakeDrone()
        plan = _plan(
            Instruction(InstructionType.NAV_TO_POINT, {"x_m": 1.0, "y_m": 0.0, "z_m": 5.0}),
            Instruction(InstructionType.NAV_TO_POINT, {"x_m": 2.0, "y_m": 0.0, "z_m": 5.0}),
        )
        PlanExecutor().execute(plan, drone)

        goto_calls = [args for name, args in drone.calls if name == "goto_absolute"]
        self.assertEqual(goto_calls, [(1.0, 0.0, 5.0), (2.0, 0.0, 5.0)])

    def test_detect_object_calls_start_detection(self):
        drone = _FakeDrone()
        plan = _plan(Instruction(InstructionType.DETECT_OBJECT, {"target_class": "person"}))
        PlanExecutor().execute(plan, drone)
        self.assertIn(("start_detection", ("person",)), drone.calls)

    def test_scan_area_calls_scan_area_and_sets_scan_mode(self):
        drone = _FakeDrone()
        vertices_params = [{"x_m": 0.0, "y_m": 0.0}, {"x_m": 1.0, "y_m": 0.0}, {"x_m": 1.0, "y_m": 1.0}]
        plan = _plan(
            Instruction(InstructionType.SCAN_AREA, {"vertices": vertices_params, "altitude_m": 5.0})
        )
        PlanExecutor().execute(plan, drone)

        call_names = [name for name, _ in drone.calls]
        self.assertIn("scan_area", call_names)
        self.assertIn(("set_mission_mode", ("SCAN",)), drone.calls)
        scan_area_args = next(args for name, args in drone.calls if name == "scan_area")
        self.assertEqual(scan_area_args[0], [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)])
        self.assertEqual(scan_area_args[1], 5.0)

    def test_hold_calls_drone_hold(self):
        drone = _FakeDrone()
        plan = _plan(Instruction(InstructionType.HOLD, {"duration_s": 30.0}))
        PlanExecutor().execute(plan, drone)
        self.assertIn(("hold", (30.0,)), drone.calls)

    def test_waypoint_sequence_calls_goto_sequence(self):
        drone = _FakeDrone()
        points_params = [{"x_m": 0.0, "y_m": 0.0, "z_m": 5.0}, {"x_m": 1.0, "y_m": 0.0, "z_m": 5.0}]
        plan = _plan(
            Instruction(
                InstructionType.WAYPOINT_SEQUENCE,
                {"points": points_params, "arrival_tolerance_m": 1.5, "per_point_timeout_s": 30.0},
            )
        )
        PlanExecutor().execute(plan, drone)

        call_names = [name for name, _ in drone.calls]
        self.assertIn("goto_sequence", call_names)
        args = next(args for name, args in drone.calls if name == "goto_sequence")
        self.assertEqual(args, ([(0.0, 0.0, 5.0), (1.0, 0.0, 5.0)], 1.5, 30.0))

    def test_follow_object_still_reserved(self):
        # Regression guard: DETECT_OBJECT/SCAN_AREA got real handlers this pass,
        # FOLLOW_OBJECT deliberately did not (see ROADMAP.md, "Team boundary").
        drone = _FakeDrone()
        with self.assertRaises(UnsupportedInstructionError):
            PlanExecutor().execute(
                _plan(Instruction(InstructionType.FOLLOW_OBJECT, {"target_class": "person"})), drone
            )

    def test_land_calls_set_flight_mode_auto_land(self):
        drone = _FakeDrone()
        PlanExecutor().execute(_plan(Instruction(InstructionType.LAND, {})), drone)
        self.assertIn(("set_flight_mode", ("AUTO.LAND",)), drone.calls)

    def test_clarify_produces_zero_drone_calls(self):
        drone = _FakeDrone()
        results = PlanExecutor().execute(_plan(Instruction(InstructionType.CLARIFY, {})), drone)
        self.assertEqual(drone.calls, [])
        self.assertEqual(results, [])

    def test_reserved_instruction_raises_unsupported_error(self):
        drone = _FakeDrone()
        with self.assertRaises(UnsupportedInstructionError):
            PlanExecutor().execute(_plan(Instruction(InstructionType.WAIT, {"seconds": 3})), drone)

    def test_first_step_failure_halts_remaining_steps(self):
        drone = _FakeDrone(fail_on="arm")
        plan = _plan(
            Instruction(InstructionType.TAKEOFF, {"altitude_m": 5.0}),
            Instruction(InstructionType.GOTO, {"dx_m": 10.0, "dy_m": 0.0, "dz_m": 0.0}),
        )
        with self.assertRaises(ExecutionError):
            PlanExecutor().execute(plan, drone)

        call_names = [name for name, _ in drone.calls]
        self.assertNotIn("goto_relative", call_names)

    def test_custom_handler_registration_extends_without_modifying_executor(self):
        drone = _FakeDrone()
        executor = PlanExecutor()
        invoked = []

        def fake_detect_object_handler(drone_port, params):
            invoked.append(params)
            return "DETECT_OBJECT: (test stub) looking for target."

        executor.register(InstructionType.DETECT_OBJECT, fake_detect_object_handler)
        results = executor.execute(
            _plan(Instruction(InstructionType.DETECT_OBJECT, {"target_class": "person"})), drone
        )

        self.assertEqual(invoked, [{"target_class": "person"}])
        self.assertEqual(results, ["DETECT_OBJECT: (test stub) looking for target."])

    def test_execute_returns_per_step_status_strings(self):
        drone = _FakeDrone()
        results = PlanExecutor().execute(_plan(Instruction(InstructionType.SCAN, {})), drone)
        self.assertEqual(len(results), 1)
        self.assertIn("SCAN", results[0])


if __name__ == "__main__":
    unittest.main()
