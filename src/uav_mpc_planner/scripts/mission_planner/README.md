# mission_planner

Planning infrastructure behind the GCS web dashboard: turns either a free-text operator
command (Turkish or English, the "AI Mission Commander" chat panel) or a structured,
map-clicked waypoint list (the "Haritadan Görev Ata" map tool) into a validated, ordered
sequence of drone instructions and executes them. Manual (map) control and chat/LLM
control are two independent ways to produce the same plan type -- neither is a special
case of the other, and both are available regardless of which `LLMProvider` (or none) is
configured.

```
operator text                          map-clicked points (gcs_web/app.js)
     |                                      |
     v                                      v
LLMProvider.generate_plan_json(text)   build_plan_from_points(points)
  -- llm_provider.py                     -- manual_plan.py (no LLM involved)
     |  (raw JSON text)                     |
     v                                      |
MissionPlanner.build_plan(text)             |
  -- planner.py                             |
     |  parses + validates via schema.parse_plan()  <-- both paths converge here
     v                                      v
              MissionPlan (instructions + reply)     -- schema.py
                           |
                           v
              PlanExecutor.execute(plan, drone)      -- executor.py
                           |  dispatches each instruction to a registered handler
                           v
              DroneCommandPort                       -- executor.py (Protocol)
                           ^
                           | implemented by (one or the other, picked by UAV_STACK env var)
              GCSNodeCommandAdapter                  -- ros_bridge.py (MAVROS stack)
              Px4NativeCommandAdapter                -- ros_bridge_px4_native.py (PX4-native swarm stack)
```

Every module except `ros_bridge.py`/`ros_bridge_px4_native.py` is free of `rclpy`/ROS
imports, so the whole pipeline is unit-testable without ROS installed -- see `tests/` and
the "Commands" section of the root `CLAUDE.md`. `fly_target.py`'s `select_fly_target()` is
the one piece of `scripts/mpc_python_node.py` (the PX4-native control node) pulled out into
this package for exactly that reason -- `mpc_python_node.py` itself imports `rclpy`/
`px4_msgs` unconditionally, so nothing defined inside it could otherwise be unit tested.

`GCSServerNode` picks which adapter to construct via the `UAV_STACK` env var (`"mavros"`,
the default, or `"px4_native"` -- set by `swarm_launch.py`). `Px4NativeCommandAdapter` is
deliberately narrower than `GCSNodeCommandAdapter` today: `NAV_TO_POINT` and `GOTO` (both
absolute and relative, e.g. "10 metre ileri git") work -- `mpc_python_node.py` republishes
its own position on `uav/local_position` for the adapter's `get_local_position()`, same
NED->ENU convention as `uav/gcs_waypoint` -- but `TAKEOFF`/`LAND`/`arm` are logged no-ops
(the swarm already arms/takes off on its own) and only one drone (`UAV_TARGET_NS`)
receives commands. See that file's docstring and `ROADMAP.md` for what's still ahead.

## Why this shape (SOLID)

- **SRP** -- each module does exactly one job: `schema.py` validates shape, `prompt.py`
  assembles prompt text, `llm_provider.py` turns text into JSON text, `planner.py`
  orchestrates that + validation, `manual_plan.py` turns already-structured points
  (no text, no LLM) into a plan dict, `executor.py` turns a validated plan into drone
  calls. None of these know about each other's internals beyond the one function/type
  they consume.
- **OCP** -- adding capability never means editing existing control flow:
  - A new command interpreter (a real LLM vendor) is a new `LLMProvider` subclass.
  - A new *kind* of plan input (map clicks) is a new module (`manual_plan.py`) that
    produces a plan dict and hands it to the existing `schema.parse_plan()` -- no
    change to `planner.py`, `executor.py`, or the chat path.
  - A new drone capability (e.g. `FOLLOW_OBJECT`, still reserved today) is a new
    handler registered via `PlanExecutor.register()`, not a new branch inside
    `PlanExecutor.execute()` -- `DETECT_OBJECT`/`SCAN_AREA` are the worked examples of
    exactly this, added without touching `PlanExecutor.execute()`'s control flow.
- **LSP** -- every `LLMProvider` honors the identical `generate_plan_json(str) -> str`
  contract and raises the same `LLMProviderError` on failure; every
  `DroneCommandPort` implementation (the real ROS adapter, or a test's in-memory
  fake) is interchangeable because both merely need to satisfy the same nine-method
  `Protocol`.
- **ISP** -- `DroneCommandPort` exposes exactly the operations a plan executor needs
  (`arm`, `takeoff`, `set_flight_mode`, `set_mission_mode`, `goto_relative`,
  `goto_absolute`, `start_detection`, `scan_area`, `get_local_position`), not
  `GCSServerNode`'s full surface (logger, raw subscriptions, telemetry dict). A
  handler can't reach for something it shouldn't.
- **DIP** -- `MissionPlanner` depends on the `LLMProvider` abstraction
  (constructor-injected); `PlanExecutor` depends on the `DroneCommandPort`
  abstraction, never on `GCSServerNode` concretely. This is also exactly what makes
  both classes testable with fakes instead of a running ROS graph.

## The plan wire format

```json
{
  "instructions": [
    {"type": "TAKEOFF", "params": {"altitude_m": 5.0}},
    {"type": "GOTO", "params": {"dx_m": 10.0, "dy_m": 0.0, "dz_m": 0.0}}
  ],
  "reply": "Anlasildi komutanim, kalkis yapip 10 metre ileri gidiyorum."
}
```

`reply` is a required, operator-facing string in whichever language the operator
used. A real LLM provider gets this "for free" from the model's own output; the
rule-based provider fills it in from small bilingual templates.

Instruction vocabulary is split on purpose, the same way this repo already documents
other half-wired pieces (see `tensorrt_yolov8.py`'s postprocess stub, or
`vision_ekf_node.py`, in the root `CLAUDE.md`):

| Status | Types | Behavior |
|---|---|---|
| Implemented | `TAKEOFF`, `LAND`, `GOTO`, `NAV_TO_POINT`, `SCAN`, `SCAN_AREA`, `TRACK`, `KAMIKAZE`, `DETECT_OBJECT`, `CLARIFY` | `PlanExecutor` has a real handler; `CLARIFY` has no ROS effect, it just means "ask the operator to rephrase." `GOTO` is a body-relative offset (chat, e.g. "10 metre ileri"); `NAV_TO_POINT` is an absolute local-frame point (map clicks, via `manual_plan.py`) -- a multi-point route is just several `NAV_TO_POINT` instructions in one plan. `DETECT_OBJECT` is real, working vision config (forwards `target_class` to `yolo_target_tracker.py`). `SCAN_AREA` transmits a drawn polygon for real but doesn't yet fly a pattern bounded by it -- no flight-control consumer exists on either stack (see "Team boundary" in `ROADMAP.md`); today's fixed-radius `SCAN` behavior is what actually engages. |
| Reserved for later phases | `WAIT`, `RTL`, `FOLLOW_OBJECT`, `AUTONOMOUS_NAV` | Schema-valid (a plan naming one of these parses fine) but `PlanExecutor.execute()` raises `UnsupportedInstructionError` -- deliberately not faked. `FOLLOW_OBJECT`'s intended params (`target_class` + `area_vertices`, "follow this class but never outside this area") are documented as a comment in `schema.py` so a future implementation has a contract to build against. |

`SCAN`/`TRACK`/`KAMIKAZE`/`GOTO` map onto the `uav/mission_mode` values
`mpc_controller_node.cpp`'s state machine already understands; `TAKEOFF`/`LAND`/`arm`
go through MAVROS services directly, matching how the GCS already worked before this
subsystem existed.

## Extension points for later phases

**Object tracking / autonomous navigation** (`FOLLOW_OBJECT`/`AUTONOMOUS_NAV`, still
reserved -- `DETECT_OBJECT`/`SCAN_AREA` are already real, see the table above and
`ros_bridge.py`'s `start_detection`/`scan_area`): give them a real implementation by:
1. Extending `DroneCommandPort` (and `GCSNodeCommandAdapter`/`Px4NativeCommandAdapter`)
   with whatever new capability the handler needs -- likely wiring into
   `yolo_target_tracker.py`'s existing `uav/mission_mode` / `uav/target_estimated_pose`
   topics (as `DETECT_OBJECT` already does via the new `uav/detect_target_class`)
   rather than inventing a new channel.
2. Writing a handler function with the same shape as the ones in `executor.py`
   (`(DroneCommandPort, params) -> str`).
3. Calling `plan_executor.register(InstructionType.FOLLOW_OBJECT, your_handler)`
   where `PlanExecutor` is constructed (`gcs_server_node.py`).
No change to `schema.py`, `planner.py`, or the rest of `executor.py` is needed --
that's the point of the registry.

## Adding a real LLM provider

No vendor/SDK is wired in yet -- this was an explicit decision (not an oversight) made
while building this subsystem, because the vendor/model wasn't decided yet. To add
one:

1. Implement `LLMProvider` (one method: `generate_plan_json(self, command_text: str) -> str`)
   in a new module, e.g. `llm_provider_anthropic.py`. Use `prompt.build_system_prompt()`
   as the system prompt so the vocabulary stays defined once, in `schema.py`. Translate
   every provider-specific failure (network, auth, timeout, refusal) into
   `LLMProviderError` -- never let an SDK-specific exception leak past this class.
2. In `gcs_server_node.py`, construct
   `MissionPlanner(FallbackChainLLMProvider([YourProvider(...), RuleBasedLLMProvider()]))`
   instead of `MissionPlanner(RuleBasedLLMProvider())` -- this keeps the system
   offline-safe: a network failure or bad API key degrades to the deterministic
   rule-based provider for that command instead of the operator losing the ability to
   command the drone entirely.
3. Give the real network call an explicit timeout, and make sure it's invoked off the
   FastAPI event loop thread (see the `run_in_executor` call at the `/ws` handler in
   `gcs_server_node.py` -- already required today even for the synchronous rule-based
   provider, and doubly so once a real HTTP call is in the path).

## Tests

```bash
cd src/uav_mpc_planner/scripts
python3 -m unittest discover -s mission_planner/tests -t . -v
```

(`-t .` pins the import top-level to `scripts/` so `mission_planner` resolves as a
package; without it, `discover` would use `mission_planner/tests` itself as the
top-level and `from mission_planner.schema import ...` inside the tests would fail.)

Runs without ROS 2 / rclpy installed -- every test module here only imports from
`schema.py`, `prompt.py`, `llm_provider.py`, `planner.py`, and `executor.py`, none of
which import `rclpy` or ROS message packages. `ros_bridge.py` is intentionally
untested by this suite (it needs real ROS message types importable); its two
behavior-preserving contracts are documented above and in its own docstring instead.
