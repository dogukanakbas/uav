# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project overview

Autonomous UAV (drone) control stack built on ROS 2, targeting **in-house AI models for autonomous flight control** (not just off-the-shelf autopilot logic). It combines:

- A custom **NMPC (nonlinear MPC) trajectory planner** (CasADi/IPOPT, double-integrator dynamics), implemented **twice** — once in Python, once in C++ — see "Duplicated MPC solver" below.
- **YOLOv8 vision** for target detection (`ultralytics`, with a not-yet-wired TensorRT/Jetson path).
- A simple **EKF target tracker**.
- A **web-based GCS (Ground Control Station)** with a bilingual (Turkish/English) free-text "AI Mission Commander" chat interface that plans and issues flight commands — see "LLM mission planner (`mission_planner/`)" below.
- **PX4 SITL + Gazebo** simulation, including a 4-drone swarm setup.

The single package `src/uav_mpc_planner` is a normal ROS 2 (ament_cmake) package; this repo root doubles as the colcon workspace root (`src/` at top level, `build/`, `install/`, `log/` are gitignored). Server/VM provisioning and simulation-launcher shell scripts live outside the workspace in `deploy/` (they are infra, not ROS code, and colcon ignores anything outside `src/`).

Integrations are early-stage; expect duplicated logic and half-wired nodes — see "Known rough edges" before assuming something is finished.

## Commands

Everything below assumes an Ubuntu box with ROS 2 Humble + Gazebo Harmonic + PX4-Autopilot already provisioned (see "Environment provisioning"). There is no macOS/Windows dev path — this is Linux/ROS-only.

Build the workspace (run from the repo root, which acts as `ros2_ws`):
```bash
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

Lint (no custom test suite exists — this is the only wired-up `colcon test` target, via `ament_lint_auto`/`ament_lint_common` in `CMakeLists.txt`):
```bash
colcon test
colcon test-result --verbose
```

Ad hoc / manual checks — the only "tests" in the repo are `if __name__ == "__main__"` smoke blocks:
```bash
python3 src/uav_mpc_planner/scripts/mpc_solver.py    # solves one MPC step with dummy state/target/obstacle
python3 src/uav_mpc_planner/scripts/ekf_tracker.py   # runs the EKF over 3 mock measurements
```

Unit tests for the LLM mission planner (`scripts/mission_planner/`, see Architecture below) are real `unittest` tests, not `__main__` smoke blocks — this is the one part of the repo with actual test coverage. They import no ROS/rclpy packages, so they run on any machine with ROS 2 installed or not:
```bash
cd src/uav_mpc_planner/scripts && python3 -m unittest discover -s mission_planner/tests -t . -v
```

Run a single drone stack (mavros-based, uses the C++/Python MPC + vision + GCS):
```bash
ros2 launch uav_mpc_planner uav_mpc_launch.py
```

Run the 4-drone PX4/Gazebo swarm stack (PX4-native, no mavros):
```bash
./deploy/launch_gz_harmonic_swarm.sh   # boots 4x PX4 SITL instances against Gazebo Harmonic
# in another shell:
ros2 launch uav_mpc_planner swarm_launch.py
```
`deploy/launch_gazebo_classic_swarm.sh` is the older Gazebo Classic equivalent (`sitl_multiple_run.sh -m iris_depth_camera -n 4`); prefer the Harmonic script for new work.

GCS web dashboard: started as part of the launch files above via `gcs_server_node.py` (FastAPI/uvicorn), served at `http://localhost:8000/static/index.html`. **Binds to `127.0.0.1` by default, on purpose** — the `/ws` chat endpoint accepts arm/takeoff/kamikaze commands with zero authentication, so it must never be directly reachable from the public internet (a provisioned server previously ran this bound to `0.0.0.0` and was found publicly reachable + being probed by internet scanners). To reach it from another machine, use an SSH local port forward instead of opening the port: `ssh -L 8000:127.0.0.1:8000 <user>@<server>`, then browse `http://localhost:8000/static/index.html` locally. `GCS_HOST`/`GCS_PORT` env vars exist only for setups that put a real authenticating reverse proxy in front of this server — never set `GCS_HOST=0.0.0.0` on a box with a public IP.

## Environment provisioning

`deploy/01_gui_xrdp_setup.sh` … `deploy/06_dependencies_build.sh` are ordered, idempotent, root-context Ubuntu provisioning scripts meant to be run in sequence on a fresh server to build the whole dev/AI environment from scratch (this repo is expected to be cloned to `/root/ros2_ws` on that server — see the hardcoded paths in step 6):

1. `deploy/01_gui_xrdp_setup.sh` — XFCE + XRDP remote desktop GUI.
2. `deploy/02_ros2_humble_setup.sh` — ROS 2 Humble (`ros-humble-desktop`, colcon, rosdep).
3. `deploy/03_gazebo_harmonic_setup.sh` — Gazebo Harmonic (`gz-harmonic`).
4. `deploy/04_px4_autopilot_setup.sh` — clones + builds `PX4-Autopilot` (`make px4_sitl`).
5. `deploy/05_bridges_setup.sh` — `ros-humble-ros-gz` bridge + builds `Micro-XRCE-DDS-Agent` from source (PX4↔ROS 2 DDS bridge).
6. `deploy/06_dependencies_build.sh` — installs `mavros-msgs`, Python deps (`opencv-python ultralytics casadi`), clones `px4_msgs` (`release/1.14`), **overwrites `CMakeLists.txt` in place** with a version that drops the `px4_msgs` dependency and never installs a C++ executable, then runs `colcon build`.

`deploy/launch_gazebo_classic_swarm.sh` and `deploy/launch_gz_harmonic_swarm.sh` are simulation launchers, not provisioning steps — run them after setup is done (see "Commands" above).

**Important divergence:** the `CMakeLists.txt` checked into this repo still lists `px4_msgs` as a dependency and installs the Python scripts only (no C++ node target is actually built even there — see below). `deploy/06_dependencies_build.sh`'s inline heredoc version is what actually ends up on a provisioned server. If you edit build deps or add executables, update both the checked-in `CMakeLists.txt` and the heredoc in `deploy/06_dependencies_build.sh` or they will drift further.

## Architecture

There are **two independent flight-control stacks** in this package that must not be confused:

### 1. MAVROS stack (single drone, `uav_mpc_launch.py` / `mpc_planner.launch.py`)
- `src/mpc_controller_node.cpp` (+ `include/uav_mpc_planner/mpc_controller_node.hpp`) — a 20 Hz C++ node talking to PX4 through **MAVROS** topics (`mavros/setpoint_position/local`, `mavros/setpoint_velocity/cmd_vel`, `mavros/state`, `mavros/local_position/*`). It owns a `mission_mode_` state string (`TRACK` / `KAMIKAZE` / `SCAN` / `GOTO`) driven by the `uav/mission_mode` topic, and a `SCAN` behavior that centers a search pattern on where the drone was when SCAN was requested.
- Despite launch files referencing the `mpc_controller_node` executable, **`CMakeLists.txt` (both the checked-in one and `deploy/06_dependencies_build.sh`'s version) never builds it** — only Python scripts are installed. Treat the C++ node as effectively dead/unbuilt unless you re-add it to the CMake install rules.
- GCS control loop: `scripts/gcs_server_node.py` exposes FastAPI + two WebSockets (`/ws` telemetry+chat, `/ws/video`) to `gcs_web/` (Leaflet map hardcoded to a Zurich/JMAVSim origin, converts local NED-ish meters to lat/lon for display). `handle_chat_command()` turns **free text in Turkish or English** into `uav/mission_mode` publishes + MAVROS `arming`/`takeoff`/`set_mode` service calls, via the `mission_planner/` pipeline described below — this is the "NLP"/"AI Mission Commander" layer referenced in the git history. The `/ws` handler runs `handle_chat_command()` in a thread-pool executor (`asyncio`'s `run_in_executor`), not inline on the event loop, so a slow command (a future network-calling LLM provider) can't stall telemetry/video broadcast to other connected clients.

### 2. PX4-native swarm stack (`swarm_launch.py`)
- `scripts/mpc_python_node.py` talks directly to PX4 over **uXRCE-DDS** (`fmu/in/*`, `fmu/out/*` topics, `px4_msgs`) — no MAVROS involved. Each instance runs under a `px4_N` namespace (matches `UXRCE_DDS_NS` set per-instance in `deploy/launch_gz_harmonic_swarm.sh`) and parses its own drone ID from that namespace.
- Runs its **own internal mission state machine** (`INIT → TAKEOFF → FLY → RETURN → LAND`) — arming/takeoff/return/land are entirely self-directed, not driven by the GCS. It does now (narrowly) listen for external mission commands during the `FLY` state only: `uav/mission_mode`/`uav/gcs_waypoint` (same relative topic names/namespacing as `yolo_target`), consumed via the pure `mission_planner/fly_target.select_fly_target()` helper, fed by `mission_planner/ros_bridge_px4_native.py`'s `Px4NativeCommandAdapter` when `gcs_server_node.py` is started with `UAV_STACK=px4_native` (set by `swarm_launch.py`). `NAV_TO_POINT` and `GOTO` (relative, via a new `uav/local_position` republish + `Px4NativeCommandAdapter.get_local_position()`) both work through that channel — see `mission_planner/README.md` and `ROADMAP.md` for what's still unimplemented (multi-drone targeting, and this hasn't been verified against a real running drone yet).
- `swarm_launch.py` starts one shared `MicroXRCEAgent` (UDP 8888) and one shared `gcs_server_node`, then per-drone: a `ros_gz_bridge` image bridge + `webcam_yolo_node.py` + `mpc_python_node.py`, all pushed under the `px4_N` namespace.

### LLM mission planner (`scripts/mission_planner/`)
Turns either the AI Mission Commander chat text, or a map-built ordered mission (see below), into drone instructions: `LLMProvider.generate_plan_json(text)` (`llm_provider.py`) → `MissionPlanner.build_plan()` (`planner.py`, parses + validates) → `MissionPlan` (`schema.py`, the low-level plan wire format: `{"instructions": [{"type": ..., "params": {...}}], "reply": "..."}`) → `PlanExecutor.execute()` (`executor.py`, dispatches each instruction to a handler via a registry — the open/closed extension point) → `DroneCommandPort` (an eleven-method `typing.Protocol` implemented by `GCSNodeCommandAdapter`/`Px4NativeCommandAdapter` in `ros_bridge.py`/`ros_bridge_px4_native.py`, the only two files in this subpackage that know real ROS node shapes). Every other module is deliberately free of `rclpy`/ROS imports, which is what makes the whole pipeline unit-testable without ROS installed (`mission_planner/tests/`, run via the Commands entry above). Full SOLID rationale and diagram: `scripts/mission_planner/README.md`.

Instruction vocabulary is split like the rest of this file's "half-wired" honesty convention: `TAKEOFF`/`LAND`/`GOTO`/`NAV_TO_POINT`/`SCAN`/`SCAN_AREA`/`TRACK`/`KAMIKAZE`/`DETECT_OBJECT`/`HOLD`/`WAYPOINT_SEQUENCE`/`CLARIFY` have real executor handlers today. `WAIT`/`RTL`/`FOLLOW_OBJECT`/`AUTONOMOUS_NAV` are schema-valid but `PlanExecutor` raises `UnsupportedInstructionError` for them — reserved extension points for the object-tracking/autonomous-navigation phases mentioned in the project overview, not yet implemented; `FOLLOW_OBJECT`'s intended params are documented as a comment in `schema.py`.

Above that low-level vocabulary sits a richer, operator-facing **mission step** layer (`mission_schema.py` + `mission_compiler.py`) that the GCS web map's unified mission-builder panel speaks: an ordered list of `GOTO_POINT`/`HOLD`/`SCAN_AREA` steps, each compiled down into one or more of the low-level instructions above (`mission_compiler.compile_mission()`) — this is the "PX4 doesn't understand actions, only movement commands" translation layer. `HOLD` (wait `duration_s` seconds, optionally scanning for a `target_class`) is real — the drone genuinely blocks that long. `SCAN_AREA` picks a coverage strategy (`"perimeter"` = tour the polygon's corners, `"coverage"` = a full lawnmower sweep at a given row spacing, both generated by pure-geometry `coverage_pattern.py`) and now **actually flies it**: the generated waypoints become a `WAYPOINT_SEQUENCE` low-level instruction, executed by `waypoint_follower.follow_waypoints()` (rclpy-free, unit-tested) which sequences `goto_absolute` calls with real arrival polling (`get_local_position()`, per-point timeout) — built entirely inside `mission_planner/`, no changes to either flight stack's state machine. What's honestly still not real: `SCAN_AREA`'s `on_detect: "FOLLOW"` raises `UnsupportedMissionStepError` (bounded pursuit, still reserved — `on_detect: "KAMIKAZE"`, the default, relies on `yolo_target_tracker.py`'s existing SCAN→KAMIKAZE auto-escalation below). (`HOLD` briefly had a `rotate_deg` "360° dön" param; it was removed rather than kept as an unimplemented placeholder, since no in-place-yaw flight primitive exists on either stack to back it.)

**No LLM vendor/SDK is wired in.** This was a deliberate choice, not an oversight — the only shipped `LLMProvider` is `RuleBasedLLMProvider`, a deterministic, offline, bilingual (TR/EN) keyword/regex interpreter (the direct descendant of the old inline `handle_chat_command` keyword matching). `UAV_LLM_PROVIDER` only accepts `"rule_based"` today; any other value fails node startup loudly rather than silently degrading. See `mission_planner/README.md` ("Adding a real LLM provider") for the intended extension path (`FallbackChainLLMProvider` composing a real provider in front of the rule-based one, so a network/API failure degrades gracefully instead of losing command capability).

### Shared building blocks
- **Duplicated MPC solver**: the same double-integrator NMPC (CasADi `Opti`, IPOPT, cost weights `Q`/`R_v`/`R_u`, velocity/accel/obstacle constraints) exists independently in `scripts/mpc_solver.py` (`MPCSolver`, used by the swarm Python node) and `src/mpc_solver.cpp`/`include/.../mpc_solver.hpp` (used by the unbuilt C++ node). Keep constants (`mpc_params.yaml`, `MPCSolver.__init__` defaults) in sync manually if you change tuning in one place.
- **Vision (YOLO)**: detection/tracking logic (YOLOv8n inference, default COCO classes `0`/`67` — person/cell phone, EMA-smoothed pseudo-3D projection heuristic, `SCAN → KAMIKAZE` auto-escalation, annotated-frame republish) lives in one shared class, `scripts/yolo_target_tracker.py` (`YoloTargetTrackerNode`). The detected class set is runtime-configurable via a `DETECT_OBJECT` mission instruction: `mission_planner` forwards `target_class` on `uav/detect_target_class`, mapped to a COCO id through the small `_TARGET_CLASS_NAME_TO_COCO_ID` table in that file (currently just `"person"`/`"cell phone"` — **not** `"drone"`, which has no standard COCO class; requesting an unmapped name logs a warning and leaves detection unchanged rather than silently failing). `scripts/gazebo_yolo_node.py` and `scripts/webcam_yolo_node.py` are thin wrappers around it — they only differ in node name, image topic (`/camera/image_raw` absolute vs. namespaced `camera_raw`), and whether a local OpenCV debug window is shown. Both resolve the `yolov8n.pt` weights from `src/uav_mpc_planner/models/` via `get_package_share_directory()` (falling back to a path relative to the script itself when run outside an installed workspace) — the same pattern `gcs_server_node.py` uses for `gcs_web/`. `scripts/tensorrt_yolov8.py` is a separate TensorRT/pinhole-camera 3D estimator meant for Jetson deployment — its NMS/box-decode is a stub (`postprocess()` returns a mock centered bbox) and it is **not wired into any launch file yet**.
- **EKF tracking**: `scripts/ekf_tracker.py` (`EKFTracker`, constant-velocity 6-state KF, numpy-only) is a standalone, working, tested-via-`__main__` module. `scripts/vision_ekf_node.py` is only a placeholder ROS wrapper (logs a message, does nothing) — it is meant to combine `EKFTracker` + `TensorRTYOLOv8` but that wiring hasn't been done.
- Tuning parameters for the C++/mavros stack live in `src/uav_mpc_planner/config/mpc_params.yaml` (horizon, dt, velocity/accel limits, safety radius, cost weights) and an RViz config at `config/uav_mpc.rviz`.

## Dependencies — keep this lean

Project goal is autonomous AI flight control, not a polished UI — do not add heavy/GPU-locked or decorative dependencies without a concrete, wired-in use. Current inventory:

- **Actually installed** (`deploy/06_dependencies_build.sh`): `opencv-python`, `ultralytics`, `casadi`, `fastapi`, `uvicorn`, `websockets` (pip) + ROS apt packages (`rclcpp`, `rclpy`, `geometry_msgs`, `nav_msgs`, `sensor_msgs`, `mavros_msgs`, `tf2_geometry_msgs`, `px4_msgs`, `mavros-msgs`, `cv_bridge` via `ros-humble-desktop`/`ros-humble-ros-gz`). `websockets` is required by bare `uvicorn` to handle the WebSocket protocol upgrade at all (`gcs_server_node.py`'s `/ws`/`/ws/video` endpoints) — without it, uvicorn can't upgrade the connection and every WS attempt 404s; found missing on the shared dev server during the Aug 16 live smoke test (see `ROADMAP.md`) and added here so a fresh provision doesn't hit the same gap.
- **`tensorrt` + `pycuda`** (imported by `scripts/tensorrt_yolov8.py`): GPU/Jetson-locked, heavy to install, **not in the pip install list and not wired into any launch file** — this module can't currently run. Don't add these to the install scripts until `tensorrt_yolov8.py` is actually integrated into a node; if it stays unused much longer, consider deleting it instead of carrying dead weight.
- **Leaflet.js + Font Awesome (full CDN bundle)** (`gcs_web/index.html`): frontend-only, pulled from CDN at runtime (external network dependency). Font Awesome's full icon set is loaded for ~7 icons actually used. The Leaflet map itself renders a **fake** lat/lon (hardcoded Zurich origin, `app.js`'s `updateTelemetry()` just does meters→degrees arithmetic, not real GPS). Since the GCS UI is not the project's goal, don't invest further in this frontend stack — trim it (drop Font Awesome, drop/simplify the map) if it starts requiring real maintenance, rather than growing it.
- `mavros_msgs` and `px4_msgs` are both required by `package.xml`/`CMakeLists.txt` even though only one flight stack (MAVROS or PX4-native) is normally run at a time — inherent to supporting both stacks in one package, not itself a bug.
- **`mission_planner/`'s `LLMProvider` abstraction adds zero new dependencies today** — the only shipped implementation (`RuleBasedLLMProvider`) is pure stdlib (`re`, `json`). No `anthropic`/`openai` SDK and no raw HTTP client have been added because no LLM vendor has been chosen yet (see Architecture above); when one is, evaluate the official SDK for that vendor on its merits (typed errors, retry/backoff) rather than defaulting to hand-rolled `urllib` purely to avoid a dependency — a small, actively-maintained SDK with a concrete wired-in use is exactly the kind of dependency this section's "keep lean" rule allows.

When adding a new dependency, ask: is it wired into an actually-launched node, and is there a lighter-weight option? Flag anything that becomes unused (like `tensorrt_yolov8.py` today) in this section instead of leaving it silently rotting.

## Known rough edges (read before assuming something works)

- `mpc_controller_node` (C++) is referenced by launch files but not built by either `CMakeLists.txt` variant.
- `vision_ekf_node.py` is an unimplemented template.
- `tensorrt_yolov8.py`'s detection postprocessing is a mocked stub.
- No `requirements.txt`; Python deps (`opencv-python`, `ultralytics`, `casadi`) are installed ad hoc via `pip3` in `deploy/06_dependencies_build.sh`.
- No automated ROS-level tests beyond `ament_lint_auto`; correctness of MPC/EKF logic is only exercised via the `__main__` smoke blocks. (`mission_planner/tests/` is the one exception — real `unittest` coverage, see Commands.)
- `mission_planner/`'s `LLMProvider` only has one implementation, `RuleBasedLLMProvider` — no real LLM vendor/API is wired in yet (deliberate, see Architecture above, not a bug to "fix" without a product decision on which vendor/model to use). `UAV_LLM_PROVIDER` env var only accepts `"rule_based"`.
- `mission_planner/schema.py`'s reserved instruction types (`WAIT`, `RTL`, `FOLLOW_OBJECT`, `AUTONOMOUS_NAV`) parse fine but `PlanExecutor` raises `UnsupportedInstructionError` for all of them — placeholders for future phases, same spirit as `tensorrt_yolov8.py`'s stub above.
- Fixed while building the mission planner: `gcs_server_node.py`'s takeoff used to hardcode `send_takeoff(493.0)` regardless of what the reply text said ("5 metre irtifaya") — a near-certain typo. Takeoff altitude now comes from the plan's `TAKEOFF.params.altitude_m`, defaulting to `schema.DEFAULT_TAKEOFF_ALTITUDE_M` (5.0m) when the operator doesn't name one.
