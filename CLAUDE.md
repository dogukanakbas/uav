# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project overview

Autonomous UAV (drone) control stack built on ROS 2, targeting **in-house AI models for autonomous flight control** (not just off-the-shelf autopilot logic). It combines:

- A custom **NMPC (nonlinear MPC) trajectory planner** (CasADi/IPOPT, double-integrator dynamics), implemented **twice** — once in Python, once in C++ — see "Duplicated MPC solver" below.
- **YOLOv8 vision** for target detection (`ultralytics`, with a not-yet-wired TensorRT/Jetson path).
- A simple **EKF target tracker**.
- A **web-based GCS (Ground Control Station)** with a Turkish free-text chat interface that issues flight commands.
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

GCS web dashboard: started as part of the launch files above via `gcs_server_node.py` (FastAPI/uvicorn), served at `http://localhost:8000/static/index.html`.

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
- GCS control loop: `scripts/gcs_server_node.py` exposes FastAPI + two WebSockets (`/ws` telemetry+chat, `/ws/video`) to `gcs_web/` (Leaflet map hardcoded to a Zurich/JMAVSim origin, converts local NED-ish meters to lat/lon for display). `handle_chat_command()` parses **Turkish free text** ("10 metre ileri", "tara", "kalkış", "kamikaze", "takip", "in") into `uav/mission_mode` publishes + MAVROS `arming`/`takeoff`/`set_mode` service calls — this is the "NLP" layer referenced in the git history.

### 2. PX4-native swarm stack (`swarm_launch.py`)
- `scripts/mpc_python_node.py` talks directly to PX4 over **uXRCE-DDS** (`fmu/in/*`, `fmu/out/*` topics, `px4_msgs`) — no MAVROS involved. Each instance runs under a `px4_N` namespace (matches `UXRCE_DDS_NS` set per-instance in `deploy/launch_gz_harmonic_swarm.sh`) and parses its own drone ID from that namespace.
- Runs its **own internal mission state machine** (`INIT → TAKEOFF → FLY → RETURN → LAND`) independent of the GCS mode string — it does not currently consume `uav/mission_mode`/GOTO waypoints the way the MAVROS stack does.
- `swarm_launch.py` starts one shared `MicroXRCEAgent` (UDP 8888) and one shared `gcs_server_node`, then per-drone: a `ros_gz_bridge` image bridge + `webcam_yolo_node.py` + `mpc_python_node.py`, all pushed under the `px4_N` namespace.

### Shared building blocks
- **Duplicated MPC solver**: the same double-integrator NMPC (CasADi `Opti`, IPOPT, cost weights `Q`/`R_v`/`R_u`, velocity/accel/obstacle constraints) exists independently in `scripts/mpc_solver.py` (`MPCSolver`, used by the swarm Python node) and `src/mpc_solver.cpp`/`include/.../mpc_solver.hpp` (used by the unbuilt C++ node). Keep constants (`mpc_params.yaml`, `MPCSolver.__init__` defaults) in sync manually if you change tuning in one place.
- **Vision (YOLO)**: detection/tracking logic (YOLOv8n inference on COCO classes `0`/`67` — person/cell phone, EMA-smoothed pseudo-3D projection heuristic, `SCAN → KAMIKAZE` auto-escalation, annotated-frame republish) lives in one shared class, `scripts/yolo_target_tracker.py` (`YoloTargetTrackerNode`). `scripts/gazebo_yolo_node.py` and `scripts/webcam_yolo_node.py` are thin wrappers around it — they only differ in node name, image topic (`/camera/image_raw` absolute vs. namespaced `camera_raw`), and whether a local OpenCV debug window is shown. Both resolve the `yolov8n.pt` weights from `src/uav_mpc_planner/models/` via `get_package_share_directory()` (falling back to a path relative to the script itself when run outside an installed workspace) — the same pattern `gcs_server_node.py` uses for `gcs_web/`. `scripts/tensorrt_yolov8.py` is a separate TensorRT/pinhole-camera 3D estimator meant for Jetson deployment — its NMS/box-decode is a stub (`postprocess()` returns a mock centered bbox) and it is **not wired into any launch file yet**.
- **EKF tracking**: `scripts/ekf_tracker.py` (`EKFTracker`, constant-velocity 6-state KF, numpy-only) is a standalone, working, tested-via-`__main__` module. `scripts/vision_ekf_node.py` is only a placeholder ROS wrapper (logs a message, does nothing) — it is meant to combine `EKFTracker` + `TensorRTYOLOv8` but that wiring hasn't been done.
- Tuning parameters for the C++/mavros stack live in `src/uav_mpc_planner/config/mpc_params.yaml` (horizon, dt, velocity/accel limits, safety radius, cost weights) and an RViz config at `config/uav_mpc.rviz`.

## Dependencies — keep this lean

Project goal is autonomous AI flight control, not a polished UI — do not add heavy/GPU-locked or decorative dependencies without a concrete, wired-in use. Current inventory:

- **Actually installed** (`deploy/06_dependencies_build.sh`): `opencv-python`, `ultralytics`, `casadi` (pip) + ROS apt packages (`rclcpp`, `rclpy`, `geometry_msgs`, `nav_msgs`, `sensor_msgs`, `mavros_msgs`, `tf2_geometry_msgs`, `px4_msgs`, `mavros-msgs`, `cv_bridge` via `ros-humble-desktop`/`ros-humble-ros-gz`) + `fastapi`/`uvicorn` (implied by `gcs_server_node.py`, not currently in the pip install line — add it there if provisioning from scratch).
- **`tensorrt` + `pycuda`** (imported by `scripts/tensorrt_yolov8.py`): GPU/Jetson-locked, heavy to install, **not in the pip install list and not wired into any launch file** — this module can't currently run. Don't add these to the install scripts until `tensorrt_yolov8.py` is actually integrated into a node; if it stays unused much longer, consider deleting it instead of carrying dead weight.
- **Leaflet.js + Font Awesome (full CDN bundle)** (`gcs_web/index.html`): frontend-only, pulled from CDN at runtime (external network dependency). Font Awesome's full icon set is loaded for ~7 icons actually used. The Leaflet map itself renders a **fake** lat/lon (hardcoded Zurich origin, `app.js`'s `updateTelemetry()` just does meters→degrees arithmetic, not real GPS). Since the GCS UI is not the project's goal, don't invest further in this frontend stack — trim it (drop Font Awesome, drop/simplify the map) if it starts requiring real maintenance, rather than growing it.
- `mavros_msgs` and `px4_msgs` are both required by `package.xml`/`CMakeLists.txt` even though only one flight stack (MAVROS or PX4-native) is normally run at a time — inherent to supporting both stacks in one package, not itself a bug.

When adding a new dependency, ask: is it wired into an actually-launched node, and is there a lighter-weight option? Flag anything that becomes unused (like `tensorrt_yolov8.py` today) in this section instead of leaving it silently rotting.

## Known rough edges (read before assuming something works)

- `mpc_controller_node` (C++) is referenced by launch files but not built by either `CMakeLists.txt` variant.
- `vision_ekf_node.py` is an unimplemented template.
- `tensorrt_yolov8.py`'s detection postprocessing is a mocked stub.
- No `requirements.txt`; Python deps (`opencv-python`, `ultralytics`, `casadi`) are installed ad hoc via `pip3` in `deploy/06_dependencies_build.sh`.
- No automated ROS-level tests beyond `ament_lint_auto`; correctness of MPC/EKF logic is only exercised via the `__main__` smoke blocks.
