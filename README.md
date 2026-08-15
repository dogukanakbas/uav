# uav — Autonomous UAV Control Stack

ROS 2 (Humble) based autonomous drone control project: a custom NMPC trajectory planner (CasADi/IPOPT), YOLOv8-based vision target detection, an EKF tracker, and a web GCS (Ground Control Station) with a Turkish natural-language chat interface — simulated on PX4 SITL + Gazebo, including a 4-drone swarm setup.

> For a detailed architecture breakdown, build/run commands, and known rough edges, see [CLAUDE.md](CLAUDE.md). For current status and next steps, see [ROADMAP.md](ROADMAP.md).

## Repository layout

```
.
├── CLAUDE.md                 # Full architecture & command reference (start here)
├── deploy/                   # Ubuntu server provisioning + simulation-launcher scripts
│   ├── 01_gui_xrdp_setup.sh
│   ├── 02_ros2_humble_setup.sh
│   ├── 03_gazebo_harmonic_setup.sh
│   ├── 04_px4_autopilot_setup.sh
│   ├── 05_bridges_setup.sh
│   ├── 06_dependencies_build.sh
│   ├── launch_gazebo_classic_swarm.sh
│   └── launch_gz_harmonic_swarm.sh
└── src/
    └── uav_mpc_planner/       # The one ROS 2 (ament_cmake) package
        ├── config/            # mpc_params.yaml, RViz config
        ├── gcs_web/           # Web GCS frontend (served by gcs_server_node.py)
        ├── include/ src/      # C++ MPC controller + solver (currently unbuilt, see CLAUDE.md)
        ├── launch/            # ros2 launch files
        ├── models/            # YOLOv8 weights (yolov8n.pt)
        └── scripts/           # ROS 2 Python nodes (MPC, vision, EKF, GCS server)
```

## Quickstart

Run the provisioning scripts in order on a fresh Ubuntu server (they assume the repo is cloned to `/root/ros2_ws`):

```bash
sudo bash deploy/01_gui_xrdp_setup.sh
sudo bash deploy/02_ros2_humble_setup.sh
sudo bash deploy/03_gazebo_harmonic_setup.sh
sudo bash deploy/04_px4_autopilot_setup.sh
sudo bash deploy/05_bridges_setup.sh
sudo bash deploy/06_dependencies_build.sh
```

Then build and run — see [CLAUDE.md](CLAUDE.md) for the full command list (single-drone vs. swarm stacks, GCS dashboard, etc.).

## Status

Early-stage integration work. Several nodes are stubs or duplicated logic (`vision_ekf_node.py`, `tensorrt_yolov8.py`, the C++ `mpc_controller_node`) — see the "Known rough edges" section in [CLAUDE.md](CLAUDE.md) before building on top of them.
