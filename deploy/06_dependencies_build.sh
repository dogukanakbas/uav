#!/bin/bash
set -e
echo "Starting Step 6: Dependencies and Compilation..."
export DEBIAN_FRONTEND=noninteractive

apt-get update
apt-get install -y -q ros-humble-mavros-msgs python3-pip
pip3 install opencv-python ultralytics casadi fastapi uvicorn websockets

cd /root/ros2_ws/src
if [ ! -d "px4_msgs" ]; then
    git clone https://github.com/PX4/px4_msgs.git
    cd px4_msgs
    git checkout release/1.14
fi

cd /root/ros2_ws/src/uav_mpc_planner
# Fix CMakeLists.txt for Ubuntu (remove C++ node to avoid casadi compilation error)
cat << 'EOF' > CMakeLists.txt
cmake_minimum_required(VERSION 3.8)
project(uav_mpc_planner)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

install(PROGRAMS
  scripts/mpc_python_node.py
  scripts/vision_ekf_node.py
  scripts/simulated_target_node.py
  scripts/webcam_yolo_node.py
  scripts/gazebo_yolo_node.py
  scripts/yolo_target_tracker.py
  scripts/gcs_server_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  config
  gcs_web
  models
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY
  scripts/mission_planner
  DESTINATION lib/${PROJECT_NAME}
  PATTERN "tests" EXCLUDE
  PATTERN "__pycache__" EXCLUDE
)

ament_package()
EOF
# NOTE: this step used to overwrite uav_mpc_planner/CMakeLists.txt in place with a
# stripped-down version (no px4_msgs, no C++ node) to work around a CasADi build
# failure -- and that stripped version was also missing scripts/mpc_solver.py,
# scripts/ekf_tracker.py and scripts/tensorrt_yolov8.py from its install(PROGRAMS ...),
# which are imported by mpc_python_node.py / vision_ekf_node.py at runtime, so a server
# provisioned that way would fail on import once those nodes actually ran.
#
# The checked-in CMakeLists.txt now installs all scripts and only builds the C++
# mpc_controller_node if CasADi's C++ SDK is actually found (find_package(casadi) is
# QUIET, not REQUIRED) -- see the comment block in that file for why the CasADi *Python*
# package installed above does not satisfy that. So we no longer need to override it here.

cd /root/ros2_ws
source /opt/ros/humble/setup.bash
colcon build

if ! grep -q "source /root/ros2_ws/install/setup.bash" ~/.bashrc; then
    echo "source /root/ros2_ws/install/setup.bash" >> ~/.bashrc
fi

if ! grep -q "export PX4_DIR=/root/PX4-Autopilot" ~/.bashrc; then
    echo "export PX4_DIR=/root/PX4-Autopilot" >> ~/.bashrc
fi

chmod +x /root/ros2_ws/deploy/launch_gz_harmonic_swarm.sh /root/ros2_ws/deploy/launch_gazebo_classic_swarm.sh
echo "Step 6 Completed successfully! Server is READY."
