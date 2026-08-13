cmake_minimum_required(VERSION 3.8)
project(uav_mpc_planner)

# Strict warnings removed to prevent CasADi header flood

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(px4_msgs REQUIRED)

# No C++ executable needed, we are using Python nodes

# Install Python scripts
install(PROGRAMS
  scripts/mpc_python_node.py
  scripts/vision_ekf_node.py
  scripts/simulated_target_node.py
  scripts/webcam_yolo_node.py
  scripts/gazebo_yolo_node.py
  scripts/yolo_target_tracker.py
  scripts/gcs_server_node.py
  scripts/mpc_solver.py
  scripts/ekf_tracker.py
  scripts/tensorrt_yolov8.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch, config and model resource directories
install(DIRECTORY
  launch
  config
  gcs_web
  models
  DESTINATION share/${PROJECT_NAME}
)

# Install the mission_planner subpackage next to the flat-installed scripts above, so
# `from mission_planner.schema import ...` in gcs_server_node.py resolves the same way
# `from mpc_solver import MPCSolver` already does today (Python puts an installed
# script's own directory on sys.path[0]). Tests are dev-time only, run against the
# source tree -- excluded from the installed runtime artifact.
install(DIRECTORY
  scripts/mission_planner
  DESTINATION lib/${PROJECT_NAME}
  PATTERN "tests" EXCLUDE
  PATTERN "__pycache__" EXCLUDE
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
