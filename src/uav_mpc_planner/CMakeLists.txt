cmake_minimum_required(VERSION 3.8)
project(uav_mpc_planner)

# Strict warnings removed to prevent CasADi header flood

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# mpc_controller_node (C++) -- optional build
#
# CasADi's C++ SDK (headers + shared lib + CMake config) is a SEPARATE install from the
# Python `casadi` package that `pip3 install casadi` gives you elsewhere in this repo.
# The pip wheel only ships Python bindings; it does NOT register a `find_package(casadi)`
# CMake config. That mismatch is almost certainly why this node has never actually been
# built ("CasADi compilation error" in deploy/06_dependencies_build.sh's history) even
# though it's referenced by uav_mpc_launch.py / mpc_planner.launch.py.
#
# This is intentionally *optional* (QUIET, not REQUIRED): if CasADi's C++ SDK isn't
# installed, we skip this target with a warning and the rest of the package (every
# Python node) still configures and installs normally. To actually build this node,
# install CasADi's C++ library from source (or any package providing CasadiConfig.cmake)
# so that find_package(casadi) succeeds.
find_package(casadi QUIET)

if(casadi_FOUND)
  add_executable(mpc_controller_node
    src/mpc_controller_node.cpp
    src/mpc_solver.cpp
  )
  target_include_directories(mpc_controller_node PRIVATE
    include
  )
  ament_target_dependencies(mpc_controller_node
    rclcpp
    std_msgs
    geometry_msgs
    nav_msgs
    mavros_msgs
  )
  if(TARGET casadi)
    target_link_libraries(mpc_controller_node casadi)
  else()
    # Older CasADi CMake modules export variables instead of an imported target.
    target_include_directories(mpc_controller_node PRIVATE ${CASADI_INCLUDE_DIR})
    target_link_libraries(mpc_controller_node ${CASADI_LIBRARIES})
  endif()

  install(TARGETS mpc_controller_node
    DESTINATION lib/${PROJECT_NAME}
  )
else()
  message(WARNING
    "casadi C++ SDK not found (find_package(casadi) came back empty) -- skipping the "
    "mpc_controller_node C++ target. The Python MPC path (scripts/mpc_python_node.py) is "
    "unaffected. Install CasADi's C++ library/CMake config to build the C++ controller."
  )
endif()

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
