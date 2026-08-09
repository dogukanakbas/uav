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

# Link CasADi manually to avoid CMake config bugs
include_directories(/usr/local/include)

# set C++ standard to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

# include directories
include_directories(
  include
)

# Fix macOS dynamic linking (dyld) by preserving RPATHs on install
set(CMAKE_BUILD_WITH_INSTALL_RPATH FALSE)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)
set(CMAKE_INSTALL_RPATH "${CMAKE_INSTALL_PREFIX}/lib;/Users/erlikhan/miniconda3/envs/ros_env/lib;/usr/local/lib/casadi")

# C++ executable
add_executable(mpc_controller_node
  src/mpc_controller_node.cpp
  src/mpc_solver.cpp
)
target_include_directories(mpc_controller_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(mpc_controller_node
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  mavros_msgs
  tf2_geometry_msgs
)
target_link_libraries(mpc_controller_node 
  /usr/local/lib/casadi/libcasadi.dylib
  /Users/erlikhan/miniconda3/envs/ros_env/lib/libpython3.11.dylib
)

# Install C++ executables
install(TARGETS
  mpc_controller_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install Python scripts
install(PROGRAMS
  scripts/mpc_python_node.py
  scripts/vision_ekf_node.py
  scripts/simulated_target_node.py
  scripts/webcam_yolo_node.py
  scripts/gcs_server_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch and config directories
install(DIRECTORY
  launch
  config
  gcs_web
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
