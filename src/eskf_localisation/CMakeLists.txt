cmake_minimum_required(VERSION 3.8)
project(eskf_localisation)

# Use C and C++
enable_language(C)
enable_language(CXX)

# Compiler warnings
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ROS dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# C ESKF core library
add_library(eskf_core
  src/eskf_core.c
  src/eskf_math.c
)

target_include_directories(eskf_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# ROS 2 executable
add_executable(eskf_node
  src/main.cpp
  src/eskf_ros_node.cpp
)

target_include_directories(eskf_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(eskf_node
  eskf_core
)

ament_target_dependencies(eskf_node
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

# Install executable
install(TARGETS
  eskf_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install C library and headers
install(TARGETS
  eskf_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

# Install launch/config/scripts
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/compute_rmse.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
