cmake_minimum_required(VERSION 3.8)
project(vector_interface)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geographic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Generate interfaces
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ChargingStatus.msg"
  "msg/Cluster.msg"
  "msg/ClusteredPointCloud.msg"
  "msg/Dock.msg"
  "msg/DockStatus.msg"
  "msg/GraphPose.msg"
  "msg/GraphEdges.msg"
  "msg/Landmarks.msg"
  "msg/Mission.msg"
  "msg/MissionInfo.msg"
  "msg/MissionFeedback.msg"
  "msg/Notification.msg"
  "msg/NotificationArray.msg"
  "msg/Plan.msg"
  "msg/PlanAction.msg"
  "msg/PoleFollow.msg"
  "msg/PoleLine.msg"
  "msg/StateRequest.msg"
  "msg/SafetyStatus.msg"
  "msg/Status.msg"
  "msg/TaskAction.msg"
  "msg/TaskRequest.msg"
  "msg/Task.msg"
  "msg/PlanFeedback.msg"
  "srv/AddTaskRequests.srv"
  "srv/FromLL.srv"
  "srv/FromLLArray.srv"
  "srv/GetInt.srv"
  "srv/RequestDocking.srv"
  "srv/RequestUndocking.srv"
  "srv/SetCameraQuality.srv"
  "srv/SetDatum.srv"
  "srv/ToLL.srv"
  "srv/SetInt.srv"
  "srv/SetLandmarks.srv"
  "action/GetTask.action"
  "action/FollowPlan.action"
  "action/Hitch.action"
  "action/MowerSpeed.action"
  "action/SafetyRestore.action"
  DEPENDENCIES
    diagnostic_msgs
    geographic_msgs
    geometry_msgs
    nav_msgs
    nav2_msgs
    sensor_msgs
    std_msgs
    builtin_interfaces
)

# Export dependencies
ament_export_dependencies(ament_cmake diagnostic_msgs geometry_msgs sensor_msgs geographic_msgs builtin_interfaces rosidl_default_runtime)

# Package declaration
ament_package()
