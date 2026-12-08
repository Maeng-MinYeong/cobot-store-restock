cmake_minimum_required(VERSION 3.8)
project(store_robot_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(action_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Marker.msg" "msg/MarkerArray.msg" "msg/Sale.msg" "msg/SlotState.msg" "msg/StoreState.msg"
  "msg/HomeLayout.msg" "msg/HandObservation.msg"
  "srv/Look.srv" "srv/Record.srv" "srv/TeachRef.srv" "srv/Stock.srv"
  "action/RobotTask.action"
  DEPENDENCIES std_msgs geometry_msgs action_msgs builtin_interfaces)
ament_package()
