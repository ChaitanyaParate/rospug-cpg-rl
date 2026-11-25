cmake_minimum_required(VERSION 3.0.2)
project(pug_bringup)

## Find catkin and runtime dependencies
find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  sensor_msgs
  geometry_msgs
)

catkin_package(
  CATKIN_DEPENDS rospy std_msgs sensor_msgs geometry_msgs
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

## Install Python executable nodes
catkin_install_python(PROGRAMS
  scripts/pug_rl_node.py
  scripts/pug_highlevel_controller.py
  scripts/pug_wifi_bridge_robot.py
  scripts/visualize_gaits.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

## Install config and launch directories
install(DIRECTORY config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

## Install exported models and artifacts
install(DIRECTORY
  scripts/exported
  scripts/exported_high_level_control
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/scripts
)
