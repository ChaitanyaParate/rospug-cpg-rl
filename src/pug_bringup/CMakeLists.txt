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

## Install Python executable node
catkin_install_python(PROGRAMS
  scripts/pug_rl_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

## Install launch directories
install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

## Install exported models and artifacts
install(DIRECTORY scripts/exported
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/scripts
)
