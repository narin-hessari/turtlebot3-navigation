cmake_minimum_required(VERSION 3.0.2)
project(vfh_navigation)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  nav_msgs
  rospy
  sensor_msgs
  tf
)

catkin_package(CATKIN_DEPENDS
  geometry_msgs
  nav_msgs
  rospy
  sensor_msgs
  tf
)

catkin_install_python(PROGRAMS
  src/vfh.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)
