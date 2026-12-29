cmake_minimum_required(VERSION 3.0.2)
project(wall_following)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  nav_msgs
  rospy
  sensor_msgs
)

catkin_package(CATKIN_DEPENDS
  geometry_msgs
  nav_msgs
  rospy
  sensor_msgs
)

catkin_install_python(PROGRAMS
  src/monitor.py
  src/wall_follower.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)
