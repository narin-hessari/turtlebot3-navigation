cmake_minimum_required(VERSION 3.0.2)
project(path_following)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  nav_msgs
  rospy
  tf
)

catkin_package(CATKIN_DEPENDS
  geometry_msgs
  nav_msgs
  rospy
  tf
)

catkin_install_python(PROGRAMS
  src/monitor.py
  src/rectangle.py
  src/spin.py
  src/star.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)
