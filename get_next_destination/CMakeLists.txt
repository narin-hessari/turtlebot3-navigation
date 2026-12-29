cmake_minimum_required(VERSION 3.0.2)
project(get_next_destination)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  message_generation
  nav_msgs
  rospy
  tf
)

add_service_files(FILES GetNextDestination.srv)
generate_messages()

catkin_package(CATKIN_DEPENDS
  geometry_msgs
  message_runtime
  nav_msgs
  rospy
  tf
)

catkin_install_python(PROGRAMS
  src/control_node.py
  src/mission_node.py
  src/monitor_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)
