cmake_minimum_required(VERSION 3.0.2)
project(lite3_mission)

find_package(catkin REQUIRED COMPONENTS
  rospy actionlib actionlib_msgs move_base_msgs geometry_msgs std_msgs
  tf2_ros lite3_msgs)

catkin_package()

catkin_install_python(PROGRAMS scripts/mission_fsm.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
