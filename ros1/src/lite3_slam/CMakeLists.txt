cmake_minimum_required(VERSION 3.0.2)
project(lite3_slam)
find_package(catkin REQUIRED)
catkin_package()
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(PROGRAMS script/run_mapping.sh script/run_localization.sh script/run_peripherals.sh script/save_map.sh
        DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
