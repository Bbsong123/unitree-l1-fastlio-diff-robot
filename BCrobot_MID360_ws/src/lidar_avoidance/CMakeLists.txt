cmake_minimum_required(VERSION 3.0.2)
project(lidar_avoidance)

find_package(catkin REQUIRED COMPONENTS message_generation nav_msgs)
catkin_python_setup()
add_message_files(FILES LocalPlanningGrid.msg)
generate_messages(DEPENDENCIES nav_msgs)
catkin_package(CATKIN_DEPENDS message_runtime nav_msgs)

catkin_install_python(PROGRAMS scripts/occupancy_grid_node.py scripts/navigation_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY config launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
