cmake_minimum_required(VERSION 3.0.2)
project(bcrobot_bringup)
find_package(catkin REQUIRED)
catkin_package()
catkin_install_python(PROGRAMS scripts/mount_tf.py
  test_controler/terminal_keys.py test_controler/rviz_goal_relay.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(PROGRAMS scripts/lidar_log_terminal.sh DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/scripts)
