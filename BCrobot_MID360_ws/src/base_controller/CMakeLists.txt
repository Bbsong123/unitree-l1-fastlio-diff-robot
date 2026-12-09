cmake_minimum_required(VERSION 3.0.2)
project(base_controller)

# 项目统一使用 C++14，不使用 C++17 接口。
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 此包只需要 ROS C++ 接口和 Twist 速度消息。
find_package(catkin REQUIRED COMPONENTS roscpp geometry_msgs)
catkin_package(CATKIN_DEPENDS roscpp geometry_msgs)
include_directories(${catkin_INCLUDE_DIRS})

# C++ 只编译速度转发节点，键盘和路径执行使用 Python。
add_executable(base_controller_node src/base_controller_node.cpp)
target_link_libraries(base_controller_node ${catkin_LIBRARIES})

catkin_install_python(PROGRAMS scripts/keyboard.py scripts/path_tracker.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
# 与 path_tracker.py 的 devel 转发脚本和 install 入口放在同一目录，供 Python 导入。
configure_file(scripts/mpc_controller.py
  "${CATKIN_DEVEL_PREFIX}/${CATKIN_PACKAGE_BIN_DESTINATION}/mpc_controller.py" COPYONLY)
install(FILES scripts/mpc_controller.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

# 保留基本安装规则，便于在 NUC 上使用 catkin 的运行/安装目录。
install(TARGETS base_controller_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
