# BCrobot MID360 工作区

从 L1 部署源码 `b067bed` 派生，面向 Ubuntu 20.04 / ROS1 Noetic。用 U 盘把整个
`BCrobot_MID360_ws` 拷到 NUC 家目录，包括 `src/` 和 `vendor/`。建议拷到 NUC 的
Linux 文件系统后再编译。

## 1. 编译

在只加载 Noetic 的新终端执行。如果终端配置自动加载旧机器人工作区，
先停用该自动加载，再开新终端。

```bash
cd ~/BCrobot_MID360_ws
source /opt/ros/noetic/setup.bash
# 新环境缺依赖时执行。已装齐依赖的 NUC 可直接 catkin_make。
rosdep install --from-paths src --ignore-src -r -y
catkin_make -j2
source devel/setup.bash
```

SDK2 源码随工作区提供，由 catkin 编译并静态链接到 Livox ROS 驱动。驱动已带
ROS1 的 `package.xml`，直接用 `catkin_make`。所需系统依赖来自 Noetic/Ubuntu，
例如底盘的 `ros-noetic-serial`、驱动的 `libapr1-dev`。NUC 已装齐依赖时可以离线编译。
每个运行终端均加载 Noetic 和本工作区的 `devel/setup.bash`。

## 2. 配置网口和安装位置

- 官方示例 JSON 位于 `src/livox_ros_driver2/config/MID360_config.json`。
  示例使用 NUC 有线网口 `192.168.1.5/24`、雷达 `192.168.1.12`。把
  `MID360.host_net_info` 中四个非空 IP 改成实际 NUC 网口地址，
  把 `lidar_configs[0].ip` 改成雷达真实地址。两端同网段，端口与固件配置保持一致。
  可用 `lidar_config:=/绝对路径/你的配置.json` 加载自定义文件。
- 驱动 JSON 的 `extrinsic_parameter` 保持全零，点云保留在原生雷达坐标系。
  `src/fast_lio/config/mid360.yaml` 使用 FAST-LIO 上游的雷达至内置 IMU 外参。
- FAST-LIO 动态发布 `camera_init → body`。`camera_init` 是启动时建立的世界坐标系，`body` 是随车运动的 MID360 IMU 机体系。雷达点先通过 FAST-LIO 内部外参换到机体系。
- `src/bcrobot_bringup/config/sensor_mount.yaml` 列出整车帧名和两段 4×4 安装矩阵。
  bringup 静态发布 `body → base_footprint → my_camera_link`，其中底盘轴为 X 前、Y 左、Z 上。
  每段矩阵表示子帧在父帧中的位姿，最后一列前三项为平移（米），左上 3×3 是旋转。
  两段矩阵当前都是零平移、零旋转的占位，实车前填实测值。`frames.camera` 填将来实际接入的相机驱动根帧，驱动负责其下的内部 TF。
  `frames.world` 和 `frames.body` 要与 FAST-LIO 的实际输出一致。
- bringup 将这份配置加载到 `/bcrobot_mount`。局部地图读取所需的世界帧与底盘帧，路径跟踪读取底盘帧。

## 3. 先验收定位，再接底盘

```bash
roslaunch bcrobot_bringup mid360_drive.launch start_chassis:=false rviz:=true
```

雷达 SDK 的日志默认在 NUC 桌面的 **MID360 SDK** 终端单独显示。关闭该窗口会停止
雷达驱动，并让 `roslaunch` 一并关闭本次启动的节点。在主终端按 Ctrl+C 停止启动时，
日志窗口也会退出。通过 SSH 启动时，有已登录的 NUC 桌面也会弹出窗口。
无图形会话时，可在另一个 SSH 终端按主终端打印的路径用 `tail -f` 查看日志；
此时从主终端停止驱动。加 `lidar_log_window:=false` 可恢复在主终端直接显示 SDK 日志。

另开终端加载同一工作区，核对消息类型、频率、里程计延迟和 TF。

```bash
rostopic type /livox/lidar
rostopic hz /livox/lidar
rostopic hz /livox/imu
rostopic hz /Odometry
rostopic delay /Odometry
rosrun tf tf_echo camera_init base_footprint
```

`/livox/lidar` 应为 `livox_ros_driver2/CustomMsg`，驱动发布频率配置为 10 Hz。
RViz 显示 FAST-LIO 输出的 `/cloud_registered`。先确认静止位姿稳定，移动方向与底盘坐标一致，且 TF 持续更新。

停止上一步的 launch，再启动全套节点。整车和独立底盘入口共用 `chassis.launch` 中的 `/dev/serial/by-id/` 设备默认值，
两个入口都可以用 `port:=...` 覆盖。

```bash
roslaunch bcrobot_bringup mid360_drive.launch
```

只启动底盘串口驱动时，运行 `roslaunch bcrobot_bringup chassis.launch`。

bringup 默认启动速度转发和路径跟踪，收到有效路径即可平移，无需终端按键。
跟踪器订阅 `/local_planned_path`，每 50 ms 用最新底盘 TF 计算一次 `/target_cmd_vel`。
同时用 `/odom` 的底盘速度补偿 TF 时刻至本轮控制时刻的运动。轮速缺失或间隔过大时回退到原 TF。
可在 `path_tracker.yaml` 设置反馈话题及速度样本的最大沿用时间（默认 0.15 s），话题设为空字符串可关闭补偿。
跟踪器缓存世界系折线，每轮把外推车位投影到最近线段，从所得弧长进度采样未来参考。
MPC 使用当前底盘系的参考位置和路径切向，发布第一步平移与偏航速度。单点按定点跟踪，到终点 0.03 m 内发零。
空路径立即发零；路径超过 0.5 s 未刷新、动态 TF 过期或缺失、MPC 求解失败时发零。
预测步数和参考速度见 `src/base_controller/config/path_tracker.yaml`，默认 10 步和 0.2 m/s。
平面合速度和角速度上限见 `src/base_controller/config/base_controller.yaml`，`base_controller_node` 限幅后向底盘发布 `/cmd_vel`。
运行跟踪器需给 ROS 使用的 Python 安装 OSQP。NUC 若使用 Python 3.8，可安装 `python3 -m pip install --user osqp==0.6.7.post3`。
独立验证时关闭底盘串口。仅观察规划时传 `start_tracker:=false`。

两个测试脚本位于 `src/bcrobot_bringup/test_controler/`。需要 F/空格控制平移时，整车启动传 `keyboard_test:=true`，
再在交互终端运行 `rosrun bcrobot_bringup terminal_keys.py`。此模式初始禁止平移，
F 允许平移，空格立即发零并撤销平移许可。远程操作使用 `ssh -t nuc`。

整车 launch 随导航默认启动 `rviz_goal_relay`。每次点击 RViz **2D Nav Goal**，位置、坐标系和时戳通过
`/person/position` 发给导航。用 `rosnode kill /rviz_goal_relay` 正常关闭时，脚本在同一话题发空目标，导航立即撤销并发空路径。
RViz 测试和视觉目标分开运行。视觉目标短暂断流时继续追踪最近目标。无需 RViz 联调时可注释掉 `mid360_drive.launch` 中标记的测试节点。

手动驾驶时退出路径跟踪，另开一个交互式终端运行键盘节点。W/S 前后、A/D 左右、Q/E 旋转，
空格或 0.5 s 无新按键停车，Ctrl+C 退出。键盘发送单位方向请求，实际输出由 `base_controller_node` 按上限限幅。远程交互可用 `ssh -t nuc`。

```bash
rosrun base_controller keyboard.py
```

### 局部占用地图

`roslaunch bcrobot_bringup mid360_drive.launch` 默认随 FAST-LIO 启动局部占用地图节点和导航状态节点。
如果点云和底盘安装 TF 已由其他入口提供，也可单独运行 `roslaunch lidar_avoidance lidar_avoidance.launch`。
默认订阅 `/cloud_registered`，以点云时刻的 `base_footprint` 判断离地高度，每帧独立投影到 `camera_init`。
窗口内的栅格只要落入一个通过高度筛选的点就标为原始障碍格，随后按默认 0.25 m 半径膨胀。
`/local_occupancy_grid` 发布障碍 `100` 与未知 `-1`，窗口按整格随车移动。
`/local_planning_grid` 向导航发布 `lidar_avoidance/LocalPlanningGrid`，包含同帧 `occupancy` 和按行排列的 `float32[] distance_m`。
两层共享时戳、坐标系、分辨率及原点。距离是到最近原始障碍格心的米制距离，无障碍时全为 `+Inf`。
话题、高度、地图尺寸、分辨率和膨胀半径均在 `src/lidar_avoidance/config/lidar_avoidance.yaml` 中配置。
高度上限须按实车最高点和过网余量调整。

在 RViz 设置 Fixed Frame 为 `camera_init`，添加 Map 显示并选择 `/local_occupancy_grid`。
距离场的 PointCloud2 调试发布当前已停用。启用该调试输出时，可在 RViz 添加 PointCloud2 显示，选择 `/local_distance_map`，将 Color Transformer 设为 `Intensity`，Channel Name 设为 `intensity`。
Style 可选 `Flat Squares`，Size (m) 设为地图分辨率（默认 0.10 m）。关闭 Autocompute Intensity Bounds，并将 Min/Max Intensity 设为 0 和 3 m，可在帧间使用固定色标。

### A* 规划与导航状态

在 `/navigation` 的节点日志里查看状态变化。目标、点云、轮速、地图或定位尚未到达，
地图与定位的采集时戳相差超过 0.20 s，或底盘 TF 不可用时，均进入 `WAIT`。两路缓存时戳仍配对时，可以继续供规划使用。
导航通过 `goal_topic`
（默认 `/person/position`）接收 `geometry_msgs/PointStamped`。目标按采集时戳换到地图世界帧（默认 `camera_init`）后缓存；
该时刻的 TF 不可用时跳过本条目标。节点持续保留上一个有效目标，直到收到另一个有效目标。
导航订阅 `/cloud_registered_body`，变换到 `base_footprint` 后筛选高度 0.03–0.45 m，缓存最新一帧的底盘系 XY。点云和轮速断流后仍会使用最后一帧缓存。

导航以 20 Hz 运行，在底盘系原点使用半宽 0.15 m 的固定停车框，速度外推暂时停用。有障碍点落入框内便进入 `YIELD` 并发空路径。
每次触发后停 1.00 s，到时用当前缓存的点云重新检查。仍命中则开始下一轮停车，清开则重新规划。以上参数可在 `lidar_avoidance.yaml` 调整。
停车检查通过后，用定位时刻的底盘 TF 作为起点，执行带离障代价的八邻域 A*。
未知格允许通过，斜向移动时检查格角两侧。有路径时进入 `TRACK` 并交给跟踪器执行，A* 未返回路径时进入 `BLOCKED`。
在 RViz 添加 Path，选择 `/local_planned_path` 观察结果。让行、等待或受阻时路径清空。

## 替换范围

- Unitree SDK1 和 L1 启动配置由官方 Livox-SDK2、livox_ros_driver2 和 MID360
  启动配置替代。驱动输出 `/livox/lidar`（CustomMsg）和 `/livox/imu`（Imu）。
  SDK 补上了定宽整数类型所需的标准头文件。
- FAST-LIO 恢复 Livox 原有点处理分支，使用 CustomMsg 中逐点时间去畸变，切换到
  MID360 上游参数。定位 TF 仍是 `camera_init → body → base_footprint`。
- WHEELTEC 串口包和底盘入口沿用。路径跟踪或键盘发布 `/target_cmd_vel`，再由
  `base_controller_node` 限速并转发至 `/cmd_vel`，交给 WHEELTEC。

官方源码基线：[Livox-SDK2 v1.3.1](https://github.com/Livox-SDK/Livox-SDK2/tree/f5d9375f84efe2b15bc0a052d3e18482ed13adf4)、[livox_ros_driver2 1.2.4](https://github.com/Livox-SDK/livox_ros_driver2/tree/b6ff7d1c8b210a96b74e919823771e1e32249758)。
