# BCrobot MID360 三轮全向移动机器人

基于 **ROS1 Noetic**、**Livox MID360 激光雷达**、**FAST-LIO** 与 **WHEELTEC 三轮全向底盘** 的实验机器人工作空间（Ubuntu 20.04 / C++14）。

主线代码位于 [`BCrobot_MID360_ws/`](BCrobot_MID360_ws/README.md)，包含 MID360 驱动接入、实时 3D 激光惯导定位、单帧局部占用地图与 A* 规划、轮速外推路径跟踪以及末端统一速度限幅控制。仓库中同时附带早期 `L1` 与 `L2` 雷达适配目录作为边缘参考。

---

## 仓库结构

```text
全向轮/
├── BCrobot_MID360_ws/              # 主工程：MID360 + FAST-LIO + 避障规划 + 路径跟踪 + 底盘控制
├── unitree-l1-fastlio-diff-robot/  # 边缘补充：早期 Unitree L1 串口雷达适配版
├── unitree-l2-fastlio-omni-robot/  # 边缘补充：早期 Unitree L2 UDP 雷达适配版（未实机验证）
├── LICENSE                         # MIT 许可证
└── README.md
```

---

## MID360 主工程数据流

```text
Livox MID360
  └─ livox_ros_driver2 ──▶ /livox/lidar (CustomMsg), /livox/imu (Imu)
       └─ fast_lio ──▶ /Odometry, /cloud_registered, TF (camera_init → body)
            ├─ bcrobot_bringup/mount_tf.py ──▶ 静态 TF (body → base_footprint → l515_link)
            └─ lidar_avoidance
                 ├─ occupancy_grid_node.py ──▶ /local_occupancy_grid (0.03~0.45 m 障碍投影)
                 └─ navigation_node.py (/Odometry + 占用图 + 目标 /person/position)
                      └─▶ /local_planned_path (世界系 A* 路径，受阻/等待发空)
                           └─ base_controller/path_tracker.py (20 Hz，结合 /odom 轮速外推)
                                └─▶ /target_cmd_vel (单位方向平移 + 偏航误差)
                                     └─ base_controller_node (C++14 统一限速 + 0.5 s 超时发零)
                                          └─▶ /cmd_vel ──▶ turn_on_wheeltec_robot ──▶ 串口底盘
```

- **统一末端限幅**：`path_tracker.py` 与 `keyboard.py` 不在上层设置速度上限；所有运动速度上限与断流发零统一由 [`base_controller.yaml`](BCrobot_MID360_ws/src/base_controller/config/base_controller.yaml)（当前默认 `1.0 m/s`、`0.8 rad/s`、`0.5 s`）在 `base_controller_node` 执行。
- **坐标系约定**：世界坐标为 `camera_init`，底盘坐标 `base_footprint` 采用 `X 前、Y 左、Z 上`、`wz` 逆时针为正；安装外参和帧名集中配置在 [`sensor_mount.yaml`](BCrobot_MID360_ws/src/bcrobot_bringup/config/sensor_mount.yaml)。

---

## 快速开始（NUC / Ubuntu 20.04 + ROS Noetic）

部署时将 `BCrobot_MID360_ws/` 目录独立复制到工控机（例如 `~/BCrobot_MID360_ws`），不要在同一终端混用其他版本工作空间：

```bash
cd ~/BCrobot_MID360_ws
source /opt/ros/noetic/setup.bash
rosdep install --from-paths src --ignore-src -r -y   # 首次新环境安装缺失依赖
catkin_make -j2
source devel/setup.bash
```

使用前先核对：
1. [`MID360_config.json`](BCrobot_MID360_ws/src/livox_ros_driver2/config/MID360_config.json)：NUC 网卡 IP 与 MID360 雷达 IP。
2. [`sensor_mount.yaml`](BCrobot_MID360_ws/src/bcrobot_bringup/config/sensor_mount.yaml)：实际车体安装矩阵。

常用启动命令（详细说明与参数见 [BCrobot_MID360_ws/README.md](BCrobot_MID360_ws/README.md)）：

```bash
# 1. 仅启动定位与可视化（不启底盘）
roslaunch bcrobot_bringup mid360_drive.launch start_chassis:=false rviz:=true

# 2. 启动全套系统（雷达 + FAST-LIO + 局部避障 + 路径跟踪 + 底盘）
roslaunch bcrobot_bringup mid360_drive.launch

# 3. 仅启动底盘串口驱动
roslaunch bcrobot_bringup chassis.launch

# 4. 联调辅助工具（按需在新终端单独启动）
rosrun bcrobot_bringup rviz_goal_relay.py   # 将 RViz 2D Nav Goal 转发为 /person/position
rosrun base_controller keyboard.py          # 手动键盘全速遥控（需关闭自动路径跟踪）
```

---

## 其他雷达版本（边缘补充）

以下两个目录保留早期 Unitree 雷达版本的独立工作空间，仅作备份与对照参考；NUC 部署时需单独复制、单独编译与 `source`：

- [Unitree L1 版本](unitree-l1-fastlio-diff-robot/README.md)：早期 L1 串口雷达 + FAST-LIO + `robot_nav` 联调工作空间。
- [Unitree L2 版本](unitree-l2-fastlio-omni-robot/README.md)：由 L1 派生的 L2 SDK2 UDP + FAST-LIO 适配版本（尚未实机验证）。
