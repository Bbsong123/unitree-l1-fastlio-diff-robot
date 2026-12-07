#!/usr/bin/env python3
"""接收导航输入，统一管理规划前的任务状态。"""

from enum import Enum, auto
import math
from pathlib import Path
from threading import Lock

from geometry_msgs.msg import PointStamped, PoseStamped
from lidar_avoidance.msg import LocalPlanningGrid
from lidar_avoidance.path_planner import plan_path
from nav_msgs.msg import Odometry, Path as RosPath
import numpy as np
import rospkg
import rospy
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from tf.transformations import quaternion_matrix
from tf2_geometry_msgs import do_transform_point
import tf2_ros
import yaml


class NavigationState(Enum):
    WAIT = auto()     # 目标、规划地图、机体系点云、里程计或 TF 尚未就绪。
    TRACK = auto()    # 已找到 A* 路径，可交给跟踪器执行。
    BLOCKED = auto()  # 输入就绪但 A* 未返回路径，下个周期重试。
    YIELD = auto()    # 停车缓冲区命中，停满配置时长后重新检查。


class NavigationNode:
    def __init__(self, config):
        """config 是包内 YAML 字典，含话题名、默认世界帧及地图与定位的最大时戳差（秒）。

        yield_half_width_m 是固定停车区半宽（米），yield_hold_s 为最短停车时间（秒）。
        yield_lookahead_s 来自同一 YAML，留给恢复轮速外推时使用（秒）。
        创建 TF 监听器、规划地图、机体系点云及轮速等订阅、路径发布者和 20 Hz ROS 定时器。
        规划地图和点云缓存初始为 None，初始状态为 WAIT。
        返回 None；时间参数无效时抛出 ValueError。
        """
        self.max_map_odom_skew = config['input_timeout_s']
        if not math.isfinite(self.max_map_odom_skew) or self.max_map_odom_skew <= 0:
            raise ValueError('地图与定位的最大时戳差必须为有限正数')
        # 秒。视觉目标可能先于覆盖其采集时刻的下一帧定位 TF 到达。
        wait_s = config.get('goal_tf_wait_s', 0.15)
        if not math.isfinite(wait_s) or wait_s < 0:
            raise ValueError('goal_tf_wait_s 必须为有限非负数')
        self.goal_tf_wait = rospy.Duration.from_sec(wait_s)
        self.yield_half_width = config['yield_half_width_m']
        self.yield_lookahead = config['yield_lookahead_s']
        self.yield_hold = config['yield_hold_s']
        self.lock = Lock()
        self.world_frame = rospy.get_param('/bcrobot_mount/frames/world', config['grid_frame'])
        self.base_frame = rospy.get_param('/bcrobot_mount/frames/base', config['height_frame'])
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.planning_grid = None
        self.body_cloud = None
        self.odometry = None
        self.wheel_odometry = None
        self.goal = None
        self.state = NavigationState.WAIT
        self.yield_since = None
        self.path_pub = rospy.Publisher(config['path_topic'], RosPath, queue_size=1)
        #self.publisher = rospy.Publisher(config['state_topic'], String, queue_size=1, latch=True)
        #self.publisher.publish(self.state.name)
        rospy.Subscriber(config['planning_grid_topic'], LocalPlanningGrid, self.on_planning_grid, queue_size=1)
        rospy.Subscriber('/cloud_registered_body', PointCloud2, self.on_body_cloud,
                         queue_size=1, buff_size=2**24)
        rospy.Subscriber(config['odometry_topic'], Odometry, self.on_odometry, queue_size=1)
        rospy.Subscriber(config['wheel_odometry_topic'], Odometry, self.on_wheel_odometry, queue_size=1)
        rospy.Subscriber(config['goal_topic'], PointStamped, self.on_goal, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(0.05), self.update_state)

    def on_planning_grid(self, message):
        """缓存地图节点发布的同帧 LocalPlanningGrid，返回 None。

        message.occupancy 提供采集时戳、世界帧、窗口左下角的米制原点和占用值。
        message.distance_m 是按 row * width + column 排列的 float32 米制距离，
        无障碍时为 +Inf。恢复为 (height, width) 的 NumPy 数组，按 [行, 列] 索引，
        与占用图一起写入缓存。任一层长度与地图尺寸不符时保留上一次有效缓存，不发布消息。
        """
        grid = message.occupancy
        height, width = grid.info.height, grid.info.width
        if len(grid.data) != height * width or len(message.distance_m) != height * width:
            rospy.logwarn_throttle(2.0, '忽略规划地图，占用图或距离数组长度与地图尺寸不符。')
            return
        distance_map = np.asarray(message.distance_m, dtype=np.float32).reshape(height, width)
        with self.lock:
            self.planning_grid = (grid, distance_map)

    def on_body_cloud(self, cloud):
        """接收 FAST-LIO 的 PointCloud2，缓存底盘坐标系中的近障点，返回 None。

        cloud 来自 /cloud_registered_body，header 提供采集时戳及源帧，XYZ 为米制坐标。
        先转换到 base_footprint，再保留高度 0.03 到 0.45 m 的点。缓存 (N, 2)
        NumPy 数组，每行是底盘系 (前向 x, 左向 y)，单位为米，允许 N 为 0。
        缺 TF 时跳过该帧并记录告警，不刷新上一帧缓存；不发布消息。
        """
        stamp = cloud.header.stamp
        try:
            transform = self.tf_buffer.lookup_transform(self.base_frame, cloud.header.frame_id, stamp).transform
        except tf2_ros.TransformException as error:
            rospy.logwarn_throttle(2.0, '跳过该帧机体系点云，缺少底盘 TF：%s', str(error))
            return

        points = np.asarray(list(point_cloud2.read_points(cloud, field_names=('x', 'y', 'z'), skip_nans=True)),
                            dtype=np.float64).reshape(-1, 3)
        points = points[np.isfinite(points).all(axis=1)]
        q = transform.rotation
        rotation = quaternion_matrix((q.x, q.y, q.z, q.w))[:3, :3]
        offset = transform.translation
        points = points @ rotation.T + (offset.x, offset.y, offset.z)
        z = points[:, 2]
        xy = points[(0.03 <= z) & (z <= 0.45), :2]
        with self.lock:
            self.body_cloud = xy

    def on_odometry(self, message):
        """缓存 FAST-LIO 的 Odometry，pose 是子帧在 header 帧中的米制位姿；返回 None。"""
        with self.lock:
            self.odometry = message

    def on_wheel_odometry(self, message):
        """缓存 WHEELTEC 的 Odometry，返回 None，不发布消息。

        message 来自 wheel_odometry_topic，header.stamp 为采样时戳，twist.twist.linear
        的 x、y 为 child_frame_id 底盘系前向、左向速度（m/s）。只缓存底盘系消息。
        """
        if message.child_frame_id == self.base_frame:
            with self.lock:
                self.wheel_odometry = message

    def on_goal(self, message):
        """message 来自 goal_topic，类型为 PointStamped，point 的 XYZ 为 header.frame_id 中的米制坐标。

        默认构造的空 PointStamped 表示显式撤销，清除目标并立即发布空的世界系 Path。
        正常目标按采集时刻换到世界帧，缓存米制 XYZ 和原时戳，直到新目标或撤销到来；
        零时戳按 TF 约定取最新变换。
        锁外最多等 goal_tf_wait 秒；输入无效、超时缺 TF 或结果非有限时保留原目标。返回 None。
        """
        point = message.point
        if (not message.header.frame_id and message.header.stamp.is_zero()
                and point.x == point.y == point.z == 0.0):
            with self.lock:
                self.goal = None
                # 与规划发布共用锁，阻止正在计算的旧目标重新发出路径。
                path = RosPath()
                path.header.frame_id = self.world_frame
                path.header.stamp = rospy.Time.now()
                self.path_pub.publish(path)
            return
        if not message.header.frame_id or not all(map(math.isfinite, (point.x, point.y, point.z))):
            return
        goal = message
        if message.header.frame_id != self.world_frame:
            try:
                transform = self.tf_buffer.lookup_transform(
                    self.world_frame, message.header.frame_id, message.header.stamp, self.goal_tf_wait)
            except tf2_ros.TransformException as error:
                rospy.logwarn_throttle(2.0, '跳过目标点，采集时刻的 TF 不可用：%s', str(error))
                return
            # 缓存中保留目标消息原始时戳。
            point = do_transform_point(message, transform).point
            if not all(map(math.isfinite, (point.x, point.y, point.z))):
                return
            goal = PointStamped(point=point)
            goal.header.frame_id = self.world_frame
            goal.header.stamp = message.header.stamp
        with self.lock:
            self.goal = goal

    def stop_buffer_hit(self, body_cloud, velocity_xy):
        """检查底盘系停车框内是否有障碍点。

        body_cloud 是 on_body_cloud 缓存的 (N, 2) 数组，每行为底盘系 (前向 x, 左向 y)，
        单位为米。velocity_xy 是 /odom 给出的底盘系 (vx, vy) 二元组，单位为 m/s。
        当前暂停速度外推，velocity_xy 留给恢复外推时使用。
        返回 bool，表示以底盘为原点的固定矩形内是否有点。空点集返回 False，
        只读输入，不发布消息。
        """
        dx = dy = 0.0
        # 暂停速度外推，恢复时启用下面两行。
        # vx, vy = velocity_xy
        # dx, dy = vx * self.yield_lookahead, vy * self.yield_lookahead
        half_width = self.yield_half_width
        x, y = body_cloud.T
        inside_x = (min(0.0, dx) - half_width <= x) & (x <= max(0.0, dx) + half_width)
        inside_y = (min(0.0, dy) - half_width <= y) & (y <= max(0.0, dy) + half_width)
        return bool((inside_x & inside_y).any())

    def update_state(self, event):
        """event 为定时器传入的 rospy.TimerEvent；使用 ROS 时间计停车时长。

        取同一批规划地图、底盘系点云、定位、底盘轮速及世界系目标。点云与轮速使用最新
        缓存，尚未收到时等待。地图和定位的采集时戳差（秒）须在配置上限内。停车框命中后进入 YIELD，
        停满配置时长再检查当前点云和轮速；再次命中开启新一轮计时，否则执行 A*。
        输入未就绪时等待，有路径为 TRACK，A* 无路径为 BLOCKED。
        发布世界系二维路径，YIELD、WAIT 或 BLOCKED 时发空路径。目标被替换时丢弃本次路径。
        更新节点状态并记录切换；返回 None，不修改目标。
        """
        with self.lock:
            planning_grid, odometry, goal = self.planning_grid, self.odometry, self.goal
            body_cloud, wheel_odometry = self.body_cloud, self.wheel_odometry
        grid = planning_grid[0] if planning_grid is not None else None
        now = rospy.Time.now()
        points = []
        holding = self.yield_since is not None and (now - self.yield_since).to_sec() < self.yield_hold
        state = NavigationState.WAIT
        if holding:
            state = NavigationState.YIELD
        elif (goal is not None and body_cloud is not None and wheel_odometry is not None
              and grid is not None and odometry is not None and grid.header.frame_id == self.world_frame
              and abs((grid.header.stamp - odometry.header.stamp).to_sec()) <= self.max_map_odom_skew):
            velocity = wheel_odometry.twist.twist.linear
            if self.stop_buffer_hit(body_cloud, (velocity.x, velocity.y)):
                self.yield_since = now
                state = NavigationState.YIELD
            else:
                self.yield_since = None
                try:
                    transform = self.tf_buffer.lookup_transform(
                        self.world_frame, self.base_frame, odometry.header.stamp)
                    base = transform.transform.translation
                    points = plan_path(planning_grid, (base.x, base.y), (goal.point.x, goal.point.y))
                    state = NavigationState.TRACK if points else NavigationState.BLOCKED
                except (tf2_ros.TransformException, ValueError) as error:
                    rospy.logwarn_throttle(2.0, '等待有效的 A* 规划输入：%s', str(error))

        path = RosPath()
        path.header.frame_id = self.world_frame
        path.header.stamp = now
        for x, y in points:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        with self.lock:
            if self.goal is not goal:
                return
            self.path_pub.publish(path)
            if state != self.state:
                rospy.loginfo('导航状态 %s → %s', self.state.name, state.name)
                self.state = state
                #self.publisher.publish(state.name)


def main():
    """无参数；读取包内 YAML 并进入 ROS 回调循环，节点关闭后返回 None。"""
    rospy.init_node('navigation')
    path = Path(rospkg.RosPack().get_path('lidar_avoidance')) / 'config' / 'lidar_avoidance.yaml'
    with path.open(encoding='utf-8') as stream:
        node = NavigationNode(yaml.safe_load(stream))
    rospy.spin()


if __name__ == '__main__':
    main()
