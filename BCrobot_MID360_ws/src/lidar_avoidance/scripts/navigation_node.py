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
from std_msgs.msg import String
from tf2_geometry_msgs import do_transform_point
import tf2_ros
import yaml


class NavigationState(Enum):
    WAIT_FOR_DATA = auto()  # 等待新鲜地图和里程计，优先于目标判断。
    WAIT_FOR_GOAL = auto()  # 两路数据已到，等待目标。
    READY = auto()          # 当前窗口内找到可通行路径。
    BLOCKED = auto()        # 无路、起点或目标越窗，下个有效周期重新搜索。


class NavigationNode:
    def __init__(self, config):
        """config 是包内 YAML 字典，含话题名、默认世界帧（字符串）及输入时效（秒）。

        创建 TF 监听器、规划地图等输入订阅、路径发布者和 ROS 定时器。
        首帧有效规划地图到达前缓存为 None。返回 None；时效无效时抛出 ValueError。
        """
        self.timeout = config['input_timeout_s']
        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError('input_timeout_s 必须为有限正数')
        # 秒。视觉目标可能先于覆盖其采集时刻的下一帧定位 TF 到达。
        wait_s = config.get('goal_tf_wait_s', 0.15)
        if not math.isfinite(wait_s) or wait_s < 0:
            raise ValueError('goal_tf_wait_s 必须为有限非负数')
        self.goal_tf_wait = rospy.Duration.from_sec(wait_s)
        self.lock = Lock()
        self.world_frame = rospy.get_param('/bcrobot_mount/frames/world', config['grid_frame'])
        self.base_frame = rospy.get_param('/bcrobot_mount/frames/base', config['height_frame'])
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.planning_grid = None
        self.odometry = None
        self.goal = None
        self.state = NavigationState.WAIT_FOR_DATA
        self.path_pub = rospy.Publisher(config['path_topic'], RosPath, queue_size=1)
        #self.publisher = rospy.Publisher(config['state_topic'], String, queue_size=1, latch=True)
        #self.publisher.publish(self.state.name)
        rospy.Subscriber(config['planning_grid_topic'], LocalPlanningGrid, self.on_planning_grid, queue_size=1)
        rospy.Subscriber(config['odometry_topic'], Odometry, self.on_odometry, queue_size=1)
        rospy.Subscriber(config['goal_topic'], PointStamped, self.on_goal, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(0.1), self.update_state)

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

    def on_odometry(self, message):
        """缓存 FAST-LIO 的 Odometry，pose 是子帧在 header 帧中的米制位姿；返回 None。"""
        with self.lock:
            self.odometry = message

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

    def is_fresh(self, message, now):
        """message 为带 header 的 ROS 消息或 None，now 为当前 rospy.Time。

        返回 bool，表示消息有非零采集时间且与 now 的差在配置秒数内；不修改缓存。
        """
        return (message is not None and not message.header.stamp.is_zero()
                and abs((now - message.header.stamp).to_sec()) <= self.timeout)

    def update_state(self, event):
        """event 为定时器传入的 rospy.TimerEvent；使用当前 ROS 时间检查输入。

        取同一批规划地图、里程计和世界系目标引用，输入就绪才按定位时刻查底盘 TF 并规划。
        当前将规划地图中的占用层交给 A*。
        发布世界系二维路径，等待或受阻时发空路径。计算期间目标被替换则丢弃本次结果。
        更新节点状态并记录切换；返回 None，不修改目标。
        """
        with self.lock:
            planning_grid, odometry, goal = self.planning_grid, self.odometry, self.goal
        grid = planning_grid[0] if planning_grid is not None else None
        now = rospy.Time.now()
        points = []
        if (not self.is_fresh(grid, now) or not self.is_fresh(odometry, now)
                or grid.header.frame_id != self.world_frame):
            state = NavigationState.WAIT_FOR_DATA
        elif goal is None:
            state = NavigationState.WAIT_FOR_GOAL
        else:
            try:
                transform = self.tf_buffer.lookup_transform(
                    self.world_frame, self.base_frame, odometry.header.stamp)
                base = transform.transform.translation
                points = plan_path(planning_grid, (base.x, base.y), (goal.point.x, goal.point.y))
                state = NavigationState.READY if points else NavigationState.BLOCKED
            except (tf2_ros.TransformException, ValueError) as error:
                rospy.logwarn_throttle(2.0, '等待有效的 A* 规划输入：%s', str(error))
                state = NavigationState.WAIT_FOR_DATA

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
