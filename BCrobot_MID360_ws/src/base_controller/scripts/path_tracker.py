#!/usr/bin/env python3
"""缓存路径和轮速，提供定时路径跟踪入口。"""

import math
from collections import deque

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
import rospy
import tf2_ros
from mpc_controller import MPCController


class PathLine:
    """在原始 Path 的坐标系内按米查询二维折线。"""

    def __init__(self, path):
        self.frame_id = path.header.frame_id
        self.original_path = path
        self.getlength()

    def getlength(self):
        """计算每个原始路径点的累计弧长和路径总长。"""
        poses = self.original_path.poses
        self.sections = [0.0] if poses else []
        for left_pose, right_pose in zip(poses, poses[1:]):
            left = left_pose.pose.position
            right = right_pose.pose.position
            segment_length = math.hypot(right.x - left.x, right.y - left.y)
            self.sections.append(self.sections[-1] + segment_length)
        self.line_length = self.sections[-1] if self.sections else 0.0

    def GetSample(self, s_m):
        """返回沿线第 s_m 米的 [x, y, yaw]，超出范围时取端点。

        拐点取进入该点的方向。空路径返回 []，零长路径的 yaw 为 None。
        """
        poses = self.original_path.poses
        if not poses:
            return []
        if self.line_length == 0.0:
            point = poses[0].pose.position
            return [point.x, point.y, None]

        s_m = min(max(s_m, 0.0), self.line_length)
        for i in range(1, len(self.sections)):
            start_s, end_s = self.sections[i - 1], self.sections[i]
            if start_s < end_s and start_s <= s_m <= end_s:
                left = poses[i - 1].pose.position
                right = poses[i].pose.position
                dx, dy = right.x - left.x, right.y - left.y
                ratio = (s_m - start_s) / (end_s - start_s)
                return [left.x + ratio * dx, left.y + ratio * dy, math.atan2(dy, dx)]
        return []

    def project(self, x, y):
        """x、y 为底盘中心在路径帧中的浮点坐标，单位米，来自当前外推车位。

        返回距车最近的折线点的累计弧长（浮点数，米），从首点沿 poses 顺序计量。
        距离相同取最前面的线段，空路径或零长路径返回 0.0，不修改路径。
        """
        best_distance_sq = math.inf
        best_s = 0.0
        poses = self.original_path.poses
        for i, (left_pose, right_pose) in enumerate(zip(poses, poses[1:]), 1):
            start_s, end_s = self.sections[i - 1], self.sections[i]
            if start_s == end_s:
                continue
            left = left_pose.pose.position
            right = right_pose.pose.position
            dx, dy = right.x - left.x, right.y - left.y
            offset_x, offset_y = x - left.x, y - left.y
            # 先投影到直线，再把比例截到线段内部。
            ratio = (offset_x * dx + offset_y * dy) / (dx * dx + dy * dy)
            ratio = min(max(ratio, 0.0), 1.0)
            distance_sq = (offset_x - ratio * dx)**2 + (offset_y - ratio * dy)**2
            if distance_sq < best_distance_sq:
                best_distance_sq = distance_sq
                best_s = start_s + ratio * (end_s - start_s)
        return best_s


class Tracker:
    def __init__(self):
        """无显式参数，按定时器周期跟踪 Path。

        读取参数并创建 MPC、TF 监听、订阅和速度发布者。
        可订阅底盘轮速并缓存短时历史。返回 None，控制参数不合法时抛出 ValueError。
        """
        self.base = rospy.get_param('/bcrobot_mount/frames/base', 'base_footprint')
        self.tolerance = float(rospy.get_param('~goal_tolerance', 0.03))
        self.max_age = float(rospy.get_param('~max_age_s', 0.5))
        self.odom_max_age = float(rospy.get_param('~odom_max_age_s', 0.15))
        rate = float(rospy.get_param('~control_rate_hz', 20))
        self.reference_speed = float(rospy.get_param('~reference_speed_mps', 0.2))
        horizon_steps = int(rospy.get_param('~horizon_steps', 10))
        # 预测与末端转发共用限值，单独启动跟踪器时使用仓库默认值。
        max_linear = float(rospy.get_param('base_controller_node/max_linear_speed', 1.0))
        max_angular = float(rospy.get_param('base_controller_node/max_angular_speed', 0.8))
        if not all(math.isfinite(v) and v > 0 for v in (
                self.tolerance, self.max_age, self.odom_max_age, rate,
                self.reference_speed, horizon_steps, max_linear, max_angular)):
            raise ValueError('无效的路径跟踪参数')
        self.mpc = MPCController(1.0 / rate, horizon_steps, max_linear, max_angular)
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer)
        self.odom_samples = deque(maxlen=128)
        self.path_line = None
        self.closed = False
        self.progress_s = 0.0
        self.pub = rospy.Publisher(rospy.get_param('~command_topic', '/target_cmd_vel'), Twist, queue_size=1)
        rospy.on_shutdown(self.stop)
        self.sub = rospy.Subscriber(rospy.get_param('~path_topic', '/local_planned_path'),
                                    Path, self.on_path, queue_size=1)
        odom_topic = rospy.get_param('~odom_topic', '/odom')
        if odom_topic:
            self.odom_sub = rospy.Subscriber(odom_topic, Odometry, self.on_odometry, queue_size=10)
        self.timer = rospy.Timer(rospy.Duration(1.0 / rate), self.control_tick)

    def stop(self):
        """无参数。首次调用标记关闭、清空路径并发布零 Twist，返回 None。"""
        if self.closed:
            return
        self.closed = True
        self.path_line = None
        self.pub.publish(Twist())

    def on_path(self, path):
        """path 为导航发布的 nav_msgs/Path，header 是路径帧与规划时刻。

        poses 按行驶顺序保存米制 XYZ，多点首项为本轮规划起点，单点为目标。
        在原路径帧（导航默认 camera_init）更新 path_line，弧长进度清零。
        空、无效或过期输入清空路径并发零。退出后忽略操作，返回 None。
        """
        if self.closed:
            return
        header = path.header
        points = [p.pose.position for p in path.poses]
        if (header.stamp.is_zero() or self.expired(header.stamp)
                or any(p.header.frame_id and p.header.frame_id != header.frame_id for p in path.poses)):
            points = []
        valid = (header.frame_id and points and
                 all(math.isfinite(v) for p in points for v in (p.x, p.y, p.z)))
        self.path_line = PathLine(path) if valid else None
        self.progress_s = 0.0
        if not valid:
            self.pub.publish(Twist())

    def expired(self, stamp):
        """stamp 为 ROS 消息或 TF 的 rospy.Time，返回非零时戳是否超过允许偏差（秒）。"""
        return not stamp.is_zero() and abs((rospy.Time.now() - stamp).to_sec()) > self.max_age

    def on_odometry(self, message):
        """message 为 WHEELTEC 发布的 nav_msgs/Odometry，只读取接收时刻及底盘系速度。

        缓存 (rospy.Time, vx, vy, wz)，速度沿底盘 X 前、Y 左、Z 上，单位分别为 m/s、m/s、rad/s。
        返回 None。追加有效样本并自动淘汰最旧数据；帧名不符、零时戳、无效速度或乱序时忽略。
        """
        stamp = message.header.stamp
        twist = message.twist.twist
        velocity = (twist.linear.x, twist.linear.y, twist.angular.z)
        if message.child_frame_id != self.base or stamp.is_zero() or not all(map(math.isfinite, velocity)):
            return
        if not self.odom_samples or stamp > self.odom_samples[-1][0]:
            self.odom_samples.append((stamp, *velocity))

    def control_tick(self, event):
        """event 为 rospy.Timer 传入的 TimerEvent，输入时效按当前 ROS 时间计算。

        有效轮速的底盘前向速度（m/s）用于更新沿路径的弧长（米）。用路径系位姿和
        参考求解 MPC，将首步速度旋到底盘系并发布 Twist，单位 m/s、m/s、rad/s。
        输入缺失、过期、跟踪结束或求解失败时发布零 Twist。返回 None。
        """
        if self.closed:
            return
        line = self.path_line
        if line is None or self.expired(line.original_path.header.stamp):
            self.pub.publish(Twist())
            return
        if not self.odom_samples:
            self.pub.publish(Twist())
            return
        stamp, vx, _, _ = self.odom_samples[-1]
        if abs((rospy.Time.now() - stamp).to_sec()) > self.odom_max_age:
            self.pub.publish(Twist())
            return
        try:
            tf = self.buffer.lookup_transform(line.frame_id, self.base, rospy.Time(0))
        except tf2_ros.TransformException:
            self.pub.publish(Twist())
            return
        if self.expired(tf.header.stamp):
            self.pub.publish(Twist())
            return

        dt = self.mpc.dt_s
        s = min(line.line_length, max(0, self.progress_s + dt * vx))
        self.progress_s = s
        now_position = tf.transform.translation
        q = tf.transform.rotation
        now_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
            )
        initial_pose = (now_position.x, now_position.y, now_yaw)
        goal_x, goal_y, _ = line.GetSample(line.line_length)
        dd = math.hypot(goal_x - now_position.x, goal_y - now_position.y)
        if dd <= self.tolerance or s >= line.line_length:
            self.pub.publish(Twist())
            return
        ref = []

        for k in range(self.mpc.horizon_steps):
            if vx == 0:
                x_ref, y_ref, yaw_ref = line.GetSample(s + k * dt * 0.25)
            else:
                x_ref, y_ref, yaw_ref = line.GetSample(s + k * dt * vx)
            ref.append([x_ref, y_ref, yaw_ref])
        u_k  = self.mpc.solve(initial_pose, ref)
        command = Twist()
        if u_k is not None:
            vx_world, vy_world, wz = u_k
            c, sn = math.cos(now_yaw), math.sin(now_yaw)
            command.linear.x = c * vx_world + sn * vy_world
            command.linear.y = -sn * vx_world + c * vy_world
            command.angular.z = wz
        self.pub.publish(command)




if __name__ == '__main__':
    rospy.init_node('path_tracker')
    tracker = Tracker()
    rospy.spin()
