#!/usr/bin/env python3
"""用轮速外推车位，按弧长采样局部路径并跟踪。"""

import math
from collections import deque
from threading import RLock

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
import rospy
from std_msgs.msg import Bool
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

        读取参数并创建 MPC、TF 监听、订阅和速度发布者。默认允许平移，键盘测试模式初始只转向。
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
        self.lock = RLock()
        self.odom_samples = deque(maxlen=128)
        self.route = None
        keyboard_test = rospy.get_param('~keyboard_test', False)
        self.enabled = not keyboard_test
        self.closed = False
        self.pub = rospy.Publisher(rospy.get_param('~command_topic', '/target_cmd_vel'), Twist, queue_size=1)
        rospy.on_shutdown(self.stop)
        self.keys = None
        if keyboard_test:
            self.keys = rospy.Subscriber('/test_controler/translation_enabled', Bool,
                                         self.set_translation, queue_size=1)
        self.sub = rospy.Subscriber(rospy.get_param('~path_topic', '/local_planned_path'),
                                    Path, self.on_path, queue_size=1)
        odom_topic = rospy.get_param('~odom_topic', '/odom')
        if odom_topic:
            self.odom_sub = rospy.Subscriber(odom_topic, Odometry, self.on_odometry, queue_size=10)
        self.timer = rospy.Timer(rospy.Duration(1.0 / rate), self.control_tick)

    def set_translation(self, message):
        """message 是键盘测试节点发送的 std_msgs/Bool，True 允许平移，False 立即发零并恢复只转向。

        返回 None。许可和速度发布共用锁，退出后忽略操作。
        """
        with self.lock:
            if not self.closed:
                self.enabled = message.data
                if not self.enabled:
                    self.pub.publish(Twist())
                rospy.loginfo('跟踪模式：%s', '允许平移' if self.enabled else '只转向')

    def stop(self):
        """无参数；关闭时禁止后续指令，发布零 Twist；重复调用直接返回 None。"""
        with self.lock:
            if not self.closed:
                self.closed = True
                self.route = None
                self.pub.publish(Twist())

    def on_path(self, path):
        """path 为导航发布的 nav_msgs/Path，header 是路径帧与规划时刻。

        poses 按行驶顺序保存米制 XYZ，多点首项为本轮规划起点，单点为目标。
        在原路径帧（导航默认 camera_init）构造并替换 PathLine。
        空、无效或过期输入立即撤销并发零，返回 None。
        """
        header = path.header
        points = [p.pose.position for p in path.poses]
        if (header.stamp.is_zero() or self.expired(header.stamp)
                or any(p.header.frame_id and p.header.frame_id != header.frame_id for p in path.poses)):
            points = []
        valid = (header.frame_id and points and
                 all(math.isfinite(v) for p in points for v in (p.x, p.y, p.z)))
        route = (header, PathLine(path)) if valid else None
        with self.lock:
            if not self.closed:
                self.route = route
                if route is None:
                    self.pub.publish(Twist())

    def expired(self, stamp):
        """stamp 为 ROS 消息或 TF 的 rospy.Time，返回非零时戳是否超过允许偏差（秒）。"""
        return not stamp.is_zero() and abs((rospy.Time.now() - stamp).to_sec()) > self.max_age

    def on_odometry(self, message):
        """message 为 WHEELTEC 发布的 nav_msgs/Odometry，只读取接收时刻及底盘系速度。

        缓存 (rospy.Time, vx, vy, wz)，速度沿底盘 X 前、Y 左、Z 上，单位分别为 m/s、m/s、rad/s。
        返回 None。持锁追加有效样本，自动淘汰最旧数据；帧名不符、零时戳、无效速度或乱序时忽略。
        """
        stamp = message.header.stamp
        twist = message.twist.twist
        velocity = (twist.linear.x, twist.linear.y, twist.angular.z)
        if message.child_frame_id != self.base or stamp.is_zero() or not all(map(math.isfinite, velocity)):
            return
        with self.lock:
            if not self.odom_samples or stamp > self.odom_samples[-1][0]:
                self.odom_samples.append((stamp, *velocity))

    def extrapolate_pose(self, pose, tf_stamp, now, samples):
        """pose 是 TF 给出的底盘位姿 (x, y, yaw)，在路径帧内，单位是米、米、弧度。

        tf_stamp、now 为同一 ROS 时钟的 rospy.Time，分别是 TF 时刻和本轮控制时刻。
        samples 是轮速快照，按时戳升序存 (rospy.Time, vx, vy, wz)，后三项沿底盘
        X 前、Y 左、Z 上，单位 m/s、m/s、rad/s。
        返回当前车位 (x, y, yaw)，与 pose 同系，供投影和参考换系使用。
        无可用积分区间或轮速未覆盖时返回原 pose，不修改缓存或发布消息。
        """
        if tf_stamp.is_zero() or tf_stamp >= now:
            return pose

        x, y, yaw = pose
        start = tf_stamp
        previous = None
        # 每条速度保持到下一条样本或当前时刻。锚点以前的样本只用来确定起始速度。
        for sample in (*samples, (now, 0.0, 0.0, 0.0)):
            stamp = sample[0]
            if stamp <= tf_stamp:
                previous = sample
                continue
            end = min(stamp, now)
            if previous is None or (end - previous[0]).to_sec() > self.odom_max_age:
                return pose
            _, vx, vy, wz = previous
            dt = (end - start).to_sec()
            delta_yaw = wz * dt
            # 用段中航向把底盘速度旋到路径系，再累加位移。
            mid_yaw = yaw + delta_yaw / 2.0
            cosine, sine = math.cos(mid_yaw), math.sin(mid_yaw)
            x += (cosine * vx - sine * vy) * dt
            y += (sine * vx + cosine * vy) * dt
            yaw += delta_yaw
            if end == now:
                break
            start, previous = end, sample

        return x, y, yaw

    def control_tick(self, event):
        """event 为 ROS 定时器传入的 TimerEvent，控制时刻取本轮 rospy.Time.now()。

        用路径系车位求当前弧长，采样并换到固定在本轮起点的底盘系。
        发布 MPC 首步 Twist，底盘 X 前、Y 左、Z 上，单位为 m/s、m/s、rad/s。
        缺路径、位姿无效、到点或无解时发零，换路或关闭时丢弃已算出的旧速度。
        返回 None。读路径与轮速快照，发布前复查路径时效及键盘许可。
        """
        with self.lock:
            route = self.route
            samples = tuple(self.odom_samples)
        command = Twist()
        if route is not None and not self.expired(route[0].stamp):
            _, line = route
            try:
                pose = (0.0, 0.0, 0.0)
                if line.frame_id != self.base:
                    tf = self.buffer.lookup_transform(line.frame_id, self.base, rospy.Time(0))
                    if self.expired(tf.header.stamp):
                        raise ValueError('底盘 TF 过期')
                    t, q = tf.transform.translation, tf.transform.rotation
                    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                     1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                    pose = self.extrapolate_pose((t.x, t.y, yaw), tf.header.stamp,
                                                 rospy.Time.now(), samples)
                x, y, yaw = pose
                if not all(map(math.isfinite, pose)):
                    raise ValueError('外推底盘位姿无效')
                goal_x, goal_y, _ = line.GetSample(line.line_length)
                if math.hypot(goal_x - x, goal_y - y) > self.tolerance:
                    s0 = line.project(x, y)
                    cosine, sine = math.cos(yaw), math.sin(yaw)
                    step_m = self.reference_speed * self.mpc.dt_s
                    reference = []
                    for k in range(1, self.mpc.horizon_steps + 1):
                        ref_x, ref_y, ref_yaw = line.GetSample(s0 + k * step_m)
                        dx, dy = ref_x - x, ref_y - y
                        # 各预测步共用本轮底盘轴，首步速度可直接填入 Twist。
                        reference.append((cosine * dx + sine * dy, -sine * dx + cosine * dy,
                                          0.0 if ref_yaw is None else ref_yaw - yaw))
                    velocity = self.mpc.solve((0.0, 0.0, 0.0), reference)
                    if velocity is not None:
                        command.linear.x, command.linear.y, command.angular.z = velocity
            except (ValueError, tf2_ros.TransformException) as error:
                rospy.logwarn_throttle(5, '路径跟踪等待有效位姿：%s', error)

        with self.lock:
            if self.closed or self.route is not route:
                return
            if route is not None and self.expired(route[0].stamp):
                self.route = None
                command = Twist()
            if self.keys is not None and self.keys.get_num_connections() == 0:
                self.enabled = False
            if not self.enabled:
                command.linear.x = command.linear.y = 0.0
            self.pub.publish(command)


if __name__ == '__main__':
    rospy.init_node('path_tracker')
    tracker = Tracker()
    rospy.spin()
