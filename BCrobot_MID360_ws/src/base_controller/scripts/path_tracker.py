#!/usr/bin/env python3
"""按路径顺序选点，将当前底盘系误差换算成全向速度。"""

import math
from collections import deque
from threading import RLock

from geometry_msgs.msg import PointStamped, Twist
from nav_msgs.msg import Odometry, Path
import rospy
from std_msgs.msg import Bool
from tf2_geometry_msgs import do_transform_point
import tf2_ros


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


class Tracker:
    def __init__(self):
        """无显式参数，按定时器周期跟踪 Path。

        读取私有参数，创建 TF 监听、订阅和速度发布者。默认允许平移，键盘测试模式初始只转向。
        可订阅底盘轮速并缓存短时历史。返回 None；容差、时效或控制频率不合法时抛出 ValueError。
        """
        self.base = rospy.get_param('/bcrobot_mount/frames/base', 'base_footprint')
        self.tolerance = float(rospy.get_param('~goal_tolerance', 0.03))
        self.yaw_tolerance = math.radians(float(rospy.get_param('~yaw_tolerance_deg', 5)))
        self.max_age = float(rospy.get_param('~max_age_s', 0.5))
        self.odom_max_age = float(rospy.get_param('~odom_max_age_s', 0.15))
        rate = float(rospy.get_param('~control_rate_hz', 20))
        if (not all(math.isfinite(v) and v > 0 for v in
                    (self.tolerance, self.max_age, self.odom_max_age, rate))
                or not 0 < self.yaw_tolerance < math.pi):
            raise ValueError('无效的跟踪容差、时效或控制频率')
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer)
        self.lock = RLock()
        self.odom_samples = deque(maxlen=128)
        self.route = None
        self.index = 0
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
        新路径整体替换；空、无效或过期输入立即撤销并发零。返回 None。
        """
        header = path.header
        points = [p.pose.position for p in path.poses]
        if (header.stamp.is_zero() or self.expired(header.stamp)
                or any(p.header.frame_id and p.header.frame_id != header.frame_id for p in path.poses)):
            points = []
        valid = (header.frame_id and points and
                 all(math.isfinite(v) for p in points for v in (p.x, p.y, p.z)))
        with self.lock:
            if not self.closed:
                self.route = (header, points) if valid else None
                self.index = 1 if len(points) > 1 else 0
                if not valid:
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

    def extrapolate_point(self, x, y, tf_stamp, now, samples):
        """x、y 为最新 TF 换算出的目标点坐标（米），沿 TF 时刻的底盘 X 前、Y 左。

        tf_stamp、now 为同一 ROS 时钟的 rospy.Time，分别是 TF 时刻和本轮控制时刻。
        samples 为按时戳升序的 (rospy.Time, vx, vy, wz) 元组序列，来自本轮轮速缓存快照。
        返回当前底盘系目标点 (x, y)，单位米。无动态时戳或有效轮速未覆盖该时段时返回原坐标。
        不修改目标点和轮速缓存，不发布消息。
        """
        if tf_stamp.is_zero() or tf_stamp >= now:
            return x, y

        dx = dy = yaw = 0.0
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
                return x, y
            _, vx, vy, wz = previous
            dt = (end - start).to_sec()
            delta_yaw = wz * dt
            # 用段中航向把本段速度转回 TF 时刻的底盘轴，再累加位移。
            mid_yaw = yaw + delta_yaw / 2.0
            cosine, sine = math.cos(mid_yaw), math.sin(mid_yaw)
            dx += (cosine * vx - sine * vy) * dt
            dy += (sine * vx + cosine * vy) * dt
            yaw += delta_yaw
            if end == now:
                break
            start, previous = end, sample

        # 先减去旧底盘系里车身的位移，再用逆旋转得到当前底盘系误差。
        x, y = x - dx, y - dy
        cosine, sine = math.cos(yaw), math.sin(yaw)
        return cosine * x + sine * y, -sine * x + cosine * y

    def control_tick(self, event):
        """event 为 ROS 定时器传入的 TimerEvent。

        取一次最新底盘 TF 和轮速缓存快照，用同一时刻计算各路径点的底盘 XY（米），只越过容差内的点。
        以 3 s⁻¹ 的比例增益将底盘系位置误差换算为平移请求 vx、vy（m/s），wz 为 0。
        通过 /target_cmd_vel 发布 Twist，平面合速度由末端转发节点限幅。
        路径过期、缺 TF、完成或无路径时发零。
        新路径或关闭先于本轮计算完成时丢弃结果。更新索引，返回 None。
        """
        with self.lock:
            route, index = self.route, self.index
            samples = tuple(self.odom_samples)
        command = Twist()
        if route is not None:
            header, points = route
            if index < len(points) and not self.expired(header.stamp):
                try:
                    transform = None
                    if header.frame_id != self.base:
                        transform = self.buffer.lookup_transform(self.base, header.frame_id,
                                                                 rospy.Time(0))
                        if self.expired(transform.header.stamp):
                            raise ValueError('底盘 TF 过期')
                    now = rospy.Time.now()
                    while index < len(points):
                        point = points[index]
                        x, y = point.x, point.y
                        if transform is not None:
                            point = do_transform_point(PointStamped(header=header, point=point), transform).point
                            x, y = self.extrapolate_point(point.x, point.y, transform.header.stamp, now, samples)
                        distance = math.hypot(x, y)
                        if not math.isfinite(distance):
                            raise ValueError('底盘系距离无效')
                        if distance > self.tolerance:
                            # 保留底盘系误差的方向，按比例生成平移速度，合速度交给末端限幅。
                            command.linear.x = 3 * x
                            command.linear.y = 3 * y
                            # yaw = math.atan2(y, x)
                            # if abs(yaw) > self.yaw_tolerance:
                            #     command.angular.z = yaw
                            break
                        index += 1
                except (ValueError, tf2_ros.TransformException) as error:
                    rospy.logwarn_throttle(5, '跟踪等待有效位姿：%s', error)
        with self.lock:
            if self.closed or self.route is not route:
                return
            self.index = index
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
