#!/usr/bin/env python3
"""将 RViz 的 2D Nav Goal 转为规划器接收的目标点。"""

from threading import Lock
import warnings

from geometry_msgs.msg import PointStamped, PoseStamped
import rospy


class RvizGoalRelay:
    def __init__(self):
        """无显式参数；注册 RViz 目标订阅、测试目标发布和退出撤销。返回 None。"""
        self.lock = Lock()
        self.closed = False
        # 同步写入 TCPROS；退出钩子中的撤销与先前目标在同一连接上按顺序到达。
        with warnings.catch_warnings():
            # rospy 对显式指定同步模式也会发出这条缺少队列参数的告警。
            warnings.filterwarnings('ignore', 'The publisher should be created with an explicit keyword',
                                    SyntaxWarning)
            self.output = rospy.Publisher('/person/position', PointStamped, queue_size=None)
        rospy.on_shutdown(self.cancel_goal)
        self.sub = rospy.Subscriber('/move_base_simple/goal', PoseStamped, self.forward_goal, queue_size=1)

    def forward_goal(self, message):
        """message 是 RViz 的 PoseStamped，position 为 header.frame_id 中的 XYZ（米）。

        原样转发坐标、坐标系与采集时戳到导航的测试话题，朝向由转发器忽略。
        返回 None；没有坐标系或已退出时丢弃消息，不修改输入。
        """
        with self.lock:
            if not self.closed and message.header.frame_id:
                self.output.publish(PointStamped(header=message.header, point=message.pose.position))

    def cancel_goal(self):
        """无参数；退出时发送一个空 PointStamped 作为撤销，禁止后续转发。返回 None。"""
        with self.lock:
            if not self.closed:
                self.closed = True
                self.output.publish(PointStamped())


if __name__ == '__main__':
    rospy.init_node('rviz_goal_relay')
    relay = RvizGoalRelay()
    rospy.spin()
