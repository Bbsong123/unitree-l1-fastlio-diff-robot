#!/usr/bin/env python3
"""将 RViz 的 2D Nav Goal 转为规划器接收的目标点。"""

from geometry_msgs.msg import PointStamped, PoseStamped
import rospy


def forward_goal(message, publisher):
    """message 是 RViz 的 PoseStamped，position 为 header.frame_id 中的 XYZ（米）。

    publisher 是目标话题的 rospy.Publisher。每次点击发布一条 PointStamped，沿用原始
    坐标、坐标系与采集时戳，朝向忽略，换系交给规划器。无返回值，不修改输入。
    """
    publisher.publish(PointStamped(header=message.header, point=message.pose.position))


if __name__ == '__main__':
    rospy.init_node('rviz_goal_relay')
    output = rospy.Publisher('/person/position', PointStamped, queue_size=1)
    rospy.Subscriber('/move_base_simple/goal', PoseStamped, forward_goal, callback_args=output, queue_size=1)
    rospy.spin()
