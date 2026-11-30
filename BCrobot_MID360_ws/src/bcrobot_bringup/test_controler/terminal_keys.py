#!/usr/bin/env python3
"""独立测试节点，在交互终端读取平移许可。"""

import os
import select
import sys
import termios
import tty

import rospy
from std_msgs.msg import Bool


def read_mode_keys(set_enabled):
    """set_enabled 是接收 bool、返回 None 的回调；F 传 True，空格传 False。

    无终端时等待 ROS 关闭。交互时临时切为单键输入，退出或读键失败时恢复终端。
    返回 None；EOF 也结束等待，由节点入口执行关闭流程。
    """
    if not sys.stdin.isatty():
        rospy.loginfo('无交互终端，保持只转向模式')
        rospy.spin()
        return
    fd = sys.stdin.fileno()
    settings = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        rospy.loginfo('默认只转向，F 开启平移，空格退回只转向，Ctrl+C 退出')
        while not rospy.is_shutdown():
            if select.select([fd], [], [], 0.1)[0]:
                key = os.read(fd, 1).lower()
                if not key:
                    break
                if key in (b'f', b' '):
                    set_enabled(key == b'f')
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, settings)


if __name__ == '__main__':
    rospy.init_node('tracker_test_keys')
    publisher = rospy.Publisher('/test_controler/translation_enabled', Bool, queue_size=1, latch=True)
    publisher.publish(False)
    rospy.on_shutdown(lambda: publisher.publish(False))
    try:
        read_mode_keys(publisher.publish)
    finally:
        rospy.signal_shutdown('键盘测试退出')
