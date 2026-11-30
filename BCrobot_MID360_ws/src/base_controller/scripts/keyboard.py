#!/usr/bin/env python3
"""在当前终端读取按键，直接发布三轮全向底盘的期望速度。"""
import os
import select
import sys
import termios
import time
import tty

import rospy
from geometry_msgs.msg import Twist


def main():
    """无显式参数。从交互式终端读取 W/S、A/D、Q/E 和空格。

    读取 ROS 私有参数中的输出话题，向末端转发节点发布底盘系 Twist。X 前、Y 左，
    单位 m/s，绕 +Z 逆时针为正，单位 rad/s。按键发送单位速度请求，空格或松键超时发零。
    返回 None，退出时恢复终端并发零。没有交互式终端或命令行参数无效时退出。
    """
    if not sys.stdin.isatty():
        raise SystemExit('键盘控制需要交互式终端，远程可用 ssh -t nuc。')
    if len(rospy.myargv()) != 1:
        raise SystemExit('用法：rosrun base_controller keyboard.py。路径按键在启动路径的终端中输入。')
    # 让 Ctrl+C 先退出按键循环，以便在 ROS 关闭前发送零速度。
    rospy.init_node('bcrobot_keyboard', disable_signals=True)
    topic = rospy.get_param('~command_topic', '/target_cmd_vel')
    pub = rospy.Publisher(topic, Twist, queue_size=1)
    # 每项是 (vx, vy, wz) 速度请求，幅值为 1，实际输出由末端转发限幅。
    keys = {b'w': (1, 0, 0), b's': (-1, 0, 0),
            b'a': (0, 1, 0), b'd': (0, -1, 0),
            b'q': (0, 0, 1), b'e': (0, 0, -1)}
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    last_key = None
    command = Twist()
    print('W/S 前后，A/D 左右，Q/E 旋转，空格停车，Ctrl+C 退出。', flush=True)
    try:
        tty.setcbreak(fd)
        while not rospy.is_shutdown():
            if select.select([fd], [], [], 0.05)[0]:
                key = os.read(fd, 1).lower()
                if not key:
                    break
                x, y, z = keys.get(key, (0, 0, 0))
                command = Twist()
                command.linear.x = x
                command.linear.y = y
                command.angular.z = z
                last_key = time.monotonic() if key in keys else None
            # 用单调时钟判断松键，ROS 时钟暂停时也能正常停车。
            if last_key is not None and time.monotonic() - last_key > 0.5:
                command = Twist()
                last_key = None
            pub.publish(command)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        for _ in range(3):
            pub.publish(Twist())
            time.sleep(0.05)


if __name__ == '__main__':
    main()
