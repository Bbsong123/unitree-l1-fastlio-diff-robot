#!/usr/bin/env python3
"""把底盘和相机的固定安装关系接到 FAST-LIO 的 body 下。"""
from geometry_msgs.msg import TransformStamped
import rospy
from tf.transformations import quaternion_from_matrix
import tf2_ros


def static_mount(parent, child, matrix, stamp):
    # 矩阵已按子帧在父帧中的位姿填写。最后一列取平移（米），旋转转成 TF 四元数。
    mount = TransformStamped()
    mount.header.stamp = stamp
    mount.header.frame_id = parent
    mount.child_frame_id = child
    translation = mount.transform.translation
    translation.x, translation.y, translation.z = (row[3] for row in matrix[:3])
    rotation = mount.transform.rotation
    rotation.x, rotation.y, rotation.z, rotation.w = quaternion_from_matrix(matrix)
    return mount


def main():
    rospy.init_node('mid360_mount_tf')
    config = rospy.get_param('/bcrobot_mount')
    frames = config['frames']
    stamp = rospy.Time.now()
    transforms = [
        static_mount(frames['body'], frames['base'], config['body_to_base'], stamp),
        static_mount(frames['base'], frames['camera'], config['base_to_camera'], stamp),
    ]

    broadcaster = tf2_ros.StaticTransformBroadcaster()
    broadcaster.sendTransform(transforms)
    rospy.spin()


if __name__ == '__main__':
    main()
