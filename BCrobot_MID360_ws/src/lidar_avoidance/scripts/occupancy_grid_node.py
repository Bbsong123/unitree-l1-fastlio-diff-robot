#!/usr/bin/env python3
"""将单帧 MID360 点云投影为滚动局部占用图。"""

import math
from pathlib import Path

from lidar_avoidance.msg import LocalPlanningGrid
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rospkg
import rospy
from scipy.ndimage import distance_transform_edt
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2, PointField
from tf.transformations import quaternion_matrix
import tf2_ros
import yaml


class OccupancyGridNode:
    def __init__(self, config):
        """从避障 YAML 的字典 config 读取话题、帧名、地图尺寸和阈值。

        话题和帧名为字符串，尺寸、分辨率、高度上下限及膨胀半径均以米为单位，
        单帧 TF 等待上限为非负秒数。初始化 TF 监听、点云订阅、占用图和规划地图话题。
        首帧成功建图前 distance_map 为 None。返回 None，参数无效时抛出 ValueError。
        """
        # YAML 提供默认输入，已有的 ~point_cloud_topic 仍可用于临时改话题。
        topic = rospy.get_param('~point_cloud_topic', config['point_cloud_topic'])
        # 整车启动时共享 bringup 的世界帧和底盘帧，单独运行仍可用本包 YAML 指定帧名。
        self.grid_frame = rospy.get_param('/bcrobot_mount/frames/world', config['grid_frame'])
        self.height_frame = rospy.get_param('/bcrobot_mount/frames/base', config['height_frame'])
        self.min_height = config['min_obstacle_height']
        self.max_height = config['max_obstacle_height']
        self.resolution = config['resolution']
        size_x, size_y = config['size_x'], config['size_y']
        radius = config['inflation_radius']
        if not all(map(math.isfinite, (self.min_height, self.max_height, self.resolution,
                                       size_x, size_y, radius))):
            raise ValueError('高度阈值、地图大小、分辨率和膨胀半径必须为有限值')
        if self.min_height > self.max_height or min(self.resolution, size_x, size_y) <= 0 or radius < 0:
            raise ValueError('请检查高度阈值顺序，地图大小和分辨率须为正，膨胀半径须非负')

        tf_wait_s = config.get('map_tf_wait_s', 0.10)
        if not math.isfinite(tf_wait_s) or tf_wait_s < 0:
            raise ValueError('map_tf_wait_s 必须为有限非负数')
        self.tf_wait = rospy.Duration.from_sec(tf_wait_s)

        # 尺寸以格数表示，地图左下角在每帧根据底盘位置重新确定。
        self.width = math.ceil(size_x / self.resolution)
        self.height = math.ceil(size_y / self.resolution)
        self.distance_map = None
        # 膨胀模板只算一次，每个偏移的格心距离不得超过配置的半径（米）。
        margin = math.ceil(radius / self.resolution)
        self.inflation_offsets = [
            (dx, dy) for dy in range(-margin, margin + 1) for dx in range(-margin, margin + 1)
            if math.hypot(dx, dy) * self.resolution <= radius
        ]

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.grid_publisher = rospy.Publisher(config['occupancy_grid_topic'], OccupancyGrid, queue_size=1)
        self.planning_grid_publisher = rospy.Publisher(config['planning_grid_topic'], LocalPlanningGrid, queue_size=1)
        self.distance_publisher = rospy.Publisher(config['distance_map_topic'], PointCloud2, queue_size=1)
        # 查询 TF 和投影期间只保留最近的待处理点云。接收字节缓冲可容纳整帧密集点云。
        self.cloud_subscriber = rospy.Subscriber(topic, PointCloud2, self.on_cloud,
                                                 queue_size=1, buff_size=2**24)
        rospy.loginfo('订阅 %s，发布单帧占用图 %s 和规划地图 %s (%s, %d×%d 格)。', topic,
                      self.grid_publisher.resolved_name, self.planning_grid_publisher.resolved_name,
                      self.grid_frame, self.width, self.height)

    def on_cloud(self, cloud):
        """接收单帧 sensor_msgs/PointCloud2，用其时戳生成并发布地图。

        cloud.header 记录采集时戳和点云源帧，点坐标单位为米。返回 None，成功时保存
        self.distance_map，并发布普通 OccupancyGrid 和包含同帧占用图及距离的 LocalPlanningGrid。
        等待后仍没有所需时刻的 TF 时记录告警并跳过该帧。
        """
        try:
            cells, origin = self.project_cloud(cloud)
        except tf2_ros.TransformException as error:
            rospy.logwarn_throttle(2.0, '该帧所需的 TF 不可用，跳过占用地图：%s', str(error))
            return
        data, distance_map = self.mark_occupied(cells, origin)
        self.distance_map = distance_map
        grid = self.make_grid(data, origin, cloud.header.stamp)
        self.grid_publisher.publish(grid)
        # 与占用图使用相同的 row * width + column 索引。
        planning_grid = LocalPlanningGrid(occupancy=grid, distance_m=distance_map.ravel().tolist())
        self.planning_grid_publisher.publish(planning_grid)
        #self.distance_publisher.publish(self.make_distance_cloud(distance_map, grid))

    def project_cloud(self, cloud):
        """对单帧 sensor_msgs/PointCloud2 做高度过滤并投影到固定地图栅格。

        cloud.header 提供点云源帧和采集时戳，xyz 单位为米。返回 (cells, origin)。
        cells 为形状 (N, 2) 的整数 NumPy 数组，每行是一个点对应的固定地图
        (列, 行) 格号，允许重复。origin 为长度 2 的整数数组，表示当前窗口左下角在
        固定地图中的 (列, 行) 格号，交给后续建图。两个查询共用
        一个 ROS 时间等待上限，按点云时戳取缓存中现有或可插值的姿态。所需 TF 在上限
        内不可用时抛出变换异常。本函数不发布消息，不修改输入点云。
        """
        stamp = cloud.header.stamp
        deadline = rospy.Time.now() + self.tf_wait
        source_transform = None
        if cloud.header.frame_id != self.grid_frame:
            # 默认输入已在 camera_init 中。其他源帧的点云先换到固定地图坐标系。
            source_transform = self.tf_buffer.lookup_transform(
                self.grid_frame, cloud.header.frame_id, stamp, self.tf_wait).transform

        # 底盘位姿用于高度过滤和地图窗口定位，仍取点云的采集时刻。
        remaining = max(rospy.Duration(0), deadline - rospy.Time.now())
        base = self.tf_buffer.lookup_transform(self.grid_frame, self.height_frame, stamp, remaining).transform

        fields = ('x', 'y', 'z')
        # read_points 按字段在原消息字节中的顺序返回值。按同一顺序取点，再重排成 xyz。
        stored_order = [field.name for field in sorted(cloud.fields, key=lambda field: field.offset)
                        if field.name in fields]
        points = np.asarray(list(point_cloud2.read_points(cloud, field_names=fields, skip_nans=True)),
                            dtype=np.float64).reshape(-1, 3)
        points = points[np.isfinite(points).all(axis=1)][:, [stored_order.index(axis) for axis in fields]]

        if source_transform is not None:
            rotation = source_transform.rotation
            matrix = quaternion_matrix((rotation.x, rotation.y, rotation.z, rotation.w))[:3, :3]
            offset = source_transform.translation
            points = points @ matrix.T + (offset.x, offset.y, offset.z)

        # 平地上以底盘 z=0 为高度参考。只计算点在底盘 Z 轴上的投影，XY 继续用 camera_init。
        position = np.array((base.translation.x, base.translation.y, base.translation.z))
        rotation = base.rotation
        up = quaternion_matrix((rotation.x, rotation.y, rotation.z, rotation.w))[:3, 2]
        z = (points - position) @ up
        xy = points[(self.min_height <= z) & (z <= self.max_height), :2]
        # 先在固定坐标系量化格号，再按整格移动发布窗口，避免随动窗口造成错格。
        cells = np.floor(xy / self.resolution).astype(np.int64)
        origin = np.floor(position[:2] / self.resolution).astype(np.int64) - (self.width // 2, self.height // 2)
        return cells, origin

    def window_indices(self, cells, origin):
        """将固定地图的整数格号换为当前窗口内可用的数组索引。

        cells 为形状 (N, 2) 的整数数组，每行为 (列, 行)；origin 为窗口左下角
        的固定地图格号。返回两个等长的一维整数数组 (columns, rows)，剔除窗口外的格。
        """
        columns, rows = (cells - origin).T
        inside = ((0 <= columns) & (columns < self.width) & (0 <= rows) & (rows < self.height))
        return columns[inside], rows[inside]

    def compute_distance_map(self, occupied_mask):
        """计算窗口内每格中心到最近原始障碍格中心的欧氏距离。

        occupied_mask 是 mark_occupied 根据落点生成的 (height, width) 布尔数组，按
        [行, 列] 排列，True 表示膨胀前的障碍格。返回同形状的 float32 米制数组给
        mark_occupied，无障碍时全为 np.inf。
        不修改输入或节点状态，不发布消息。
        """
        if not occupied_mask.any():
            return np.full(occupied_mask.shape, np.inf, dtype=np.float32)

        # EDT 查找最近的零值格，因此取反后将原始障碍格作为距离起点。
        return distance_transform_edt(~occupied_mask, sampling=self.resolution).astype(np.float32)

    def mark_occupied(self, cells, origin):
        """标记单帧落点，计算膨胀前距离和膨胀后占用。

        cells 是 project_cloud 返回的 (N, 2) 整数数组，每行是一个合格点在固定地图中的
        (列, 行) 格号，允许 N 为 0。origin 是同一方法返回的长度为 2 的整数数组，表示
        窗口左下角的固定地图 (列, 行) 格号。返回 (data, distance_map) 给 on_cloud，
        两者均为形状 (height, width)、按 [行, 列] 排列的数组。data 为 int8，100
        表示障碍及膨胀格，-1 表示未知。distance_map 为膨胀前的 float32 米制距离，
        无障碍时全为 np.inf。不修改输入、节点状态或发布消息。
        """
        columns, rows = self.window_indices(cells, origin)
        # 任意一个合格点即可标记障碍，重复落点由布尔掩码合并。
        occupied_mask = np.zeros((self.height, self.width), dtype=bool)
        occupied_mask[rows, columns] = True
        distance_map = self.compute_distance_map(occupied_mask)
        rows, columns = occupied_mask.nonzero()
        occupied_cells = np.column_stack((columns, rows)) + origin

        # 每帧独立生成地图，障碍及其膨胀区为 100，其余为未知 -1。
        data = np.full((self.height, self.width), -1, dtype=np.int8)
        for dx, dy in self.inflation_offsets:
            columns, rows = self.window_indices(occupied_cells + (dx, dy), origin)
            data[rows, columns] = 100
        return data, distance_map

    def make_grid(self, data, origin, stamp):
        """将二维占用矩阵封装成可发布的 nav_msgs/OccupancyGrid。

        data 为按 [行, 列] 排列的占用矩阵，origin 为窗口左下角的固定地图格号，
        stamp 为源点云的 rospy.Time。返回带地图帧、米制原点、分辨率和时戳的消息。
        """
        grid = OccupancyGrid()
        grid.header.stamp = stamp
        grid.header.frame_id = self.grid_frame
        grid.info.resolution = self.resolution
        grid.info.width = self.width
        grid.info.height = self.height
        grid.info.origin.position.x = int(origin[0]) * self.resolution
        grid.info.origin.position.y = int(origin[1]) * self.resolution
        grid.info.origin.orientation.w = 1.0
        # ROS 从左下角起逐行存储，数组索引为 row * width + column。
        grid.data = data.ravel().tolist()
        return grid

    # def make_distance_cloud(self, distance_map, grid):
    #     """将米制距离矩阵转换为 RViz 可按强度着色的有组织 PointCloud2。

    #     distance_map 是当前帧形状为 (height, width)、按 [行, 列] 排列的 float32 数组。
    #     grid 是同帧 OccupancyGrid，提供采集时戳、地图坐标系及窗口左下角的米制原点。
    #     返回供距离话题发布的消息，逐行记录 (x, y, z, intensity) 四个 float32 字段。
    #     x、y 是地图坐标系中的格心（米），z 为 0，intensity 是该格的米制距离，
    #     无障碍时为 np.inf。格心坐标始终有效。不修改输入或发布消息。
    #     """
    #     origin = grid.info.origin.position
    #     points = np.empty((self.height, self.width, 4), dtype='<f4')
    #     points[:, :, 0] = origin.x + (np.arange(self.width) + 0.5) * self.resolution
    #     points[:, :, 1] = (origin.y + (np.arange(self.height) + 0.5) * self.resolution)[:, None]
    #     points[:, :, 2] = 0.0
    #     points[:, :, 3] = distance_map
    #     fields = [PointField(name, 4 * i, PointField.FLOAT32, 1)
    #               for i, name in enumerate(('x', 'y', 'z', 'intensity'))]
    #     return PointCloud2(header=grid.header, height=self.height, width=self.width, fields=fields,
    #                        is_bigendian=False, point_step=16, row_step=16 * self.width,
    #                        data=points.tobytes(), is_dense=True)


def main():
    """加载包内 YAML，创建局部地图节点并进入 ROS 回调循环。"""
    rospy.init_node('lidar_avoidance')
    config_path = Path(rospkg.RosPack().get_path('lidar_avoidance')) / 'config' / 'lidar_avoidance.yaml'
    with config_path.open(encoding='utf-8') as config_file:
        config = yaml.safe_load(config_file)
    OccupancyGridNode(config)
    rospy.spin()


if __name__ == '__main__':
    main()
