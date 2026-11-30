"""在世界系局部占用地图上检查直线路径。"""

import math

import numpy as np


def plan_path(grid, start_xy, goal_xy):
    """从底盘中心沿直线检查到目标或窗口边界，返回地图帧下的路径点列表。

    grid 为地图节点输出的 OccupancyGrid，原点为轴对齐窗口左下角，分辨率为米/格；
    data[row * width + col] 中 100 表示障碍或膨胀区，未知格允许通过。
    start_xy、goal_xy 分别来自底盘 TF 和目标缓存，均为世界帧 (x, y) 米制二元组。
    畅通时返回 [起点, 终点]，窗外目标截到边界；重合时只返回起点。起点越窗或
    路径受阻返回 []，地图格式错误或坐标无效抛出 ValueError。无 ROS 发布或原地修改。
    """
    info = grid.info
    width, height = info.width, info.height
    origin, rotation = info.origin.position, info.origin.orientation
    # 恢复地图配置的十进制分辨率，避免 ROS float32 的 0.1 将整格边界推入相邻格。
    resolution = float(str(np.float32(info.resolution)))
    if (min(width, height) <= 0 or len(grid.data) != width * height or resolution <= 0
            or not all(map(math.isfinite, (origin.x, origin.y, resolution, *start_xy, *goal_xy)))
            or (rotation.x, rotation.y, rotation.z, abs(rotation.w)) != (0, 0, 0, 1)):
        raise ValueError('需要有效的轴对齐占用地图和有限的起终点坐标')

    # 使用固定世界格线再扣除窗口偏移，与地图节点 floor(x / resolution) 一致。
    offset = tuple(round(v / resolution) for v in (origin.x, origin.y))
    anchor = tuple(v - i * resolution for v, i in zip((origin.x, origin.y), offset))
    sx, sy = ((v - a) / resolution - i for v, a, i in zip(start_xy, anchor, offset))
    ex, ey = ((v - a) / resolution - i for v, a, i in zip(goal_xy, anchor, offset))
    col, row, end_col, end_row = map(math.floor, (sx, sy, ex, ey))
    if not (0 <= col < width and 0 <= row < height):
        return []

    dx, dy = ex - sx, ey - sy
    step_x = 1 if dx > 0 else -1
    step_y = 1 if dy > 0 else -1
    while 0 <= col < width and 0 <= row < height:
        if grid.data[row * width + col] == 100:
            return []
        if (col, row) == (end_col, end_row):
            return [start_xy] if start_xy == goal_xy else [start_xy, goal_xy]

        # 取下一条格线的交点比例；同时穿过格角时连两侧相邻格也要检查。
        tx = (col + (step_x > 0) - sx) / dx if col != end_col else math.inf
        ty = (row + (step_y > 0) - sy) / dy if row != end_row else math.inf
        if math.isclose(tx, ty, rel_tol=1e-12):
            for x, y in ((col + step_x, row), (col, row + step_y)):
                if 0 <= x < width and 0 <= y < height and grid.data[y * width + x] == 100:
                    return []
            col += step_x
            row += step_y
        elif tx < ty:
            col += step_x
        else:
            row += step_y

    # 第一次跨出窗口的位置就是已检查线段的末端，原任务目标仍由节点持有。
    t = min(tx, ty)
    edge = tuple(a + t * (b - a) for a, b in zip(start_xy, goal_xy))
    return [start_xy] if edge == start_xy else [start_xy, edge]
