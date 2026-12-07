"""在世界系局部占用地图上搜索八邻域 A* 路径。"""

import heapq
import math

import numpy as np


def plan_path(planning_grid, start_xy, goal_xy):
    """将世界坐标换成局部格号，搜索后返回地图帧下的米制路径。

    grid 为地图节点发布的轴对齐 OccupancyGrid，原点是窗口左下角的米制坐标，
    data 按 row * width + col 排列，100 是障碍或膨胀格，-1 是允许搜索的未知格。
    start_xy 来自底盘 TF，goal_xy 来自导航目标缓存，均为地图帧下的 (x, y) 米制二元组。
    返回按行驶顺序排列的 (x, y) 列表，保留实际起终点；起终点越窗、占据或无解返回 []。
    地图格式或坐标无效时抛出 ValueError。只读输入，不发布 ROS 消息。
    """
    grid, distance_array = planning_grid
    info = grid.info
    width, height = info.width, info.height
    origin, rotation = info.origin.position, info.origin.orientation
    # 恢复 ROS float32 消息在默认配置下的十进制格宽，与建图的固定世界格线对齐。
    resolution = float(str(np.float32(info.resolution)))
    if (min(width, height) <= 0 or len(grid.data) != width * height or resolution <= 0
            or not all(map(math.isfinite, (origin.x, origin.y, resolution, *start_xy, *goal_xy)))
            or (rotation.x, rotation.y, rotation.z, abs(rotation.w)) != (0, 0, 0, 1)):
        raise ValueError('需要有效的轴对齐占用地图和有限的起终点坐标')

    # 先按建图节点的世界格线向下取整，再减去窗口的整数偏移。
    origin_col, origin_row = (round(value / resolution) for value in (origin.x, origin.y))
    anchor_x = origin.x - origin_col * resolution
    anchor_y = origin.y - origin_row * resolution
    start_cell = (math.floor((start_xy[0] - anchor_x) / resolution) - origin_col,
                  math.floor((start_xy[1] - anchor_y) / resolution) - origin_row)
    goal_cell = (math.floor((goal_xy[0] - anchor_x) / resolution) - origin_col,
                 math.floor((goal_xy[1] - anchor_y) / resolution) - origin_row)
    occupancy_cells = np.asarray(grid.data).reshape(height, width)
    distance_cells = np.asarray(distance_array).reshape(height, width)
    cells = [occupancy_cells, distance_cells]
    cell_path = AStar(cells).search(start_cell, goal_cell)
    if not cell_path:
        return []
    if len(cell_path) == 1:
        return [start_xy] if start_xy == goal_xy else [start_xy, goal_xy]

    # 路径中间取格心，首尾保留底盘和目标的实际米制位置。
    path = [(origin.x + (col + 0.5) * resolution, origin.y + (row + 0.5) * resolution)
            for col, row in cell_path]
    path[0], path[-1] = start_xy, goal_xy
    return path


class AStar:
    def __init__(self, cells):
        """grid 是 plan_path 从占用消息恢复的二维数组，形状为 (行数, 列数)。

        保存地图引用与八个 (列偏移, 行偏移, 步长) 方向，步长以格宽为单位。
        返回 None，不修改地图；调用方保证数组形状有效。
        """
        self.occupancy_grid, self.distance_grid = cells
        self.height, self.width = self.occupancy_grid.shape
        diagonal_cost = math.sqrt(2)
        self.directions = [
            (-1, 0, 1), (1, 0, 1), (0, -1, 1), (0, 1, 1),
            (-1, -1, diagonal_cost), (-1, 1, diagonal_cost),
            (1, -1, diagonal_cost), (1, 1, diagonal_cost),
        ]

    def is_valid(self, x, y):
        """检查搜索中的整数列号 x、行号 y，返回该局部格是否可走。只读地图。"""
        if not (0 <= x < self.width and 0 <= y < self.height):
            return False
        return bool(self.occupancy_grid[y, x] < 100)

    def get_neighbors(self, cell):
        """cell 是当前搜索到的可通行格，为整数 (列, 行) 二元组。

        返回 [((邻居列, 邻居行), 步长)]，步长以格宽为单位。无邻居返回 []，只读地图。
        """
        x, y = cell
        neighbors = []
        for dx, dy, cost in self.directions:
            nx, ny = x + dx, y + dy
            if not self.is_valid(nx, ny):
                continue
            # 斜走经过格角时，两侧的正交邻格也必须可走。
            if dx and dy and (not self.is_valid(nx, y) or not self.is_valid(x, ny)):
                continue
            neighbors.append(((nx, ny), cost))
        return neighbors

    def heuristic(self, cell, goal):
        """cell 和 goal 为当前候选格和目标格，均为局部地图整数 (列, 行)。

        返回无障碍八方向距离（格宽），供搜索堆计算优先级。无副作用。
        """
        x, y = cell
        gx, gy = goal
        dx = abs(gx - x)
        dy = abs(gy - y)


        diagonal_steps = min(dx, dy)
        straight_steps = max(dx, dy) - diagonal_steps
        return diagonal_steps * math.sqrt(2) + straight_steps

    def search(self, start, goal):
        """start、goal 为 plan_path 换算出的起终点整数 (列, 行) 格号。

        返回含两端的最短格路径，供 plan_path 转回米制；越窗、占据或无解返回 []。
        每次调用独立维护候选、代价和父格，不修改地图。
        """
        if not self.is_valid(*start) or not self.is_valid(*goal):
            return []
        open_list = [(self.heuristic(start, goal), 0, start)]
        g_score = {start: 0}
        came_from = {}
        while open_list:
            _, current_g, current_cell = heapq.heappop(open_list)
            # 找到更短走法后，旧条目仍在堆里，弹出时跳过。
            if current_g > g_score[current_cell]:
                continue
            if current_cell == goal:
                path = []
                while current_cell in came_from:
                    path.append(current_cell)
                    current_cell = came_from[current_cell]
                path.append(start)
                path.reverse()
                return path
            for neighbor, cost in self.get_neighbors(current_cell):
                x, y = neighbor
                distance = self.distance_grid[y][x]
                distance_punish = np.clip((0.45-distance)/0.3, 0, 1) 
                new_g = current_g + cost + cost*distance_punish
                if neighbor not in g_score or new_g < g_score[neighbor]:
                    g_score[neighbor] = new_g
                    came_from[neighbor] = current_cell
                    f_score = new_g + self.heuristic(neighbor, goal)
                    heapq.heappush(open_list, (f_score, new_g, neighbor))
        return []
