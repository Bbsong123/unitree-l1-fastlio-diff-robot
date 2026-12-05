# 同一帧的膨胀后占用图，提供采集时戳、坐标系、分辨率和窗口原点。
nav_msgs/OccupancyGrid occupancy

# 到最近原始障碍格心的距离（米），无障碍时为 +Inf。
# 长度为 occupancy.info.height * occupancy.info.width，按 row * width + column 排列。
float32[] distance_m
