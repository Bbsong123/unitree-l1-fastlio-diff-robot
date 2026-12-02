#!/usr/bin/env python3
"""在本地平面世界显示底盘。命令行参数为 ROS 解析的包目录路径。"""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

package = Path(sys.argv[1])
urdf = package / "urdf" / "omni_mid360.urdf"
sdf = ET.fromstring(subprocess.check_output(["gz", "sdf", "-p", str(urdf)]))
robot = sdf.find("model")
# 将 Gazebo 转换出的资源 URI 定位到本次启动的包，兼容源码和安装空间。
for uri in robot.iter("uri"):
    prefix = "model://bcrobot_sim/"
    if uri.text.startswith(prefix):
        uri.text = (package / uri.text[len(prefix):]).as_uri()

world = ET.fromstring("""<sdf version="1.6"><world name="default">
<include><uri>model://ground_plane</uri></include>
<include><uri>model://sun</uri></include>
<gui><camera name="user_camera"><pose>0.75 -0.9 0.68 0 0.46 2.27</pose></camera></gui>
</world></sdf>""")
world.find("world").append(robot)
# 临时世界只供本次会话读取；退出后由上下文清理。
with tempfile.TemporaryDirectory(prefix="bcrobot_sim_") as folder:
    scene = Path(folder) / "chassis.world"
    ET.ElementTree(world).write(scene, encoding="utf-8")
    env = dict(os.environ, GAZEBO_MODEL_DATABASE_URI="")
    subprocess.run(["gazebo", str(scene)], env=env, check=True)
