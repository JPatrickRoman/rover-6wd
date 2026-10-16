import json
import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

# VER EL ROBOT EN RViz (sin Gazebo) y mover sus juntas con deslizadores:
#   ros2 launch rover_6wd ver_rviz.launch.py

PAQUETE = "rover_6wd"


def generate_launch_description():
    share = get_package_share_directory(PAQUETE)
    with open(os.path.join(share, "config", "robot_info.json"), encoding="utf-8") as f:
        info = json.load(f)
    robot_description = xacro.process_file(os.path.join(share, "urdf", info["robot"] + ".urdf.xacro")).toxml()
    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": robot_description}]),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui", output="log"),
        Node(package="rviz2", executable="rviz2", output="log",
             arguments=["-d", os.path.join(share, "rviz", "robot.rviz")]),
    ])
