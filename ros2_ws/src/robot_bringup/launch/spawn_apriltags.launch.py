import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration, Command
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch_ros.actions import Node

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution, LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

import xacro


def spawn_tag(name: str, xyz: tuple[float, float, float], rpy: tuple[float, float, float]) -> Node:

    tag_prefix = "tag36_11_"
    
    file_parent = "/tmp/models/Apriltag36_11_"
    file_name = "model.sdf"

    return Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-name", tag_prefix + name,
            "-file", file_parent + name + "/" + file_name,

            "-allow_renaming",

            "-x", f"{xyz[0]}",
            "-y", f"{xyz[1]}",
            "-z", f"{xyz[2]}",

            "-R", f"{rpy[0]}",
            "-P", f"{rpy[1]}",
            "-Y", f"{rpy[2]}",
        ]
    )

ARGUMENTS = [
  
]


def generate_launch_description():

    tag_prefix = "tag36_11_"

    file_parent = "/tmp/models/Apriltag36_11_"
    file_name = "model.sdf"

    spawn_tag1 = spawn_tag(
        "00001",
        (0, -0.1, 0.5),
        (1.57, 0, 0)
    )

    spawn_tag2 = spawn_tag(
        "00002",
        (-0.5, -0.1, 0.5),
        (1.57, 0, 0)
    )

    spawn_tag3 = spawn_tag(
        "00003",
        (0.5, -0.1, 0.5),
        (1.57, 0, 0)
    )
    
    nodes = [
        spawn_tag1,
        spawn_tag2,
        spawn_tag3
    ]

    return LaunchDescription(ARGUMENTS + nodes)