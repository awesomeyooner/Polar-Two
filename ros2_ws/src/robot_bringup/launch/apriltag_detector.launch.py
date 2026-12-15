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


PACKAGE = "robot_bringup"

ARGUMENTS = [
    DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        choices=["true", "false"],
        description="Whether or not to use sim time. Defaults to False",
    ),
    DeclareLaunchArgument(
        "rectify",
        default_value="false",
        description="Whether or not to launch rectify_node to publish image_rect. Defaults to false",
    ),
    DeclareLaunchArgument(
        "spawn_tags",
        default_value="false",
        description="Whether or not to spawn apriltags in Gazebo. Defaults to false",
    )
]


def generate_launch_description():

    use_sim_time = LaunchConfiguration("use_sim_time")
    rectify = LaunchConfiguration("rectify")
    spawn_tags = LaunchConfiguration("spawn_tags")

    left_topic = "/oak/left"
    right_topic = "/oak/right"

    # YAML Params
    params_file = PathJoinSubstitution(
        [
            FindPackageShare(PACKAGE),
            "config",
            "apriltag.yaml",
        ]
    )

    apriltag_node = Node(
        package="apriltag_ros",
        executable="apriltag_node",
        parameters=[params_file, {"use_sim_time": use_sim_time}],
        remappings=[
            ("image_rect", left_topic + "/image_rect"),
            ("camera_info", left_topic + "/camera_info")
        ]
    )

    image_proc = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory(PACKAGE), "launch", "image_proc.launch.py")),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "namespace": left_topic
        }.items(),
        condition=IfCondition(rectify)
    )

    spawn_tags_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory(PACKAGE), "launch", "spawn_apriltags.launch.py")),
        condition=IfCondition(spawn_tags)
    )

    nodes = [
        apriltag_node,
        image_proc,
        spawn_tags_launch
    ]

    return LaunchDescription(ARGUMENTS + nodes)