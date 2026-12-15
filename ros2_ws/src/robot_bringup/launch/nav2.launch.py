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
        description="Whether or not to use sim time. Defaults to false",
    ),
    DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(get_package_share_directory(PACKAGE), 'config', 'nav2.yaml'),
        description="The path to the YAML config file."
    )
]


def generate_launch_description():

    # Initialize Arguments
    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")

    launch_nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("nav2_bringup"), "launch", "navigation_launch.py"])
        ),
        launch_arguments={
            "params_file": params_file,
            "use_sim_time": use_sim_time
        }.items(),
    )

    nodes = [
        launch_nav2
    ]

    return LaunchDescription(ARGUMENTS + nodes)
