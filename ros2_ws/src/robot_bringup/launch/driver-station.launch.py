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


PACKAGE = "joystick_driver"

ARGUMENTS = [
    DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Whether or not to use sim time. Defaults to false",
    )
]


def generate_launch_description():

    # Initialize Arguments
    use_sim_time = LaunchConfiguration("use_sim_time")

    joystick = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory(PACKAGE), "launch", "joystick.launch.py")),
        launch_arguments={
            "use_sim_time": use_sim_time,
        }.items()
    )

    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory(PACKAGE), "launch", "rviz2.launch.py")),
        launch_arguments={
            "use_sim_time": use_sim_time,
        }.items()
    )

    nodes = [
        joystick,
        rviz
    ]

    return LaunchDescription(ARGUMENTS + nodes)
