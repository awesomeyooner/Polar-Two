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
        "params_file",
        default_value='rplidar.yaml',
        description="The name of the YAML file to load, in robot_bringup"
    )
]


def generate_launch_description():

    # Initialize Arguments
    params_file = LaunchConfiguration("params_file")

    # YAML Params
    params = PathJoinSubstitution(
        [
            FindPackageShare(PACKAGE),
            "config",
            params_file,
        ]
    )

    rplidar = Node( 
        package="rplidar_ros",
        executable="rplidar_composition",
        parameters=[params],
        remappings=[]
    )

    nodes = [
        rplidar
    ]

    return LaunchDescription(ARGUMENTS + nodes)
