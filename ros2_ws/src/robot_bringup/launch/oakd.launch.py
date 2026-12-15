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

]


def generate_launch_description():

    driver_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("depthai_ros_driver_v3"), "launch", "driver.launch.py")),
        launch_arguments={
            "params_file": os.path.join(get_package_share_directory(PACKAGE),'config','oakd.yaml')
        }.items()
    )

    nodes = [
        driver_launch
    ]

    return LaunchDescription(ARGUMENTS + nodes)
