import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration, Command
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch_ros.actions import Node

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, TimerAction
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
        "My_Param",
        default_value="Hello World",
        description="Example of a launch params",
    ),
    DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(get_package_share_directory('joystick_driver'),'config','joystick.yaml'),
        description="The path to the YAML config file."
    )
]


def generate_launch_description():

    # Initialize Arguments
    use_sim_time = LaunchConfiguration("use_sim_time")

    # REAL ROBOT
    hardware = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory(PACKAGE), "launch", "hardware.launch.py")),
        condition=UnlessCondition(use_sim_time)
    )

    rplidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory(PACKAGE), "launch", "rplidar.launch.py")),
        condition=UnlessCondition(use_sim_time)
    )

    oakd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory(PACKAGE), "launch", "oakd.launch.py")),
        condition=UnlessCondition(use_sim_time)
    )

    # SIMULATION
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory(PACKAGE), "launch", "sim.launch.py")),
        condition=IfCondition(use_sim_time)
    )

    # HARDWARE INDEPENDENT
    delay_slam = TimerAction(
        period=5.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(get_package_share_directory(PACKAGE), "launch", "slam.launch.py")),
                # condition=UnlessCondition(use_sim_time)
            )
        ]
    )

    nodes = [
        hardware,
        rplidar,
        oakd,
        
        sim,

        delay_slam
    ]

    return LaunchDescription(ARGUMENTS + nodes)
