import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration, Command
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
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


ARGUMENTS = [
    DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        choices=["true", "false"],
        description="Whether or not to use sim time. Defaults to False",
    )
]


def launch_setup(context, *args, **kwargs):

    use_sim_time = LaunchConfiguration("use_sim_time")

    depth_proc_node = Node(
        package="depth_image_proc",
        executable="point_cloud_xyzrgb_node",
        # name="",
        namespace="/oak",
        parameters=[{
            "use_sim_time": use_sim_time
        }],
        remappings=[
            ("depth_registered/image_rect", "stereo/image_rect"),
            ("rgb/image_rect_color",  "rgb/image_rect" ),
            ("rgb/camera_info", "rgb/camera_info"),
            # ("points", "points")
        ]
    )
    
    nodes = [
        depth_proc_node
    ]

    return nodes


def generate_launch_description():

    return LaunchDescription(ARGUMENTS + [OpaqueFunction(function=launch_setup)])
