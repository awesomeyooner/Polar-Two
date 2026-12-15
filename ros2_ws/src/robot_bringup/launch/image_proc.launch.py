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
    ),
    DeclareLaunchArgument(
        "namespace",
        default_value="",
        description="The namespace that /image_raw and /camera_info are on. For instance, /oakd/right/image_raw, I would pass /oakd/right",
    ),
    DeclareLaunchArgument(
        "node_name",
        default_value="rectify_node",
        description="The name to call the node. Use this if you're using multiple rectify nodes",
    ),
]


def launch_setup(context, *args, **kwargs):

    use_sim_time = LaunchConfiguration("use_sim_time")
    namespace = LaunchConfiguration("namespace").perform(context)
    node_name = LaunchConfiguration("node_name").perform(context)

    rectify_node = Node(
        package="image_proc",
        executable="rectify_node",
        name=node_name,
        namespace=namespace,
        parameters=[{
            "use_sim_time": use_sim_time
        }],
        remappings=[
            ("image",  "image_raw" )
        ]
    )

    nodes = [
        rectify_node
    ]

    return nodes


def generate_launch_description():

    return LaunchDescription(ARGUMENTS + [OpaqueFunction(function=launch_setup)])
