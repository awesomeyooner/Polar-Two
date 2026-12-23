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

from launch_ros.actions import Node, ComposableNodeContainer
from launch_ros.descriptions import ComposableNode, ParameterFile
from launch_ros.substitutions import FindPackageShare

import xacro


PACKAGE = "robot_bringup"

ARGUMENTS = [

]

# Source code found here
# https://github.com/luxonis/depthai-ros/blob/v3-jazzy/depthai_ros_driver/launch/driver.launch.py

def generate_launch_description():

    driver_node = ComposableNodeContainer(
            name=f"oak_container",
            namespace="",
            package="rclcpp_components",
            executable="component_container",
            composable_node_descriptions=[
                ComposableNode(
                    package="depthai_ros_driver_v3",
                    plugin="depthai_ros_driver::Driver",
                    name="oak",
                    namespace="",
                    parameters=[
                        os.path.join(get_package_share_directory(PACKAGE),'config','oakd.yaml')
                    ],
                )
            ],
            output="both",
        )

    nodes = [
        driver_node
    ]

    return LaunchDescription(ARGUMENTS + nodes)
