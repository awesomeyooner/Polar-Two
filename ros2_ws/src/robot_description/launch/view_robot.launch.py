import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from ament_index_python.packages import get_package_share_directory


ARGUMENTS = [
    DeclareLaunchArgument(
        "description_file",
        default_value="core.urdf.xacro",
        description="URDF/XACRO description file with the robot.",
    ),
    DeclareLaunchArgument(
        "gui",
        default_value="true",
        description="Start Rviz2 and Joint State Publisher gui automatically \
    with this launch file.",
    ),
    DeclareLaunchArgument(
        "prefix",
        default_value='""',
        description="Prefix of the joint names, useful for \
            multi-robot setup. If changed than also joint names in the controllers' configuration \
            have to be updated.",
    )
]   


def generate_launch_description():

    PACKAGE = "robot_description"

    # Initialize Arguments
    description_file = LaunchConfiguration("description_file")
    gui = LaunchConfiguration("gui")
    prefix = LaunchConfiguration("prefix")

    xacro_file = PathJoinSubstitution([FindPackageShare(PACKAGE), "urdf", description_file])

    # Get URDF via xacro
    robot_description_content = Command(['xacro ', xacro_file, ' prefix:=', prefix])

    # Joint State Publisher GUI
    joint_state_publisher_node = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        condition=IfCondition(gui),
    )

    # Robot State Publisher
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[{"robot_description": robot_description_content}],
    )

    # Rviz Config file
    rviz_config_file = PathJoinSubstitution([FindPackageShare(PACKAGE), "rviz", "default.rviz"])

    # Rviz
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config_file],
        condition=IfCondition(gui),
    )

    nodes = [
        joint_state_publisher_node,
        robot_state_publisher_node,
        rviz_node,
    ]

    return LaunchDescription(ARGUMENTS + nodes)
