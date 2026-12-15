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


ARGUMENTS = [
    DeclareLaunchArgument(
        "world",
        default_value="maze.sdf",
        description="Which `.world` or `.sdf` world to load",
    ),
    DeclareLaunchArgument(
        "robot_name",
        default_value="my_robot",
        description="The internal name of the robot in Gazebo",
    )
]

def generate_launch_description():

    # The package this launch and where .world files are stores
    PACKAGE = "robot_bringup" # CHANGE ME

    world = PathJoinSubstitution([FindPackageShare(PACKAGE), 'worlds', LaunchConfiguration('world')])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')]),
            launch_arguments={'gz_args': ['-r -v4 ', world], 'on_exit_shutdown': 'true'}.items()
    )

    # Run the spawner node from the gazebo_ros package. The entity name doesn't really matter if you only have a single robot.
    spawn_entity = Node(
        package='ros_gz_sim', 
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', LaunchConfiguration("robot_name"),

            # XYZ in Meters
            '-x', '0.0',
            '-y', '-1.0',
            '-z', '0.1',

            # Rotation in Radians
            '-R', '0.0',
            '-P', '0.0',
            '-Y', '0.0',
        ],
        output='screen'
    )

    bridge_params = os.path.join(get_package_share_directory(PACKAGE), 'config','gz_bridge.yaml')

    ros_gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            '--ros-args',
            '-p',
            f'config_file:={bridge_params}',
        ]
    )

    # Specifically bridge image topics (for optimization)
    ros_gz_image_bridge = Node(
        package="ros_gz_image",
        executable="image_bridge",
        arguments=[
            # Ex: "/camera/image_raw"
        ]
    )
   
    nodes = [
        gazebo,
        spawn_entity,
        ros_gz_bridge,
        # ros_gz_image_bridge
    ]

    return LaunchDescription(ARGUMENTS + nodes)
