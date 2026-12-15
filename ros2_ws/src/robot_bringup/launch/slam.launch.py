from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import PushRosNamespace, SetRemap
from launch_ros.substitutions import FindPackageShare


ARGUMENTS = [
    DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        choices=["true", "false"],
        description="Whether or not to use sim time. Defaults to False",
    ),
    DeclareLaunchArgument(
        "use_sync",
        default_value="false",
        choices=["true", "false"],
        description="False to use async (most recent scan) or true to use sync (use all scans, but can lag)",
    ),
    DeclareLaunchArgument(
        "params_file",
        default_value="slam_toolbox.yaml",
        description="The .yaml file to pass into slam_toolbox",
    )
]


def generate_launch_description():

    PACKAGE = "robot_bringup"

    use_sim_time = LaunchConfiguration('use_sim_time')

    params_file = PathJoinSubstitution([FindPackageShare(PACKAGE), "config", LaunchConfiguration("params_file")])

    nodes = [
        # Launch Sync if `use_sync == true`
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare("slam_toolbox"), 'launch', 'online_sync_launch.py'])
            ),
            launch_arguments={
                "use_sim_time": use_sim_time,
                "slam_params_file": params_file
            }.items(),
            condition=IfCondition(LaunchConfiguration("use_sync"))
        ),

        # Launch Async if `use_sync == false`
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare("slam_toolbox"), 'launch', 'online_async_launch.py'])
            ),
            launch_arguments={
                "use_sim_time": use_sim_time,
                "slam_params_file": params_file
            }.items(),
            condition=UnlessCondition(LaunchConfiguration("use_sync"))
        )
    ]

    return LaunchDescription(ARGUMENTS + nodes)
