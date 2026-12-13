import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    nav_launch = os.path.join(
        get_package_share_directory("pb2025_nav_bringup"),
        "launch",
        "rm_navigation_reality_launch.py",
    )
    serial_launch = os.path.join(
        get_package_share_directory("serial_communication"),
        "launch",
        "red.launch.py",
    )

    slam = LaunchConfiguration("slam")
    use_robot_state_pub = LaunchConfiguration("use_robot_state_pub")
    start_serial = LaunchConfiguration("start_serial")
    livox_config_file = LaunchConfiguration("livox_config_file")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "slam",
                default_value="True",
                description="Run SLAM instead of prior-map localization",
            ),
            DeclareLaunchArgument(
                "use_robot_state_pub",
                default_value="True",
                description="Start robot_state_publisher",
            ),
            DeclareLaunchArgument(
                "start_serial",
                default_value="True",
                description="Start the STM32 serial communication node",
            ),
            DeclareLaunchArgument(
                "livox_config_file",
                default_value=os.path.join(
                    get_package_share_directory("pb2025_nav_bringup"),
                    "config",
                    "reality",
                    "mid360_user_config.json",
                ),
                description="Livox MID360 SDK JSON configuration",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(nav_launch),
                launch_arguments={
                    "slam": slam,
                    "use_robot_state_pub": use_robot_state_pub,
                    "livox_config_file": livox_config_file,
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(serial_launch),
                condition=IfCondition(start_serial),
            ),
        ]
    )
