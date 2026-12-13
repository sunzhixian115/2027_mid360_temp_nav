# Copyright 2025 Lihan Chen
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.


import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.logging import get_logger
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml

# CPU 0-3 为性能核，4-11 为能效核，12-13 为低功耗核（不分配）
NAV_CPUS = ["taskset -c 0-5"]
AUX_CPUS = ["taskset -c 6-11"]


def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory("pb2025_nav_bringup")
    launch_dir = os.path.join(bringup_dir, "launch")

    # MVS bundles an old libusb that is incompatible with the system PCL.
    prefer_system_libraries = SetEnvironmentVariable(
        "LD_LIBRARY_PATH",
        [
            "/lib/x86_64-linux-gnu:/usr/lib/x86_64-linux-gnu:",
            EnvironmentVariable("LD_LIBRARY_PATH", default_value=""),
        ],
    )
    # PCL is linked against the system libusb. MVS prepends an older ABI-incompatible copy.
    existing_preload = os.environ.get("LD_PRELOAD", "")
    system_libusb = "/lib/x86_64-linux-gnu/libusb-1.0.so.0"
    prefer_system_libusb = SetEnvironmentVariable(
        "LD_PRELOAD",
        system_libusb + (" " + existing_preload if existing_preload else ""),
    )

    # Create the launch configuration variables
    namespace = LaunchConfiguration("namespace")
    slam = LaunchConfiguration("slam")
    world = LaunchConfiguration("world")
    map_yaml_file = LaunchConfiguration("map")
    prior_pcd_file = LaunchConfiguration("prior_pcd_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")
    autostart = LaunchConfiguration("autostart")
    use_composition = LaunchConfiguration("use_composition")
    use_respawn = LaunchConfiguration("use_respawn")
    rviz_config_file = LaunchConfiguration("rviz_config_file")
    use_robot_state_pub = LaunchConfiguration("use_robot_state_pub")
    use_rviz = LaunchConfiguration("use_rviz")
    tf_diagnostics = LaunchConfiguration("tf_diagnostics")
    livox_config_file = LaunchConfiguration("livox_config_file")

    # Declare the launch arguments
    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace",
        default_value="",
        description="Top-level namespace",
    )

    declare_slam_cmd = DeclareLaunchArgument(
        "slam",
        default_value="False",
        description="Whether run a SLAM. If True, it will disable small_gicp and send static tf (map->odom)",
    )

    declare_world_cmd = DeclareLaunchArgument(
        "world",
        default_value="rmul_2024",
        description="Select world: 'rmul_2024' or 'rmuc_2024' (map file share the same name as the this parameter)",
    )

    declare_map_yaml_cmd = DeclareLaunchArgument(
        "map",
        default_value=[
            TextSubstitution(text=os.path.join(bringup_dir, "map", "reality", "")),
            world,
            TextSubstitution(text=".yaml"),
        ],
        description="Full path to map file to load",
    )

    declare_prior_pcd_file_cmd = DeclareLaunchArgument(
        "prior_pcd_file",
        default_value=[
            TextSubstitution(text=os.path.join(bringup_dir, "pcd", "reality", "")),
            world,
            TextSubstitution(text=".pcd"),
        ],
        description="Full path to prior pcd file to load",
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="False",
        description="Use simulation (Gazebo) clock if True",
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(
            bringup_dir, "config", "reality", "nav2_params.yaml"
        ),
        description="Full path to the ROS2 parameters file to use for all launched nodes",
    )

    declare_livox_config_file_cmd = DeclareLaunchArgument(
        "livox_config_file",
        default_value=os.path.join(
            bringup_dir, "config", "reality", "mid360_user_config.json"
        ),
        description="Livox MID360 SDK JSON configuration",
    )

    declare_autostart_cmd = DeclareLaunchArgument(
        "autostart",
        default_value="true",
        description="Automatically startup the nav2 stack",
    )

    declare_use_composition_cmd = DeclareLaunchArgument(
        "use_composition",
        default_value="True",
        description="Whether to use composed bringup",
    )

    declare_use_respawn_cmd = DeclareLaunchArgument(
        "use_respawn",
        default_value="False",
        description="Whether to respawn if a node crashes. Applied when composition is disabled.",
    )

    declare_use_robot_state_pub_cmd = DeclareLaunchArgument(
        "use_robot_state_pub",
        default_value="False",
        description="Whether to start the robot state publisher",
    )

    declare_rviz_config_file_cmd = DeclareLaunchArgument(
        "rviz_config_file",
        default_value=os.path.join(bringup_dir, "rviz", "nav2_default_view.rviz"),
        description="Full path to the RVIZ config file to use",
    )

    declare_use_rviz_cmd = DeclareLaunchArgument(
        "use_rviz", default_value="True", description="Whether to start RVIZ"
    )

    declare_tf_diagnostics_cmd = DeclareLaunchArgument(
        "tf_diagnostics",
        default_value="True",
        description="Run one-shot TF connectivity diagnostics after startup",
    )

    # Create our own temporary YAML files that include substitutions

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites={},
            convert_types=True,
        ),
        allow_substs=True,
    )

    start_robot_state_publisher_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, "robot_state_publisher_launch.py")
        ),
        # NOTE: This startup file is only used when the navigation module is standalone
        condition=IfCondition(use_robot_state_pub),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
        }.items(),
    )

    start_livox_ros_driver2_node = Node(
        package="livox_ros_driver2",
        executable="livox_ros_driver2_node",
        name="livox_ros_driver2",
        output="screen",
        namespace=namespace,
        parameters=[configured_params, {"user_config_path": livox_config_file}],
        prefix=NAV_CPUS,
    )

    rviz_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "rviz_launch.py")),
        condition=IfCondition(use_rviz),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
            "rviz_config": rviz_config_file,
        }.items(),
    )

    bringup_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "bringup_launch.py")),
        launch_arguments={
            "namespace": namespace,
            "slam": slam,
            "map": map_yaml_file,
            "prior_pcd_file": prior_pcd_file,
            "use_sim_time": use_sim_time,
            "params_file": params_file,
            "autostart": autostart,
            "use_composition": use_composition,
            "use_respawn": use_respawn,
        }.items(),
    )

    joy_teleop_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "joy_teleop_launch.py")),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
            "joy_config_file": params_file,
        }.items(),
    )

    def configure_map_to_odom(context):
        if LaunchConfiguration("slam").perform(context).lower() in ("true", "1", "yes"):
            return []
        pcd_path = LaunchConfiguration("prior_pcd_file").perform(context)
        if not os.path.isfile(pcd_path):
            get_logger().warning(
                "[navigation] prior PCD does not exist: %s. "
                "Using identity map -> odom fallback, so global relocalization is disabled. "
                "Pass prior_pcd_file:=<matching.pcd> to restore relocalization." % pcd_path
            )
            return [
                Node(
                    package="tf2_ros",
                    executable="static_transform_publisher",
                    name="static_map_to_odom_fallback",
                    arguments=[
                        "--x", "0.0",
                        "--y", "0.0",
                        "--z", "0.0",
                        "--roll", "0.0",
                        "--pitch", "0.0",
                        "--yaw", "0.0",
                        "--frame-id", "map",
                        "--child-frame-id", "odom",
                    ],
                    output="screen",
                    prefix=AUX_CPUS,
                )
            ]

        get_logger().info(
            "[navigation] using prior PCD for map -> odom relocalization: %s" % pcd_path
        )
        return []

    configure_map_to_odom_cmd = OpaqueFunction(function=configure_map_to_odom)

    tf_diagnostic_cmd = TimerAction(
        period=8.0,
        condition=IfCondition(tf_diagnostics),
        actions=[
            ExecuteProcess(
                cmd=[
                    "bash",
                    "-lc",
                    "echo '[navigation] TF diagnostic (each query runs for 4s)'; "
                    "echo '[navigation] /tf publishers:'; "
                    "ros2 topic info /tf --verbose 2>/dev/null | grep -E 'Publisher count|Node name' || true; "
                    "for pair in 'map odom' 'odom base_footprint' 'odom gimbal_yaw_fake' 'map gimbal_yaw_fake'; do "
                    "set -- $pair; echo \"--- $1 -> $2 ---\"; "
                    "timeout 4s ros2 run tf2_ros tf2_echo $1 $2 || true; "
                    "done",
                ],
                output="screen",
            )
        ],
    )

    ld = LaunchDescription()
    ld.add_action(prefer_system_libraries)
    ld.add_action(prefer_system_libusb)

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_slam_cmd)
    ld.add_action(declare_world_cmd)
    ld.add_action(declare_map_yaml_cmd)
    ld.add_action(declare_prior_pcd_file_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_livox_config_file_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_composition_cmd)
    ld.add_action(declare_rviz_config_file_cmd)
    ld.add_action(declare_use_robot_state_pub_cmd)
    ld.add_action(declare_use_rviz_cmd)
    ld.add_action(declare_tf_diagnostics_cmd)
    ld.add_action(declare_use_respawn_cmd)

    # Add the actions to launch all of the navigation nodes
    ld.add_action(configure_map_to_odom_cmd)
    ld.add_action(start_robot_state_publisher_cmd)
    ld.add_action(start_livox_ros_driver2_node)
    ld.add_action(bringup_cmd)
    ld.add_action(joy_teleop_cmd)
    ld.add_action(rviz_cmd)
    ld.add_action(tf_diagnostic_cmd)

    return ld
