from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    serial_port = LaunchConfiguration('serial_port')
    enable_region_monitor = LaunchConfiguration('enable_region_monitor')
    enable_chase = LaunchConfiguration('enable_chase')

    declare_serial_port = DeclareLaunchArgument(
        'serial_port', default_value='/dev/chassis',
        description='STM32 serial device')
    declare_region = DeclareLaunchArgument(
        'enable_region_monitor', default_value='false',
        description='Start standalone region_monitor_node')
    declare_chase = DeclareLaunchArgument(
        'enable_chase', default_value='false',
        description='Start chase calculate_attack_pose node')

    serial_dir = get_package_share_directory('serial_communication')
    red_points_file = os.path.join(serial_dir, 'config', 'red_points.yaml')

    # 优先使用workspace的libserial.so，避免与系统libserial-dev冲突
    serial_lib_dir = os.path.join(
        os.path.dirname(os.path.dirname(serial_dir)), 'lib'
    )

    nodes = [
        SetEnvironmentVariable('LD_LIBRARY_PATH', serial_lib_dir + ':' + os.environ.get('LD_LIBRARY_PATH', '')),
        Node(
            package='serial_communication',
            executable='red',
            name='referee_system_node',
            output='screen',
            parameters=[red_points_file, {
                'serial_port': serial_port,
            }]
        ),
    ]

    # region_monitor 和 chase 默认关闭，需要时通过 launch 参数打开
    try:
        region_dir = get_package_share_directory('pb2025_region_monitor')
        red_region_file = os.path.join(region_dir, 'config', 'red.yaml')
        nodes.append(Node(
            package='pb2025_region_monitor',
            executable='region_monitor_node',
            name='region_monitor_node',
            output='screen',
            condition=IfCondition(enable_region_monitor),
            parameters=[red_region_file]
        ))
    except Exception:
        pass

    try:
        chase_dir = get_package_share_directory('chase')
        chase_params = os.path.join(chase_dir, 'config', 'chase.yaml')
        nodes.append(Node(
            package='chase',
            executable='calculate_attack_pose',
            name='chase',
            output='screen',
            condition=IfCondition(enable_chase),
            parameters=[chase_params],
        ))
    except Exception:
        pass

    return LaunchDescription([
        declare_serial_port,
        declare_region,
        declare_chase,
        *nodes,
    ])
