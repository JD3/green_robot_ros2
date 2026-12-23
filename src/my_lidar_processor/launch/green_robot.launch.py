import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    ldlidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ldlidar_stl_ros2'),
                'launch',
                'ld19.launch.py'
            )
        )
    )

    serial_bridge = Node(
        package='my_serial_bridge',
        executable='serial_bridge_node',
        name='my_serial_bridge',
        output='screen'
    )

    lidar_processor = Node(
        package='my_lidar_processor',
        executable='lidar_processor_node',
        name='my_lidar_processor',
        output='screen'
    )

    return LaunchDescription([
        ldlidar_launch,
        serial_bridge,
        lidar_processor
    ])
