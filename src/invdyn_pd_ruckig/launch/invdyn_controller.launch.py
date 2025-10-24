from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg = get_package_share_directory('invdyn_pd_ruckig')
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=os.path.join(pkg, 'config', 'controller.yaml')),

        Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[LaunchConfiguration('params')],
            output='screen',
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['invdyn_controller'],
            output='screen'
        )
    ])
