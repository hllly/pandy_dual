from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg = get_package_share_directory('ibvs_pbvs_handeye')
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=os.path.join(pkg, 'config', 'handeye.yaml')),
        Node(
            package='ibvs_pbvs_handeye',
            executable='handeye_node',
            name='handeye_node',
            output='screen',
            parameters=[LaunchConfiguration('params')],
        )
    ])
