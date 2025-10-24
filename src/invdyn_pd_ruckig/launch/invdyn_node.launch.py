from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg = get_package_share_directory('invdyn_pd_ruckig')
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=os.path.join(pkg, 'config', 'node_gains.yaml')),
        Node(
            package='invdyn_pd_ruckig',
            executable='invdyn_node',
            name='invdyn_pd_ruckig_node',
            output='screen',
            parameters=[LaunchConfiguration('params')],
        )
    ])
