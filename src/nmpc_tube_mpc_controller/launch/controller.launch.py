from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg = get_package_share_directory('nmpc_tube_mpc_controller')
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=os.path.join(pkg, 'config', 'params.yaml')),
        Node(
            package='nmpc_tube_mpc_controller',
            executable='controller_node',
            name='nmpc_tube_mpc_controller',
            parameters=[LaunchConfiguration('params')],
            output='screen'
        )
    ])
