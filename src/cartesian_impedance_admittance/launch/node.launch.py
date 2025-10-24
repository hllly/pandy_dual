from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg = get_package_share_directory('cartesian_impedance_admittance')
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=os.path.join(pkg, 'config', 'node_params.yaml')),
        Node(
            package='cartesian_impedance_admittance',
            executable='cart_imp_node',
            name='cartesian_impedance_admittance_node',
            parameters=[LaunchConfiguration('params')],
            output='screen'
        )
    ])
