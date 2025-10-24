from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg = get_package_share_directory('jerk_scurve_planner')
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=os.path.join(pkg, 'config', 'params.yaml')),
        Node(
            package='jerk_scurve_planner',
            executable='node',
            name='jerk_scurve_planner',
            parameters=[LaunchConfiguration('params')],
            output='screen'
        )
    ])
