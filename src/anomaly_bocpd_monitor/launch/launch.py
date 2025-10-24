from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg = get_package_share_directory('anomaly_bocpd_monitor')
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=os.path.join(pkg, 'config', 'params.yaml')),
        Node(
            package='anomaly_bocpd_monitor',
            executable='node',
            name='anomaly_bocpd_monitor',
            parameters=[LaunchConfiguration('params')],
            output='screen'
        )
    ])
