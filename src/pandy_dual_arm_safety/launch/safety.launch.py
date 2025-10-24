from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=''),
        Node(package='pandy_dual_arm_safety', executable='zone_guard', output='screen',
             parameters=[LaunchConfiguration('config')]),
        Node(package='pandy_dual_arm_safety', executable='ft_guard', output='screen',
             parameters=[LaunchConfiguration('config')]),
    ])
