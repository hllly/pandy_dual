from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('which', default_value='handover'),
        DeclareLaunchArgument('config', default_value=''),
        Node(package='pandy_dual_arm_scenarios', executable=LaunchConfiguration('which'), output='screen',
             parameters=[{'config': LaunchConfiguration('config')}])
    ])
