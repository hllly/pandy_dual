from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('left_ns', default_value='arm_left'),
        DeclareLaunchArgument('right_ns', default_value='arm_right'),
        Node(package='pandy_dual_arm_orchestrator', executable='dual_arm_orchestrator', output='screen',
             parameters=['/tmp/orchestrator.yaml', {'left_ns': LaunchConfiguration('left_ns'), 'right_ns': LaunchConfiguration('right_ns')}])
    ])
