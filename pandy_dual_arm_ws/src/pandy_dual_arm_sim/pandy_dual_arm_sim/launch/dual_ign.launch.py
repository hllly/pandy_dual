from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node

def generate_launch_description():
    # 注意：当前仅为占位，需要将 robot_description 与控制器替换为真实版本。
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='empty'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': '<robot name="dual_arm_placeholder"/>'}])
    ])
