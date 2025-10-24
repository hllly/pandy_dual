from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            output='screen',
            parameters=['config/your_robot.ros2_control.yaml']  # TODO: 指向你的硬件配置
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['se3_intelligent_impedance'],
            output='screen'
        )
    ])
