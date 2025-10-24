from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    left_ns = LaunchConfiguration('left_ns')
    right_ns = LaunchConfiguration('right_ns')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument('left_ns', default_value='arm_left'),
        DeclareLaunchArgument('right_ns', default_value='arm_right'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),

        # 机器人状态发布器（后续将 'robot_description' 参数替换为真实 URDF/Xacro）
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=left_ns,
            name='state_publisher',
            parameters=[{'use_sim_time': use_sim_time,
                         'robot_description': '<robot name="left_placeholder"/>'}]
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=right_ns,
            name='state_publisher',
            parameters=[{'use_sim_time': use_sim_time,
                         'robot_description': '<robot name="right_placeholder"/>'}]
        ),

        # 控制器：为双臂分别启动 joint_state_broadcaster 与轨迹控制器
        Node(
            package='controller_manager',
            executable='spawner',
            namespace=left_ns,
            arguments=['joint_state_broadcaster', '--controller-manager', f'/{left_ns}/controller_manager']
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            namespace=left_ns,
            arguments=['arm_controller', '--controller-manager', f'/{left_ns}/controller_manager']
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            namespace=right_ns,
            arguments=['joint_state_broadcaster', '--controller-manager', f'/{right_ns}/controller_manager']
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            namespace=right_ns,
            arguments=['arm_controller', '--controller-manager', f'/{right_ns}/controller_manager']
        ),

        # 编排器
        Node(
            package='pandy_dual_arm_orchestrator',
            executable='dual_arm_orchestrator',
            output='screen',
            parameters=[{'left_ns': left_ns, 'right_ns': right_ns}]
        ),
    ])
