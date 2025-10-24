from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import PushRosNamespace, Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    left_ns = LaunchConfiguration('left_ns')
    right_ns = LaunchConfiguration('right_ns')
    use_sim_time = LaunchConfiguration('use_sim_time')
    left_param = LaunchConfiguration('left_params')
    right_param = LaunchConfiguration('right_params')
    user_bringup_pkg = LaunchConfiguration('user_bringup_pkg')
    user_bringup_file = LaunchConfiguration('user_bringup_file')
    safety_cfg = LaunchConfiguration('safety_config')
    scenario = LaunchConfiguration('scenario')
    scenario_cfg = LaunchConfiguration('scenario_config')

    user_bringup = PathJoinSubstitution([get_package_share_directory(user_bringup_pkg), 'launch', user_bringup_file])

    left = GroupAction([
        PushRosNamespace(left_ns),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(user_bringup),
            launch_arguments={'use_sim_time': use_sim_time, 'robot_params_file': left_param}.items())
    ])
    right = GroupAction([
        PushRosNamespace(right_ns),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(user_bringup),
            launch_arguments={'use_sim_time': use_sim_time, 'robot_params_file': right_param}.items())
    ])

    orchestrator = Node(package='pandy_dual_arm_orchestrator', executable='dual_arm_orchestrator', output='screen',
                        parameters=[{'left_ns': left_ns, 'right_ns': right_ns, 'timeout_sec': 90.0,
                                     'time_align_mode': 'delay', 'time_align_delay_sec': 0.02,
                                     'max_joint_velocity': 1.0, 'enable_velocity_scale_topic': True}])

    safety = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        PathJoinSubstitution([get_package_share_directory('pandy_dual_arm_safety'),'launch','safety.launch.py'])),
        launch_arguments={'config': safety_cfg}.items())

    scn = Node(package='pandy_dual_arm_scenarios', executable=scenario, output='screen',
               parameters=[{'config': scenario_cfg}])

    return LaunchDescription([
        DeclareLaunchArgument('left_ns', default_value='arm_left'),
        DeclareLaunchArgument('right_ns', default_value='arm_right'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('left_params', default_value=''),
        DeclareLaunchArgument('right_params', default_value=''),
        DeclareLaunchArgument('user_bringup_pkg', default_value='se3_intelligent_impedance'),
        DeclareLaunchArgument('user_bringup_file', default_value='se3_int_impedance.launch.py'),
        DeclareLaunchArgument('safety_config', default_value=''),
        DeclareLaunchArgument('scenario', default_value='handover'),
        DeclareLaunchArgument('scenario_config', default_value=''),
        left, right, orchestrator, safety, scn
    ])
