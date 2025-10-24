from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import PushRosNamespace
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    left_ns = LaunchConfiguration('left_ns'); right_ns = LaunchConfiguration('right_ns')
    use_sim_time = LaunchConfiguration('use_sim_time')
    left_param = LaunchConfiguration('left_params'); right_param = LaunchConfiguration('right_params')
    user_pkg = LaunchConfiguration('user_bringup_pkg'); user_file = LaunchConfiguration('user_bringup_file')
    user_bringup = PathJoinSubstitution([get_package_share_directory(user_pkg), 'launch', user_file])
    left = GroupAction([PushRosNamespace(left_ns),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(user_bringup),
            launch_arguments={'use_sim_time': use_sim_time, 'robot_params_file': left_param}.items())])
    right = GroupAction([PushRosNamespace(right_ns),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(user_bringup),
            launch_arguments={'use_sim_time': use_sim_time, 'robot_params_file': right_param}.items())])
    return LaunchDescription([
        DeclareLaunchArgument('left_ns', default_value='arm_left'),
        DeclareLaunchArgument('right_ns', default_value='arm_right'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('left_params', default_value=''),
        DeclareLaunchArgument('right_params', default_value=''),
        DeclareLaunchArgument('user_bringup_pkg', default_value='se3_intelligent_impedance'),
        DeclareLaunchArgument('user_bringup_file', default_value='se3_int_impedance.launch.py'),
        left, right
    ])
