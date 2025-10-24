from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def _expand(context,*args,**kwargs):
    pkg_mv = get_package_share_directory('pandyarm_moveit_config')
    pkg_vis= get_package_share_directory('pandyarm_vision')
    backend  = LaunchConfiguration('backend').perform(context)
    can_if   = LaunchConfiguration('can_interface').perform(context)
    use_apr  = LaunchConfiguration('use_apriltag').perform(context)
    include_hw = LaunchConfiguration('include_hardware').perform(context).lower() in ['1','true','yes']

    nodes = []
    if include_hw:
        nodes.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(pkg_mv,'hardware_with_vision.launch.py')),
          launch_arguments={'backend': backend, 'can_interface': can_if, 'use_apriltag': use_apr}.items()))

    nodes.append(Node(package='pandyarm_vision', executable='tag_to_pose_planner.py', name='tag_to_pose_planner', output='screen'))
    return nodes

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('backend', default_value='pandy'),
        DeclareLaunchArgument('can_interface', default_value='can0'),
        DeclareLaunchArgument('use_apriltag', default_value='true'),
        DeclareLaunchArgument('include_hardware', default_value='true'),
        OpaqueFunction(function=_expand)
    ])
