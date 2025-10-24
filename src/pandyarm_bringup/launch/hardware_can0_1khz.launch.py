from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os, xacro

def _expand(context, *args, **kwargs):
    pkg_desc = get_package_share_directory('pandyarm_description')
    pkg_br   = get_package_share_directory('pandyarm_bringup')
    urdf_path = os.path.join(pkg_desc, 'urdf', 'pandyarm_mesh_backend.urdf.xacro')
    robot_description = xacro.process_file(urdf_path, mappings=dict(backend='pandy', use_mesh='true', can_interface='can0')).toxml()
    controllers_yaml = os.path.join(pkg_br, 'config', 'controllers_1khz.yaml')
    cm = Node(package='controller_manager', executable='ros2_control_node',
              parameters=[{'robot_description': robot_description}, controllers_yaml],
              output='screen')
    spawners = [
      Node(package='pandy_advanced', executable='enable_manager.py', parameters=[{'protocol_map': os.path.join(pkg_br,'config','pandy_protocol_map.yaml')}]),
      Node(package='pandy_advanced', executable='fault_manager.py', parameters=[{'protocol_map': os.path.join(pkg_br,'config','pandy_protocol_map.yaml')}]),
      Node(package='pandy_advanced', executable='impedance_node.py', parameters=[{'protocol_map': os.path.join(pkg_br,'config','pandy_protocol_map.yaml')}]),
      Node(package='pandy_advanced', executable='hybrid_node.py', parameters=[{'protocol_map': os.path.join(pkg_br,'config','pandy_protocol_map.yaml')}]),

      Node(package='controller_manager', executable='spawner', arguments=['joint_state_broadcaster']),
      Node(package='controller_manager', executable='spawner', arguments=['arm_controller']),
      Node(package='pandy_tools', executable='safety_manager.py'),
      Node(package='pandy_tools', executable='diagnostics.py')
    ]
    return [cm]+spawners

def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=_expand)])
