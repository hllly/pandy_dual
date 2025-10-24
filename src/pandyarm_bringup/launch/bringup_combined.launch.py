from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os, xacro

def _expand(context, *args, **kwargs):
    pkg_desc = get_package_share_directory('pandyarm_description')
    pkg_br = get_package_share_directory('pandyarm_bringup')
    urdf_path = os.path.join(pkg_desc, 'urdf', 'pandyarm_mesh_backend.urdf.xacro')
    backend = LaunchConfiguration('backend').perform(context)
    use_mesh = LaunchConfiguration('use_mesh').perform(context)
    can_if = LaunchConfiguration('can_interface').perform(context)
    mappings = dict(backend=backend, use_mesh=use_mesh, can_interface=can_if)

    if backend == 'canopen':
      cfg_dir = os.path.join(pkg_br, 'config', 'ir10_arm')
      mappings.update({
        'bus_config': os.path.join(cfg_dir, 'bus_global.yml'),
        'master_config': os.path.join(cfg_dir, 'master.dcf'),
        'master_bin': os.path.join(cfg_dir, 'master.bin'),
        'can_interface_name': can_if,
        'sync_period_us': '1000',
      })

    robot_description = xacro.process_file(urdf_path, mappings=mappings).toxml()
    controllers_yaml = os.path.join(pkg_br, 'config', 'controllers.yaml')

    cm = Node(package='controller_manager', executable='ros2_control_node',
              parameters=[{'robot_description': robot_description}, controllers_yaml],
              output='screen')

    spawners = [
      Node(package='controller_manager', executable='spawner', arguments=['joint_state_broadcaster']),
      Node(package='controller_manager', executable='spawner', arguments=['arm_controller'])
    ]
    if backend == 'pandy':
      from ament_index_python.packages import get_package_share_directory as gpsd
      spawners.append(Node(package='pandy_tools', executable='safety_manager.py'))

        if backend == 'pandy':
      spawners.extend([
        Node(package='pandy_advanced', executable='enable_manager.py', parameters=[{'protocol_map': os.path.join(pkg_br,'config','pandy_protocol_map.yaml')}]),
        Node(package='pandy_advanced', executable='fault_manager.py', parameters=[{'protocol_map': os.path.join(pkg_br,'config','pandy_protocol_map.yaml')}]),
        Node(package='pandy_advanced', executable='impedance_node.py', parameters=[{'protocol_map': os.path.join(pkg_br,'config','pandy_protocol_map.yaml')}]),
        Node(package='pandy_advanced', executable='hybrid_node.py', parameters=[{'protocol_map': os.path.join(pkg_br,'config','pandy_protocol_map.yaml')}])
      ])
    return [cm] + spawners

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('backend', default_value='pandy'),
        DeclareLaunchArgument('use_mesh', default_value='true'),
        DeclareLaunchArgument('can_interface', default_value='vcan0'),
        OpaqueFunction(function=_expand)
    ])
