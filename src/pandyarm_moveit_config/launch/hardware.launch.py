from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os, xacro

def _expand(context, *args, **kwargs):
  pkg_desc = get_package_share_directory('pandyarm_description')
  pkg_br   = get_package_share_directory('pandyarm_bringup')
  pkg_cfg  = get_package_share_directory('pandyarm_moveit_config')

  backend = LaunchConfiguration('backend').perform(context)  # 可选：pandy 或 canopen
  use_mesh= LaunchConfiguration('use_mesh').perform(context)
  can_if  = LaunchConfiguration('can_interface').perform(context)

  urdf_path = os.path.join(pkg_desc, 'urdf', 'pandyarm_mesh_backend.urdf.xacro')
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

  bring = IncludeLaunchDescription(
    PythonLaunchDescriptionSource(os.path.join(pkg_br, 'launch', 'bringup_combined.launch.py')),
    launch_arguments={
      'backend': backend,
      'use_mesh': use_mesh,
      'can_interface': can_if
    }.items()
  )

  srdf = os.path.join(pkg_cfg, 'srdf', 'pandyarm.srdf')
  kin  = os.path.join(pkg_cfg, 'config', 'kinematics.yaml')
  ompl = os.path.join(pkg_cfg, 'config', 'ompl_planning.yaml')
  jl   = os.path.join(pkg_cfg, 'config', 'joint_limits.yaml')
  traj = os.path.join(pkg_cfg, 'config', 'trajectory_processing.yaml')

  robot_state_publisher = Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
                               parameters=[{'robot_description': robot_description}])

  move_group = Node(package='moveit_ros_move_group', executable='move_group', output='screen',
                    parameters=[
                      {'robot_description': robot_description},
                      {'robot_description_semantic': open(srdf).read()},
                      kin, ompl, jl, traj
                    ])

  return [bring, robot_state_publisher, move_group]

def generate_launch_description():
  return LaunchDescription([
    DeclareLaunchArgument('backend', default_value='pandy'),
    DeclareLaunchArgument('use_mesh', default_value='true'),
    DeclareLaunchArgument('can_interface', default_value='vcan0'),
    OpaqueFunction(function=_expand)
  ])
