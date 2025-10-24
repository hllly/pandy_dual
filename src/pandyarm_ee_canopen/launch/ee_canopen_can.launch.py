from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('can_interface', default_value='can0'),
        DeclareLaunchArgument('node_id', default_value='7'),
        Node(package='pandyarm_ee_canopen', executable='gripper_canopen_node.py', output='screen',
             parameters=[{'can_interface':'can0','node_id':7,'max_width_m':0.085,'counts_per_meter':100000.0}])
    ])
