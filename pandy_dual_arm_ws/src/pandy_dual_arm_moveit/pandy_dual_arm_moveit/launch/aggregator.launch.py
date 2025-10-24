from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import subprocess

def _gen_srdf(context, *args, **kwargs):
    params = LaunchConfiguration('params').perform(context)
    out = '/tmp/both_arms.srdf'
    cmd = ['ros2','run','pandy_dual_arm_moveit','srdf_gen','--params',params,'--out',out]
    try:
        subprocess.check_call(cmd)
    except Exception as e:
        print('SRDF generation failed:', e)
    return [Node(package='moveit_ros_move_group', executable='move_group', output='screen',
                 parameters=[{'robot_description_semantic': open(out).read()}])]

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=''),
        DeclareLaunchArgument('left_ns', default_value='arm_left'),
        DeclareLaunchArgument('right_ns', default_value='arm_right'),
        OpaqueFunction(function=_gen_srdf)
    ])
