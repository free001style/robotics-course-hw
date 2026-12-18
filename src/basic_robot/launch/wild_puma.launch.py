"""One world, one robot, one clock. SITL is kept in an interactive terminal."""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def components(context):
    share = Path(get_package_share_directory('basic_robot'))
    paths = [str(share / 'models'), str(share.parent), os.getenv('GZ_SIM_RESOURCE_PATH', '')]
    plugins = [LaunchConfiguration('plugin_dir').perform(context),
               os.getenv('GZ_SIM_SYSTEM_PLUGIN_PATH', '')]
    env = {'GZ_SIM_RESOURCE_PATH': os.pathsep.join(filter(None, paths)),
           'GZ_SIM_SYSTEM_PLUGIN_PATH': os.pathsep.join(filter(None, plugins))}
    flags = ['-s'] if IfCondition(LaunchConfiguration('headless')).evaluate(context) else []
    sim = ExecuteProcess(
        cmd=['gz', 'sim', '-r', '-v', '3', *flags, str(share / 'worlds/lab.sdf')],
        additional_env=env, output='screen', on_exit=[Shutdown(reason='Gazebo closed')])
    description = (share / 'urdf/wild_puma.urdf').read_text(encoding='utf-8')
    state = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        output='screen', parameters=[{'use_sim_time': True, 'publish_frequency': 50.0,
                                      'robot_description': ParameterValue(description, value_type=str)}])
    # '[' is Gazebo -> ROS, ']' is ROS -> Gazebo. No ROS command for a wheel.
    mappings = [
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
        '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
    ] + [f'/arm/j{i}/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double' for i in range(1, 7)]
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        arguments=mappings, output='screen', parameters=[{'use_sim_time': True}],
        on_exit=[Shutdown(reason='Bridge closed')])
    rviz = Node(
        package='rviz2', executable='rviz2', output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
        parameters=[{'use_sim_time': True}], arguments=['-d', str(share / 'rviz/wild_puma.rviz')])
    return [sim, state, bridge, rviz]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false', choices=['true','false']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true','false']),
        DeclareLaunchArgument('plugin_dir', default_value=''),
        OpaqueFunction(function=components),
    ])
