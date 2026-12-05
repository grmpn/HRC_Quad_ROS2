"""Launch commissioning with exactly one MuJoCo backend."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = LaunchConfiguration('config')
    common = [config, {'use_sim_time': True}]
    nodes = [Node(package='hrc_control', executable='commissioning_node', name='commissioning_node',
                  namespace='/', output='screen', parameters=common + [
                      {'gui': ParameterValue(LaunchConfiguration('gui'), value_type=bool)}]),
             Node(package='hrc_control', executable='safety_node', output='screen', parameters=common)]
    nodes.append(Node(package='hrc_control', executable='sim_node', output='screen',
                      parameters=common + [{'fixed': ParameterValue(LaunchConfiguration('fixed'), value_type=bool),
                                            'viewer': ParameterValue(LaunchConfiguration('viewer'), value_type=bool)}]))
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('config', default_value=PathJoinSubstitution([FindPackageShare('hrc_control'), 'config', 'control.yaml'])),
        DeclareLaunchArgument('fixed', default_value='true'),
        DeclareLaunchArgument('viewer', default_value='false'),
        *[RegisterEventHandler(OnProcessExit(target_action=node,
            on_exit=[EmitEvent(event=Shutdown(reason='Control stack node exited'))])) for node in nodes], *nodes])
