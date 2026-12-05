"""Launch idle commissioning with the gated physical backend."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    common = [LaunchConfiguration('config'), {'use_sim_time': False}]
    nodes = [Node(package='hrc_control', executable='commissioning_node', name='commissioning_node',
                  namespace='/', output='screen', parameters=common + [
                      {'gui': ParameterValue(LaunchConfiguration('gui'), value_type=bool)}]),
             Node(package='hrc_control', executable='safety_node', output='screen', parameters=common)]
    nodes.append(Node(package='hrc_motor_driver', executable='motor_driver_node', output='screen',
                      parameters=common + [LaunchConfiguration('hardware_config'), {'calibration_mode': False}]))
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('config', default_value=PathJoinSubstitution([FindPackageShare('hrc_control'), 'config', 'control.yaml'])),
        DeclareLaunchArgument('hardware_config', default_value=PathJoinSubstitution([FindPackageShare('hrc_control'), 'config', 'hardware.yaml'])),
        *[RegisterEventHandler(OnProcessExit(target_action=node,
            on_exit=[EmitEvent(event=Shutdown(reason='Control stack node exited'))])) for node in nodes], *nodes])
