"""Read all encoders using zero-command packets; no motion source or supervisor."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    driver = Node(package='hrc_motor_driver', executable='motor_driver_node', output='screen',
                  parameters=[LaunchConfiguration('config'), LaunchConfiguration('hardware_config'),
                              {'use_sim_time': False, 'calibration_mode': True}])
    gui = ExecuteProcess(cmd=['ros2', 'run', 'hrc_control', 'calibration_node',
                             '--hardware-config', LaunchConfiguration('hardware_config')],
                         output='screen', condition=IfCondition(LaunchConfiguration('gui')))
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('config', default_value=PathJoinSubstitution([
            FindPackageShare('hrc_control'), 'config', 'control.yaml'])),
        DeclareLaunchArgument('hardware_config', default_value=PathJoinSubstitution([
            FindPackageShare('hrc_control'), 'config', 'hardware.yaml'])),
        RegisterEventHandler(OnProcessExit(target_action=driver,
            on_exit=[EmitEvent(event=Shutdown(reason='Calibration driver exited'))])),
        RegisterEventHandler(OnProcessExit(target_action=gui,
            on_exit=[EmitEvent(event=Shutdown(reason='Calibration GUI closed'))])), driver, gui])
