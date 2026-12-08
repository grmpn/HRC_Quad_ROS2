"""Launch one selectable RL policy, supervisor and hardware or MuJoCo backend."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sim = LaunchConfiguration('sim')
    common = [LaunchConfiguration('config'), {'use_sim_time': ParameterValue(sim, value_type=bool)}]
    nodes = [
        # Fully specify name/namespace so launch overrides use a node-specific YAML key.
        Node(package='hrc_control', executable='rl_policy_node', name='rl_policy_node', namespace='/', output='screen',
             parameters=common + [{'policy': LaunchConfiguration('policy'),
                                   'gui': ParameterValue(LaunchConfiguration('gui'), value_type=bool),
                                   'policy_path': ParameterValue(LaunchConfiguration('policy_path'), value_type=str)}]),
        Node(package='hrc_control', executable='safety_node', output='screen', parameters=common),
        Node(package='hrc_control', executable='sim_node', output='screen', condition=IfCondition(sim),
             parameters=common + [{'fixed': ParameterValue(LaunchConfiguration('fixed'), value_type=bool),
                                   'viewer': ParameterValue(LaunchConfiguration('viewer'), value_type=bool)}]),
        Node(package='hrc_motor_driver', executable='motor_driver_node', output='screen',
             condition=UnlessCondition(sim), parameters=common + [LaunchConfiguration('hardware_config'),
                                                                 {'calibration_mode': False}]),
    ]
    return LaunchDescription([
        DeclareLaunchArgument('policy', default_value='domain_randomized',
                              description='Bundled initial, domain_randomized (mild), or domain_randomized_aggressive policy'),
        DeclareLaunchArgument('policy_path', default_value='',
                              description='Absolute compatible ONNX path; overrides policy'),
        DeclareLaunchArgument('sim', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false'],
                              description='Open policy loading, velocity and arming controls'),
        DeclareLaunchArgument('fixed', default_value='true'),
        DeclareLaunchArgument('viewer', default_value='false'),
        DeclareLaunchArgument('config', default_value=PathJoinSubstitution(
            [FindPackageShare('hrc_control'), 'config', 'control.yaml'])),
        DeclareLaunchArgument('hardware_config', default_value=PathJoinSubstitution(
            [FindPackageShare('hrc_control'), 'config', 'hardware.yaml'])),
        *[RegisterEventHandler(OnProcessExit(target_action=node, on_exit=[
            EmitEvent(event=Shutdown(reason='RL control stack node exited'))])) for node in nodes],
        *nodes,
    ])
