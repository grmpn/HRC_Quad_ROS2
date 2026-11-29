import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = 'body_full_assembly'
URDF = 'body_full_assembly.urdf'

# Fixed-in-space anchor, handy for a first test so the model doesn't fall over.
ANCHOR = """
  <link name="world"/>
  <joint name="world_anchor" type="fixed">
    <parent link="world"/><child link="base_link"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
  </joint>
"""


def _setup(context):
    share = get_package_share_directory(PKG)
    with open(os.path.join(share, 'urdf', URDF)) as f:
        desc = f.read()
    if LaunchConfiguration('fixed').perform(context).lower() == 'true':
        desc = desc.replace('</robot>', ANCHOR + '</robot>')

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': desc, 'use_sim_time': True}])
    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-topic', 'robot_description', '-name', PKG,
                            '-z', LaunchConfiguration('z').perform(context)])
    clock = Node(package='ros_gz_bridge', executable='parameter_bridge',
                 arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'])
    return [rsp, spawn, clock]


def generate_launch_description():
    share = get_package_share_directory(PKG)
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': '-r empty.sdf'}.items())
    return LaunchDescription([
        DeclareLaunchArgument('fixed', default_value='true',
                              description='Pin base_link to the world (true) or let it fall (false)'),
        DeclareLaunchArgument('z', default_value='0.0', description='Spawn height in metres'),
        # lets Gazebo resolve package://body_full_assembly/meshes/...
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(share)),
        gz,
        OpaqueFunction(function=_setup),
    ])
