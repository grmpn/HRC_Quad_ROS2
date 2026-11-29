import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

PKG = 'body_full_assembly'
URDF = 'body_full_assembly.urdf'


def generate_launch_description():
    share = get_package_share_directory(PKG)
    with open(os.path.join(share, 'urdf', URDF)) as f:
        desc = f.read()
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': desc}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', os.path.join(share, 'config', 'display.rviz')]),
    ])
