"""Muestra el brazo en RViz2 con sliders para J1-J4.

Uso:
  ros2 launch brazo display.launch.py
  ros2 launch brazo display.launch.py use_rviz:=false   # solo TF + sliders
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('brazo')
    urdf_path = os.path.join(pkg, 'urdf', 'brazo.urdf')
    rviz_path = os.path.join(pkg, 'rviz', 'brazo.rviz')
    with open(urdf_path, encoding='utf-8') as f:
        robot_description = f.read()

    use_gui = LaunchConfiguration('use_gui')
    use_rviz = LaunchConfiguration('use_rviz')

    return LaunchDescription([
        DeclareLaunchArgument('use_gui', default_value='true',
                              description='Abrir sliders joint_state_publisher_gui'),
        DeclareLaunchArgument('use_rviz', default_value='true',
                              description='Abrir RViz2'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
            output='screen',
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            condition=IfCondition(use_gui),
            output='screen',
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            condition=UnlessCondition(use_gui),
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_path],
            condition=IfCondition(use_rviz),
            output='screen',
        ),
    ])
