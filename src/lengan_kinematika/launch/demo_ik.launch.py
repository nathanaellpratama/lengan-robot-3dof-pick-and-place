"""Demo IK di RViz2: ros2 launch lengan_kinematika demo_ik.launch.py x:=0.2 y:=0.1 z:=0.15"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    xacro_file = os.path.join(get_package_share_directory('lengan_description'),
                              'urdf', 'lengan.urdf.xacro')
    rviz_file = os.path.join(get_package_share_directory('lengan_kinematika'),
                             'rviz', 'demo_ik.rviz')
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)
    target = {n: ParameterValue(LaunchConfiguration(n), value_type=float) for n in 'xyz'}

    return LaunchDescription([
        DeclareLaunchArgument('x', default_value='0.20'),
        DeclareLaunchArgument('y', default_value='0.10'),
        DeclareLaunchArgument('z', default_value='0.15'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        Node(package='lengan_kinematika', executable='demo_ik', output='screen',
             parameters=[target]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_file]),
    ])
