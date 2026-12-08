"""Gazebo Harmonic + ros2_control (effort) untuk lengan 3-DOF.

    ros2 launch lengan_gazebo gazebo.launch.py                 # dengan GUI Gazebo
    ros2 launch lengan_gazebo gazebo.launch.py gui:=false      # server saja (uji otomatis)
    ros2 launch lengan_gazebo gazebo.launch.py rviz:=true q2_awal:=0.5 q3_awal:=-1.0

Kontroler: joint_state_broadcaster (-> /joint_states) dan effort_controller
(JointGroupEffortController, perintah torsi [tau1, tau2, tau3] N·m di
/effort_controller/commands, std_msgs/Float64MultiArray).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('lengan_gazebo')
    xacro_file = os.path.join(share, 'urdf', 'lengan_gazebo.urdf.xacro')
    world = os.path.join(share, 'worlds', 'lengan.sdf')
    rviz_file = os.path.join(get_package_share_directory('lengan_description'), 'rviz', 'view.rviz')

    gui = LaunchConfiguration('gui')
    paused = LaunchConfiguration('paused')
    robot_description = ParameterValue(Command([
        'xacro ', xacro_file,
        ' q1_awal:=', LaunchConfiguration('q1_awal'),
        ' q2_awal:=', LaunchConfiguration('q2_awal'),
        ' q3_awal:=', LaunchConfiguration('q3_awal'),
    ]), value_type=str)

    # "-r" = langsung jalan, "-s" = server saja (tanpa GUI)
    gz_args = PythonExpression([
        "('' if '", paused, "' == 'true' else '-r ') + ('' if '", gui,
        "' == 'true' else '-s ') + '-v 2 ", world, "'"])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-topic', 'robot_description', '-name', 'lengan'])

    clock = Node(package='ros_gz_bridge', executable='parameter_bridge',
                 arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'])

    spawner = Node(package='controller_manager', executable='spawner', output='screen',
                   arguments=['joint_state_broadcaster', 'effort_controller',
                              '--controller-manager-timeout', '60'])

    rviz = Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_file],
                parameters=[{'use_sim_time': True}], condition=IfCondition(LaunchConfiguration('rviz')))

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('paused', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('q1_awal', default_value='0.0'),
        DeclareLaunchArgument('q2_awal', default_value='0.0'),
        DeclareLaunchArgument('q3_awal', default_value='0.0'),
        gazebo, rsp, spawn, clock, rviz,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[spawner])),
    ])
