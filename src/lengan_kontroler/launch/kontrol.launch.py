"""Gazebo + kontroler sendi (PID + G(q)), start tertahan di pose awal (0, 0.5, -1.0).

    ros2 launch lengan_kontroler kontrol.launch.py                       # GUI
    ros2 launch lengan_kontroler kontrol.launch.py gui:=false params_kontroler:=/path/gain.yaml
    ros2 launch lengan_kontroler kontrol.launch.py massa_beban:=0.2     # beban 0.2 kg di ujung

Trajektori dikirim ke /kontroler_sendi/trajektori (trajectory_msgs/JointTrajectory),
log 1 kHz di /kontroler_sendi/log (lihat docs/penjelasan.md tahap 4).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from lengan_kinematika import skala as SK


def generate_launch_description():
    # berkas parameter kontroler sesuai skala (LENGAN_SKALA): kontroler.yaml atau kontroler_s<s>.yaml
    yaml = os.path.join(get_package_share_directory('lengan_kontroler'), 'config', SK.berkas_kontroler())
    gazebo = os.path.join(get_package_share_directory('lengan_gazebo'), 'launch', 'gazebo.launch.py')
    arg = ['gui', 'rviz', 'q1_awal', 'q2_awal', 'q3_awal', 'params_kontroler', 'massa_beban', 'skala']
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('q1_awal', default_value='0.0'),
        DeclareLaunchArgument('q2_awal', default_value='0.5'),
        DeclareLaunchArgument('q3_awal', default_value='-1.0'),
        DeclareLaunchArgument('params_kontroler', default_value=''),
        DeclareLaunchArgument('massa_beban', default_value='0.0'),
        DeclareLaunchArgument('skala', default_value=SK.LABEL),   # dari LENGAN_SKALA (satu sumber)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gazebo),
            launch_arguments=[(a, LaunchConfiguration(a)) for a in arg] + [
                ('controllers', yaml), ('kontroler', 'kontroler_sendi'), ('mulai_tertahan', 'true')]),
    ])
