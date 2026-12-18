"""RViz2 untuk simulasi yang SUDAH berjalan (misal `konveyor --gui`): RViz berskala + jejak ujung.

    export LENGAN_SKALA=4 ROS_DOMAIN_ID=89 && ros2 launch lengan_pnp rviz.launch.py
    ros2 service call /jejak_ujung/reset std_srvs/srv/Empty          # hapus jejak
    penanda:=true   penanda meja/kubus tahap 7 (hanya cocok untuk pnp.launch.py dengan meja; konveyor: false)
    sel:=konveyor   penanda sel kerja (lantai, pagar, pedestal, konveyor, portal); lantai = tanpa konveyor;
                    tanpa = tidak ada (node sel_rviz, pass visual kedua A7)

ROS_DOMAIN_ID harus sama dengan simulasi (konveyor: --domain, bawaan 89). Hanya membaca topik
(/robot_description, /joint_states, /tf, /clock); tidak mengirim perintah apa pun.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from lengan_pnp import tampilan as TP


def generate_launch_description():
    berkas = os.path.join(get_package_share_directory('lengan_pnp'), 'rviz', 'pnp.rviz')
    p = [{'use_sim_time': True}]
    return LaunchDescription([
        DeclareLaunchArgument('penanda', default_value='false'),
        DeclareLaunchArgument('sel', default_value='konveyor'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', TP.rviz_berskala(berkas)], output='log',
             parameters=p),
        Node(package='lengan_pnp', executable='penanda_rviz', output='screen', parameters=p,
             condition=IfCondition(LaunchConfiguration('penanda'))),
        Node(package='lengan_pnp', executable='jejak_ujung', output='screen', parameters=p),
        Node(package='lengan_pnp', executable='sel_rviz', output='screen',
             parameters=[{'sel': LaunchConfiguration('sel')}]),
    ])
