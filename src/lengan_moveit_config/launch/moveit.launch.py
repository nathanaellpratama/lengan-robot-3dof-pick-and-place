"""Tahap 6: Gazebo + kontroler sendi (PID / PID-fuzzy) + MoveIt 2 (move_group) + jembatan FTJ.

    ros2 launch lengan_moveit_config moveit.launch.py                     # Gazebo GUI + RViz MoveIt
    ros2 launch lengan_moveit_config moveit.launch.py gui:=false rviz:=false folder_rekam:=/tmp/x

Alur: MoveIt merencanakan (OMPL + TOTG), mengirim FollowJointTrajectory ke jembatan_ftj, jembatan
memvalidasi lalu meneruskan ke /kontroler_sendi/trajektori. Plugin kontroler tidak diubah.
Rancangan dan batas: docs/penjelasan.md, Tahap 6.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


from lengan_kinematika import skala as SK  # noqa: E402


def generate_launch_description():
    share = get_package_share_directory('lengan_moveit_config')
    urdf = os.path.join(get_package_share_directory('lengan_description'), 'urdf', 'lengan.urdf.xacro')
    mc = (MoveItConfigsBuilder('lengan3dof', package_name='lengan_moveit_config')
          .robot_description(file_path=urdf, mappings={'skala': SK.LABEL})
          .robot_description_semantic(file_path='config/lengan3dof.srdf')
          .robot_description_kinematics(file_path='config/kinematics.yaml')
          .joint_limits(file_path='config/' + SK.berkas_batas_moveit())   # sesuai LENGAN_SKALA
          .trajectory_execution(file_path='config/moveit_controllers.yaml',
                                moveit_manage_controllers=False)
          .planning_pipelines(pipelines=['ompl', 'pilz_totg', 'pilz_ruckig'],
                              default_planning_pipeline='ompl')
          .pilz_cartesian_limits(file_path='config/pilz_cartesian_limits.yaml')
          # robot_description TIDAK dipublikasikan ulang: topik /robot_description dipakai
          # spawner Gazebo (URDF dengan ros2_control dari robot_state_publisher)
          .planning_scene_monitor(publish_robot_description=False,
                                  publish_robot_description_semantic=False)
          .to_moveit_configs())
    sim = {'use_sim_time': True}

    kontrol = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('lengan_kontroler'), 'launch', 'kontrol.launch.py')),
        launch_arguments=[('gui', LaunchConfiguration('gui')), ('rviz', 'false'),
                          ('params_kontroler', LaunchConfiguration('params_kontroler')),
                          ('massa_beban', LaunchConfiguration('massa_beban'))])

    move_group = Node(package='moveit_ros_move_group', executable='move_group', output='screen',
                      parameters=[mc.to_dict(), sim])

    jembatan = Node(package='lengan_moveit', executable='jembatan_ftj', output='screen',
                    parameters=[sim, {'folder_rekam': LaunchConfiguration('folder_rekam')}])

    lantai = Node(package='lengan_moveit', executable='lantai', output='screen', parameters=[sim])

    rviz = Node(package='rviz2', executable='rviz2', output='log',
                arguments=['-d', os.path.join(share, 'rviz', 'moveit.rviz')],
                parameters=[mc.robot_description, mc.robot_description_semantic,
                            mc.robot_description_kinematics, mc.planning_pipelines,
                            mc.joint_limits, sim],
                condition=IfCondition(LaunchConfiguration('rviz')))

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('params_kontroler', default_value=''),
        DeclareLaunchArgument('massa_beban', default_value='0.0'),
        DeclareLaunchArgument('folder_rekam', default_value=''),
        # rviz HARUS sebelum kontrol: launch_arguments include (rviz:=false) menimpa argumen 'rviz'
        # launch ini, jadi kondisi IfCondition harus dievaluasi lebih dulu (kalau tidak, RViz
        # MoveIt tidak pernah jalan). GroupAction ber-scope tidak dipakai karena event handler
        # spawner di kontrol.launch.py lalu kehilangan argumennya.
        rviz, kontrol, move_group, jembatan, lantai,
    ])
