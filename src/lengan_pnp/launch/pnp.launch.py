"""Tahap 7: Gazebo + kontroler sendi (PID / PID-fuzzy) + gripper statis + meja + kubus.

    ros2 launch lengan_pnp pnp.launch.py                                   # GUI, gripper, kubus 0.1 kg
    ros2 launch lengan_pnp pnp.launch.py rviz:=true massa_objek:=0.2
    ros2 launch lengan_pnp pnp.launch.py gui:=false gripper:=false objek:=false   # = tahap 4-6

Argumen:
    gripper:=true|false      gripper statis (Xacro lengan_pnp.urdf.xacro); false = model tahap 3-6
    objek:=true|false        kubus 3 cm di zona ambil (model biasa, belum bisa dicengkeram: 7B)
    massa_objek:=<kg>        massa kubus (> 0; bawaan 0.1 kg x s^3)
    meja:=true|false         meja kerja + zona (visual saja)
    tambahan:=<berkas>       potongan SDF (objek + plugin G2 terjadwal), dipakai lengan_pnp.misi
    kamera:=<nama>|x,y,z,x,y,z  pose kamera GUI/foto: pabrik (bawaan, sel + gedung), depan_miring, atas,
                             samping, meja, dekat_*, atau 6 angka (dari -> ke, ukuran skala 1 dikali s)
    foto:=<folder>           mode foto: kamera virtual (Sensors, render tanpa layar) menyimpan PNG 2 Hz
    gui_lengkap:=true        tampilkan juga Entity Tree, Component Inspector, dan toolbar bawaan Gazebo
    rviz:=true               RViz2 (rviz/pnp.rviz, ukuran tampilan dikali s) + penanda meja/kubus + jejak + sel
                             ujung (node jejak_ujung; hapus: ros2 service call /jejak_ujung/reset std_srvs/srv/Empty)
    gui, params_kontroler, massa_beban, q1_awal..q3_awal: sama dengan kontrol.launch.py
    Skala: LENGAN_SKALA (sama dengan Python), diteruskan ke Xacro dan pemilihan berkas kontroler.

Alur start sama dengan lengan_gazebo/gazebo.launch.py + lengan_kontroler/kontrol.launch.py
(keduanya tidak diubah; logikanya disalin karena path Xacro dan world di sana tetap):
Gazebo mulai pause -> robot di-spawn -> spawner --inactive -> mulai_sim.py mengaktifkan
kontroler lalu melepas pause. Meja dan kubus di-spawn sejak awal (Gazebo masih pause).
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from lengan_kinematika import skala as SK
from lengan_pnp import tampilan as TP
from lengan_pnp import tata_letak as TL

KONTROLER = 'kontroler_sendi'


def buat_spawner(context):
    """Sama dengan gazebo.launch.py (mulai_tertahan=true): muat tidak aktif, lalu mulai_sim.py."""
    params = LaunchConfiguration('params_kontroler').perform(context)
    arg = ['joint_state_broadcaster', KONTROLER, '--controller-manager-timeout', '60']
    if params:
        arg += ['-p', params]
    return [Node(package='controller_manager', executable='spawner', output='screen',
                 arguments=arg + ['--inactive']),
            Node(package='lengan_gazebo', executable='mulai_sim.py', output='screen',
                 arguments=['joint_state_broadcaster', KONTROLER])]


def buat_dunia(context):
    """Meja (visual) dan kubus (dinamis) + jembatan pose kubus ke ROS."""
    aksi = []
    if LaunchConfiguration('meja').perform(context) == 'true':
        aksi.append(Node(package='ros_gz_sim', executable='create', output='screen',
                         arguments=['-string', TL.sdf_meja(), '-name', 'meja']))
    if LaunchConfiguration('objek').perform(context) == 'true':
        m = float(LaunchConfiguration('massa_objek').perform(context))
        x, y, z, yaw = TL.pose_kubus_awal()
        aksi += [
            Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-string', TL.sdf_kubus(m), '-name', TL.NAMA_KUBUS,
                            '-x', str(x), '-y', str(y), '-z', str(z), '-Y', str(yaw)]),
            Node(package='ros_gz_bridge', executable='parameter_bridge', name='jembatan_pose_kubus',
                 arguments=[f'{TL.TOPIK_POSE_KUBUS}@geometry_msgs/msg/PoseStamped[gz.msgs.Pose']),
        ]
    return aksi


def sensor_kamera(folder: str, pose: str) -> str:
    """Sistem Sensors + kamera statis di pose kamera GUI; PNG disimpan selama topik dilanggan."""
    return (f'<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">'
            f'<render_engine>ogre2</render_engine></plugin>'
            f'<model name="kamera_foto"><static>true</static><pose>{pose}</pose>'
            f'<link name="l"><sensor name="cam" type="camera"><camera><horizontal_fov>1.05</horizontal_fov>'
            f'<image><width>1280</width><height>800</height></image><clip><near>0.02</near>'
            f'<far>{SK.panjang(40)}</far></clip><save enabled="true"><path>{folder}</path></save></camera>'
            f'<always_on>1</always_on><update_rate>2</update_rate></sensor></link></model>')


# Mode panel HMI (docs/hmi_rancangan.md bagian 6): plugin gz-gui PanelKontrol di dock kanan, hanya panel:=true
PANEL_GUI = ('\n<plugin filename="PanelKontrol" name="Panel kontrol"><gz-gui><title>Panel kontrol</title>'
             '<property type="string" key="state">docked</property>'
             '<property type="double" key="width">300</property></gz-gui></plugin>\n')


def tulis_world(foto: str, tambahan: str = '', kamera: str = '', panel: bool = False, lengkap: bool = False) -> str:
    """World tahap 7 ditulis saat launch (pose kamera bergantung skala). Fisika = lengan.sdf tahap 3."""
    dasar = open(os.path.join(get_package_share_directory('lengan_gazebo'), 'worlds', 'lengan.sdf')).read()
    from ament_index_python.packages import get_package_prefix
    gui = open(os.path.join(get_package_prefix('gz_sim_vendor'), 'opt', 'gz_sim_vendor', 'share', 'gz',
                            'gz-sim8', 'gui', 'gui.config')).read()
    if not lengkap:
        gui = TL.gui_ringkas(gui)
    if panel:
        gui = gui.rstrip() + PANEL_GUI
    pose = TL.pose_kamera(*TL.kamera_dari_teks(kamera))     # nama atau 'x,y,z,x,y,z' (skala 1)
    ekstra = (sensor_kamera(foto, pose) if foto else '') + (open(tambahan).read() if tambahan else '')
    teks = TL.sdf_world(dasar, gui, pose, ekstra)
    f = os.path.join(tempfile.mkdtemp(prefix='lengan_pnp_'), 'lengan_pnp.sdf')
    open(f, 'w').write(teks)
    open(os.path.join(os.path.dirname(f), 'gui.config'), 'w').write(TL.gui_kamera(gui, pose))
    return f


def buat_rviz(context):
    if LaunchConfiguration('rviz').perform(context) != 'true':
        return []
    berkas = os.path.join(get_package_share_directory('lengan_pnp'), 'rviz', 'pnp.rviz')
    return [Node(package='rviz2', executable='rviz2', arguments=['-d', TP.rviz_berskala(berkas)], output='log',
                 parameters=[{'use_sim_time': True}]),
            Node(package='lengan_pnp', executable='penanda_rviz', output='screen',
                 parameters=[{'use_sim_time': True}]),
            Node(package='lengan_pnp', executable='jejak_ujung', output='screen',
                 parameters=[{'use_sim_time': True}]),
            Node(package='lengan_pnp', executable='sel_rviz', output='screen', parameters=[{'sel': 'lantai'}])]


def buat_gazebo(context):
    foto = LaunchConfiguration('foto').perform(context)
    panel = LaunchConfiguration('panel').perform(context) == 'true'
    world = tulis_world(foto, LaunchConfiguration('tambahan').perform(context),
                        LaunchConfiguration('kamera').perform(context), panel,
                        LaunchConfiguration('gui_lengkap').perform(context) == 'true')
    gui = LaunchConfiguration('gui').perform(context) == 'true'
    gz_args = ('' if gui else '-s ') + ('--headless-rendering ' if foto and not gui else '') + '-v 2 ' + world
    if gui:                               # ukuran jendela hanya dibaca dari --gui-config, bukan dari SDF
        gz_args += ' --gui-config ' + os.path.join(os.path.dirname(world), 'gui.config')
    awal = []
    if panel:
        from ament_index_python.packages import get_package_prefix
        lib = os.path.join(get_package_prefix('lengan_panel'), 'lib', 'lengan_panel')
        lama = os.environ.get('GZ_GUI_PLUGIN_PATH', '')
        awal.append(SetEnvironmentVariable('GZ_GUI_PLUGIN_PATH', lib + (os.pathsep + lama if lama else '')))
    return awal + [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())]


def generate_launch_description():
    share = get_package_share_directory('lengan_pnp')
    xacro_file = os.path.join(share, 'urdf', 'lengan_pnp.urdf.xacro')
    controllers = os.path.join(get_package_share_directory('lengan_kontroler'), 'config',
                               SK.berkas_kontroler())
    gui = LaunchConfiguration('gui')

    robot_description = ParameterValue(Command([
        'xacro ', xacro_file,
        ' q1_awal:=', LaunchConfiguration('q1_awal'),
        ' q2_awal:=', LaunchConfiguration('q2_awal'),
        ' q3_awal:=', LaunchConfiguration('q3_awal'),
        ' controllers:=', controllers,
        ' massa_beban:=', LaunchConfiguration('massa_beban'),
        ' gripper:=', LaunchConfiguration('gripper'),
        ' skala:=', SK.LABEL,
    ]), value_type=str)

    # selalu mulai pause (dilepas mulai_sim.py); "-s" = server saja
    gazebo = OpaqueFunction(function=buat_gazebo)

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': robot_description, 'use_sim_time': True}])
    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-topic', 'robot_description', '-name', 'lengan'])
    clock = Node(package='ros_gz_bridge', executable='parameter_bridge',
                 arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'])

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('panel', default_value='false'),
        DeclareLaunchArgument('gui_lengkap', default_value='false',
                              description='true: Entity Tree, Component Inspector, dan toolbar bawaan ditampilkan'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('gripper', default_value='true'),
        DeclareLaunchArgument('objek', default_value='true'),
        DeclareLaunchArgument('massa_objek', default_value=str(SK.massa(0.1))),
        DeclareLaunchArgument('meja', default_value='true'),
        DeclareLaunchArgument('q1_awal', default_value='0.0'),
        DeclareLaunchArgument('q2_awal', default_value='0.5'),
        DeclareLaunchArgument('q3_awal', default_value='-1.0'),
        DeclareLaunchArgument('params_kontroler', default_value=''),
        DeclareLaunchArgument('massa_beban', default_value='0.0'),
        DeclareLaunchArgument('foto', default_value='', description='folder PNG kamera virtual'),
        DeclareLaunchArgument('kamera', default_value=TL.KAMERA_GUI,
                              description="pose kamera: pabrik|depan_miring|atas|samping|meja|dekat_* atau 'x,y,z,x,y,z' "
                                          "(dari, ke; skala 1, dikali s)"),
        DeclareLaunchArgument('tambahan', default_value='',
                              description='berkas potongan SDF (objek + plugin G2) yang disisipkan ke world'),
        OpaqueFunction(function=buat_rviz), gazebo, rsp, spawn, clock, OpaqueFunction(function=buat_dunia),
        RegisterEventHandler(OnProcessExit(target_action=spawn,
                                           on_exit=[OpaqueFunction(function=buat_spawner)])),
    ])
