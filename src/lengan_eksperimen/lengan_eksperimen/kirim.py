"""Kirim trajektori satu skenario ke kontroler yang sedang berjalan (untuk dilihat di GUI).

    ros2 launch lengan_kontroler kontrol.launch.py            # terminal 1 (Gazebo GUI)
    ros2 run lengan_eksperimen kirim pnp_kuintik              # terminal 2

Trajektori divalidasi (seluruh titik) sebelum dikirim, lalu mulai pada update berikutnya.
Lengan harus sedang diam di HOME (titik pertama trajektori).
"""
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

from . import skenario as S


def main():
    arg = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    if not arg or arg[0] not in S.SKENARIO:
        print(f'pakai: kirim <skenario>, salah satu dari {list(S.SKENARIO)}')
        sys.exit(1)
    r = S.siapkan(arg[0])
    print(f'{arg[0]}: {r.validasi}')
    if r.traj is None:
        print('skenario ini tanpa gerak (hanya menahan HOME)')
        return
    rclpy.init()
    n = Node('kirim_trajektori')
    pub = n.create_publisher(JointTrajectory, '/kontroler_sendi/trajektori',
                             QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
    t0 = time.time()
    while pub.get_subscription_count() == 0 and time.time() - t0 < 10:
        rclpy.spin_once(n, timeout_sec=0.1)
    if pub.get_subscription_count() == 0:
        print('kontroler_sendi tidak ditemukan (sudah menjalankan kontrol.launch.py?)')
        sys.exit(1)
    msg = JointTrajectory()                 # stamp 0 = mulai pada update berikutnya
    msg.joint_names = ['joint1', 'joint2', 'joint3']
    for p in r.traj.titik:
        pt = JointTrajectoryPoint(positions=[float(x) for x in p.q], velocities=[float(x) for x in p.qd])
        if r.traj.profil == 'kuintik':
            pt.accelerations = [float(x) for x in p.qdd]
        sec = int(np.floor(p.t))
        pt.time_from_start = Duration(sec=sec, nanosec=int(round((p.t - sec) * 1e9)))
        msg.points.append(pt)
    pub.publish(msg)
    rclpy.spin_once(n, timeout_sec=0.5)
    print(f'terkirim: {len(msg.points)} titik, durasi {r.traj.durasi:.3f} s ({r.traj.profil})')
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
