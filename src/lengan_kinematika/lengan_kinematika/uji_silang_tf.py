"""Uji silang FK/IK Python dengan TF dari robot_state_publisher.

1. FK: untuk q acak (dalam batas), terbitkan /joint_states, baca TF world->tool0 dan
   world->link3 (= posisi siku), bandingkan dengan fk(q) dan posisi_siku(q).
2. IK: untuk titik target acak, hitung semua solusi IK yang dalam batas, terbitkan
   tiap solusi ke robot_state_publisher, lalu pastikan TF world->tool0 = target.

Prasyarat: robot_state_publisher berjalan dengan model lengan (lihat test/uji_tahap2.sh).
"""
import math
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener

from lengan_kinematika import kinematika as K

TOL = 1e-6  # m (TF mengirim float64, galat seharusnya ~1e-16)


class UjiSilang(Node):
    def __init__(self):
        super().__init__('uji_silang_tf')
        self.pub = self.create_publisher(JointState, 'joint_states', 10)
        self.buf = Buffer()
        self.tl = TransformListener(self.buf, self)

    def tf_untuk(self, q, frames=('tool0',)):
        """Terbitkan q, tunggu TF dengan stempel waktu yang sama, kembalikan posisinya."""
        for _ in range(20):  # RSP membatasi laju terbit (20 Hz); ulangi bila terlewat
            stamp = self.get_clock().now()
            msg = JointState(name=['joint1', 'joint2', 'joint3'], position=[float(v) for v in q])
            msg.header.stamp = stamp.to_msg()
            self.pub.publish(msg)
            batas = time.time() + 0.2
            while time.time() < batas:
                rclpy.spin_once(self, timeout_sec=0.01)
                if all(self.buf.can_transform('world', f, stamp) for f in frames):
                    return [np.array([t.x, t.y, t.z]) for t in (
                        self.buf.lookup_transform('world', f, stamp).transform.translation
                        for f in frames)]
        raise RuntimeError(f'TF untuk q={q} tidak datang')


def main():
    rclpy.init()
    node = UjiSilang()
    rng = np.random.default_rng(7)
    lo = np.array([b[0] for b in K.BATAS])
    hi = np.array([b[1] for b in K.BATAS])

    # tunggu RSP siap
    t0 = time.time()
    while node.count_subscribers('joint_states') == 0 and time.time() - t0 < 5:
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.count_publishers('joint_states') > 1:
        print('PERINGATAN: ada penerbit /joint_states lain; hasil uji akan tercampur. '
              'Matikan joint_state_publisher atau pakai ROS_DOMAIN_ID lain.')

    # ---- 1. FK vs TF
    qs = [np.zeros(3), np.array([1.206, -0.265, 0.745]),
          np.array(lo), np.array(hi)] + list(lo + (hi - lo) * rng.random((50, 3)))
    galat_fk = galat_siku = 0.0
    for q in qs:
        p_tf, siku_tf = node.tf_untuk(q, ('tool0', 'link3'))
        galat_fk = max(galat_fk, float(np.linalg.norm(p_tf - K.fk(q))))
        galat_siku = max(galat_siku, float(np.linalg.norm(siku_tf - K.posisi_siku(q))))
    print(f'[FK]  {len(qs)} pose: galat maks tool0 = {galat_fk:.2e} m, siku = {galat_siku:.2e} m')

    # ---- 2. IK -> TF
    n_target = n_solusi = n_tolak = 0
    galat_ik = 0.0
    contoh = []
    while n_target < 40:
        p = np.array([rng.uniform(-0.4, 0.4), rng.uniform(-0.4, 0.4), rng.uniform(-0.15, 0.5)])
        try:
            valid = [s for s in K.ik_semua(p) if s.dalam_batas]
        except K.DiLuarJangkauan:
            n_tolak += 1
            continue
        if not valid:
            n_tolak += 1
            continue
        n_target += 1
        for s in valid:
            (p_tf,) = node.tf_untuk(s.q)
            e = float(np.linalg.norm(p_tf - p))
            galat_ik = max(galat_ik, e)
            n_solusi += 1
            if len(contoh) < 6:
                contoh.append(f'      p=({p[0]:+.3f},{p[1]:+.3f},{p[2]:+.3f})  {s}  galat TF={e:.1e}')
    print(f'[IK]  {n_target} target terjangkau ({n_tolak} target acak ditolak karena di luar '
          f'jangkauan/batas), {n_solusi} solusi valid diumpankan ke TF: galat maks = {galat_ik:.2e} m')
    print('\n'.join(contoh))

    node.destroy_node()
    rclpy.shutdown()
    lulus = max(galat_fk, galat_siku, galat_ik) < TOL
    print('SEMUA LULUS' if lulus else 'GAGAL')
    sys.exit(0 if lulus else 1)


if __name__ == '__main__':
    main()
