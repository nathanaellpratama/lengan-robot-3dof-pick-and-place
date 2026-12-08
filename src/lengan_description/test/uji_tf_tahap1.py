#!/usr/bin/env python3
"""Uji tahap 1: TF world->tool0 dari robot_state_publisher dibanding hitungan tangan.

Prasyarat: robot_state_publisher sedang berjalan dengan model lengan
(lihat uji_tahap1.sh). Skrip ini menerbitkan /joint_states untuk beberapa
pose lalu membaca TF world->tool0.
"""
import math
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener

L1, L2, L3 = 0.10, 0.20, 0.15
TOL = 1e-4  # m

# (q1, q2, q3) -> posisi tool0 yang diharapkan, dihitung tangan dari geometri
POSE = [
    ((0.0, 0.0, 0.0), (L2 + L3, 0.0, L1)),                    # terentang mendatar
    ((0.0, math.pi / 2, 0.0), (0.0, 0.0, L1 + L2 + L3)),      # tegak lurus ke atas
    ((math.pi / 2, 0.0, math.pi / 2), (0.0, L2, L1 + L3)),    # yaw 90°, lengan bawah tegak
    ((math.pi, 0.0, 0.0), (-(L2 + L3), 0.0, L1)),             # yaw 180°
    ((0.0, 0.5, -1.0), ((L2 + L3) * math.cos(0.5), 0.0, L1 + (L2 - L3) * math.sin(0.5))),
]


def main():
    rclpy.init()
    node = Node('uji_tf_tahap1')
    pub = node.create_publisher(JointState, 'joint_states', 10)
    buf = Buffer()
    TransformListener(buf, node)

    gagal = 0
    for q, harap in POSE:
        msg = JointState(name=['joint1', 'joint2', 'joint3'], position=list(q))
        t_akhir = time.time() + 1.0
        while time.time() < t_akhir:  # terbitkan berulang agar TF terbaru pasti memakai q ini
            msg.header.stamp = node.get_clock().now().to_msg()
            pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.05)
        try:
            tr = buf.lookup_transform('world', 'tool0', rclpy.time.Time()).transform.translation
        except Exception as e:  # noqa: BLE001
            print(f'q={q}: TF tidak tersedia ({e})')
            gagal += 1
            continue
        nyata = (tr.x, tr.y, tr.z)
        err = math.dist(nyata, harap)
        ok = err < TOL
        gagal += not ok
        print(f"q=({q[0]:+.3f},{q[1]:+.3f},{q[2]:+.3f})  TF=({nyata[0]:+.4f},{nyata[1]:+.4f},{nyata[2]:+.4f})"
              f"  harap=({harap[0]:+.4f},{harap[1]:+.4f},{harap[2]:+.4f})  galat={err:.2e}  {'LULUS' if ok else 'GAGAL'}")

    node.destroy_node()
    rclpy.shutdown()
    print('SEMUA LULUS' if gagal == 0 else f'{gagal} GAGAL')
    sys.exit(1 if gagal else 0)


if __name__ == '__main__':
    main()
