"""Jejak ujung lengan untuk RViz2 (cabang visual, V5): garis kuning LINE_STRIP dari FK.

Membaca /joint_states, menghitung posisi tool0 dengan lengan_kinematika.kinematika.fk (skala dari
LENGAN_SKALA, sama dengan Python lain), lalu menerbitkan visualization_msgs/Marker di /jejak_ujung
(frame world). Hanya membaca; kontroler dan trajektori tidak disentuh.

    ros2 run lengan_pnp jejak_ujung --ros-args -p maks_titik:=3000
    ros2 service call /jejak_ujung/reset std_srvs/srv/Empty     # hapus jejak

Parameter:
    maks_titik (int, 4000)        titik terbanyak; titik tertua dibuang (FIFO)
    jarak_min  (double, 0.001 x s) titik baru hanya bila ujung berpindah sejauh ini (m)
    laju       (double, 10)       Hz penerbitan marker saat jejak berubah (tanpa perubahan: ulang tiap ~1 s)
    tebal      (double, 0.003 x s) lebar garis (m)
"""
from __future__ import annotations

from collections import deque

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Point
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Empty
from visualization_msgs.msg import Marker

from lengan_kinematika import kinematika as K
from lengan_kinematika import skala as SK

SENDI = ('joint1', 'joint2', 'joint3')


class Jejak:
    """Penyimpan titik jejak tanpa ROS (diuji pytest)."""

    def __init__(self, maks_titik: int, jarak_min: float):
        self.titik = deque(maxlen=max(2, int(maks_titik)))
        self.jarak_min2 = float(jarak_min) ** 2

    def tambah(self, p) -> bool:
        p = (float(p[0]), float(p[1]), float(p[2]))
        if self.titik:
            q = self.titik[-1]
            if (p[0] - q[0]) ** 2 + (p[1] - q[1]) ** 2 + (p[2] - q[2]) ** 2 < self.jarak_min2:
                return False
        self.titik.append(p)
        return True

    def reset(self):
        self.titik.clear()


class NodeJejak(Node):
    def __init__(self):
        super().__init__('jejak_ujung')
        maks = self.declare_parameter('maks_titik', 4000).value
        jarak = self.declare_parameter('jarak_min', SK.panjang(0.001)).value
        laju = self.declare_parameter('laju', 10.0).value
        self.tebal = self.declare_parameter('tebal', SK.panjang(0.003)).value
        self.jejak = Jejak(maks, jarak)
        self.berubah = True
        self.ulang = max(1, int(round(laju)))    # terbitkan ulang tiap ~1 s walau diam (RViz yang baru bergabung)
        self.hitung = 0
        self.pub = self.create_publisher(Marker, '/jejak_ujung', 10)
        self.create_subscription(JointState, '/joint_states', self._cb, 50)
        self.create_service(Empty, '/jejak_ujung/reset', self._reset)
        self.create_timer(1.0 / laju, self._terbit)

    def _cb(self, m: JointState):
        try:
            q = [m.position[m.name.index(n)] for n in SENDI]
        except ValueError:
            return
        if self.jejak.tambah(K.fk(q)):
            self.berubah = True

    def _reset(self, _req, res):
        self.jejak.reset()
        self.berubah = True
        self.get_logger().info('jejak dihapus')
        return res

    def _terbit(self):
        self.hitung += 1
        if not self.berubah and self.hitung % self.ulang:
            return
        self.berubah = False
        k = Marker()
        k.header.frame_id = 'world'
        k.header.stamp = self.get_clock().now().to_msg()
        k.ns, k.id, k.type = 'jejak_ujung', 0, Marker.LINE_STRIP
        k.action = Marker.ADD if len(self.jejak.titik) >= 2 else Marker.DELETE
        k.pose.orientation.w = 1.0
        k.scale.x = float(self.tebal)
        k.color.r, k.color.g, k.color.b, k.color.a = 1.0, 0.85, 0.0, 1.0
        k.points = [Point(x=p[0], y=p[1], z=p[2]) for p in self.jejak.titik]
        self.pub.publish(k)


def main(args=None):
    rclpy.init(args=args)
    n = NodeJejak()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):     # Ctrl-C / launch dihentikan
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
