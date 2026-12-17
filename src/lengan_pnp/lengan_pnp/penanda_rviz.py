"""Penanda RViz tahap 7: meja, zona ambil/letak (statis) dan kubus (pose dari Gazebo).

Topik keluaran: /penanda_pnp (visualization_msgs/MarkerArray), frame world.
Pose kubus dibaca dari /model/kubus/pose (jembatan ros_gz di pnp.launch.py); sebelum ada
pesan, kubus digambar di pose awalnya.
"""
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker, MarkerArray

from lengan_eksperimen import skenario as S
from lengan_pnp import tata_letak as TL


def _yaw_ke_quat(yaw):
    import math
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


class Penanda(Node):
    def __init__(self):
        super().__init__('penanda_pnp')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MarkerArray, '/penanda_pnp', qos)
        x, y, z, yaw = TL.pose_kubus_awal()
        self.pose_kubus = (x, y, z, *_yaw_ke_quat(yaw))
        self.create_subscription(PoseStamped, TL.TOPIK_POSE_KUBUS, self._cb, 10)
        self.create_timer(0.1, self.terbitkan)

    def _cb(self, m):
        p, o = m.pose.position, m.pose.orientation
        self.pose_kubus = (p.x, p.y, p.z, o.x, o.y, o.z, o.w)

    def _kotak(self, i, ns, pose, ukuran, rgb, alpha=1.0):
        # float(): konversi pesan ke C menghentikan proses (abort) bila kolom float64 berisi int
        k = Marker()
        k.header.frame_id = 'world'
        k.ns, k.id, k.type, k.action = ns, i, Marker.CUBE, Marker.ADD
        (k.pose.position.x, k.pose.position.y, k.pose.position.z, k.pose.orientation.x,
         k.pose.orientation.y, k.pose.orientation.z, k.pose.orientation.w) = map(float, pose)
        k.scale.x, k.scale.y, k.scale.z = map(float, ukuran)
        k.color.r, k.color.g, k.color.b = map(float, rgb)
        k.color.a = float(alpha)
        return k

    def terbitkan(self):
        sx, sy, sz = TL.MEJA_UKURAN
        mx, my = TL.MEJA_PUSAT
        ma = MarkerArray()
        ma.markers.append(self._kotak(0, 'meja', (mx, my, TL.MEJA_ATAS - sz / 2, 0, 0, 0, 1),
                                      (sx, sy, sz), TL.WARNA_MEJA, 0.6))
        for i, (p, rgb) in enumerate(((S.OBJEK, TL.WARNA_AMBIL), (S.TUJUAN, TL.WARNA_LETAK))):
            q = _yaw_ke_quat(TL.yaw_titik(p))
            ma.markers.append(self._kotak(i, 'zona', (p[0], p[1], TL.MEJA_ATAS + TL.ZONA_TEBAL, *q),
                                          (TL.ZONA_SISI, TL.ZONA_SISI, TL.ZONA_TEBAL), rgb))
        a = TL.SISI_KUBUS
        ma.markers.append(self._kotak(0, 'kubus', self.pose_kubus, (a, a, a), TL.WARNA_KUBUS))
        for m in ma.markers:
            m.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(ma)


def main():
    rclpy.init()
    n = Penanda()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
