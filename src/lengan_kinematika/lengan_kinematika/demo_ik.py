"""Demo IK di RViz2: lengan bergantian menunjukkan setiap solusi IK yang valid
untuk satu titik target (bola hijau, diam di tempat). Bola merah = target tidak
terjangkau.

Ganti target saat berjalan:
    ros2 param set /demo_ik x 0.10
"""
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker, MarkerArray

from lengan_kinematika import kinematika as K

T_GERAK = 1.5   # s, interpolasi linear antar-solusi (hanya animasi, bukan trajektori tahap 4)
T_DIAM = 3.0    # s, diam di tiap solusi


class DemoIK(Node):
    def __init__(self):
        super().__init__('demo_ik')
        self.declare_parameter('x', 0.20)
        self.declare_parameter('y', 0.10)
        self.declare_parameter('z', 0.15)
        self.pub_js = self.create_publisher(JointState, 'joint_states', 10)
        self.pub_mk = self.create_publisher(MarkerArray, 'target_ik', 10)
        self.q = [0.0, 0.5, -1.0]
        self.solusi: list[K.SolusiIK] = []
        self.pesan = ''
        self.idx = 0
        self.bergerak = False
        self.t_mulai = self.get_clock().now()
        self.q_awal = list(self.q)
        self.add_post_set_parameters_callback(lambda _: self.hitung())
        self.hitung()
        self.create_timer(1 / 30, self.langkah)

    def target(self):
        return [self.get_parameter(n).value for n in ('x', 'y', 'z')]

    def hitung(self):
        p = self.target()
        try:
            semua = K.ik_semua(p, q1_ref=self.q[0])
            self.solusi = [s for s in semua if s.dalam_batas]
            if not self.solusi:
                raise K.DiLuarBatasSendi('semua solusi melanggar batas sendi')
            self.pesan = ''
        except K.IKError as e:
            self.solusi = []
            self.pesan = str(e)
        self.get_logger().info(
            f'target ({p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f}) m: ' +
            (f'{len(self.solusi)} solusi valid\n  ' + '\n  '.join(map(str, self.solusi))
             if self.solusi else f'TIDAK TERJANGKAU: {self.pesan}'))
        self.idx = 0
        self.mulai_gerak()
        return SetParametersResult(successful=True)

    def mulai_gerak(self):
        self.q_awal = list(self.q)
        self.t_mulai = self.get_clock().now()
        if self.solusi:
            self.get_logger().info(
                f'menuju solusi {self.idx + 1}/{len(self.solusi)}: {self.solusi[self.idx]}')

    def langkah(self):
        t = (self.get_clock().now() - self.t_mulai).nanoseconds * 1e-9
        self.bergerak = False
        if self.solusi:
            if t > T_GERAK + T_DIAM:
                self.idx = (self.idx + 1) % len(self.solusi)
                self.mulai_gerak()
                t = 0.0
            self.bergerak = t < T_GERAK
            tujuan = list(self.solusi[self.idx].q)
            # q1 lewat jalur terpendek
            tujuan[0] = self.q_awal[0] + K.bungkus_sudut(tujuan[0] - self.q_awal[0])
            a = min(1.0, t / T_GERAK)
            self.q = [qa + a * (qt - qa) for qa, qt in zip(self.q_awal, tujuan)]
        js = JointState(name=['joint1', 'joint2', 'joint3'], position=self.q)
        js.header.stamp = self.get_clock().now().to_msg()
        self.pub_js.publish(js)
        self.terbitkan_marker()

    def terbitkan_marker(self):
        x, y, z = self.target()
        bola = Marker(type=Marker.SPHERE, id=0, ns='target')
        bola.header.frame_id = 'world'
        bola.pose.position.x, bola.pose.position.y, bola.pose.position.z = x, y, z
        bola.pose.orientation.w = 1.0
        bola.scale.x = bola.scale.y = bola.scale.z = 0.02
        bola.color.a = 0.8
        if self.solusi:
            bola.color.g = 1.0
            s = self.solusi[self.idx]
            # Tanpa spasi: RViz2 merender spasi pada text marker sangat lebar sehingga
            # kata-kata terpencar. Dipecah per baris sebagai gantinya.
            teks = f'{self.idx + 1}/{len(self.solusi)}\nbahu:{s.bahu}\nsiku:{s.siku}'
            if self.bergerak:
                teks += '\n(bergerak)'
        else:
            bola.color.r = 1.0
            teks = 'TIDAK\nTERJANGKAU'
        label = Marker(type=Marker.TEXT_VIEW_FACING, id=1, ns='target', text=teks)
        label.header.frame_id = 'world'
        label.pose.position.x, label.pose.position.y = x, y
        label.pose.position.z = z + 0.10
        label.pose.orientation.w = 1.0
        label.scale.z = 0.025
        label.color.r = label.color.g = label.color.b = label.color.a = 1.0
        self.pub_mk.publish(MarkerArray(markers=[bola, label]))


def main():
    rclpy.init()
    node = DemoIK()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
