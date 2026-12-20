"""Penanda RViz sel kerja (pass visual kedua, A7): lantai, pagar, pedestal, lampu kerja, dan (opsional)
konveyor + portal, sebagai MarkerArray statis di frame world.

Sumber geometri = potongan SDF visual yang SAMA dengan yang dipakai Gazebo (tampilan.visual_lantai,
tampilan.visual_sel, konveyor.visual_konveyor), jadi ukuran ikut LENGAN_SKALA tanpa angka terpisah.
Hanya kotak, silinder, dan bidang (bidang -> kotak tipis). Visual bertekstur diberi warna rata-rata
teksturnya (jaring pagar: transparan). Node ini hanya menerbitkan penanda; tidak membaca atau mengirim
apa pun ke simulasi atau kontroler.

    ros2 run lengan_pnp sel_rviz --ros-args -p sel:=konveyor     # konveyor | lantai | tanpa
Topik: /sel_rviz (visualization_msgs/MarkerArray, transient local).
"""
from __future__ import annotations

import math
import re
import xml.etree.ElementTree as ET
from functools import lru_cache

import numpy as np

TEBAL_BIDANG = 0.001          # m x s, tebal kotak pengganti bidang
ALFA_TEKSTUR_MIN = 0.25       # bidang bertekstur berlubang (jaring) tetap terlihat samar


def _rpy_ke_mat(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _mat_ke_quat(R):
    """(x, y, z, w) dari matriks rotasi."""
    t = R[0, 0] + R[1, 1] + R[2, 2]
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s)
    i = int(np.argmax([R[0, 0], R[1, 1], R[2, 2]]))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k]) * 2
    q = [0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    return (q[0], q[1], q[2], (R[k, j] - R[j, k]) / s)


def _z_ke(n):
    """Rotasi yang membawa sumbu z ke vektor satuan n."""
    n = np.asarray(n, float) / np.linalg.norm(n)
    z = np.array([0.0, 0.0, 1.0])
    v, c = np.cross(z, n), float(np.dot(z, n))
    if np.linalg.norm(v) < 1e-12:
        return np.eye(3) if c > 0 else np.diag([1.0, -1.0, -1.0])
    vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + vx + vx @ vx / (1 + c)


@lru_cache(maxsize=None)
def warna_tekstur(path: str) -> tuple[float, float, float, float]:
    """Rata-rata warna (berbobot alfa) dan rata-rata alfa sebuah PNG."""
    from PIL import Image
    a = np.asarray(Image.open(path).convert('RGBA'), dtype=float) / 255.0
    w = a[..., 3]
    rgb = (a[..., :3] * w[..., None]).sum((0, 1)) / max(w.sum(), 1e-9)
    return float(rgb[0]), float(rgb[1]), float(rgb[2]), float(w.mean())


def urai_visual(sdf: str) -> list[dict]:
    """Daftar visual {nama, jenis (kotak/silinder), pos, quat, ukuran (3), rgba} dari potongan SDF."""
    akar = ET.fromstring(f'<akar>{sdf}</akar>')
    out = []
    for v in akar.iter('visual'):
        pose = [float(x) for x in (v.findtext('pose') or '0 0 0 0 0 0').split()]
        R = _rpy_ke_mat(*pose[3:6])
        g = v.find('geometry')
        mat = v.find('material')
        rgba = [float(x) for x in (mat.findtext('diffuse') if mat is not None else '0.7 0.7 0.7 1').split()]
        peta = mat.find('pbr/metal/albedo_map') if mat is not None else None
        if peta is not None and peta.text:
            r, gg, b, a = warna_tekstur(peta.text.strip())
            rgba = [rgba[0] * r, rgba[1] * gg, rgba[2] * b, max(a, ALFA_TEKSTUR_MIN) if a < 0.99 else 1.0]
        if g.find('box') is not None:
            jenis, uk = 'kotak', [float(x) for x in g.findtext('box/size').split()]
        elif g.find('cylinder') is not None:
            r = float(g.findtext('cylinder/radius'))
            jenis, uk = 'silinder', [2 * r, 2 * r, float(g.findtext('cylinder/length'))]
        elif g.find('plane') is not None:
            from lengan_kinematika import skala as SK
            n = [float(x) for x in g.findtext('plane/normal').split()]
            sx, sy = (float(x) for x in g.findtext('plane/size').split())
            R = R @ _z_ke(n)
            jenis, uk = 'kotak', [sx, sy, SK.panjang(TEBAL_BIDANG)]
        elif g.find('mesh') is not None:
            uri = g.findtext('mesh/uri').strip()
            sk = [float(x) for x in (g.findtext('mesh/scale') or '1 1 1').split()]
            jenis, uk = 'mesh', sk
            out.append(dict(nama=v.get('name'), jenis=jenis, pos=pose[:3], quat=_mat_ke_quat(R), ukuran=uk,
                            rgba=rgba[:3] + [rgba[3] if len(rgba) > 3 else 1.0],
                            uri=uri if '://' in uri else 'file://' + uri))
            continue
        else:
            continue
        out.append(dict(nama=v.get('name'), jenis=jenis, pos=pose[:3], quat=_mat_ke_quat(R), ukuran=uk,
                        rgba=rgba[:3] + [rgba[3] if len(rgba) > 3 else 1.0]))
    return out


def visual_sel(sel: str) -> list[dict]:
    """Visual untuk mode sel: 'konveyor' (lantai + pagar + pedestal + konveyor/portal), 'lantai', 'tanpa'."""
    from lengan_pnp import tampilan as TP
    if sel == 'tanpa':
        return []
    v = urai_visual(TP.visual_lantai() + TP.visual_sel())
    if sel == 'konveyor':
        from lengan_pnp import konveyor as KV
        m = re.search(r'<link name="link">(.*)</link>', KV.visual_konveyor(), flags=re.S)
        v += urai_visual(m.group(1))
    elif sel != 'lantai':
        raise ValueError(f'sel: konveyor | lantai | tanpa, bukan {sel!r}')
    return v


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from visualization_msgs.msg import Marker, MarkerArray

    rclpy.init()
    node = Node('sel_rviz')
    sel = node.declare_parameter('sel', 'konveyor').value
    pub = node.create_publisher(MarkerArray, '/sel_rviz',
                                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    ma = MarkerArray()
    for i, v in enumerate(visual_sel(sel)):
        m = Marker()
        m.header.frame_id = 'world'
        m.ns = re.sub(r'[_0-9]+$', '', v['nama']) or 'sel'
        m.id, m.action = i, Marker.ADD
        m.type = {'kotak': Marker.CUBE, 'silinder': Marker.CYLINDER, 'mesh': Marker.MESH_RESOURCE}[v['jenis']]
        if v['jenis'] == 'mesh':
            m.mesh_resource = v['uri']
        # float(): konversi pesan ke C menghentikan proses bila kolom float64 berisi int
        m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, v['pos'])
        (m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z,
         m.pose.orientation.w) = map(float, v['quat'])
        m.scale.x, m.scale.y, m.scale.z = map(float, v['ukuran'])
        m.color.r, m.color.g, m.color.b, m.color.a = map(float, v['rgba'])
        m.frame_locked = True
        ma.markers.append(m)
    pub.publish(ma)
    node.get_logger().info(f'sel_rviz: {len(ma.markers)} penanda ({sel})')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
