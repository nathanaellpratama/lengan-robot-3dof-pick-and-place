"""Penanda RViz harus bisa diserialkan walaupun pose/ukuran/warna berisi bilangan bulat."""
from rclpy.serialization import serialize_message

from lengan_pnp.penanda_rviz import Penanda


def test_kotak_dengan_bilangan_bulat():
    k = Penanda._kotak(None, 0, 'uji', (0, 0, 0, 0, 0, 0, 1), (1, 2, 3), (1, 0, 0), 1)
    nilai = [k.pose.position.x, k.pose.orientation.w, k.scale.x, k.scale.z, k.color.r, k.color.a]
    # dicek dulu: bila ada int, serialize_message di bawah menghentikan seluruh proses pytest
    assert all(type(v) is float for v in nilai)
    assert serialize_message(k)
