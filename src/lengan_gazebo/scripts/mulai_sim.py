#!/usr/bin/env python3
"""Start tertahan: Gazebo dimulai pause, kontroler dimuat --inactive oleh spawner, lalu node ini
(1) menunggu semua kontroler 'inactive', (2) meminta aktivasi (permintaan menunggu karena fisika
pause), (3) melepas pause. Aktivasi terjadi pada langkah fisika pertama, jadi kontroler
langsung menahan pose awal tanpa lengan jatuh dulu.

    mulai_sim.py <kontroler> [<kontroler> ...]   (dunia Gazebo: 'lengan')
"""
import subprocess
import sys
import time

import rclpy
import rclpy.utilities
from rclpy.duration import Duration
from rclpy.node import Node
from controller_manager_msgs.srv import ListControllers, SwitchController


def main():
    nama = rclpy.utilities.remove_ros_args(sys.argv)[1:]  # launch menambah --ros-args
    rclpy.init()
    n = Node('mulai_sim')
    lc = n.create_client(ListControllers, '/controller_manager/list_controllers')
    sw = n.create_client(SwitchController, '/controller_manager/switch_controller')
    t0 = time.time()
    while True:
        if time.time() - t0 > 120:
            n.get_logger().error('kontroler tidak siap dalam 120 s')
            sys.exit(1)
        if lc.wait_for_service(timeout_sec=1.0):
            f = lc.call_async(ListControllers.Request())
            rclpy.spin_until_future_complete(n, f, timeout_sec=2.0)
            st = {c.name: c.state for c in f.result().controller} if f.result() else {}
            if all(st.get(k) == 'inactive' for k in nama):
                break
        time.sleep(0.2)
    # activate_asap=True: pergantian dikerjakan di loop realtime pada update pertama setelah
    # pause dilepas, selalu pada titik yang sama (deterministik). Dengan activate_asap=False
    # pergantian dikerjakan thread non-realtime yang berlomba dengan langkah fisika: kadang
    # kontroler aktif sebelum, kadang sesudah langkah pertama (hasil antar-run berbeda).
    req = SwitchController.Request(activate_controllers=nama, strictness=SwitchController.Request.STRICT,
                                   activate_asap=True, timeout=Duration(seconds=30).to_msg())
    f = sw.call_async(req)
    time.sleep(1.0)  # permintaan sampai di controller_manager dan menunggu langkah fisika
    subprocess.run(['gz', 'service', '-s', '/world/lengan/control', '--reqtype', 'gz.msgs.WorldControl',
                    '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', 'pause: false'],
                   check=True, stdout=subprocess.DEVNULL)
    rclpy.spin_until_future_complete(n, f, timeout_sec=40.0)
    ok = bool(f.result() and f.result().ok)
    (n.get_logger().info if ok else n.get_logger().error)(
        f'aktivasi {nama}: {"berhasil" if ok else "GAGAL"}, simulasi berjalan')
    n.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
