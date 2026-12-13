"""Jembatan action FollowJointTrajectory (dari MoveIt) -> topik /kontroler_sendi/trajektori.

Plugin C++ kontroler sendi (PID / PID-fuzzy) TIDAK diubah: ia hanya menerima JointTrajectory
lewat topik. Node ini menjadi action server yang dipanggil MoveIt
(moveit_simple_controller_manager, lihat lengan_moveit_config/config/moveit_controllers.yaml).

    ros2 run lengan_moveit jembatan_ftj --ros-args -p use_sim_time:=true

- Goal baru DITOLAK selama ada goal aktif (kontroler mengganti trajektori seketika).
- Goal diterima lalu diperiksa (jembatan_inti.siapkan); bila gagal, goal di-abort dengan
  INVALID_GOAL dan trajektori TIDAK dikirim.
- Selesai dari /joint_states (R2), bukan dari log kontroler. Log kontroler hanya dibaca untuk
  mengetahui referensi yang sedang ditahan (titik awal goal dan pose tahan saat dibatalkan).
- Toleransi path/goal di pesan goal dan header.stamp goal diabaikan: trajektori selalu mulai
  segera dan toleransi selesai memakai R2 (sama untuk semua goal).
"""
from __future__ import annotations

import json
import multiprocessing
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from concurrent.futures import ProcessPoolExecutor

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from lengan_eksperimen import metrik as M

from . import jembatan_inti as J
from . import rintangan as RT

KOLOM_QR = [M.IDX[f'qr{j}'] for j in (1, 2, 3)]


def ke_pesan(traj) -> JointTrajectory:
    msg = JointTrajectory()          # header.stamp = 0: kontroler mulai pada update berikutnya
    msg.joint_names = list(J.SENDI)
    for p in traj.titik:
        pt = JointTrajectoryPoint()
        pt.positions = [float(x) for x in p.q]
        pt.velocities = [float(x) for x in p.qd]
        if traj.profil == 'kuintik':
            pt.accelerations = [float(x) for x in p.qdd]
        sec = int(np.floor(p.t))
        pt.time_from_start = Duration(sec=sec, nanosec=int(round((p.t - sec) * 1e9)))
        msg.points.append(pt)
    return msg


def titik_ke_json(traj):
    return {'profil': traj.profil,
            'titik': [[p.t, p.q.tolist(), p.qd.tolist(), p.qdd.tolist()] for p in traj.titik]}


class Jembatan(Node):
    def __init__(self):
        super().__init__('jembatan_ftj')
        self.declare_parameter('kontroler', 'kontroler_sendi')
        self.declare_parameter('action', 'kontroler_sendi_ftj/follow_joint_trajectory')
        self.declare_parameter('beban_validasi', J.BEBAN_VALIDASI)
        self.declare_parameter('tol_awal', J.TOL_AWAL)
        self.declare_parameter('folder_rekam', '')     # simpan goal (JSON) untuk analisis uji
        self.declare_parameter('proses_validasi', 8)   # proses paralel untuk validasi 1 ms
        self.declare_parameter('rintangan', '')        # YAML kotak statis (tahap 7D: konveyor)
        kontroler = self.get_parameter('kontroler').value
        self.beban = float(self.get_parameter('beban_validasi').value)
        self.tol_awal = float(self.get_parameter('tol_awal').value)
        rekam = self.get_parameter('folder_rekam').value
        self.folder = Path(rekam) if rekam else None
        if self.folder:
            self.folder.mkdir(parents=True, exist_ok=True)

        self.n_proses = int(self.get_parameter('proses_validasi').value)
        self.rintangan = RT.muat(self.get_parameter('rintangan').value)
        # proses validasi dibuat sekali (spawn: aman terhadap thread rclpy)
        self.pool = ProcessPoolExecutor(self.n_proses, mp_context=multiprocessing.get_context('spawn'))
        self.kunci = threading.Lock()
        self.aktif = False
        self.nomor = 0
        self.js = None          # (t_sim, q[3]) terbaru dari /joint_states
        self.qr = None          # (waktu dinding terima, qr[3]) terbaru dari log kontroler
        cb = ReentrantCallbackGroup()
        self.create_subscription(JointState, '/joint_states', self._cb_js, 50, callback_group=cb)
        self.create_subscription(Float64MultiArray, f'/{kontroler}/log', self._cb_log,
                                 QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE),
                                 callback_group=cb)
        self.pub = self.create_publisher(
            JointTrajectory, f'/{kontroler}/trajektori',
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        self.server = ActionServer(
            self, FollowJointTrajectory, self.get_parameter('action').value,
            execute_callback=self._eksekusi, goal_callback=self._cb_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=cb)
        self.get_logger().info(f'jembatan siap: {self.get_parameter("action").value} -> '
                               f'/{kontroler}/trajektori (validasi beban {self.beban} kg)')

    # -------------------------------------------------------------- data masuk
    def _cb_js(self, m: JointState):
        try:
            q = [m.position[m.name.index(s)] for s in J.SENDI]
        except ValueError:
            return
        self.js = (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, np.array(q))

    def _cb_log(self, m: Float64MultiArray):
        baris = np.reshape(m.data, (-1, len(M.KOLOM)))
        self.qr = (time.monotonic(), baris[-1, KOLOM_QR].copy())

    def _referensi_saat_ini(self):
        """Referensi yang sedang ditahan kontroler; cadangan: posisi terukur."""
        if self.qr is not None and time.monotonic() - self.qr[0] < 1.0:
            return self.qr[1].copy(), 'log_kontroler'
        return self.js[1].copy(), 'joint_states'

    # -------------------------------------------------------------- action
    def _cb_goal(self, _goal):
        with self.kunci:
            if self.aktif:
                self.get_logger().warn('goal DITOLAK: masih ada goal aktif')
                return GoalResponse.REJECT
            self.aktif = True
        return GoalResponse.ACCEPT

    def _eksekusi(self, gh):
        try:
            return self._eksekusi_inti(gh)
        finally:
            with self.kunci:
                self.aktif = False

    def _hasil(self, kode, teks):
        r = FollowJointTrajectory.Result()
        r.error_code, r.error_string = kode, teks
        return r

    def _eksekusi_inti(self, gh):
        R = FollowJointTrajectory.Result
        self.nomor += 1
        catat = {'nomor': self.nomor}
        t0 = time.monotonic()
        while self.js is None and time.monotonic() - t0 < 5.0:
            time.sleep(0.01)
        if self.js is None:
            gh.abort()
            return self._hasil(R.INVALID_GOAL, '/joint_states belum diterima')
        g = gh.request.trajectory
        titik = [(p.time_from_start.sec + p.time_from_start.nanosec * 1e-9, list(p.positions),
                  list(p.velocities), list(p.accelerations)) for p in g.points]
        catat['diterima'] = {'joint_names': list(g.joint_names), 'titik': titik}
        q_ref, sumber = self._referensi_saat_ini()
        catat.update(q_ref=q_ref.tolist(), sumber_ref=sumber, q_ukur=self.js[1].tolist())
        tv = time.monotonic()
        try:
            traj, selisih, h = J.siapkan(g.joint_names, titik, q_ref, self.beban, self.tol_awal,
                                         self.pool, 4 * self.n_proses, self.rintangan)
        except J.GoalDitolak as e:
            catat.update(status='ditolak', alasan=str(e))
            self._simpan(catat)
            self.get_logger().error(f'goal {self.nomor} ditolak: {e}')
            gh.abort()
            return self._hasil(R.INVALID_GOAL, str(e))
        catat.update(dikirim=titik_ke_json(traj), selisih_awal=selisih,
                     waktu_validasi=time.monotonic() - tv,
                     validasi={'titik': h.jumlah_titik, 'z_min': h.z_min,
                               'celah_kolom_min': h.celah_kolom_min,
                               'qd_maks': h.qd_maks.tolist(), 'tau_maks': h.tau_maks.tolist()})
        t_kirim = self.get_clock().now().nanoseconds * 1e-9
        self.pub.publish(ke_pesan(traj))
        catat['t_kirim_sim'] = t_kirim
        self.get_logger().info(f'goal {self.nomor}: {len(traj.titik)} titik, durasi '
                               f'{traj.durasi:.3f} s, validasi {catat["waktu_validasi"]:.2f} s, '
                               f'selisih awal {selisih * 1000:.3f} mrad')
        penanda = J.PenandaSelesai(traj.titik[-1].q, traj.durasi, t_kirim)
        fb = FollowJointTrajectory.Feedback()
        fb.joint_names = list(J.SENDI)
        t_fb = 0.0
        status = 'berjalan'
        while rclpy.ok():
            if gh.is_cancel_requested:
                q_tahan, sumber = self._referensi_saat_ini()
                self.pub.publish(ke_pesan(J.trajektori_tahan(q_tahan)))
                catat.update(status='dibatalkan', q_tahan=q_tahan.tolist(), sumber_tahan=sumber)
                self._simpan(catat)
                gh.canceled()
                self.get_logger().warn(f'goal {self.nomor} dibatalkan: tahan di {np.round(q_tahan, 4)}')
                return self._hasil(R.SUCCESSFUL, 'dibatalkan')
            t_js, q_js = self.js
            status = penanda.perbarui(t_js, q_js)
            if status != 'berjalan':
                break
            if time.monotonic() - t_fb > 0.05:
                t_fb = time.monotonic()
                q_des, _, _ = traj.sampel(t_js - t_kirim)
                fb.desired = JointTrajectoryPoint(positions=q_des[0].tolist())
                fb.actual = JointTrajectoryPoint(positions=q_js.tolist())
                fb.error = JointTrajectoryPoint(positions=(q_des[0] - q_js).tolist())
                gh.publish_feedback(fb)
            time.sleep(0.002)
        catat.update(status=status, galat_akhir=penanda.galat.tolist(), t_selesai_sim=self.js[0])
        self._simpan(catat)
        if status == 'selesai':
            gh.succeed()
            self.get_logger().info(f'goal {self.nomor} selesai, galat {np.round(penanda.galat * 1000, 3)} mrad')
            return self._hasil(R.SUCCESSFUL, '')
        teks = (f'tidak masuk toleransi {J.TOL_SELESAI * 1000:.1f} mrad dalam durasi + '
                f'{J.TAMBAHAN_TIMEOUT} s; galat {np.round(penanda.galat * 1000, 3)} mrad')
        self.get_logger().error(f'goal {self.nomor}: {teks}')
        gh.abort()
        return self._hasil(R.GOAL_TOLERANCE_VIOLATED, teks)

    def _simpan(self, catat):
        if self.folder:
            (self.folder / f'goal_{catat["nomor"]:03d}.json').write_text(json.dumps(catat, indent=1))


def main():
    rclpy.init()
    node = Jembatan()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception as e:          # konteks sudah ditutup saat Ctrl-C (bukan kesalahan jembatan)
        if rclpy.ok():
            raise
        node.get_logger().info(f'berhenti: {e}')
    finally:
        node.pool.shutdown(wait=False, cancel_futures=True)
        node.destroy_node()
        rclpy.try_shutdown()
