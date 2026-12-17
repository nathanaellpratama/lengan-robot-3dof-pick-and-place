"""Uji tahap 6 langkah A: satu gerakan lewat MoveIt (OMPL + TOTG bawaan) -> jembatan -> kontroler.

    ros2 run lengan_moveit uji_langkah_a                    # 3 run PID nominal + 1 run PID-fuzzy
    ros2 run lengan_moveit uji_langkah_a --uji-fungsi       # + uji fungsi jembatan di Gazebo
    ros2 run lengan_moveit uji_langkah_a --hanya-hitung     # hitung ulang dari CSV/JSON

Gerakan: HOME (0, 0.5, -1.0) -> di atas objek pnp_kuintik (0.22, 0.12, 0.12), joint goal dari
ik_aman siku atas (IK MoveIt/KDL diuji di langkah B). Setiap run memakai Gazebo + move_group baru.
Kriteria lolos (R5, dibekukan sebelum uji): docs/penjelasan.md, Tahap 6.
Hasil: ~/ros2_ws/hasil/tahap6/langkah_a/
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import subprocess
import time
from pathlib import Path

import numpy as np
import yaml

from lengan_eksperimen import metrik as M
from lengan_eksperimen import skenario as S
from lengan_kinematika import kinematika as K
from lengan_kinematika import skala as SK
from lengan_kinematika import trajektori as T
from lengan_kinematika import validasi as V

from . import jembatan_inti as J

AKAR = SK.akar_hasil() / 'tahap6' / 'langkah_a'
TARGET = (S.OBJEK[0], S.OBJEK[1], S.OBJEK[2] + S.TINGGI_ATAS)
T_TUNGGU_AWAL = 2.0      # s waktu kontroler sebelum goal dikirim (lengan diam di HOME)
T_SETELAH = 0.5          # s setelah jembatan menyatakan selesai: galat ujung akhir diukur di sini
TOL_UJUNG = SK.panjang(1e-3)         # m, kriteria galat ujung akhir
TOL_REF = 1e-9           # rad, referensi log vs interpolasi Python
ACTION_JEMBATAN = '/kontroler_sendi_ftj/follow_joint_trajectory'


def q_goal():
    return np.array(V.ik_aman(TARGET, 'atas', S.HOME).q)


# ------------------------------------------------------------------ proses launch
class Peluncur:
    def __init__(self, folder: Path, params: str = '', beban: float = 0.0):
        env = dict(os.environ, GZ_PARTITION=f'tahap6_{os.getpid()}_{time.time_ns()}')
        self.f = open(folder / 'launch.log', 'w')
        self.p = subprocess.Popen(
            ['ros2', 'launch', 'lengan_moveit_config', 'moveit.launch.py', 'gui:=false',
             'rviz:=false', f'folder_rekam:={folder}']
            + ([f'params_kontroler:={params}'] if params else []) + [f'massa_beban:={beban}'],
            stdout=self.f, stderr=subprocess.STDOUT, env=env, start_new_session=True)

    def tutup(self):
        try:
            os.killpg(self.p.pid, signal.SIGINT)
            for _ in range(100):
                if self.p.poll() is not None:
                    break
                time.sleep(0.1)
            os.killpg(self.p.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        self.f.close()


# ------------------------------------------------------------------ klien ROS
class Klien:
    def __init__(self):
        import rclpy
        from control_msgs.action import FollowJointTrajectory
        from moveit_msgs.action import MoveGroup
        from moveit_msgs.srv import GetPlanningScene
        from rclpy.action import ActionClient
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from std_msgs.msg import Float64MultiArray
        self.rclpy = rclpy
        rclpy.init()
        self.node = Node('uji_langkah_a')
        self.baris = []
        self.node.create_subscription(
            Float64MultiArray, '/kontroler_sendi/log',
            lambda m: self.baris.extend(np.reshape(m.data, (-1, len(M.KOLOM)))),
            QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE))
        self.move = ActionClient(self.node, MoveGroup, '/move_action')
        self.ftj = ActionClient(self.node, FollowJointTrajectory, ACTION_JEMBATAN)
        self.scene = self.node.create_client(GetPlanningScene, '/get_planning_scene')

    def spin_sampai(self, syarat, batas_s):
        t0 = time.time()
        while not syarat():
            if time.time() - t0 > batas_s:
                return False
            self.rclpy.spin_once(self.node, timeout_sec=0.02)
        return True

    def t(self):
        return self.baris[-1][0] if self.baris else -1.0

    def tunggu_siap(self):
        from moveit_msgs.msg import PlanningSceneComponents
        from moveit_msgs.srv import GetPlanningScene
        if not self.spin_sampai(lambda: len(self.baris) > 0, 120):
            raise RuntimeError('kontroler tidak aktif dalam 120 s')
        for c, nama in ((self.move, 'move_action'), (self.ftj, 'jembatan')):
            if not c.wait_for_server(timeout_sec=60):
                raise RuntimeError(f'action {nama} tidak tersedia')
        if not self.scene.wait_for_service(timeout_sec=30):
            raise RuntimeError('/get_planning_scene tidak tersedia')
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.WORLD_OBJECT_NAMES
        t0 = time.time()
        while time.time() - t0 < 30:
            f = self.scene.call_async(req)
            self.rclpy.spin_until_future_complete(self.node, f)
            if 'lantai' in [o.id for o in f.result().scene.world.collision_objects]:
                return
            time.sleep(0.5)
        raise RuntimeError('lantai tidak muncul di planning scene')

    def tunggu_waktu(self, t_kontroler):
        if not self.spin_sampai(lambda: self.t() >= t_kontroler, 60):
            raise RuntimeError('waktu kontroler tidak maju')

    def rencana_eksekusi(self, q):
        """MoveGroup action (rencana + eksekusi) ke joint goal q. Kembalikan hasil action."""
        from moveit_msgs.action import MoveGroup
        from moveit_msgs.msg import Constraints, JointConstraint
        g = MoveGroup.Goal()
        r = g.request
        r.group_name = 'lengan'
        r.pipeline_id = 'ompl'
        r.planner_id = 'RRTConnect'
        r.num_planning_attempts = 1
        r.allowed_planning_time = 5.0
        r.max_velocity_scaling_factor = 1.0
        r.max_acceleration_scaling_factor = 1.0
        r.start_state.is_diff = True
        r.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=s, position=float(v), tolerance_above=1e-4,
                            tolerance_below=1e-4, weight=1.0) for s, v in zip(J.SENDI, q)])]
        g.planning_options.plan_only = False
        g.planning_options.replan = False
        return self._kirim(self.move, g, 60)

    def _kirim(self, klien, goal, batas, setelah_terima=None):
        f = klien.send_goal_async(goal)
        self.rclpy.spin_until_future_complete(self.node, f, timeout_sec=10)
        gh = f.result()
        if gh is None or not gh.accepted:
            return None, gh
        if setelah_terima:
            setelah_terima(gh)
        fr = gh.get_result_async()
        self.rclpy.spin_until_future_complete(self.node, fr, timeout_sec=batas)
        return fr.result(), gh

    def tutup(self):
        self.node.destroy_node()
        self.rclpy.try_shutdown()


# ------------------------------------------------------------------ analisis
def baca_goal(folder: Path, nomor=1):
    return json.loads((folder / f'goal_{nomor:03d}.json').read_text())


def traj_dari_json(d):
    return T.Trajektori([T.Titik(t, np.array(q), np.array(qd), np.array(qdd))
                         for t, q, qd, qdd in d['titik']], d['profil'])


def cari_t_mulai(data, traj, t_kirim_sim, hanya_segmen=False):
    """Waktu kontroler saat trajektori mulai. Referensi tahan konstan sampai trajektori mulai, lalu
    langsung berubah (titik pertama TOTG punya percepatan). Cari perubahan pertama qr setelah
    jembatan mengirim (t_ros sedikit sebelum t_kirim), cek beberapa langkah di sekitarnya, pilih
    selisih terkecil terhadap interpolasi Python. hanya_segmen=True: bandingkan hanya selama durasi
    trajektori (misi banyak segmen: setelah itu referensi milik segmen berikutnya)."""
    t, t_ros, qr = M.kolom(data, 't'), M.kolom(data, 't_ros'), M.kolom(data, 'qr')
    i_kirim = max(int(np.searchsorted(t_ros, t_kirim_sim)) - 50, 1)
    berubah = np.nonzero(np.abs(np.diff(qr[i_kirim - 1:], axis=0)).max(axis=1) > 0)[0]
    if not len(berubah):
        raise RuntimeError('referensi kontroler tidak berubah setelah trajektori dikirim')
    i0 = i_kirim + berubah[0]            # langkah pertama dengan qr berbeda dari sebelumnya
    terbaik = None
    for k in range(i0 - 3, i0 + 2):
        m = t >= t[k] - 1e-9
        if hanya_segmen:
            m &= t <= t[k] + traj.durasi + 1e-9
        q_py, _, _ = traj.sampel(t[m] - t[k])
        s = float(np.abs(qr[m] - q_py).max())
        if terbaik is None or s < terbaik[1]:
            terbaik = (float(t[k]), s)
    return terbaik


def analisis(folder: Path) -> dict:
    data = np.loadtxt(folder / 'log.csv', delimiter=',', skiprows=1)
    g = baca_goal(folder)
    info = json.loads((folder / 'info.json').read_text())
    hasil = {'status_jembatan': g['status'], 'perencanaan': info['perencanaan'],
             'kode_moveit': info['kode_moveit'], 'waktu_rencana_s': info.get('waktu_rencana'),
             'waktu_dinding_rencana_eksekusi_s': info.get('waktu_total_dinding')}
    if g['status'] == 'ditolak':
        hasil['alasan'] = g['alasan']
        return hasil
    traj = traj_dari_json(g['dikirim'])
    diterima = g['diterima']['titik']
    t0, sel = cari_t_mulai(data, traj, g['t_kirim_sim'])
    h = T.validasi_lintasan(traj, v_maks=J.V_MAKS_FISIK, beban=J.BEBAN_VALIDASI)
    ts = np.arange(0.0, traj.durasi + 5e-4, 1e-3)
    q_i, qd_i, qdd_i = traj.sampel(ts)
    t = M.kolom(data, 't')
    m = t >= t0 - 1e-9
    tau = M.kolom(data, 'tau')
    lonjak = np.abs(np.diff(tau[m], axis=0)).max(axis=0)
    # galat ujung akhir 0.5 s setelah jembatan menyatakan selesai (waktu ROS = t_ros)
    t_ros = M.kolom(data, 't_ros')
    k = int(np.searchsorted(t_ros, g['t_selesai_sim'] + T_SETELAH))
    k = min(k, len(t) - 1)
    q_akhir = M.kolom(data, 'q')[k]
    p_goal = K.fk(traj.titik[-1].q)
    e = M.kolom(data, 'q')[m] - M.kolom(data, 'qr')[m]
    p_ukur = np.array([K.fk(x) for x in M.kolom(data, 'q')[m][::5]])
    p_ref = np.array([K.fk(x) for x in M.kolom(data, 'qr')[m][::5]])
    hasil.update(
        titik_moveit=len(diterima), durasi_s=traj.durasi,
        selisih_awal_mrad=g['selisih_awal'] * 1e3, sumber_ref=g['sumber_ref'],
        validasi_aman=bool(h.aman), validasi_titik=h.jumlah_titik, z_min_mm=h.z_min * 1e3,
        celah_kolom_min_mm=h.celah_kolom_min * 1e3, qd_maks=h.qd_maks.tolist(),
        tau_model_maks=h.tau_maks.tolist(),
        acc_totg_maks=np.abs(np.array([p[3] for p in diterima])).max(axis=0).tolist(),
        acc_interp_maks=np.abs(qdd_i).max(axis=0).tolist(),
        t_mulai=t0, selisih_ref_maks=sel,
        tau_maks=np.abs(tau[m]).max(axis=0).tolist(), lonjakan_tau_maks=lonjak.tolist(),
        galat_sendi_maks_mrad=(np.abs(e).max(axis=0) * 1e3).tolist(),
        galat_ujung_pelacakan_maks_mm=float(np.linalg.norm(p_ukur - p_ref, axis=1).max() * 1e3),
        t_selesai_setelah_durasi_s=g['t_selesai_sim'] - g['t_kirim_sim'] - traj.durasi,
        galat_ujung_akhir_mm=float(np.linalg.norm(K.fk(q_akhir) - p_goal) * 1e3),
        galat_ujung_target_mm=float(np.linalg.norm(K.fk(q_akhir) - np.array(TARGET)) * 1e3),
        galat_sendi_akhir_mrad=((q_akhir - traj.titik[-1].q) * 1e3).tolist())
    hasil['lulus'] = {
        'perencanaan': info['perencanaan'] == 'berhasil',
        'validasi_semua_titik': hasil['validasi_aman'],
        'referensi_sama': sel <= TOL_REF,
        'jembatan_selesai': g['status'] == 'selesai',
        'galat_ujung_akhir': hasil['galat_ujung_akhir_mm'] <= TOL_UJUNG * 1e3,
    }
    return hasil


# ------------------------------------------------------------------ satu run
def satu_run(folder: Path, params: str = ''):
    folder.mkdir(parents=True, exist_ok=True)
    for f in folder.glob('goal_*.json'):
        f.unlink()
    kl = Klien()
    pl = Peluncur(folder, params)
    info = {}
    try:
        kl.tunggu_siap()
        kl.tunggu_waktu(T_TUNGGU_AWAL)
        q = q_goal()
        tw = time.time()
        res, gh = kl.rencana_eksekusi(q)
        info['waktu_total_dinding'] = time.time() - tw
        if res is None:
            info.update(perencanaan='goal MoveGroup ditolak', kode_moveit=None)
        else:
            kode = res.result.error_code.val
            info.update(kode_moveit=kode, waktu_rencana=res.result.planning_time,
                        perencanaan='berhasil' if len(res.result.planned_trajectory
                                                      .joint_trajectory.points) else 'gagal')
        # rekam sampai T_SETELAH (+ sedikit) setelah selesai
        t_akhir = kl.t() + T_SETELAH + 0.2
        kl.tunggu_waktu(t_akhir)
    finally:
        pl.tutup()
        kl.tutup()
    (folder / 'info.json').write_text(json.dumps(info, indent=1))
    np.savetxt(folder / 'log.csv', np.array(kl.baris), delimiter=',', header=','.join(M.KOLOM),
               comments='', fmt='%.17g')


def params_fuzzy(folder: Path) -> str:
    from lengan_eksperimen import evaluasi as E
    folder.mkdir(parents=True, exist_ok=True)
    f = folder / 'param_fuzzy.yaml'
    f.write_text(yaml.safe_dump({'kontroler_sendi': {'ros__parameters': E.gain_kontroler('fuzzy')}}))
    return str(f)


# ------------------------------------------------------------------ uji fungsi jembatan
def uji_fungsi(folder: Path) -> dict:
    """Langsung ke action jembatan (tanpa MoveIt): tolak saat aktif, titik awal jauh, tembus lantai,
    batal. Satu Gazebo; urutan kasus tetap."""
    from control_msgs.action import FollowJointTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    from builtin_interfaces.msg import Duration
    folder.mkdir(parents=True, exist_ok=True)
    for f in folder.glob('goal_*.json'):
        f.unlink()

    def goal(qa, qb, durasi):
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = list(J.SENDI)
        for t, q in ((0.0, qa), (durasi, qb)):
            s = int(t)
            g.trajectory.points.append(JointTrajectoryPoint(
                positions=[float(x) for x in q], velocities=[0.0] * 3, accelerations=[0.0] * 3,
                time_from_start=Duration(sec=s, nanosec=int(round((t - s) * 1e9)))))
        return g

    kl = Klien()
    pl = Peluncur(folder)
    out = {}
    try:
        kl.tunggu_siap()
        kl.tunggu_waktu(T_TUNGGU_AWAL)
        home = M.kolom(np.array(kl.baris[-1:]), 'qr')[0]
        tujuan = q_goal()
        # 1. goal sah; goal kedua saat aktif harus ditolak
        kedua = {}

        def kirim_kedua(_gh):
            kl.spin_sampai(lambda: False, 0.3)
            f = kl.ftj.send_goal_async(goal(home, tujuan, 2.0))
            kl.rclpy.spin_until_future_complete(kl.node, f, timeout_sec=10)
            kedua['diterima'] = bool(f.result().accepted)
        res, _ = kl._kirim(kl.ftj, goal(home, tujuan, 2.0), 30, kirim_kedua)
        out['1_goal_sah'] = {'kode': res.result.error_code, 'status': res.status}
        out['1_goal_kedua_saat_aktif_diterima'] = kedua['diterima']
        # kembali ke HOME (goal sah) supaya kasus 2-4 mulai dari HOME
        res, _ = kl._kirim(kl.ftj, goal(M.kolom(np.array(kl.baris[-1:]), 'qr')[0], home, 2.0), 30)
        out['1b_kembali_home'] = {'kode': res.result.error_code}
        # 2. titik awal jauh (0.05 rad) -> INVALID_GOAL, lengan tidak bergerak
        qr0 = M.kolom(np.array(kl.baris[-1:]), 'qr')[0]
        res, _ = kl._kirim(kl.ftj, goal(qr0 + np.array([0, 0.05, 0]), home, 2.0), 30)
        kl.spin_sampai(lambda: False, 0.3)
        out['2_titik_awal_jauh'] = {'kode': res.result.error_code, 'teks': res.result.error_string,
                                    'qr_berubah': bool(np.abs(M.kolom(np.array(kl.baris[-1:]), 'qr')[0] - qr0).max() > 0)}
        # 3. kedua ujung aman, jalur lurus menembus lantai -> INVALID_GOAL
        qa = qr0
        qb = np.array(J.KASUS_LANTAI_DARI_HOME)
        res, _ = kl._kirim(kl.ftj, goal(qa, qb, 3.0), 30)
        out['3_tembus_lantai'] = {'kode': res.result.error_code, 'teks': res.result.error_string[:200]}
        # 4. batal di tengah gerak -> tahan di referensi saat itu
        t_batal = {}

        def batalkan(gh):
            kl.spin_sampai(lambda: False, 0.6)
            t_batal['t'] = kl.t()
            f = gh.cancel_goal_async()
            kl.rclpy.spin_until_future_complete(kl.node, f, timeout_sec=10)
        res, _ = kl._kirim(kl.ftj, goal(qr0, tujuan, 2.0), 30, batalkan)
        kl.tunggu_waktu(kl.t() + 1.0)
        d = np.array(kl.baris)
        akhir = d[M.kolom(d, 't') >= kl.t() - 0.5]
        out['4_batal'] = {'status': res.status, 'teks': res.result.error_string,
                          'qr_rentang_0.5s_akhir': float(np.ptp(M.kolom(akhir, 'qr'), axis=0).max()),
                          'qd_maks_0.5s_akhir': float(np.abs(M.kolom(akhir, 'qd')).max()),
                          'qr_tahan': M.kolom(akhir, 'qr')[-1].tolist()}
    finally:
        pl.tutup()
        kl.tutup()
    np.savetxt(folder / 'log.csv', np.array(kl.baris), delimiter=',', header=','.join(M.KOLOM),
               comments='', fmt='%.17g')
    out['lulus'] = {
        'goal_sah_sukses': out['1_goal_sah']['kode'] == 0 and out['1b_kembali_home']['kode'] == 0,
        'tolak_saat_aktif': out['1_goal_kedua_saat_aktif_diterima'] is False,
        'titik_awal_jauh_ditolak': out['2_titik_awal_jauh']['kode'] == -1 and not out['2_titik_awal_jauh']['qr_berubah'],
        'tembus_lantai_ditolak': out['3_tembus_lantai']['kode'] == -1,
        'batal_ditahan': out['4_batal']['qr_rentang_0.5s_akhir'] == 0.0 and out['4_batal']['qd_maks_0.5s_akhir'] < 0.01,
    }
    (folder / 'hasil.json').write_text(json.dumps(out, indent=1))
    return out


# ------------------------------------------------------------------ ringkasan
def ringkasan(hasil: dict) -> str:
    L = ['# Tahap 6 langkah A: satu gerakan lewat MoveIt (OMPL + TOTG) -> jembatan -> kontroler', '',
         f'Gerakan HOME {tuple(S.HOME)} -> di atas objek {TARGET} (joint goal ik_aman siku atas '
         f'{np.round(q_goal(), 4).tolist()}).', '',
         '| run | rencana | titik MoveIt | durasi (s) | validasi 1 ms | ref log vs Python (rad) | '
         'acc TOTG maks (rad/s²) | acc interpolasi maks | torsi maks (N·m) | lonjakan torsi maks (N·m/langkah) | '
         'galat ujung pelacakan maks (mm) | selesai setelah durasi (s) | galat ujung akhir (mm) | '
         'rencana+validasi+eksekusi, dinding (s) | lulus |',
         '|' + '---|' * 15]
    f = lambda v, d=2: '(' + ', '.join(f'{x:.{d}f}' for x in v) + ')'
    for nama, h in hasil.items():
        if 'durasi_s' not in h:
            L.append(f'| {nama} | {h["perencanaan"]} ({h.get("alasan", "")}) |' + ' |' * 13)
            continue
        L.append(f'| {nama} | {h["perencanaan"]} | {h["titik_moveit"]} | '
                 f'{h["durasi_s"]:.3f} | {"lolos" if h["validasi_aman"] else "GAGAL"} ({h["validasi_titik"]} titik) | '
                 f'{h["selisih_ref_maks"]:.1e} | {f(h["acc_totg_maks"])} | {f(h["acc_interp_maks"])} | '
                 f'{f(h["tau_maks"], 3)} | {f(h["lonjakan_tau_maks"], 4)} | '
                 f'{h["galat_ujung_pelacakan_maks_mm"]:.3f} | {h["t_selesai_setelah_durasi_s"]:.3f} | '
                 f'{h["galat_ujung_akhir_mm"]:.4f} | {h["waktu_dinding_rencana_eksekusi_s"]:.2f} | {"YA" if all(h["lulus"].values()) else "TIDAK " + str([k for k, v in h["lulus"].items() if not v])} |')
    return '\n'.join(L) + '\n'


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--ulang', type=int, default=3)
    ap.add_argument('--tanpa-fuzzy', action='store_true')
    ap.add_argument('--uji-fungsi', action='store_true')
    ap.add_argument('--hanya-hitung', action='store_true')
    a = ap.parse_args(argv)
    AKAR.mkdir(parents=True, exist_ok=True)
    runs = [(f'pid_nominal/run{i}', '') for i in range(1, a.ulang + 1)]
    if not a.tanpa_fuzzy:
        runs.append(('fuzzy/run1', 'fuzzy'))
    hasil = {}
    for nama, mode in runs:
        folder = AKAR / nama
        if not a.hanya_hitung and not (folder / 'log.csv').exists():   # run yang ada dilewati
            print(f'== {nama}', flush=True)
            satu_run(folder, params_fuzzy(folder.parent) if mode == 'fuzzy' else '')
        hasil[nama] = analisis(folder)
        print(json.dumps(hasil[nama], indent=1), flush=True)
    if a.uji_fungsi and not a.hanya_hitung:
        print('== uji fungsi jembatan', flush=True)
        print(json.dumps(uji_fungsi(AKAR / 'uji_fungsi'), indent=1), flush=True)
    (AKAR / 'hasil.json').write_text(json.dumps(hasil, indent=1))
    (AKAR / 'ringkasan.md').write_text(ringkasan(hasil))
    print(ringkasan(hasil))
