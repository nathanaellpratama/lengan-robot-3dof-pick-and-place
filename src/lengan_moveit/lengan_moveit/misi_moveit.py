"""Tahap 6 langkah C: gerak pick and place lewat MoveIt (tanpa gripper/objek; itu tahap 7).

    # demo (Gazebo + RViz sudah jalan dari moveit.launch.py):
    ros2 run lengan_moveit misi_moveit --langsung --pipeline pilz_totg
    # otomatis (masing-masing menjalankan Gazebo + move_group baru tanpa GUI):
    ros2 run lengan_moveit misi_moveit --siapkan          # IK 7 titik + rekam 3 profil
    ros2 run lengan_moveit misi_moveit --r3               # 18 run putar ulang (3 profil x 2 beban x 3)
    ros2 run lengan_moveit misi_moveit --demo-otomatis    # 3 run --langsung pilz_totg
    ros2 run lengan_moveit misi_moveit --hanya-hitung     # ringkasan ulang dari data

Urutan titik = titik_pnp tahap 4-5: HOME -> atas_objek -> ambil (diam 0.5 s) -> atas_objek ->
atas_tujuan -> letak (diam 0.5 s) -> atas_tujuan -> HOME. Setiap segmen berhenti di ujungnya.
IK per titik (R1): /compute_ik dengan tebakan ik_aman, diverifikasi + jaga_cabang; cadangan ik_aman.
Rencana, metrik, dan kriteria beku: docs/penjelasan.md, Tahap 6 langkah C.
"""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np

from lengan_eksperimen import metrik as M
from lengan_eksperimen import skenario as S
from lengan_kinematika import kinematika as K
from lengan_kinematika import skala as SK
from lengan_kinematika import trajektori as T
from lengan_kinematika import validasi as V

from . import cabang as C
from . import jembatan_inti as J
from .uji_langkah_a import ACTION_JEMBATAN, Peluncur, cari_t_mulai, traj_dari_json

AKAR = SK.akar_hasil() / 'tahap6' / 'langkah_c'
PIPELINE = ('pilz_totg', 'pilz_ruckig')
PROFIL = ('pilz_totg', 'pilz_ruckig', 'kuintik')
NAMA_PROFIL = {'pilz_totg': 'TOTG', 'pilz_ruckig': 'TOTG + Ruckig', 'kuintik': 'kuintik kita'}
BEBAN_R3 = (0.0, SK.massa(0.2))
N_ULANG = 3
TIMEOUT_IK = 0.05
TOL_FK, TOL_JARAK = SK.panjang(1e-4), 1e-3
T_TUNGGU_AWAL = 2.0          # s waktu kontroler sebelum segmen pertama
T_SETELAH = 0.5              # s setelah segmen terakhir selesai: galat HOME akhir diukur di sini
TOL_UJUNG = SK.panjang(1e-3)
TAU_MAKS = SK.EFFORT_MAKS


def titik_misi():
    p, _, nama = S.titik_pnp()
    return [tuple(map(float, x)) for x in p], nama


# ------------------------------------------------------------------ ROS
class Klien:
    def __init__(self):
        import rclpy
        from control_msgs.action import FollowJointTrajectory
        from moveit_msgs.action import MoveGroup
        from moveit_msgs.srv import GetMotionPlan, GetPositionIK
        from rclpy.action import ActionClient
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from std_msgs.msg import Float64MultiArray
        self.rclpy = rclpy
        rclpy.init()
        self.node = Node('misi_moveit')
        self.baris = []
        self.node.create_subscription(
            Float64MultiArray, '/kontroler_sendi/log',
            lambda m: self.baris.extend(np.reshape(m.data, (-1, len(M.KOLOM)))),
            QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE))
        self.ik_cli = self.node.create_client(GetPositionIK, '/compute_ik')
        self.plan_cli = self.node.create_client(GetMotionPlan, '/plan_kinematic_path')
        self.move = ActionClient(self.node, MoveGroup, '/move_action')
        self.ftj = ActionClient(self.node, FollowJointTrajectory, ACTION_JEMBATAN)

    def spin_sampai(self, syarat, batas_s):
        t0 = time.time()
        while not syarat():
            if time.time() - t0 > batas_s:
                return False
            self.rclpy.spin_once(self.node, timeout_sec=0.02)
        return True

    def t(self):
        return self.baris[-1][0] if self.baris else -1.0

    def tunggu_waktu(self, t_kontroler):
        if not self.spin_sampai(lambda: self.t() >= t_kontroler, 120):
            raise RuntimeError('waktu kontroler tidak maju')

    def tunggu_siap(self, perlu_moveit=True):
        if not self.spin_sampai(lambda: len(self.baris) > 0, 120):
            raise RuntimeError('kontroler tidak aktif dalam 120 s')
        if not self.ftj.wait_for_server(timeout_sec=60):
            raise RuntimeError('action jembatan tidak tersedia')
        if perlu_moveit:
            for c in (self.ik_cli, self.plan_cli):
                if not c.wait_for_service(timeout_sec=60):
                    raise RuntimeError(f'{c.srv_name} tidak tersedia')
            if not self.move.wait_for_server(timeout_sec=60):
                raise RuntimeError('move_action tidak tersedia')

    def _panggil(self, cli, req, batas=10.0):
        f = cli.call_async(req)
        self.rclpy.spin_until_future_complete(self.node, f, timeout_sec=batas)
        return f.result()

    def compute_ik(self, p, tebakan):
        from moveit_msgs.msg import MoveItErrorCodes
        from moveit_msgs.srv import GetPositionIK
        req = GetPositionIK.Request()
        r = req.ik_request
        r.group_name, r.ik_link_name, r.avoid_collisions = 'lengan', 'tool0', False
        r.robot_state.joint_state.name = list(J.SENDI)
        r.robot_state.joint_state.position = [float(x) for x in tebakan]
        r.pose_stamped.header.frame_id = 'world'
        pos = r.pose_stamped.pose.position
        pos.x, pos.y, pos.z = (float(v) for v in p)
        r.pose_stamped.pose.orientation.w = 1.0
        r.timeout.nanosec = int(TIMEOUT_IK * 1e9)
        t0 = time.perf_counter()
        res = self._panggil(self.ik_cli, req)
        dt = time.perf_counter() - t0
        if res is None or res.error_code.val != MoveItErrorCodes.SUCCESS:
            return None, dt
        js = res.solution.joint_state
        return np.array([js.position[list(js.name).index(s)] for s in J.SENDI]), dt

    def _permintaan(self, q_goal, pipeline):
        from moveit_msgs.msg import Constraints, JointConstraint, MotionPlanRequest
        r = MotionPlanRequest()
        r.group_name, r.pipeline_id, r.planner_id = 'lengan', pipeline, 'PTP'
        r.num_planning_attempts, r.allowed_planning_time = 1, 5.0
        r.max_velocity_scaling_factor = r.max_acceleration_scaling_factor = 1.0
        r.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=s, position=float(v), tolerance_above=1e-4,
                            tolerance_below=1e-4, weight=1.0) for s, v in zip(J.SENDI, q_goal)])]
        return r

    def rencana(self, q_awal, q_goal, pipeline):
        """Rencana saja dari q_awal (eksplisit) ke q_goal. Kembalikan (titik, kode)."""
        from moveit_msgs.srv import GetMotionPlan
        req = GetMotionPlan.Request()
        req.motion_plan_request = self._permintaan(q_goal, pipeline)
        js = req.motion_plan_request.start_state.joint_state
        js.name, js.position = list(J.SENDI), [float(x) for x in q_awal]
        res = self._panggil(self.plan_cli, req, 30.0)
        if res is None:
            return None, None
        mr = res.motion_plan_response
        jt = mr.trajectory.joint_trajectory
        if mr.error_code.val != 1 or not jt.points:
            return None, mr.error_code.val
        return ([(p.time_from_start.sec + p.time_from_start.nanosec * 1e-9, list(p.positions),
                  list(p.velocities), list(p.accelerations)) for p in jt.points],
                list(jt.joint_names)), mr.error_code.val

    def _kirim_action(self, klien, goal, batas):
        f = klien.send_goal_async(goal)
        self.rclpy.spin_until_future_complete(self.node, f, timeout_sec=10)
        gh = f.result()
        if gh is None or not gh.accepted:
            return None
        fr = gh.get_result_async()
        self.rclpy.spin_until_future_complete(self.node, fr, timeout_sec=batas)
        return fr.result()

    def kirim_jembatan(self, nama_sendi, titik):
        from builtin_interfaces.msg import Duration
        from control_msgs.action import FollowJointTrajectory
        from trajectory_msgs.msg import JointTrajectoryPoint
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = list(nama_sendi)
        for t, q, qd, qdd in titik:
            s = int(np.floor(t))
            g.trajectory.points.append(JointTrajectoryPoint(
                positions=[float(x) for x in q], velocities=[float(x) for x in qd],
                accelerations=[float(x) for x in qdd],
                time_from_start=Duration(sec=s, nanosec=int(round((t - s) * 1e9)))))
        res = self._kirim_action(self.ftj, g, titik[-1][0] + 30)
        if res is None:
            return 'goal ditolak', ''
        return res.result.error_code, res.result.error_string

    def langsung(self, q_goal, pipeline):
        """MoveGroup rencana + eksekusi dari keadaan saat ini. Kembalikan kode MoveIt."""
        from moveit_msgs.action import MoveGroup
        g = MoveGroup.Goal()
        g.request = self._permintaan(q_goal, pipeline)
        g.request.start_state.is_diff = True
        g.planning_options.plan_only = False
        res = self._kirim_action(self.move, g, 60)
        return None if res is None else res.result.error_code.val

    def simpan_log(self, f):
        np.savetxt(f, np.array(self.baris), delimiter=',', header=','.join(M.KOLOM), comments='',
                   fmt='%.17g')

    def tutup(self):
        self.node.destroy_node()
        self.rclpy.try_shutdown()


# ------------------------------------------------------------------ IK (R1) + penjaga
def ik_titik(kl, cetak=print):
    """Joint goal 7 titik (R1). Kembalikan daftar catatan per titik."""
    p_list, nama = titik_misi()
    q_prev, out = S.HOME.copy(), []
    for p, n in zip(p_list, nama):
        q_aman = np.array(V.ik_aman(p, 'atas', q_prev).q)
        q_kdl, dt = kl.compute_ik(p, q_aman)
        c = {'nama': n, 'p': p, 'q_aman': q_aman.tolist(), 'waktu_ik_ms': dt * 1e3}
        alasan = None
        if q_kdl is None:
            alasan = 'KDL tidak konvergen'
        else:
            c.update(q_kdl=q_kdl.tolist(), galat_fk=float(np.linalg.norm(K.fk(q_kdl) - np.array(p))),
                     jarak=float(K.jarak_sendi(q_kdl, q_aman)), aman=bool(V.validasi(q_kdl).aman))
            c['label_kdl'] = '/'.join(C.label_cabang(q_kdl)[:2])
            if c['galat_fk'] > TOL_FK or c['jarak'] > TOL_JARAK or not c['aman']:
                alasan = 'verifikasi gagal'
            else:
                try:
                    C.jaga_cabang(q_kdl, n)
                except C.CabangDitolak as e:
                    alasan = str(e)
        if alasan is None:
            c.update(sumber='KDL (/compute_ik)', q=q_kdl.tolist())
        else:
            C.jaga_cabang(q_aman, n)          # cadangan juga dijaga; gagal -> misi berhenti
            c.update(sumber='cadangan ik_aman', alasan=alasan, q=q_aman.tolist())
        c['label'] = '/'.join(C.label_cabang(c['q'])[:2])
        cetak(f'  {n:12s} p={np.round(p, 3).tolist()}  IK: {c["sumber"]}  label {c["label"]}  '
              f'q={np.round(c["q"], 4).tolist()}' + (f'  ({alasan})' if alasan else ''))
        out.append(c)
        q_prev = np.array(c['q'])
    return out


def segmen_kuintik(q_goals):
    q = [S.HOME] + [np.array(x) for x in q_goals]
    out = []
    for a, b in zip(q[:-1], q[1:]):
        tr = T.buat([a, b], [T.durasi_segmen(a, b, S.V_MAKS)], 'kuintik')
        out.append(([(p.t, p.q.tolist(), p.qd.tolist(), p.qdd.tolist()) for p in tr.titik], list(J.SENDI)))
    return out


def rekam_semua(kl):
    """IK sekali, lalu rekam segmen untuk 3 profil (joint goal sama)."""
    print('IK 7 titik:')
    ik = ik_titik(kl)
    q_goals = [np.array(c['q']) for c in ik]
    profil = {}
    for pl in PIPELINE:
        seg, q_prev = [], S.HOME
        for i, qg in enumerate(q_goals):
            hasil, kode = None, None
            for _ in range(3):                         # R5: rencana ulang <= 3 kali
                hasil, kode = kl.rencana(q_prev, qg, pl)
                if hasil:
                    break
            if not hasil:
                raise RuntimeError(f'{pl}: segmen {i + 1} gagal direncanakan (kode {kode})')
            seg.append(hasil)
            q_prev = qg
        profil[pl] = seg
    profil['kuintik'] = segmen_kuintik(q_goals)
    return {'ik': ik, 'profil': profil}


# ------------------------------------------------------------------ eksekusi
def tunggu_diam(kl, nama):
    if nama in ('ambil', 'letak'):
        t1 = kl.t() + S.T_DIAM
        kl.tunggu_waktu(t1)
        return kl.t()
    return None


def putar(kl, segmen, nama_titik):
    """Kirim segmen rekaman langsung ke jembatan, berurutan; diam 0.5 s di ambil/letak."""
    cat = []
    for (titik, sendi), n in zip(segmen, nama_titik):
        kode, teks = kl.kirim_jembatan(sendi, titik)
        cat.append({'nama': n, 'kode': kode, 'teks': teks, 't_selesai_kontroler': kl.t(),
                    't_akhir_diam': tunggu_diam(kl, n)})
        if kode != 0:
            raise RuntimeError(f'segmen {n}: jembatan {kode} {teks}')
    return cat


def langsung(kl, q_goals, nama_titik, pipeline, cetak=print):
    cat = []
    for qg, n in zip(q_goals, nama_titik):
        kode = None
        for coba in range(3):                          # R5: rencana ulang <= 3 kali
            kode = kl.langsung(qg, pipeline)
            if kode == 1:
                break
            cetak(f'  {n}: MoveIt kode {kode}, rencana ulang ({coba + 1})')
        cat.append({'nama': n, 'kode_moveit': kode, 't_selesai_kontroler': kl.t(),
                    't_akhir_diam': None})
        if kode != 1:
            raise RuntimeError(f'segmen {n}: MoveIt kode {kode}')
        cat[-1]['t_akhir_diam'] = tunggu_diam(kl, n)
        q = M.kolom(np.array(kl.baris[-1:]), 'q')[0]
        cetak(f'  {n:12s} selesai, galat ujung {np.linalg.norm(K.fk(q) - K.fk(qg)) * 1e3:.4f} mm')
    return cat


# ------------------------------------------------------------------ analisis
def analisis_run(folder: Path, ik):
    data = np.loadtxt(folder / 'log.csv', delimiter=',', skiprows=1)
    cat = json.loads((folder / 'misi.json').read_text())
    goals = sorted(folder.glob('goal_*.json'))
    G = [json.loads(f.read_text()) for f in goals]
    G = [g for g in G if g['status'] != 'ditolak']
    t, t_ros = M.kolom(data, 't'), M.kolom(data, 't_ros')
    q, qr, tau = M.kolom(data, 'q'), M.kolom(data, 'qr'), M.kolom(data, 'tau')
    q_goals = [np.array(c['q']) for c in ik]
    seg = []
    jendela_gerak = np.zeros(len(t), bool)
    acc_i, jerk_i, acc_m = np.zeros(3), np.zeros(3), np.zeros(3)
    for k, g in enumerate(G):
        tr = traj_dari_json(g['dikirim'])
        t0, sel = cari_t_mulai(data, tr, g['t_kirim_sim'], hanya_segmen=True)
        ts = np.arange(0.0, tr.durasi + 5e-4, 1e-3)
        _, _, qdd = tr.sampel(ts)
        qdd[-1] = 0.0                     # setelah selesai: referensi ditahan, percepatan nol
        a_ext = np.vstack([np.zeros(3), qdd])          # sebelum mulai: ditahan, percepatan nol
        acc_i = np.maximum(acc_i, np.abs(qdd).max(0))
        jerk_i = np.maximum(jerk_i, np.abs(np.diff(a_ext, axis=0)).max(0) / 1e-3)
        acc_m = np.maximum(acc_m, np.abs(np.array([p[3] for p in g['diterima']['titik']])).max(0))
        jendela_gerak |= (t >= t0 - 1e-9) & (t <= t0 + tr.durasi + 1e-9)
        seg.append({'nama': cat['segmen'][k]['nama'], 't_mulai': t0, 'durasi': tr.durasi,
                    'selisih_ref': sel, 'status': g['status'], 'titik_moveit': len(g['diterima']['titik']),
                    'selesai_setelah_durasi': g['t_selesai_sim'] - g['t_kirim_sim'] - tr.durasi,
                    't_selesai_sim': g['t_selesai_sim']})
    i_awal = int(np.searchsorted(t, seg[0]['t_mulai'] - 1e-9))
    t_akhir_ros = seg[-1]['t_selesai_sim'] + T_SETELAH
    i_akhir = min(int(np.searchsorted(t_ros, t_akhir_ros)), len(t) - 1)
    w = slice(i_awal, i_akhir + 1)
    dur_w = t[i_akhir] - t[i_awal]
    dtau = np.abs(np.diff(tau[max(i_awal - 1, 0):i_akhir + 1], axis=0))
    p_ukur = np.array([K.fk(x) for x in q[jendela_gerak]])
    p_ref = np.array([K.fk(x) for x in qr[jendela_gerak]])
    e = np.linalg.norm(p_ukur - p_ref, axis=1)

    def galat_di(t_k, qg):
        i = min(int(np.searchsorted(t, t_k - 1e-9)), len(t) - 1)
        return float(np.linalg.norm(K.fk(q[i]) - K.fk(qg)) * 1e3)
    diam = {}
    for k, c in enumerate(cat['segmen']):
        if c['t_akhir_diam'] is not None:
            diam[c['nama']] = galat_di(c['t_akhir_diam'], q_goals[k])
    h = {
        'segmen': seg, 'durasi_gerak': float(sum(s['durasi'] for s in seg)),
        'waktu_misi': float(t[i_akhir] - t[i_awal]),
        'acc_interp_maks': acc_i.tolist(), 'jerk_interp_maks': jerk_i.tolist(),
        'acc_titik_moveit_maks': acc_m.tolist(),
        'tau_maks': np.abs(tau[w]).max(0).tolist(), 'lompatan_tau_maks': dtau.max(0).tolist(),
        'variasi_tau_per_s': (dtau.sum(0) / dur_w).tolist(),
        'jenuh_langkah': int((np.abs(tau[w]) >= TAU_MAKS - 1e-9).any(axis=1).sum()),
        'rmse_ujung_mm': float(np.sqrt(np.mean(e ** 2)) * 1e3), 'galat_ujung_maks_mm': float(e.max() * 1e3),
        'galat_akhir_diam_mm': diam,
        'galat_home_akhir_mm': galat_di(t[i_akhir], q_goals[-1]),
        'selisih_ref_maks': float(max(s['selisih_ref'] for s in seg)),
        'semua_selesai': all(s['status'] == 'selesai' for s in seg) and len(seg) == 7,
        'goal_ditolak': len(goals) - len(G),
    }
    h['lulus'] = {
        'semua_segmen_selesai': h['semua_selesai'], 'tanpa_goal_ditolak': h['goal_ditolak'] == 0,
        'referensi_sama': h['selisih_ref_maks'] <= 1e-9,
        'galat_diam': all(v <= TOL_UJUNG * 1e3 for v in diam.values()) and len(diam) == 2,
        'galat_home': h['galat_home_akhir_mm'] <= TOL_UJUNG * 1e3,
    }
    return h


# ------------------------------------------------------------------ alur otomatis
def jalankan_siapkan():
    f = AKAR / 'rekaman' / 'rekaman.json'
    f.parent.mkdir(parents=True, exist_ok=True)
    kl, pl = Klien(), Peluncur(f.parent)
    try:
        kl.tunggu_siap()
        rek = rekam_semua(kl)
    finally:
        pl.tutup()
        kl.tutup()
    f.write_text(json.dumps(rek, indent=1))
    return rek


def satu_putar(folder: Path, segmen, beban):
    folder.mkdir(parents=True, exist_ok=True)
    for x in folder.glob('goal_*.json'):
        x.unlink()
    _, nama = titik_misi()
    kl, pl = Klien(), Peluncur(folder, beban=beban)
    try:
        kl.tunggu_siap(perlu_moveit=False)
        kl.tunggu_waktu(T_TUNGGU_AWAL)
        cat = putar(kl, segmen, nama)
        kl.tunggu_waktu(kl.t() + T_SETELAH + 0.3)
    finally:
        pl.tutup()
        kl.tutup()
    (folder / 'misi.json').write_text(json.dumps({'segmen': cat}, indent=1))
    kl.simpan_log(folder / 'log.csv')


def satu_langsung(folder: Path, q_goals, pipeline='pilz_totg'):
    folder.mkdir(parents=True, exist_ok=True)
    for x in folder.glob('goal_*.json'):
        x.unlink()
    _, nama = titik_misi()
    kl, pl = Klien(), Peluncur(folder)
    try:
        kl.tunggu_siap()
        kl.tunggu_waktu(T_TUNGGU_AWAL)
        print('IK 7 titik:')
        ik = ik_titik(kl)
        cat = langsung(kl, [np.array(c['q']) for c in ik], nama, pipeline)
        kl.tunggu_waktu(kl.t() + T_SETELAH + 0.3)
    finally:
        pl.tutup()
        kl.tutup()
    (folder / 'misi.json').write_text(json.dumps({'segmen': cat, 'ik': ik}, indent=1))
    kl.simpan_log(folder / 'log.csv')
    return ik


# ------------------------------------------------------------------ ringkasan
def _f(v, d=3):
    return '(' + ', '.join(f'{x:.{d}g}' for x in v) + ')'


KUNCI = {'waktu misi total (s)': ['waktu_misi'], '|τ| maks (N·m)': ['tau_maks'],
         'lompatan torsi maks (N·m/langkah)': ['lompatan_tau_maks'],
         'variasi torsi (N·m/s)': ['variasi_tau_per_s'], 'RMSE ujung selama gerak (mm)': ['rmse_ujung_mm'],
         'galat ujung maks selama gerak (mm)': ['galat_ujung_maks_mm'],
         'galat ujung HOME akhir (mm)': ['galat_home_akhir_mm']}


def sebaran(nm, runs):
    """Sebaran antar-run (maks - min) relatif terhadap rata-rata, None bila identik / tak dihitung."""
    if nm not in KUNCI:
        return None
    v = np.array([np.atleast_1d(r[KUNCI[nm][0]]) for r in runs], float)
    rentang = v.max(0) - v.min(0)
    if not rentang.any():
        return None
    rel = rentang / np.maximum(np.abs(v.mean(0)), 1e-300)
    return f'{rel.max() * 100:.2g}%'


def tabel_r3(H, rek):
    L = ['# Tahap 6 langkah C: perbandingan profil waktu (R3) dan demo MoveIt', '',
         'PID nominal; jalur geometris sama (garis lurus sendi antar 7 joint goal); setiap segmen berhenti.',
         'Setiap sel: nilai run 1, sebaran antar 3 run (maks-min relatif) bila tidak identik, [durasi gerak total]. **Selisih galat/torsi antar profil mencampur efek '
         'kehalusan profil dan kecepatannya (durasi berbeda)**; tidak ada profil yang dipilih.', '']
    metrik = [('durasi gerak (s)', lambda h: f'{h["durasi_gerak"]:.3f}'),
              ('waktu misi total (s)', lambda h: f'{h["waktu_misi"]:.3f}'),
              ('|q̈| ref maks titik MoveIt (rad/s²)', lambda h: _f(h['acc_titik_moveit_maks'])),
              ('|q̈| ref maks interpolasi 1 ms (rad/s²)', lambda h: _f(h['acc_interp_maks'])),
              ('jerk ref maks (rad/s³)', lambda h: _f(h['jerk_interp_maks'])),
              ('|τ| maks (N·m)', lambda h: _f(h['tau_maks'])),
              ('lompatan torsi maks (N·m/langkah)', lambda h: _f(h['lompatan_tau_maks'])),
              ('variasi torsi (N·m/s)', lambda h: _f(h['variasi_tau_per_s'])),
              ('langkah jenuh', lambda h: str(h['jenuh_langkah'])),
              ('RMSE ujung selama gerak (mm)', lambda h: f'{h["rmse_ujung_mm"]:.4f}'),
              ('galat ujung maks selama gerak (mm)', lambda h: f'{h["galat_ujung_maks_mm"]:.4f}'),
              ('galat ujung akhir diam ambil / letak (mm)',
               lambda h: f'{h["galat_akhir_diam_mm"]["ambil"]:.2e} / {h["galat_akhir_diam_mm"]["letak"]:.2e}'),
              ('galat ujung HOME akhir (mm)', lambda h: f'{h["galat_home_akhir_mm"]:.2e}')]
    for b in BEBAN_R3:
        L += [f'## Beban {b:g} kg', '', '| metrik | ' + ' | '.join(NAMA_PROFIL[p] for p in PROFIL) + ' |',
              '|---|---|---|---|']
        for nm, fn in metrik:
            sel = []
            for p in PROFIL:
                runs = H[p][b]
                v = fn(runs[0])
                sb = sebaran(nm, runs)
                sel.append(f'{v}{"" if sb is None else f" (sebaran {sb})"} [{runs[0]["durasi_gerak"]:.2f} s]')
            L.append(f'| {nm} | ' + ' | '.join(sel) + ' |')
        L.append('')
    L += ['## Durasi per segmen (s)', '', '| segmen | ' + ' | '.join(NAMA_PROFIL[p] for p in PROFIL) + ' |',
          '|---|---|---|---|']
    for k in range(7):
        L.append(f'| {H["kuintik"][0.0][0]["segmen"][k]["nama"]} | ' + ' | '.join(
            f'{H[p][0.0][0]["segmen"][k]["durasi"]:.3f}' for p in PROFIL) + ' |')
    L.append('')
    return L


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--langsung', action='store_true', help='demo: Gazebo + move_group sudah jalan')
    ap.add_argument('--pipeline', default='pilz_totg', choices=PIPELINE + ('ompl',))
    ap.add_argument('--siapkan', action='store_true')
    ap.add_argument('--r3', action='store_true')
    ap.add_argument('--demo-otomatis', action='store_true')
    ap.add_argument('--hanya-hitung', action='store_true')
    a = ap.parse_args(argv)

    if a.langsung:                                   # demo GUI oleh pengguna
        _, nama = titik_misi()
        kl = Klien()
        try:
            kl.tunggu_siap()
            print('IK 7 titik (/compute_ik, tebakan ik_aman, verifikasi + jaga_cabang):')
            ik = ik_titik(kl)
            print(f'eksekusi lewat MoveIt ({a.pipeline}) -> jembatan -> kontroler:')
            langsung(kl, [np.array(c['q']) for c in ik], nama, a.pipeline)
            print('misi selesai')
        finally:
            kl.tutup()
        return

    AKAR.mkdir(parents=True, exist_ok=True)
    f_rek = AKAR / 'rekaman' / 'rekaman.json'
    if a.siapkan and not a.hanya_hitung:
        jalankan_siapkan()
    rek = json.loads(f_rek.read_text())
    if a.r3 and not a.hanya_hitung:
        for p in PROFIL:
            for b in BEBAN_R3:
                for i in range(1, N_ULANG + 1):
                    folder = AKAR / 'r3' / p / f'beban_{b:g}' / f'run{i}'
                    if (folder / 'log.csv').exists():
                        continue
                    print(f'== R3 {p} beban {b} run {i}', flush=True)
                    satu_putar(folder, rek['profil'][p], b)
    if a.demo_otomatis and not a.hanya_hitung:
        for i in range(1, N_ULANG + 1):
            folder = AKAR / 'demo' / f'run{i}'
            if (folder / 'log.csv').exists():
                continue
            print(f'== demo otomatis run {i}', flush=True)
            satu_langsung(folder, None)
    # ringkasan (hanya bila semua run R3 ada)
    if not all((AKAR / 'r3' / p / f'beban_{b:g}' / f'run{i}' / 'log.csv').exists()
               for p in PROFIL for b in BEBAN_R3 for i in range(1, N_ULANG + 1)):
        print('data R3 belum lengkap; ringkasan dilewati')
        return
    H = {p: {b: [analisis_run(AKAR / 'r3' / p / f'beban_{b:g}' / f'run{i}', rek['ik'])
                 for i in range(1, N_ULANG + 1)] for b in BEBAN_R3} for p in PROFIL}
    D = []
    for i in range(1, N_ULANG + 1):
        fd = AKAR / 'demo' / f'run{i}'
        if (fd / 'log.csv').exists():
            D.append(analisis_run(fd, json.loads((fd / 'misi.json').read_text())['ik']))
    (AKAR / 'hasil.json').write_text(json.dumps({'r3': {p: {str(b): v for b, v in d.items()} for p, d in H.items()},
                                                 'demo': D}, indent=1))
    L = tabel_r3(H, rek)
    L += ['## Kriteria lolos per run', '', '| run | lulus | gagal |', '|---|---|---|']
    for p in PROFIL:
        for b in BEBAN_R3:
            for i, h in enumerate(H[p][b], 1):
                g = [k for k, v in h['lulus'].items() if not v]
                L.append(f'| R3 {NAMA_PROFIL[p]} {b:g} kg run{i} | {"YA" if not g else "TIDAK"} | {g} |')
    for i, h in enumerate(D, 1):
        g = [k for k, v in h['lulus'].items() if not v]
        L.append(f'| demo otomatis pilz_totg run{i} | {"YA" if not g else "TIDAK"} | {g} |')
    L += ['', '## IK 7 titik (rekaman)', '', '| titik | sumber | label | jarak ke ik_aman (mrad) | galat FK (mm) | waktu (ms) |',
          '|---|---|---|---|---|---|']
    for c in rek['ik']:
        L.append(f'| {c["nama"]} | {c["sumber"]} | {c["label"]} | {c.get("jarak", float("nan")) * 1e3:.3g} | '
                 f'{c.get("galat_fk", float("nan")) * 1e3:.2e} | {c["waktu_ik_ms"]:.2f} |')
    md = '\n'.join(L) + '\n'
    (AKAR / 'ringkasan.md').write_text(md)
    print(md)
