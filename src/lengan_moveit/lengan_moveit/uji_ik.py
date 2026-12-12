"""Uji tahap 6 langkah B: IK MoveIt (KDL position_only, /compute_ik) vs ik_aman (siku atas).

    ros2 run lengan_moveit uji_ik --rencana        # buat dan tampilkan target saja (tanpa ROS)
    ros2 run lengan_moveit uji_ik                  # jalankan (Gazebo + move_group tanpa GUI)
    ros2 run lengan_moveit uji_ik --hanya-hitung   # ringkasan ulang dari hasil.json

Definisi beku (target, benih, tebakan, kriteria): docs/penjelasan.md, Tahap 6 langkah B.
Hasil: ~/ros2_ws/hasil/tahap6/langkah_b/
"""
from __future__ import annotations

import argparse
import json
import math
import time
from pathlib import Path

import numpy as np

from lengan_kinematika import kinematika as K
from lengan_kinematika import validasi as V

AKAR = Path.home() / 'ros2_ws' / 'hasil' / 'tahap6' / 'langkah_b'
HOME = np.array([0.0, 0.5, -1.0])
SENDI = ('joint1', 'joint2', 'joint3')

N_UTAMA, BENIH_UTAMA = 500, 2026
RHO_UTAMA, Z_UTAMA, PHI_UTAMA = (0.10, 0.30), (0.02, 0.15), (-math.pi / 2, math.pi / 2)
N_BATAS_PER_KELOMPOK, BENIH_BATAS = 10, 2027
KELOMPOK_BATAS = ('jangkau_maks', 'jangkau_min', 'dekat_sumbu')
BENIH_TEBAKAN_ACAK = 3026
TEBAKAN = ('a_ik_aman', 'b_home', 'c_acak')

TIMEOUT_IK = 0.05        # s, sama dengan kinematics.yaml
TOL_FK = 1e-4            # m
TOL_JARAK = 1e-3         # rad


# ------------------------------------------------------------------ target (tanpa ROS)
def _valid(p):
    try:
        return np.array(V.ik_aman(p, 'atas', HOME).q)
    except K.IKError:
        return None


def target_utama():
    rng = np.random.default_rng(BENIH_UTAMA)
    out, dibuang = [], 0
    while len(out) < N_UTAMA:
        phi = rng.uniform(*PHI_UTAMA)
        rho = math.sqrt(rng.uniform(RHO_UTAMA[0] ** 2, RHO_UTAMA[1] ** 2))
        z = rng.uniform(*Z_UTAMA)
        p = (rho * math.cos(phi), rho * math.sin(phi), z)
        q = _valid(p)
        if q is None:
            dibuang += 1
            continue
        out.append({'id': f'u{len(out):03d}', 'set': 'utama', 'kelompok': 'utama', 'p': p,
                    'q_aman': q.tolist()})
    return out, dibuang


def _titik_batas(rng, kelompok):
    phi = rng.uniform(-math.pi / 2, math.pi / 2)
    if kelompok == 'dekat_sumbu':
        rho, z = rng.uniform(0.003, 0.020), rng.uniform(0.15, 0.40)
        phi = rng.uniform(-math.pi, math.pi)
        return (rho * math.cos(phi), rho * math.sin(phi), z)
    if kelompok == 'jangkau_maks':
        d, th = rng.uniform(0.340, 0.349), rng.uniform(-0.2, 0.8)
    else:
        d, th = rng.uniform(K.JANGKAU_MIN + 0.001, K.JANGKAU_MIN + 0.010), rng.uniform(-0.5, 1.2)
    return (d * math.cos(th) * math.cos(phi), d * math.cos(th) * math.sin(phi), K.L1 + d * math.sin(th))


def target_batas():
    rng = np.random.default_rng(BENIH_BATAS)
    out, dibuang = [], {k: 0 for k in KELOMPOK_BATAS}
    for kel in KELOMPOK_BATAS:
        n = 0
        while n < N_BATAS_PER_KELOMPOK:
            p = _titik_batas(rng, kel)
            q = _valid(p)
            if q is None:
                dibuang[kel] += 1
                continue
            out.append({'id': f'{kel[:2]}{n:02d}', 'set': 'batas', 'kelompok': kel, 'p': p,
                        'q_aman': q.tolist()})
            n += 1
    return out, dibuang


def tebakan_acak(n):
    rng = np.random.default_rng(BENIH_TEBAKAN_ACAK)
    lo = np.array([b[0] for b in K.BATAS])
    hi = np.array([b[1] for b in K.BATAS])
    return rng.uniform(lo, hi, size=(n, 3))


def semua_target():
    u, du = target_utama()
    b, db = target_batas()
    acak = tebakan_acak(len(u) + len(b))
    for t, g in zip(u + b, acak):
        t['tebakan'] = {'a_ik_aman': t['q_aman'], 'b_home': HOME.tolist(), 'c_acak': g.tolist()}
    return u + b, {'utama': du, **db}


# ------------------------------------------------------------------ penilaian (tanpa ROS)
def _beda_sudut(a, b):
    d = np.asarray(a, float) - np.asarray(b, float)
    d[0] = (d[0] + math.pi) % (2 * math.pi) - math.pi
    return float(np.linalg.norm(d))


def label_cabang(q):
    """(bahu, siku) dari solusi ik_semua(fk(q)) terdekat dengan q (q1 dibungkus untuk pencocokan)."""
    sol = K.ik_semua(K.fk(q), q[0])
    s = min(sol, key=lambda x: _beda_sudut(x.q, q))
    return s.bahu, s.siku, _beda_sudut(s.q, q)


def nilai(target, q, konvergen):
    """Catatan satu panggilan. q = None bila tidak konvergen."""
    r = {'konvergen': bool(konvergen)}
    if not konvergen:
        r['berhasil'] = False
        return r
    q = np.asarray(q, float)
    bahu, siku, beda_label = label_cabang(q)
    r.update(q=q.tolist(), galat_fk=float(np.linalg.norm(K.fk(q) - np.array(target['p']))),
             bahu=bahu, siku=siku, beda_label=beda_label,
             jarak=float(K.jarak_sendi(q, target['q_aman'])), aman=bool(V.validasi(q).aman))
    r['berhasil'] = (r['galat_fk'] <= TOL_FK and bahu == 'depan' and siku == 'atas'
                     and r['jarak'] <= TOL_JARAK and r['aman'])
    r['kasus'] = not r['berhasil']
    return r


# ------------------------------------------------------------------ ROS
class KlienIK:
    def __init__(self):
        import rclpy
        from moveit_msgs.srv import GetPositionIK
        from rclpy.node import Node
        self.rclpy = rclpy
        rclpy.init()
        self.node = Node('uji_ik')
        self.cli = self.node.create_client(GetPositionIK, '/compute_ik')

    def tunggu(self, batas=120):
        if not self.cli.wait_for_service(timeout_sec=batas):
            raise RuntimeError('/compute_ik tidak tersedia')

    def ik(self, p, tebakan):
        from moveit_msgs.msg import MoveItErrorCodes
        from moveit_msgs.srv import GetPositionIK
        req = GetPositionIK.Request()
        r = req.ik_request
        r.group_name = 'lengan'
        r.ik_link_name = 'tool0'
        r.avoid_collisions = False
        r.robot_state.joint_state.name = list(SENDI)
        r.robot_state.joint_state.position = [float(x) for x in tebakan]
        r.pose_stamped.header.frame_id = 'world'
        r.pose_stamped.pose.position.x, r.pose_stamped.pose.position.y, r.pose_stamped.pose.position.z = \
            (float(v) for v in p)
        r.pose_stamped.pose.orientation.w = 1.0
        r.timeout.sec, r.timeout.nanosec = 0, int(TIMEOUT_IK * 1e9)
        t0 = time.perf_counter()
        f = self.cli.call_async(req)
        self.rclpy.spin_until_future_complete(self.node, f, timeout_sec=5.0)
        dt = time.perf_counter() - t0
        res = f.result()
        if res is None:
            return False, None, dt, None
        kode = res.error_code.val
        js = res.solution.joint_state
        q = None
        if kode == MoveItErrorCodes.SUCCESS:
            q = [js.position[list(js.name).index(s)] for s in SENDI]
        return kode == MoveItErrorCodes.SUCCESS, q, dt, kode

    def tutup(self):
        self.node.destroy_node()
        self.rclpy.try_shutdown()


def jalankan(targets):
    from .uji_langkah_a import Peluncur
    AKAR.mkdir(parents=True, exist_ok=True)
    kl = KlienIK()
    pl = Peluncur(AKAR)
    hasil = []
    try:
        kl.tunggu()
        time.sleep(3.0)               # move_group dan lengan tenang di HOME
        for i, t in enumerate(targets):
            baris = {'id': t['id'], 'set': t['set'], 'kelompok': t['kelompok'], 'p': t['p'],
                     'q_aman': t['q_aman'], 'hasil': {}}
            for nama in TEBAKAN:
                ok, q, dt, kode = kl.ik(t['p'], t['tebakan'][nama])
                r = nilai(t, q, ok)
                r.update(waktu_ms=dt * 1e3, kode=kode, tebakan=t['tebakan'][nama])
                baris['hasil'][nama] = r
            hasil.append(baris)
            if i % 50 == 0:
                print(f'{i}/{len(targets)}', flush=True)
    finally:
        pl.tutup()
        kl.tutup()
    return hasil


# ------------------------------------------------------------------ ringkasan
def ringkas(hasil, set_, nama):
    R = [b['hasil'][nama] for b in hasil if b['set'] == set_]
    k = [r for r in R if r['konvergen']]
    n = len(R)
    cab = {}
    for r in k:
        lab = f'{r["bahu"]}/{r["siku"]}'
        cab[lab] = cab.get(lab, 0) + 1
    arr = lambda key: np.array([r[key] for r in k]) if k else np.array([np.nan])
    w = np.array([r['waktu_ms'] for r in R])
    return {
        'n': n, 'konvergen': len(k), 'berhasil': sum(r['berhasil'] for r in R),
        'kasus': sum(r.get('kasus', False) for r in R), 'gagal_konvergen': n - len(k),
        'cabang': cab, 'tidak_aman': sum(not r['aman'] for r in k),
        'galat_fk_med_mm': float(np.median(arr('galat_fk')) * 1e3),
        'galat_fk_maks_mm': float(np.max(arr('galat_fk')) * 1e3),
        'jarak_med_mrad': float(np.median(arr('jarak')) * 1e3),
        'jarak_maks_mrad': float(np.max(arr('jarak')) * 1e3),
        'waktu_med_ms': float(np.median(w)), 'waktu_p95_ms': float(np.percentile(w, 95)),
        'waktu_maks_ms': float(np.max(w)),
    }


def markdown(hasil, dibuang):
    L = ['# Tahap 6 langkah B: IK MoveIt (KDL position_only) vs ik_aman', '',
         f'Target dibuang saat pengambilan (tidak lolos ik_aman): {dibuang}', '']
    for set_, judul in (('utama', '500 titik utama (benih 2026)'), ('batas', '30 titik batas (benih 2027)')):
        L += [f'## {judul}', '',
              '| tebakan | berhasil | konvergen | kasus | gagal konvergen | cabang (konvergen) | tidak aman | '
              'galat FK med / maks (mm) | jarak ke ik_aman med / maks (mrad) | waktu med / p95 / maks (ms) |',
              '|---|---|---|---|---|---|---|---|---|---|']
        for nama in TEBAKAN:
            s = ringkas(hasil, set_, nama)
            cab = ', '.join(f'{k} {v}' for k, v in sorted(s['cabang'].items()))
            L.append(f'| {nama} | {s["berhasil"]}/{s["n"]} ({100 * s["berhasil"] / s["n"]:.1f}%) | '
                     f'{s["konvergen"]} | {s["kasus"]} | {s["gagal_konvergen"]} | {cab} | {s["tidak_aman"]} | '
                     f'{s["galat_fk_med_mm"]:.2e} / {s["galat_fk_maks_mm"]:.2e} | '
                     f'{s["jarak_med_mrad"]:.3g} / {s["jarak_maks_mrad"]:.4g} | '
                     f'{s["waktu_med_ms"]:.2f} / {s["waktu_p95_ms"]:.2f} / {s["waktu_maks_ms"]:.2f} |')
        if set_ == 'batas':
            L += ['', '| kelompok | ' + ' | '.join(f'{n} berhasil' for n in TEBAKAN) + ' |',
                  '|---|---|---|---|']
            for kel in KELOMPOK_BATAS:
                sel = [b for b in hasil if b['kelompok'] == kel]
                L.append(f'| {kel} | ' + ' | '.join(
                    f'{sum(b["hasil"][n]["berhasil"] for b in sel)}/{len(sel)}' for n in TEBAKAN) + ' |')
        L.append('')
    L += ['## Contoh kasus (maks 5 per tebakan per set)', '',
          '| set | tebakan | target | p (m) | q KDL | cabang | galat FK (mm) | jarak (mrad) | aman |',
          '|---|---|---|---|---|---|---|---|---|']
    for set_ in ('utama', 'batas'):
        for nama in TEBAKAN:
            ks = [b for b in hasil if b['set'] == set_ and b['hasil'][nama].get('kasus')][:5]
            for b in ks:
                r = b['hasil'][nama]
                L.append(f'| {set_} | {nama} | {b["id"]} | {np.round(b["p"], 3).tolist()} | '
                         f'{np.round(r["q"], 3).tolist()} | {r["bahu"]}/{r["siku"]} | {r["galat_fk"] * 1e3:.3g} | '
                         f'{r["jarak"] * 1e3:.4g} | {"ya" if r["aman"] else "TIDAK"} |')
    s = ringkas(hasil, 'utama', 'a_ik_aman')
    L += ['', f'**Kriteria beku (tebakan a, 500 utama, ≥ 95%):** {100 * s["berhasil"] / s["n"]:.1f}% → '
          f'{"LULUS" if s["berhasil"] >= 0.95 * s["n"] else "TIDAK LULUS"}', '']
    return '\n'.join(L)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--rencana', action='store_true')
    ap.add_argument('--hanya-hitung', action='store_true')
    a = ap.parse_args(argv)
    targets, dibuang = semua_target()
    if a.rencana:
        u = np.array([t['p'] for t in targets if t['set'] == 'utama'])
        rho = np.hypot(u[:, 0], u[:, 1])
        print(f'{len(targets)} target; dibuang {dibuang}')
        print(f'utama: rho {rho.min():.3f}–{rho.max():.3f}, z {u[:, 2].min():.3f}–{u[:, 2].max():.3f}, '
              f'phi {np.arctan2(u[:, 1], u[:, 0]).min():.2f}–{np.arctan2(u[:, 1], u[:, 0]).max():.2f}')
        for t in targets:
            if t['set'] == 'batas' and t['id'].endswith('00'):
                print(t['kelompok'], np.round(t['p'], 4).tolist(), np.round(t['q_aman'], 3).tolist())
        return
    AKAR.mkdir(parents=True, exist_ok=True)
    f = AKAR / 'hasil.json'
    if not a.hanya_hitung:
        (AKAR / 'target.json').write_text(json.dumps({'dibuang': dibuang, 'target': targets}, indent=1))
        hasil = jalankan(targets)
        f.write_text(json.dumps(hasil, indent=1))
    hasil = json.loads(f.read_text())
    md = markdown(hasil, dibuang)
    (AKAR / 'ringkasan.md').write_text(md)
    print(md)
