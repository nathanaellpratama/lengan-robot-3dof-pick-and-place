"""Tahap 8 (skala 4): E1 kuintik, E2 rekaman MoveIt, E3 lepas di udara, beban sampai 25,6 kg.

Rancangan beku: docs/tahap8_rancangan.md (tag rancangan-beku-tahap8). Semua dengan LENGAN_SKALA=4.

    ros2 run lengan_pnp tahap8 --rekam                 # E2: rekam trajektori MoveIt satu kali + validasi
    ros2 run lengan_pnp tahap8 --daftar                # daftar run dan statusnya
    ros2 run lengan_pnp tahap8 --jalankan [--kel E1_utama E3 ...] [--serentak 4]
    ros2 run lengan_pnp tahap8 --satu <id> --domain 61 # satu run (dipanggil oleh --jalankan)

Satu run = satu proses dengan ROS_DOMAIN_ID dan GZ_PARTITION sendiri. Run yang sudah sah dilewati;
run tidak sah (galat alur) dipindah ke tidak_sah/ beserta alasannya dan diulang paling banyak 2 kali.
Metrik, tabel, dan grafik: analisis_tahap8.py.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import queue
import shutil
import signal
import subprocess
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

from lengan_eksperimen import jalankan as J
from lengan_eksperimen import metrik as M
from lengan_eksperimen import skenario as S
from lengan_eksperimen.evaluasi import BENIH_DERAU
from lengan_kinematika import skala as SK
from lengan_kinematika import trajektori as T
from lengan_pnp import gripper as GR
from lengan_pnp import misi as MI
from lengan_pnp import pasangan as PS
from lengan_pnp import tahap7 as T7

AKAR = SK.akar_hasil() / 'tahap8'
DOCS = SK.akar_ws() / 'docs' / 'tahap8_hasil'


def _data(nama: str) -> Path:
    lokal = Path(__file__).resolve().parents[1] / 'data' / nama
    if lokal.exists():
        return lokal
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('lengan_pnp')) / 'data' / nama


F_REKAMAN = _data('rekaman_moveit_s4.json')  # rekaman beku jalur B (E2)
TAG = 'rancangan-beku-tahap8'
KONTROLER = T7.KONTROLER
MASSA = (0.0, SK.massa(0.1), SK.massa(0.2), SK.massa(0.3), SK.massa(0.4))
MASSA_LAMA, MASSA_BERAT = MASSA[:3], MASSA[3:]
TORSI_MARGIN = 0.8 * SK.EFFORT_MAKS          # syarat beban berat (torsi model)
T_LEPAS_E3, T_AKHIR_E3 = 10.0, 14.0          # waktu kontroler
# Sambungan antar-segmen rekaman: 1 us, lebih pendek dari langkah kontrol 1 ms, sehingga tidak ada
# sampel di dalamnya (T7). Dengan 1 ms ada satu sampel percepatan buatan 18.4 rad/s^2 (bukan dari MoveIt).
JEDA = 1e-6
BATAS_RUN = 420                              # s dinding per run
DOMAIN_AWAL = 61


# ------------------------------------------------------------------ daftar run
@dataclass(frozen=True)
class Tugas:
    kel: str                # E1_utama, E1_acak, E1_derau, E2, E3, ulang_E1, ulang_E2, ulang_E3
    pasangan: str
    kontroler: str
    massa: float
    benih: int | None = None

    @property
    def jenis(self):
        return self.kel.replace('ulang_', '')[:2]

    @property
    def id(self):
        b = '' if self.benih is None else f'/benih_{self.benih}'
        return f'{self.kel}/{self.pasangan}/{self.kontroler}/massa_{self.massa:g}{b}'

    @property
    def folder(self) -> Path:
        return AKAR / self.id


def daftar() -> list[Tugas]:
    acak = [p.nama for p in T7.muat_pasangan('evaluasi')]
    t = [Tugas(f'ulang_{e}', 'utama', k, SK.massa(0.2)) for e in ('E1', 'E2', 'E3') for k in KONTROLER]
    t += [Tugas('E1_utama', 'utama', k, m) for m in MASSA_BERAT for k in KONTROLER]
    t += [Tugas('E3', 'utama', k, m) for m in MASSA[1:] for k in KONTROLER]
    t += [Tugas('E2', 'utama', k, m) for m in MASSA for k in KONTROLER]
    t += [Tugas('E1_derau', 'utama', k, SK.massa(0.1), b) for b in BENIH_DERAU for k in KONTROLER]
    t += [Tugas('E1_acak', p, k, m) for p in acak for m in MASSA_BERAT for k in KONTROLER]
    return t


def pasangan(nama: str) -> PS.Pasangan:
    return T7.UTAMA if nama == 'utama' else next(p for p in T7.muat_pasangan('evaluasi') if p.nama == nama)


# ------------------------------------------------------------------ E2: rekaman MoveIt
def gabung_segmen(segmen, nama_titik) -> tuple[T.Trajektori, list]:
    """Sambung segmen rekaman: diam T_DIAM di ambil/letak, segmen tahan JEDA di titik lain
    (tidak pernah tersampel; diperiksa di cek_sambungan).
    Titik awal segmen = titik akhir segmen sebelumnya (seperti ganti_titik_awal di jembatan).
    Kembalikan (trajektori, [(nama, t_tiba, t_lanjut, q_awal, q_target)])."""
    from lengan_moveit import jembatan_inti as JI
    ns = lambda t: round(t * 1e9) / 1e9                                     # noqa: E731
    titik, henti, t0, q_lalu = [], [], 0.0, S.HOME.copy()
    nol = np.zeros(3)
    for (tt, sendi), nama in zip(segmen, nama_titik):
        tr = JI.dari_titik(sendi, tt)
        sel = float(np.abs(tr.titik[0].q - q_lalu).max())
        if sel > 1e-4:
            raise ValueError(f'segmen {nama}: titik awal berjarak {sel} rad dari akhir segmen sebelumnya')
        tr.titik[0].q = q_lalu.copy()
        titik += [T.Titik(ns(t0 + p.t), p.q.copy(), p.qd.copy(), p.qdd.copy()) for p in tr.titik]
        t_tiba, q_akhir = titik[-1].t, titik[-1].q.copy()
        diam = S.T_DIAM if nama in ('ambil', 'letak') else JEDA
        if nama in ('ambil', 'letak'):        # tahan dengan percepatan nol selama diam
            titik += [T.Titik(ns(t_tiba + JEDA), q_akhir.copy(), nol, nol),
                      T.Titik(ns(t_tiba + diam - JEDA), q_akhir.copy(), nol, nol)]
        henti.append((nama, t_tiba, ns(t_tiba + diam), q_lalu, q_akhir))
        t0, q_lalu = ns(t_tiba + diam), q_akhir
    return T.Trajektori(titik, 'kuintik'), henti


def cek_sambungan(traj: T.Trajektori):
    """Tidak boleh ada langkah kontrol (kelipatan 1 ms) di dalam segmen sambungan."""
    for a, b in zip(traj.titik[:-1], traj.titik[1:]):
        if b.t - a.t < 0.5e-3:
            k = math.ceil((a.t - 1e-12) / 1e-3) * 1e-3
            if a.t + 1e-12 < k < b.t - 1e-12:
                raise ValueError(f'langkah kontrol {k} jatuh di sambungan [{a.t}, {b.t}]')


def muat_rekaman() -> dict:
    return json.loads(F_REKAMAN.read_text())


def rencana_e2() -> S.Rencana:
    d = muat_rekaman()
    nama = [c['nama'] for c in d['ik']]
    traj, hen = gabung_segmen([(s, d['sendi']) for s in d['segmen']], nama)
    cek_sambungan(traj)
    t_akhir = round(S.T_MULAI + traj.durasi + S.T_TUNGGU, 3)
    hs = [S.Henti(S.T_MULAI + a, S.T_MULAI + b, qa.copy(), qt.copy(), n) for n, a, b, qa, qt in hen]
    hs[-1].t_lanjut = t_akhir
    return S.Rencana('pnp_moveit', 'pnp', traj, t_akhir, hs, {}, 'rekaman pilz_totg')


def rekam():
    """E2 langkah 1-3: IK + rencana pilz_totg sekali, simpan, lalu validasi."""
    from lengan_moveit import misi_moveit as MM
    if F_REKAMAN.exists():
        raise SystemExit(f'{F_REKAMAN} sudah ada; rekaman hanya dibuat satu kali')
    f = AKAR / 'E2_rekaman'
    f.mkdir(parents=True, exist_ok=True)
    kl, pl = MM.Klien(), MM.Peluncur(f)
    try:
        kl.tunggu_siap()
        ik = MM.ik_titik(kl)
        seg, q_lalu, sendi = [], S.HOME, None
        for c in ik:
            hasil = None
            for _ in range(3):
                hasil, kode = kl.rencana(q_lalu, np.array(c['q']), 'pilz_totg')
                if hasil:
                    break
            if not hasil:
                raise RuntimeError(f'{c["nama"]}: rencana gagal (kode {kode})')
            seg.append(hasil[0])
            sendi = hasil[1]
            q_lalu = np.array(c['q'])
    finally:
        pl.tutup()
        kl.tutup()
    DOCS.mkdir(parents=True, exist_ok=True)
    F_REKAMAN.write_text(json.dumps(J.ke_json({'pipeline': 'pilz_totg', 'skala': SK.S, 'sendi': sendi,
                                               'ik': ik, 'segmen': seg})))
    print('sha256', sha_rekaman())


def sha_rekaman() -> str:
    return hashlib.sha256(F_REKAMAN.read_bytes()).hexdigest()


def validasi_beban(traj: T.Trajektori, massa: float) -> dict:
    """Syarat beban berat: validasi jembatan setiap 1 ms + margin torsi 20%."""
    from lengan_moveit import jembatan_inti as JI
    h = JI.validasi_paralel(traj, massa + GR.massa_total())
    return {'massa': massa, 'aman': h.aman, 'tau_maks': h.tau_maks.tolist(), 'qd_maks': h.qd_maks.tolist(),
            'margin_ok': bool((h.tau_maks <= TORSI_MARGIN).all()), 'ringkas': str(h),
            'lolos': bool(h.aman and (h.tau_maks <= TORSI_MARGIN).all())}


def k1_traj(p, r: S.Rencana) -> dict:
    g = PS.geometri(p, r)
    sy = {'gripper_lantai': g['z_gripper_min'] >= PS.K1_GRIPPER_LANTAI,
          'gripper_kolom': g['kolom_gripper_min'] >= PS.K1_KOLOM,
          'gripper_link2': g['link2_gripper_min'] >= PS.K1_GRIPPER_LINK2,
          'gripper_objek': min(g['gripper_objek_sebelum'], g['gripper_objek_sesudah']) >= PS.K1_CELAH_GRIPPER_OBJEK,
          'link_objek': min(g['link_objek_sebelum'], g['link_objek_sesudah']) >= PS.K1_CELAH_LINK_OBJEK,
          'objek_dibawa_z': g['z_objek_dibawa_min'] >= PS.K1_SUDUT_OBJEK_Z,
          'objek_dibawa_kolom': g['kolom_objek_dibawa_min'] >= PS.K1_KOLOM}
    return {'syarat': sy, 'geometri': g, 'lolos': all(sy.values())}


def _validasi_kerja(a):
    nama, m = a
    r = rencana_e2() if nama == 'E2' else PS.rencana(pasangan(nama), 0.0)
    return nama, validasi_beban(r.traj, m)


def validasi_semua() -> dict:
    """Syarat beban berat untuk semua referensi + validasi per segmen dan K1 rekaman E2."""
    from concurrent.futures import ProcessPoolExecutor

    from lengan_moveit import jembatan_inti as JI
    out = {'margin_torsi': TORSI_MARGIN, 'massa_gripper': GR.massa_total(), 'sha256_rekaman': sha_rekaman()}
    d = muat_rekaman()
    q_lalu, per_seg = S.HOME, []
    for c, s in zip(d['ik'], d['segmen']):
        _, sel, h = JI.siapkan(d['sendi'], s, q_lalu, MASSA[-1] + GR.massa_total())   # raise bila ditolak
        per_seg.append({'titik': c['nama'], 'selisih_awal': sel, 'validasi': str(h), 'durasi': s[-1][0]})
        q_lalu = np.array(s[-1][1])
    out['E2_segmen'] = per_seg
    r = rencana_e2()
    out['E2_durasi'] = r.traj.durasi
    out['E2_k1'] = k1_traj(T7.UTAMA, r)
    nama = ['utama', 'E2'] + [p.nama for p in T7.muat_pasangan('evaluasi')]
    with ProcessPoolExecutor(10) as ex:
        # 20 pasangan pada 0-12,8 kg sudah divalidasi di tahap 7 (K1 beku); di sini hanya beban berat
        h = list(ex.map(_validasi_kerja, [(n, m) for n in nama for m in
                                          (MASSA if n in ('utama', 'E2') else MASSA_BERAT)]))
    out['beban'] = {}
    for n, v in h:
        out['beban'].setdefault(n, []).append(v)
    from lengan_kinematika import dinamika as D
    out['E3_statis'] = [{'massa': m, 'tau': (t := D.gravitasi(S.HOME, m + GR.massa_total())).tolist(),
                         'lolos': bool(np.abs(t).max() <= TORSI_MARGIN)} for m in MASSA[1:]]
    (DOCS / 'validasi_beban.json').write_text(json.dumps(J.ke_json(out), indent=1))
    return out


# ------------------------------------------------------------------ E3
def _rpy(R):
    """roll, pitch, yaw (SDF: R = Rz(yaw) Ry(pitch) Rx(roll))."""
    return (math.atan2(R[2, 1], R[2, 2]), math.asin(-np.clip(R[2, 0], -1, 1)), math.atan2(R[1, 0], R[0, 0]))


def pose_objek_e3() -> tuple:
    """Pose objek di HOME dengan pose relatif terhadap gripper = pose nominal di titik ambil."""
    from lengan_kinematika import validasi as V
    from lengan_pnp import tata_letak as TL
    from lengan_pnp import uji_7a as U7
    q = np.array(V.ik_aman(np.array(S.OBJEK), 'atas').q)
    R, o = GR.frame_gripper(q)
    R0, c0 = U7.D._Rz(TL.yaw_titik(S.OBJEK)), np.array([S.OBJEK[0], S.OBJEK[1], MI.A / 2])
    Rh, oh = GR.frame_gripper(S.HOME)
    c = oh + Rh @ (R.T @ (c0 - o))
    return tuple(float(x) for x in (*c, *_rpy(Rh @ R.T @ R0)))


def rencana_dunia(t: Tugas) -> tuple[S.Rencana, MI.Dunia]:
    p = pasangan(t.pasangan)
    if t.jenis == 'E3':
        r = S.Rencana('lepas_udara', 'tahan', None, T_AKHIR_E3, [], {}, 'tahan HOME')
        pose = pose_objek_e3()
        d = MI.Dunia([MI.Objek('kubus', t.massa, pose[0], pose[1], pose6=pose)],
                     [MI.Kejadian('lekat', 'kubus', 0.0, x=pose[0], y=pose[1]),
                      MI.Kejadian('lepas', 'kubus', T_LEPAS_E3 + MI.OFFSET_T)],
                     MI.visual_meja(p.objek, p.tujuan),
                     tol={'jarak': 1e3, 'qd': 1e9, 'geser': 1e3, 'miring': 4.0})
        return r, d
    r = rencana_e2() if t.jenis == 'E2' else PS.rencana(p, t.massa + GR.massa_total())
    r.derau = t.benih is not None
    return r, PS.dunia(p, r, t.massa)


def param(t: Tugas) -> dict:
    p = MI.param_kontroler(t.kontroler)
    if t.benih is not None:
        p['derau'] = dict(S.DERAU, benih=t.benih)
    return p


# ------------------------------------------------------------------ satu run + kesahan
class TidakSah(Exception):
    pass


def cek_sah(t: Tugas, r: S.Rencana, d: MI.Dunia):
    """Galat ALUR saja (rancangan bagian 6); perilaku kontroler tidak pernah membuat run tidak sah."""
    f = t.folder
    data = np.loadtxt(f / 'run1.csv', delimiter=',', skiprows=1)
    tt = M.kolom(data, 't')
    if np.abs(np.diff(tt) - 1e-3).max() > 1e-6 or tt[-1] < r.t_akhir - 2e-3:
        raise TidakSah(f'rekaman berlubang atau terpotong (t akhir {tt[-1]})')
    pk = yaml.safe_load((f / 'param_kontroler.yaml').read_text())['kontroler_sendi']['ros__parameters']
    if pk != json.loads(json.dumps(J.ke_json(param(t)))):
        raise TidakSah('parameter kontroler tidak sesuai')
    if t.massa <= 0:
        return
    if f'<mass>{t.massa}</mass>' not in (f / 'run1_world.sdf').read_text():
        raise TidakSah('massa objek di world tidak sesuai')
    kj = MI.baca_kejadian(f / 'run1_kejadian.csv')
    if [k['jenis'] for k in kj] != ['lekat', 'lepas']:
        raise TidakSah(f'kejadian gripper tidak lengkap: {[k["jenis"] for k in kj]}')
    for k in kj:
        telat = k['t_sim'] - k['t_jadwal']
        if not -1e-9 <= telat < 1.01e-3 and not (t.jenis == 'E3' and k['jenis'] == 'lekat' and telat < 5e-3):
            raise TidakSah(f'{k["jenis"]} di t = {k["t_sim"]}, jadwal {k["t_jadwal"]}')
    if t.jenis == 'E3' and not all(k['berhasil'] for k in kj):
        raise TidakSah('E3: objek tidak terpasang sampai dilepas')


def jalankan_satu(t: Tugas):
    r, d = rencana_dunia(t)
    f = t.folder
    f.mkdir(parents=True, exist_ok=True)
    ft = f / 'run1_world.sdf'
    ft.write_text(MI.sdf_g2(d, f, 'run1'))
    J.Gazebo = MI.kelas_gazebo(ft)
    try:
        J.jalankan_satu(r, param(t), f, 1)
    except RuntimeError as e:
        raise TidakSah(f'alur: {e}') from None
    cek_sah(t, r, d)
    (f / 'sah.json').write_text(json.dumps({'id': t.id, 'domain': os.environ.get('ROS_DOMAIN_ID'),
                                            'selesai': time.strftime('%Y-%m-%d %H:%M:%S')}))


def arsipkan(t: Tugas, alasan: str):
    if not t.folder.exists():
        return
    n = 1
    while (tujuan := AKAR / 'tidak_sah' / f'{t.id.replace("/", "__")}__{n}').exists():
        n += 1
    tujuan.parent.mkdir(parents=True, exist_ok=True)
    shutil.move(str(t.folder), str(tujuan))
    (tujuan / 'alasan.txt').write_text(alasan + '\n')


# ------------------------------------------------------------------ antrean paralel
def jalankan_semua(tugas: list[Tugas], serentak: int) -> int:
    q = queue.Queue()
    for t in tugas:
        if not (t.folder / 'sah.json').exists():
            q.put((t, 1))
    n_total, kunci, gagal, selesai = q.qsize(), threading.Lock(), [], [0]
    print(f'{n_total} run antre ({len(tugas) - n_total} sudah ada), {serentak} serentak', flush=True)
    (AKAR / 'log').mkdir(parents=True, exist_ok=True)

    def kerja(slot):
        while True:
            try:
                t, coba = q.get_nowait()
            except queue.Empty:
                return
            log = AKAR / 'log' / (t.id.replace('/', '__') + '.txt')
            t0 = time.time()
            with open(log, 'a') as fl:
                kode = subprocess.run(['timeout', '-k', '30', str(BATAS_RUN), sys.executable, '-m',
                                       'lengan_pnp.tahap8', '--satu', t.id, '--domain', str(DOMAIN_AWAL + slot)],
                                      stdout=fl, stderr=subprocess.STDOUT).returncode
            sah = (t.folder / 'sah.json').exists()
            with kunci:
                if not sah:
                    baris = log.read_text().strip().splitlines()
                    alasan = f'kode {kode}: {baris[-1] if baris else "-"}'
                    arsipkan(t, alasan)
                    if coba < 3:
                        q.put((t, coba + 1))
                    else:
                        gagal.append(t.id)
                    print(f'TIDAK SAH {t.id} (percobaan {coba}): {alasan}', flush=True)
                else:
                    selesai[0] += 1
                    print(f'[{selesai[0]}/{n_total}] {t.id} {time.time() - t0:.0f} s', flush=True)

    th = [threading.Thread(target=kerja, args=(i,)) for i in range(serentak)]
    for x in th:
        x.start()
        time.sleep(3)
    for x in th:
        x.join()
    print(f'SELESAI: {selesai[0]}/{n_total} sah; gagal setelah 3 percobaan: {gagal}', flush=True)
    return 1 if gagal else 0


def tag_ada() -> bool:
    r = subprocess.run(['git', '-C', str(SK.akar_ws()), 'tag', '-l', TAG], capture_output=True, text=True)
    return r.stdout.strip() == TAG


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--rekam', action='store_true')
    ap.add_argument('--validasi', action='store_true')
    ap.add_argument('--daftar', action='store_true')
    ap.add_argument('--jalankan', action='store_true')
    ap.add_argument('--satu')
    ap.add_argument('--kel', nargs='*')
    ap.add_argument('--id', nargs='*')
    ap.add_argument('--serentak', type=int, default=4)
    ap.add_argument('--domain', type=int, default=DOMAIN_AWAL)
    a = ap.parse_args(argv)
    if SK.S != 4:
        raise SystemExit('tahap 8 memakai LENGAN_SKALA=4')
    if not tag_ada():
        print(f'PERINGATAN: tag {TAG} tidak ada di klon ini; rancangan tetap yang ada di kode', flush=True)
    os.environ['ROS_DOMAIN_ID'] = str(a.domain)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit('dihentikan oleh timeout'))   # agar Gazebo ikut ditutup
    semua = daftar()
    if a.satu:
        t = next(x for x in semua if x.id == a.satu)
        try:
            jalankan_satu(t)
        except TidakSah as e:
            print(f'TidakSah: {e}')
            return 3
        return 0
    if a.rekam:
        rekam()
    if a.rekam or a.validasi:
        o = validasi_semua()
        print('E2 durasi', o['E2_durasi'], 'K1', o['E2_k1']['lolos'], o['E2_k1']['syarat'])
        for m in MASSA:
            v = {n: next((x for x in b if x['massa'] == m), None) for n, b in o['beban'].items()}
            v = {n: x for n, x in v.items() if x}
            print(f'{m:g} kg: lolos {sum(x["lolos"] for x in v.values())}/{len(v)}; '
                  f'utama {np.round(v["utama"]["tau_maks"], 1)}, E2 {np.round(v["E2"]["tau_maks"], 1)}, '
                  f'maks semua {np.round(np.max([x["tau_maks"] for x in v.values()], axis=0), 1)}; '
                  f'qd maks E2 {np.round(v["E2"]["qd_maks"], 3)}')
    pilih = [t for t in semua if (not a.kel or t.kel in a.kel) and (not a.id or t.id in a.id)]
    if a.daftar:
        for t in pilih:
            print('sah  ' if (t.folder / 'sah.json').exists() else 'belum', t.id)
        print(len(pilih), 'run')
    if a.jalankan:
        return jalankan_semua(pilih, a.serentak)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
