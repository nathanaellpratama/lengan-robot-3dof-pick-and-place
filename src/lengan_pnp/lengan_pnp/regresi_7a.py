"""Uji Gazebo tahap 7A lewat launch tahap 7 (pnp.launch.py), PID nominal, tanpa menyetel ulang gain.

Memakai runner tahap 4 (lengan_eksperimen.jalankan.jalankan_satu) apa adanya; hanya kelas
peluncur Gazebo yang diganti agar meluncurkan pnp.launch.py dengan argumen tahap 7. Selama run,
pose kubus direkam dari transport Gazebo (/model/kubus/pose) untuk memeriksa kubus tidak tersentuh.

Kasus:
    false_polos  gripper:=false meja:=false objek:=false  -> harus identik dengan tahap 5
    false_dunia  gripper:=false meja:=true  objek:=true   -> meja/kubus tidak mempengaruhi lengan
    true_dunia   gripper:=true  meja:=true  objek:=true   -> perubahan pelacakan akibat gripper

    ros2 run lengan_pnp regresi_7a [--kasus ...] [--skenario ...] [--ulang N]
Pembanding: <hasil skala>/tahap5/evaluasi/pid_nominal/beban_0/<skenario>/run1.csv (PID nominal, 0 kg),
yaitu hasil S3 pada skala 4.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import signal
import subprocess
import time
from pathlib import Path

import numpy as np
import yaml

from lengan_eksperimen import jalankan as J
from lengan_eksperimen import metrik as M
from lengan_eksperimen import skenario as S
from lengan_kinematika import skala as SK
from lengan_pnp import tata_letak as TL

AKAR = SK.akar_hasil() / 'tahap7' / '7A' / 'gazebo'
ACUAN = SK.akar_hasil() / 'tahap5' / 'evaluasi' / 'pid_nominal' / 'beban_0'
KASUS = {
    'false_polos': dict(gripper='false', meja='false', objek='false'),
    'false_dunia': dict(gripper='false', meja='true', objek='true'),
    'true_dunia': dict(gripper='true', meja='true', objek='true'),
}
FOTO = AKAR.parent / 'foto'           # mode --foto: frame kamera virtual 2 Hz (frame k ~ waktu sim 0.5 k)
MASSA_OBJEK = SK.massa(0.1)
KOLOM_WAKTU_DINDING = ('t_dinding', 't_ros')


def kelas_gazebo(arg: dict, log_pose: list):
    """Pengganti jalankan.Gazebo: antarmuka sama, meluncurkan lengan_pnp/pnp.launch.py."""

    class GazeboPnp:
        def __init__(self, params_yaml, log, gui=False, beban=0.0):
            env = dict(os.environ, GZ_PARTITION=f'tahap7a_{os.getpid()}_{time.time_ns()}')
            self.f = open(log, 'w')
            self.p = subprocess.Popen(
                ['ros2', 'launch', 'lengan_pnp', 'pnp.launch.py', f'gui:={str(gui).lower()}',
                 f'params_kontroler:={params_yaml}', f'massa_beban:={beban}',
                 f'massa_objek:={MASSA_OBJEK}', *[f'{k}:={v}' for k, v in arg.items()]],
                stdout=self.f, stderr=subprocess.STDOUT, env=env, start_new_session=True)
            self.pose = None
            self.foto = None
            if arg.get('foto'):            # mode foto: PNG disimpan selama topik kamera dilanggan
                self.foto = subprocess.Popen(
                    ['gz', 'topic', '-e', '-t', '/world/lengan/model/kamera_foto/link/l/sensor/cam/image'],
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, env=env, start_new_session=True)
            if arg['objek'] == 'true':
                self.fpose = Path(log).with_name(Path(log).stem.replace('_launch', '') + '_pose_kubus.txt')
                self.pose = subprocess.Popen(['gz', 'topic', '-e', '-t', TL.TOPIK_POSE_KUBUS],
                                             stdout=open(self.fpose, 'w'), stderr=subprocess.DEVNULL,
                                             env=env, start_new_session=True)

        def tutup(self):
            if self.foto is not None:
                os.killpg(self.foto.pid, signal.SIGKILL)
                self.foto.wait()
            if self.pose is not None:
                os.killpg(self.pose.pid, signal.SIGKILL)
                self.pose.wait()
                log_pose.append(baca_pose(self.fpose))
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

    return GazeboPnp


def baca_pose(f: Path) -> dict:
    """Pose kubus pertama dan terakhir dari keluaran `gz topic -e` (teks protobuf)."""
    teks = f.read_text()
    pesan = [p for p in teks.split('header {')[1:] if 'position' in p]
    if not pesan:
        return {'n': 0}

    def ambil(blok, bag, k):
        m = re.search(bag + r'\s*\{([^}]*)\}', blok)
        if not m:
            return 0.0
        v = re.search(rf'\b{k}:\s*([-0-9.eE+]+)', m.group(1))
        return float(v.group(1)) if v else 0.0   # protobuf tidak mencetak nilai 0

    def pose(blok):
        p = np.array([ambil(blok, 'position', k) for k in 'xyz'])
        q = np.array([ambil(blok, 'orientation', k) for k in 'xyzw'])
        if not re.search(r'orientation\s*\{[^}]*\bw:', blok):
            q[3] = 1.0 if np.allclose(q[:3], 0) else q[3]
        return p, q

    p0, q0 = pose(pesan[0])
    p1, q1 = pose(pesan[-1])
    sudut = 2 * np.degrees(np.arccos(min(1.0, abs(float(q0 @ q1)))))
    return {'n': len(pesan), 'awal': p0.tolist(), 'akhir': p1.tolist(),
            'geser_mm': float(1e3 * np.linalg.norm(p1 - p0)), 'putar_deg': float(sudut),
            'q_awal': q0.tolist(), 'q_akhir': q1.tolist()}


def baca_csv(f: Path):
    kepala = f.open().readline().strip().split(',')
    return kepala, np.loadtxt(f, delimiter=',', skiprows=1)


def banding_csv(f_baru: Path, f_acuan: Path) -> dict:
    kb, db = baca_csv(f_baru)
    ka, da = baca_csv(f_acuan)
    kol = [k for k in ka if k in kb and k not in KOLOM_WAKTU_DINDING]
    if db.shape[0] != da.shape[0]:
        return {'baris_sama': False, 'baris': [db.shape[0], da.shape[0]]}
    beda = {k: float(np.abs(db[:, kb.index(k)] - da[:, ka.index(k)]).max()) for k in kol}
    return {'baris_sama': True, 'baris': int(db.shape[0]), 'kolom_dibanding': len(kol),
            'identik': all(v == 0.0 for v in beda.values()), 'beda_maks': max(beda.values()),
            'kolom_beda': {k: v for k, v in beda.items() if v != 0.0}}


def ringkas(m: dict, n: str) -> dict:
    """Metrik utama (definisi tahap 5, tidak diubah; seluruh metrik ada di run*_metrik.json)."""
    p, t = m['pelacakan'], m['torsi']
    r = {'rmse_mrad': [1e3 * x for x in p['rmse_rad']],
         'galat_maks_mrad': [1e3 * x for x in p['galat_maks_rad']],
         'rmse_ujung_mm': p.get('rmse_ujung_mm'), 'galat_ujung_maks_mm': p.get('galat_ujung_maks_mm'),
         'torsi_maks': t['maks'], 'persen_jenuh': t.get('persen_jenuh'),
         'awal_dev_ujung_mm': m['awal'].get('dev_ujung_maks_mm'),
         'akhir_galat_rad': m['akhir']['galat_rad'], 'henti': m.get('henti'),
         'berhasil': m['keberhasilan']}
    for k in ('step',):
        if k in m:
            r[k] = m[k]
    return r


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--kasus', nargs='*', default=list(KASUS))
    ap.add_argument('--skenario', nargs='*', default=['pnp_kuintik'])
    ap.add_argument('--ulang', type=int, default=1)
    ap.add_argument('--foto', action='store_true', help='simpan frame kamera virtual (run tidak dipakai metrik)')
    ap.add_argument('--acuan', help='folder acuan berisi <skenario>/run1.csv (bawaan: evaluasi S3)')
    ap.add_argument('--domain', type=int, default=int(os.environ.get('UJI_DOMAIN', 86)))
    a = ap.parse_args(argv)
    acuan = Path(a.acuan) if a.acuan else ACUAN
    os.environ['ROS_DOMAIN_ID'] = str(a.domain)
    param_dasar = J.gain_bawaan()
    asli = J.Gazebo
    hasil = {}
    try:
        for kasus in a.kasus:
            for nama in a.skenario:
                rencana = S.siapkan(nama, 0.0)
                param = {**param_dasar, **rencana.param}
                folder = AKAR / kasus / nama
                for i in range(1, a.ulang + 1):
                    pose = []
                    arg = dict(KASUS[kasus])
                    if a.foto:
                        arg['foto'] = str(FOTO / kasus / nama)
                        (FOTO / kasus / nama).mkdir(parents=True, exist_ok=True)
                    J.Gazebo = kelas_gazebo(arg, pose)
                    print(f'== {kasus} / {nama} / run {i}', flush=True)
                    data, cek = J.jalankan_satu(rencana, param, folder, i, False, 0.0)
                    m = M.hitung(data, rencana)
                    r = {'cek': cek, 'metrik': ringkas(m, nama),
                         'vs_tahap5_run1': banding_csv(folder / f'run{i}.csv', acuan / nama / 'run1.csv')}
                    if i > 1:
                        r['vs_run1'] = banding_csv(folder / f'run{i}.csv', folder / 'run1.csv')
                    (folder / f'run{i}_metrik.json').write_text(json.dumps(J.ke_json(m), indent=2))
                    if pose:
                        r['kubus'] = pose[0]
                    hasil[f'{kasus}/{nama}/run{i}'] = r
                    (folder / f'run{i}_hasil.json').write_text(json.dumps(J.ke_json(r), indent=2))
                    print(json.dumps(J.ke_json({k: v for k, v in r.items() if k != 'metrik'}), indent=1)[:1500], flush=True)
                    print('   metrik:', json.dumps(J.ke_json(r['metrik']))[:900], flush=True)
    finally:
        J.Gazebo = asli
    AKAR.mkdir(parents=True, exist_ok=True)
    f = AKAR / f'ringkasan_{"_".join(a.kasus)}_{"_".join(a.skenario)}.json'
    f.write_text(json.dumps(J.ke_json(hasil), indent=2))
    print('tersimpan', f)


if __name__ == '__main__':
    raise SystemExit(main())
