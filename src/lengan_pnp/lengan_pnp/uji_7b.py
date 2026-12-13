"""Tahap 7B: uji fungsi plugin G2 (gripper terjadwal) di Gazebo.

    U1  objek tidak bergerak dan tidak terpasang selama tahan HOME (perpindahan <= 0.1 mm x s)
    U2  lekat terjadwal -> objek mengikuti lengan (pose relatif tool0 tetap selama dibawa)
    U3  lepas -> objek menapak di lantai dekat tujuan
    U4  lekat dengan ujung sengaja digeser 3 mm x s -> ditolak, objek tetap di tempat
    U5  3 run identik bit demi bit per kontroler (log kontroler, pose objek, kejadian)

    ros2 run lengan_pnp uji_7b [--uji U1 U2 U4 U5] [--kontroler ...] [--domain 99]
Hasil: <hasil skala>/tahap7/7B/<uji>/...
"""
from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path

import numpy as np

from lengan_eksperimen import jalankan as J
from lengan_eksperimen import metrik as M
from lengan_eksperimen import skenario as S
from lengan_kinematika import dinamika as D
from lengan_kinematika import kinematika as K
from lengan_kinematika import skala as SK
from lengan_pnp import misi as MI

AKAR = SK.akar_hasil() / 'tahap7' / '7B'
MASSA = SK.massa(0.2)
NAMA = 'kubus'


def rencana_pnp(objek=S.OBJEK, tujuan=S.TUJUAN, geser=(0.0, 0.0), beban=MASSA) -> S.Rencana:
    """Referensi kuintik tahap 4-5 untuk pasangan (objek, tujuan); `geser` menggeser titik ambil."""
    ob = (objek[0] + geser[0], objek[1] + geser[1], objek[2])
    return S._siapkan('pnp_g2', dict(jenis='pnp', profil='kuintik', objek=ob, tujuan=tujuan), beban)


def t_tiba(r: S.Rencana, nama: str) -> float:
    return next(h.t_tiba for h in r.henti if h.nama == nama)


def dunia_pnp(r: S.Rencana, objek=S.OBJEK, tujuan=S.TUJUAN, massa=MASSA, lekat=True) -> MI.Dunia:
    d = MI.Dunia([MI.Objek(NAMA, massa, objek[0], objek[1])], [], MI.visual_meja(objek, tujuan))
    if lekat:
        d.kejadian = [
            MI.Kejadian('lekat', NAMA, t_tiba(r, 'ambil') + MI.T_LEKAT + MI.OFFSET_T, x=objek[0], y=objek[1]),
            MI.Kejadian('lepas', NAMA, t_tiba(r, 'letak') + MI.T_LEKAT + MI.OFFSET_T)]
    return d


def kolom(kepala, data, nama):
    return data[:, kepala.index(nama)]


def offset_waktu(data: np.ndarray, kp, pose) -> dict:
    """Selisih t_sim - t_kontroler dari kecocokan FK(q terukur) dengan titik alat di plugin."""
    t = M.kolom(data, 't')
    q = M.kolom(data, 'q')
    ts = kolom(kp, pose, 't_sim')
    alat = np.column_stack([kolom(kp, pose, f'alat_{k}') for k in 'xyz'])
    p_fk = np.array([K.fk(qi) for qi in q])
    hasil = {}
    for d in range(-5, 6):
        off = d * 1e-3
        idx = np.searchsorted(ts, t + off - 1e-7)
        ok = (idx < len(ts)) & (np.abs(ts[np.minimum(idx, len(ts) - 1)] - (t + off)) < 1e-7)
        if ok.sum() < 100:
            continue
        hasil[d] = float(np.abs(p_fk[ok] - alat[idx[ok]]).max())
    terbaik = min(hasil, key=hasil.get)
    return {'offset_ms': terbaik, 'galat_m': hasil[terbaik], 'semua': hasil}


def rel_tool(kp, pose, nama=NAMA):
    """Posisi objek dalam frame link3 relatif titik alat (m), per langkah."""
    alat = np.column_stack([kolom(kp, pose, f'alat_{k}') for k in 'xyz'])
    qw, qx, qy, qz = (kolom(kp, pose, f'l3_q{k}') for k in 'wxyz')
    po = np.column_stack([kolom(kp, pose, f'{nama}_{k}') for k in 'xyz'])
    d = po - alat
    # rotasi balik R^T d dengan kuaternion (w, x, y, z)
    R = np.empty((len(qw), 3, 3))
    R[:, 0, 0] = 1 - 2 * (qy**2 + qz**2); R[:, 0, 1] = 2 * (qx * qy - qz * qw); R[:, 0, 2] = 2 * (qx * qz + qy * qw)
    R[:, 1, 0] = 2 * (qx * qy + qz * qw); R[:, 1, 1] = 1 - 2 * (qx**2 + qz**2); R[:, 1, 2] = 2 * (qy * qz - qx * qw)
    R[:, 2, 0] = 2 * (qx * qz - qy * qw); R[:, 2, 1] = 2 * (qy * qz + qx * qw); R[:, 2, 2] = 1 - 2 * (qx**2 + qy**2)
    return np.einsum('nji,nj->ni', R, d)


def miring_objek(kp, pose, nama=NAMA):
    qw, qx, qy = (kolom(kp, pose, f'{nama}_q{k}') for k in 'wxy')
    zz = 1 - 2 * (qx**2 + qy**2)
    return np.degrees(np.arccos(np.clip(zz, -1, 1)))


def ringkas_run(folder: Path, i: int, r: S.Rencana, objek, tujuan) -> dict:
    data = np.loadtxt(folder / f'run{i}.csv', delimiter=',', skiprows=1)
    kp, pose = MI.baca_pose(folder / f'run{i}_pose.csv')
    kj = MI.baca_kejadian(folder / f'run{i}_kejadian.csv')
    po = np.column_stack([kolom(kp, pose, f'{NAMA}_{k}') for k in 'xyz'])
    lekat = kolom(kp, pose, f'{NAMA}_lekat')
    out = {'n_pose': int(len(pose)), 'kejadian': kj, 'offset': offset_waktu(data, kp, pose),
           'pose_awal': po[0].tolist(), 'pose_akhir': po[-1].tolist(),
           'geser_total_mm': float(1e3 * np.linalg.norm(po[-1] - po[0])),
           'geser_maks_mm': float(1e3 * np.linalg.norm(po - po[0], axis=1).max()),
           'miring_akhir_deg': float(miring_objek(kp, pose)[-1]),
           'langkah_terpasang': int(lekat.sum()),
           'xy_ke_tujuan_mm': float(1e3 * math.hypot(po[-1, 0] - tujuan[0], po[-1, 1] - tujuan[1])),
           'z_pusat_akhir_minus_a2_mm': float(1e3 * (po[-1, 2] - MI.A / 2))}
    if lekat.any():
        m = lekat > 0.5
        rel = rel_tool(kp, pose)[m]
        out['rel_tool_berubah_maks_mm'] = float(1e3 * np.linalg.norm(rel - rel[0], axis=1).max())
        out['z_objek_maks_saat_dibawa_mm'] = float(1e3 * po[m, 2].max())
    m = M.hitung(data, r)
    out['berhasil_tahap5'] = m['keberhasilan']
    out['rmse_ujung_mm'] = m['pelacakan'].get('rmse_ujung_mm')
    out['galat_ujung_maks_mm'] = m['pelacakan'].get('galat_ujung_maks_mm')
    return out


def identik(fa: Path, fb: Path) -> bool:
    return fa.read_bytes() == fb.read_bytes()


def identik_csv(fa: Path, fb: Path) -> dict:
    from lengan_pnp.regresi_7a import banding_csv
    return banding_csv(fa, fb)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--uji', nargs='*', default=['U1', 'U2', 'U4', 'U5'])
    ap.add_argument('--kontroler', nargs='*', default=['pid_nominal', 'pid_tinggi', 'fuzzy'])
    ap.add_argument('--domain', type=int, default=int(os.environ.get('UJI_DOMAIN', 99)))
    ap.add_argument('--foto', action='store_true')
    a = ap.parse_args(argv)
    os.environ['ROS_DOMAIN_ID'] = str(a.domain)
    hasil = {}
    ob, tj = S.OBJEK, S.TUJUAN
    if 'U1' in a.uji:
        r = S.siapkan('tahan')
        d = MI.Dunia([MI.Objek(NAMA, MASSA, ob[0], ob[1])], [], MI.visual_meja(ob, tj))
        f = AKAR / 'U1'
        MI.jalankan(r, d, 'pid_nominal', f, 1)
        h = ringkas_run(f, 1, r, ob, tj)
        h['lulus'] = h['geser_maks_mm'] <= SK.panjang(0.1) and h['langkah_terpasang'] == 0
        hasil['U1'] = h
        print('U1', json.dumps(J.ke_json(h))[:800], flush=True)
    if 'U2' in a.uji:      # U2 + U3: misi utama 0.2 kg x s^3, PID nominal
        r = rencana_pnp()
        f = AKAR / 'U2'
        foto = str(AKAR / 'foto' / 'U2') if a.foto else ''
        if foto:
            Path(foto).mkdir(parents=True, exist_ok=True)
        MI.jalankan(r, dunia_pnp(r), 'pid_nominal', f, 1, foto=foto)
        h = ringkas_run(f, 1, r, ob, tj)
        kj = {k['jenis']: k for k in h['kejadian']}
        h['lulus_U2'] = bool(kj.get('lekat', {}).get('berhasil')) and \
            h.get('rel_tool_berubah_maks_mm', np.inf) <= SK.panjang(1e-3) * 1e3
        h['lulus_U3'] = bool(kj.get('lepas', {}).get('berhasil')) and \
            abs(h['z_pusat_akhir_minus_a2_mm']) <= SK.panjang(1e-3) * 1e3 and h['xy_ke_tujuan_mm'] <= SK.panjang(3e-3) * 1e3
        hasil['U2'] = h
        print('U2', json.dumps(J.ke_json(h))[:1500], flush=True)
    if 'U4' in a.uji:
        g = SK.panjang(0.003)
        u = np.array(ob[:2]) / np.hypot(*ob[:2])
        r = rencana_pnp(geser=(g * u[0], g * u[1]))
        f = AKAR / 'U4'
        MI.jalankan(r, dunia_pnp(r), 'pid_nominal', f, 1)
        h = ringkas_run(f, 1, r, ob, tj)
        kj = {k['jenis']: k for k in h['kejadian']}
        h['lulus'] = (not kj.get('lekat', {}).get('berhasil', True)) and h['langkah_terpasang'] == 0 \
            and h['geser_maks_mm'] <= SK.panjang(1e-3) * 1e3
        hasil['U4'] = h
        print('U4', json.dumps(J.ke_json(h))[:1200], flush=True)
    if 'U5' in a.uji:
        r = rencana_pnp()
        for k in a.kontroler:
            f = AKAR / 'U5' / k
            for i in (1, 2, 3):
                MI.jalankan(r, dunia_pnp(r), k, f, i)
            hk = {'run1': ringkas_run(f, 1, r, ob, tj)}
            for i in (2, 3):
                hk[f'run{i}_vs_run1'] = {
                    'log_kontroler': identik_csv(f / f'run{i}.csv', f / 'run1.csv'),
                    'pose_identik_byte': identik(f / f'run{i}_pose.csv', f / 'run1_pose.csv'),
                    'kejadian_identik_byte': identik(f / f'run{i}_kejadian.csv', f / 'run1_kejadian.csv')}
            hk['lulus'] = all(v['log_kontroler'].get('identik') and v['pose_identik_byte'] and v['kejadian_identik_byte']
                              for kk, v in hk.items() if kk.endswith('_vs_run1'))
            hasil[f'U5_{k}'] = hk
            print('U5', k, json.dumps(J.ke_json({kk: v for kk, v in hk.items() if kk != 'run1'}))[:1000], flush=True)
    AKAR.mkdir(parents=True, exist_ok=True)
    f = AKAR / f'uji_{"_".join(a.uji)}.json'
    f.write_text(json.dumps(J.ke_json(hasil), indent=2))
    print('tersimpan', f)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
