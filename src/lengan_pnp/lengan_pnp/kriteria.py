"""Tahap 7: kriteria K2-K7 satu run dari data terukur (log kontroler + pose/kejadian plugin G2).

Ambang (skala s; jarak x s, sudut dan kecepatan tidak diskalakan) dibekukan di
docs/skala4_kriteria_tahap7.md setelah pilot 7C. K1 dicek sebelum run (pasangan.cek_k1).
"""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np

from lengan_eksperimen import metrik as M
from lengan_eksperimen import skenario as S
from lengan_kinematika import kinematika as K
from lengan_kinematika import skala as SK
from lengan_kinematika import validasi as V
from lengan_pnp import misi as MI
from lengan_pnp import uji_7b as U

_p = SK.panjang
K3_REL_MAKS = _p(1e-3)                  # pose objek relatif link3 berubah (m)
K4_GESER_SEBELUM = _p(1e-3)             # objek bergeser sebelum lekat (m)
K4_GESER_SESUDAH = _p(1e-3)             # objek bergeser setelah lepas + 0.3 s (m)
K4_TUNDA_SESUDAH = 0.3                  # s
K5_XY = _p(3e-3)                        # pusat objek ke tujuan, horizontal (m)
K5_Z = _p(1e-3)                         # |z_pusat - a/2| (m)
K5_V = 1e-3                             # kecepatan objek (m/s), tidak diskalakan (K20)
K5_JENDELA = 0.5                        # s terakhir
JENDELA_ANGKAT = 1.5                    # s setelah akhir diam ambil
NAIK_TERANGKAT = _p(1e-3)               # objek dianggap terangkat bila naik > ini


def _t_henti(r: S.Rencana, nama):
    h = next(h for h in r.henti if h.nama == nama)
    return h.t_tiba, h.t_lanjut


def nilai(folder: Path, i: int, r: S.Rencana, tujuan, massa: float, timeout: bool = False) -> dict:
    data = np.loadtxt(folder / f'run{i}.csv', delimiter=',', skiprows=1)
    t = M.kolom(data, 't')
    q = M.kolom(data, 'q')
    m = M.hitung(data, r)
    out = {'massa': massa, 'tahap5': {'keberhasilan': m['keberhasilan'],
                                      'rmse_ujung_mm': m['pelacakan'].get('rmse_ujung_mm'),
                                      'galat_ujung_maks_mm': m['pelacakan'].get('galat_ujung_maks_mm'),
                                      'torsi_maks': m['torsi']['maks'],
                                      'persen_jenuh': m['torsi'].get('persen_jenuh')}}
    # K4 bagian lengan: validasi(q terukur) setiap langkah
    gagal_v = 0
    for qi in q[::1]:
        if not V.validasi(qi).aman:
            gagal_v += 1
    out['validasi_q_ukur_gagal'] = gagal_v
    ks = m['keberhasilan']['syarat']
    syarat = {'K6': bool(ks['akhir'] and ks['stabil']), 'K7': not timeout}
    # galat ujung di jendela angkat/lepas
    p_ref = np.array([K.fk(x) for x in M.kolom(data, 'qr')])
    p_ukur = np.array([K.fk(x) for x in q])
    e = np.linalg.norm(p_ukur - p_ref, axis=1)
    ta, ta_lanjut = _t_henti(r, 'ambil')
    tl, tl_lanjut = _t_henti(r, 'letak')
    w_a = (t >= ta_lanjut) & (t <= ta_lanjut + JENDELA_ANGKAT)
    out['jendela_angkat'] = {'galat_ujung_maks_mm': float(1e3 * e[w_a].max()),
                             'rmse_ujung_mm': float(1e3 * np.sqrt((e[w_a] ** 2).mean()))}
    t_lepas = tl + MI.T_LEKAT
    w_l = (t >= t_lepas) & (t <= tl_lanjut)
    out['jendela_lepas'] = {'galat_ujung_maks_mm': float(1e3 * e[w_l].max()) if w_l.any() else None,
                            'rmse_ujung_mm': float(1e3 * np.sqrt((e[w_l] ** 2).mean())) if w_l.any() else None}
    # galat ujung saat lekat dan lepas (waktu kontroler)
    for nama, tk in (('lekat', ta + MI.T_LEKAT), ('lepas', t_lepas)):
        j = int(np.argmin(np.abs(t - tk)))
        out[f'galat_ujung_saat_{nama}_mm'] = float(1e3 * e[j])
    if massa <= 0:
        syarat.update(K2=None, K3=None, K4=gagal_v == 0, K5=None)
        out['syarat'] = syarat
        out['berhasil'] = all(v for v in syarat.values() if v is not None)
        return out

    kp, pose = MI.baca_pose(folder / f'run{i}_pose.csv')
    kj = {k['jenis']: k for k in MI.baca_kejadian(folder / f'run{i}_kejadian.csv')}
    out['kejadian'] = kj
    ts = U.kolom(kp, pose, 't_sim')
    tk = ts - MI.OFFSET_T                                         # waktu kontroler
    po = np.column_stack([U.kolom(kp, pose, f'kubus_{k}') for k in 'xyz'])
    lek = U.kolom(kp, pose, 'kubus_lekat') > 0.5
    off = U.offset_waktu(data, kp, pose)
    out['offset_ms'] = off['offset_ms']
    lekat_ok = bool(kj.get('lekat', {}).get('berhasil', False))
    syarat['K2'] = lekat_ok
    # K3: terpasang terus dari lekat sampai lepas, pose relatif berubah <= 1 mm s
    if lekat_ok:
        it_a, it_l = kj['lekat']['iterasi'], kj['lepas']['iterasi']
        it = U.kolom(kp, pose, 'iterasi')
        harus = (it >= it_a) & (it < it_l)          # baris pose ditulis setelah kejadian langkah itu
        rel = U.rel_tool(kp, pose)[harus]
        out['rel_berubah_maks_mm'] = float(1e3 * np.linalg.norm(rel - rel[0], axis=1).max())
        syarat['K3'] = bool(lek[harus].all() and out['rel_berubah_maks_mm'] <= 1e3 * K3_REL_MAKS)
        out['langkah_terpasang'] = int(lek.sum())
    else:
        syarat['K3'] = False
    # K4: objek tidak bergeser sebelum lekat; tidak bergeser setelah lepas + 0.3 s
    t_lekat_k = ta + MI.T_LEKAT
    sebelum = tk < t_lekat_k
    out['geser_sebelum_lekat_mm'] = float(1e3 * np.linalg.norm(po[sebelum] - po[0], axis=1).max())
    sesudah = tk >= t_lepas + K4_TUNDA_SESUDAH
    if sesudah.any():
        out['geser_setelah_lepas_mm'] = float(1e3 * np.linalg.norm(po[sesudah] - po[sesudah][0], axis=1).max())
    else:
        out['geser_setelah_lepas_mm'] = float('nan')
    syarat['K4'] = bool(gagal_v == 0 and out['geser_sebelum_lekat_mm'] <= 1e3 * K4_GESER_SEBELUM
                        and out['geser_setelah_lepas_mm'] <= 1e3 * K4_GESER_SESUDAH)
    # K5: rata-rata 0.5 s terakhir
    akhir = tk >= tk[-1] - K5_JENDELA
    pa = po[akhir].mean(axis=0)
    dtp = np.diff(ts[akhir])
    v = np.linalg.norm(np.diff(po[akhir], axis=0), axis=1) / dtp
    miring = U.miring_objek(kp, pose)
    out['objek_akhir'] = {'xy_ke_tujuan_mm': float(1e3 * math.hypot(pa[0] - tujuan[0], pa[1] - tujuan[1])),
                          'z_minus_a2_mm': float(1e3 * (pa[2] - MI.A / 2)),
                          'v_maks_mm_s': float(1e3 * v.max()),
                          'miring_deg': float(miring[akhir].mean())}
    oa = out['objek_akhir']
    syarat['K5'] = bool(oa['xy_ke_tujuan_mm'] <= 1e3 * K5_XY and abs(oa['z_minus_a2_mm']) <= 1e3 * K5_Z
                        and oa['v_maks_mm_s'] <= 1e3 * K5_V)
    # keterlambatan terangkat dan geser sebelum terangkat
    z0 = po[0, 2]
    naik = np.where((tk >= ta_lanjut) & (po[:, 2] > z0 + NAIK_TERANGKAT))[0]
    if len(naik):
        j = naik[0]
        out['terangkat_setelah_s'] = float(tk[j] - ta_lanjut)
        out['geser_xy_sebelum_terangkat_mm'] = float(1e3 * np.linalg.norm(po[:j, :2] - po[0, :2], axis=1).max())
    out['syarat'] = syarat
    out['berhasil'] = all(syarat.values())
    gagal = [k for k in ('K2', 'K3', 'K4', 'K5', 'K6', 'K7') if not syarat[k]]
    out['kategori_gagal'] = gagal[0] if gagal else None
    return out
