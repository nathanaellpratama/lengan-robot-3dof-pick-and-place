"""Tahap 8, pemeriksaan SETELAH run (bukan bagian rancangan beku): mengapa osilasi E3 berbeda dari prediksi.

1. Amplop galat per detik sebelum objek dilepas (E3).
2. Akar loop tertutup model linear gain tetap di HOME, dengan pusat massa dan inersia objek sebenarnya
   (prediksi di rancangan memakai massa titik di ujung lengan), tanpa dan dengan tunda kontrol 1 ms.

    LENGAN_SKALA=4 python3 -m lengan_pnp.periksa_osilasi_e3      # -> docs/tahap8_hasil/pemeriksaan_osilasi_e3.md
"""
from __future__ import annotations

import numpy as np
import yaml
from scipy.linalg import expm

from lengan_eksperimen import metrik as M
from lengan_eksperimen import skenario as S
from lengan_kinematika import dinamika as D
from lengan_kinematika import skala as SK
from lengan_pnp import analisis_tahap8 as A
from lengan_pnp import gripper as GR
from lengan_pnp import misi as MI
from lengan_pnp import tahap8 as T8
from lengan_pnp.laporan_tahap8 import NAMA, a_, kg, tabel

I3, Z3, DT = np.eye(3), np.zeros((3, 3)), 1e-3


def pusat_di_gripper():
    R, o = GR.frame_gripper(S.HOME)
    return R.T @ (np.array(T8.pose_objek_e3()[:3]) - o)


def inersia(q, m, pG):
    """M(q) lengan + gripper + kubus (pusat massa sebenarnya, inersia kubus pejal)."""
    Jv, Jw = GR._jv_titik(q, pG), D.jacobian_sudut(q)[2]
    return D.matriks_inersia(q, 0) + GR.matriks_inersia_gripper(q) + m * Jv.T @ Jv + Jw.T @ Jw * m * MI.A**2 / 6


def akar(m, fkp, fki, fkd, tunda, pG):
    p = yaml.safe_load(SK.path_kontroler().read_text())['kontroler_sendi']['ros__parameters']
    kp, ki, kd = fkp * np.array(p['kp']), fki * np.array(p['ki']), fkd * np.array(p['kd'])
    q, h = S.HOME, 1e-5
    tb = lambda x: m * D.GRAV * GR._jv_titik(x, pG)[2] + GR.gravitasi_gripper(x)     # noqa: E731
    G = np.array([(tb(q + h * e) - tb(q - h * e)) / (2 * h) for e in I3]).T
    Mi = np.linalg.inv(inersia(q, m, pG))
    Ac, Bc = np.block([[Z3, I3], [-Mi @ G, -Mi * D.B_SENDI]]), np.vstack([Z3, Mi])
    E = expm(np.block([[Ac, Bc], [np.zeros((3, 9))]]) * DT)
    Ad, Bd = E[:6, :6], E[:6, 6:]
    K1, K2 = np.hstack([-np.diag(kp + ki * DT), -np.diag(kd)]), np.hstack([-np.diag(ki) * DT, Z3])
    T = (np.block([[Ad, np.zeros((6, 3)), Bd], [K2, I3, Z3], [K1, I3, Z3]]) if tunda
         else np.block([[Ad + Bd @ K1, Bd], [K2, I3]]))
    z = np.linalg.eigvals(T).astype(complex)
    return float((np.log(z[np.abs(z) > 1e-6]) / DT).real.max())


def main():
    L = ['# Tahap 8: pemeriksaan osilasi E3 (setelah run)', '', 'Dibuat oleh `python3 -m lengan_pnp.periksa_osilasi_e3`. '
         'Pemeriksaan ini dibuat **setelah** melihat hasil, untuk menjelaskan selisih dari prediksi di rancangan. '
         'Analisis akar hanya berlaku untuk gain tetap; untuk PID-fuzzy yang dilaporkan hanya yang teramati.', '',
         '## Galat ujung maksimum per detik selama menahan HOME dengan objek (mm)', '']
    B = []
    for m in T8.MASSA[2:]:
        for k in T8.KONTROLER:
            t, e, _, d = A.seri_e3(T8.Tugas('E3', 'utama', k, m).folder)
            t = t + T8.T_LEPAS_E3
            kp3 = M.kolom(d, 'kp')[:, 2]
            jen = 100 * (np.abs(M.kolom(d, 'tau')[t < T8.T_LEPAS_E3]) >= SK.EFFORT_MAKS - 1e-9).any(axis=1).mean()
            B.append([kg(m) + ' kg', NAMA[k], *[a_(float(e[(t >= i) & (t < i + 1)].max()), 2) for i in (0, 1, 2, 4, 6, 8, 9)],
                      a_(float(kp3[(t > 9) & (t < 10)].max() / 4178.0), 2), a_(jen, 1)])
    L += tabel(['massa', 'kontroler', *[f'{i}–{i + 1} s' for i in (0, 1, 2, 4, 6, 8, 9)],
                'Kp j3 maks pada 9–10 s (× nominal)', '% waktu jenuh sebelum lepas'], B)
    pG = pusat_di_gripper()
    L += ['## Akar dominan model linear gain tetap di HOME (1/s; positif = osilasi membesar)', '']
    B = []
    for m in T8.MASSA[1:]:
        B.append([kg(m) + ' kg', a_(D.matriks_inersia(S.HOME, m + GR.massa_total())[2, 2]), a_(inersia(S.HOME, m, pG)[2, 2]),
                  *[a_(akar(m, *g, td, pG)) for g in ((1, 1, 1), (1.5, 1, 2)) for td in (False, True)]])
    L += tabel(['massa', 'M33 massa titik di ujung (kg·m²)', 'M33 sebenarnya (kg·m²)', 'PID nominal', 'PID nominal, tunda 1 ms',
                'PID tinggi', 'PID tinggi, tunda 1 ms'], B)
    (T8.DOCS / 'pemeriksaan_osilasi_e3.md').write_text('\n'.join(L).rstrip() + '\n')
    print('\n'.join(L))


if __name__ == '__main__':
    main()
