"""Tahap 8: penyambungan rekaman, pose objek E3, dan metrik settling (tanpa ROS/Gazebo)."""
import math

import numpy as np
import pytest

from lengan_eksperimen import skenario as S
from lengan_kinematika import trajektori as T
from lengan_pnp import gripper as GR
from lengan_pnp import misi as MI
from lengan_pnp import tahap8 as T8


def _segmen(qa, qb, n=12):
    """Segmen uji seperti TOTG: percepatan awal/akhir tidak nol, durasi bukan kelipatan 1 ms."""
    D, a = 1.23456, (qb - qa) / (0.5 * 1.23456) ** 2
    out = []
    for t in np.linspace(0, D, n):
        naik = t <= D / 2
        q = qa + 0.5 * a * t**2 if naik else qb - 0.5 * a * (D - t)**2
        out.append([t, list(q), list(a * t if naik else a * (D - t)), list(a if naik else -a)])
    out[-1][1] = list(qb)
    return out


def test_gabung_segmen_tanpa_percepatan_buatan():
    q = [S.HOME, S.HOME + [0.3, 0.1, -0.2], S.HOME + [0.3, -0.1, -0.1], S.HOME]
    seg = [(_segmen(a, b), ['joint1', 'joint2', 'joint3']) for a, b in zip(q[:-1], q[1:])]
    tr, hen = T8.gabung_segmen(seg, ['atas_objek', 'ambil', 'home'])
    T8.cek_sambungan(tr)
    t = np.arange(0, tr.durasi, 1e-3)
    _, _, qdd = tr.sampel(t)
    maks_seg = 0.0
    for s, sendi in seg:
        x = T.Trajektori([T.Titik(p[0], *(np.array(v) for v in p[1:])) for p in s], 'kuintik')
        maks_seg = max(maks_seg, np.abs(x.sampel(np.arange(0, x.durasi, 1e-4))[2]).max())
    assert np.abs(qdd).max() <= maks_seg * 1.001
    # diam di ambil: posisi tetap, kecepatan dan percepatan nol
    _, a, b, _, qt = hen[1]
    assert abs((b - a) - S.T_DIAM) < 1e-8
    w = (t > a + 1e-5) & (t < b - 1e-5)
    qs, qds, qas = tr.sampel(t[w])
    assert np.abs(qs - qt).max() < 1e-12 and np.abs(qds).max() == 0 and np.abs(qas).max() == 0


def test_pose_e3_sama_relatif_gripper():
    pose = T8.pose_objek_e3()
    assert abs(pose[3]) < 1e-12 and abs(pose[5] - S.HOME[0]) < 1e-12
    beda = GR.kemiringan(S.HOME)
    q_amb = __import__('lengan_kinematika.validasi', fromlist=['x']).ik_aman(np.array(S.OBJEK), 'atas').q
    assert math.isclose(pose[4], beda - GR.kemiringan(q_amb), abs_tol=1e-9)
    assert pose[2] > 2 * MI.A                       # jauh di atas lantai


@pytest.mark.skipif(not T8.T7.f_pasangan('evaluasi').exists(), reason='pasangan evaluasi hanya ada di skala 4')
def test_daftar_run():
    t = T8.daftar()
    assert len(t) == 177 and len({x.id for x in t}) == 177
