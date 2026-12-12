"""Uji skrip penyetelan c (tanpa Gazebo, data sintetis)."""
import math

import numpy as np

from lengan_eksperimen import metrik as M
from lengan_eksperimen import penyetelan as P
from lengan_eksperimen import skenario as S


def test_hanya_skenario_dan_beban_penyetelan():
    P.cek_pemisahan()
    run = P.rencana_run()
    assert len(run) == 28
    assert {sk for _, _, sk in run} == set(S.SKENARIO_PENYETELAN)
    assert {b for _, b, _ in run} == set(S.BEBAN_PENYETELAN)
    assert not {sk for _, _, sk in run} & set(S.SKENARIO_EVALUASI)
    assert not {b for _, b, _ in run} & set(S.BEBAN_EVALUASI)
    assert sorted({c for c, _, _ in run}) == sorted(P.NILAI_C) == [0.5, 0.71, 1.0, 1.41, 2.0, 2.83, 4.0]


def test_18_rasio():
    assert len(P.daftar_kasus()) == 18


def _nilai(skala=1.0):
    v = {}
    for sk in S.SKENARIO_PENYETELAN:
        for b in S.BEBAN_PENYETELAN:
            kunci = [k[0] for k in (P.METRIK_PNP if sk == 'setel_pnp' else P.METRIK_STEP)]
            v[(sk, b)] = {k: skala * (1.0 + i) for i, k in enumerate(kunci)}
    return v


def test_pid_terhadap_dirinya_sendiri_J_satu():
    R = P.rasio(_nilai(), _nilai())
    assert len(R) == 18 and all(r == 1.0 for r in R.values())
    R2 = P.rasio(_nilai(0.5), _nilai())
    assert np.mean(list(R2.values())) == 0.5


def test_penyebut_di_bawah_resolusi_diganti_resolusi():
    pid, fz = _nilai(), _nilai()
    pid[('setel_pnp', 0.05)]['rmse_ujung'] = 0.001     # < 0.01 mm
    fz[('setel_pnp', 0.05)]['rmse_ujung'] = 0.02
    assert math.isclose(P.rasio(fz, pid)[('setel_pnp', 0.05, 'rmse_ujung')], 2.0)


def test_pilih_c_seri_ambil_terbesar_dan_syarat():
    J = {0.5: 0.80, 1.0: 0.805, 2.0: 0.83, 4.0: 0.95}
    semua = {c: True for c in J}
    assert P.pilih_c(J, semua) == 1.0                  # 0.805 dalam 1% dari 0.80
    assert P.pilih_c(J, {**semua, 0.5: False}) == 1.0
    assert P.pilih_c(J, {**semua, 0.5: False, 1.0: False}) == 2.0
    assert P.pilih_c(J, {c: False for c in J}) is None


def test_settling_tidak_settle_jendela_plus_setengah():
    assert P._settling(float('nan'), 0.5) == (1.0, True)
    assert P._settling(0.2, 0.5) == (0.2, False)


def test_sumbangan_gain():
    n = 5
    d = np.zeros((n, len(M.KOLOM)))
    d[:, M.IDX['t']] = np.arange(n) * 1e-3
    for j in (1, 2, 3):
        d[:, M.IDX[f'kp{j}']] = 10.0
        d[:, M.IDX[f'kd{j}']] = 1.0
    d[:, M.IDX['qr1']] = 0.002                      # e1 = 2 mrad (qu = 0)
    d[:, M.IDX['qdr2']] = 0.1                       # de2 = 0.1 rad/s
    d[3, M.IDX['kp1']] = 10.5                       # dKp = 0.5 di k = 3 lalu -0.5 di k = 4
    d[2:, M.IDX['kd2']] = 1.02                      # dKd = 0.02 di k = 2
    s, t = P.sumbangan_gain(d)['awal']             # semua sampel sebelum T_MULAI
    assert np.allclose(s, [1e-3, 2e-3, 0.0])
    assert math.isclose(t[0], 3e-3) and math.isclose(t[1], 2e-3)
    assert np.all(P.sumbangan_gain(d)['pelacakan'][0] == 0.0)
    d2 = d.copy()
    d2[:, M.IDX['kp1']] = 10.0
    d2[:, M.IDX['kd2']] = 1.0
    assert all(np.all(v[0] == 0.0) for v in P.sumbangan_gain(d2).values())  # gain tetap -> nol


def test_sumbangan_gain_jendela_sama_dengan_langkah_2():
    # perubahan tepat di T_MULAI masuk pelacakan (seperti lompatan torsi); sebelumnya masuk awal
    t = np.round(np.arange(1990, 2011) * 1e-3, 6)
    d = np.zeros((len(t), len(M.KOLOM)))
    d[:, M.IDX['t']] = t
    d[:, M.IDX['qr1']] = 0.002
    d[:, M.IDX['kp1']] = 10.0
    k0 = int(np.nonzero(t == S.T_MULAI)[0][0])
    d[k0:, M.IDX['kp1']] = 11.0                    # dKp = 1 tepat di T_MULAI -> 2 mN·m
    d[:k0 - 3, M.IDX['kp1']] = 10.25               # dKp = 0.25 di t < T_MULAI -> 0.5 mN·m
    sg = P.sumbangan_gain(d)
    assert math.isclose(sg['pelacakan'][0][0], 2e-3) and math.isclose(sg['pelacakan'][1][0], S.T_MULAI)
    assert math.isclose(sg['awal'][0][0], 5e-4)
