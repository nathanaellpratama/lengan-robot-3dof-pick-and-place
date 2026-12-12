"""Uji definisi evaluasi akhir (tanpa Gazebo)."""
import numpy as np

from lengan_eksperimen import evaluasi as E
from lengan_eksperimen import skenario as S


def test_definisi_beku():
    E.cek_definisi()
    assert E.C_FUZZY == 4.0
    assert E.BENIH_DERAU[0] == S.DERAU['benih'] == 2026


def test_daftar_tugas_hanya_skenario_evaluasi():
    t = E.daftar_tugas()
    assert {sk for _, _, sk, _, _ in t} == set(S.SKENARIO_EVALUASI)
    assert not {sk for _, _, sk, _, _ in t} & set(S.SKENARIO_PENYETELAN)
    assert sum(n for *_, n in t) == 3 * (3 * 4 * 3 + 5)          # 123 run
    for k in E.KONTROLER:
        assert sum(1 for x in t if x[0] == k) == 3 * 4 + 5


def test_gain_ketiga_kontroler():
    assert E.gain_kontroler('pid_nominal') is None
    g = E.gain_kontroler('pid_tinggi')
    assert g['penentu_gain'] == 'tetap'
    assert np.allclose(g['kp'], [1.5 * x for x in (41.29, 45.31, 4.080)])
    assert np.allclose(g['kd'], [2.0 * x for x in (1.326, 1.460, 0.08601)])
    assert np.allclose(g['ki'], (412.9, 453.1, 40.80))
    f = E.gain_kontroler('fuzzy')
    assert f['penentu_gain'] == 'fuzzy' and f['fuzzy']['c'] == 4.0
    assert f['fuzzy']['faktor_kp'] == [1.0, 1.5] and f['fuzzy']['faktor_kd'] == [1.0, 2.0]


def test_tanda_selisih_berarti():
    assert E.tanda(1.0, 0.90, 'RMSE ujung (mm)') == '+'          # 10% dan 0.1 mm
    assert E.tanda(1.0, 0.97, 'RMSE ujung (mm)') == ''           # < 5%
    assert E.tanda(0.10, 0.095, 'RMSE ujung (mm)') == ''         # < resolusi 0.01 mm
    assert E.tanda(0.30, 0.40, 'settling 2% maks (s)') == '−'
    assert E.tanda(1.0, float('nan'), 'settling 2% maks (s)') == ''


def test_tanda_tanpa_resolusi_dan_tidak_settle():
    assert E.tanda(1.0, 1.10, 'variasi torsi Σ (N·m/s)') == '−'   # relatif 10%, tanpa resolusi
    assert E.tanda(1.0, 1.03, 'variasi torsi Σ (N·m/s)') == ''
    assert E.tanda(float('nan'), 0.3, 'settling 2% maks (s)', 3, 0) == '+'
    assert E.tanda(0.3, float('nan'), 'settling 2% maks (s)', 0, 3) == '−'
    assert E.tanda(float('nan'), float('nan'), 'settling 2% maks (s)', 3, 3) == ''
