"""Uji skenario, metrik, tuning, dan konsistensi parameter kontroler (tanpa Gazebo)."""
from pathlib import Path

import numpy as np
import pytest
import yaml

from lengan_kinematika import dinamika as D
from lengan_kinematika import kinematika as K

from lengan_eksperimen import metrik as M
from lengan_eksperimen import skenario as S
from lengan_eksperimen import tuning as TU

YAML = Path(__file__).resolve().parents[2] / 'lengan_kontroler' / 'config' / 'kontroler.yaml'


def param_yaml():
    return yaml.safe_load(YAML.read_text())['kontroler_sendi']['ros__parameters']


def test_parameter_gravitasi_sama_dengan_model():
    """G(q) di C++ memakai parameter YAML; harus sama dengan massa/panjang model (= URDF)."""
    g = param_yaml()['gravitasi']
    assert g['g'] == pytest.approx(D.GRAV)
    assert g['m2'] == pytest.approx(D.MASSA[1]) and g['m3'] == pytest.approx(D.MASSA[2])
    assert g['l2'] == pytest.approx(K.L2)
    assert g['c2'] == pytest.approx(K.L2 / 2) and g['c3'] == pytest.approx(K.L3 / 2)
    assert param_yaml()['tau_maks'] == [D.TORSI_MAKS] * 3


def test_rumus_g_cpp_sama_dengan_model():
    """Rumus G(q) di kontroler_sendi.cpp ditulis ulang di sini dan dibanding dinamika.gravitasi."""
    g = param_yaml()['gravitasi']
    rng = np.random.default_rng(0)
    for q in rng.uniform(-2.5, 2.5, (200, 3)):
        k2, k23 = np.cos(q[1]), np.cos(q[1] + q[2])
        cpp = [0.0, g['g'] * (g['m2'] * g['c2'] * k2 + g['m3'] * (g['l2'] * k2 + g['c3'] * k23)),
               g['g'] * g['m3'] * g['c3'] * k23]
        assert np.allclose(cpp, D.gravitasi(q), atol=1e-12)


def test_gain_yaml_sesuai_penempatan_kutub():
    """Gain bawaan = hasil tuning w = 30 rad/s (dibulatkan 4 angka penting)."""
    g = TU.gain([30.0] * 3, TU.inersia_lintasan()[0])
    p = param_yaml()
    for k in ('kp', 'ki', 'kd'):
        assert np.allclose(p[k], g[k], rtol=2e-3), k


@pytest.mark.parametrize('rho', [1.0, 0.5])
def test_penempatan_kutub(rho):
    """Akar  M s^3 + (B + Kd) s^2 + Kp s + Ki  =  -w, -w, -rho w."""
    Mj, w = 0.0168, 30.0
    g = TU.gain(w, Mj, rho)
    akar = np.sort(np.roots([Mj, D.B_SENDI + g['kd'], g['kp'], g['ki']]).real)
    assert np.allclose(akar, np.sort([-w, -w, -rho * w]), atol=1e-3)


def test_waktu_settling():
    t = np.linspace(0, 1, 101)
    assert M.waktu_settling(t, np.zeros(101), 0.1, 0.0) == 0.0
    g = np.where(t < 0.3, 1.0, 0.0)
    assert M.waktu_settling(t, g, 0.1, 0.0) == pytest.approx(0.3)
    g[90] = 1.0                                   # keluar pita lagi -> settling diperpanjang
    assert M.waktu_settling(t, g, 0.1, 0.0) == pytest.approx(0.91)
    g[-1] = 1.0                                   # belum masuk pita di akhir jendela
    assert np.isnan(M.waktu_settling(t, g, 0.1, 0.0))


def test_metrik_henti_overshoot():
    """Respons orde dua sintetis dengan overshoot diketahui."""
    t = np.arange(0, 2, 0.001)
    q0, q1 = S.HOME, S.HOME + np.array([0.2, -0.1, 0.0])
    zeta, wn = 0.5, 20.0
    wd = wn * np.sqrt(1 - zeta ** 2)
    y = 1 - np.exp(-zeta * wn * t) * (np.cos(wd * t) + zeta / np.sqrt(1 - zeta ** 2) * np.sin(wd * t))
    q = q0 + np.outer(y, q1 - q0)
    p = M.fk_banyak(q)
    h = M.metrik_henti(t, q, p, S.Henti(0.0, 2.0, q0, q1, 'step'))
    os_teori = 100 * np.exp(-zeta * np.pi / np.sqrt(1 - zeta ** 2))
    assert h['overshoot_persen'][0] == pytest.approx(os_teori, rel=1e-3)
    assert h['overshoot_persen'][1] == pytest.approx(os_teori, rel=1e-3)
    assert np.isnan(h['overshoot_persen'][2])            # sendi yang tidak bergerak
    # settling 2%: teori kira-kira 4 / (zeta wn) = 0.4 s (amplop), nilai sebenarnya < itu
    assert 0.2 < h['settling_s'] < 0.45


@pytest.mark.parametrize('nama', list(S.SKENARIO))
def test_skenario_valid(nama):
    r = S.siapkan(nama)
    assert r.t_akhir > S.T_MULAI
    if r.traj is not None:
        assert r.traj.titik[0].t == 0.0
        # waktu titik kelipatan 1 ms (titik jatuh tepat di langkah kontroler)
        for p in r.traj.titik:
            assert p.t * 1000 == pytest.approx(round(p.t * 1000), abs=1e-6)
    if r.jenis == 'pnp':
        assert 'AMAN' in r.validasi
        assert [h.nama for h in r.henti if h.t_lanjut - h.t_tiba > 0.05] == ['ambil', 'letak', 'home']
        q, _, _ = r.traj.sampel(np.array([h.t_tiba - S.T_MULAI for h in r.henti]))
        for p_via, h, qq in zip([None], r.henti, q):
            assert np.allclose(qq, h.q_target)


def test_kubik_dan_kuintik_durasi_sama():
    a, b = S.siapkan('pnp_kuintik'), S.siapkan('pnp_kubik')
    assert [p.t for p in a.traj.titik] == [p.t for p in b.traj.titik]
    assert all(np.allclose(x.q, y.q) for x, y in zip(a.traj.titik, b.traj.titik))
