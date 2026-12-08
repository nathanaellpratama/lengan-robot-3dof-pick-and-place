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


# ---------------------------------------------------------------- definisi metrik (tahap 5 langkah 2)
def _data_sintetis(rencana, galat=None, tau=None):
    """Log palsu berkolom metrik.KOLOM: q = qr + galat(t), torsi = tau(t)."""
    t = np.round(np.arange(1, int(round(rencana.t_akhir * 1000)) + 1) * 1e-3, 9)
    qr = np.tile(S.HOME, (len(t), 1))
    qdr = np.zeros_like(qr)
    if rencana.traj is not None:
        a, b, _ = rencana.traj.sampel(np.clip(t - S.T_MULAI, 0, None))
        qr = np.where((t >= S.T_MULAI)[:, None], a, qr)
        qdr = np.where((t >= S.T_MULAI)[:, None], b, 0.0)
    e = np.zeros_like(qr) if galat is None else galat(t)
    tq = np.zeros_like(qr) if tau is None else tau(t)
    d = np.zeros((len(t), len(M.KOLOM)))
    d[:, M.IDX['t']] = d[:, M.IDX['t_dinding']] = d[:, M.IDX['t_ros']] = t
    for j in range(3):
        d[:, M.IDX[f'qr{j + 1}']] = qr[:, j]
        d[:, M.IDX[f'qdr{j + 1}']] = qdr[:, j]
        d[:, M.IDX[f'q{j + 1}']] = qr[:, j] - e[:, j]          # galat = qr - q
        d[:, M.IDX[f'qd{j + 1}']] = qdr[:, j]
        d[:, M.IDX[f'tau{j + 1}']] = tq[:, j]
    return d


def test_metrik_pelacakan_sempurna_berhasil():
    r = S.siapkan('pnp_kuintik')
    m = M.hitung(_data_sintetis(r), r)
    assert np.all(m['pelacakan']['rmse_rad'] == 0) and m['pelacakan']['rmse_ujung_mm'] == 0
    assert [h['nama'] for h in m['henti']] == ['ambil', 'letak', 'home']
    assert all(h['settling_s'] == 0 and h['settling_halus_s'] == 0 for h in m['henti'])
    assert m['keberhasilan']['berhasil']
    assert set(m['keberhasilan']['syarat']) == {'jalur_aman', 'gripper_ambil', 'gripper_letak',
                                                'akhir', 'stabil'}


def test_metrik_rmse_dan_galat_maks_sinus():
    """Galat A sin(2 pi f t) di joint3 sejak T_MULAI: RMSE = A / sqrt(2), galat maks = A."""
    r = S.siapkan('tahan')
    A, f = 2e-3, 5.0

    def galat(t):
        e = np.zeros((len(t), 3))
        e[:, 2] = A * np.sin(2 * np.pi * f * t)
        return e
    m = M.hitung(_data_sintetis(r, galat), r)
    assert m['pelacakan']['rmse_rad'][2] == pytest.approx(A / np.sqrt(2), rel=1e-3)
    assert m['pelacakan']['galat_maks_rad'][2] == pytest.approx(A, rel=1e-4)
    assert m['pelacakan']['rmse_rad'][0] == 0


def test_metrik_gripper_gagal_bila_galat_di_akhir_diam_besar():
    r = S.siapkan('pnp_kuintik')
    ambil = next(h for h in r.henti if h.nama == 'ambil')

    def galat(t):
        e = np.zeros((len(t), 3))
        e[np.abs(t - ambil.t_lanjut) < 0.01, 2] = 0.02      # 20 mrad di link3 ~ 3 mm di ujung
        return e
    m = M.hitung(_data_sintetis(r, galat), r)
    k = m['keberhasilan']
    assert not k['berhasil'] and not k['syarat']['gripper_ambil'] and k['syarat']['gripper_letak']
    h = next(h for h in m['henti'] if h['nama'] == 'ambil')
    assert np.isnan(h['settling_s'])             # masih di luar pita di akhir jendela


def test_metrik_tidak_stabil_bila_berosilasi_di_akhir():
    r = S.siapkan('tahan')

    def galat(t):
        e = np.zeros((len(t), 3))
        e[:, 1] = 5e-3 * np.sin(2 * np.pi * 3 * t)          # osilasi tidak meluruh
        return e
    m = M.hitung(_data_sintetis(r, galat), r)
    assert not m['keberhasilan']['syarat']['stabil']


def test_metrik_offset_diam_gagal_akhir_tetapi_stabil():
    """Galat konstan (lengan diam tetapi meleset): gagal 'akhir', bukan 'stabil'."""
    r = S.siapkan('tahan')
    m = M.hitung(_data_sintetis(r, lambda t: np.tile([0.0, 0.01, 0.0], (len(t), 1))), r)
    assert m['keberhasilan']['syarat']['stabil'] and not m['keberhasilan']['syarat']['akhir']


def test_metrik_lompatan_dan_variasi_torsi():
    r = S.siapkan('pnp_kuintik')

    def tau(t):
        x = np.zeros((len(t), 3))
        x[t >= 3.0, 0] = 0.3                                 # satu lompatan 0.3 N·m
        x[:, 1] = 0.5 * np.sin(2 * np.pi * 1.0 * t)          # sinus 1 Hz: variasi 4A per detik
        return x
    m = M.hitung(_data_sintetis(r, tau=tau), r)
    tq = m['torsi']
    assert tq['lompatan_maks'][0] == pytest.approx(0.3)
    assert tq['lompatan_maks'][1] == pytest.approx(0.5 * 2 * np.pi * 1e-3, rel=1e-3)
    # variasi = integral |d tau / dt| dt / durasi (dihitung kontinu, jendela T_MULAI..t_akhir)
    tt = np.linspace(S.T_MULAI, r.t_akhir, 2_000_001)
    tv = np.trapz(np.abs(0.5 * 2 * np.pi * np.cos(2 * np.pi * tt)), tt) / (r.t_akhir - S.T_MULAI)
    assert tq['variasi_per_s'][1] == pytest.approx(tv, rel=1e-3)
    assert tq['variasi_per_s'][0] == pytest.approx(0.3 / (r.t_akhir - S.T_MULAI), rel=1e-6)
    assert m['awal']['lompatan_torsi_maks'][0] == 0        # lompatan di t = 3 s bukan bagian start


def test_metrik_lompatan_tepat_di_t_mulai_masuk_pelacakan():
    r = S.siapkan('step')
    m = M.hitung(_data_sintetis(r, tau=lambda t: np.where((t >= S.T_MULAI)[:, None], 1.0, 0.0)
                                * np.ones(3)), r)
    assert np.allclose(m['torsi']['lompatan_maks'], 1.0)
    assert np.allclose(m['awal']['lompatan_torsi_maks'], 0.0)


def test_skenario_penyetelan_terpisah_dari_evaluasi():
    """Skenario dan beban penyetelan tidak boleh sama dengan evaluasi (tahap 5 langkah 6)."""
    assert not set(S.SKENARIO_PENYETELAN) & set(S.SKENARIO_EVALUASI)
    assert not set(S.BEBAN_PENYETELAN) & set(S.BEBAN_EVALUASI)
    ev = {tuple(np.round(p, 6)) for n in S.SKENARIO_EVALUASI if S.SKENARIO[n]['jenis'] == 'pnp'
          for p in S.siapkan(n).p_via[:-1]}
    st = {tuple(np.round(p, 6)) for p in S.siapkan('setel_pnp').p_via[:-1]}
    assert not ev & st
    assert not np.allclose(S.SKENARIO['setel_step']['target'], S.SKENARIO['step']['target'])
    for n in S.SKENARIO_PENYETELAN:
        for b in S.BEBAN_PENYETELAN:
            assert S.siapkan(n, b).validasi.startswith(('AMAN', 'garis'))


def test_syarat_stabil_khusus_derau():
    """pnp_derau: RMS qd <= 0.02 dan rentang q asli <= 1 mrad; skenario lain: syarat lama."""
    r = S.siapkan('pnp_derau')
    assert r.derau and r.beban == 0.1 and r.param['derau']['bit'] == 14
    assert not S.siapkan('pnp_kuintik').derau
    d = _data_sintetis(r)
    t = M.kolom(d, 't')
    qd = np.zeros((len(t), 3))
    qd[:, 2] = 0.03 * np.sign(np.sin(2 * np.pi * 50 * t))      # getar halus: |qd| maks 0.03, RMS 0.03
    for j in range(3):
        d[:, M.IDX[f'qd{j + 1}']] = qd[:, j]
    m = M.hitung(d, r)
    assert not m['keberhasilan']['syarat']['stabil']           # RMS 0.03 > 0.02
    d[:, M.IDX['qd3']] *= 0.5                                   # RMS 0.015, maks 0.015
    m = M.hitung(d, r)
    assert m['keberhasilan']['syarat']['stabil']
    assert m['akhir']['qd_maks_05s'][2] == pytest.approx(0.015)  # qd maks tetap dilaporkan
    # syarat lama untuk data yang sama (bukan derau) gagal karena |qd| maks 0.015 > 0.01
    r2 = S.siapkan('pnp_kuintik')
    assert not M.hitung(d, r2)['keberhasilan']['syarat']['stabil']


def test_derau_dan_uji_fungsi_tidak_tumpang_tindih():
    assert not set(S.SKENARIO_UJI_FUNGSI) & (set(S.SKENARIO_PENYETELAN) | set(S.SKENARIO_EVALUASI))
