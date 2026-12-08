"""Uji trajektori kubik/kuintik dan validasi seluruh titik lintasan."""
import numpy as np
import pytest

from lengan_kinematika import kinematika as K
from lengan_kinematika import trajektori as T
from lengan_kinematika import validasi as V

HOME = np.array([0.0, 0.5, -1.0])


def _acak_traj(profil, seed=0, n=4):
    rng = np.random.default_rng(seed)
    q = HOME + rng.uniform(-0.4, 0.4, (n, 3))
    return T.buat(q, rng.uniform(0.6, 1.5, n - 1), profil, henti=[True, False, True, True][:n]), q


@pytest.mark.parametrize('profil', T.PROFIL)
def test_syarat_batas_tiap_titik(profil):
    """Posisi dan kecepatan (kuintik: juga percepatan) cocok di tiap via point,
    dan kontinu dari kiri dan kanan."""
    tr, q = _acak_traj(profil)
    for p in tr.titik:
        for t in (p.t - 1e-9, p.t + 1e-9):
            if not 0 <= t <= tr.durasi:
                continue
            qs, qds, qdds = tr.sampel(t)
            assert np.allclose(qs[0], p.q, atol=1e-7)
            assert np.allclose(qds[0], p.qd, atol=1e-6)
            if profil == 'kuintik':
                assert np.allclose(qdds[0], p.qdd, atol=1e-4)


def test_kecepatan_adalah_turunan_posisi():
    for profil in T.PROFIL:
        tr, _ = _acak_traj(profil, seed=3)
        t = np.linspace(0.01, tr.durasi - 0.01, 200)
        h = 1e-6
        qa, qd, qdd = tr.sampel(t)
        qp, qdp, _ = tr.sampel(t + h)
        qm, qdm, _ = tr.sampel(t - h)
        assert np.allclose((qp - qm) / (2 * h), qd, atol=1e-5)
        if profil == 'kuintik':
            assert np.allclose((qdp - qdm) / (2 * h), qdd, atol=1e-3)


def test_kuintik_satu_segmen_bentuk_klasik():
    """Dari diam ke diam: q = q0 + h (10 s^3 - 15 s^4 + 6 s^5), puncak kecepatan 1.875 h / T."""
    tr = T.buat([np.zeros(3), np.array([1.0, -0.5, 0.2])], [2.0], 'kuintik')
    s = np.linspace(0, 1, 11)
    q, qd, _ = tr.sampel(2.0 * s)
    harap = np.outer(10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5, [1.0, -0.5, 0.2])
    assert np.allclose(q, harap, atol=1e-12)
    assert np.allclose(np.abs(qd).max(axis=0), 1.875 * np.array([1.0, 0.5, 0.2]) / 2.0, atol=1e-12)


def test_di_luar_rentang_waktu():
    tr, q = _acak_traj('kuintik')
    q0, qd0, _ = tr.sampel(-1.0)
    q1, qd1, qdd1 = tr.sampel(tr.durasi + 5.0)
    assert np.allclose(q0[0], q[0]) and np.allclose(qd0, 0)
    assert np.allclose(q1[0], q[-1]) and np.allclose(qd1, 0) and np.allclose(qdd1, 0)


def test_kecepatan_via_heuristik_dan_henti():
    q = np.array([[0, 0, 0], [1, 1, 1], [2, 0, 1], [3, 1, 1.0]])
    w = np.array([0.0, 1.0, 2.0, 3.0])
    v = T.kecepatan_via(q, w, henti=[True, False, False, True])
    assert np.allclose(v[0], 0) and np.allclose(v[-1], 0)
    # titik 1: sendi1 naik-naik -> rata-rata 1; sendi2 naik-turun -> 0; sendi3 naik-datar -> 0
    assert np.allclose(v[1], [1.0, 0.0, 0.0])
    v = T.kecepatan_via(q, w, henti=[True, True, True, True])
    assert np.allclose(v, 0)


def test_durasi_segmen_membatasi_kecepatan():
    qa, qb = HOME, HOME + np.array([1.2, -0.3, 0.6])
    Td = T.durasi_segmen(qa, qb, v_maks=1.0)
    tr = T.buat([qa, qb], [Td], 'kuintik')
    _, qd, _ = tr.sampel(np.linspace(0, Td, 2001))
    assert np.abs(qd).max() == pytest.approx(1.0, abs=1e-3)
    assert np.abs(qd).max() <= 1.0 + 1e-12                  # pembulatan ke atas
    assert Td * 1000 == pytest.approx(round(Td * 1000), abs=1e-9)   # kelipatan 1 ms
    assert T.durasi_segmen(HOME, HOME + 0.01, v_maks=1.0, t_min=0.5) == 0.5


def test_validasi_menangkap_lintasan_tembus_lantai_walau_ujung_aman():
    """Kedua ujung aman, tetapi saat siku membuka ujung lengan menyapu busur di bawah lantai."""
    qa, qb = np.array([0.0, 0.21, -2.49]), np.array([0.0, 0.23, -1.21])
    assert V.validasi(qa).aman and V.validasi(qb).aman
    for profil in T.PROFIL:
        h = T.validasi_lintasan(T.buat([qa, qb], [1.5], profil))
        assert not h.aman
        assert h.z_min < 0
        assert any('lantai' in p for p in h.pelanggaran)


def test_validasi_kecepatan_dan_torsi():
    qa, qb = HOME, HOME + np.array([1.0, 0.0, 0.0])
    h = T.validasi_lintasan(T.buat([qa, qb], [0.3], 'kuintik'))     # puncak 6.25 rad/s
    assert not h.aman and any('kecepatan' in p for p in h.pelanggaran)
    h = T.validasi_lintasan(T.buat([qa, qb], [1.0], 'kuintik'), v_maks=3.0, tau_maks=0.01)
    assert any('torsi' in p for p in h.pelanggaran)


def test_pick_and_place_kartesian_aman_dan_tepat():
    p_via = [(0.22, 0.12, 0.12), (0.22, 0.12, 0.04), (0.22, 0.12, 0.12),
             (0.18, -0.18, 0.12), (0.18, -0.18, 0.04), (0.18, -0.18, 0.12), tuple(K.fk(HOME))]
    henti = [False, True, False, False, True, False, True]
    for profil in T.PROFIL:
        tr, q_via = T.dari_kartesian(p_via, HOME, v_maks=1.0, profil=profil, henti=henti)
        # ujung lengan tepat di tiap via point, siku atas
        for p, q in zip(p_via, q_via[1:]):
            assert np.allclose(K.fk(q), p, atol=1e-9)
            assert q[2] < 0
        # lengan diam di titik ambil/letak
        for i, hen in enumerate(henti, start=1):
            if hen:
                assert np.allclose(tr.titik[i].qd, 0)
        h = T.validasi_lintasan(tr)
        assert h.aman, str(h)
        assert np.all(h.qd_maks <= 1.0 + 1e-9)


def test_dari_kartesian_menolak_target_tak_aman():
    with pytest.raises(K.IKError):
        T.dari_kartesian([(0.30, 0.0, 0.0)], HOME, v_maks=1.0)     # ujung di lantai


def test_profil_tidak_dikenal():
    with pytest.raises(ValueError):
        T.buat([HOME, HOME + 0.1], [1.0], 'linear')
