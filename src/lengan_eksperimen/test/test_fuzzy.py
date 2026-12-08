"""Uji sistem fuzzy penjadwal gain dan lookup table (tahap 5)."""
import numpy as np
import pytest

from lengan_eksperimen import fuzzy as F

rng = np.random.default_rng(3)


@pytest.fixture(scope='module')
def tabel():
    p = F.path_tabel_sumber()
    if not p.exists():
        pytest.skip(f'tabel belum dibuat: {p}')
    return F.muat(p)


def test_titik_nol_gain_nominal_persis(tabel):
    """e = 0 dan de/dt = 0 -> Kp = Kp0, Kd = Kd0, Ki = Ki0 (tanpa pembulatan)."""
    assert F.evaluasi(0.0, 0.0).tolist() == [0.0, 0.0, 1.0]
    assert F.interpolasi(tabel, 0.0, 0.0).tolist() == [0.0, 0.0, 1.0]
    assert F.faktor_gain(F.interpolasi(tabel, 0.0, 0.0)).tolist() == [1.0, 1.0, 1.0]


def test_tabel_dalam_batas_dan_mencapai_batas(tabel):
    assert tabel.min() >= 0.0 and tabel.max() <= 1.0
    for k in range(3):
        assert tabel[k].min() == pytest.approx(0.0, abs=1e-12)
        assert tabel[k].max() == pytest.approx(1.0, abs=1e-12)
    # interpolasi kombinasi cembung titik grid -> tetap di [0, 1], termasuk di luar [-1, 1]
    for x, z in rng.uniform(-3, 3, (2000, 2)):
        v = F.interpolasi(tabel, x, z)
        assert (v >= 0).all() and (v <= 1).all()
        f = F.faktor_gain(v)
        assert 1.0 <= f[0] <= 1.5 and 1.0 <= f[1] <= 2.0 and 0.5 <= f[2] <= 1.0


def test_tabel_sama_dengan_skfuzzy_di_titik_grid(tabel):
    """Isi file = hasil skfuzzy (dibuat ulang di 60 titik grid acak, harus sama persis)."""
    n = tabel.shape[1]
    g = F.grid(n)
    for a, b in rng.integers(0, n, (60, 2)):
        assert np.array_equal(tabel[:, a, b], F.evaluasi(g[a], g[b]))


def test_lookup_vs_skfuzzy_di_luar_grid(tabel):
    """Selisih bilinear vs skfuzzy langsung pada titik acak (bukan titik grid)."""
    # Survei 20 000 titik (2026-12-08): maks 0.0073 (kd', di lipatan diagonal |e~| = |de~| akibat
    # operator min), p99 < 0.0005, rata-rata 7e-5. Batas uji: maks < 0.01 (1% rentang output,
    # yaitu < 0.5% Kp0, < 1% Kd0, < 0.5% Ki0), p99 < 0.001
    P = rng.uniform(-1, 1, (1000, 2))
    d = np.array([np.abs(F.interpolasi(tabel, x, z) - F.evaluasi(x, z)) for x, z in P])
    assert d.max() < 0.01
    assert np.percentile(d, 99) < 0.001
    assert d.mean() < 2e-4


def test_simetri_titik_pusat(tabel):
    """Aturan simetris: (e, de) dan (-e, -de) memberi gain yang sama."""
    assert np.allclose(tabel, tabel[:, ::-1, ::-1], atol=1e-12)


def test_jenuh_di_luar_rentang(tabel):
    assert np.array_equal(F.interpolasi(tabel, 5.0, -7.0), F.interpolasi(tabel, 1.0, -1.0))
    assert np.array_equal(F.evaluasi(5.0, -7.0), F.evaluasi(1.0, -1.0))


def test_simpan_muat_bulat(tmp_path, tabel):
    p = tmp_path / 't.txt'
    F.simpan(tabel, p)
    assert np.array_equal(F.muat(p), tabel)


def test_aturan_sesuai_tabel_docs():
    """Contoh dari tabel 25 aturan: #13 (ZE, ZE) = S, S, B; #4 (NB, PS) = B, M, S."""
    assert [F.aturan(n, 2, 2) for n in F.OUTPUT] == ['S', 'S', 'B']
    assert [F.aturan(n, 0, 3) for n in F.OUTPUT] == ['B', 'M', 'S']
