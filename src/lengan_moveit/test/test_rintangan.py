"""Rintangan kotak di validasi jembatan (tahap 7D): tanpa rintangan hasil sama persis."""
import numpy as np

from lengan_kinematika import kinematika as K
from lengan_kinematika import skala as SK
from lengan_kinematika import trajektori as T
from lengan_moveit import jembatan_inti as J
from lengan_moveit import rintangan as RT

HOME = np.array([0.0, 0.5, -1.0])
TUJUAN = np.array([0.6, 0.6, -1.4])


def _traj():
    return T.buat([HOME, TUJUAN], [2.0], 'kuintik')


def test_tanpa_rintangan_sama():
    tr = _traj()
    a = J.validasi_paralel(tr, n_potong=2)
    b = J.validasi_paralel(tr, n_potong=2, rintangan=())
    assert a.pelanggaran == b.pelanggaran and a.z_min == b.z_min


def test_rintangan_jauh_lolos_dekat_ditolak(tmp_path):
    tr = _traj()
    jauh = RT.Kotak('jauh', (SK.panjang(-1.0), 0.0, SK.panjang(0.01)), (SK.panjang(0.1),) * 3)
    assert J.validasi_paralel(tr, n_potong=2, rintangan=(jauh,)).aman
    # kotak tepat di bawah ujung di pose akhir, menyentuh link3
    p = K.fk(TUJUAN)
    dekat = RT.Kotak('dekat', (p[0], p[1], p[2] - SK.panjang(0.01)), (SK.panjang(0.04),) * 3)
    h = J.validasi_paralel(tr, n_potong=2, rintangan=(dekat,))
    assert not h.aman and any('rintangan' in x for x in h.pelanggaran)
    f = tmp_path / 'r.yaml'
    RT.tulis(f, [jauh, dekat])
    assert RT.muat(f) == (jauh, dekat)
    assert RT.muat('') == ()


def test_celah_tanda():
    k = RT.Kotak('k', (0.0, 0.0, 0.0), (1.0, 1.0, 1.0))
    assert RT.jarak_kotak(np.array([[0.0, 0.0, 0.0]]), k) == -0.5
    assert abs(RT.jarak_kotak(np.array([[1.5, 0.0, 0.0]]), k) - 1.0) < 1e-12
