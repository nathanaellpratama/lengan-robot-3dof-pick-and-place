"""Uji logika jembatan FTJ (tanpa ROS): format, titik awal, validasi lintasan, penanda selesai."""
import numpy as np
import pytest

from lengan_kinematika import trajektori as T
from lengan_moveit import jembatan_inti as J

HOME = np.array([0.0, 0.5, -1.0])
TUJUAN = np.array([0.5, 0.7, -1.3])
J_KASUS_LANTAI = J.KASUS_LANTAI_DARI_HOME


def titik_kuintik(qa, qb, durasi=1.5, nama=J.SENDI):
    idx = [list(J.SENDI).index(n) for n in nama]
    nol = [0.0] * 3
    return [(0.0, [qa[i] for i in idx], nol, nol), (durasi, [qb[i] for i in idx], nol, nol)]


def test_urutan_sendi_bebas():
    nama = ('joint3', 'joint1', 'joint2')
    tr = J.dari_titik(nama, titik_kuintik(HOME, TUJUAN, nama=nama))
    assert tr.profil == 'kuintik'
    assert np.allclose(tr.titik[0].q, HOME) and np.allclose(tr.titik[-1].q, TUJUAN)


@pytest.mark.parametrize('rusak, pesan', [
    (lambda n, t: (('joint1', 'joint2', 'jointX'), t), 'sendi'),
    (lambda n, t: (n, []), 'tidak ada titik'),
    (lambda n, t: (n, [(0.1,) + t[0][1:], t[1]]), 'mulai 0'),
    (lambda n, t: (n, [t[0], (0.0,) + t[1][1:]]), 'naik'),
    (lambda n, t: (n, [t[0], t[1][:3] + ([],)]), 'sebagian'),
    (lambda n, t: (n, [(0.0, [0.0, 0.5], [], [])]), 'ukuran'),
])
def test_format_ditolak(rusak, pesan):
    nama, titik = rusak(J.SENDI, titik_kuintik(HOME, TUJUAN))
    with pytest.raises(J.GoalDitolak, match=pesan):
        J.dari_titik(nama, titik)


def test_tanpa_percepatan_kubik():
    t = [(p[0], p[1], p[2], []) for p in titik_kuintik(HOME, TUJUAN)]
    assert J.dari_titik(J.SENDI, t).profil == 'kubik'


def test_titik_awal_diganti_referensi():
    tr = J.dari_titik(J.SENDI, titik_kuintik(HOME + 0.004, TUJUAN))
    selisih = J.ganti_titik_awal(tr, HOME)
    assert selisih == pytest.approx(0.004)
    assert np.array_equal(tr.titik[0].q, HOME)


def test_titik_awal_jauh_ditolak():
    tr = J.dari_titik(J.SENDI, titik_kuintik(HOME + np.array([0, 0.05, 0]), TUJUAN))
    with pytest.raises(J.GoalDitolak, match='titik pertama'):
        J.ganti_titik_awal(tr, HOME)


def test_lintasan_aman_lolos():
    tr, selisih, h = J.siapkan(J.SENDI, titik_kuintik(HOME, TUJUAN), HOME)
    assert h.aman and selisih == 0.0 and h.jumlah_titik == 1501


@pytest.mark.parametrize('qa, qb', [
    # kedua ujung aman, tetapi interpolasi lurus melewati pose dengan link3 menembus lantai
    ((0.0, 0.052, -2.547), (0.0, 0.048, -0.689)),   # dua jangkauan rendah, z_min jalur -41 mm
    (tuple(HOME), J_KASUS_LANTAI),                    # dari HOME (dipakai uji fungsi Gazebo)
])
def test_lintasan_tembus_lantai_ditolak(qa, qb):
    from lengan_kinematika import validasi as V
    qa, qb = np.array(qa), np.array(qb)
    assert V.validasi(qa).aman and V.validasi(qb).aman
    with pytest.raises(J.GoalDitolak, match='menembus lantai'):
        J.siapkan(J.SENDI, titik_kuintik(qa, qb, 3.0), qa)


def test_lintasan_terlalu_cepat_ditolak():
    # 2 rad dalam 0.5 s: puncak kuintik 7.5 rad/s > 3 rad/s (dan torsi model melebihi 5 N·m)
    qb = HOME + np.array([2.0, 0.0, 0.0])
    with pytest.raises(J.GoalDitolak, match='kecepatan'):
        J.siapkan(J.SENDI, titik_kuintik(HOME, qb, 0.5), HOME)


def test_trajektori_tahan():
    tr = J.trajektori_tahan(TUJUAN)
    assert len(tr.titik) == 1 and tr.titik[0].t == 0.0
    q, qd, _ = tr.sampel([0.0, 1.0])
    assert np.allclose(q, TUJUAN) and np.allclose(qd, 0.0)


def test_penanda_selesai():
    p = J.PenandaSelesai(TUJUAN, durasi=1.0, t_kirim=10.0)
    assert p.perbarui(10.5, TUJUAN) == 'berjalan'          # sudah di tujuan tapi waktu belum habis
    assert p.perbarui(11.0, TUJUAN + 0.003) == 'berjalan'  # waktu habis, di luar toleransi
    assert p.perbarui(11.01, TUJUAN + 0.001) == 'berjalan' # mulai jendela 0.1 s
    assert p.perbarui(11.05, TUJUAN) == 'berjalan'
    assert p.perbarui(11.08, TUJUAN + 0.0025) == 'berjalan'  # keluar: jendela diulang
    assert p.perbarui(11.09, TUJUAN) == 'berjalan'
    assert p.perbarui(11.189, TUJUAN) == 'berjalan'
    assert p.perbarui(11.19, TUJUAN) == 'selesai'


def test_penanda_timeout():
    p = J.PenandaSelesai(TUJUAN, durasi=1.0, t_kirim=0.0)
    assert p.perbarui(2.9, TUJUAN + 0.01) == 'berjalan'
    assert p.perbarui(3.001, TUJUAN + 0.01) == 'timeout'
    assert np.allclose(p.galat, 0.01)


@pytest.mark.parametrize('qa, qb, durasi, beban', [
    (HOME, TUJUAN, 1.5, 0.2),
    (HOME, np.array(J_KASUS_LANTAI), 3.0, 0.2),         # ada pelanggaran lantai
    (HOME, HOME + np.array([2.0, 0.0, 0.0]), 0.5, 0.0),  # pelanggaran kecepatan dan torsi
])
def test_validasi_paralel_sama_persis(qa, qb, durasi, beban):
    from concurrent.futures import ProcessPoolExecutor
    tr = J.dari_titik(J.SENDI, titik_kuintik(qa, qb, durasi))
    acuan = T.validasi_lintasan(tr, v_maks=J.V_MAKS_FISIK, beban=beban)
    with ProcessPoolExecutor(3) as pool:
        for h in (J.validasi_paralel(tr, beban), J.validasi_paralel(tr, beban, pool=pool, n_potong=7)):
            assert h.jumlah_titik == acuan.jumlah_titik
            assert h.z_min == acuan.z_min and h.celah_kolom_min == acuan.celah_kolom_min
            assert np.array_equal(h.qd_maks, acuan.qd_maks) and np.array_equal(h.tau_maks, acuan.tau_maks)
            assert h.pelanggaran == acuan.pelanggaran
