"""Mesh visual lengan (pass visual kedua, A5): deterministik, < 1 MB, dan selubungnya tidak melebihi
selubung primitif pass visual pertama, sehingga celah visual ke sabuk/lantai tidak berkurang.

    python3 -m pytest src/lengan_description/test/test_mesh.py
"""
import importlib.util
import struct
from pathlib import Path

import numpy as np
import pytest

AKAR = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location('buat_mesh', AKAR / 'skrip' / 'buat_mesh.py')
BM = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(BM)


EPS = 1e-6      # pembulatan float32 di STL biner (koordinat <= 0.4 m: galat ~3e-8), bukan kelonggaran


def _baca(data: bytes) -> np.ndarray:
    n = struct.unpack('<I', data[80:84])[0]
    d = np.frombuffer(data[84:], dtype=[('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
    assert len(d) == n
    return d['v'].reshape(-1, 3).astype(float)


@pytest.fixture(scope='module')
def mesh():
    return BM.semua()


def test_berkas_sama_dengan_generator_dan_kecil(mesh):
    for nama, data in mesh.items():
        p = AKAR / 'meshes' / f'{nama}.stl'
        assert p.exists() and p.read_bytes() == data, f'{nama}: jalankan skrip/buat_mesh.py'
        assert len(data) < 1_000_000
    assert BM.semua() == mesh                    # deterministik


def _jari2_x(v, cy=0.0, cz=0.0):
    return np.hypot(v[:, 1] - cy, v[:, 2] - cz)


def test_lengan_bawah_dalam_selubung_primitif_lama(mesh):
    L2, r2 = BM.L2, BM.r2
    v = _baca(mesh['lengan_bawah_badan'])
    x, r = v[:, 0] / L2, _jari2_x(v)
    batas = np.where(x < 0.45, 1.35, np.where(x < 0.72, 1.18, 1.0)) * r2
    # potongan dekat siku (x > 0.72 L2) yang menentukan celah ke benda: wajib di dalam silinder lama
    assert np.all(r[x > 0.72] <= batas[x > 0.72] + EPS)
    # di tengah dan pangkal boleh menyentuh sudut superellipse paling banyak 2 % di luar
    assert np.all(r <= 1.02 * batas + EPS)
    assert x.max() <= 0.92 + EPS and x.min() >= 0.09
    s = _baca(mesh['lengan_bawah_siku'])
    assert np.all(np.hypot(s[:, 0] - L2, s[:, 2]) <= 1.3 * r2 + EPS)
    assert np.all(np.abs(s[:, 1]) <= 1.3 * r2 + EPS)


def test_lengan_depan_dalam_selubung_primitif_lama(mesh):
    L3, r3 = BM.L3, BM.r3
    v = _baca(mesh['lengan_depan_badan'])
    x, r = v[:, 0] / L3, _jari2_x(v)
    batas = np.where(x < 0.35, 1.4, np.where(x < 0.68, 1.2, 1.0)) * r3
    assert np.all(r[x > 0.68] <= batas[x > 0.68] + EPS)       # dekat ujung: celah ke objek
    assert np.all(r <= 1.02 * batas + EPS)
    assert x.max() <= 0.9 + EPS and x.min() >= 0.0


def test_pangkal_dan_turet_dalam_kotak_lama(mesh):
    v = _baca(mesh['pangkal_kotak'])
    s = 1.7 * BM.r_alas
    assert np.all(np.abs(v[:, :2]) <= s / 2 + EPS)
    assert v[:, 2].min() >= 0.8 * BM.t_alas - 1e-9 and v[:, 2].max() <= 0.55 * BM.L1 + EPS
    t = _baca(mesh['turet_tiang'])
    assert np.all(np.abs(t[:, 0]) <= 0.9 * BM.r1 + EPS) and np.all(np.abs(t[:, 1]) <= 1.1 * BM.r1 + EPS)


def test_normal_menghadap_keluar():
    # setiap bagian tertutup (loft bertutup): volume bertanda positif dan normal STL = arah lilitan segitiga
    for nama, buat in {**BM.BAGIAN, **BM.KECIL}.items():
        v, f = buat()
        assert BM.volume_bertanda(v, f) > 0, nama
    for nama, data in BM.semua().items():
        a = np.frombuffer(data[84:], dtype=[('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
        tri = a['v'].astype(float)
        c = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        ok = np.einsum('ij,ij->i', c, a['n'].astype(float)) >= 0
        assert ok.all(), nama


def test_pustaka_kecil_hemat_segitiga():
    # dipakai ulang di banyak <visual>: tiap mesh kecil <= 1000 segitiga, alas di z = 0 (kecuali klem/pita)
    for nama, buat in BM.KECIL.items():
        v, f = buat()
        assert len(f) <= 1000, nama
        if nama not in ('k_klem', 'k_pita'):          # berpusat di sumbu kabel
            assert v[:, 2].min() == pytest.approx(0.0, abs=1e-12), nama
