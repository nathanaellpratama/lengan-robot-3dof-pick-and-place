"""A7: penanda RViz sel kerja diambil dari SDF visual yang sama dengan Gazebo (tanpa ROS)."""
import math

import numpy as np
import pytest

from lengan_kinematika import skala as SK
from lengan_pnp import sel_rviz as SR
from lengan_pnp import tampilan as TP


def _R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def test_quat_dari_rpy():
    rng = np.random.default_rng(2026)
    for r, p, y in rng.uniform(-math.pi, math.pi, (200, 3)):
        R = SR._rpy_ke_mat(r, p, y)
        assert np.allclose(_R(SR._mat_ke_quat(R)), R, atol=1e-9)


def test_jumlah_dan_mode():
    k, l = SR.visual_sel('konveyor'), SR.visual_sel('lantai')
    assert SR.visual_sel('tanpa') == [] and len(k) > len(l) > 50
    with pytest.raises(ValueError):
        SR.visual_sel('meja')


def test_lantai_dan_pagar_sesuai_gazebo():
    v = {x['nama']: x for x in SR.visual_sel('lantai')}
    assert v['visual']['pos'][2] == pytest.approx(TP.z_lantai())
    jaring = [x for n, x in v.items() if 'jaring' in n]
    assert jaring
    for x in jaring:
        R = _R(x['quat'])
        tebal = R[:, 2]                                   # sumbu tipis = normal panel
        tegak = R[:, 1]                                   # tinggi panel searah z dunia
        assert abs(tegak[2]) == pytest.approx(1.0) and abs(tebal[2]) < 1e-9
        px, py = x['pos'][0], x['pos'][1]
        if abs(abs(px) - SK.panjang(TP.PAGAR_X)) < 1e-9:  # sisi kiri/kanan: panel sejajar y
            assert abs(tebal[0]) == pytest.approx(1.0)
        else:                                             # belakang: panel sejajar x
            assert py == pytest.approx(SK.panjang(TP.PAGAR_Y)) and abs(tebal[1]) == pytest.approx(1.0)
        assert 0 < x['rgba'][3] < 1                       # jaring transparan
        assert x['pos'][2] - x['ukuran'][1] / 2 >= TP.z_lantai() - 1e-9


def test_konveyor_memuat_sabuk_dan_portal():
    nama = [x['nama'] for x in SR.visual_sel('konveyor')]
    for b in ('masuk_atas', 'masuk_bawah', 'keluar_atas', 'keluar_bawah'):
        assert any(b in n for n in nama)
    assert any('portal' in n for n in nama)
