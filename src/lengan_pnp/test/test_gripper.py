"""Uji tahap 7A tanpa Gazebo: model gripper:=false identik, tool0/FK tetap, sudut pasang, ukuran."""
import math
import shutil

import numpy as np
import pytest

from lengan_eksperimen import skenario as S
from lengan_kinematika import skala as SK
from lengan_kinematika import kinematika as K
from lengan_kinematika import validasi as V
from lengan_pnp import gripper as GR
from lengan_pnp import tata_letak as TL

ada_xacro = shutil.which('xacro') is not None and shutil.which('gz') is not None


def _q(p):
    return np.array(V.ik_aman(np.array(p), 'atas').q)


def test_sudut_pasang_rata_rata_ambil_letak():
    qa, ql = _q(S.OBJEK), _q(S.TUJUAN)
    rata = ((qa[1] + qa[2]) + (ql[1] + ql[2])) / 2
    assert GR.sudut_pasang() == pytest.approx(rata, abs=1e-12)
    assert math.degrees(GR.kemiringan(qa)) == pytest.approx(0.7045, abs=1e-3)
    assert math.degrees(GR.kemiringan(ql)) == pytest.approx(-0.7045, abs=1e-3)


def test_massa_dan_ukuran():
    assert GR.massa_total() == pytest.approx(SK.massa(0.020), rel=1e-12)
    c = GR.cfg()
    # celah jari ke kubus 2 mm per sisi; telapak 2 mm di atas kubus (permukaan atas 10 mm di bawah tool0)
    assert SK.panjang(c['jari']['jarak_dalam']) - TL.SISI_KUBUS == pytest.approx(SK.panjang(0.004))
    assert SK.panjang(0.010 - c['telapak']['tebal']) == pytest.approx(SK.panjang(0.002))


def test_tool0_tetap_di_frame_gripper():
    rng = np.random.default_rng(3)
    for q in np.column_stack([rng.uniform(*b, 50) for b in K.BATAS]):
        assert np.allclose(GR.frame_gripper(q)[1], K.fk(q), atol=1e-15)


def test_kubus_sdf():
    assert '<mass>0.1</mass>' in TL.sdf_kubus(0.1)
    with pytest.raises(ValueError):
        TL.sdf_kubus(0.0)
    assert 'collision' not in TL.sdf_meja()


@pytest.mark.skipif(not ada_xacro, reason='xacro/gz tidak ada')
def test_gripper_false_identik_dan_fk_urdf():
    from lengan_pnp import uji_7a as U
    idn, benar, salah = U.uji_identitas()
    assert idn['urdf_tanpa_komentar_identik'] and idn['sdf_identik_byte']
    fk = U.uji_fk(benar, salah, n=30)
    assert fk['galat_tool0_gripper_true_m'] < 1e-12
    assert fk['beda_orientasi_tool0_true_vs_false'] < 1e-15
    assert fk['beda_frame_gripper_urdf_vs_python'] < 1e-12
