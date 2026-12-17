"""S2: parameter dari satu sumber (skala.yaml). Skala 1 harus sama dengan nilai tahap 1-6."""
import os
import shutil
import subprocess
from pathlib import Path

import pytest

from lengan_kinematika import dinamika as D
from lengan_kinematika import kinematika as K
from lengan_kinematika import skala as SK

XACRO = Path(__file__).resolve().parents[2] / 'lengan_description' / 'urdf' / 'lengan.urdf.xacro'


@pytest.mark.skipif(SK.S != 1.0, reason='nilai tahap 1-6 hanya berlaku di skala 1')
def test_skala_1_sama_dengan_tahap_1_6():
    assert (K.L1, K.L2, K.L3) == (0.10, 0.20, 0.15)
    assert (K.R1, K.R2, K.R3, K.R_ALAS, K.T_ALAS) == (0.030, 0.020, 0.015, 0.06, 0.01)
    assert D.MASSA == (0.50, 0.30, 0.20)
    assert (D.B_SENDI, D.TORSI_MAKS, D.SISI_BEBAN, SK.KECEPATAN_MAKS) == (0.05, 5.0, 0.03, 3.0)


def test_hukum_pangkat():
    f = SK.cfg()['pangkat']
    assert (f['panjang'], f['massa'], f['inersia'], f['redaman'], f['torsi']) == (1, 3, 5, 4.5, 4)
    d = SK.cfg()['dasar']
    assert K.L2 == pytest.approx(d['L2'] * SK.S)
    assert D.MASSA[2] == pytest.approx(d['m3'] * SK.S ** 3)


@pytest.mark.skipif(shutil.which('xacro') is None, reason='xacro tidak ada')
@pytest.mark.parametrize('s', ['1.0', '4.0'])
def test_xacro_mengikuti_skala(s):
    from urdf_parser_py.urdf import URDF
    teks = subprocess.run(['xacro', str(XACRO), f'skala:={s}'], check=True, capture_output=True,
                          text=True, env=dict(os.environ)).stdout
    rob = URDF.from_xml_string(teks)
    f = float(s)
    assert rob.joint_map['joint3'].origin.xyz[0] == pytest.approx(0.20 * f)
    assert rob.link_map['link3'].inertial.mass == pytest.approx(0.20 * f ** 3)
    assert rob.joint_map['joint2'].dynamics.damping == pytest.approx(0.05 * f ** 4.5)
    b = SK.cfg()['batas'][f'{f:g}']
    assert rob.joint_map['joint2'].limit.effort == b['effort']
    assert rob.joint_map['joint2'].limit.velocity == b['kecepatan']
