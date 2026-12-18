"""Cabang visual: fisika model dan world tidak boleh berubah (sidik dibanding baseline dari master)."""
import json
import shutil

import pytest

R = pytest.importorskip('lengan_pnp.regresi_visual')
perlu_gz = pytest.mark.skipif(shutil.which('gz') is None or shutil.which('xacro') is None,
                              reason='gz/xacro tidak ada')

URDF = """<robot name="r"><link name="a">
<visual><geometry><box size="1 1 1"/></geometry></visual>
<collision><origin xyz="0 0 0.5"/><geometry><box size="1 1 1"/></geometry></collision>
<inertial><mass value="2"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial>
</link><link name="b"/><joint name="j" type="revolute"><parent link="a"/><child link="b"/>
<axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="5" velocity="3"/></joint></robot>"""


def test_sidik_abaikan_visual_tetapi_tangkap_fisika():
    dasar = R.sidik_urdf(URDF)
    # visual dan material boleh berubah
    v = URDF.replace('<visual><geometry><box size="1 1 1"/></geometry></visual>',
                     '<visual name="x"><geometry><cylinder radius="3" length="2"/></geometry>'
                     '<material name="m"><color rgba="1 0 0 1"/></material></visual><visual><geometry>'
                     '<sphere radius="1"/></geometry></visual>')
    assert R.beda(R.sidik_urdf(v), dasar) == []
    # collision, massa, dan batas sendi tidak boleh
    for lama, baru in (('xyz="0 0 0.5"', 'xyz="0 0 0.6"'), ('mass value="2"', 'mass value="2.1"'),
                       ('upper="1"', 'upper="1.1"'), ('<axis xyz="0 0 1"/>', '<axis xyz="0 1 0"/>')):
        assert R.beda(R.sidik_urdf(URDF.replace(lama, baru)), dasar), lama
    # link fisik baru juga harus tertangkap
    assert R.beda(R.sidik_urdf(URDF.replace('<link name="b"/>', '<link name="b"/><link name="c"/>')), dasar)


@perlu_gz
def test_sidik_fisika_sama_dengan_baseline_master():
    baseline = json.loads(R.BASELINE_MODEL.read_text())
    assert R.beda(R.sidik_model(), baseline) == []
