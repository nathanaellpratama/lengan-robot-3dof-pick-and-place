"""Unit test kinematika (tanpa ROS graph). Jalankan:
    cd ~/ros2_ws/src/lengan_kinematika && python3 -m pytest -v test/
"""
import math
import os
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from lengan_kinematika import kinematika as K

rng = np.random.default_rng(42)


def q_acak(n):
    lo = np.array([b[0] for b in K.BATAS])
    hi = np.array([b[1] for b in K.BATAS])
    return lo + (hi - lo) * rng.random((n, 3))


# ------------------------------------------------------------ konsistensi dengan URDF

def _path_xacro():
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('lengan_description'),
                            'urdf', 'lengan.urdf.xacro')
    except Exception:  # noqa: BLE001  (belum di-source: pakai path sumber)
        here = os.path.dirname(os.path.realpath(__file__))
        return os.path.join(here, '..', '..', 'lengan_description', 'urdf', 'lengan.urdf.xacro')


def test_konstanta_sama_dengan_urdf():
    xacro = pytest.importorskip('xacro')
    # tampilan sederhana: visual = silinder fisik (visual industri hanya hiasan, lihat V10)
    root = ET.fromstring(xacro.process_file(_path_xacro(), mappings={'tampilan': 'sederhana'}).toxml())
    sendi = {j.get('name'): j for j in root.iter('joint')}
    for i, nama in enumerate(['joint1', 'joint2', 'joint3']):
        lim = sendi[nama].find('limit')
        assert float(lim.get('lower')) == pytest.approx(K.BATAS[i][0])
        assert float(lim.get('upper')) == pytest.approx(K.BATAS[i][1])
    xyz = lambda n: [float(v) for v in sendi[n].find('origin').get('xyz').split()]  # noqa: E731
    assert xyz('joint2') == pytest.approx([0, 0, K.L1])
    assert xyz('joint3') == pytest.approx([K.L2, 0, 0])
    assert xyz('tool_joint') == pytest.approx([K.L3, 0, 0])
    link = {ln.get('name'): ln for ln in root.iter('link')}
    silinder = lambda n: link[n].find('visual/geometry/cylinder')  # noqa: E731
    for nama, r in (('link1', K.R1), ('link2', K.R2), ('link3', K.R3), ('base_link', K.R_ALAS)):
        assert float(silinder(nama).get('radius')) == pytest.approx(r)
    assert float(silinder('base_link').get('length')) == pytest.approx(K.T_ALAS)
    assert float(silinder('link1').get('length')) == pytest.approx(K.L1)
    # collision (sama untuk kedua tampilan) = jari-jari fisik
    root_i = ET.fromstring(xacro.process_file(_path_xacro()).toxml())
    link_i = {ln.get('name'): ln for ln in root_i.iter('link')}
    for nama, r in (('link1', K.R1), ('link2', K.R2), ('link3', K.R3), ('base_link', K.R_ALAS)):
        for lk in (link, link_i):
            assert float(lk[nama].find('collision/geometry/cylinder').get('radius')) == pytest.approx(r)


# ------------------------------------------------------------ FK

@pytest.mark.parametrize('q, p', [
    ((0, 0, 0), (0.35, 0, 0.10)),
    ((0, math.pi / 2, 0), (0, 0, 0.45)),
    ((math.pi / 2, 0, math.pi / 2), (0, 0.20, 0.25)),
    ((math.pi, 0, 0), (-0.35, 0, 0.10)),
    ((1.206, -0.265, 0.745), (0.116, 0.305, 0.117)),  # dicek pengguna dengan tf2_echo
])
def test_fk_titik_diketahui(q, p):
    assert K.fk(q) == pytest.approx(p, abs=1e-3)


def test_fk_tertutup_sama_dengan_dh():
    for q in q_acak(500):
        assert K.fk(q) == pytest.approx(K.fk_dh(q)[:3, 3], abs=1e-12)


# ------------------------------------------------------------ Jacobian

def test_jacobian_vs_beda_hingga():
    h = 1e-6
    for q in q_acak(200):
        Jn = np.column_stack([(K.fk(q + h * e) - K.fk(q - h * e)) / (2 * h) for e in np.eye(3)])
        assert K.jacobian(q) == pytest.approx(Jn, abs=1e-8)


def test_rumus_det_jacobian():
    for q in q_acak(200):
        assert K.det_jacobian(q) == pytest.approx(np.linalg.det(K.jacobian(q)), abs=1e-12)


def test_singularitas():
    assert K.det_jacobian((0.3, 0.4, 0.0)) == pytest.approx(0, abs=1e-15)   # siku lurus
    assert len(K.cek_singularitas((0.3, 0.4, 0.0))) == 1
    # ujung di sumbu z: q2 = pi/2, q3 = 0 -> r = 0 dan siku lurus sekaligus
    assert len(K.cek_singularitas((0.0, math.pi / 2, 0.0))) == 2
    # r = 0 dengan siku tertekuk: L2 cos q2 + L3 cos(q2+q3) = 0
    q2 = 1.2
    q3 = math.acos(-K.L2 * math.cos(q2) / K.L3) - q2
    assert abs(K.fk((0, q2, q3))[0]) < 1e-12
    assert any('sumbu z' in s for s in K.cek_singularitas((0, q2, q3)))
    assert K.cek_singularitas((0.0, 0.5, -1.0)) == []                      # pose biasa


# ------------------------------------------------------------ IK

def test_ik_bolak_balik():
    """q acak -> FK -> IK: q semula harus muncul di antara solusi, dan semua solusi
    harus kembali ke titik yang sama lewat FK."""
    n_uji = 0
    for q in q_acak(2000):
        if abs(math.sin(q[2])) < 1e-3 or abs(K.fk(q)[:2]).max() < 1e-3:
            continue  # dekat singular, diuji terpisah
        p = K.fk(q)
        semua = K.ik_semua(p)
        for s in semua:
            assert K.fk(s.q) == pytest.approx(p, abs=1e-9)
        # tanpa membungkus q1 (joint1 tidak bisa menyeberang +-pi); varian_batas_q1
        # menambahkan kembaran -pi bila atan2 memberi +pi
        jarak = min(K.jarak_sendi(v.q, q) for s in semua for v in K.varian_batas_q1(s))
        assert jarak < 1e-7
        n_uji += 1
    assert n_uji > 1500


def test_ik_empat_solusi_dan_label_siku():
    p = (0.15, 0.10, 0.20)
    semua = K.ik_semua(p)
    assert {(s.bahu, s.siku) for s in semua} == {
        ('depan', 'atas'), ('depan', 'bawah'), ('belakang', 'atas'), ('belakang', 'bawah')}
    depan = {s.siku: s for s in semua if s.bahu == 'depan'}
    # siku atas benar-benar lebih tinggi
    assert K.posisi_siku(depan['atas'].q)[2] > K.posisi_siku(depan['bawah'].q)[2]
    assert depan['atas'].q[2] < 0 < depan['bawah'].q[2]
    assert K.ik(p, 'atas').q == depan['atas'].q
    assert K.ik(p, 'bawah').q == depan['bawah'].q


def test_ik_label_siku_acak():
    for q in q_acak(500):
        p = K.fk(q)
        if math.hypot(p[0], p[1]) < 1e-3 or abs(math.sin(q[2])) < 1e-3:
            continue
        depan = {s.siku: s for s in K.ik_semua(p) if s.bahu == 'depan'}
        assert K.posisi_siku(depan['atas'].q)[2] > K.posisi_siku(depan['bawah'].q)[2]


def test_ik_q_ref_pilih_terdekat():
    p = (0.15, 0.10, 0.20)
    bawah = K.ik(p, 'bawah').q
    assert K.ik(p, 'atas', q_ref=bawah).q == bawah


def test_jarak_sendi_tidak_membungkus_q1():
    assert K.jarak_sendi((3.0, 0, 0), (-3.0, 0, 0)) == pytest.approx(6.0)


def test_ik_q_ref_tanpa_bungkus_q1():
    """q_ref di q1 = 3.0, target di arah q1 = -3.0. Dengan pembungkusan, solusi depan
    tampak hanya 0.28 rad jauhnya, padahal joint1 harus berputar 6.0 rad. Tanpa
    pembungkusan, solusi belakang (q1 = -3.0 + pi) yang lebih dekat dipilih."""
    q_depan = (-3.0, 1.2, -1.0)
    p = K.fk(q_depan)
    q_ref = (3.0, 1.2, -1.0)
    s = K.ik(p, q_ref=q_ref)
    assert s.bahu == 'belakang'
    assert s.q == pytest.approx((-3.0 + math.pi, math.pi - 1.2, 1.0), abs=1e-9)
    assert K.jarak_sendi(s.q, q_ref) < K.jarak_sendi(q_depan, q_ref)
    assert K.fk(s.q) == pytest.approx(p, abs=1e-9)


def test_ik_q_ref_minimal_acak():
    """Solusi terpilih selalu punya jarak_sendi (tanpa bungkus) terkecil di antara
    semua solusi valid, termasuk kembaran q1 = -pi."""
    for q_ref, q_tgt in zip(q_acak(300), q_acak(300)):
        p = K.fk(q_tgt)
        try:
            s = K.ik(p, q_ref=q_ref)
        except K.IKError:
            continue
        valid = [v for x in K.ik_semua(p, q_ref[0]) if x.dalam_batas
                 for v in K.varian_batas_q1(x)]
        assert K.jarak_sendi(s.q, q_ref) == pytest.approx(
            min(K.jarak_sendi(v.q, q_ref) for v in valid), abs=1e-12)
        assert K.dalam_batas(s.q)


def test_ik_q1_tepat_pi_pilih_tanda_terdekat():
    p = (-0.25, 0.0, 0.12)  # tepat di belakang: atan2 memberi +pi
    assert K.ik(p, q_ref=(-3.1, 0.3, -0.5)).q[0] == pytest.approx(-math.pi)
    assert K.ik(p, q_ref=(3.1, 0.3, -0.5)).q[0] == pytest.approx(math.pi)


def test_ik_q1_dekat_pi():
    p = (-0.25, -1e-6, 0.12)
    s = K.ik(p)
    assert abs(s.q[0]) == pytest.approx(math.pi, abs=1e-4)
    assert K.fk(s.q) == pytest.approx(p, abs=1e-9)


def test_ik_di_luar_jangkauan_jauh():
    with pytest.raises(K.DiLuarJangkauan, match='maksimum'):
        K.ik((0.40, 0.0, 0.10))
    with pytest.raises(K.DiLuarJangkauan):
        K.ik((0.0, 0.0, 0.46))


def test_ik_terlalu_dekat_geometris():
    # 0.03 m dari bahu < |L2 - L3| = 0.05 m
    with pytest.raises(K.DiLuarJangkauan, match='lebih dekat'):
        K.ik((0.03, 0.0, K.L1))


def test_ik_terlalu_dekat_karena_batas_q3():
    # 0.08 m dari bahu: terjangkau geometris (|q3| ~ 2.82) tapi |q3| <= 2.6
    p = (0.08, 0.0, K.L1)
    assert all(abs(s.q[2]) > 2.6 for s in K.ik_semua(p))
    with pytest.raises(K.DiLuarBatasSendi, match='jangkauan minimum'):
        K.ik(p)


def test_ik_batas_bahu():
    # titik jauh di bawah bahu: butuh q2 < -0.5 untuk semua konfigurasi
    p = (0.10, 0.0, -0.15)
    semua = K.ik_semua(p)
    assert semua and not any(s.dalam_batas for s in semua)
    with pytest.raises(K.DiLuarBatasSendi):
        K.ik(p)


def test_ik_jangkauan_maksimum_tepat():
    p = (K.JANGKAU_MAKS, 0.0, K.L1)
    semua = K.ik_semua(p)
    depan = [s for s in semua if s.bahu == 'depan']
    assert len(depan) == 1                      # siku atas = siku bawah, digabung
    assert depan[0].q == pytest.approx((0, 0, 0), abs=1e-6)
    assert depan[0].siku == 'lurus'
    assert K.ik(p).q == depan[0].q
    assert K.cek_singularitas(depan[0].q)


def test_ik_di_sumbu_z_pakai_q1_ref():
    p = (0.0, 0.0, 0.30)
    s = K.ik(p, q_ref=(0.7, 1.0, 0.5))
    assert s.q[0] == pytest.approx(0.7)
    assert K.fk(s.q) == pytest.approx(p, abs=1e-9)
    assert any('sumbu z' in t for t in K.cek_singularitas(s.q))


def test_solusi_belakang_pose_fisik_sama():
    """(q1+pi, pi-q2, -q3) menempatkan siku dan ujung di titik yang sama dengan
    solusi depan berlabel siku sama."""
    n = 0
    for q in q_acak(500):
        p = K.fk(q)
        if math.hypot(p[0], p[1]) < 1e-3 or abs(math.sin(q[2])) < 1e-3:
            continue
        semua = K.ik_semua(p)
        depan = {s.siku: s for s in semua if s.bahu == 'depan'}
        for b in (s for s in semua if s.bahu == 'belakang'):
            d = depan[b.siku]
            assert K.posisi_siku(b.q) == pytest.approx(K.posisi_siku(d.q), abs=1e-12)
            assert K.bungkus_sudut(b.q[0] - d.q[0] - math.pi) == pytest.approx(0, abs=1e-9)
            assert b.q[1] == pytest.approx(K.bungkus_sudut(math.pi - d.q[1]), abs=1e-9)
            assert b.q[2] == pytest.approx(-d.q[2], abs=1e-9)
            n += 1
    assert n > 300
