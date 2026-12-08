"""Unit test validasi fisik (lantai dan tabrakan kolom/alas)."""
import math

import numpy as np
import pytest

from lengan_kinematika import kinematika as K
from lengan_kinematika import validasi as V

rng = np.random.default_rng(3)


# ------------------------------------------------------------ geometri dasar

def test_z_terendah_silinder():
    # mendatar: tepi bawah = z sumbu - r
    assert V.z_terendah_silinder((0, 0, 0.1), (0.2, 0, 0.1), 0.02) == pytest.approx(0.08)
    # tegak ke bawah: tutup datar, titik terendah = ujung sumbu
    assert V.z_terendah_silinder((0, 0, 0.1), (0, 0, 0.0), 0.02) == pytest.approx(0.0)
    # miring 45 derajat turun
    a, b = np.array([0, 0, 0.2]), np.array([0.1, 0, 0.1])
    assert V.z_terendah_silinder(a, b, 0.02) == pytest.approx(0.1 - 0.02 * math.sqrt(0.5))


def test_z_terendah_silinder_vs_sampel_permukaan():
    """Bandingkan dengan sampel titik pada tepi kedua tutup silinder."""
    for _ in range(200):
        a, b = rng.uniform(-0.3, 0.3, 3), rng.uniform(-0.3, 0.3, 3)
        r = rng.uniform(0.005, 0.03)
        u = (b - a) / np.linalg.norm(b - a)
        e1 = np.cross(u, [1, 0, 0] if abs(u[0]) < 0.9 else [0, 1, 0])
        e1 /= np.linalg.norm(e1)
        e2 = np.cross(u, e1)
        sudut = np.linspace(0, 2 * np.pi, 3601)
        tepi = np.cos(sudut)[:, None] * e1 + np.sin(sudut)[:, None] * e2
        z_sampel = min((a + r * tepi)[:, 2].min(), (b + r * tepi)[:, 2].min())
        assert V.z_terendah_silinder(a, b, r) == pytest.approx(z_sampel, abs=1e-7)


def test_jarak_titik_silinder_tegak():
    R, H = 0.03, 0.10
    assert V.jarak_titik_silinder_tegak((0.01, 0, 0.05), R, H) == 0.0       # di dalam
    assert V.jarak_titik_silinder_tegak((0.05, 0, 0.05), R, H) == pytest.approx(0.02)
    assert V.jarak_titik_silinder_tegak((0, 0, 0.13), R, H) == pytest.approx(0.03)
    assert V.jarak_titik_silinder_tegak((0.06, 0, 0.14), R, H) == pytest.approx(0.05)


def test_jarak_segmen_vs_sampel():
    for _ in range(300):
        a, b = rng.uniform(-0.3, 0.3, 3), rng.uniform(-0.3, 0.3, 3)
        t = np.linspace(0, 1, 20001)
        sampel = min(V.jarak_titik_silinder_tegak(a + ti * (b - a), 0.03, 0.10) for ti in t[::20])
        hasil = V.jarak_segmen_silinder_tegak(a, b, 0.03, 0.10)
        assert hasil <= sampel + 1e-12
        assert hasil == pytest.approx(sampel, abs=2e-4)  # sampel kasar (1001 titik)


# ------------------------------------------------------------ lantai

def test_lantai_pose_terentang():
    z, pel = V.cek_lantai((0, 0, 0))
    assert z['link2'] == pytest.approx(K.L1 - K.R2)
    assert z['link3'] == pytest.approx(K.L1 - K.R3)
    assert pel == []


def test_lantai_ujung_dan_link3_menembus():
    # lengan bawah tegak ke bawah dari siku di z = L1: ujung di z = L1 - L3 = -0.05
    z, pel = V.cek_lantai((0, 0, -math.pi / 2))
    assert z['ujung'] == pytest.approx(-0.05)
    assert z['link3'] == pytest.approx(-0.05)   # tegak: tutup datar, tidak dikurangi r
    assert {p.split()[0] for p in pel} == {'ujung', 'link3'}


def test_lantai_link2_menembus_karena_radius():
    # q2 = -0.5: siku di z = 4.1 mm (di atas lantai) tetapi badan link2 menembus
    z, pel = V.cek_lantai((0, -0.5, 0.5))
    assert z['siku'] == pytest.approx(K.L1 + K.L2 * math.sin(-0.5))
    assert z['siku'] > 0
    assert z['link2'] == pytest.approx(z['siku'] - K.R2 * math.cos(0.5))
    assert any(p.startswith('link2') for p in pel)
    assert not any(p.startswith('siku') for p in pel)


def test_lantai_margin_siku():
    _, pel = V.cek_lantai((0, -0.5, 0.5), margin=0.005)
    assert any(p.startswith('siku') for p in pel)


def test_solusi_siku_bawah_demo_menembus_lantai():
    """Solusi 'depan, siku bawah' untuk target demo (0.20, 0.10, 0.15) membuat link2
    menembus lantai, walaupun sah secara matematis dan batas sendi."""
    sol = K.ik((0.20, 0.10, 0.15), 'bawah')
    assert sol.siku == 'bawah' and sol.dalam_batas
    h = V.validasi(sol.q)
    assert not h.aman and h.z_min['link2'] < 0
    assert V.validasi(K.ik((0.20, 0.10, 0.15), 'atas').q).aman


# ------------------------------------------------------------ kolom dan alas

def test_kolom_link3_mendatar_di_atas_kolom():
    # link3 mendatar menunjuk balik ke sumbu z, di atas puncak kolom
    q2 = 0.6
    q = (0, q2, math.pi - q2)
    z_siku = K.L1 + K.L2 * math.sin(q2)
    celah, _, pel = V.cek_tabrakan_kolom(q)
    assert celah == pytest.approx(z_siku - K.L1 - K.R3, abs=1e-9)
    assert pel == []


def test_kolom_link3_mendatar_menembus_kolom():
    # link3 mendatar di bawah puncak kolom, ujungnya masuk ke kolom (di luar batas q3,
    # tetapi validasi geometri tidak bergantung pada batas sendi)
    q2 = -0.3
    q = (0, q2, math.pi - q2)
    celah, _, pel = V.cek_tabrakan_kolom(q)
    assert celah == pytest.approx(K.L2 * math.cos(q2) - K.L3 - K.R1 - K.R3, abs=1e-9)
    assert celah < 0 and any('kolom' in p for p in pel)


def test_kolom_tabrakan_dalam_batas_sendi():
    q = (0.0, -0.46, -2.6)
    assert K.dalam_batas(q)
    h = V.validasi(q)
    assert h.celah_kolom < 0
    assert any('kolom' in p for p in h.pelanggaran)


def test_kolom_simetri_putar_q1():
    for q in np.column_stack([rng.uniform(-0.5, 2.6, 50), rng.uniform(-2.6, 2.6, 50)]):
        h0 = V.validasi((0.0, *q))
        h1 = V.validasi((rng.uniform(-math.pi, math.pi), *q))
        assert h0.celah_kolom == pytest.approx(h1.celah_kolom, abs=1e-9)
        assert h0.z_min == pytest.approx(h1.z_min, abs=1e-12)


# ------------------------------------------------------------ ik_aman

def test_ik_aman_pilih_siku_atas_bila_bawah_menabrak():
    s = V.ik_aman((0.20, 0.10, 0.15), 'bawah')
    assert s.siku == 'atas' and V.validasi(s.q).aman


def test_ik_aman_tolak_ujung_di_lantai():
    p = (0.20, 0.0, 0.0)
    K.ik(p)  # matematis tetap ada solusi dalam batas sendi
    with pytest.raises(V.TabrakanFisik):
        V.ik_aman(p)


def test_ik_aman_teruskan_error_jangkauan():
    with pytest.raises(K.DiLuarJangkauan):
        V.ik_aman((0.40, 0.0, 0.10))
    with pytest.raises(K.DiLuarBatasSendi):
        V.ik_aman((0.10, 0.0, -0.15))


def test_ik_aman_hasil_selalu_aman():
    n = 0
    for _ in range(400):
        p = (rng.uniform(-0.35, 0.35), rng.uniform(-0.35, 0.35), rng.uniform(0.0, 0.4))
        try:
            s = V.ik_aman(p, margin=0.002)
        except K.IKError:
            continue
        assert V.validasi(s.q, margin=0.002).aman
        assert K.fk(s.q) == pytest.approx(p, abs=1e-9)
        n += 1
    assert n > 50


def test_lantai_tepat_nol_bukan_tabrakan():
    # lengan bawah tegak ke bawah, ujung tepat di z = 0 (galat pembulatan ~1e-17)
    q2 = math.asin((K.L3 - K.L1) / K.L2)  # siku di z = L3, link3 tegak ke bawah
    q = (0.0, q2, -math.pi / 2 - q2)
    z, pel = V.cek_lantai(q)
    assert z['ujung'] == pytest.approx(0.0, abs=1e-12)
    assert z['link3'] == pytest.approx(0.0, abs=1e-12)
    assert pel == []
