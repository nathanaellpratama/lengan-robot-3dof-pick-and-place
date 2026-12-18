"""Cabang visual: potongan tampilan hanya berisi visual, tidak menutupi objek/stasiun, dan tekstur sesuai."""
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

from lengan_kinematika import kinematika as K
from lengan_kinematika import skala as SK
from lengan_pnp import konveyor as KV
from lengan_pnp import tampilan as TP
from lengan_pnp import tekstur as TX

MEDIA = Path(__file__).resolve().parents[1] / 'media'


@pytest.fixture(autouse=True)
def _tanpa_ament(monkeypatch):
    monkeypatch.setattr(TX, 'path', lambda nama: f'/media/{nama}.png')


def _visual(teks):
    return ET.fromstring(f'<link>{teks}</link>')


def test_hanya_visual_tanpa_fisika():
    semua = [TP.visual_kardus(0.03), TP.visual_lantai(), TP.visual_sel(), KV.visual_konveyor()]
    for t in semua:
        root = ET.fromstring(t) if t.startswith('<model') else _visual(t)
        for tag in ('collision', 'inertial', 'joint', 'sensor', 'plugin'):
            n = len(root.findall(f'.//{tag}'))
            # visual_konveyor membawa collision sabuk lama (tidak berubah, dicek sidik V0)
            if t.startswith('<model') and tag == 'collision':
                assert n == 4
            else:
                assert n == 0, (tag, t[:80])
    lk = ET.fromstring(KV.visual_konveyor())
    assert len(lk.findall('link')) == 1                         # tidak ada link baru


def test_nama_visual_unik():
    for t in (TP.visual_sel(), KV.visual_konveyor()):
        nama = re.findall(r'<visual name="([^"]+)"', t)
        assert len(nama) == len(set(nama))


def test_portal_tidak_menutupi_antrean_dan_stasiun():
    a = SK.nilai('sisi_kubus')
    for nama, s in KV.sabuk().items():
        c, u = s.kotak()
        masuk = nama.startswith('masuk')
        x_ujung = c[0] - u[0] / 2 if masuk else c[0] + u[0] / 2
        x0, x1 = TP.rentang_portal(x_ujung, -1 if masuk else 1)
        sx = s.stasiun[0]
        # objek: antrean awal (masuk) atau posisi paling jauh setelah digeser (keluar), n = 10
        for j in range(5):
            xo = sx - (j + 1) * KV.JARAK_OBJEK if masuk else sx + (j + 1) * KV.JARAK_OBJEK
            assert xo + a / 2 < x0 or xo - a / 2 > x1, (nama, j)
        assert not (x0 <= sx <= x1)
        # portal di luar sapuan lengan (jangkau + gripper)
        assert min(abs(x0), abs(x1)) > K.JANGKAU_MAKS + 0.05 * SK.S


def test_ukuran_portal_skala4_sesuai_prompt():
    # tebal rumah 0.4 m pada skala 4; bukaan 1.25 x lebar sabuk, tinggi 2 x kubus (dalam fungsi)
    assert TP.PORTAL_TEBAL * 4 == pytest.approx(0.4)


def test_pagar_di_luar_sapuan_dan_tidak_menutupi_sabuk():
    jangkau = K.JANGKAU_MAKS / SK.S + 0.03          # skala 1, + gripper
    assert TP.PAGAR_Y > jangkau and TP.PAGAR_X > jangkau
    # pagar samping (x = +-PAGAR_X, y dari PAGAR_Y_SAMPING) tidak menumpuk sabuk atas
    for s in KV.sabuk().values():
        c, u = s.kotak()
        tepi = (c[1] + u[1] / 2) / SK.S
        assert TP.PAGAR_Y_SAMPING > tepi


def test_tekstur_cocok_geometri_dan_berkas():
    assert TX.BAHAYA_GARIS == round(TP.rasio_garis_bahaya())
    assert subprocess_free_cek() == 0


def subprocess_free_cek():
    gagal = 0
    for nama, f in TX.TEKSTUR.items():
        data = TX.png(f())
        p = MEDIA / f'{nama}.png'
        gagal += not (p.exists() and p.read_bytes() == data and len(data) < TX.BATAS_BYTE)
    return gagal


def test_jaring_beralpha_dan_lubang_tembus():
    a = np.asarray(TX.jaring())[..., 3]
    assert 0.3 < (a == 0).mean() < 0.9                 # sebagian besar lubang


def test_kedalaman_lantai_dari_parameter():
    # pass visual kedua A1: lantai visual turun h, sabuk tidak bergeser
    assert TP.SABUK_ATAS * SK.S == pytest.approx(KV.H_SABUK)
    assert TP.DALAM_MIN <= TP.DALAM <= TP.DALAM_MAKS
    assert TP.DALAM == pytest.approx(min(max(0.85 / 4 - TP.SABUK_ATAS, 0.3 / 4), 0.7 / 4))
    assert TP.z_lantai() == pytest.approx(-TP.DALAM * SK.S)
    # pedestal: dari lantai baru sampai z = 0 (bawah pelat dasar lengan), tanpa fisika
    v = _visual(''.join(TP.visual_pedestal()))
    zs = []
    for e in v.findall('visual'):
        x, y, z = (float(a) for a in e.find('pose').text.split()[:3])
        box = e.find('geometry/box/size')
        h = float(box.text.split()[2]) if box is not None else float(e.find('geometry/cylinder/length').text)
        zs += [z - h / 2, z + h / 2]
    assert min(zs) == pytest.approx(TP.z_lantai())
    assert max(zs) == pytest.approx(0.0, abs=1e-12)
