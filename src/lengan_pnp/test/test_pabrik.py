"""Cabang visual5: lingkungan pabrik hanya visual, tidak masuk ruang gerak, berkas = generator, GUI ringkas."""
import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

from lengan_kinematika import kinematika as K
from lengan_kinematika import skala as SK
from lengan_pnp import konveyor as KV
from lengan_pnp import pabrik as PB
from lengan_pnp import pabrik_mesh as PM
from lengan_pnp import sel_rviz as SR
from lengan_pnp import tampilan as TP
from lengan_pnp import tata_letak as TL

MEDIA = Path(__file__).resolve().parents[1] / 'media' / 'pabrik'
SKENARIO = ('konveyor', 'meja')


def _potongan(skenario):
    """[(nama visual, titik n x 3 dalam meter dunia)] per potongan mesh dan bidang visual pabrik."""
    out = []
    isi = {k: f() for k, f in PM.KELOMPOK.items()}
    for v in ET.fromstring(f'<a>{PB.visual_pabrik(skenario)}</a>').findall('visual'):
        nama = v.get('name')
        p = [float(x) for x in v.findtext('pose').split()]
        R = SR._rpy_ke_mat(*p[3:])
        uri = v.findtext('geometry/mesh/uri')
        if uri:
            kel, bahan = Path(uri).stem.split('-')
            for vv, _ in isi[kel].isi[bahan]:
                out.append((nama, vv / PM.S_NYATA * SK.S @ R.T + p[:3]))
        else:
            n = [float(x) for x in v.findtext('geometry/plane/normal').split()]
            a, b = (float(x) / 2 for x in v.findtext('geometry/plane/size').split())
            sudut = np.array([[i * a, j * b, 0] for i in (-1, 1) for j in (-1, 1)])
            out.append((nama, sudut @ (R @ SR._z_ke(n)).T + p[:3]))
    return out


@pytest.fixture(scope='module', params=SKENARIO)
def potongan(request):
    return request.param, _potongan(request.param)


def test_hanya_visual_dan_nama_unik():
    for sk in SKENARIO:
        t = PB.visual_pabrik(sk)
        assert {e.tag for e in ET.fromstring(f'<a>{t}</a>')} == {'visual'}
        for tag in ('collision', 'inertial', '<joint', '<link', '<model', 'sensor', 'plugin', '<light'):
            assert tag not in t
        nama = re.findall(r'<visual name="([^"]+)"', TP.visual_lantai() + TP.visual_sel(sk) + t)
        assert len(nama) == len(set(nama))


def test_berkas_mesh_sama_dengan_generator():
    data = PM.semua()
    assert {p.stem for p in MEDIA.glob('*.stl')} == set(data)
    for nama, b in data.items():
        assert (MEDIA / f'{nama}.stl').read_bytes() == b, f'{nama}: jalankan python3 -m lengan_pnp.pabrik_mesh --tulis'
        assert len(b) < PM.BATAS_BYTE
    assert set(PB.BAHAN) >= {b for k in PM.KELOMPOK for b in PB.daftar_bahan(k)}


def test_di_luar_ruang_gerak_lengan(potongan):
    """Tidak ada titik di dalam silinder sapuan lengan + gripper (z >= 0; lengan tidak pernah di bawah z = 0)."""
    _, P = potongan
    R = K.JANGKAU_MAKS + SK.panjang(0.05)
    for nama, v in P:
        lo, hi = v.min(0), v.max(0)
        d = np.hypot(max(lo[0], -hi[0], 0.0), max(lo[1], -hi[1], 0.0))      # jarak sumbu ke kotak batas
        assert d > R or hi[2] < 0.0, (nama, lo, hi)


def test_di_luar_jalur_kardus_dan_sabuk():
    a = max(TP.ukuran_kardus_visual(SK.nilai('sisi_kubus')))
    kotak = []
    for s in KV.sabuk().values():
        c, u = s.kotak_terus()
        kotak.append((c[0] - u[0] / 2, c[0] + u[0] / 2, c[1] - u[1] / 2, c[1] + u[1] / 2, 0.0, KV.H_SABUK + 1.5 * a))
    for nama, v in _potongan('konveyor'):
        lo, hi = v.min(0), v.max(0)
        for x0, x1, y0, y1, z0, z1 in kotak:
            tumpang = min(hi[0], x1) - max(lo[0], x0), min(hi[1], y1) - max(lo[1], y0), min(hi[2], z1) - max(lo[2], z0)
            assert min(tumpang) <= 1e-9, (nama, tumpang)


def test_di_atas_lantai_dan_di_dalam_gedung(potongan):
    _, P = potongan
    r = SK.S / PM.S_NYATA
    for nama, v in P:
        assert v[:, 2].min() >= TP.z_lantai() - 1e-9, nama
        assert np.abs(v[:, 0]).max() <= PM.X_DINDING * r + 1e-6 and v[:, 1].max() <= PM.Y_BELAKANG * r + 1e-6, nama
        assert v[:, 1].min() >= PM.Y_DEPAN * r - 0.22 * r, nama                        # depan tanpa dinding


def test_hanya_perlengkapan_tertentu_di_dalam_pagar(potongan):
    sk, P = potongan
    g = TP.geometri_sel(sk)
    boleh = ('pabrik_zona_sel', 'pabrik_kabel', 'pabrik_tirai')
    if sk == 'konveyor':
        boleh += ('pabrik_motor',)
    e = SK.panjang(0.006)                                                       # setengah tiang pagar
    x0, x1, y0, y1 = (SK.panjang(g[k]) for k in ('x_kiri', 'x_kanan', 'y_depan', 'y_belakang'))
    for nama, v in P:
        lo, hi = v.min(0), v.max(0)
        di_dalam = hi[0] > x0 - e and lo[0] < x1 + e and hi[1] > y0 - e and lo[1] < y1 + e
        if di_dalam and lo[2] < SK.panjang(TP.PAGAR_TINGGI - TP.DALAM):
            assert nama.startswith(boleh), (nama, lo, hi)


def test_depan_dan_atas_sel_terbuka(potongan):
    """Tidak ada bangunan di antara kamera depan/atas dan sel: rangka atap hanya di belakang pagar."""
    sk, P = potongan
    yb = SK.panjang(TP.geometri_sel(sk)['y_belakang'])
    for nama, v in P:
        if nama.startswith('pabrik_bangunan') and np.abs(v[:, 0]).min() < 0.9 * PM.X_DINDING * SK.S / 4:
            assert v[:, 1].min() > yb, nama


def test_penanda_lampu_mati_dan_gui_ringkas():
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    dasar = (Path(get_package_share_directory('lengan_gazebo')) / 'worlds' / 'lengan.sdf').read_text()
    gui = (Path(get_package_prefix('gz_sim_vendor')) / 'opt/gz_sim_vendor/share/gz/gz-sim8/gui/gui.config').read_text()
    r = TL.gui_ringkas(gui)
    plugin = lambda t: re.findall(r'<plugin filename="([^"]+)"', t)                     # noqa: E731
    assert [p for p in plugin(gui) if p not in TL.GUI_DIBUANG] == plugin(r)
    for wajib in ('MinimalScene', 'GzSceneManager', 'InteractiveViewControl', 'WorldControl', 'WorldStats'):
        assert wajib in plugin(r)
    ET.fromstring('<a>' + re.sub(r'<\?xml[^>]*\?>', '', r) + '</a>')
    pose = TL.pose_kamera(*TL.POSE_KAMERA[TL.KAMERA_GUI])
    assert TL.gui_kamera(r, pose).count(pose) == 1
    w = TL.sdf_world(dasar, r, pose)
    lampu = re.findall(r'<light .*?</light>', w, flags=re.S)
    assert lampu and all('<visualize>false</visualize>' in x for x in lampu)


def test_kamera_awal_membingkai_sel():
    """Sudut-sudut pagar, puncak portal, lemari kontrol, dan operator terlihat di pose awal (fov 60 derajat)."""
    dari, ke = (np.array(a) * SK.S for a in TL.POSE_KAMERA[TL.KAMERA_GUI])
    f = (ke - dari) / np.linalg.norm(ke - dari)
    kn = np.cross(f, [0, 0, 1])
    kn /= np.linalg.norm(kn)
    at = np.cross(kn, f)
    q = SK.S / PM.S_NYATA
    zl = TP.z_lantai()
    xl, yl = PM.posisi_lemari('konveyor')
    T = [(sx * TP.PAGAR_X * SK.S, y * SK.S, z) for sx in (-1, 1) for y in (TP.PAGAR_Y, TP.PAGAR_Y_DEPAN)
         for z in (zl, zl + SK.panjang(TP.PAGAR_TINGGI + 0.07))]
    T += [(sx * 4.6 * q, sy * 0.9 * q, z) for sx in (-1, 1) for sy in (-1, 1) for z in (zl, zl + 1.9 * q)]
    T += [(q * (xl - 1.4), q * (yl - 0.9), zl), (q * (xl - 1.4), q * (yl - 0.9), zl + 1.8 * q)]
    aspek = 1180 / 800
    for t in T:
        d = np.array(t) - dari
        u, v = d @ kn / (d @ f) / math.tan(math.radians(30)), d @ at / (d @ f) / math.tan(math.radians(30)) * aspek
        assert abs(u) < 1 and abs(v) < 1, (t, u, v)
