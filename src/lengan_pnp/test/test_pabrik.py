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
    """[(nama, titik n x 3 dalam meter dunia)] per potongan benda, bidang, garis, dan visual lantai pabrik."""
    out = []
    z0 = np.array([0, 0, TP.z_lantai()])
    r = SK.S / PM.S_NYATA
    for b in PB.susunan(skenario):
        if 'kelompok' in b:
            R, d = PM._rot(0, 0, b['yaw']), np.array([b['x'], b['y'], b['z']])
            for L in PM.kelompok(b['kelompok']).values():
                out += [('pabrik_' + b['nama'], (v @ R.T + d) * r + z0) for v, _ in L]
        else:
            out.append(('pabrik_' + b['nama'], PB.titik_bidang(b) * r + z0))
    out += [('pabrik_garis', np.array([(a, b, z) for a in (x0, x1) for b in (y0, y1)]) * r + z0)
            for x0, x1, y0, y1, z in PB.garis_lantai()]
    for t in PB.visual_lantai_pabrik(skenario):
        v = ET.fromstring(t)
        p = [float(x) for x in v.findtext('pose').split()]
        a, b = (float(x) / 2 for x in v.findtext('geometry/plane/size').split())
        out.append((v.get('name'), np.array([[i * a, j * b, 0] for i in (-1, 1) for j in (-1, 1)]) + p[:3]))
    return out


def _titik_obj(path):
    return np.array([[float(x) for x in b.split()[1:]] for b in Path(path).read_text().splitlines() if b[:2] == 'v '])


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
    assert {p.stem for p in MEDIA.glob('*.obj')} == set(data)
    for nama, b in data.items():
        assert (MEDIA / f'{nama}.obj').read_bytes() == b, f'{nama}: jalankan python3 -m lengan_pnp.pabrik_mesh --tulis'
        assert len(b) < PM.BATAS_BYTE
    dipakai = {b for k in PM.KELOMPOK for b in PM.kelompok(k)}
    assert dipakai <= set(PM.PALET) and len(PM.PALET) <= PM.LEBAR_PALET


def test_mesh_terpasang_sama_dengan_susunan(potongan):
    """Yang dimuat Gazebo (visual -> berkas OBJ x skala + pose) menempati kotak yang sama dengan susunan()."""
    sk, P = potongan
    T = []
    for v in ET.fromstring(f'<a>{PB.visual_pabrik(sk)}</a>').findall('visual'):
        uri = v.findtext('geometry/mesh/uri')
        if uri:
            p = np.array([float(x) for x in v.findtext('pose').split()])
            assert not p[3:].any()
            T.append(_titik_obj(uri) * float(v.findtext('geometry/mesh/scale').split()[0]) + p[:3])
    T = np.concatenate(T)
    S = np.concatenate([v for n, v in P if n not in ('pabrik_zona_sel', 'pabrik_teks_lantai')])
    assert np.allclose(T.min(0), S.min(0), atol=1e-5) and np.allclose(T.max(0), S.max(0), atol=1e-5)
    assert np.allclose(np.unique(np.round(T, 3), axis=0).mean(0), np.unique(np.round(S, 3), axis=0).mean(0), atol=2e-3)


def test_atlas_tanda_tidak_tumpang():
    from lengan_pnp import tekstur as TX
    K = [TX.kotak_tanda(n) for n in TX.ATLAS]
    W, H = TX.UKURAN_ATLAS
    for i, a in enumerate(K):
        assert min(a) > 0 and max(a) < 1
        for b in K[i + 1:]:
            assert max(b[0] - a[2], a[0] - b[2]) * W >= 7.9 or max(b[1] - a[3], a[1] - b[3]) * H >= 7.9


def test_palet_warna_per_bahan():
    """Titik uv tiap bahan jatuh di petaknya sendiri dan warnanya (sRGB -> linear) = warna bahan."""
    from lengan_pnp import tekstur as TX
    a = np.asarray(TX.PALET['palet_warna']()) / 255
    lin = np.where(a <= 0.04045, a / 12.92, ((a + 0.055) / 1.055) ** 2.4)
    for b, m in PM.BAHAN.items():
        u, v = PM.uv_bahan(b)
        assert np.allclose(lin[int(v * a.shape[0]), int(u * a.shape[1])], m['rgb'], atol=0.006), b


def test_jumlah_visual_kecil():
    """Memori GUI tumbuh dengan jumlah panggilan gambar (L11): pabrik <= 12 visual."""
    for sk in SKENARIO:
        assert PB.visual_pabrik(sk).count('<visual ') <= 12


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
    # visual6: hanya lampu terarah (lampu titik/sorot berkedip di driver d3d12), tanpa kotak seleksi putih
    assert all(x.startswith('<light type="directional"') for x in lampu)
    assert 'SelectEntities' not in plugin(r) and 'SelectEntities' in plugin(gui)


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


def test_bayangan_hanya_dimatikan_untuk_detail_kecil():
    """ringankan_bayangan: selain tag cast_shadows teks sama persis; benda besar dan jaring pagar tetap berbayang."""
    t = TP.visual_sel('konveyor') + KV.visual_konveyor()
    r = TP.ringankan_bayangan(t)
    mati = '<cast_shadows>false</cast_shadows>'
    assert r.replace(mati, '') == t.replace(mati, '')
    V = re.findall(r'<visual name=.*?</visual>', r, flags=re.S)
    tanpa = [v for v in V if mati in v]
    assert len(tanpa) > 0.5 * len(V)
    for v in tanpa:
        assert 'jaring_' not in v
        m = re.search(r'<box><size>([^<]+)</size>', v)
        if m:
            u = sorted(float(x) / SK.S for x in m[1].split())
            assert u[2] < TP.BAYANGAN_MIN or (u[0] < TP.STRIP_TEBAL and u[1] < TP.STRIP_LEBAR)
