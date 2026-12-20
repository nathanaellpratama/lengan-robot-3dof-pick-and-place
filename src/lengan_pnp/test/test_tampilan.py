"""Cabang visual: potongan tampilan hanya berisi visual, tidak menutupi objek/stasiun, dan tekstur sesuai."""
import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

from lengan_kinematika import kinematika as K
from lengan_kinematika import skala as SK
from lengan_pnp import konveyor as KV
from lengan_pnp import tampilan as TP
from lengan_pnp import tata_letak as TL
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
    a = TP.ukuran_kardus_visual(SK.nilai('sisi_kubus'))[0]      # lebar kardus VISUAL (A4), >= fisik
    assert a >= SK.nilai('sisi_kubus')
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


def test_pagar_di_luar_sapuan_dengan_bukaan_sabuk():
    # pass visual kedua A3: tiga sisi, sisi kiri/kanan dilalui sabuk lewat bukaan
    jangkau = K.JANGKAU_MAKS / SK.S + 0.03          # skala 1, + gripper
    assert TP.PAGAR_Y > jangkau and TP.PAGAR_X > jangkau and -TP.PAGAR_Y_DEPAN > jangkau
    a = SK.nilai('sisi_kubus') / SK.S
    sabuk = list(KV.sabuk().values())
    assert sorted({round(s.pusat[1] / SK.S, 5) for s in sabuk}) == pytest.approx(sorted(TP.SABUK_Y), abs=1e-5)
    assert KV.LEBAR / SK.S == pytest.approx(TP.SABUK_LEBAR)
    bays = TP.bay_pagar()
    for sisi in ('kiri', 'kanan'):
        bukaan = [(u0, u1) for u0, u1, j in bays[sisi] if j == 'bukaan']
        assert len(bukaan) == 2
        for s in sabuk:
            c, u = s.kotak()
            if (c[0] < 0) != (sisi == 'kiri'):
                continue
            x0, x1 = (c[0] - u[0] / 2) / SK.S, (c[0] + u[0] / 2) / SK.S
            assert x0 < -TP.PAGAR_X < x1 or x0 < TP.PAGAR_X < x1      # pagar memotong sabuk
            y0, y1 = (c[1] - u[1] / 2) / SK.S, (c[1] + u[1] / 2) / SK.S
            assert any(b0 < y0 and y1 < b1 and b1 - b0 < 1.3 * (y1 - y0) for b0, b1 in bukaan)
            # stasiun dan sapuan di dalam pagar, portal di luar
            assert abs(s.stasiun[0]) / SK.S < TP.PAGAR_X
            masuk = s.nama.startswith('masuk')
            p0, p1 = TP.rentang_portal(c[0] - u[0] / 2 if masuk else c[0] + u[0] / 2, -1 if masuk else 1)
            assert min(abs(p0), abs(p1)) / SK.S > TP.PAGAR_X
    # palang atas bukaan di atas bukaan portal (2 x kubus di atas sabuk)
    assert TP.BUKAAN_ATAS > TP.SABUK_ATAS + 2 * a
    # tinggi pagar: sekitar 1.9 m x s/4 dan minimal 0.3 m x s/4 di atas titik tertinggi lengan
    assert TP.Z_LENGAN_MAKS >= 0.2904
    assert TP.PAGAR_TINGGI >= 1.9 / 4 and TP.PAGAR_TINGGI - TP.DALAM >= TP.Z_LENGAN_MAKS + 0.3 / 4 - 1e-12
    # depan terbuka: tidak ada visual pagar di y < PAGAR_Y_DEPAN - 0.05 (skala 1)
    for e in _visual(''.join(TP.visual_pagar())).findall('visual'):
        y = float(e.find('pose').text.split()[1]) / SK.S
        assert y > TP.PAGAR_Y_DEPAN - 0.05, e.get('name')


def test_tekstur_cocok_geometri_dan_berkas():
    assert TX.BAHAYA_GARIS == round(TP.rasio_garis_bahaya())
    assert subprocess_free_cek() == 0


def subprocess_free_cek():
    gagal = 0
    for nama, f in TX.semua_tekstur().items():
        data = TX.png(f())
        p = MEDIA / f'{nama}.png'
        gagal += not (p.exists() and p.read_bytes() == data and len(data) < TX.BATAS_BYTE)
    return gagal


def test_jaring_beralpha_dan_lubang_tembus():
    a = np.asarray(TX.jaring(10, 18))[..., 3]
    assert 0.3 < (a == 0).mean() < 0.9                 # sebagian besar lubang


def _rot(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def _titik_stl(uri):
    """Titik-titik mesh pustaka (n x 3) dari berkas STL sumber di lengan_description/meshes."""
    p = Path(__file__).resolve().parents[2] / 'lengan_description' / 'meshes' / Path(uri).name
    b = p.read_bytes()
    n = int(np.frombuffer(b[80:84], np.uint32)[0])
    rec = np.frombuffer(b[84:84 + 50 * n], np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]))
    return rec['v'].reshape(-1, 3).astype(float)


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
        uri = e.find('geometry/mesh/uri')
        if uri is not None:                       # malam D7: mesh pustaka, batas z dari STL (skala + rotasi)
            rpy = [float(a) for a in e.find('pose').text.split()[3:6]]
            sk = np.array([float(a) for a in e.find('geometry/mesh/scale').text.split()])
            zz = (_titik_stl(uri.text) * sk) @ _rot(*rpy).T
            zs += [z + zz[:, 2].min(), z + zz[:, 2].max()]
            continue
        h = float(box.text.split()[2]) if box is not None else float(e.find('geometry/cylinder/length').text)
        zs += [z - h / 2, z + h / 2]
    assert min(zs) == pytest.approx(TP.z_lantai())
    assert max(zs) == pytest.approx(0.0, abs=1e-12)


def test_kardus_visual_lebih_besar_tanpa_menembus_telapak_dan_jari():
    # A4: visual lebih lebar 5/3, alas sejajar alas collision, sisi atas tetap di bawah telapak gripper
    import yaml
    from lengan_pnp import gripper as GR
    from lengan_pnp import misi as MI
    a = SK.nilai('sisi_kubus')
    w, t = TP.ukuran_kardus_visual(a)
    assert w == pytest.approx(5 / 3 * a) and a < t <= w
    assert (MI.TINGGI_CENGKERAM - MI.A / 2) / SK.S == pytest.approx(TP.CELAH_ATAS_KUBUS)
    cfg = yaml.safe_load(GR._path_cfg().read_text())
    assert cfg['telapak']['tebal'] == pytest.approx(TP.TEBAL_TELAPAK)
    assert cfg['visual']['jarak_dalam_jari'] == pytest.approx(TP.jarak_dalam_jari_visual())
    # saat dipegang: atas kardus visual (z relatif tool0) di bawah telapak, lakban juga
    v = _visual(TP.visual_kardus(a))
    atas = max(float(e.find('pose').text.split()[2]) + float(e.find('geometry/box/size').text.split()[2]) / 2
               for e in v.findall('visual'))
    bawah = min(float(e.find('pose').text.split()[2]) - float(e.find('geometry/box/size').text.split()[2]) / 2
                for e in v.findall('visual') if e.get('name') == 'visual')
    assert bawah == pytest.approx(-a / 2)                           # alas sejajar collision
    z_atas_rel_tool0 = atas - MI.TINGGI_CENGKERAM                   # pusat kubus = tool0 - TINGGI_CENGKERAM
    assert z_atas_rel_tool0 < -SK.panjang(TP.TEBAL_TELAPAK)
    # jari visual tidak memotong kardus visual
    assert cfg['visual']['jarak_dalam_jari'] * SK.S > w


def test_cahaya_satu_pemberi_bayangan_dan_pbr_terbatas():
    # A6: hanya matahari yang memberi bayangan; lampu tambahan tanpa bayangan; metalness dibatasi
    import re
    from pathlib import Path
    from ament_index_python.packages import get_package_share_directory
    from lengan_pnp import tata_letak as TL
    dasar = (Path(get_package_share_directory('lengan_gazebo')) / 'worlds' / 'lengan.sdf').read_text()
    gui = '<!-- GUI plugins --><plugin><camera_pose>0 0 0 0 0 0</camera_pose></plugin>'
    w = TL.sdf_world(dasar, gui, TL.pose_kamera(*TL.POSE_KAMERA['depan_miring']))
    lampu = re.findall(r'<light .*?</light>', w, flags=re.S)
    assert len(lampu) == 2 + len(TP.LAMPU_KERJA_U) + 1
    bayang = [x for x in lampu if '<cast_shadows>true</cast_shadows>' in x]
    assert len(bayang) == 1 and 'name="matahari"' in bayang[0]
    # bagian fisika world (di luar <light>, <gui>, <scene>, dan visual lantai) tidak berubah
    def fisika(t):
        t = re.sub(r'<light .*?</light>|<gui .*?</gui>|<scene>.*?</scene>|<visual .*?</visual>', '', t, flags=re.S)
        return re.sub(r'\s+', '', t)
    assert fisika(w) == fisika(dasar)
    for m in re.findall(r'<metalness>([^<]+)</metalness>', TP.visual_sel()):
        assert float(m) <= TP.LOGAM_MAKS


def test_visual4_garis_bahaya_dan_pagar_seimbang():
    # poles visual4 E1: garis bahaya = kotak kerja + margin sama; pagar = garis + jarak sama di tiga sisi
    from lengan_eksperimen import skenario as S
    assert TP.STASIUN_RHO == pytest.approx(KV.RHO / SK.S)
    assert TP.HOME == pytest.approx(tuple(S.HOME))
    mx, my = TL.MEJA_PUSAT[0] / SK.S, TL.MEJA_PUSAT[1] / SK.S
    sx, sy = TL.MEJA_UKURAN[0] / SK.S, TL.MEJA_UKURAN[1] / SK.S
    assert TP.MEJA_KOTAK == pytest.approx((mx - sx / 2, mx + sx / 2, my - sy / 2, my + sy / 2))
    for sk in TP.SKENARIO_SEL:
        g = TP.geometri_sel(sk)
        k, b = g['kerja'], g['bahaya']
        m = (k[0] - b[0], b[1] - k[1], k[2] - b[2], b[3] - k[3])
        assert m == pytest.approx((TP.BAHAYA_MARGIN,) * 4)
        d = (b[0] - g['x_kiri'], g['x_kanan'] - b[1], g['y_belakang'] - b[3], b[2] - g['y_depan'])
        assert d == pytest.approx((TP.PAGAR_JARAK + TP.BAHAYA_LEBAR / 2,) * 4)
    g = TP.geometri_sel('konveyor')
    assert g['bahaya'] == pytest.approx((-g['bahaya'][1], g['bahaya'][1], -g['bahaya'][1], g['bahaya'][1]))
    # semua stasiun + kardus visual di dalam kotak kerja
    w = TP.ukuran_kardus_visual(0.03)[0] / math.sqrt(2)
    for n in KV.STASIUN:
        x, y = (c / SK.S for c in KV.stasiun(n))
        assert abs(x) + w <= g['kerja'][1] + 1e-12 and abs(y) + w <= g['kerja'][3] + 1e-12


def test_visual4_dua_lampu_tumpuk_cermin():
    v = _visual(''.join(TP.visual_pagar())).findall('visual')
    pos = {e.get('name'): [float(x) for x in e.find('pose').text.split()[:3]] for e in v}
    for i in range(3):
        a, b = pos[TP.nama_menara('kanan', i)], pos[TP.nama_menara('kiri', i)]
        assert a[0] == pytest.approx(-b[0]) and a[1:] == pytest.approx(b[1:])


def test_visual4_pad_bingkai_di_yaw_diam():
    import xml.etree.ElementTree as ET
    root = ET.fromstring(KV.visual_konveyor())
    pos = {e.get('name'): [float(x) for x in e.find('pose').text.split()] for e in root.iter('visual')}
    for n in KV.STASIUN:
        sx, sy = KV.stasiun(n)
        p = [pos[KV.nama_pad(n, k)] for k in range(4)]
        assert np.mean([q[0] for q in p]) == pytest.approx(sx, abs=1e-9)
        assert np.mean([q[1] for q in p]) == pytest.approx(sy, abs=1e-9)
        assert abs(math.degrees(KV.yaw_pad(n))) == pytest.approx(35.0, abs=1e-6)
