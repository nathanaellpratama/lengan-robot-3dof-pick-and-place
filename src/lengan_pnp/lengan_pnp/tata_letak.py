"""Tata letak tahap 7: kubus, meja kerja (visual saja), zona ambil/letak. Tanpa ROS.

Titik ambil/letak = titik pick and place tahap 4-6 (lengan_eksperimen.skenario OBJEK, TUJUAN):
pusat kubus di (x, y) titik itu, alas kubus di lantai (z = 0), yaw = atan2(y, x) sehingga sisi
kubus sejajar arah radial (jari gripper berada di sisi tangensial).
Meja dan zona hanya visual: fisika tetap memakai lantai tahap 3 (z = 0).
"""
from __future__ import annotations

import math

from lengan_eksperimen import skenario as S
from lengan_kinematika import skala as SK
from lengan_pnp import pabrik as PB
from lengan_pnp import tampilan as TP

_p = SK.panjang                        # ukuran di bawah = skala 1, dikali s
SISI_KUBUS = SK.nilai('sisi_kubus')    # m (skala 1: 0.03)
NAMA_KUBUS = 'kubus'
TOPIK_POSE_KUBUS = f'/model/{NAMA_KUBUS}/pose'

# meja kerja (visual): permukaan atas 0.5 mm di atas lantai agar tidak berkedip dengan lantai
MEJA_PUSAT = (_p(0.15), 0.0)
MEJA_UKURAN = (_p(0.60), _p(0.80), _p(0.02))   # m
MEJA_ATAS = _p(0.0005)
ZONA_SISI = _p(0.05)                   # m, kotak penanda zona
ZONA_TEBAL = _p(0.0004)
LAJU_POSE = 1000                       # Hz, pose objek (rancangan tahap 7: 1 kHz)
# kamera dekat meja (skala 1): dari (0.62, -0.52, 0.40) ke (0.12, 0, 0.07), dikali s (pose awal tahap 7)
KAMERA_DARI = (0.62, -0.52, 0.40)
KAMERA_KE = (0.12, 0.0, 0.07)
# pose kamera bernama (cabang visual; skala 1, dikali s): (dari, ke). Ketiganya memuat seluruh sel
# (sabuk, portal, pagar). Dipakai argumen launch kamera:=<nama> dan foto_visual.
# Pass visual kedua (A6): sel kini lebih tinggi (lantai visual turun 0.175, pagar 0.545), jadi depan_miring
# mundur dan naik (sasaran turun ke tengah tinggi sel), samping dari kanan ATAS portal (pose lama
# (1.75, -0.62, 0.50) tertutup rumah portal keluar). Pose pass pertama ada di docs/laporan_visual2.md.
POSE_KAMERA = {
    'pabrik': ((1.42, -2.24, 0.98), (-0.105, 0.30, 0.13)),      # visual5: sel di tengah, gedung di latar
    'depan_miring': ((0.92, -1.48, 0.98), (0.0, 0.06, -0.05)),
    'atas': ((0.0, -0.02, 2.15), (0.0, 0.0, 0.0)),
    'samping': ((1.70, -0.30, 1.00), (0.0, 0.03, -0.02)),
    'meja': (KAMERA_DARI, KAMERA_KE),
    # malam D8: pose dekat (bukan bawaan; pilih dengan kamera:=<nama> atau konveyor --kamera <nama>)
    'dekat_lengan': ((0.10, -0.38, 0.18), (0.0, 0.0, 0.04)),
    'dekat_gripper': ((0.40, -0.10, 0.16), (0.30, 0.0, 0.11)),     # gripper di HOME
    'dekat_konveyor': ((-0.05, -0.40, 0.10), (-0.30, -0.14, -0.04)),
    'dekat_portal': ((-0.62, -0.40, 0.12), (-0.88, -0.14, 0.0)),
    'dekat_pagar': ((0.25, -0.85, 0.15), (0.60, -0.25, 0.0)),
}
KAMERA_GUI = 'pabrik'                  # pose awal jendela Gazebo (sel + gedung; sebelum visual5: depan_miring)
WARNA_MEJA = (0.55, 0.42, 0.28)
WARNA_AMBIL = (0.20, 0.70, 0.30)       # hijau
WARNA_LETAK = (0.15, 0.40, 0.85)       # biru
WARNA_KUBUS = TP.KARDUS                # kardus (cabang visual; sebelumnya merah)


def yaw_titik(p) -> float:
    return math.atan2(p[1], p[0])


def pose_kubus_awal(objek=S.OBJEK):
    """(x, y, z_pusat, yaw) kubus di zona ambil, alas di lantai."""
    return (objek[0], objek[1], SISI_KUBUS / 2, yaw_titik(objek))


def _warna(rgb):
    s = f'{rgb[0]} {rgb[1]} {rgb[2]} 1'
    return f'<material><ambient>{s}</ambient><diffuse>{s}</diffuse></material>'


def sdf_kubus(massa: float, nama: str = NAMA_KUBUS) -> str:
    """Kubus padat dinamis (collision kotak, gesekan bawaan) + PosePublisher pose model.
    Tampilan kardus + lakban hanya visual (tampilan.visual_kardus); collision dan massa tetap."""
    if massa <= 0:
        raise ValueError('massa kubus harus > 0 (kasus 0 kg = tanpa objek)')
    a, i = SISI_KUBUS, massa * SISI_KUBUS**2 / 6
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{nama}">
    <link name="badan">
      <inertial>
        <mass>{massa}</mass>
        <inertia><ixx>{i}</ixx><iyy>{i}</iyy><izz>{i}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>
      <collision name="collision"><geometry><box><size>{a} {a} {a}</size></box></geometry></collision>
      {TP.visual_kardus(a)}
    </link>
    <plugin filename="gz-sim-pose-publisher-system" name="gz::sim::systems::PosePublisher">
      <publish_link_pose>false</publish_link_pose>
      <publish_model_pose>true</publish_model_pose>
      <publish_collision_pose>false</publish_collision_pose>
      <publish_visual_pose>false</publish_visual_pose>
      <publish_nested_model_pose>false</publish_nested_model_pose>
      <use_pose_vector_msg>false</use_pose_vector_msg>
      <update_frequency>{LAJU_POSE}</update_frequency>
    </plugin>
  </model>
</sdf>"""


def _kotak_visual(nama, x, y, z, sx, sy, sz, yaw, rgb) -> str:
    return (f'<visual name="{nama}"><pose>{x} {y} {z} 0 0 {yaw}</pose>'
            f'<geometry><box><size>{sx} {sy} {sz}</size></box></geometry>{_warna(rgb)}</visual>')


def sdf_meja(objek=S.OBJEK, tujuan=S.TUJUAN) -> str:
    """Meja kerja + zona ambil (hijau) dan letak (biru). Statis, TANPA collision."""
    mx, my = MEJA_PUSAT
    sx, sy, sz = MEJA_UKURAN
    v = [_kotak_visual('meja', mx, my, MEJA_ATAS - sz / 2, sx, sy, sz, 0, WARNA_MEJA)]
    # kaki meja dan rangka bawah sampai lantai visual yang diturunkan (pass visual kedua, A1)
    zb, zl = MEJA_ATAS - sz, TP.z_lantai()
    tk, sisip = _p(0.03), _p(0.04)
    for i, (dx, dy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
        v.append(TP.kotak(f'meja_kaki{i}', mx + dx * (sx / 2 - sisip), my + dy * (sy / 2 - sisip), (zb + zl) / 2,
                          tk, tk, zb - zl, TP.WARNA_PEDESTAL, kasar=0.5, logam=0.3))
    for i, dy in enumerate((1, -1)):
        v.append(TP.kotak(f'meja_rangka_x{i}', mx, my + dy * (sy / 2 - sisip), zb - _p(0.02), sx - 2 * sisip,
                          _p(0.015), _p(0.04), TP.WARNA_PEDESTAL, kasar=0.5, logam=0.3))
    for i, dx in enumerate((1, -1)):
        v.append(TP.kotak(f'meja_rangka_y{i}', mx + dx * (sx / 2 - sisip), my, zb - _p(0.02), _p(0.015),
                          sy - 2 * sisip, _p(0.04), TP.WARNA_PEDESTAL, kasar=0.5, logam=0.3))
    for nama, p, rgb in (('zona_ambil', objek, WARNA_AMBIL), ('zona_letak', tujuan, WARNA_LETAK)):
        v.append(_kotak_visual(nama, p[0], p[1], MEJA_ATAS + ZONA_TEBAL / 2, ZONA_SISI, ZONA_SISI,
                               ZONA_TEBAL, yaw_titik(p), rgb))
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="meja">
    <static>true</static>
    <link name="link">
      {''.join(v)}
    </link>
  </model>
</sdf>"""


def kamera_dari_teks(teks: str) -> tuple:
    """'depan_miring' | 'x,y,z,x,y,z' | '' (bawaan KAMERA_GUI) -> (dari, ke) skala 1."""
    teks = (teks or KAMERA_GUI).strip()
    if teks in POSE_KAMERA:
        return POSE_KAMERA[teks]
    v = [float(x) for x in teks.split(',')]
    if len(v) != 6:
        raise ValueError(f'kamera: nama {sorted(POSE_KAMERA)} atau 6 angka, bukan {teks!r}')
    return tuple(v[:3]), tuple(v[3:])


def pose_kamera(dari=KAMERA_DARI, ke=KAMERA_KE) -> str:
    """'x y z roll pitch yaw' kamera GUI yang menghadap titik `ke` (keduanya skala 1, dikali s)."""
    c, t = [_p(x) for x in dari], [_p(x) for x in ke]
    d = [b - a for a, b in zip(c, t)]
    yaw = math.atan2(d[1], d[0])
    pitch = math.atan2(-d[2], math.hypot(d[0], d[1]))
    return f'{c[0]:.4f} {c[1]:.4f} {c[2]:.4f} 0 {pitch:.4f} {yaw:.4f}'


# --------------------------------------------------------------------------- jendela Gazebo (visual5, L3)
# Plugin GUI bawaan yang tidak dipakai menonton sel: toolbar bentuk/lampu, geser-putar, salin-tempel, Component
# Inspector, dan Entity Tree (mendesak panel kontrol ke luar layar). Bisa dibuka lagi dari menu titik tiga
# Gazebo, atau semuanya sekaligus dengan argumen launch gui_lengkap:=true.
# visual6 M2: SelectEntities juga dibuang. Klik di lantai/dinding memilih model `lantai` (yang memuat seluruh gedung),
# lalu plugin itu menggambar kotak garis putih sebesar gedung yang tidak hilang sampai klik di tempat kosong.
GUI_DIBUANG = ('Shapes', 'Lights', 'TransformControl', 'CopyPaste', 'ComponentInspector', 'EntityTree',
               'SelectEntities')
GUI_JENDELA = (1500, 860)
GUI_FOV = 60.0                         # derajat, sama dengan kamera foto (1.05 rad); bawaan Gazebo 90


def gui_ringkas(gui_config: str) -> str:
    """gui.config bawaan Gazebo tanpa GUI_DIBUANG, jendela GUI_JENDELA, sudut pandang GUI_FOV, tombol
    Screenshot dipindah ke pojok kiri atas. Plugin lain (kontrol waktu, statistik, panel) tidak disentuh."""
    import re
    t = gui_config
    for nama in GUI_DIBUANG:
        t, n = re.subn(rf'<plugin filename="{nama}".*?</plugin>\s*', '', t, flags=re.S)
        assert n == 1, nama
    i = t.index('<plugin filename="Screenshot"')
    j = t.index('</plugin>', i)
    b = re.sub(r'(key="[xy]" type="double">)[^<]*', r'\g<1>0', t[i:j])
    t = t[:i] + b + t[j:]
    t, n = re.subn(r'<width>.*?</width>\s*<height>.*?</height>',
                   f'<width>{GUI_JENDELA[0]}</width>\n  <height>{GUI_JENDELA[1]}</height>', t, count=1, flags=re.S)
    assert n == 1
    t, n = re.subn(r'(<camera_pose>)', rf'<horizontal_fov>{GUI_FOV:g}</horizontal_fov>\n  \1', t, count=1)
    assert n == 1
    return t


def gui_kamera(gui_config: str, kamera: str) -> str:
    """Berkas --gui-config lengkap dengan pose kamera awal."""
    import re
    t, n = re.subn(r'<camera_pose>.*?</camera_pose>', f'<camera_pose>{kamera}</camera_pose>', gui_config)
    assert n == 1
    return t


def sdf_world(dasar: str, gui_config: str, kamera: str, sensor_kamera: str = '') -> str:
    """World tahap 7 = world tahap 3 (fisika identik) + blok <gui> (gui.config bawaan Gazebo dengan
    camera_pose diganti) + <scene> dengan bayangan + lampu pengisi.
    Cabang visual: visual lantai diganti bidang bertekstur, dan garis bahaya + pagar ditambahkan
    sebagai <visual> di link lantai yang sama (collision lantai tidak berubah); satu lampu isi.
    `sensor_kamera`: SDF tambahan (sistem Sensors + model kamera) hanya untuk mode foto."""
    import re
    plugins = gui_config[gui_config.index('<!-- GUI plugins -->'):]
    plugins, n = re.subn(r'<camera_pose>.*?</camera_pose>', f'<camera_pose>{kamera}</camera_pose>', plugins)
    assert n == 1
    blok = (f'\n    <gui fullscreen="0">\n{plugins}\n    </gui>\n'
            f'    <scene><ambient>{TP.AMBIENT_SCENE} {TP.AMBIENT_SCENE} {TP.AMBIENT_SCENE} 1</ambient>'
            '<background>0.75 0.8 0.85 1</background>'
            '<shadows>true</shadows><grid>false</grid></scene>\n'
            f'    <light type="directional" name="lampu_pengisi"><visualize>false</visualize><cast_shadows>false</cast_shadows>'
            f'<pose>{_p(0.6)} {_p(-0.8)} {_p(1.5)} 0 0 0</pose>'
            f'<diffuse>{TP.PENGISI_DIFUS} {TP.PENGISI_DIFUS} {TP.PENGISI_DIFUS} 1</diffuse>'
            f'<specular>0.05 0.05 0.05 1</specular><direction>{" ".join(f"{v:g}" for v in TP.PENGISI_ARAH)}'
            '</direction></light>\n' + sensor_kamera)
    assert '<world name="lengan">' in dasar
    # poles visual4 E1: garis bahaya dan pagar mengikuti kotak kerja skenario (sel konveyor bila potongan world
    # memuat model konveyor; selain itu skenario meja tahap 7)
    skenario = 'konveyor' if '<model name="konveyor">' in sensor_kamera else 'meja'
    dasar = _lantai_industri(dasar, skenario)
    dasar = _matahari(dasar)
    blok = blok.replace('<background>0.75 0.8 0.85 1</background>', '<background>0.70 0.74 0.78 1</background>')
    return TP.ringankan_bayangan(
        dasar.replace('<world name="lengan">', '<world name="lengan">' + blok + TP.lampu(skenario), 1))


def _matahari(dasar: str) -> str:
    """Matahari world tahap 3 (satu-satunya pemberi bayangan) dibuat lebih terang dan lebih miring (A6),
    hanya di world sel ini; berkas lengan_gazebo/worlds/lengan.sdf tidak diubah. Cahaya tidak ikut fisika."""
    import re
    i = dasar.index('<light type="directional" name="matahari">')
    j = dasar.index('</light>', i)
    m = dasar[i:j]
    m, n1 = re.subn(r'<diffuse>.*?</diffuse>', f'<diffuse>{TP.MATAHARI_DIFUS} {TP.MATAHARI_DIFUS} '
                    f'{TP.MATAHARI_DIFUS * 0.97:.3g} 1</diffuse>', m)
    m, n2 = re.subn(r'<direction>.*?</direction>', '<direction>' + ' '.join(f'{v:g}' for v in TP.MATAHARI_ARAH)
                    + '</direction>', m)
    assert n1 == 1 and n2 == 1
    # visual5 L2: penanda lampu bawaan GUI Gazebo (kotak garis untuk lampu terarah, kerucut untuk sorot) dimatikan
    m = m.replace('name="matahari">', 'name="matahari"><visualize>false</visualize>', 1)
    return dasar[:i] + m + dasar[j:]


def _lantai_industri(dasar: str, skenario: str = 'konveyor') -> str:
    """Ganti <visual> lantai world tahap 3 dengan tampilan pabrik; hanya visual di link lantai."""
    import re
    i = dasar.index('<model name="lantai">')
    j = dasar.index('</model>', i)
    model, n = re.subn(r'<visual name="visual">.*?</visual>', lambda _: TP.visual_lantai() + TP.visual_sel(skenario) + PB.visual_pabrik(skenario),
                       dasar[i:j], flags=re.S)
    assert n == 1
    return dasar[:i] + model + dasar[j:]
