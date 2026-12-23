"""Lingkungan pabrik di sekitar sel kerja (cabang visual5): HANYA elemen <visual> di link `lantai`.

Tidak ada collision, massa, sendi, link, atau model baru, jadi fisika dan pohon entitas sama persis.
Bentuk dari `pabrik_mesh`; `susunan()` menentukan letak tiap benda, `semua_mesh()` menggabungkannya menjadi satu
mesh per lapisan (warna dari tekstur palet, tanda dari satu atlas).
Ukuran di berkas ini = METER PADA s = 4 (nyata); `_m` mengubahnya ke meter pada skala aktif, sehingga
skala 1 dan 4 sama-sama benar. z = 0 di sini = permukaan lantai visual (tampilan.z_lantai()).
Tata letak gedung sama untuk kedua skenario; perlengkapan sel mengikuti tampilan.geometri_sel(skenario).
"""
from __future__ import annotations

import math

import numpy as np

from lengan_kinematika import skala as SK
from lengan_pnp import pabrik_mesh as PM
from lengan_pnp import tampilan as TP

Y_JALUR = (3.30, 4.90)                # tepi jalur jalan kuning di belakang sel
LEBAR_GARIS = 0.08
AREA_PALET = (-8.35, -5.35, 0.75, 2.75)   # kotak area palet di lantai (x0, x1, y0, y1)


def _m(x: float) -> float:
    """Meter pada s = 4 -> meter pada skala aktif."""
    return SK.panjang(x / PM.S_NYATA)


BAHAN = PM.BAHAN
SKENARIO = ('konveyor', 'meja')
# Kelompok mesh yang digabung menjadi satu berkas (satu visual) per lapisan; lapisan tanpa bayangan = gedung,
# supaya dinding/atap tidak membayangi sel dan peta bayangan matahari tetap untuk sel.
LAPISAN = ('gedung', 'gudang', 'sel')
BIDANG = {'dinding': dict(tekstur='dinding', kasar=0.8), 'jendela': dict(tekstur='jendela', kasar=0.2, menyala=0.45),
          'tanda': dict(tekstur='tanda', kasar=0.6), 'layar': dict(tekstur='layar', kasar=0.2, menyala=0.8)}
UMUM = ('gedung', 'gudang', 'dinding', 'jendela')       # sama untuk kedua skenario: satu berkas saja


# --------------------------------------------------------------------------- susunan: apa diletakkan di mana
def _bidang(lapis, nama, x, y, z, w, h, yaw=0.0, gambar=None):
    """Bidang tegak bertekstur (satu sisi), muka ke -y lokal (yaw +pi/2 -> menghadap +x)."""
    return dict(lapis=lapis, nama=nama, x=x, y=y, z=z, w=w, h=h, yaw=yaw, gambar=gambar)


def _benda(lapis, nama, kelompok, x=0.0, y=0.0, z=0.0, yaw=0.0):
    return dict(lapis=lapis, nama=nama, kelompok=kelompok, x=x, y=y, z=z, yaw=yaw)


def susunan_gedung() -> list[dict]:
    """Dinding (tembus pandang bila dilihat dari luar), jendela tinggi, kolom, rangka atap, utilitas, tanda K3."""
    H, X, Y = PM.TINGGI, PM.X_DINDING, PM.Y_BELAKANG
    v = [_benda('gedung', 'bangunan', 'bangunan'), _benda('gedung', 'utilitas', 'utilitas')]
    for i, (a, b) in enumerate(zip(PM.KOLOM_X[:-1], PM.KOLOM_X[1:])):
        v.append(_bidang('dinding', f'dinding_belakang{i}', (a + b) / 2, Y, H / 2, b - a, H))
    for sisi, x, yaw in (('kiri', -X, math.pi / 2), ('kanan', X, -math.pi / 2)):
        for i, (a, b) in enumerate(zip(PM.KOLOM_Y[:-1], PM.KOLOM_Y[1:])):
            v.append(_bidang('dinding', f'dinding_{sisi}{i}', x, (a + b) / 2, H / 2, b - a, H, yaw))
    z0, z1 = PM.JENDELA_Z
    for i, (x, y, yaw, w) in enumerate(PM.jendela()):
        d = 0.012                                     # 12 mm di depan dinding
        v.append(_bidang('jendela', f'jendela{i}', x + d * math.sin(yaw), y - d * math.cos(yaw), (z0 + z1) / 2,
                         w, z1 - z0, yaw))
    for i, x in enumerate(PM.PANEL_X):
        v.append(_bidang('tanda', f'label_panel{i}', x, Y - 0.305, 1.55, 0.24, 0.24, gambar='listrik'))
    v.append(_bidang('tanda', 'tanda_apar', PM.APAR_X, Y - 0.02, 1.72, 0.30, 0.40, gambar='apar'))
    v.append(_bidang('tanda', 'tanda_p3k', PM.P3K_X, Y - 0.174, 1.55, 0.40, 0.32, gambar='p3k'))
    v.append(_bidang('tanda', 'papan_k3', -0.20, Y - 0.285, 2.50, 2.0, 1.0, gambar='k3'))
    return v


def susunan_perlengkapan(skenario: str) -> list[dict]:
    """Tiang tirai cahaya di depan, lemari kontrol + layar di luar pagar, baki kabel ke pedestal, operator."""
    g = TP.geometri_sel(skenario)
    q = PM.S_NYATA
    y = q * g['y_depan']
    xl, yl = PM.posisi_lemari(skenario)
    ym = yl - 0.25
    return [_benda('sel', 'tirai_kiri', 'tirai', q * g['x_kiri'] + 0.24, y),
            _benda('sel', 'tirai_kanan', 'tirai', q * g['x_kanan'] - 0.24, y, yaw=math.pi),
            _benda('sel', 'lemari', 'lemari', xl, yl),
            _benda('sel', 'kabel', f'kabel_{skenario}'),
            _benda('sel', 'operator', 'operator', xl - 1.05, yl - 0.60, yaw=math.radians(-72)),
            _bidang('layar', 'layar', xl - 0.245, ym - 0.0345, 1.42, 0.34, 0.23),
            _bidang('tanda', 'label_lemari', xl + 0.245, ym - 0.0135, 1.42, 0.20, 0.20, gambar='listrik'),
            _bidang('tanda', 'nama_lemari', xl - 0.245, ym - 0.0135, 1.63, 0.38, 0.076, gambar='nama')]


def susunan_stasiun() -> list[dict]:
    """Papan nomor stasiun 1-4 di atap portal, stiker peringatan di portal, motor-gir di bawah tiap sabuk.
    1/2 = sabuk masuk (atas, bawah), 3/4 = sabuk keluar (atas, bawah). Titik dihitung dari konveyor.sabuk()."""
    from lengan_pnp import konveyor as KV
    r = PM.S_NYATA / SK.S                             # meter skala aktif -> meter s = 4
    zl = -TP.z_lantai() * r
    h = KV.H_SABUK * r
    sisi = SK.nilai('sisi_kubus') * r
    lebar_rumah = 1.25 * KV.LEBAR * r + 2 * TP.PORTAL_DINDING * PM.S_NYATA
    z_atap = zl + h + 2 * sisi + TP.PORTAL_ATAP * PM.S_NYATA
    v = []
    for k, nama in enumerate(('masuk_atas', 'masuk_bawah', 'keluar_atas', 'keluar_bawah')):
        s = KV.sabuk()[nama]
        luar = -1 if nama.startswith('masuk') else 1
        c, _ = s.kotak()
        T = TP.PORTAL_TEBAL * PM.S_NYATA
        xp = s.x_ujung_luar() * r + luar * (T / 2 - TP.PORTAL_MASUK * PM.S_NYATA)
        cy = c[1] * r
        xt = xp + luar * 0.12
        v += [_benda('sel', f'papan{k + 1}', 'papan', xt, cy, z_atap),
              _bidang('tanda', f'nomor{k + 1}', xt, cy - 0.0262, z_atap + 0.43, 0.29, 0.29, gambar=f'nomor{k + 1}'),
              _bidang('tanda', f'stiker{k + 1}', xp, cy - lebar_rumah / 2 - 0.0085, zl - 0.24, 0.18, 0.18,
                      gambar='gerak'),
              _benda('sel', f'motor{k + 1}', 'motor', 2.50 if luar > 0 else -2.86, cy - KV.LEBAR * r / 2,
                     zl + h - 0.064)]
    return v


def susunan(skenario: str) -> list[dict]:
    """Semua benda pabrik (meter pada s = 4, z = 0 di lantai visual)."""
    v = susunan_gedung() + [_benda('gudang', 'rak', 'rak'), _benda('gudang', 'palet', 'palet')]
    return v + susunan_perlengkapan(skenario) + (susunan_stasiun() if skenario == 'konveyor' else [])


# --------------------------------------------------------------------------- mesh gabungan
def titik_bidang(b: dict) -> np.ndarray:
    """Empat sudut bidang (kiri bawah, kanan bawah, kanan atas, kiri atas; dilihat dari mukanya)."""
    c, s = math.cos(b['yaw']), math.sin(b['yaw'])
    return np.array([(b['x'] + c * u * b['w'] / 2, b['y'] + s * u * b['w'] / 2, b['z'] + t * b['h'] / 2)
                     for u, t in ((-1, -1), (1, -1), (1, 1), (-1, 1))])


def garis_lantai() -> list[tuple]:
    """Kotak-kotak garis kuning di lantai: jalur jalan dan area palet (x0, x1, y0, y1, z)."""
    w = LEBAR_GARIS / 2
    x0, x1, y0, y1 = AREA_PALET
    return ([(-PM.X_DINDING + 0.3, PM.X_DINDING - 0.3, y - w, y + w, 0.0008) for y in Y_JALUR]
            + [(x0 + w, x1 - w, y - w, y + w, 0.0008) for y in (y0, y1)]
            + [(x - w, x + w, y0 - w, y1 + w, 0.0008) for x in (x0, x1)])


def semua_mesh() -> dict[str, bytes]:
    """{nama berkas: isi OBJ}: satu berkas per lapisan (dan per skenario bila berbeda)."""
    from lengan_pnp import tekstur as TX
    out = {}
    for sk in SKENARIO:
        isi, quad = {}, {}
        for b in susunan(sk):
            if 'kelompok' in b:
                R, d = PM._rot(0, 0, b['yaw']), np.array([b['x'], b['y'], b['z']])
                for bahan, L in PM.kelompok(b['kelompok']).items():
                    lapis = b['lapis'] + ('_tembus' if bahan in PM.TEMBUS else '')
                    isi.setdefault(lapis, {}).setdefault(bahan, []).extend((v @ R.T + d, f) for v, f in L)
            else:
                uv = TX.kotak_tanda(b['gambar']) if b['gambar'] else (0.0, 0.0, 1.0, 1.0)
                quad.setdefault(b['lapis'], []).append((titik_bidang(b), uv))
        f2 = np.array([[0, 1, 2], [0, 2, 3]])
        isi['gedung'].setdefault('garis', []).extend(
            (np.array([(x0, y0, z), (x1, y0, z), (x1, y1, z), (x0, y1, z)]), f2) for x0, x1, y0, y1, z in garis_lantai())
        for lapis, i in isi.items():
            out[nama_berkas(lapis, sk)] = PM.obj(i, lapis)
        for lapis, i in quad.items():
            out[nama_berkas(lapis, sk)] = PM.obj_bidang(i, lapis)
    return out


def nama_berkas(lapis: str, skenario: str) -> str:
    return lapis if lapis.split('_')[0] in UMUM else f'{lapis}_{skenario}'


# --------------------------------------------------------------------------- SDF
def path_mesh(nama: str) -> str:
    from ament_index_python.packages import get_package_share_directory
    return f'{get_package_share_directory("lengan_pnp")}/media/pabrik/{nama}.obj'


def bahan_palet(menyala: bool) -> str:
    """Material palet: warna, kekasaran, logam (dan emisi) dibaca dari tekstur `palet_*` per bahan."""
    peta = ''.join(f'<{tag}>{TP.TX.path(f"palet_{n}")}</{tag}>' for tag, n in
                   (('albedo_map', 'warna'), ('roughness_map', 'kasar'), ('metalness_map', 'logam')))
    e = ''
    if menyala:
        e, peta = '<emissive>1 1 1 1</emissive>', peta + f'<emissive_map>{TP.TX.path("palet_emisi")}</emissive_map>'
    return (f'<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>{e}'
            f'<pbr><metal>{peta}</metal></pbr></material>')


def bahan_bidang(tekstur, kasar, menyala=0.0) -> str:
    b = TP.material((1, 1, 1), tekstur=tekstur, kasar=kasar, emisi=(menyala,) * 3 if menyala else None)
    if menyala:                                       # emisi mengikuti gambar, bukan warna rata
        b = b.replace('</albedo_map>', f'</albedo_map><emissive_map>{TP.TX.path(tekstur)}</emissive_map>')
    return b


def _mesh(lapis: str, skenario: str, bahan: str, bayangan: bool, tembus: float = 0.0) -> str:
    s = SK.S
    opsi = ('' if bayangan else '<cast_shadows>false</cast_shadows>') + (
        f'<transparency>{tembus}</transparency>' if tembus else '')
    return (f'<visual name="pabrik_{lapis}">{opsi}<pose>0 0 {TP.z_lantai()!r} 0 0 0</pose><geometry><mesh>'
            f'<uri>{path_mesh(nama_berkas(lapis, skenario))}</uri><scale>{s!r} {s!r} {s!r}</scale></mesh></geometry>'
            f'{bahan}</visual>')


def visual_lantai_pabrik(skenario: str) -> list[str]:
    """Zona sel berwarna lebih gelap dan tulisan di lantai (garis kuning ada di mesh gedung)."""
    g = TP.geometri_sel(skenario)
    q = PM.S_NYATA
    x0, x1, y0, y1 = (q * g[k] for k in ('x_kiri', 'x_kanan', 'y_depan', 'y_belakang'))
    xc, yc, zl = (x0 + x1) / 2, (y0 + y1) / 2, TP.z_lantai()
    v = [TP.bidang('pabrik_zona_sel', _m(xc), _m(yc), zl + _m(0.0002), _m(x1 - x0), _m(y1 - y0),
                   (0.40, 0.45, 0.50), kasar=0.4),
         TP.bidang('pabrik_teks_lantai', _m(xc), _m(y0 - 0.55), zl + _m(0.0012), _m(2.6), _m(0.40), (1, 1, 1),
                   tekstur='teks_lantai', kasar=0.6)]
    return [t.replace('<pose>', '<cast_shadows>false</cast_shadows><pose>', 1) for t in v]


def visual_pabrik(skenario: str = 'konveyor') -> str:
    """Seluruh pabrik sebagai teks <visual>; jumlahnya sengaja sekitar sepuluh (keputusan L11)."""
    v = visual_lantai_pabrik(skenario)
    v.append(_mesh('gedung', skenario, bahan_palet(menyala=True), bayangan=False))
    v += [_mesh(k, skenario, bahan_palet(menyala=False), bayangan=True) for k in ('gudang', 'sel')]
    p = BAHAN['plastik']
    v.append(_mesh('gudang_tembus', skenario, TP.material(p['rgb'], kasar=p['kasar']), False, p['transparansi']))
    v += [_mesh(k, skenario, bahan_bidang(**m), bayangan=False) for k, m in BIDANG.items()]
    return ''.join(v)
