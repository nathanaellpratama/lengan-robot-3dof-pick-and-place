"""Lingkungan pabrik di sekitar sel kerja (cabang visual5): HANYA elemen <visual> di link `lantai`.

Tidak ada collision, massa, sendi, link, atau model baru, jadi fisika dan pohon entitas sama persis.
Bentuk dari `pabrik_mesh` (satu STL per kelompok dan bahan), bidang bertekstur dari `tekstur`.
Ukuran di berkas ini = METER PADA s = 4 (nyata); `_m` mengubahnya ke meter pada skala aktif, sehingga
skala 1 dan 4 sama-sama benar. z = 0 di sini = permukaan lantai visual (tampilan.z_lantai()).
Tata letak gedung sama untuk kedua skenario; perlengkapan sel mengikuti tampilan.geometri_sel(skenario).
"""
from __future__ import annotations

import math
from functools import lru_cache

from lengan_kinematika import skala as SK
from lengan_pnp import pabrik_mesh as PM
from lengan_pnp import tampilan as TP

Y_JALUR = (3.30, 4.90)                # tepi jalur jalan kuning di belakang sel
LEBAR_GARIS = 0.08
AREA_PALET = (-8.35, -5.35, 0.75, 2.75)   # kotak area palet di lantai (x0, x1, y0, y1)


def _m(x: float) -> float:
    """Meter pada s = 4 -> meter pada skala aktif."""
    return SK.panjang(x / PM.S_NYATA)


# bahan: rgb, kasar, logam, lalu opsi emisi / transparansi / bayangan. Latar sengaja kusam dan dekat abu-abu;
# warna jenuh hanya di sel (lengan biru, pagar kuning, lampu status) dan benda K3 kecil.
BAHAN = {
    'baja': dict(rgb=(0.36, 0.41, 0.46), kasar=0.55, logam=0.2),
    'baja_gelap': dict(rgb=(0.22, 0.24, 0.27), kasar=0.6, logam=0.2),
    'logam': dict(rgb=(0.58, 0.60, 0.62), kasar=0.35, logam=0.3),
    'kusen': dict(rgb=(0.30, 0.33, 0.36), kasar=0.5),
    'beton': dict(rgb=(0.52, 0.52, 0.51), kasar=0.95),
    'pintu': dict(rgb=(0.55, 0.58, 0.60), kasar=0.5, logam=0.2),
    'kuning': dict(rgb=(0.80, 0.62, 0.08), kasar=0.5),
    'hitam': dict(rgb=(0.05, 0.05, 0.06), kasar=0.6),
    'kabel': dict(rgb=(0.06, 0.06, 0.07), kasar=0.7),
    'kabel_abu': dict(rgb=(0.42, 0.43, 0.45), kasar=0.7),
    'kabel_oranye': dict(rgb=(0.75, 0.33, 0.06), kasar=0.6),
    'rumah_lampu': dict(rgb=(0.62, 0.63, 0.64), kasar=0.4),
    'lampu_gantung': dict(rgb=(1.0, 0.97, 0.90), kasar=0.4, emisi=(1.0, 0.96, 0.88)),
    'kayu': dict(rgb=(0.50, 0.38, 0.25), kasar=0.9),
    'kardus': dict(rgb=(0.52, 0.41, 0.29), kasar=0.9),
    'kardus_tua': dict(rgb=(0.45, 0.35, 0.24), kasar=0.9),
    'lakban': dict(rgb=(0.63, 0.55, 0.42), kasar=0.7),
    'bak': dict(rgb=(0.28, 0.36, 0.44), kasar=0.6),
    'plastik': dict(rgb=(0.86, 0.90, 0.93), kasar=0.12, transparansi=0.55),
    'angkut': dict(rgb=(0.62, 0.30, 0.10), kasar=0.45, logam=0.1),
    'rak_tiang': dict(rgb=(0.20, 0.28, 0.40), kasar=0.5, logam=0.1),
    'rak_balok': dict(rgb=(0.66, 0.36, 0.15), kasar=0.5, logam=0.1),
    'pipa_merah': dict(rgb=(0.55, 0.12, 0.10), kasar=0.5),
    'pipa_biru': dict(rgb=(0.22, 0.38, 0.52), kasar=0.5),
    'pipa_abu': dict(rgb=(0.55, 0.57, 0.58), kasar=0.4, logam=0.2),
    'merah': dict(rgb=(0.72, 0.07, 0.06), kasar=0.4),
    'merah_tua': dict(rgb=(0.52, 0.06, 0.05), kasar=0.4),
    'hijau': dict(rgb=(0.08, 0.50, 0.18), kasar=0.4),
    'biru': dict(rgb=(0.10, 0.28, 0.62), kasar=0.4),
    'putih': dict(rgb=(0.86, 0.87, 0.87), kasar=0.5),
    'panel_abu': dict(rgb=(0.60, 0.62, 0.63), kasar=0.5),
    'panel_tepi': dict(rgb=(0.70, 0.71, 0.72), kasar=0.45),
    'baki': dict(rgb=(0.40, 0.42, 0.44), kasar=0.4, logam=0.25),
    'lemari': dict(rgb=(0.62, 0.64, 0.66), kasar=0.45),
    'lemari_atap': dict(rgb=(0.40, 0.42, 0.45), kasar=0.5),
    'sepatu': dict(rgb=(0.09, 0.08, 0.07), kasar=0.7),
    'celana': dict(rgb=(0.10, 0.14, 0.24), kasar=0.9),
    'kemeja': dict(rgb=(0.24, 0.34, 0.48), kasar=0.9),
    'rompi': dict(rgb=(0.90, 0.36, 0.05), kasar=0.7),
    'reflektif': dict(rgb=(0.86, 0.88, 0.86), kasar=0.25),
    'kulit': dict(rgb=(0.66, 0.46, 0.34), kasar=0.7),
    'rambut': dict(rgb=(0.07, 0.05, 0.04), kasar=0.9),
    'helm': dict(rgb=(0.90, 0.90, 0.88), kasar=0.3),
    'lensa_tirai': dict(rgb=(0.22, 0.03, 0.03), kasar=0.15),
    'led_tirai': dict(rgb=(0.55, 0.36, 0.05), kasar=0.3),
    'motor_gir': dict(rgb=(0.34, 0.36, 0.39), kasar=0.45, logam=0.2),
    'motor_biru': dict(rgb=(0.14, 0.26, 0.44), kasar=0.45),
    'papan_biru': dict(rgb=(0.07, 0.17, 0.36), kasar=0.5),
}
TANPA_BAYANGAN = ('bangunan', 'utilitas')      # atap/dinding tidak membayangi sel; peta bayangan tetap untuk sel


def path_mesh(nama: str) -> str:
    from ament_index_python.packages import get_package_share_directory
    return f'{get_package_share_directory("lengan_pnp")}/media/pabrik/{nama}.stl'


@lru_cache(maxsize=None)
def daftar_bahan(kelompok: str) -> tuple[str, ...]:
    return tuple(sorted(PM.KELOMPOK[kelompok]().isi))


def pasang(kelompok: str, nama: str, x=0.0, y=0.0, z=0.0, yaw=0.0) -> list[str]:
    """Visual-visual satu kelompok mesh di titik acu (meter s = 4, z dari lantai visual)."""
    out = []
    s = SK.S
    for b in daftar_bahan(kelompok):
        m = dict(BAHAN[b])
        rgb, tr = m.pop('rgb'), m.pop('transparansi', 0.0)
        opsi = ''
        if kelompok in TANPA_BAYANGAN or tr:
            opsi += '<cast_shadows>false</cast_shadows>'
        if tr:
            opsi += f'<transparency>{tr}</transparency>'
        out.append(f'<visual name="pabrik_{nama}_{b}">{opsi}'
                   f'<pose>{_m(x)!r} {_m(y)!r} {TP.z_lantai() + _m(z)!r} 0 0 {yaw!r}</pose><geometry><mesh>'
                   f'<uri>{path_mesh(f"{kelompok}-{b}")}</uri><scale>{s!r} {s!r} {s!r}</scale></mesh></geometry>'
                   f'{TP.material(rgb, **m)}</visual>')
    return out


def _tanpa_bayang(v: str) -> str:
    return v.replace('<pose>', '<cast_shadows>false</cast_shadows><pose>', 1)


def papan(nama, x, y, z, w, h, tekstur, yaw=0.0, kasar=0.6, menyala=0.0) -> str:
    """Bidang tegak bertekstur, muka ke -y lokal (yaw memutar: +pi/2 -> menghadap +x), tidak terbalik."""
    v = TP.bidang(f'pabrik_{nama}', _m(x), _m(y), TP.z_lantai() + _m(z), _m(w), _m(h), (1, 1, 1),
                  normal=(0, -1, 0), yaw=yaw, tekstur=tekstur, kasar=kasar,
                  emisi=(menyala,) * 3 if menyala else None)
    if menyala:                                       # emisi mengikuti gambar, bukan warna rata
        v = v.replace('</albedo_map>', f'</albedo_map><emissive_map>{TP.TX.path(tekstur)}</emissive_map>')
    return _tanpa_bayang(v)


def lantai_warna(nama, x0, x1, y0, y1, z, rgb, kasar=0.4) -> str:
    return _tanpa_bayang(TP.bidang(f'pabrik_{nama}', _m((x0 + x1) / 2), _m((y0 + y1) / 2), TP.z_lantai() + _m(z),
                                   _m(x1 - x0), _m(y1 - y0), rgb, kasar=kasar))


# --------------------------------------------------------------------------- bagian-bagian
def visual_bangunan() -> list[str]:
    """Dinding (bidang satu sisi: tembus pandang bila dilihat dari luar), jendela tinggi, kolom, rangka atap."""
    v = []
    H = PM.TINGGI
    X, Y = PM.X_DINDING, PM.Y_BELAKANG
    for i, (a, b) in enumerate(zip(PM.KOLOM_X[:-1], PM.KOLOM_X[1:])):
        v.append(papan(f'dinding_belakang{i}', (a + b) / 2, Y, H / 2, b - a, H, 'dinding', kasar=0.8))
    for sisi, x, yaw in (('kiri', -X, math.pi / 2), ('kanan', X, -math.pi / 2)):
        for i, (a, b) in enumerate(zip(PM.KOLOM_Y[:-1], PM.KOLOM_Y[1:])):
            v.append(papan(f'dinding_{sisi}{i}', x, (a + b) / 2, H / 2, b - a, H, 'dinding', yaw=yaw, kasar=0.8))
    z0, z1 = PM.JENDELA_Z
    for i, (x, y, yaw, w) in enumerate(PM.jendela()):
        d = 0.012                                     # 12 mm di depan dinding
        v.append(papan(f'jendela{i}', x + d * math.sin(yaw), y - d * math.cos(yaw), (z0 + z1) / 2, w, z1 - z0,
                       'jendela', yaw=yaw, kasar=0.2, menyala=0.45))
    return v + pasang('bangunan', 'bangunan')


def visual_lantai_pabrik(skenario: str) -> list[str]:
    """Zona sel berwarna lebih gelap, jalur jalan kuning, kotak area palet, tulisan di lantai."""
    g = TP.geometri_sel(skenario)
    q = PM.S_NYATA
    K = (0.72, 0.56, 0.08)
    v = [lantai_warna('zona_sel', q * g['x_kiri'], q * g['x_kanan'], q * g['y_depan'], q * g['y_belakang'], 0.0002,
                      (0.30, 0.34, 0.38))]
    w = LEBAR_GARIS / 2
    for i, y in enumerate(Y_JALUR):
        v.append(lantai_warna(f'jalur{i}', -PM.X_DINDING + 0.3, PM.X_DINDING - 0.3, y - w, y + w, 0.0008, K))
    x0, x1, y0, y1 = AREA_PALET
    for i, (a, b, c, d) in enumerate(((x0, x1, y0 - w, y0 + w), (x0, x1, y1 - w, y1 + w),
                                      (x0 - w, x0 + w, y0 - w, y1 + w), (x1 - w, x1 + w, y0 - w, y1 + w))):
        v.append(lantai_warna(f'area_palet{i}', a, b, c, d, 0.0008 + 0.0002 * (i > 1), K))
    xc = q * (g['x_kiri'] + g['x_kanan']) / 2
    v.append(_tanpa_bayang(TP.bidang('pabrik_teks_lantai', _m(xc), _m(q * g['y_depan'] - 0.55),
                                     TP.z_lantai() + _m(0.0012), _m(2.6), _m(0.40), (1, 1, 1),
                                     tekstur='teks_lantai', kasar=0.6)))
    return v


def visual_perlengkapan_sel(skenario: str) -> list[str]:
    """Tiang tirai cahaya di depan, lemari kontrol + layar di luar pagar, baki kabel ke pedestal, operator."""
    g = TP.geometri_sel(skenario)
    q = PM.S_NYATA
    y = q * g['y_depan']
    v = pasang('tirai', 'tirai_kiri', q * g['x_kiri'] + 0.24, y)
    v += pasang('tirai', 'tirai_kanan', q * g['x_kanan'] - 0.24, y, yaw=math.pi)
    xl, yl = PM.posisi_lemari(skenario)
    v += pasang('lemari', 'lemari', xl, yl)
    ym = yl - 0.25
    v.append(papan('layar', xl - 0.245, ym - 0.0345, 1.42, 0.34, 0.23, 'layar', kasar=0.2, menyala=0.8))
    v.append(papan('label_lemari', xl + 0.245, ym - 0.0135, 1.42, 0.20, 0.20, 'tanda_listrik'))
    v.append(papan('nama_lemari', xl - 0.245, ym - 0.0135, 1.63, 0.38, 0.076, 'nama_lemari'))
    v += pasang(f'kabel_{skenario}', 'kabel')
    v += pasang('operator', 'operator', xl - 1.05, yl - 0.60, yaw=math.radians(-72))
    return v


def visual_logistik() -> list[str]:
    return pasang('rak', 'rak') + pasang('palet', 'palet')


def visual_utilitas() -> list[str]:
    Y = PM.Y_BELAKANG
    v = pasang('utilitas', 'utilitas')
    for i, x in enumerate(PM.PANEL_X):
        v.append(papan(f'label_panel{i}', x, Y - 0.305, 1.55, 0.24, 0.24, 'tanda_listrik'))
    v.append(papan('tanda_apar', PM.APAR_X, Y - 0.02, 1.72, 0.30, 0.40, 'tanda_apar'))
    v.append(papan('tanda_p3k', PM.P3K_X, Y - 0.174, 1.55, 0.40, 0.32, 'tanda_p3k'))
    v.append(papan('papan_k3', -0.20, Y - 0.285, 2.50, 2.0, 1.0, 'papan_k3'))
    return v


def visual_stasiun() -> list[str]:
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
        c, u = s.kotak()
        T = TP.PORTAL_TEBAL * PM.S_NYATA
        xp = s.x_ujung_luar() * r + luar * (T / 2 - TP.PORTAL_MASUK * PM.S_NYATA)
        cy = c[1] * r
        xt = xp + luar * 0.12
        v += pasang('papan', f'papan{k + 1}', xt, cy, z_atap)
        v.append(papan(f'nomor{k + 1}', xt, cy - 0.0262, z_atap + 0.43, 0.29, 0.29, f'nomor{k + 1}'))
        v.append(papan(f'stiker{k + 1}', xp, cy - lebar_rumah / 2 - 0.0085, zl - 0.24, 0.18, 0.18, 'tanda_gerak'))
        xm = 2.50 if luar > 0 else -2.86
        v += pasang('motor', f'motor{k + 1}', xm, cy - KV.LEBAR * r / 2, zl + h - 0.064)
    return v


def visual_pabrik(skenario: str = 'konveyor') -> str:
    """Semua visual lingkungan pabrik untuk link `lantai` world sel (dipakai tata_letak._lantai_industri)."""
    v = (visual_lantai_pabrik(skenario) + visual_bangunan() + visual_perlengkapan_sel(skenario) + visual_logistik()
         + visual_utilitas())
    if skenario == 'konveyor':
        v += visual_stasiun()
    return ''.join(v)
