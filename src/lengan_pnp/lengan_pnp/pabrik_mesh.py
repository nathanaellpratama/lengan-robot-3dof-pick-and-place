"""Mesh lingkungan pabrik (cabang visual5): dibuat dari nol dengan numpy, tanpa unduhan dan tanpa merek.

    python3 -m lengan_pnp.pabrik_mesh --tulis src/lengan_pnp/media/pabrik
    python3 -m lengan_pnp.pabrik_mesh --cek   src/lengan_pnp/media/pabrik

Tiap KELOMPOK (bangunan, rak, operator, ...) disusun dari kotak, silinder, dan loft; semua potongan dengan
bahan yang sama digabung menjadi SATU berkas STL `<kelompok>-<bahan>.stl`. Jadi ratusan benda kecil hanya
menjadi satu visual per bahan (beban render kecil). Ukuran di kode ini = METER PADA s = 4 (nyata), z = 0 di
lantai visual; berkas STL ditulis dalam skala 1 (dibagi 4) dan dipasang dengan <scale> s (pabrik.py).
Bahan (warna, kasar, ...) ada di pabrik.BAHAN. Tidak ada collision, massa, atau sendi di sini.
"""
from __future__ import annotations

import argparse
import math
import sys
from collections import defaultdict
from functools import lru_cache
from pathlib import Path

import numpy as np

S_NYATA = 4.0
BATAS_BYTE = 1_500_000


# --------------------------------------------------------------------------- dasar geometri
def _rot(r=0.0, p=0.0, y=0.0) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = (f(a) for a in (r, p, y) for f in (math.cos, math.sin))
    return (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1.0]]) @ np.array([[cp, 0, sp], [0, 1.0, 0], [-sp, 0, cp]])
            @ np.array([[1.0, 0, 0], [0, cr, -sr], [0, sr, cr]]))


_F_KOTAK = np.array([(0, 2, 3), (0, 3, 1), (4, 5, 7), (4, 7, 6), (0, 1, 5), (0, 5, 4),
                     (2, 6, 7), (2, 7, 3), (0, 4, 6), (0, 6, 2), (1, 3, 7), (1, 7, 5)])


def _loft(cincin: list[np.ndarray]):
    """Permukaan tertutup dari cincin-cincin (k x 3) berurutan; normal keluar."""
    k, m = len(cincin[0]), len(cincin)
    v = np.concatenate(cincin + [np.array([cincin[0].mean(0), cincin[-1].mean(0)])])
    j = np.arange(k)
    j1 = (j + 1) % k
    f = []
    for i in range(m - 1):
        a, b = i * k, (i + 1) * k
        f += [np.stack([a + j, b + j, b + j1], 1), np.stack([a + j, b + j1, a + j1], 1)]
    n = m * k
    f += [np.stack([np.full(k, n), j, j1], 1), np.stack([np.full(k, n + 1), n - k + j1, n - k + j], 1)]
    f = np.concatenate(f)
    t = v[f]
    if np.einsum('ij,ij->i', t[:, 0], np.cross(t[:, 1], t[:, 2])).sum() < 0:
        f = f[:, ::-1]
    return v, f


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
    'garis': dict(rgb=(0.72, 0.56, 0.08), kasar=0.4),
}
TEMBUS = tuple(b for b, m in BAHAN.items() if m.get('transparansi'))      # bahan tembus: berkas terpisah
PALET = sorted(BAHAN)                 # urutan petak pada tekstur palet (tekstur.palet_*)
PETAK, LEBAR_PALET = 8, 64            # piksel per petak, jumlah petak


def uv_bahan(bahan: str) -> tuple[float, float]:
    """Titik tengah petak bahan pada palet satu baris (v = 0.5, jadi tidak peduli arah v)."""
    return (PALET.index(bahan) + 0.5) / LEBAR_PALET, 0.5


class Kelompok:
    """Kumpulan potongan (v, f) per bahan; semua fungsi menambah satu potongan. Satuan meter (s = 4)."""

    def __init__(self):
        self.isi = defaultdict(list)
        self.T = [(np.eye(3), np.zeros(3))]

    def tambah(self, bahan, v, f):
        for R, d in reversed(self.T):
            v = v @ R.T + d
        self.isi[bahan].append((v, f))

    def pada(self, x=0.0, y=0.0, z=0.0, yaw=0.0):
        """with g.pada(...): semua potongan di dalamnya digeser/diputar."""
        g = self

        class _K:
            def __enter__(self):
                g.T.append((_rot(0, 0, yaw), np.array([x, y, z], float)))

            def __exit__(self, *a):
                g.T.pop()
        return _K()

    def kotak(self, bahan, x, y, z, sx, sy, sz, r=0.0, p=0.0, yaw=0.0):
        """Kotak berpusat di (x, y, z)."""
        v = np.array([[i, j, k] for k in (-.5, .5) for j in (-.5, .5) for i in (-.5, .5)]) * [sx, sy, sz]
        self.tambah(bahan, v @ _rot(r, p, yaw).T + [x, y, z], _F_KOTAK)

    def balok(self, bahan, x0, x1, y0, y1, z0, z1):
        self.kotak(bahan, (x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2, x1 - x0, y1 - y0, z1 - z0)

    def putar(self, bahan, profil, x=0.0, y=0.0, z=0.0, r=0.0, p=0.0, yaw=0.0, k=16, sy=1.0):
        """Benda putar sumbu z lokal: profil = [(jari, z), ...]; sy = pipih arah y."""
        t = np.linspace(0, 2 * np.pi, k, endpoint=False) + np.pi / k
        c = np.stack([np.cos(t), sy * np.sin(t)], 1)
        v, f = _loft([np.column_stack([max(rr, 1e-4) * c, np.full(k, zz)]) for rr, zz in profil])
        self.tambah(bahan, v @ _rot(r, p, yaw).T + [x, y, z], f)

    def silinder(self, bahan, x, y, z, r, l, sumbu='z', k=14):
        """Silinder berpusat di (x, y, z)."""
        a = {'z': {}, 'x': {'p': math.pi / 2}, 'y': {'r': math.pi / 2}}[sumbu]
        self.putar(bahan, [(r, -l / 2), (r, l / 2)], x, y, z, k=k, **a)

    def ruas(self, bahan, a, b, ra, rb=None, k=18, bulat=True):
        """Batang bulat meruncing dari a ke b (lengan, kaki, pipa miring), ujung dibulatkan."""
        a, b = np.array(a, float), np.array(b, float)
        rb = ra if rb is None else rb
        d = b - a
        L = np.linalg.norm(d)
        d /= L
        u = np.cross(d, [0, 0, 1.0] if abs(d[2]) < 0.9 else [1.0, 0, 0])
        u /= np.linalg.norm(u)
        w = np.cross(d, u)
        t = np.linspace(0, 2 * np.pi, k, endpoint=False)
        lk = np.outer(np.cos(t), u) + np.outer(np.sin(t), w)
        pot = [(0.0, ra), (L, rb)]
        if bulat:
            q = np.linspace(0, np.pi / 2, 4)[1:]
            pot = ([(-ra * math.sin(h), max(ra * math.cos(h), 1e-4)) for h in q[::-1]] + pot
                   + [(L + rb * math.sin(h), max(rb * math.cos(h), 1e-4)) for h in q])
        self.tambah(bahan, *_loft([a + s * d + r * lk for s, r in pot]))

    def badan(self, bahan, potongan, k=32, n=2.5):
        """Loft tegak superellipse: potongan = [(z, setengah_x, setengah_y, pusat_x, pusat_y), ...]."""
        t = np.linspace(0, 2 * np.pi, k, endpoint=False)
        c, s = np.cos(t), np.sin(t)
        u, w = np.sign(c) * np.abs(c) ** (2 / n), np.sign(s) * np.abs(s) ** (2 / n)
        self.tambah(bahan, *_loft([np.column_stack([cx + a * u, cy + b * w, np.full(k, z)])
                                   for z, a, b, cx, cy in potongan]))

    def bola(self, bahan, x, y, z, rx, ry, rz, mulai=-90, akhir=90, k=24, m=12):
        q = np.radians(np.linspace(mulai, akhir, m + 1))
        t = np.linspace(0, 2 * np.pi, k, endpoint=False)
        self.tambah(bahan, *_loft([np.column_stack([x + rx * max(math.cos(h), 1e-3) * np.cos(t),
                                                    y + ry * max(math.cos(h), 1e-3) * np.sin(t),
                                                    np.full(k, z + rz * math.sin(h))]) for h in q]))


# --------------------------------------------------------------------------- ukuran gedung (meter, s = 4)
X_DINDING = 9.0                      # dinding samping di x = +-9
Y_BELAKANG = 7.6                     # dinding belakang
Y_DEPAN = -5.0                       # ujung depan dinding samping (depan terbuka)
TINGGI = 7.2
KOLOM_X = (-9.0, -4.5, 0.0, 4.5, 9.0)
KOLOM_Y = (-5.0, -0.8, 3.4, 7.6)
JENDELA_Z = (4.15, 6.05)             # tepi bawah/atas jendela tinggi
JENDELA_SISIP = 0.55                 # jarak jendela ke as kolom
RANGKA_Y = (3.5, 5.5, 7.35)          # posisi rangka atap (hanya di belakang sel: depan dan atas sel terbuka)
RANGKA_Z = (6.35, 7.0)
LAMPU_GANTUNG = [(x, y) for y in (3.5, 5.5) for x in (-6.75, -2.25, 2.25, 6.75)]
LAMPU_Z = 5.45                       # muka bawah lampu gantung
PINTU_Y = (-0.35, 2.95)              # pintu gulung di dinding kiri
PINTU_T = 3.4


def _kolom(g, x, y, arah):
    """Kolom baja profil H di dinding; arah = 'x' (dinding belakang) atau 'y' (dinding samping)."""
    a, b, t = 0.26, 0.24, 0.022
    h = TINGGI
    if arah == 'x':
        for s in (-1, 1):
            g.kotak('baja', x, y + s * (b - t) / 2, h / 2, a, t, h)
        g.kotak('baja', x, y, h / 2, t, b - 2 * t, h)
    else:
        for s in (-1, 1):
            g.kotak('baja', x + s * (b - t) / 2, y, h / 2, t, a, h)
        g.kotak('baja', x, y, h / 2, b - 2 * t, t, h)
    g.kotak('baja_gelap', x, y, 0.0125, 0.30, 0.30, 0.025)
    for i in (-1, 1):
        for j in (-1, 1):
            g.silinder('logam', x + i * 0.075, y + j * 0.075, 0.035, 0.014, 0.02, k=6)


def bangunan() -> Kelompok:
    g = Kelompok()
    yk = Y_BELAKANG - 0.15
    xk = X_DINDING - 0.15
    for x in KOLOM_X[1:-1]:
        _kolom(g, x, yk, 'x')
    for s in (-1, 1):
        for y in KOLOM_Y:
            _kolom(g, s * xk, min(y, yk), 'y')
        # balok tepi atas sepanjang dinding samping dan rusuk dinding (girt)
        g.balok('baja', s * xk - 0.1, s * xk + 0.1, Y_DEPAN, Y_BELAKANG, TINGGI - 0.22, TINGGI)
        for z in (3.75, 6.3):
            g.balok('baja_gelap', *sorted((s * (X_DINDING - 0.01), s * (X_DINDING - 0.09))), Y_DEPAN, Y_BELAKANG,
                    z, z + 0.1)
    for z in (3.75, 6.3):
        g.balok('baja_gelap', -X_DINDING, X_DINDING, Y_BELAKANG - 0.09, Y_BELAKANG - 0.01, z, z + 0.1)
    # rangka jendela: kusen + palang di depan bidang kaca (pabrik.py)
    for (x, y, yaw, w) in jendela():
        with g.pada(x, y, 0.0, yaw):
            z0, z1 = JENDELA_Z
            for sx in (-w / 2, w / 2):
                g.kotak('kusen', sx, -0.03, (z0 + z1) / 2, 0.07, 0.06, z1 - z0 + 0.07)
            for z in (z0, z1):
                g.kotak('kusen', 0, -0.03, z, w, 0.06, 0.07)
            n = 4
            for i in range(1, n):
                g.kotak('kusen', -w / 2 + i * w / n, -0.025, (z0 + z1) / 2, 0.035, 0.05, z1 - z0)
            g.kotak('kusen', 0, -0.025, z0 + 0.62 * (z1 - z0), w, 0.05, 0.035)
            g.kotak('beton', 0, -0.06, z0 - 0.07, w + 0.16, 0.12, 0.05)          # ambang
    # rangka atap terbuka: batang bawah/atas, tegak, diagonal; gording di atasnya
    z0, z1 = RANGKA_Z
    X = X_DINDING - 0.27
    for y in RANGKA_Y:
        for z in (z0, z1):
            g.kotak('baja', 0, y, z, 2 * X, 0.10, 0.10)
        n = 12
        dx = 2 * X / n
        L, a = math.hypot(dx, z1 - z0), math.atan2(z1 - z0, dx)
        for i in range(n + 1):
            g.kotak('baja', -X + i * dx, y, (z0 + z1) / 2, 0.05, 0.05, z1 - z0 - 0.1)
        for i in range(n):
            g.kotak('baja', -X + (i + 0.5) * dx, y, (z0 + z1) / 2, L - 0.1, 0.045, 0.045,
                    p=(-a if i % 2 == 0 else a))
    for i in range(9):
        g.balok('baja_gelap', -X + i * 2 * X / 8 - 0.04, -X + i * 2 * X / 8 + 0.04, RANGKA_Y[0] - 0.3,
                Y_BELAKANG - 0.05, z1 + 0.05, z1 + 0.15)
    # lampu gantung high-bay
    for x, y in LAMPU_GANTUNG:
        g.silinder('kabel', x, y, (z0 + LAMPU_Z + 0.42) / 2, 0.012, z0 - LAMPU_Z - 0.42, k=6)
        g.putar('baja_gelap', [(0.09, 0.24), (0.11, 0.26), (0.11, 0.42), (0.05, 0.44)], x, y, LAMPU_Z, k=16)
        g.putar('rumah_lampu', [(0.30, 0.0), (0.29, 0.02), (0.12, 0.24), (0.11, 0.25)], x, y, LAMPU_Z, k=24)
        g.putar('lampu_gantung', [(0.265, -0.012), (0.265, 0.004)], x, y, LAMPU_Z, k=24)
    # plin beton di kaki dinding
    g.balok('beton', -X_DINDING, X_DINDING, Y_BELAKANG - 0.06, Y_BELAKANG, 0, 0.18)
    g.balok('beton', X_DINDING - 0.06, X_DINDING, Y_DEPAN, Y_BELAKANG, 0, 0.18)
    a, b = PINTU_Y
    g.balok('beton', -X_DINDING, -X_DINDING + 0.06, Y_DEPAN, a - 0.1, 0, 0.18)
    g.balok('beton', -X_DINDING, -X_DINDING + 0.06, b + 0.1, Y_BELAKANG, 0, 0.18)
    # pintu gulung: bilah, rel, rumah gulungan, tiang pengaman kuning
    n = 20
    for i in range(n):
        g.kotak('pintu', -X_DINDING + 0.05 + 0.012 * (i % 2), (a + b) / 2, (i + 0.5) * PINTU_T / n, 0.05, b - a,
                PINTU_T / n - 0.012)
    for y in (a, b):
        g.kotak('baja_gelap', -X_DINDING + 0.07, y, PINTU_T / 2, 0.14, 0.12, PINTU_T)
        g.silinder('kuning', -X_DINDING + 0.55, y + (0.05 if y == a else -0.05), 0.5, 0.055, 1.0)
        g.silinder('hitam', -X_DINDING + 0.55, y + (0.05 if y == a else -0.05), 0.72, 0.057, 0.12)
    g.kotak('baja_gelap', -X_DINDING + 0.17, (a + b) / 2, PINTU_T + 0.16, 0.34, b - a + 0.24, 0.34)
    return g


def jendela() -> list[tuple]:
    """(x, y, yaw, lebar) tiap jendela tinggi; muka kaca menghadap ke dalam (-y lokal)."""
    out = []
    for a, b in zip(KOLOM_X[:-1], KOLOM_X[1:]):
        out.append(((a + b) / 2, Y_BELAKANG, 0.0, b - a - 2 * JENDELA_SISIP))
    for a, b in zip(KOLOM_Y[:-1], KOLOM_Y[1:]):
        w = b - a - 2 * JENDELA_SISIP
        out.append((-X_DINDING, (a + b) / 2, math.pi / 2, w))        # -y lokal -> +x (ke dalam)
        out.append((X_DINDING, (a + b) / 2, -math.pi / 2, w))
    return out


# --------------------------------------------------------------------------- logistik
def _palet(g, x, y, z=0.0, yaw=0.0):
    """Palet kayu 1.2 x 1.0 x 0.144 m; alas di z."""
    with g.pada(x, y, z, yaw):
        for dy in (-0.44, 0.0, 0.44):
            g.kotak('kayu', 0, dy, 0.011, 1.2, 0.10, 0.022)
            for dx in (-0.53, 0.0, 0.53):
                g.kotak('kayu', dx, dy, 0.067, 0.14, 0.10, 0.09)
        for dx in (-0.53, 0.0, 0.53):
            g.kotak('kayu', dx, 0, 0.117, 0.14, 1.0, 0.010)
        for i in range(6):
            g.kotak('kayu', 0, -0.44 + i * 0.176, 0.133, 1.2, 0.12, 0.022)


def _muatan(g, x, y, z, jenis):
    """Isi satu tempat palet di rak: tumpukan kardus atau bak plastik."""
    _palet(g, x, y, z)
    z += 0.144
    if jenis == 'kardus':
        for i, dx in enumerate((-0.30, 0.30)):
            for j, dy in enumerate((-0.24, 0.24)):
                for k in range(2):
                    if (i, j, k) == (1, 0, 1):
                        continue
                    g.kotak('kardus' if (i + j + k) % 2 else 'kardus_tua', x + dx, y + dy, z + 0.2 + 0.4 * k,
                            0.56, 0.45, 0.385)
                    g.kotak('lakban', x + dx, y + dy, z + 0.2 + 0.4 * k, 0.06, 0.452, 0.387)
    elif jenis == 'bak':
        for dx in (-0.30, 0.30):
            for k in range(2):
                g.kotak('bak', x + dx, y, z + 0.17 + 0.35 * k, 0.55, 0.85, 0.30)
                g.kotak('bak', x + dx, y, z + 0.32 + 0.35 * k, 0.58, 0.88, 0.035)
    elif jenis == 'peti':
        g.kotak('kardus', x, y, z + 0.40, 1.08, 0.90, 0.80)
        g.kotak('lakban', x, y, z + 0.40, 0.07, 0.902, 0.802)


RAK_X = (-7.6, -4.9, -2.2)           # as tiang rak
RAK_Y = (6.10, 7.05)
RAK_Z = (0.0, 1.50, 2.80)            # muka atas balok tiap tingkat (0 = lantai)
RAK_ISI = (('kardus', 'bak', 'kardus', 'peti'), ('peti', 'kardus', None, 'bak'), ('bak', None, 'kardus', 'kardus'))


def rak() -> Kelompok:
    g = Kelompok()
    y0, y1 = RAK_Y
    for x in RAK_X:
        for y in (y0, y1):
            g.kotak('rak_tiang', x, y, 1.95, 0.09, 0.07, 3.9)
            g.kotak('baja_gelap', x, y, 0.006, 0.16, 0.14, 0.012)
        L, a = math.hypot(y1 - y0, 0.75), math.atan2(0.75, y1 - y0)
        for i in range(5):
            g.kotak('rak_tiang', x, (y0 + y1) / 2, 0.45 + i * 0.75, 0.03, L - 0.04, 0.03, r=a if i % 2 else -a)
        g.kotak('kuning', x, y0 - 0.09, 0.2, 0.16, 0.05, 0.4)                    # pelindung kaki
    for xa, xb in zip(RAK_X[:-1], RAK_X[1:]):
        for z in RAK_Z[1:]:
            for y in (y0, y1):
                g.kotak('rak_balok', (xa + xb) / 2, y, z - 0.06, xb - xa - 0.09, 0.05, 0.12)
            for i in range(5):
                g.kotak('logam', xa + (i + 0.5) * (xb - xa) / 5, (y0 + y1) / 2, z - 0.012, 0.10, y1 - y0 - 0.05, 0.024)
    for t, z in enumerate(RAK_Z):
        for i, isi in enumerate(RAK_ISI[t]):
            if isi:
                bay = i // 2
                x = RAK_X[bay] + (0.69 if i % 2 == 0 else 2.01)
                _muatan(g, x, (y0 + y1) / 2, z, isi)
    return g


PALET_BUNGKUS = ((-0.95, 6.45), (0.55, 6.45), (-7.35, 1.75))


def palet() -> Kelompok:
    """Palet kardus terbungkus plastik + hand pallet terparkir."""
    g = Kelompok()
    for (x, y), tinggi in zip(PALET_BUNGKUS, (3, 3, 2)):
        _palet(g, x, y)
        for k in range(tinggi):
            for i, dx in enumerate((-0.37, 0.0, 0.37)):
                for j, dy in enumerate((-0.235, 0.235)):
                    g.kotak('kardus' if (i + j + k) % 3 else 'kardus_tua', x + dx, y + dy, 0.144 + 0.19 + 0.38 * k,
                            0.362, 0.46, 0.372)
        h = 0.38 * tinggi
        g.kotak('plastik', x, y, 0.144 + h / 2 + 0.004, 1.145, 0.965, h + 0.03)
    # hand pallet: garpu di dalam palet kiri, tuas ke arah +x (jalur jalan)
    with g.pada(-6.05, 1.75, 0, 0.0):
        for dy in (-0.22, 0.22):
            g.kotak('angkut', -0.62, dy, 0.078, 1.22, 0.15, 0.045)
            g.silinder('hitam', -1.10, dy, 0.041, 0.040, 0.09, 'y')
        g.kotak('angkut', 0.04, 0, 0.20, 0.14, 0.56, 0.30)
        g.kotak('angkut', 0.12, 0, 0.36, 0.20, 0.22, 0.10)
        g.silinder('logam', 0.17, 0, 0.36, 0.05, 0.36)
        for dy in (-0.08, 0.08):
            g.silinder('hitam', 0.17, dy, 0.09, 0.09, 0.055, 'y', k=18)
        a, b = (0.19, 0, 0.50), (0.46, 0, 1.12)
        g.ruas('hitam', a, b, 0.022)
        for s in (-1, 1):
            g.ruas('hitam', b, (0.50, s * 0.14, 1.20), 0.018)
            g.ruas('hitam', (0.50, s * 0.14, 1.20), (0.53, s * 0.10, 1.27), 0.018)
        g.ruas('hitam', (0.53, -0.10, 1.27), (0.53, 0.10, 1.27), 0.018)
    return g


# --------------------------------------------------------------------------- utilitas di dinding belakang
PANEL_X = (2.55, 3.45)               # dua lemari panel listrik dinding
APAR_X = 1.72
P3K_X = 6.45
HIDRAN_X = 5.10


def utilitas() -> Kelompok:
    g = Kelompok()
    yb = Y_BELAKANG
    # pipa memanjang di atas jendela, dengan braket
    for bahan, z, r, y in (('pipa_merah', 6.22, 0.055, yb - 0.36), ('pipa_biru', 3.62, 0.04, yb - 0.36),
                           ('pipa_abu', 3.50, 0.028, yb - 0.36)):
        g.silinder(bahan, 0, y, z, r, 2 * X_DINDING - 0.7, 'x', k=14)
        for x in (-7.9, -5.8, -3.2, -1.3, 1.3, 3.2, 5.8, 7.9):            # di antara kolom
            g.kotak('baja_gelap', x, yb - 0.19, z - r - 0.012, 0.05, 0.38, 0.024)
            g.silinder(bahan, x + 0.5, y, z, r * 1.25, 0.06, 'x', k=14)            # sambungan
    # turunan: hidran (merah) dan angin (biru) dengan katup
    g.silinder('pipa_merah', HIDRAN_X - 0.22, yb - 0.36, 3.73, 0.045, 4.98)
    g.silinder('pipa_biru', 7.7, yb - 0.36, 2.4, 0.03, 2.4)
    g.silinder('logam', 7.7, yb - 0.36, 1.2, 0.05, 0.14)
    g.silinder('kuning', 7.7, yb - 0.44, 1.35, 0.06, 0.02, 'y')
    # kotak hidran
    g.kotak('merah', HIDRAN_X, yb - 0.25, 0.85, 0.66, 0.34, 0.80)
    g.kotak('merah_tua', HIDRAN_X, yb - 0.425, 0.85, 0.56, 0.012, 0.70)
    g.kotak('logam', HIDRAN_X + 0.22, yb - 0.44, 0.85, 0.025, 0.02, 0.12)
    # panel listrik dinding
    for i, x in enumerate(PANEL_X):
        g.kotak('panel_abu', x, yb - 0.15, 1.25, 0.78, 0.28, 1.70)
        g.kotak('panel_tepi', x, yb - 0.295, 1.25, 0.70, 0.012, 1.62)
        g.kotak('hitam', x + 0.28, yb - 0.31, 1.25, 0.03, 0.025, 0.14)
        for k in range(4):
            g.kotak('hitam', x, yb - 0.303, 0.56 + 0.035 * k, 0.36, 0.006, 0.014)
        g.kotak('baja_gelap', x, yb - 0.24, 2.73, 0.22, 0.09, 1.26)                 # kanal naik ke baki kabel
    # baki kabel (cable tray) mendatar di z = 3.35, tepat di bawah pipa
    x0, x1, z = -1.6, 4.3, 3.30
    ya, yc = yb - 0.58, yb - 0.30                                                  # di depan muka kolom
    for y in (ya, yc):
        g.balok('baki', x0, x1, y - 0.008, y + 0.008, z, z + 0.08)
    for x in np.arange(x0 + 0.1, x1, 0.3):
        g.balok('baki', x - 0.02, x + 0.02, ya, yc, z, z + 0.012)
    for y, b in ((-0.36, 'kabel'), (-0.44, 'kabel_abu'), (-0.51, 'kabel')):
        g.silinder(b, (x0 + x1) / 2, yb + y, z + 0.035, 0.022, x1 - x0 - 0.04, 'x', k=8)
    for x in (-1.3, 0.75, 2.1, 3.95):
        g.kotak('baja_gelap', x, yb - 0.295, z - 0.015, 0.04, 0.59, 0.03)
    # APAR di braket
    x, y, zz = APAR_X, yb - 0.17, 0.62
    g.putar('merah', [(0.075, 0.0), (0.085, 0.03), (0.085, 0.42), (0.06, 0.48), (0.03, 0.50)], x, y, zz, k=20)
    g.silinder('hitam', x, y, zz + 0.53, 0.022, 0.06)
    g.kotak('hitam', x + 0.03, y, zz + 0.575, 0.15, 0.02, 0.018)
    g.ruas('hitam', (x - 0.03, y, zz + 0.54), (x - 0.12, y, zz + 0.40), 0.010, k=8)
    g.ruas('hitam', (x - 0.12, y, zz + 0.40), (x - 0.11, y, zz + 0.12), 0.010, 0.016, k=8)
    g.kotak('putih', x, y - 0.0855, zz + 0.24, 0.10, 0.004, 0.14)
    g.kotak('baja_gelap', x, yb - 0.04, zz + 0.25, 0.05, 0.08, 0.36)
    # kotak P3K (palang hijau digambar di tekstur)
    g.kotak('putih', P3K_X, yb - 0.09, 1.55, 0.42, 0.16, 0.34)
    return g


# --------------------------------------------------------------------------- lemari kontrol (titik acu: pusat alas)
def lemari() -> Kelompok:
    """Lemari kontrol robot 1.0 x 0.5 x 1.9 m, muka ke -y; layar, tombol, pegangan, kisi, dan kipas."""
    g = Kelompok()
    w, d, h = 1.0, 0.5, 1.9
    g.kotak('hitam', 0, 0, 0.05, w - 0.03, d - 0.03, 0.10)
    g.kotak('lemari', 0, 0, 0.10 + (h - 0.10) / 2, w, d, h - 0.10)
    g.kotak('lemari_atap', 0, 0, h + 0.012, w + 0.04, d + 0.04, 0.024)
    ym = -d / 2
    for i, (x0, x1) in enumerate(((-0.48, -0.004), (0.004, 0.48))):               # dua daun pintu
        g.balok('panel_tepi', x0, x1, ym - 0.012, ym + 0.002, 0.14, h - 0.05)
    for z in (0.35, 1.70):
        for x in (-0.485, 0.485):
            g.silinder('logam', x, ym - 0.012, z, 0.010, 0.10, k=8)
    g.kotak('hitam', 0.05, ym - 0.028, 0.95, 0.025, 0.03, 0.18)
    # panel operator (HMI) di daun kiri
    g.kotak('hitam', -0.245, ym - 0.022, 1.42, 0.38, 0.022, 0.27)
    for i, b in enumerate(('hijau', 'kuning', 'biru')):
        g.silinder(b, -0.36 + 0.075 * i, ym - 0.022, 1.20, 0.016, 0.022, 'y', k=12)
    g.silinder('kuning', -0.105, ym - 0.018, 1.20, 0.032, 0.014, 'y', k=18)
    g.silinder('merah', -0.105, ym - 0.036, 1.20, 0.022, 0.026, 'y', k=18)
    # kisi udara di daun kanan (atas dan bawah)
    for zc in (0.38, 1.62):
        for k in range(6):
            g.kotak('hitam', 0.245, ym - 0.0135, zc + (k - 2.5) * 0.024, 0.26, 0.005, 0.011)
    g.kotak('kabel_abu', 0.30, 0.0, h + 0.06, 0.16, 0.16, 0.08)
    # samping: sakelar utama merah-kuning
    g.kotak('kuning', w / 2 + 0.005, -0.08, 1.25, 0.012, 0.12, 0.12)
    g.kotak('merah', w / 2 + 0.022, -0.08, 1.25, 0.03, 0.03, 0.09)
    return g


# --------------------------------------------------------------------------- operator (titik acu: antara kedua kaki)
def operator() -> Kelompok:
    """Operator sederhana 1.74 m menghadap +y: helm, rompi reflektif, tablet di tangan kiri; tanpa wajah rinci."""
    g = Kelompok()
    for s in (-1, 1):
        x = 0.105 * s
        g.badan('sepatu', [(0.0, 0.050, 0.135, x, 0.045), (0.05, 0.050, 0.135, x, 0.045),
                           (0.085, 0.045, 0.085, x, 0.0), (0.12, 0.042, 0.055, x, -0.015)], k=16)
        g.badan('celana', [(0.09, 0.062, 0.068, x, -0.015), (0.28, 0.064, 0.072, x, -0.012),
                           (0.50, 0.066, 0.074, x * 0.98, 0.0), (0.74, 0.084, 0.092, x * 0.92, 0.0),
                           (0.90, 0.090, 0.108, x * 0.80, 0.0)], k=16)
    g.badan('celana', [(0.84, 0.165, 0.110, 0, 0), (0.92, 0.172, 0.116, 0, 0), (1.00, 0.165, 0.112, 0, 0)])
    g.badan('hitam', [(0.985, 0.170, 0.116, 0, 0), (1.025, 0.170, 0.116, 0, 0)])                    # sabuk pinggang
    g.badan('kemeja', [(1.02, 0.160, 0.108, 0, 0), (1.20, 0.178, 0.118, 0, 0), (1.36, 0.196, 0.120, 0, 0),
                       (1.44, 0.176, 0.098, 0, -0.005), (1.485, 0.075, 0.062, 0, -0.005)])
    g.badan('rompi', [(1.00, 0.172, 0.121, 0, 0), (1.20, 0.187, 0.128, 0, 0), (1.36, 0.202, 0.130, 0, 0),
                      (1.442, 0.183, 0.106, 0, -0.005), (1.472, 0.115, 0.084, 0, -0.005)])   # selalu di luar kemeja
    for z in (1.09, 1.22):                                                                         # pita pantul
        a = 0.172 + 0.075 * (z - 1.0)
        g.badan('reflektif', [(z, a + 0.0035, 0.1285, 0, 0), (z + 0.045, a + 0.0065, 0.1305, 0, 0)])
    for s in (-1, 1):
        g.kotak('reflektif', 0.095 * s, 0.1275, 1.315, 0.04, 0.010, 0.11, r=0.01)
    # leher, kepala, helm
    g.silinder('kulit', 0, 0.0, 1.50, 0.050, 0.10)
    g.bola('kulit', 0, 0.012, 1.615, 0.077, 0.094, 0.112)
    g.bola('rambut', 0, -0.008, 1.612, 0.079, 0.090, 0.100, mulai=-35)
    g.bola('helm', 0, 0.0, 1.648, 0.108, 0.128, 0.112, mulai=0, k=24)
    g.putar('helm', [(0.112, 0.0), (0.122, 0.004), (0.110, 0.014)], 0, 0.012, 1.640, k=24, sy=1.24)
    g.bola('helm', 0, 0.0, 1.648, 0.016, 0.133, 0.119, mulai=0, k=16)
    # lengan kanan lurus ke bawah, lengan kiri menekuk memegang tablet
    g.ruas('kemeja', (0.215, 0.0, 1.395), (0.262, -0.02, 1.13), 0.054, 0.045)
    g.ruas('kemeja', (0.262, -0.02, 1.13), (0.262, 0.055, 0.90), 0.044, 0.034)
    g.bola('kulit', 0.262, 0.07, 0.845, 0.032, 0.040, 0.055, k=12, m=6)
    g.ruas('kemeja', (-0.215, 0.0, 1.395), (-0.262, 0.02, 1.14), 0.054, 0.045)
    g.ruas('kemeja', (-0.262, 0.02, 1.14), (-0.13, 0.225, 1.15), 0.044, 0.034)
    g.bola('kulit', -0.095, 0.265, 1.155, 0.038, 0.038, 0.034, k=12, m=6)
    g.kotak('hitam', -0.03, 0.315, 1.205, 0.25, 0.012, 0.175, r=-0.95)
    return g


# --------------------------------------------------------------------------- sisi depan sel dan jalur kabel
def tirai_tiang() -> Kelompok:
    """Satu tiang tirai cahaya (titik acu: pusat alas), lensa menghadap +x."""
    g = Kelompok()
    g.kotak('kuning', 0, 0, 0.008, 0.20, 0.20, 0.016)
    for i in (-1, 1):
        for j in (-1, 1):
            g.silinder('logam', 0.075 * i, 0.075 * j, 0.024, 0.012, 0.018, k=6)
    g.kotak('kuning', 0, 0, 0.13, 0.085, 0.085, 0.23)
    g.kotak('hitam', 0, 0, 0.87, 0.075, 0.075, 1.25)
    g.kotak('lensa_tirai', 0.0385, 0, 0.87, 0.004, 0.034, 1.16)
    g.kotak('kuning', 0, 0, 1.53, 0.085, 0.085, 0.07)
    g.kotak('led_tirai', 0.030, -0.0385, 1.44, 0.018, 0.004, 0.018)
    return g


def jalur_kabel(titik: list[tuple], lebar: float = 0.22, tinggi: float = 0.055) -> Kelompok:
    """Baki kabel di lantai menyusuri titik-titik (ruas sejajar sumbu): dasar, dua bibir, palang, tiga kabel.
    Tinggi 5.5 cm: lewat di bawah rel bawah pagar (8 cm di atas lantai)."""
    g = Kelompok()
    n = len(titik)
    for i, ((xa, ya), (xb, yb)) in enumerate(zip(titik[:-1], titik[1:])):
        L, yaw = math.hypot(xb - xa, yb - ya), math.atan2(yb - ya, xb - xa)
        a = -lebar / 2 if i > 0 else 0.0                 # sambungan sudut: menutup persegi belokan
        b = L + (lebar / 2 if i < n - 2 else 0.0)
        with g.pada(xa, ya, 0, yaw):
            g.balok('baki', a, b, -lebar / 2, lebar / 2, 0.002, 0.008 + 0.0004 * i)
            # bibir berhenti di persegi belokan supaya tidak memotong ruas berikutnya
            la, lb = (lebar / 2 if i > 0 else 0.0), L - (lebar / 2 if i < n - 2 else 0.0)
            for s in (-1, 1):
                # di sisi luar belokan bibir diteruskan sampai sudut
                p = la - lebar if i > 0 and s * _belok(titik, i) < 0 else la
                q = lb + lebar if i < n - 2 and s * _belok(titik, i + 1) < 0 else lb
                g.balok('baki', p, q, *sorted((s * lebar / 2, s * (lebar / 2 - 0.01))), 0.002, tinggi)
            m = max(1, int((lb - la) / 0.35))
            for k in range(m):
                x = la + (k + 0.5) * (lb - la) / m
                g.balok('baki', x - 0.015, x + 0.015, -lebar / 2, lebar / 2, tinggi - 0.006, tinggi)
    for off, bahan, r in ((-0.06, 'kabel', 0.016), (0.0, 'kabel_oranye', 0.012), (0.055, 'kabel_abu', 0.014)):
        p = _geser_jalur(titik, off)
        for a, b in zip(p[:-1], p[1:]):
            g.ruas(bahan, (*a, 0.009 + r), (*b, 0.009 + r), r, k=8)
    return g


def _belok(titik, i) -> float:
    """Arah belokan di titik ke-i: > 0 ke kiri."""
    (xa, ya), (x, y), (xb, yb) = titik[i - 1:i + 2]
    return (x - xa) * (yb - y) - (y - ya) * (xb - x)


def _geser_jalur(titik, off):
    """Jalur sejajar berjarak off (kiri positif) dari polyline tegak lurus."""
    P = [np.array(p, float) for p in titik]
    d = [(b - a) / np.linalg.norm(b - a) for a, b in zip(P[:-1], P[1:])]
    n = [np.array([-u[1], u[0]]) for u in d]
    out = [P[0] + off * n[0]]
    for i in range(1, len(P) - 1):
        out.append(P[i] + off * (n[i - 1] + n[i]))
    out.append(P[-1] + off * n[-1])
    return [tuple(p) for p in out]


def rute_kabel(skenario: str) -> list[tuple]:
    """Dari belakang lemari kontrol, masuk di bawah pagar kiri, ke pedestal lengan (meter s = 4)."""
    x, y = posisi_lemari(skenario)
    yr = y + 0.95                                 # di dalam garis bahaya, di depan sabuk bawah
    return [(x, y + 0.25), (x, yr), (0.0, yr), (0.0, -0.415)]


def posisi_lemari(skenario: str) -> tuple[float, float]:
    """Pusat alas lemari kontrol: di luar pagar kiri, dekat ujung depannya."""
    from lengan_pnp import tampilan as TP
    g = TP.geometri_sel(skenario)
    return (S_NYATA * g['x_kiri'] - 1.25, S_NYATA * g['y_depan'] - 0.10)


# --------------------------------------------------------------------------- konveyor: motor dan papan stasiun
def motor() -> Kelompok:
    """Motor-gir penggerak sabuk (titik acu: sisi rangka sabuk pada muka bawah rangka; keluar ke -y)."""
    g = Kelompok()
    g.kotak('baja_gelap', 0, -0.012, -0.10, 0.26, 0.024, 0.24)                     # pelat dudukan
    g.kotak('motor_gir', 0, -0.10, -0.14, 0.17, 0.15, 0.17)
    g.silinder('logam', 0, -0.03, -0.14, 0.045, 0.05, 'y', k=16)
    g.silinder('motor_biru', 0.20, -0.10, -0.14, 0.072, 0.24, 'x', k=20)
    for k in range(7):
        g.silinder('motor_biru', 0.11 + 0.028 * k, -0.10, -0.14, 0.080, 0.008, 'x', k=20)
    g.silinder('hitam', 0.335, -0.10, -0.14, 0.074, 0.03, 'x', k=20)
    g.kotak('hitam', 0.19, -0.10, -0.045, 0.09, 0.08, 0.05)
    g.ruas('kabel', (0.19, -0.06, -0.058), (0.19, 0.03, -0.058), 0.010, k=8)
    return g


def papan_stasiun() -> Kelompok:
    """Tiang dan pelat papan nomor stasiun di atap portal (titik acu: atap portal), muka ke -y."""
    g = Kelompok()
    g.kotak('baja_gelap', 0, 0, 0.005, 0.14, 0.10, 0.010)
    g.silinder('logam', 0, 0, 0.17, 0.014, 0.32)
    g.kotak('papan_biru', 0, -0.018, 0.43, 0.32, 0.014, 0.32)
    return g


KELOMPOK = {
    'bangunan': bangunan, 'rak': rak, 'palet': palet, 'utilitas': utilitas, 'lemari': lemari,
    'operator': operator, 'tirai': tirai_tiang, 'motor': motor, 'papan': papan_stasiun,
    'kabel_konveyor': lambda: jalur_kabel(rute_kabel('konveyor')),
    'kabel_meja': lambda: jalur_kabel(rute_kabel('meja')),
}


# --------------------------------------------------------------------------- berkas
def segitiga(bagian) -> tuple[np.ndarray, np.ndarray]:
    """(titik n x 3 x 3 pada skala 1, normal n x 3) dari potongan-potongan; segitiga tak berluas dibuang."""
    tri = np.concatenate([v[f] for v, f in bagian]) / S_NYATA
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    pj = np.linalg.norm(n, axis=1)
    baik = pj > 1e-14
    return tri[baik], n[baik] / pj[baik, None]


def obj(isi: dict, nama: str) -> bytes:
    """Satu mesh OBJ untuk banyak bahan: tiap segitiga memakai titik tengah petak palet bahannya. Satu mesh per
    kelompok (bukan per bahan) supaya jumlah panggilan gambar kecil (keputusan L11)."""
    out = [f'# lengan_pnp pabrik {nama} (pabrik_mesh.py, skala 1)']
    daftar_v, daftar_n, muka = {}, {}, []
    bahan = sorted(isi)
    for k, b in enumerate(bahan):
        tri, n = segitiga(isi[b])
        for t, m in zip(np.round(tri, 6) + 0.0, np.round(n, 4) + 0.0):
            im = daftar_n.setdefault('%g %g %g' % tuple(m), len(daftar_n) + 1)
            iv = [daftar_v.setdefault('%.7g %.7g %.7g' % tuple(p), len(daftar_v) + 1) for p in t]
            muka.append('f ' + ' '.join(f'{i}/{k + 1}/{im}' for i in iv))
    out += [f'v {v}' for v in daftar_v] + ['vt %.7g %.7g' % uv_bahan(b) for b in bahan]
    out += [f'vn {n}' for n in daftar_n] + muka
    return ('\n'.join(out) + '\n').encode()


def obj_bidang(quad: list[tuple], nama: str) -> bytes:
    """Mesh OBJ dari bidang-bidang bertekstur: (4 sudut, (u0, v0, u1, v1) dengan v = 0 di bawah gambar)."""
    v, vt, vn, muka = [], [], [], []
    for k, (p, (u0, v0, u1, v1)) in enumerate(quad):
        p = p / S_NYATA
        n = np.cross(p[1] - p[0], p[2] - p[0])
        v += ['v %.7g %.7g %.7g' % tuple(np.round(a, 6) + 0.0) for a in p]
        vt += ['vt %.7g %.7g' % a for a in ((u0, v0), (u1, v0), (u1, v1), (u0, v1))]
        vn.append('vn %g %g %g' % tuple(np.round(n / np.linalg.norm(n), 4) + 0.0))
        a = 4 * k + 1
        muka += [f'f {i}/{i}/{k + 1} {j}/{j}/{k + 1} {m}/{m}/{k + 1}' for i, j, m in ((a, a + 1, a + 2), (a, a + 2, a + 3))]
    return ('\n'.join([f'# lengan_pnp pabrik {nama} (pabrik.py, skala 1)'] + v + vt + vn + muka) + '\n').encode()


@lru_cache(maxsize=None)
def kelompok(nama: str) -> dict[str, list]:
    """{bahan: potongan (v, f)} satu kelompok benda (di-cache)."""
    return {b: L for b, L in sorted(KELOMPOK[nama]().isi.items())}


def semua() -> dict[str, bytes]:
    from lengan_pnp import pabrik
    return pabrik.semua_mesh()


NL_F = b'\nf '                         # awal baris muka (satu segitiga)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    m = ap.add_mutually_exclusive_group(required=True)
    m.add_argument('--tulis')
    m.add_argument('--cek')
    a = ap.parse_args(argv)
    folder = Path(a.tulis or a.cek)
    data = semua()
    gagal = 0
    if a.tulis:
        folder.mkdir(parents=True, exist_ok=True)
        for p in folder.glob('*.*'):
            if p.stem not in data:
                p.unlink()
        for nama, b in data.items():
            (folder / f'{nama}.obj').write_bytes(b)
    for nama, b in data.items():
        p = folder / f'{nama}.obj'
        ok = p.exists() and p.read_bytes() == b and len(b) < BATAS_BYTE
        gagal += not ok
        print(f'{nama:28s} {b.count(NL_F):7d} segitiga {len(b) / 1024:8.0f} kB  {"OK" if ok else "BEDA"}')
    print('total segitiga', sum(b.count(NL_F) for b in data.values()), 'berkas', len(data))
    return 1 if gagal else 0


if __name__ == '__main__':
    sys.exit(main())
