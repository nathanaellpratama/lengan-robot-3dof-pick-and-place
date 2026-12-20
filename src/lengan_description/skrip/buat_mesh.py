#!/usr/bin/env python3
"""Mesh visual lengan gaya industri, dibuat dari nol dengan numpy (tanpa unduhan, tanpa trimesh).

    python3 src/lengan_description/skrip/buat_mesh.py            # tulis meshes/*.stl
    python3 src/lengan_description/skrip/buat_mesh.py --cek      # bandingkan dengan berkas yang ada

Semua ukuran = SKALA 1 (dari config/skala.yaml, bagian dasar) dalam frame link masing-masing;
Xacro memasang mesh dengan scale = fp (= s), jadi skala 1 dan 4 sama-sama benar.
Keluaran deterministik (tanpa acak, urutan tetap): STL biner, satu warna per berkas (warna dari
material URDF). Bentuk: penampang superellipse yang meruncing (loft), ujung dibulatkan, rumah sendi
silinder dengan tepi fillet, selang kabel = tabung yang menyapu kurva.
Selubung tiap mesh tidak melebihi selubung primitif tahap visual pertama di tiap potongan
(dicek oleh test_mesh.py), jadi celah visual ke benda lain tidak berkurang.
"""
from __future__ import annotations

import argparse
import struct
import sys
from pathlib import Path

import numpy as np
import yaml

AKAR = Path(__file__).resolve().parents[1]
DASAR = yaml.safe_load(open(AKAR / 'config' / 'skala.yaml'))['dasar']
L1, L2, L3 = DASAR['L1'], DASAR['L2'], DASAR['L3']
r1, r2, r3 = DASAR['r1'], DASAR['r2'], DASAR['r3']
r_alas, t_alas = DASAR['r_alas'], DASAR['t_alas']
N_KELILING = 48                     # titik per cincin
BATAS_BYTE = 1_000_000


# --------------------------------------------------------------------------- dasar geometri
def superellipse(a: float, b: float, n: float, k: int = N_KELILING) -> np.ndarray:
    """Titik (u, v) |u/a|^n + |v/b|^n = 1, berlawanan jarum jam mulai dari +u."""
    t = np.linspace(0, 2 * np.pi, k, endpoint=False)
    c, s = np.cos(t), np.sin(t)
    return np.stack([a * np.sign(c) * np.abs(c) ** (2 / n), b * np.sign(s) * np.abs(s) ** (2 / n)], 1)


def loft(cincin: list[np.ndarray], tutup: bool = True) -> tuple[np.ndarray, np.ndarray]:
    """Gabungkan cincin (k x 3, urutan titik sama) menjadi permukaan; tutup kedua ujung dengan kipas."""
    k = len(cincin[0])
    v = np.concatenate(cincin)
    f = []
    for i in range(len(cincin) - 1):
        a, b = i * k, (i + 1) * k
        for j in range(k):
            j1 = (j + 1) % k
            f += [(a + j, b + j, b + j1), (a + j, b + j1, a + j1)]
    if tutup:
        n = len(v)
        v = np.concatenate([v, [cincin[0].mean(0), cincin[-1].mean(0)]])
        a, b = 0, (len(cincin) - 1) * k
        for j in range(k):
            j1 = (j + 1) % k
            f += [(n, a + j1, a + j), (n + 1, b + j, b + j1)]
    f = np.array(f)
    # arah segitiga konsisten di dalam satu loft; tanda keseluruhan bergantung arah cincin dan sumbu.
    # Balik bila volume bertanda negatif, supaya normal STL menghadap KELUAR (pencahayaan benar)
    if tutup and volume_bertanda(v, f) < 0:
        f = f[:, ::-1]
    return v, f


def volume_bertanda(v: np.ndarray, f: np.ndarray) -> float:
    """Volume bertanda permukaan tertutup (positif bila normal menghadap keluar)."""
    t = v[f]
    return float(np.einsum('ij,ij->i', t[:, 0], np.cross(t[:, 1], t[:, 2])).sum() / 6)


def pas(potongan, selubung):
    """Skala tiap potongan (p, a, b, n, cu, cv) agar jari-jari maksimum superellipse <= 0.999 x selubung(p)."""
    out = []
    for p, a, b, n, cu, cv in potongan:
        rmax = np.linalg.norm(superellipse(a, b, n, 360) + (cu, cv), axis=1).max()
        f = min(1.0, 0.999 * selubung(p) / rmax)
        out.append((p, a * f, b * f, n, cu, cv))
    return out


def batang(potongan, sumbu: str = 'x', k: int = N_KELILING):
    """Loft sepanjang sumbu: potongan = [(posisi, a, b, n, pusat_u, pusat_v), ...].
    sumbu x: (u, v) = (y, z); sumbu y: (u, v) = (z, x); sumbu z: (u, v) = (x, y)."""
    cincin = []
    for p, a, b, n, cu, cv in potongan:
        uv = superellipse(a, b, n, k) + (cu, cv)
        if sumbu == 'x':
            c = np.column_stack([np.full(k, p), uv[:, 0], uv[:, 1]])
        elif sumbu == 'y':
            c = np.column_stack([uv[:, 1], np.full(k, p), uv[:, 0]])
        else:
            c = np.column_stack([uv[:, 0], uv[:, 1], np.full(k, p)])
        cincin.append(c)
    return loft(cincin)


def ujung_bulat(p0, p1, a, b, n, jari, m=6, cu=0.0, cv=0.0, depan=True):
    """Potongan tambahan yang membulatkan ujung batang (seperempat lingkaran berjari-jari `jari`)."""
    out = []
    for i in range(1, m + 1):
        th = i / m * np.pi / 2
        d = jari * np.sin(th)
        susut = jari * (1 - np.cos(th))
        p = p1 + d if depan else p0 - d
        out.append((p, max(a - susut, 1e-4), max(b - susut, 1e-4), n, cu, cv))
    return out


def silinder_fillet(r, lebar, fillet, sumbu='y', pusat=(0, 0, 0), m=6, k=N_KELILING):
    """Silinder pendek (rumah sendi) dengan tepi dibulatkan, sepanjang sumbu."""
    pos = [(-lebar / 2 + fillet - fillet * np.cos(th), r - fillet + fillet * np.sin(th))
           for th in np.linspace(0, np.pi / 2, m + 1)]
    pos += [(lebar / 2 - fillet + fillet * np.cos(th), r - fillet + fillet * np.sin(th))
            for th in np.linspace(np.pi / 2, 0, m + 1)]
    v, f = batang([(p, rr, rr, 2, 0, 0) for p, rr in pos], sumbu, k)
    return v + np.asarray(pusat), f


def kotak_bulat(sx, sy, sz, tepi, z0=0.0, n=8, m=5, k=64):
    """Kotak tegak dengan tepi vertikal membulat (superellipse) dan tepi atas dimiringkan/dibulatkan."""
    pot = [(z0, sx / 2, sy / 2, n, 0, 0), (z0 + sz - tepi, sx / 2, sy / 2, n, 0, 0)]
    pot += ujung_bulat(z0, z0 + sz - tepi, sx / 2, sy / 2, n, tepi, m)
    return batang(pot, 'z', k)


def tabung(titik: np.ndarray, r: float, k: int = 16):
    """Tabung berjari-jari r yang menyapu polyline (selang kabel); frame paralel-transport."""
    t = np.gradient(titik, axis=0)
    t /= np.linalg.norm(t, axis=1, keepdims=True)
    nrm = np.cross(t[0], [0, 0, 1.0] if abs(t[0][2]) < 0.9 else [1.0, 0, 0])
    nrm /= np.linalg.norm(nrm)
    cincin = []
    sud = np.linspace(0, 2 * np.pi, k, endpoint=False)
    for i, p in enumerate(titik):
        if i:
            nrm = nrm - np.dot(nrm, t[i]) * t[i]
            nrm /= np.linalg.norm(nrm)
        bn = np.cross(t[i], nrm)
        cincin.append(p + r * (np.outer(np.cos(sud), nrm) + np.outer(np.sin(sud), bn)))
    return loft(cincin)


def gabung(*bagian):
    vs, fs, n = [], [], 0
    for v, f in bagian:
        vs.append(v)
        fs.append(f + n)
        n += len(v)
    return np.concatenate(vs), np.concatenate(fs)


def stl(v: np.ndarray, f: np.ndarray, nama: str) -> bytes:
    """STL biner deterministik (normal dihitung dari segitiga)."""
    tri = v[f]
    nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    pj = np.linalg.norm(nrm, axis=1, keepdims=True)
    nrm = np.where(pj > 0, nrm / np.where(pj > 0, pj, 1), 0)
    kepala = f'lengan_description {nama} (buat_mesh.py, skala 1)'.encode()[:80].ljust(80, b' ')
    data = np.zeros(len(f), dtype=[('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
    data['n'], data['v'] = nrm, tri
    return kepala + struct.pack('<I', len(f)) + data.tobytes()


# --------------------------------------------------------------------------- bagian lengan (skala 1)
def pangkal_kotak():
    """base_link: rumah pangkal, sisi 1.7 r_alas, dari atas pelat dasar sampai 0.55 L1, tepi membulat."""
    s = 1.7 * r_alas
    return kotak_bulat(s, s, 0.55 * L1 - 0.8 * t_alas, 0.10 * s, z0=0.8 * t_alas)


def turet_tiang():
    """link1: tiang bahu dari turet ke sumbu bahu, penampang membulat yang menyempit ke atas."""
    z0, z1 = 0.74 * L1, L1
    pot = [(z0, 0.9 * r1, 1.1 * r1, 4, 0, 0), (0.5 * (z0 + z1), 0.9 * r1, 1.1 * r1, 4, 0, 0),
           (z1, 0.82 * r1, 1.1 * r1, 4, 0, 0)]
    return batang(pot, 'z')


def lengan_bawah_badan():
    """link2 (x: bahu -> siku): penampang superellipse meruncing, lebih tinggi dari lebarnya di pangkal.
    Selubung <= silinder visual pertama: 1.35 r2 (0.12-0.45 L2), 1.18 r2 (0.45-0.72), 1.0 r2 (0.72-0.92)."""
    pot = [(0.12 * L2, 1.20 * r2, 1.34 * r2, 3.2, 0, 0), (0.30 * L2, 1.12 * r2, 1.30 * r2, 3.2, 0, 0),
           (0.45 * L2, 1.02 * r2, 1.17 * r2, 3.0, 0, 0), (0.60 * L2, 0.96 * r2, 1.10 * r2, 3.0, 0, 0),
           (0.72 * L2, 0.92 * r2, 0.99 * r2, 2.8, 0, 0), (0.86 * L2, 0.88 * r2, 0.96 * r2, 2.6, 0, 0)]
    pot = pas(pot, selubung_lengan_bawah)
    a, b = pot[0][1], pot[0][2]
    awal = list(reversed(ujung_bulat(0.12 * L2, 0.12 * L2, a, b, 3.2, 0.25 * r2, depan=False)))
    return batang(awal + pot)


def selubung_lengan_bawah(x: float) -> float:
    """Jari-jari silinder visual pass pertama di link2 pada posisi x (lebih ketat di batas potongan)."""
    u = x / L2
    return (1.35 if u < 0.45 - 1e-9 else 1.18 if u < 0.72 - 1e-9 else 1.0) * r2


def lengan_bawah_siku():
    """link2: rumah siku di x = L2 (sumbu y), jari-jari 1.3 r2, lebar 2.6 r2, tepi fillet."""
    return silinder_fillet(0.999 * 1.3 * r2, 0.999 * 2.6 * r2, 0.3 * r2, "y", (L2, 0, 0))


def lengan_bawah_selang():
    """link2: selang kabel hitam melengkung di sisi +y, dari dekat bahu ke dekat siku."""
    x = np.linspace(0.16 * L2, 0.86 * L2, 40)
    u = (x - x[0]) / (x[-1] - x[0])
    y = 1.55 * r2 + 0.55 * r2 * np.sin(np.pi * u)
    z = 0.35 * r2 + 0.25 * r2 * np.sin(np.pi * u)
    return tabung(np.column_stack([x, y, z]), 0.17 * r2)


def lengan_depan_badan():
    """link3 (x: siku -> ujung): meruncing dari 1.38 r3 ke 1.0 r3 di 0.9 L3, superellipse.
    Selubung <= 1.4 r3 (0-0.35 L3), 1.2 r3 (0.35-0.68), 1.0 r3 (0.68-0.9)."""
    pot = [(0.02 * L3, 1.30 * r3, 1.38 * r3, 3.0, 0, 0), (0.20 * L3, 1.24 * r3, 1.34 * r3, 3.0, 0, 0),
           (0.35 * L3, 1.12 * r3, 1.19 * r3, 2.8, 0, 0), (0.55 * L3, 1.06 * r3, 1.12 * r3, 2.6, 0, 0),
           (0.68 * L3, 0.98 * r3, 0.99 * r3, 2.4, 0, 0), (0.90 * L3, 0.96 * r3, 0.97 * r3, 2.2, 0, 0)]
    return batang(pas(pot, selubung_lengan_depan))


def selubung_lengan_depan(x: float) -> float:
    """Jari-jari silinder visual pass pertama di link3 pada posisi x (lebih ketat di batas potongan)."""
    u = x / L3
    return (1.4 if u < 0.35 - 1e-9 else 1.2 if u < 0.68 - 1e-9 else 1.0) * r3


# --------------------------------------------------------------------------- pustaka mesh kecil (malam D1)
# Ukuran satuan (dipakai ulang lewat <mesh scale>), bukan ukuran nyata: satu berkas untuk semua instansi.
def poligon(r: float, k: int, sudut0: float = 0.0) -> np.ndarray:
    t = sudut0 + np.linspace(0, 2 * np.pi, k, endpoint=False)
    return np.stack([r * np.cos(t), r * np.sin(t)], 1)


def prisma(uv_list, z_list) -> tuple[np.ndarray, np.ndarray]:
    """Loft sumbu z: cincin uv_list[i] (k x 2) pada ketinggian z_list[i]; kedua ujung ditutup."""
    return loft([np.column_stack([uv, np.full(len(uv), z)]) for uv, z in zip(uv_list, z_list)])


def cincin(r_dalam: float, r_luar: float, z0: float, z1: float, k: int = 24):
    """Cincin (annulus) sumbu z, tertutup, normal keluar."""
    t = np.linspace(0, 2 * np.pi, k, endpoint=False)
    c, s_ = np.cos(t), np.sin(t)
    lap = [(r_luar, z0), (r_luar, z1), (r_dalam, z1), (r_dalam, z0)]      # penampang, keliling tertutup
    v = np.concatenate([np.column_stack([r * c, r * s_, np.full(k, z)]) for r, z in lap])
    f = []
    for i in range(4):
        a, b = i * k, ((i + 1) % 4) * k
        for j in range(k):
            j1 = (j + 1) % k
            f += [(a + j, a + j1, b + j1), (a + j, b + j1, b + j)]
    f = np.array(f)
    if volume_bertanda(v, f) < 0:
        f = f[:, ::-1]
    return v, f


def kotak(x0, x1, y0, y1, z0, z1):
    v = np.array([[x, y, z] for z in (z0, z1) for y in (y0, y1) for x in (x0, x1)], float)
    f = np.array([(0, 2, 3), (0, 3, 1), (4, 5, 7), (4, 7, 6), (0, 1, 5), (0, 5, 4),
                  (2, 6, 7), (2, 7, 3), (0, 4, 6), (0, 6, 2), (1, 3, 7), (1, 7, 5)])
    if volume_bertanda(v, f) < 0:
        f = f[:, ::-1]
    return v, f


def geser(bagian, d):
    v, f = bagian
    return v + np.asarray(d, float), f


def putar_x(bagian):
    """Putar 90 derajat terhadap x (sumbu z -> -y)."""
    v, f = bagian
    return v @ np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float).T, f


def k_baut():
    """Kepala baut segi enam (lebar kunci 1, tinggi 0.6, tepi atas dipotong) + ring tipis. Alas di z = 0."""
    rk = 0.5 / np.cos(np.pi / 6)
    kepala = prisma([poligon(rk, 6, np.pi / 6), poligon(rk, 6, np.pi / 6), poligon(0.85 * rk, 6, np.pi / 6)],
                    [0.12, 0.62, 0.72])
    ring = prisma([poligon(0.82, 12)] * 2, [0.0, 0.12])
    return gabung(ring, kepala)


def k_mur():
    """Mur segi enam pada ujung batang ulir yang menonjol. Alas di z = 0."""
    rk = 0.5 / np.cos(np.pi / 6)
    mur = prisma([poligon(0.9 * rk, 6, np.pi / 6), poligon(rk, 6, np.pi / 6), poligon(rk, 6, np.pi / 6),
                  poligon(0.9 * rk, 6, np.pi / 6)], [0.0, 0.08, 0.72, 0.8])
    batang_ = prisma([poligon(0.3, 10)] * 2, [0.8, 1.15])
    return gabung(mur, batang_)


def k_cincin_baut(n: int = 8):
    """Cincin baut lingkar: cincin (jari-jari tengah 1, lebar 0.24) + n kepala baut kecil di atasnya."""
    out = [cincin(0.88, 1.12, 0.0, 0.08, 32)]
    vb, fb = k_baut()
    for i in range(n):
        a = 2 * np.pi * (i + 0.5) / n
        out.append((vb * 0.16 + [np.cos(a), np.sin(a), 0.08], fb))
    return gabung(*out)


def k_tutup_konektor():
    """Konektor bulat: badan bergerigi (jari-jari 1, tinggi 1) + tutup berpinggul + mur pengunci."""
    gerigi = np.array([[(1.0 if j % 2 == 0 else 0.9) * np.cos(t), (1.0 if j % 2 == 0 else 0.9) * np.sin(t)]
                       for j, t in enumerate(np.linspace(0, 2 * np.pi, 24, endpoint=False))])
    badan = prisma([poligon(1.05, 24), poligon(1.05, 24)], [0.0, 0.15])
    cincin_g = prisma([gerigi, gerigi], [0.15, 0.6])
    tutup = prisma([poligon(0.8, 24), poligon(0.8, 24), poligon(0.6, 24)], [0.6, 0.95, 1.0])
    return gabung(badan, cincin_g, tutup)


def k_klem():
    """Klem kabel: pita melingkari kabel berjari-jari 1 (sumbu x) + kaki ke permukaan di bawah (-z)."""
    pita = cincin(1.0, 1.25, -0.3, 0.3, 20)
    pita = (pita[0][:, [2, 1, 0]], pita[1])                        # tukar x dan z: sumbu cincin ke x
    pita = (pita[0], pita[1][:, ::-1]) if volume_bertanda(*pita) < 0 else pita
    kaki = kotak(-0.3, 0.3, -0.9, 0.9, -1.45, -1.15)
    sekrup = geser(prisma([poligon(0.18, 8)] * 2, [0.0, 0.12]), (0, 0.65, -1.15))
    sekrup2 = geser(prisma([poligon(0.18, 8)] * 2, [0.0, 0.12]), (0, -0.65, -1.15))
    return gabung(pita, kaki, sekrup, sekrup2)


def k_engsel():
    """Engsel: dua daun (tebal 0.1) berimpit di tabung (sumbu z, jari-jari 0.18, tinggi 1)."""
    tabung_ = prisma([poligon(0.18, 12)] * 2, [0.0, 1.0])
    daun1 = kotak(0.1, 0.9, -0.05, 0.05, 0.05, 0.45)
    daun2 = kotak(-0.9, -0.1, -0.05, 0.05, 0.55, 0.95)
    tutup = geser(prisma([poligon(0.2, 12)] * 2, [0.0, 0.06]), (0, 0, 1.0))
    return gabung(tabung_, daun1, daun2, tutup)


def cincin_poligon(luar: np.ndarray, dalam: np.ndarray, z0: float, z1: float):
    """Cincin berpenampang poligon (luar, dalam: k x 2, urutan sama), sumbu z, tertutup, normal keluar."""
    k = len(luar)
    lap = [(luar, z0), (luar, z1), (dalam, z1), (dalam, z0)]
    v = np.concatenate([np.column_stack([p, np.full(k, z)]) for p, z in lap])
    f = []
    for i in range(4):
        a, b = i * k, ((i + 1) % 4) * k
        for j in range(k):
            j1 = (j + 1) % k
            f += [(a + j, a + j1, b + j1), (a + j, b + j1, b + j)]
    f = np.array(f)
    if volume_bertanda(v, f) < 0:
        f = f[:, ::-1]
    return v, f


def k_pita():
    """Pita klem melingkari kabel berjari-jari 1 (sumbu x), lebar 0.5, dengan telinga baut di -y."""
    pita = cincin(1.0, 1.18, -0.25, 0.25, 20)
    pita = (pita[0][:, [2, 1, 0]], pita[1])
    pita = (pita[0], pita[1][:, ::-1]) if volume_bertanda(*pita) < 0 else pita
    telinga = kotak(-0.25, 0.25, -1.55, -1.1, -0.12, 0.12)
    return gabung(pita, telinga)


def k_segitiga():
    """Piktogram peringatan (tanpa teks): bingkai segitiga + tanda seru dari kotak, tebal 1 (z), sisi ~2."""
    luar = poligon(1.15, 3, np.pi / 2)
    dalam = poligon(0.8, 3, np.pi / 2)
    bingkai = cincin_poligon(luar, dalam, 0.0, 1.0)
    batang_ = kotak(-0.07, 0.07, -0.12, 0.42, 0.0, 1.0)
    titik = kotak(-0.07, 0.07, -0.33, -0.2, 0.0, 1.0)
    return gabung(bingkai, batang_, titik)


KECIL = {
    'k_baut': k_baut,
    'k_mur': k_mur,
    'k_cincin_baut8': lambda: k_cincin_baut(8),
    'k_cincin_baut6': lambda: k_cincin_baut(6),
    'k_tutup_konektor': k_tutup_konektor,
    'k_klem': k_klem,
    'k_engsel': k_engsel,
    'k_pita': k_pita,
    'k_segitiga': k_segitiga,
}


BAGIAN = {
    'pangkal_kotak': pangkal_kotak,
    'turet_tiang': turet_tiang,
    'lengan_bawah_badan': lengan_bawah_badan,
    'lengan_bawah_siku': lengan_bawah_siku,
    'lengan_bawah_selang': lengan_bawah_selang,
    'lengan_depan_badan': lengan_depan_badan,
}


def semua() -> dict[str, bytes]:
    return {nama: stl(*f(), nama) for nama, f in {**BAGIAN, **KECIL}.items()}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--cek', action='store_true', help='hanya bandingkan dengan meshes/ (kode keluar 1 bila beda)')
    ap.add_argument('--keluar', default=str(AKAR / 'meshes'))
    a = ap.parse_args(argv)
    out = Path(a.keluar)
    beda = 0
    for nama, data in semua().items():
        p = out / f'{nama}.stl'
        assert len(data) < BATAS_BYTE, (nama, len(data))
        if a.cek:
            sama = p.exists() and p.read_bytes() == data
            beda += not sama
            print(f'{nama}: {"sama" if sama else "BEDA"}')
        else:
            out.mkdir(parents=True, exist_ok=True)
            p.write_bytes(data)
            print(f'{p} {len(data) // 1024} kB')
    return 1 if beda else 0


if __name__ == '__main__':
    sys.exit(main())
