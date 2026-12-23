"""Tekstur PNG buatan sendiri untuk tampilan sel kerja (cabang visual). Tanpa ROS.

Semua tekstur dibuat dari kode ini (deterministik, benih tetap), disimpan di `media/` paket dan
dipasang ke share/lengan_pnp/media. Tidak ada gambar unduhan, logo, atau merek (tulisan K3 sejak visual5).

    python3 -m lengan_pnp.tekstur --tulis src/lengan_pnp/media     # buat ulang semua PNG
    python3 -m lengan_pnp.tekstur --cek src/lengan_pnp/media       # PNG di folder = hasil kode ini?

Ukuran tekstur bergantung pada perbandingan sisi permukaan (bukan skala): tekstur dipetakan
sekali per permukaan, jadi ukuran fisik pola ikut skala dengan sendirinya.
Pemetaan di Gazebo Harmonic (diuji render 2026-12-18): pada <plane> normal z, sumbu u gambar
(lebar) = sumbu x; pada sisi atas <box>, sumbu u = sumbu y kotak. Karena itu `sabuk` (untuk kotak)
dibuat sudah diputar 90 derajat, sedangkan `bahaya` dan `lantai` (untuk plane) tidak.
Lubang `jaring` memakai alpha 0: Gazebo memakai alpha test (potong), terbukti tembus pandang.
"""
from __future__ import annotations

import argparse
import io
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

BENIH = 2026
BATAS_BYTE = 2 * 1024 * 1024        # aturan: < 2 MB per berkas

# jumlah sel/pola per permukaan; dipakai juga oleh lingkungan.py agar ukuran pola cocok
BAHAYA_GARIS = 43                    # pasang garis kuning-hitam per sisi garis bahaya
SABUK_GARIS = 40                     # garis melintang per sabuk


def _derau_halus(n: int, sel: int, rng) -> np.ndarray:
    """Derau nilai halus n x n (grid acak sel x sel diinterpolasi bilinear, berulang di tepi)."""
    g = rng.random((sel + 1, sel + 1))
    g[-1, :], g[:, -1] = g[0, :], g[:, 0]
    x = np.linspace(0, sel, n, endpoint=False)
    i = x.astype(int)
    f = x - i
    a = g[i][:, i] * (1 - f)[None, :] + g[i][:, i + 1] * f[None, :]
    b = g[i + 1][:, i] * (1 - f)[None, :] + g[i + 1][:, i + 1] * f[None, :]
    return a * (1 - f)[:, None] + b * f[:, None]


def _u8(a) -> np.ndarray:
    return np.clip(np.round(np.asarray(a) * 255), 0, 255).astype(np.uint8)


def lantai(n: int = 1024) -> Image.Image:
    """Lantai beton berlapis epoksi abu terang (visual5): rata tanpa grid, bercak halus sangat tipis."""
    rng = np.random.default_rng(BENIH)
    v = 0.655 + 0.030 * (_derau_halus(n, 7, rng) - 0.5) + 0.018 * (_derau_halus(n, 40, rng) - 0.5)
    rgb = np.stack([v * 0.985, v, v * 1.01], -1)
    return Image.fromarray(_u8(rgb), 'RGB')


JARING_PX_SEL = 16           # piksel per sel (malam D6; sebelumnya 32)
JARING_KAWAT = 2             # piksel kawat per sel = 1/8 sel (s = 4: 25 mm pada jarak 0.2 m)
JARING_TEPI = 4              # bingkai tepi panel (dua kali kawat)


def jaring(nx: int = 10, ny: int = 18, px_sel: int = JARING_PX_SEL, kawat: int = JARING_KAWAT,
           tepi: int = JARING_TEPI) -> Image.Image:
    """Jaring kawat logam, nx x ny lubang; lubang transparan (alpha 0, alpha test Gazebo).
    Malam D6: jarak kawat 2x (0.2 m x s/4), kawat 1/8 sel, bingkai tepi 2x kawat, teratur (tanpa pola acak),
    sel sedikit (16 piksel) supaya mipmap Gazebo tetap memuat kawat 1-2 texel pada jarak kamera awal
    (kawat tipis di tekstur besar putus-putus/moire karena alpha rata-rata di mipmap jatuh di bawah ambang)."""
    w, h = nx * px_sel, ny * px_sel
    x, y = np.arange(w), np.arange(h)
    # kawat di tengah tiap batas sel (selaras dengan blok mipmap 2x2) + bingkai tepi
    m = ((x[None, :] + kawat // 2) % px_sel < kawat) | ((y[:, None] + kawat // 2) % px_sel < kawat)
    m[:, :tepi] = True
    m[:, -tepi:] = True
    m[:tepi, :] = True
    m[-tepi:, :] = True
    img = np.zeros((h, w, 4), np.uint8)
    img[..., :3] = _u8((0.66, 0.67, 0.70))
    img[..., 3] = np.where(m, 255, 0)
    return Image.fromarray(img, 'RGBA')


def bahaya(px: int = 64) -> Image.Image:
    """Garis bahaya diagonal kuning-hitam, BAHAYA_GARIS pasang garis sepanjang sisi panjang (u)."""
    w, h = BAHAYA_GARIS * px, px
    x, y = np.arange(w)[None, :], np.arange(h)[:, None]
    kuning = ((x + y) % px) < px / 2
    rgb = np.where(kuning[..., None], (0.95, 0.76, 0.05), (0.07, 0.07, 0.07))
    return Image.fromarray(_u8(rgb), 'RGB')


def sabuk(px: int = 32, lebar: int = 96) -> Image.Image:
    """Sabuk abu gelap dengan garis melintang lebih gelap, untuk sisi atas <box> yang panjangnya di x:
    garis sejajar sumbu u (= y kotak), berulang sepanjang v (= x kotak)."""
    h = SABUK_GARIS * px
    y = np.arange(h)[:, None] + 0 * np.arange(lebar)[None, :]
    v = np.where(y % px < 5, 0.11, 0.21)
    rgb = np.stack([v, v, v * 1.05], -1)
    return Image.fromarray(_u8(rgb), 'RGB')


def stiker(px: int = 96) -> Image.Image:
    """Stiker kardus (malam D7, tanpa teks): putih, bingkai tipis, tiga garis abu (seperti baris cetak,
    bukan huruf), pola batang seperti kode batang dari urutan tetap (bukan acak), kotak hitam kecil."""
    img = np.full((px, px, 3), 0.96)
    img[:2, :] = img[-2:, :] = img[:, :2] = img[:, -2:] = 0.55
    for k, (y0, x1) in enumerate(((8, 70), (16, 54), (24, 62))):
        img[y0:y0 + 4, 8:x1] = 0.55
    img[8:28, 76:88] = 0.08
    lebar = [2, 1, 1, 3, 1, 2, 1, 1, 2, 3, 1, 1, 2, 1, 3, 1, 2, 2, 1, 1, 3, 1, 2, 1, 1, 2, 1, 3, 1, 2, 1, 1]
    x = 8
    for i, w in enumerate(lebar):
        if x + w > px - 8:
            break
        if i % 2 == 0:
            img[40:84, x:x + w * 2] = 0.05
        x += w * 2
    return Image.fromarray(_u8(img), 'RGB')


# --------------------------------------------------------------------------- pabrik (visual5)
# Tulisan memakai huruf bawaan Pillow (tertanam di pustaka, tanpa berkas huruf sistem); semua gambar dibuat di
# sini, tanpa logo atau merek.
def _huruf(ukuran: int):
    return ImageFont.load_default(ukuran)


def _tulis(d: ImageDraw.ImageDraw, x, y, teks, ukuran, warna, tebal=0):
    d.text((x, y), teks, font=_huruf(ukuran), fill=warna, anchor='mm', stroke_width=tebal, stroke_fill=warna)


def dinding(n_rusuk: int = 18, px: int = 16, h: int = 512) -> Image.Image:
    """Panel dinding bergelombang (rusuk tegak): pita bawah biru-abu, atas abu terang; makin ke atas sedikit gelap."""
    w = n_rusuk * px
    x = np.arange(w) % px
    rusuk = np.where(x < 2, -0.055, np.where(x < 4, 0.025, np.where(x >= px - 2, 0.02, 0.0)))
    y = np.linspace(1, 0, h)[:, None]                  # 0 di lantai, 1 di atap
    dasar = np.where(y < 0.20, 0.0, 1.0)[..., None]
    rgb = dasar * np.array([0.70, 0.71, 0.70]) + (1 - dasar) * np.array([0.43, 0.49, 0.54])
    rgb = np.repeat(rgb, w, axis=1) + rusuk[None, :, None] - 0.05 * np.clip(y - 0.6, 0, 1)[..., None]
    garis = np.abs(y[:, 0] - 0.20) < 0.004
    rgb[garis] = (0.33, 0.37, 0.41)
    return Image.fromarray(_u8(rgb), 'RGB')


def jendela(w: int = 256, h: int = 128) -> Image.Image:
    """Kaca jendela tinggi: langit pucat bergradasi dengan awan halus."""
    rng = np.random.default_rng(BENIH + 1)
    y = np.linspace(0, 1, h)[:, None]
    awan = _derau_halus(256, 6, rng)[:h, :w]
    t = np.clip(0.55 * y + 0.35 * awan, 0, 1)[..., None]
    rgb = (1 - t) * np.array([0.66, 0.78, 0.88]) + t * np.array([0.90, 0.94, 0.96])
    return Image.fromarray(_u8(rgb), 'RGB')


def layar(w: int = 256, h: int = 172) -> Image.Image:
    """Layar HMI lemari kontrol: bilah judul, skema dua sabuk + lengan, dua grafik batang, tombol."""
    im = Image.new('RGB', (w, h), (16, 26, 38))
    d = ImageDraw.Draw(im)
    d.rectangle((0, 0, w, 22), fill=(28, 78, 122))
    _tulis(d, 66, 11, 'SEL KERJA 1', 15, (235, 242, 248))
    d.ellipse((w - 22, 5, w - 10, 17), fill=(60, 200, 90))
    for y in (58, 96):
        d.rectangle((14, y, 62, y + 10), fill=(90, 104, 118))
        d.rectangle((108, y, 156, y + 10), fill=(90, 104, 118))
    d.ellipse((74, 70, 96, 92), fill=(60, 150, 215))
    d.line((85, 81, 112, 63), fill=(60, 150, 215), width=6)
    for i, t in enumerate((34, 52, 44, 60, 48)):
        d.rectangle((174 + 14 * i, 112 - t, 183 + 14 * i, 112), fill=(78, 170, 190))
    d.line((170, 113, 246, 113), fill=(150, 165, 178), width=2)
    for i, c in enumerate(((44, 140, 70), (190, 140, 30), (150, 44, 40))):
        d.rounded_rectangle((14 + 80 * i, 136, 82 + 80 * i, 160), 5, fill=c)
    return im


def _segitiga_kuning(d, cx, cy, r):
    P = [(cx, cy - r), (cx + 0.92 * r, cy + 0.62 * r), (cx - 0.92 * r, cy + 0.62 * r)]
    d.polygon(P, fill=(18, 18, 18))
    k = 0.80
    yc = cy + 0.08 * r
    d.polygon([(cx + (x - cx) * k, yc + (y - yc) * k) for x, y in P], fill=(245, 196, 20))


def tanda_listrik(n: int = 160) -> Image.Image:
    im = Image.new('RGB', (n, n), (236, 238, 238))
    d = ImageDraw.Draw(im)
    _segitiga_kuning(d, n / 2, n * 0.56, n * 0.46)
    p = [(0.53, 0.32), (0.41, 0.58), (0.50, 0.58), (0.45, 0.77), (0.61, 0.50), (0.52, 0.50), (0.58, 0.32)]
    d.polygon([(x * n, y * n) for x, y in p], fill=(18, 18, 18))
    return im


def tanda_gerak(n: int = 160) -> Image.Image:
    """Peringatan bagian berputar/terjepit: segitiga kuning dengan dua rol dan panah."""
    im = Image.new('RGB', (n, n), (236, 238, 238))
    d = ImageDraw.Draw(im)
    _segitiga_kuning(d, n / 2, n * 0.56, n * 0.46)
    for x in (0.41, 0.59):
        d.ellipse(((x - 0.085) * n, 0.52 * n, (x + 0.085) * n, 0.69 * n), fill=(18, 18, 18))
        d.ellipse(((x - 0.03) * n, 0.575 * n, (x + 0.03) * n, 0.635 * n), fill=(245, 196, 20))
    d.polygon([(0.5 * n, 0.51 * n), (0.45 * n, 0.42 * n), (0.55 * n, 0.42 * n)], fill=(18, 18, 18))
    d.rectangle((0.482 * n, 0.34 * n, 0.518 * n, 0.43 * n), fill=(18, 18, 18))
    return im


def tanda_apar(w: int = 150, h: int = 200) -> Image.Image:
    im = Image.new('RGB', (w, h), (186, 24, 20))
    d = ImageDraw.Draw(im)
    P = (244, 244, 244)
    d.rectangle((5, 5, w - 6, h - 6), outline=P, width=3)
    d.rounded_rectangle((58, 56, 98, 138), 10, fill=P)
    d.rectangle((70, 40, 86, 58), fill=P)
    d.rectangle((62, 34, 104, 41), fill=P)
    d.line((64, 46, 44, 66, 44, 104), fill=P, width=6, joint='curve')
    _tulis(d, w / 2, 166, 'APAR', 38, P, 1)
    return im


def tanda_p3k(w: int = 200, h: int = 160) -> Image.Image:
    im = Image.new('RGB', (w, h), (240, 242, 240))
    d = ImageDraw.Draw(im)
    H = (12, 128, 70)
    d.rectangle((86, 18, 114, 102), fill=H)
    d.rectangle((58, 46, 142, 74), fill=H)
    _tulis(d, w / 2, 130, 'P3K', 36, H, 1)
    return im


def papan_k3(w: int = 512, h: int = 256) -> Image.Image:
    im = Image.new('RGB', (w, h), (238, 240, 238))
    d = ImageDraw.Draw(im)
    H, B, P = (14, 112, 66), (24, 84, 158), (244, 246, 246)
    d.rectangle((0, 0, w, 74), fill=H)
    _tulis(d, w / 2, 38, 'UTAMAKAN KESELAMATAN', 38, P, 1)
    for i, teks in enumerate(('HELM', 'ROMPI', 'SEPATU')):
        x = 96 + 160 * i
        d.ellipse((x - 48, 92, x + 48, 188), fill=B)
        if i == 0:
            d.pieslice((x - 28, 112, x + 28, 168), 180, 360, fill=P)
            d.rectangle((x - 34, 139, x + 34, 146), fill=P)
        elif i == 1:
            d.polygon([(x - 26, 116), (x - 10, 112), (x, 132), (x + 10, 112), (x + 26, 116), (x + 24, 168),
                       (x - 24, 168)], fill=P)
            d.rectangle((x - 24, 146, x + 24, 152), fill=B)
        else:
            d.polygon([(x - 26, 114), (x - 4, 114), (x - 2, 142), (x + 30, 152), (x + 30, 166), (x - 26, 166)], fill=P)
        _tulis(d, x, 218, teks, 30, (30, 36, 40), 1)
    d.rectangle((0, 0, w - 1, h - 1), outline=H, width=5)
    return im


def nama_lemari(w: int = 320, h: int = 64) -> Image.Image:
    im = Image.new('RGB', (w, h), (32, 44, 58))
    _tulis(ImageDraw.Draw(im), w / 2, h / 2, 'KONTROL ROBOT', 34, (238, 240, 242), 1)
    return im


def teks_lantai(w: int = 832, h: int = 128) -> Image.Image:
    """Tulisan kuning di lantai depan sel (latar transparan, alpha 0/255)."""
    m = Image.new('L', (w, h), 0)
    _tulis(ImageDraw.Draw(m), w / 2, h / 2, 'AREA ROBOT', 118, 255, 3)
    a = np.where(np.asarray(m) >= 128, 255, 0).astype(np.uint8)
    img = np.zeros((h, w, 4), np.uint8)
    img[..., :3] = (205, 158, 30)
    img[..., 3] = a
    return Image.fromarray(img, 'RGBA')


def nomor(k: int, n: int = 160) -> Image.Image:
    im = Image.new('RGB', (n, n), (24, 58, 110))
    d = ImageDraw.Draw(im)
    d.rectangle((4, 4, n - 5, n - 5), outline=(238, 240, 242), width=3)
    _tulis(d, n / 2, 30, 'STASIUN', 27, (238, 240, 242))
    _tulis(d, n / 2, 96, str(k), 104, (238, 240, 242), 3)
    return im


def _palet(nilai) -> Image.Image:
    """Palet satu baris: petak ke-i = nilai(bahan ke-i) dalam 0..1 (urutan pabrik_mesh.PALET)."""
    from lengan_pnp import pabrik_mesh as PM
    a = np.zeros((16, PM.PETAK * PM.LEBAR_PALET, 3))
    for i, b in enumerate(PM.PALET):
        a[:, i * PM.PETAK:(i + 1) * PM.PETAK] = nilai(PM.BAHAN[b])
    return Image.fromarray(np.round(a * 255).astype(np.uint8))


def _srgb(c):
    """Linear -> sRGB: warna SDF linear, sedangkan tekstur warna dibaca Gazebo sebagai sRGB."""
    c = np.asarray(c, float)
    return np.where(c <= 0.0031308, 12.92 * c, 1.055 * c ** (1 / 2.4) - 0.055)


PALET = {'palet_warna': lambda: _palet(lambda m: _srgb(m['rgb'])),
         'palet_kasar': lambda: _palet(lambda m: m['kasar']),
         'palet_logam': lambda: _palet(lambda m: m.get('logam', 0.0)),
         'palet_emisi': lambda: _palet(lambda m: _srgb(m.get('emisi', (0, 0, 0))))}
# Atlas semua tanda dan papan (satu tekstur, satu mesh): nama -> (pembuat, x, y) dalam piksel dari kiri atas.
UKURAN_ATLAS = (1024, 512)
ATLAS = {'k3': (papan_k3, 8, 8), 'nama': (nama_lemari, 536, 8), 'apar': (tanda_apar, 536, 88), 'p3k': (tanda_p3k, 704, 88),
         'listrik': (tanda_listrik, 8, 308), 'gerak': (tanda_gerak, 176, 308),
         **{f'nomor{k}': ((lambda k=k: nomor(k)), 344 + 168 * (k - 1), 308) for k in (1, 2, 3, 4)}}


def tanda() -> Image.Image:
    a = Image.new('RGB', UKURAN_ATLAS, (110, 112, 115))
    for buat, x, y in ATLAS.values():
        a.paste(buat().convert('RGB'), (x, y))
    return a


def kotak_tanda(nama: str) -> tuple[float, float, float, float]:
    """(u0, v0, u1, v1) satu gambar di atlas; v = 0 di bawah."""
    buat, x, y = ATLAS[nama]
    w, h = buat().size
    W, H = UKURAN_ATLAS
    return x / W, 1 - (y + h) / H, (x + w) / W, 1 - y / H


TEKSTUR = {**PALET, 'lantai': lantai, 'bahaya': bahaya, 'sabuk': sabuk, 'stiker': stiker, 'dinding': dinding,
           'jendela': jendela, 'layar': layar, 'teks_lantai': teks_lantai, 'tanda': tanda}


def semua_tekstur() -> dict:
    """TEKSTUR + satu jaring per ukuran panel pagar yang dipakai (tampilan.kunci_jaring)."""
    from lengan_pnp import tampilan as TP
    out = dict(TEKSTUR)
    for k in sorted(TP.kunci_jaring_dipakai()):
        nx, ny = (int(a) for a in k.split('_')[1].split('x'))
        out[k] = (lambda nx=nx, ny=ny: jaring(nx, ny))
    return out


def png(img: Image.Image) -> bytes:
    b = io.BytesIO()
    img.save(b, 'PNG', optimize=True)
    return b.getvalue()


def path(nama: str) -> str:
    """Path absolut tekstur terpasang (share/lengan_pnp/media/<nama>.png)."""
    from ament_index_python.packages import get_package_share_directory
    return str(Path(get_package_share_directory('lengan_pnp')) / 'media' / f'{nama}.png')


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument('--tulis')
    g.add_argument('--cek')
    a = ap.parse_args(argv)
    folder = Path(a.tulis or a.cek)
    gagal = 0
    for nama, f in semua_tekstur().items():
        data = png(f())
        tujuan = folder / f'{nama}.png'
        if a.tulis:
            folder.mkdir(parents=True, exist_ok=True)
            tujuan.write_bytes(data)
        sama = tujuan.exists() and tujuan.read_bytes() == data
        ok = sama and len(data) < BATAS_BYTE
        gagal += not ok
        print(f'{nama:8s} {len(data)/1024:8.1f} kB  {"OK" if ok else "BEDA/TERLALU BESAR"}')
    return 1 if gagal else 0


if __name__ == '__main__':
    sys.exit(main())
