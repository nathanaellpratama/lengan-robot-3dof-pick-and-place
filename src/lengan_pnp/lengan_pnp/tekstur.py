"""Tekstur PNG buatan sendiri untuk tampilan sel kerja (cabang visual). Tanpa ROS.

Semua tekstur dibuat dari kode ini (deterministik, benih tetap), disimpan di `media/` paket dan
dipasang ke share/lengan_pnp/media. Tidak ada gambar unduhan, logo, atau tulisan.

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
from PIL import Image

BENIH = 2026
BATAS_BYTE = 2 * 1024 * 1024        # aturan: < 2 MB per berkas

# jumlah sel/pola per permukaan; dipakai juga oleh lingkungan.py agar ukuran pola cocok
LANTAI_SEL = 48                      # garis grid per sisi lantai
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


def lantai(px_sel: int = 32) -> Image.Image:
    """Lantai beton abu dengan bercak halus dan grid tipis (LANTAI_SEL x LANTAI_SEL sel)."""
    rng = np.random.default_rng(BENIH)
    n = LANTAI_SEL * px_sel
    v = 0.62 + 0.035 * (_derau_halus(n, 12, rng) - 0.5) + 0.02 * (_derau_halus(n, 48, rng) - 0.5)
    garis = np.zeros(n, bool)
    garis[np.arange(n) % px_sel < 2] = True
    m = garis[None, :] | garis[:, None]
    v = np.where(m, v - 0.05, v)
    rgb = np.stack([v * 0.98, v, v * 1.02], -1)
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


TEKSTUR = {'lantai': lantai, 'bahaya': bahaya, 'sabuk': sabuk, 'stiker': stiker}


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
