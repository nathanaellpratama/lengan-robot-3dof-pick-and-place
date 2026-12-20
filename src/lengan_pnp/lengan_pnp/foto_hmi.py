"""Potongan foto kamera virtual per keadaan panel (K-H7), dari run `konveyor --panel --foto`.

Pakai: python3 -m lengan_pnp.foto_hmi <folder_run> <folder_keluaran>
Foto kamera sensor 2 Hz (cam_<i>.png, i = 0, 1, ...; waktu ≈ (i + 1) · 0,5 s). Untuk tiap keadaan lengan dan
konveyor yang terjadi, diambil foto 1,0 s setelah transisi (atau di tengah keadaan bila lebih pendek), lalu dibuat
gambar gabungan: foto penuh (diperkecil) + perbesaran menara kanan, menara kiri, dan lampu portal (pose kamera
depan_miring). Tanpa ROS.
"""
from __future__ import annotations

import csv
import json
import re
import sys
from pathlib import Path

from PIL import Image, ImageDraw

PERIODE = 0.5
# kotak potong pada foto 1280×800 kamera depan_miring (x0, y0, x1, y1)
POTONG = {'menara kanan': (765, 355, 825, 425), 'tombol E-stop': (740, 615, 800, 675),
          'portal masuk': (180, 180, 360, 280), 'portal keluar': (1110, 380, 1240, 560)}


def foto_pada(folder: Path, t: float) -> Path | None:
    daftar = {int(re.search(r'_(\d+)\.png$', p.name).group(1)): p for p in folder.glob('*.png')}
    if not daftar:
        return None
    i = min(daftar, key=lambda k: abs((k + 1) * PERIODE - t))
    return daftar[i]


def gabung(p: Path, judul: str, keluar: Path):
    im = Image.open(p).convert('RGB')
    kecil = im.resize((640, 400))
    lebar = 640 + 2 * 200
    kanvas = Image.new('RGB', (lebar, 430), (245, 245, 245))
    kanvas.paste(kecil, (0, 30))
    x, y = 640, 30
    for i, (nama, kotak) in enumerate(POTONG.items()):
        c = im.crop(kotak)
        s = min(196 / c.width, 176 / c.height)
        c = c.resize((int(c.width * s), int(c.height * s)), Image.NEAREST)
        px, py = 640 + 2 + (i % 2) * 200, 30 + (i // 2) * 200
        kanvas.paste(c, (px, py + 18))
        ImageDraw.Draw(kanvas).text((px, py + 2), nama, fill=(0, 0, 0))
    ImageDraw.Draw(kanvas).text((6, 8), judul, fill=(0, 0, 0))
    kanvas.save(keluar)


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    run, keluar = Path(argv[0]), Path(argv[1])
    keluar.mkdir(parents=True, exist_ok=True)
    foto = run / 'foto'
    baris = [json.loads(b) for b in (run / 'status_panel.jsonl').open()]
    # interval keadaan (lengan, konveyor) dari status 5 Hz
    seg = []
    for b in baris:
        k = (b['lengan'], b['konveyor'])
        if not seg or seg[-1][0] != k:
            seg.append([k, b['t'], b['t'], b['menara']])
        seg[-1][2] = b['t']
    dibuat, sudah = [], set()
    for (lg, kv), t0, t1, menara in seg:
        if t1 - t0 < 0.6:
            continue
        for kunci in (('lengan', lg), ('konveyor', kv)):
            if kunci in sudah:
                continue
            t = min(t0 + 1.0, (t0 + t1) / 2)
            p = foto_pada(foto, t)
            if p is None:
                continue
            nama = f'{kunci[0]}_{kunci[1].lower()}.png'
            gabung(p, f'{kunci[0]} = {kunci[1]}  (lengan {lg}, konveyor {kv}, menara {menara}, t = {t:.1f} s, '
                      f'{p.name})', keluar / nama)
            sudah.add(kunci)
            dibuat.append({'berkas': nama, 't': t, 'foto': p.name, 'lengan': lg, 'konveyor': kv, 'menara': menara})
    with (keluar / 'daftar_foto.csv').open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=['berkas', 't', 'foto', 'lengan', 'konveyor', 'menara'])
        w.writeheader()
        w.writerows(dibuat)
    print(f'{len(dibuat)} gambar di {keluar}')


if __name__ == '__main__':
    main()
