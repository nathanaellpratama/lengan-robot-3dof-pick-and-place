"""Skenario uji mode panel (K-H2..K-H8, docs/hmi_rancangan.md bagian 7), ditulis sebagai JSON untuk `--skenario`.

Pakai: python3 -m lengan_pnp.skenario_hmi <folder>   (menulis rem.json, stop.json, beku.json, acak_3030.json ...)
Benih: K-H2 2030 (fraksi fase), K-H8 3030-3049. Tanpa ROS.
"""
from __future__ import annotations

import json
import random
import sys
from pathlib import Path

from lengan_pnp import panel as PN

TAHAN_ESTOP = 12.0        # s ESTOP ditahan sebelum reset (> 10,5 s jendela geser K-H2)


def rem(benih: int = 2030) -> list:
    """K-H2: 5 ESTOP lengan pada fase berbeda (turun_ambil, diam_ambil sebelum lekat, angkat/bawa, turun letak,
    kembali), masing-masing ditahan 12 s lalu reset + lengan_start. Run --otomatis --n 6."""
    rng = random.Random(benih)
    fase = [('turun_ambil_0', rng.uniform(0.2, 0.8)),
            ('diam_ambil_1', rng.uniform(0.1, 0.4)),
            (rng.choice(['naik_ambil_2', 'ayun_2']), rng.uniform(0.2, 0.8)),
            ('turun_letak_3', rng.uniform(0.2, 0.8)),
            (rng.choice(['naik_letak_4', 'jalur_a_5']), rng.uniform(0.2, 0.8))]
    out = []
    for lab, f in fase:
        out += [{'fase': lab, 'frac': round(f, 3), 'perintah': 'lengan_estop'},
                {'setelah': TAHAN_ESTOP, 'perintah': 'reset'},
                {'setelah': 1.0, 'perintah': 'lengan_start'}]
    return out


def stop() -> list:
    """K-H3 (3 stop lengan: kosong menuju ambil, membawa, menunggu kubus), K-H4 (konv_stop dengan kubus di sabuk
    masuk dan keluar), K-H6 (iii) tanpa kubus. Run --otomatis --n 6."""
    return [{'fase': 'jalur_a_1', 'frac': 0.5, 'perintah': 'lengan_stop'},
            {'saat': {'lengan': PN.SIAP_HOME}, 'setelah': 3.0, 'perintah': 'lengan_start'},
            {'fase': 'ayun_1', 'frac': 0.5, 'perintah': 'lengan_stop'},
            {'saat': {'lengan': PN.SIAP_HOME}, 'setelah': 3.0, 'perintah': 'konv_stop'},
            {'setelah': 2.0, 'perintah': 'lengan_start'},
            {'saat': {'lengan': PN.TUNGGU}, 'setelah': 5.0, 'perintah': 'lengan_stop'},
            {'saat': {'lengan': PN.SIAP_HOME}, 'setelah': 3.0, 'perintah': 'konv_start'},
            {'setelah': 1.0, 'perintah': 'lengan_start'}]


def beku() -> list:
    """K-H5 (2 ESTOP konveyor: kubus bergerak di sabuk masuk + keluar; kubus di meja putar), K-H6 (ii) sabuk keluar
    ESTOP dan (i) pad letak terisi (kubus beku di pad saat TAHAN). Run --otomatis --n 7."""
    return [{'kondisi': 'dua_sabuk', 'perintah': 'konv_estop'},
            {'setelah': TAHAN_ESTOP, 'perintah': 'reset'},
            {'setelah': 3.0, 'perintah': 'konv_start'},
            {'kondisi': 'putar_aktif', 'perintah': 'konv_estop'},
            {'setelah': TAHAN_ESTOP, 'perintah': 'reset'},
            {'setelah': 1.0, 'perintah': 'konv_start'},
            {'fase': 'naik_letak_3', 'frac': 0.99, 'perintah': 'konv_estop'},
            {'setelah': 0.5, 'perintah': 'reset'},
            {'saat': {'lengan': PN.TUNGGU}, 'setelah': 8.0, 'perintah': 'konv_start'}]


def acak(benih: int) -> list:
    """K-H8: 6-12 perintah acak dari ketujuh jenis pada waktu acak 5-115 s (urut), lalu normalisasi pada 120 s."""
    rng = random.Random(benih)
    n = rng.randint(6, 12)
    jenis = list(PN.PERINTAH)
    pilih = jenis + [rng.choice(jenis) for _ in range(n - len(jenis))] if n >= len(jenis) else rng.sample(jenis, n)
    rng.shuffle(pilih)
    waktu = sorted(round(rng.uniform(5.0, 115.0), 2) for _ in range(n))
    out = [{'t': t, 'perintah': p} for t, p in zip(waktu, pilih)]
    out += [{'t': 120.0, 'perintah': 'reset'}, {'t': 120.5, 'perintah': 'lengan_start'},
            {'t': 121.0, 'perintah': 'konv_start'}]
    return out


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    folder = Path(argv[0])
    folder.mkdir(parents=True, exist_ok=True)
    (folder / 'rem.json').write_text(json.dumps(rem(), indent=1))
    (folder / 'stop.json').write_text(json.dumps(stop(), indent=1))
    (folder / 'beku.json').write_text(json.dumps(beku(), indent=1))
    for b in range(3030, 3050):
        (folder / f'acak_{b}.json').write_text(json.dumps(acak(b), indent=1))
    print(f'skenario ditulis di {folder}')


if __name__ == '__main__':
    main()
