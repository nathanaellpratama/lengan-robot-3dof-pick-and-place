"""Skenario uji mode panel (K-H2..K-H8, docs/hmi_rancangan.md bagian 7), ditulis sebagai JSON untuk `--skenario`.

Pakai: python3 -m lengan_pnp.skenario_hmi <folder>   (rem, stop, beku, lanjut, stop2, acak_3030..3059 .json)
Benih: K-H2 2030, K-H11 2032 (fraksi fase), K-H8 3030-3049 + 3050-3059 (amandemen 1). Tanpa ROS.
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


def lanjut(benih: int = 2032) -> list:
    """K-H11 (amandemen 1): ESTOP lengan pada lima fase gerak (fraksi dari benih 2032), reset 2 s, lengan_start 1 s
    (operator cepat). Informasi: ESTOP diam_ambil sebelum lekat; pembanding E-Stop konveyor (dua sabuk bergerak) dan
    Stop -> SIAP_HOME -> Start. Run --otomatis --n 8."""
    rng = random.Random(benih)
    fase = [('dari_home_0', rng.uniform(0.2, 0.8)), ('turun_ambil_2', rng.uniform(0.2, 0.8)),
            ('naik_ambil_3', rng.uniform(0.2, 0.8)), ('ayun_4', rng.uniform(0.2, 0.8)),
            ('turun_letak_5', rng.uniform(0.2, 0.8))]
    out = []
    for i, (lab, f) in enumerate(fase):
        out += [{'fase': lab, 'frac': round(f, 3), 'perintah': 'lengan_estop'},
                {'setelah': 2.0, 'perintah': 'reset'},
                {'setelah': 1.0, 'perintah': 'lengan_start'}]
        if i == 0:
            out += [{'kondisi': 'dua_sabuk', 'perintah': 'konv_estop'},
                    {'setelah': 2.0, 'perintah': 'reset'},
                    {'setelah': 1.0, 'perintah': 'konv_start'}]
    out += [{'fase': 'diam_ambil_6', 'frac': 0.2, 'perintah': 'lengan_estop'},
            {'setelah': 2.0, 'perintah': 'reset'},
            {'setelah': 1.0, 'perintah': 'lengan_start'},
            {'fase': 'naik_letak_6', 'frac': 0.5, 'perintah': 'lengan_stop'},
            {'saat': {'lengan': PN.SIAP_HOME}, 'setelah': 1.0, 'perintah': 'lengan_start'}]
    return out


def stop2() -> list:
    """K-H10 (amandemen 1): Stop lengan pada enam fase gripper kosong (menunggu kubus di atas stasiun ambil,
    dari_home, turun_ambil, diam_ambil sebelum lekat, jalur_a, TAHAN setelah ESTOP di turun_ambil) dan tiga fase
    membawa (naik_ambil, ayun, turun_letak). Setiap Stop diikuti Start 2 s setelah SIAP_HOME. Run --otomatis --n 5."""
    lagi = {'saat': {'lengan': PN.SIAP_HOME}, 'setelah': 2.0, 'perintah': 'lengan_start'}
    out = [{'saat': {'lengan': PN.TUNGGU}, 'setelah': 0.3, 'perintah': 'lengan_stop'}, dict(lagi),
           {'fase': 'dari_home_0', 'frac': 0.4, 'perintah': 'lengan_stop'}, dict(lagi),
           {'fase': 'turun_ambil_0', 'frac': 0.5, 'perintah': 'lengan_stop'}, dict(lagi),
           {'fase': 'diam_ambil_0', 'frac': 0.2, 'perintah': 'lengan_stop'}, dict(lagi),
           {'fase': 'jalur_a_1', 'frac': 0.5, 'perintah': 'lengan_stop'}, dict(lagi),
           {'fase': 'turun_ambil_1', 'frac': 0.3, 'perintah': 'lengan_estop'},
           {'setelah': 2.0, 'perintah': 'reset'},
           {'setelah': 1.0, 'perintah': 'lengan_stop'}, dict(lagi),
           {'fase': 'naik_ambil_1', 'frac': 0.5, 'perintah': 'lengan_stop'}, dict(lagi),
           {'fase': 'ayun_2', 'frac': 0.5, 'perintah': 'lengan_stop'}, dict(lagi),
           {'fase': 'turun_letak_3', 'frac': 0.5, 'perintah': 'lengan_stop'}, dict(lagi)]
    return out


def stop():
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


def acak2(benih: int) -> list:
    """K-H8 tambahan (amandemen 1, benih 3050-3059): 8-12 perintah, separuhnya lengan_stop / lengan_estop yang dipicu
    saat lengan dalam fase gripper kosong (kondisi 'kosong', paling lambat waktu acak), sisanya acak dari ketujuh jenis
    ditambah perintah tidak sah (tidak dikenal, reset tanpa ESTOP); lalu normalisasi pada 120 s seperti acak()."""
    rng = random.Random(benih)
    n = rng.randint(8, 12)
    waktu = sorted(round(rng.uniform(5.0, 115.0), 2) for _ in range(n))
    out = []
    for t in waktu:
        u = rng.random()
        if u < 0.5:
            out.append({'kondisi': 'kosong', 'atau_t': t,
                        'perintah': 'lengan_stop' if rng.random() < 0.8 else 'lengan_estop'})
        elif u < 0.65:
            out.append({'t': t, 'perintah': rng.choice(['tombol_tak_dikenal', 'reset', 'lengan_start'])})
        else:
            out.append({'t': t, 'perintah': rng.choice(list(PN.PERINTAH))})
    # entri berwaktu mutlak tidak boleh mundur: waktu acak terurut; entri kondisi menunggu paling lama sampai atau_t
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
    (folder / 'lanjut.json').write_text(json.dumps(lanjut(), indent=1))
    (folder / 'stop2.json').write_text(json.dumps(stop2(), indent=1))
    for b in range(3030, 3050):
        (folder / f'acak_{b}.json').write_text(json.dumps(acak(b), indent=1))
    for b in range(3050, 3060):
        (folder / f'acak_{b}.json').write_text(json.dumps(acak2(b), indent=1))
    print(f'skenario ditulis di {folder}')


if __name__ == '__main__':
    main()
