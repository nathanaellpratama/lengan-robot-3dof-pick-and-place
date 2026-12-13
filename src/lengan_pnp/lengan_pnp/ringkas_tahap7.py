"""Ringkasan evaluasi tahap 7 (S8) dan konveyor (7D) sesuai docs/skala4_kriteria_tahap7.md.

    ros2 run lengan_pnp ringkas_tahap7     # menulis <hasil>/tahap7/ringkasan.md (+ docs bila skala 4)
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

from lengan_kinematika import skala as SK
from lengan_pnp import tahap7 as T7

NAMA = {'pid_nominal': 'PID nominal', 'pid_tinggi': 'PID tinggi', 'fuzzy': 'PID-fuzzy'}


def wilson(k: int, n: int, z: float = 1.96):
    if n == 0:
        return (float('nan'), float('nan'))
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (max(0.0, c - h), min(1.0, c + h))


def mcnemar_eksak(b: int, c: int) -> float:
    """p dua sisi uji McNemar eksak (binomial, p = 0.5) untuk b, c pasangan sumbang."""
    n = b + c
    if n == 0:
        return 1.0
    k = min(b, c)
    p = sum(math.comb(n, i) for i in range(0, k + 1)) / 2 ** n
    return min(1.0, 2 * p)


def muat_evaluasi():
    ps = T7.muat_pasangan('evaluasi')
    hasil = {}
    for p in ps:
        for k in T7.KONTROLER:
            for m in T7.MASSA:
                f = T7.folder_run('evaluasi', p, k, m) / 'kriteria.json'
                hasil[(p.nama, k, m)] = json.loads(f.read_text()) if f.exists() else None
    return ps, hasil


def _f(x, d=2):
    return '–' if x is None or (isinstance(x, float) and math.isnan(x)) else f'{x:.{d}f}'


def tabel_evaluasi(ps, hasil) -> str:
    L = []
    hilang = [k for k, v in hasil.items() if v is None]
    L.append(f'Run ada: {len(hasil) - len(hilang)} / {len(hasil)}.' + (f' Hilang: {hilang[:6]}' if hilang else ''))
    L += ['', '**Tingkat keberhasilan (K1–K7), selang Wilson 95%.** 0 kg = tanpa objek (K4 lengan, K6, K7 saja), '
          'dilaporkan terpisah.', '',
          '| kontroler | massa | berhasil | Wilson 95% | kategori gagal |', '|---|---|---|---|---|']
    for k in T7.KONTROLER:
        for m in T7.MASSA:
            v = [hasil[(p.nama, k, m)] for p in ps if hasil[(p.nama, k, m)] is not None]
            n, b = len(v), sum(bool(x.get('berhasil')) for x in v)
            lo, hi = wilson(b, n)
            kat = {}
            for x in v:
                if not x.get('berhasil'):
                    kk = x.get('kategori_gagal') or 'lain'
                    kat[kk] = kat.get(kk, 0) + 1
            L.append(f'| {NAMA[k]} | {m:g} kg | {b}/{n} | [{100 * lo:.1f}%, {100 * hi:.1f}%] | '
                     f'{", ".join(f"{a}: {c}" for a, c in sorted(kat.items())) or "–"} |')
    L += ['', '**Gabungan pick and place (6.4 + 12.8 kg) per kontroler:**', '',
          '| kontroler | berhasil | Wilson 95% |', '|---|---|---|']
    for k in T7.KONTROLER:
        v = [hasil[(p.nama, k, m)] for p in ps for m in T7.MASSA[1:] if hasil[(p.nama, k, m)] is not None]
        n, b = len(v), sum(bool(x.get('berhasil')) for x in v)
        lo, hi = wilson(b, n)
        L.append(f'| {NAMA[k]} | {b}/{n} | [{100 * lo:.1f}%, {100 * hi:.1f}%] |')
    # perbandingan berpasangan
    L += ['', '**Perbandingan berpasangan** (pasangan × massa berobjek; b = berhasil hanya di A, c = berhasil hanya di B):', '',
          '| A | B | b | c | McNemar eksak p |', '|---|---|---|---|---|']
    kk = list(T7.KONTROLER)
    for i in range(3):
        for j in range(i + 1, 3):
            b = c = 0
            for p in ps:
                for m in T7.MASSA[1:]:
                    x, y = hasil[(p.nama, kk[i], m)], hasil[(p.nama, kk[j], m)]
                    if x is None or y is None:
                        continue
                    xa, ya = bool(x.get('berhasil')), bool(y.get('berhasil'))
                    b += xa and not ya
                    c += ya and not xa
            pv = f'{mcnemar_eksak(b, c):.3f}' if b + c else 'tidak dihitung (tidak ada pasangan sumbang)'
            L.append(f'| {NAMA[kk[i]]} | {NAMA[kk[j]]} | {b} | {c} | {pv} |')
    # metrik kontinu
    L += ['', '**Metrik kontinu** (median [min, maks] atas 20 pasangan):', '',
          '| kontroler | massa | objek ke tujuan (mm) | galat ujung maks jendela angkat (mm) | galat ujung saat lepas (mm) | '
          'terangkat setelah (s) | RMSE ujung misi (mm) | torsi maks j2 (N·m) |', '|---|---|---|---|---|---|---|---|']

    def st(xs, d=2):
        xs = [x for x in xs if x is not None and not (isinstance(x, float) and math.isnan(x))]
        if not xs:
            return '–'
        return f'{np.median(xs):.{d}f} [{min(xs):.{d}f}, {max(xs):.{d}f}]'
    for k in T7.KONTROLER:
        for m in T7.MASSA:
            v = [hasil[(p.nama, k, m)] for p in ps if hasil[(p.nama, k, m)] is not None]
            L.append(f'| {NAMA[k]} | {m:g} kg | {st([x.get("objek_akhir", {}).get("xy_ke_tujuan_mm") for x in v])} | '
                     f'{st([x["jendela_angkat"]["galat_ujung_maks_mm"] for x in v if "jendela_angkat" in x])} | '
                     f'{st([x.get("galat_ujung_saat_lepas_mm") for x in v])} | '
                     f'{st([x.get("terangkat_setelah_s") for x in v], 3)} | '
                     f'{st([x["tahap5"]["rmse_ujung_mm"] for x in v if "tahap5" in x], 3)} | '
                     f'{st([x["tahap5"]["torsi_maks"][1] for x in v if "tahap5" in x], 1)} |')
    return '\n'.join(L)


def tabel_konveyor() -> str:
    akar = SK.akar_hasil() / 'tahap7' / '7D'
    L = ['| kontroler | massa | siklus berhasil (K2, K3, K5 per objek) | Wilson 95% | K6 akhir | validasi q terukur gagal | '
         'waktu siklus (s) | objek di stasiun keluar, xy maks (mm) | \\|z\\| maks (mm) | galat ujung saat lekat maks (mm) | '
         'galat ujung jendela angkat maks (mm) |', '|---|---|---|---|---|---|---|---|---|---|---|']
    ada = False
    for k in T7.KONTROLER:
        for m in T7.MASSA[1:]:
            f = akar / k / f'massa_{m:g}' / 'analisis.json'
            if not f.exists():
                L.append(f'| {NAMA[k]} | {m:g} kg | (tidak ada) | | | | | | | | |')
                continue
            ada = True
            h = json.loads(f.read_text())
            s = h['siklus']
            lo, hi = wilson(h['n_berhasil'], h['n'])
            ws = h['waktu_siklus_s']
            L.append(f'| {NAMA[k]} | {m:g} kg | {h["n_berhasil"]}/{h["n"]} | [{100 * lo:.1f}%, {100 * hi:.1f}%] | '
                     f'{"ya" if h["K6"] else "TIDAK"} | {h["validasi_q_ukur_gagal_tiap5ms"]} | '
                     f'{min(ws):.2f}–{max(ws):.2f} | {max(x["letak_xy_mm"] for x in s):.2f} | '
                     f'{max(abs(x["letak_z_mm"]) for x in s):.3f} | {max(x["galat_ujung_saat_lekat_mm"] for x in s):.3f} | '
                     f'{max(x["angkat_galat_maks_mm"] for x in s):.2f} |')
    return '\n'.join(L) if ada else '(belum ada hasil konveyor)'


def main(argv=None):
    ps, hasil = muat_evaluasi()
    teks = ('# Evaluasi tahap 7 skala 4 (S8) dan konveyor (7D)\n\n'
            'Kriteria beku: `docs/skala4_kriteria_tahap7.md` (tag `kriteria-beku-tahap7`). '
            '20 pasangan benih 2028, referensi kuintik kita, 3 kontroler, N = 1.\n\n'
            + tabel_evaluasi(ps, hasil) + '\n\n## Konveyor 7D (10 siklus bergantian, satu run per kontroler × massa)\n\n'
            + tabel_konveyor() + '\n')
    f = SK.akar_hasil() / 'tahap7' / 'ringkasan.md'
    f.write_text(teks)
    aw = SK.awalan_docs()
    if aw is not None:
        (Path.home() / 'ros2_ws' / 'docs' / f'{aw}tahap7_evaluasi_tabel.md').write_text(teks)
    print(teks)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
