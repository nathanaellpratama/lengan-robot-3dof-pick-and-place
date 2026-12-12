"""Sistem fuzzy penjadwal gain PID (tahap 5): definisi, inferensi skfuzzy, dan lookup table.

Definisi (disetujui pengguna 2026-12-08, lihat docs/penjelasan.md tahap 5 langkah 3):
- input  e~ = sat(e / E), de~ = sat(de / (omega E)) di [-1, 1], 5 MF segitiga NB NS ZE PS PB
- output kp', kd', ki' di [0, 1], 3 MF segitiga S M B
- Mamdani: AND = min, implikasi = min, agregasi = max, defuzzifikasi centroid (skfuzzy)
- centroid hanya bisa [c_S, c_B] = [1/6, 5/6] -> dinormalisasi ulang ke [0, 1]
- gain: Kp = Kp0 (1 + 0.5 kp'), Kd = Kd0 (1 + kd'), Ki = Ki0 (0.5 + 0.5 ki')

Plugin C++ tidak bisa memanggil Python dan skfuzzy terlalu lambat untuk 1 kHz (~0.4 ms per
evaluasi), jadi permukaan kp', kd', ki' dihitung di sini pada grid N x N lalu disimpan ke
lengan_kontroler/config/fuzzy_tabel.txt; plugin menginterpolasi bilinear (fungsi interpolasi
di bawah adalah algoritma yang sama, untuk uji).

    ros2 run lengan_eksperimen buat_tabel_fuzzy            # tulis ulang tabel (sekitar 20 s)
"""
from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
import skfuzzy as fuzz

LABEL_IN = ('NB', 'NS', 'ZE', 'PS', 'PB')
OUTPUT = ('kp', 'kd', 'ki')

# Batas faktor gain (x nominal) yang dipetakan dari output 0..1
BATAS = {'kp': (1.0, 1.5), 'kd': (1.0, 2.0), 'ki': (0.5, 1.0)}

# Rule base: baris = e~ (NB..PB), kolom = de~ (NB..PB). Lihat tabel 25 aturan di docs.
TABEL_ATURAN = {
    'kp': ('B B B B M', 'B B M M S', 'S S S S S', 'S M M B B', 'M B B B B'),
    'kd': ('S S S M B', 'S S M B B', 'B M S M B', 'B B M S S', 'B M S S S'),
    'ki': ('B B M S S', 'B B B M S', 'S M B M S', 'S M B B B', 'S S M B B'),
}

# Semesta diskret (resolusi untuk inferensi skfuzzy)
U = np.linspace(-1.0, 1.0, 401)
Y = np.linspace(0.0, 1.0, 201)
MF_IN = {
    'NB': fuzz.trapmf(U, [-1, -1, -1, -0.5]),
    'NS': fuzz.trimf(U, [-1, -0.5, 0]),
    'ZE': fuzz.trimf(U, [-0.5, 0, 0.5]),
    'PS': fuzz.trimf(U, [0, 0.5, 1]),
    'PB': fuzz.trapmf(U, [0.5, 1, 1, 1]),
}
MF_OUT = {
    'S': fuzz.trimf(Y, [0, 0, 0.5]),
    'M': fuzz.trimf(Y, [0, 0.5, 1]),
    'B': fuzz.trimf(Y, [0.5, 1, 1]),
}
# Centroid terkecil/terbesar yang mungkin (satu MF S atau B penuh), dihitung dengan fungsi yang
# SAMA dengan inferensi, sehingga titik (0, 0) memetakan tepat ke 0 / 1 (gain = nominal persis)
C_S = fuzz.defuzz(Y, MF_OUT['S'], 'centroid')
C_B = fuzz.defuzz(Y, MF_OUT['B'], 'centroid')


def aturan(nama: str, i: int, j: int) -> str:
    """Label output aturan untuk e~ = LABEL_IN[i], de~ = LABEL_IN[j]."""
    return TABEL_ATURAN[nama][i].split()[j]


def evaluasi(x: float, z: float) -> np.ndarray:
    """Inferensi Mamdani langsung dengan skfuzzy: (kp', kd', ki') di [0, 1] untuk e~ = x, de~ = z."""
    x, z = float(np.clip(x, -1, 1)), float(np.clip(z, -1, 1))
    mx = [fuzz.interp_membership(U, MF_IN[lb], x) for lb in LABEL_IN]
    mz = [fuzz.interp_membership(U, MF_IN[lb], z) for lb in LABEL_IN]
    hasil = np.zeros(3)
    for k, nama in enumerate(OUTPUT):
        agr = np.zeros_like(Y)
        for i in range(5):
            for j in range(5):
                w = min(mx[i], mz[j])                 # AND = min
                if w > 0:                             # implikasi min, agregasi max
                    agr = np.fmax(agr, np.fmin(w, MF_OUT[aturan(nama, i, j)]))
        c = fuzz.defuzz(Y, agr, 'centroid')
        hasil[k] = (c - C_S) / (C_B - C_S)
    return hasil


def buat_tabel(n: int = 201) -> np.ndarray:
    """Tabel (3, n, n): [output, indeks e~, indeks de~] pada grid linspace(-1, 1, n)."""
    g = grid(n)
    t = np.zeros((3, n, n))
    for a, x in enumerate(g):
        for b, z in enumerate(g):
            t[:, a, b] = evaluasi(x, z)
    return t


def grid(n: int) -> np.ndarray:
    """Titik grid; dihitung -1 + i h (h = 2/(n-1)) seperti di C++ supaya titik 0 tepat 0."""
    h = 2.0 / (n - 1)
    return np.array([-1.0 + i * h for i in range(n)])


def simpan(tabel: np.ndarray, path: Path):
    n = tabel.shape[1]
    baris = ['# Lookup table fuzzy penjadwal gain (dibuat oleh lengan_eksperimen/fuzzy.py, JANGAN diedit)',
             '# grid e~ dan de~ = -1 + i*2/(n-1), i = 0..n-1; isi: kp\', kd\', ki\' di [0, 1]',
             '# baris berikut: n, lalu 3 blok (kp, kd, ki) masing-masing n baris (indeks e~) x n kolom (de~)',
             str(n)]
    for k in range(3):
        for a in range(n):
            baris.append(' '.join(repr(float(v)) for v in tabel[k, a]))   # repr: presisi penuh
    Path(path).write_text('\n'.join(baris) + '\n')


def muat(path: Path) -> np.ndarray:
    isi = [b for b in Path(path).read_text().splitlines() if b and not b.startswith('#')]
    n = int(isi[0])
    data = np.array([[float(v) for v in b.split()] for b in isi[1:]])
    if data.shape != (3 * n, n):
        raise ValueError(f'ukuran tabel {data.shape}, seharusnya {(3 * n, n)}')
    return data.reshape(3, n, n)


def interpolasi(tabel: np.ndarray, x: float, z: float) -> np.ndarray:
    """Bilinear, algoritma sama dengan TabelFuzzy::evaluasi di C++."""
    n = tabel.shape[1]
    h = 2.0 / (n - 1)

    def indeks(v):
        u = (min(max(v, -1.0), 1.0) + 1.0) / h
        i = min(int(np.floor(u)), n - 2)
        return i, u - i
    i, fx = indeks(x)
    j, fz = indeks(z)
    t = tabel
    return ((1 - fx) * ((1 - fz) * t[:, i, j] + fz * t[:, i, j + 1])
            + fx * ((1 - fz) * t[:, i + 1, j] + fz * t[:, i + 1, j + 1]))


def faktor_gain(k: np.ndarray) -> np.ndarray:
    """(kp', kd', ki') -> faktor gain x nominal."""
    return np.array([BATAS[n][0] + (BATAS[n][1] - BATAS[n][0]) * k[i] for i, n in enumerate(OUTPUT)])


def path_tabel_sumber() -> Path:
    return Path(__file__).resolve().parents[2] / 'lengan_kontroler' / 'config' / 'fuzzy_tabel.txt'


def survei_selisih(tabel: np.ndarray, n: int = 20000, benih: int = 2026) -> dict:
    """Selisih tabel (interpolasi bilinear) terhadap skfuzzy langsung pada n titik acak seragam
    di [-1, 1]^2 (benih tetap supaya angka di docs dapat diulang). Satuan: output normalisasi."""
    P = np.random.default_rng(benih).uniform(-1.0, 1.0, (n, 2))
    D = np.abs(np.array([interpolasi(tabel, x, z) - evaluasi(x, z) for x, z in P]))
    k = int(D.max(axis=1).argmax())
    return dict(n=n, benih=benih, maks_per_output=D.max(axis=0), maks=float(D.max()),
                p99=float(np.percentile(D, 99)), rata=float(D.mean()), titik_terburuk=P[k])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--n', type=int, default=201)
    ap.add_argument('--keluaran', default=str(Path.home() / 'ros2_ws' / 'src' / 'lengan_kontroler'
                                              / 'config' / 'fuzzy_tabel.txt'))
    ap.add_argument('--survei', type=int, default=0, metavar='N',
                    help='tidak membuat tabel; bandingkan tabel yang ada dengan skfuzzy di N titik acak')
    a = ap.parse_args()
    if a.survei:
        r = survei_selisih(muat(Path(a.keluaran)), a.survei)
        print(f"{r['n']} titik (benih {r['benih']}): maks kp'/kd'/ki' {np.round(r['maks_per_output'], 5)}, "
              f"maks {r['maks']:.5f}, p99 {r['p99']:.2e}, rata {r['rata']:.2e}, "
              f"titik terburuk {np.round(r['titik_terburuk'], 4)}")
        return
    t = buat_tabel(a.n)
    simpan(t, Path(a.keluaran))
    print(f'tabel {a.n}x{a.n} ditulis ke {a.keluaran}; rentang kp\' [{t[0].min():.3g}, {t[0].max():.3g}], '
          f'kd\' [{t[1].min():.3g}, {t[1].max():.3g}], ki\' [{t[2].min():.3g}, {t[2].max():.3g}]')


if __name__ == '__main__':
    main()
