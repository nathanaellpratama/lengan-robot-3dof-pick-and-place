"""Tahap 8: tabel dan grafik ke docs/tahap8_hasil/ dari metrik per run (dipanggil analisis_tahap8)."""
from __future__ import annotations

import csv
import math

import numpy as np

from lengan_eksperimen.grafik_evaluasi import GRID, TEKS, TEKS2, WARNA
from lengan_kinematika import skala as SK
from lengan_pnp import tahap8 as T8
from lengan_pnp.ringkas_tahap7 import mcnemar_eksak, wilson

NAMA = {'pid_nominal': 'PID nominal', 'pid_tinggi': 'PID tinggi', 'fuzzy': 'PID-fuzzy'}
KTR, MASSA = T8.KONTROLER, T8.MASSA
BENTUK = {'pid_nominal': 'o', 'pid_tinggi': 's', 'fuzzy': '^'}
NAN = float('nan')
# resolusi tahap 5 pada skala 4 (rancangan bagian 4); None = hanya syarat relatif 5%
RES = {'mm': 0.04, 's': 1e-3, 'mrad': 0.01, '%': 0.1, 'N·m': 0.0256}


# ------------------------------------------------------------------ pembantu
def a_(x, d=2):
    """Angka dengan koma desimal; NaN = 'tidak tercapai' ditangani pemanggil."""
    if x is None or (isinstance(x, float) and math.isnan(x)):
        return '–'
    return f'{x:.{d}f}'.replace('.', ',')


def kg(m):
    return f'{m:g}'.replace('.', ',')


def ambil(H, kel, k=None, m=None, pas=None):
    return [h for h in H if h['kel'] == kel and (k is None or h['kontroler'] == k)
            and (m is None or abs(h['massa'] - m) < 1e-9) and (pas is None or h['pasangan'] == pas)]


def nilai(runs, nama):
    return np.array([NAN if h.get(nama) is None else h[nama] for h in runs], float)


def berarti(x, acuan, satuan):
    """'−' lebih kecil, '+' lebih besar, '' tidak berarti (relatif >= 5% dan >= resolusi)."""
    if not (np.isfinite(x) and np.isfinite(acuan)):
        return ''
    d = x - acuan
    if abs(d) < 0.05 * abs(acuan) or abs(d) < RES.get(satuan, 0.0) or d == 0:
        return ''
    return ' ▼' if d < 0 else ' ▲'


def tabel(kepala, baris):
    return ['| ' + ' | '.join(kepala) + ' |', '|' + '---|' * len(kepala)] + \
           ['| ' + ' | '.join(str(x) for x in b) + ' |' for b in baris] + ['']


# ------------------------------------------------------------------ tabel
def t_keberhasilan(H):
    L = ['## Tingkat keberhasilan E1 (20 pasangan acak, K1–K7, selang Wilson 95%)', '']
    B, semua = [], True
    for m in MASSA:
        s = [kg(m) + ' kg' + (' (tanpa objek)' if m == 0 else '')]
        for k in KTR:
            R = ambil(H, 'E1_acak', k, m)
            n = sum(h['berhasil'] for h in R)
            lo, hi = wilson(n, len(R))
            semua &= n == len(R)
            s.append(f'{n}/{len(R)} [{a_(100 * lo, 1)}–{a_(100 * hi, 1)}%]')
        B.append(s)
    for nm, ms in (('gabungan 6,4 + 12,8 kg', T8.MASSA_LAMA[1:]), ('gabungan 19,2 + 25,6 kg', T8.MASSA_BERAT)):
        s = [nm]
        for k in KTR:
            R = [h for m in ms for h in ambil(H, 'E1_acak', k, m)]
            n = sum(h['berhasil'] for h in R)
            lo, hi = wilson(n, len(R))
            s.append(f'{n}/{len(R)} [{a_(100 * lo, 1)}–{a_(100 * hi, 1)}%]')
        B.append(s)
    L += tabel(['massa objek', *[NAMA[k] for k in KTR]], B)
    L += ['Dibaca bersama tabel di atas: RMS selisih kecepatan sendi 3 terhadap referensi selama objek dibawa, tanpa derau (rad/s, '
          'median [terkecil–terbesar]; kolom CSV `getaran_bawa_j3`). K1–K7 tidak memeriksa besaran ini.', '']
    S_ = []
    for m in MASSA:
        v = [nilai(ambil(H, 'E1_acak', k, m), 'getaran_bawa_j3') for k in KTR]
        S_.append([kg(m) + ' kg', *[f'{a_(float(np.median(x)), 4)} [{a_(float(x.min()), 4)}–{a_(float(x.max()), 4)}]' for x in v]])
    L += tabel(['massa objek', *[NAMA[k] for k in KTR]], S_)
    if semua:
        L += ['**Semua kontroler lulus semua run, jadi angka ini tidak membedakan kontroler.** Pembedanya hanya metrik kontinu.', '']
    G = []
    for m in MASSA:
        for k in KTR:
            g = {}
            for h in ambil(H, 'E1_acak', k, m):
                if not h['berhasil']:
                    g[h['kategori_gagal']] = g.get(h['kategori_gagal'], 0) + 1
            if g:
                G.append([kg(m) + ' kg', NAMA[k], ', '.join(f'{a}: {b}' for a, b in sorted(g.items()))])
    if G:
        L += ['Kategori gagal (kriteria pertama yang gagal):', ''] + tabel(['massa', 'kontroler', 'jumlah'], G)
    P = []
    for nm, ms in (('6,4 + 12,8 kg', T8.MASSA_LAMA[1:]), ('19,2 + 25,6 kg', T8.MASSA_BERAT)):
        for i, ka in enumerate(KTR):
            for kb in KTR[i + 1:]:
                A = {(h['pasangan'], h['massa']): h['berhasil'] for m in ms for h in ambil(H, 'E1_acak', ka, m)}
                Bb = {(h['pasangan'], h['massa']): h['berhasil'] for m in ms for h in ambil(H, 'E1_acak', kb, m)}
                b = sum(A[x] and not Bb[x] for x in A if x in Bb)
                c = sum(Bb[x] and not A[x] for x in A if x in Bb)
                P.append([nm, NAMA[ka], NAMA[kb], b, c,
                          a_(mcnemar_eksak(b, c), 4) if b + c else 'tidak dihitung (tidak ada pasangan sumbang)'])
    L += ['Perbandingan berpasangan (b = berhasil hanya di A, c = berhasil hanya di B). Daya uji rendah, dua massa '
          'dari pasangan yang sama tidak saling bebas, dan nilai p tidak dikoreksi untuk tiga perbandingan:', '']
    return L + tabel(['massa', 'A', 'B', 'b', 'c', 'p McNemar eksak'], P)


def t_metrik(H, kel, daftar, judul, massa=MASSA, catatan=()):
    """Satu baris per metrik x massa; median [min–maks] bila banyak run; tanda vs PID nominal."""
    L = [judul, '', *catatan, ''] if catatan else [judul, '']
    B = []
    for nm, kunci, sat, d in daftar:
        for m in massa:
            s, acuan = [], None
            for k in KTR:
                v = nilai(ambil(H, kel, k, m), kunci)
                if not len(v):
                    s.append('–')
                    continue
                baik = v[np.isfinite(v)]
                med = float(np.median(baik)) if len(baik) else NAN
                if k == 'pid_nominal':
                    acuan = med if len(baik) == len(v) else NAN
                tanda = '' if k == 'pid_nominal' or len(baik) < len(v) else berarti(med, acuan, sat)
                if kel == 'E3':
                    diam = {kk: all(h['diam'] for h in ambil(H, kel, kk, m)) for kk in (k, 'pid_nominal')}
                    tanda = (tanda if all(diam.values()) and not kunci.startswith('pra_') else '') + \
                        ('' if diam[k] else ' \\*')
                teks = a_(med, d) if len(baik) else 'tidak tercapai'
                if len(v) > 1 and len(baik):
                    teks += f' [{a_(baik.min(), d)}–{a_(baik.max(), d)}]'
                if 0 < len(baik) < len(v):
                    teks += f' ({len(v) - len(baik)}/{len(v)} tidak tercapai)'
                s.append(teks + tanda)
            if all(x in ('–', 'tidak tercapai') for x in s) and m == 0:
                continue
            B.append([nm + (f' ({sat})' if sat else ''), kg(m) + ' kg', *s])
    return L + tabel(['metrik', 'massa', *[NAMA[k] for k in KTR]], B)


M_E1 = [('galat puncak di jendela angkat', 'angkat_puncak_mm', 'mm', 2), ('RMSE ujung misi', 'rmse_ujung_mm', 'mm', 2),
        ('galat puncak di jendela lepas', 'lepas_puncak_mm', 'mm', 2),
        ('overshoot di letak', 'overshoot_letak_mrad', 'mrad', 2),
        ('objek ke tujuan', 'objek_ke_tujuan_mm', 'mm', 2),
        ('selisih kecepatan j3 terhadap referensi saat membawa objek, tanpa derau', 'getaran_bawa_j3', 'rad/s', 4),
        ('torsi puncak j2', 'tau_puncak_j2', 'N·m', 1), ('variasi torsi j3', 'tau_variasi_j3', 'N·m/s', 1)]
M_E3 = [('puncak galat ujung', 'puncak_mm', 'mm', 2), ('waktu ke puncak', 'waktu_puncak_s', 's', 3),
        ('pulih ke ≤ 4 mm', 'pulih_4mm_s', 's', 3), ('pulih ke ≤ 0,4 mm', 'pulih_04mm_s', 's', 3),
        ('settling 2% dari puncak sendiri', 'settling_2persen_s', 's', 3),
        ('lonjakan balik', 'lonjakan_balik_persen', '%', 1), ('integral galat', 'integral_galat_mm_s', 'mm·s', 2),
        ('galat maks 0,5 s sebelum lepas', 'pra_galat_maks_mm', 'mm', 3),
        ('kecepatan sendi maks 0,5 s sebelum lepas', 'pra_qd_maks', 'rad/s', 4),
        ('puncak saat beban muncul (t = 0)', 'muncul_puncak_mm', 'mm', 1),
        ('torsi puncak j2 (seluruh run)', 'tau_puncak_j2', 'N·m', 1),
        ('variasi torsi j3 setelah lepas', 'tau_variasi_j3', 'N·m/s', 1)]


def t_e3(H):
    L = t_metrik(H, 'E3', M_E3, '## E3: beban hilang mendadak di HOME (t = 10 s)', MASSA[1:],
                 ['▼/▲ = lebih kecil/lebih besar secara berarti dibanding PID nominal (≥ 5% dan ≥ resolusi). '
                  'Tanda tidak menyatakan baik atau buruk.', '\\* = lengan belum diam sebelum objek dilepas. Nilainya bergantung '
                  'pada fase osilasi saat dilepas, jadi tidak diberi tanda dan tidak boleh dibandingkan.'])
    B = [[kg(m) + ' kg', *['ya' if h['diam'] else '**tidak diam**' for k in KTR for h in ambil(H, 'E3', k, m)]]
         for m in MASSA[1:]]
    return L + ['Syarat diam sebelum lepas (|q̇| ≤ 0,01 rad/s dan galat ≤ 0,4 mm). Baris "tidak diam" bukan respons '
                'langkah murni:', ''] + tabel(['massa', *[NAMA[k] for k in KTR]], B)


def t_ab(H):
    L = ['## Jalur A (kuintik) dan jalur B (rekaman MoveIt), pasangan utama', '',
         'A dan B berbeda durasi dan bentuk profil sekaligus. Yang dibandingkan adalah urutan kontroler di tiap jalur, '
         'dari kecil ke besar. "≈" berarti selisih dua kontroler yang bersebelahan tidak berarti (< 5% atau < resolusi); '
         'kontroler pertama dan ketiga masih bisa berbeda.', '']
    B = []
    for nm, kunci, sat, d in (('RMSE ujung misi', 'rmse_ujung_mm', 'mm', 2), ('galat puncak misi', 'galat_puncak_mm', 'mm', 2),
                              ('galat puncak di jendela angkat', 'angkat_puncak_mm', 'mm', 2),
                              ('torsi puncak j2', 'tau_puncak_j2', 'N·m', 1)):
        for m in MASSA:
            s, urut = [], []
            for kel in ('E1_utama', 'E2'):
                v = {k: float(nilai(ambil(H, kel, k, m), kunci)[0]) for k in KTR if ambil(H, kel, k, m)}
                s.append(' / '.join(a_(v.get(k, NAN), d) for k in KTR))
                u = sorted(v, key=v.get)
                o = NAMA[u[0]] if u else '–'
                for x, y in zip(u[:-1], u[1:]):
                    o += (' < ' if berarti(v[x], v[y], sat) else ' ≈ ') + NAMA[y]
                urut.append(o)
            B.append([f'{nm} ({sat})', kg(m) + ' kg', s[0], s[1], urut[0], urut[1]])
    L += tabel(['metrik', 'massa', 'A: nominal / tinggi / fuzzy', 'B: nominal / tinggi / fuzzy', 'urutan A', 'urutan B'], B)
    B = [[kg(m) + ' kg', *[(lambda r: ('ya' if r[0]['berhasil'] else f'**tidak** ({r[0]["kategori_gagal"]})') if r else '–')
                           (ambil(H, kel, k, m)) for kel in ('E1_utama', 'E2') for k in KTR]] for m in MASSA]
    return L + ['Lulus K1–K7 (satu run per sel, jadi bukan tingkat keberhasilan):', ''] + \
        tabel(['massa', *['A ' + NAMA[k] for k in KTR], *['B ' + NAMA[k] for k in KTR]], B)


def t_derau(H):
    L = ['## E1-derau: pasangan utama, 6,4 kg, 5 benih', '',
         'Ambang getaran tetap 0,02 rad/s (RMS q̇ pada 0,5 s terakhir). Syarat lekat K2 tetap |q̇| ≤ 0,01 rad/s.', '']
    B = []
    for k in KTR:
        R = ambil(H, 'E1_derau', k)
        g = [max(h[f'getaran_akhir_j{j}'] for j in (1, 2, 3)) for h in R]
        B.append([NAMA[k], ' / '.join(a_(h['lekat_qd'], 4) for h in R), f'{sum(h["K2"] for h in R)}/{len(R)}',
                  ' / '.join(a_(x, 4) for x in g), f'{sum(bool(h["K6"]) for h in R)}/{len(R)}',
                  f'{sum(h["berhasil"] for h in R)}/{len(R)}',
                  a_(float(np.median(nilai(R, 'tau_variasi_j3'))), 0)])
    L += tabel(['kontroler', '|q̇| maks saat jadwal lekat per benih (rad/s)', 'K2 lulus',
                'RMS q̇ akhir per benih, sendi terbesar (rad/s)', 'K6 lulus', 'K1–K7 lulus',
                'variasi torsi j3 (N·m/s)'], B)
    return L + ['Run yang gagal melekat (K2) tetap menjalankan seluruh gerak, tetapi tanpa membawa objek. Karena itu galat '
                'pelacakannya tidak dibandingkan di sini; nilainya ada di tabel lengkap.', '']


def tulis_csv(f, baris):
    kol = list(dict.fromkeys(k for b in baris for k in b))
    with open(f, 'w', newline='') as fh:
        w = csv.DictWriter(fh, kol)
        w.writeheader()
        w.writerows(baris)


# ------------------------------------------------------------------ grafik
def _ax(ax, judul, y, x=None, nol=True, log=False):
    from matplotlib.ticker import FuncFormatter, LogLocator, NullFormatter
    if log:
        ax.set_yscale('log')
        y += ', skala log'
    ax.set_title(judul, fontsize=10, color=TEKS, loc='left')
    ax.set_ylabel(y, fontsize=9, color=TEKS2)
    if x:
        ax.set_xlabel(x, fontsize=9, color=TEKS2)
    ax.tick_params(labelsize=8.5, colors=TEKS2, length=0)
    ax.grid(axis='y', color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for s in ('top', 'right', 'left'):
        ax.spines[s].set_visible(False)
    ax.spines['bottom'].set_color('#bbbbbb')
    ax.yaxis.set_major_formatter(FuncFormatter(lambda v, _: f'{v:g}'.replace('.', ',')))
    if log:
        ax.yaxis.set_major_locator(LogLocator(base=10, subs=(1, 2, 5) if np.ptp(np.log10(ax.get_ylim())) < 3.2 else (1,)))
        ax.yaxis.set_minor_formatter(NullFormatter())
        ax.minorticks_off()
    elif nol:
        ax.set_ylim(0, ax.get_ylim()[1] * 1.03)


def _massa(ax, ms):
    ax.set_xticks(ms)
    ax.set_xticklabels([kg(m) for m in ms])


def _garis(ax, H, kel, kunci, ms, rentang=True, geser=0.28, hanya_diam=False, tanpa_nol=False):
    for i, k in enumerate(KTR):
        x, y, lo, hi = [], [], [], []
        for m in ms:
            v = nilai([h for h in ambil(H, kel, k, m) if not hanya_diam or h['diam']], kunci)
            v = v[np.isfinite(v)]
            if tanpa_nol:                                # 0 s = tidak melewati batas: digambar terpisah
                v = v[v > 0]
            if len(v):
                x.append(m + (i - 1) * geser); y.append(np.median(v)); lo.append(v.min()); hi.append(v.max())
        y, lo, hi = map(np.array, (y, lo, hi))
        ax.plot(x, y, color=WARNA[k], lw=2, marker=BENTUK[k], ms=7, mec='white', mew=1, label=NAMA[k], zorder=3)
        if rentang and len(x):
            ax.vlines(x, lo, hi, color=WARNA[k], lw=1.6, alpha=0.75, zorder=2)
    _massa(ax, ms)


def _simpan(fig, nama, ket, legenda=True, axs0=None):
    if legenda:
        h, l = axs0.get_legend_handles_labels()
        fig.legend(h, l, loc='upper left', bbox_to_anchor=(0.01, 0.995), ncol=3, frameon=False, fontsize=9)
    fig.text(0.012, 0.012, ket, fontsize=8, color=TEKS2, ha='left', va='bottom', wrap=True)
    fig.savefig(T8.DOCS / nama, dpi=160, facecolor='white')
    import matplotlib.pyplot as plt
    plt.close(fig)


def grafik(H):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from lengan_pnp.analisis_tahap8 import seri_e3
    xm = 'massa objek (kg)'

    # G1
    fig, ax = plt.subplots(1, 2, figsize=(10, 4.4))
    for a, (kn, jd) in zip(ax, (('angkat_puncak_mm', 'Galat puncak saat objek diangkat'), ('rmse_ujung_mm', 'RMSE sepanjang misi'))):
        _garis(a, H, 'E1_acak', kn, MASSA)
        _ax(a, jd, 'galat ujung lengan (mm)', xm, log=kn == 'rmse_ujung_mm')
    fig.subplots_adjust(left=0.07, right=0.985, top=0.83, bottom=0.2, wspace=0.2)
    _simpan(fig, 'G1_galat_vs_beban.png', 'E1, lintasan kuintik. Titik = median 20 pasangan objek–tujuan, garis tegak = nilai '
            'terkecil sampai terbesar. 0 kg = tanpa objek. Titik digeser sedikit agar terbaca.', axs0=ax[0])

    # G2
    fig, ax = plt.subplots(2, 2, figsize=(10, 6.6), sharex=True)
    rows = []
    for a, m in zip(ax.ravel(), MASSA[1:]):
        for k in KTR:
            R = ambil(H, 'E3', k, m)
            if not R:
                continue
            f = T8.Tugas('E3', 'utama', k, m).folder
            t, e, dz, _ = seri_e3(f)
            w = (t >= -0.3) & (t <= 1.5)
            a.plot(t[w], dz[w], color=WARNA[k], lw=1.8, label=NAMA[k], ls='-' if R[0]['diam'] else (0, (4, 1.5)))
            ww = (t >= -0.5) & (t <= 4.0)
            for ti, ei, zi in list(zip(t[ww], e[ww], dz[ww]))[::2]:
                rows.append({'massa_kg': m, 'kontroler': k, 't_sejak_lepas_s': round(float(ti), 4),
                             'galat_ujung_mm': round(float(ei), 5), 'galat_vertikal_mm': round(float(zi), 5)})
        a.axvline(0, color='#999999', lw=0.8)
        td = [NAMA[k] for k in KTR for h in ambil(H, 'E3', k, m) if not h['diam']]
        _ax(a, f'{kg(m)} kg' + (f' (belum diam saat dilepas: {", ".join(td)})' if td else ''),
            'simpangan vertikal (mm)', nol=False)
    from matplotlib.ticker import FuncFormatter
    for a in ax[1]:
        a.xaxis.set_major_formatter(FuncFormatter(lambda v, _: f'{v:g}'.replace('.', ',').replace('-', '−')))
        a.set_xlabel('waktu sejak objek dilepas (s)', fontsize=9, color=TEKS2)
    fig.subplots_adjust(left=0.07, right=0.985, top=0.89, bottom=0.13, wspace=0.17, hspace=0.25)
    _simpan(fig, 'G2_respons_lepas.png', 'E3, objek dilepas di udara pada pose HOME. Positif = ujung lengan terdorong ke atas. '
            'Garis putus-putus = lengan belum diam sebelum dilepas. Skala sumbu tegak berbeda tiap panel.', axs0=ax[0, 0])
    tulis_csv(T8.DOCS / 'data_respons_e3.csv', rows)

    # G3
    fig, ax = plt.subplots(1, 3, figsize=(11.5, 4.2))
    for a, (kn, jd, y) in zip(ax, (('puncak_mm', 'Puncak galat', 'galat ujung lengan (mm)'),
                                   ('pulih_4mm_s', 'Waktu pulih ke ≤ 4 mm', 'waktu (s)'),
                                   ('pulih_04mm_s', 'Waktu pulih ke ≤ 0,4 mm', 'waktu (s)'))):
        _garis(a, H, 'E3', kn, MASSA[1:], rentang=False, geser=0.0, hanya_diam=True, tanpa_nol=kn.startswith('pulih'))
        for k in KTR:                                    # penanda kosong = belum diam sebelum lepas
            for h in ambil(H, 'E3', k):
                if not h['diam'] and h[kn] is not None and np.isfinite(h[kn]):
                    a.plot(h['massa'], h[kn], marker=BENTUK[k], ms=7, mfc='white', mec=WARNA[k], mew=1.8, zorder=4)
                if kn.startswith('pulih') and h[kn] == 0:    # tidak pernah melewati batas: tanda silang, tanpa garis
                    a.plot(h['massa'], 0, marker='x', ms=8, mec=WARNA[k], mew=2.2, ls='', zorder=5, clip_on=False)
                    a.annotate(f'{NAMA[k]}: tidak\nmelewati batas', (h['massa'], 0), xytext=(9, 5), textcoords='offset points',
                               fontsize=8, color=TEKS2, va='bottom')
        _ax(a, jd, y, xm)
        a.tick_params(axis='x', pad=8)
    fig.subplots_adjust(left=0.06, right=0.985, top=0.83, bottom=0.21, wspace=0.24)
    _simpan(fig, 'G3_puncak_dan_pemulihan.png', 'E3, satu run per titik (simulasi dapat diulang persis). Penanda kosong = lengan belum diam '
            'sebelum objek\ndilepas, jadi bukan respons langkah murni. Tanda silang (×) = galat tidak pernah melewati batas, '
            'jadi tidak ada waktu pulih dan titiknya tidak disambung.', axs0=ax[0])

    # G4
    fig, ax = plt.subplots(1, 2, figsize=(10.5, 4.6))
    for a, (kn, jd) in zip(ax, (('rmse_ujung_mm', 'RMSE sepanjang misi'), ('galat_puncak_mm', 'Galat puncak sepanjang misi'))):
        pos = []
        for im, m in enumerate(MASSA):
            for ik, k in enumerate(KTR):
                A, B = (nilai(ambil(H, kel, k, m), kn) for kel in ('E1_utama', 'E2'))
                x = im + (ik - 1) * 0.24
                if len(A) and len(B):
                    a.plot([x, x], [A[0], B[0]], color=WARNA[k], lw=2, alpha=0.55, zorder=2)
                if len(A):
                    a.plot(x, A[0], BENTUK[k], color=WARNA[k], ms=7.5, mec='white', mew=1, zorder=3,
                           label=NAMA[k] if im == 0 else None)
                if len(B):
                    a.plot(x, B[0], BENTUK[k], mfc='white', mec=WARNA[k], mew=1.8, ms=7.5, zorder=3)
            pos.append(im)
        a.set_xticks(pos)
        a.set_xticklabels([kg(m) for m in MASSA])
        _ax(a, jd, 'galat ujung lengan (mm)', xm, log=True)
    fig.subplots_adjust(left=0.065, right=0.985, top=0.84, bottom=0.2, wspace=0.18)
    _simpan(fig, 'G4_jalur_A_dan_B.png', 'Pasangan utama, satu run per titik. Penanda penuh = jalur A (kuintik); penanda kosong = jalur B '
            '(rekaman MoveIt, lebih cepat dan berhenti di setiap titik).', axs0=ax[0])

    # G5
    fig, ax = plt.subplots(1, 3, figsize=(11.5, 4.2))
    for a, (kn, jd, y) in zip(ax, (('tau_puncak_j2', 'Torsi puncak sendi 2', 'torsi (N·m)'),
                                   ('tau_puncak_j3', 'Torsi puncak sendi 3', 'torsi (N·m)'),
                                   ('tau_variasi_j3', 'Variasi torsi sendi 3', 'variasi torsi (N·m/s)'))):
        _garis(a, H, 'E1_acak', kn, MASSA)
        _ax(a, jd, y, xm, log=kn == 'tau_variasi_j3')
    ax[0].axhline(SK.EFFORT_MAKS, color='#999999', lw=1, ls='--')
    ax[0].text(0, SK.EFFORT_MAKS * 0.985, 'batas 780 N·m', fontsize=8, color=TEKS2, va='top')
    ax[0].set_ylim(0, 830)
    fig.subplots_adjust(left=0.06, right=0.985, top=0.83, bottom=0.21, wspace=0.26)
    _simpan(fig, 'G5_torsi.png', 'E1, 20 pasangan objek–tujuan (median dan rentang). Variasi torsi = jumlah perubahan torsi per detik; '
            'makin besar, makin kasar perintahnya.', axs0=ax[0])

    # G6
    fig, ax = plt.subplots(1, 2, figsize=(10.5, 4.5), gridspec_kw={'width_ratios': [1, 1.5]})
    for i, k in enumerate(KTR):
        g = [max(h[f'getaran_akhir_j{j}'] for j in (1, 2, 3)) for h in ambil(H, 'E1_derau', k)]
        ax[0].plot(i + np.linspace(-0.14, 0.14, len(g)), g, BENTUK[k], color=WARNA[k], ms=7.5, mec='white', mew=1)
    ax[0].axhline(0.02, color='#999999', lw=1, ls='--')
    ax[0].text(-0.45, 0.0203, 'ambang 0,02', fontsize=8, color=TEKS2, va='bottom')
    ax[0].set_xticks(range(3))
    ax[0].set_xticklabels([NAMA[k] for k in KTR])
    ax[0].set_xlim(-0.5, 2.5)
    _ax(ax[0], 'Getaran: sensor berderau, diam di HOME', 'RMS kecepatan sendi (rad/s)')
    _garis(ax[1], H, 'E1_acak', 'getaran_bawa_j3', MASSA)
    _ax(ax[1], 'Selisih kecepatan sendi 3 terhadap referensi (tanpa derau)', 'RMS selisih kecepatan (rad/s)', xm, log=True)
    fig.subplots_adjust(left=0.075, right=0.985, top=0.84, bottom=0.2, wspace=0.22)
    _simpan(fig, 'G6_getaran.png', 'Kiri: E1-derau 6,4 kg, satu titik per benih, sendi dengan getaran terbesar. Kanan: E1, median dan '
            'rentang 20 pasangan, selama objek dibawa.', axs0=ax[1])

    # G7
    fig, ax = plt.subplots(figsize=(7.6, 4.3))
    for i, k in enumerate(KTR):
        for m in MASSA:
            R = ambil(H, 'E1_acak', k, m)
            if not R:
                continue
            n = sum(h['berhasil'] for h in R)
            lo, hi = wilson(n, len(R))
            x = m + (i - 1) * 0.9
            ax.vlines(x, 100 * lo, 100 * hi, color=WARNA[k], lw=2, alpha=0.75)
            ax.plot(x, 100 * n / len(R), BENTUK[k], color=WARNA[k], ms=8, mec='white', mew=1, label=NAMA[k] if m == 0 else None)
    _massa(ax, MASSA)
    _ax(ax, 'Run yang lulus semua kriteria K1–K7', 'tingkat keberhasilan (%)', xm)
    ax.set_ylim(0, 104)
    fig.subplots_adjust(left=0.09, right=0.98, top=0.83, bottom=0.21)
    _simpan(fig, 'G7_tingkat_keberhasilan.png', 'E1, 20 pasangan per titik; garis tegak = selang Wilson 95%. 0 kg = tanpa objek.\n'
            'Bila semua kontroler 100%, angka ini tidak membedakan kontroler.', axs0=ax)


def tulis(H):
    H = [h for h in H if not h['kel'].startswith('ulang')]
    T8.DOCS.mkdir(parents=True, exist_ok=True)
    tulis_csv(T8.DOCS / 'data_metrik_per_run.csv', H)
    tanda = ['Nilai = median [terkecil–terbesar] dari 20 pasangan. ▼/▲ = lebih kecil/lebih besar secara berarti dibanding '
             'PID nominal (≥ 5% dan ≥ resolusi). Tanda tidak menyatakan baik atau buruk.']
    L = ['# Tahap 8: tabel ringkas', '', 'Dibuat otomatis oleh `ros2 run lengan_pnp analisis_tahap8` dari '
         '`data_metrik_per_run.csv`. Definisi: `docs/tahap8_rancangan.md`. Skala 4, ω = 30 rad/s, c = 4.', '']
    L += t_keberhasilan(H)
    L += t_metrik(H, 'E1_acak', M_E1, '## E1: misi kuintik, 20 pasangan acak', catatan=tanda)
    L += t_e3(H) + t_ab(H) + t_derau(H)
    (T8.DOCS / 'tabel_ringkas.md').write_text('\n'.join(L).rstrip() + '\n')
    # tabel lengkap: semua metrik numerik per skenario
    sat = lambda k: ('mm' if k.endswith('_mm') else 'mm·s' if k.endswith('mm_s') else 'mrad' if 'mrad' in k else 's' if k.endswith('_s')   # noqa: E731
                     else 'N·m/s' if 'variasi' in k else 'N·m' if k.startswith('tau') else '%' if 'persen' in k
                     else 'rad/s' if 'getaran' in k or 'qd' in k else '')
    F = ['# Tahap 8: tabel lengkap', '', 'Dibuat otomatis. Semua metrik numerik per skenario, nama kolom sama dengan '
         '`data_metrik_per_run.csv`. ' + tanda[0], '']
    for kel, jd in (('E1_acak', 'E1, 20 pasangan acak'), ('E1_utama', 'E1, pasangan utama'), ('E2', 'E2, rekaman MoveIt'),
                    ('E3', 'E3, lepas di udara'), ('E1_derau', 'E1-derau, 5 benih')):
        R = ambil(H, kel)
        if not R:
            continue
        kunci = [k for k, v in R[-1].items() if k not in ('massa', 'benih') and not k.startswith('K')
                 and any(isinstance(h.get(k), (int, float)) and not isinstance(h.get(k), bool) for h in R)]
        ms = [m for m in MASSA if ambil(H, kel, m=m)]
        F += t_metrik(H, kel, [(k, k, sat(k), 4) for k in kunci], f'## {jd}', ms)
    (T8.DOCS / 'tabel_lengkap.md').write_text('\n'.join(F).rstrip() + '\n')
    grafik(H)
    print('tersimpan di', T8.DOCS)
