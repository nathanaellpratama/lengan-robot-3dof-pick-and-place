"""Grafik perbandingan evaluasi tahap 5 (dipanggil oleh evaluasi.py)."""
from pathlib import Path

import numpy as np

from lengan_kinematika import skala as SK

from . import metrik as M
from . import skenario as S

# warna kategori tetap per kontroler (slot 1-3 palet acuan dataviz), tidak bergantung urutan
WARNA = {'pid_nominal': '#257de0', 'pid_tinggi': '#f47230', 'fuzzy': '#00b894'}
NAMA = {'pid_nominal': 'PID nominal', 'pid_tinggi': 'PID tinggi (1.5Kp0, Ki0, 2Kd0)',
        'fuzzy': 'PID-fuzzy (c = 4)'}
URUT = ('pid_nominal', 'pid_tinggi', 'fuzzy')
TEKS, TEKS2, GRID = '#191919', '#666666', '#e6e6e6'


def _gaya(ax, judul, satuan):
    ax.set_title(judul, fontsize=9, color=TEKS, loc='left')
    ax.set_ylabel(satuan, fontsize=8, color=TEKS2)
    ax.tick_params(labelsize=8, colors=TEKS2, length=0)
    ax.grid(axis='y', color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for s in ('top', 'right', 'left'):
        ax.spines[s].set_visible(False)
    ax.spines['bottom'].set_color('#bbbbbb')


def _nilai(hasil, sk, lab, k, nama, gabung=None):
    """(rata, tidak_settle) dari agregat; gabung = fungsi atas beberapa nama metrik (mis. maks)."""
    a = hasil[(sk, lab)][k][0]
    if gabung is None:
        x, _, ts, _ = a[nama]
        return x, ts
    xs = [a[n] for n in nama]
    return gabung([x[0] for x in xs]), sum(x[2] for x in xs)


def _bar_beban(ax, hasil, sk, nama, judul, satuan, gabung=None, ambang=None):
    beban = [f'{b:g} kg' for b in S.BEBAN_EVALUASI]
    w = 0.26
    x0 = np.arange(len(beban))
    for i, k in enumerate(URUT):
        vals, ts = zip(*[_nilai(hasil, sk, lab, k, nama, gabung) for lab in beban])
        vals = np.array(vals, float)
        pos = x0 + (i - 1) * (w + 0.02)
        ax.bar(pos, np.nan_to_num(vals), w, color=WARNA[k], label=NAMA[k], edgecolor='white', linewidth=1)
        for p, v, t in zip(pos, vals, ts):
            if t:
                ax.text(p, np.nan_to_num(v), 'ts', ha='center', va='bottom', fontsize=7, color=TEKS)
    if ambang is not None:
        ax.axhline(ambang, color=TEKS2, linewidth=1, linestyle='--')
    ax.set_xticks(x0, beban)
    _gaya(ax, judul, satuan)


def gambar_utama(hasil, keluar: Path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    maks = lambda xs: float(np.nanmax(xs))
    panel = [
        ('pnp_kuintik', 'RMSE ujung (mm)', 'pnp kuintik: RMSE ujung', 'mm', None),
        ('pnp_kuintik', 'galat ujung maks (mm)', 'pnp kuintik: galat ujung maks', 'mm', None),
        ('pnp_kuintik', ['overshoot ambil (%) j3', 'overshoot letak (%) j3'], 'pnp kuintik: overshoot j3 ambil/letak (maks)', '%', maks),
        ('pnp_kuintik', ['settling halus 0.1 mm ambil (s)', 'settling halus 0.1 mm letak (s)'], 'pnp kuintik: settling halus (maks)', 's', maks),
        ('tahan', 'simpangan awal (mm)', 'tahan: simpangan awal saat start', 'mm', None),
        ('step', ['overshoot step (%) j1', 'overshoot step (%) j2', 'overshoot step (%) j3'], 'step: overshoot maks antar-sendi', '%', maks),
        ('step', 'settling 2% maks (s)', 'step: settling 2%', 's', None),
        ('pnp_kuintik', 'variasi torsi Σ (N·m/s)', 'pnp kuintik: variasi torsi Σ', 'N·m/s', None),
        ('pnp_kubik', 'RMSE ujung (mm)', 'pnp kubik: RMSE ujung', 'mm', None),
        ('pnp_kubik', ['lompatan torsi maks (mN·m) j1', 'lompatan torsi maks (mN·m) j2', 'lompatan torsi maks (mN·m) j3'], 'pnp kubik: lompatan torsi maks', 'mN·m', maks),
        ('step', 'variasi torsi Σ (N·m/s)', 'step: variasi torsi Σ', 'N·m/s', None),
        ('pnp_kuintik', ['torsi maks (N·m) j1', 'torsi maks (N·m) j2', 'torsi maks (N·m) j3'], 'pnp kuintik: torsi maks', 'N·m', maks),
    ]
    fig, axs = plt.subplots(3, 4, figsize=(15, 9.5))
    for ax, (sk, nama, judul, sat, g) in zip(axs.flat, panel):
        _bar_beban(ax, hasil, sk, nama, judul, sat, g)
    h, l = axs.flat[0].get_legend_handles_labels()
    fig.legend(h, l, loc='upper center', ncol=3, frameon=False, fontsize=9)
    fig.text(0.01, 0.005, 'Lebih kecil = lebih baik. "ts" = tidak settle dalam jendela. '
             'N = 3 run per batang, deterministik (sebaran 0).', fontsize=8, color=TEKS2)
    fig.tight_layout(rect=(0, 0.02, 1, 0.95))
    fig.savefig(keluar, dpi=130)
    plt.close(fig)


def gambar_derau(hasil, keluar: Path, benih):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    key = [x for x in hasil if x[0] == 'pnp_derau'][0]
    panel = [('RMSE ujung (mm)', 'RMSE ujung', 'mm', None),
             ('galat ujung maks (mm)', 'galat ujung maks', 'mm', None),
             ('variasi torsi Σ (N·m/s)', 'variasi torsi Σ', 'N·m/s', None),
             ('lompatan torsi maks (mN·m) j2', 'lompatan torsi maks j2', 'mN·m', None),
             ('RMS qd 0.5 s akhir (rad/s) j3', 'RMS q̇ j3, 0.5 s akhir (syarat ≤ 0.02)', 'rad/s', 0.02),
             ('rentang q 0.5 s akhir (mrad) j3', 'rentang q j3, 0.5 s akhir (syarat ≤ 1)', 'mrad', 1.0)]
    from .evaluasi import angka
    fig, axs = plt.subplots(2, 3, figsize=(12, 6.5))
    for ax, (nama, judul, sat, amb) in zip(axs.flat, panel):
        for i, k in enumerate(URUT):
            runs = hasil[key][k][2]
            x = np.array([angka(m, 'pnp_derau')[nama] for m in runs])
            ax.bar(i, x.mean(), 0.6, color=WARNA[k], label=NAMA[k], edgecolor='white', linewidth=1)
            ax.errorbar(i, x.mean(), yerr=x.std(ddof=1), color=TEKS, capsize=4, linewidth=1)
            ax.scatter(np.full(len(x), i) + np.linspace(-0.15, 0.15, len(x)), x, s=14, color=TEKS,
                       zorder=3, edgecolor='white', linewidth=0.5)
        if amb is not None:
            ax.axhline(amb, color=TEKS2, linewidth=1, linestyle='--')
        ax.set_xticks(range(3), ['nominal', 'tinggi', 'fuzzy'])
        _gaya(ax, judul, sat)
    h, l = axs.flat[0].get_legend_handles_labels()
    fig.legend(h, l, loc='upper center', ncol=3, frameon=False, fontsize=9)
    fig.text(0.01, 0.005, f"pnp_derau (pnp kuintik, {S.SKENARIO['pnp_derau']['beban']:g} kg). Batang = rata-rata {len(benih)} benih {benih}, "
             'garis = simpangan baku, titik = tiap benih. Metrik dari keadaan asli simulator.',
             fontsize=8, color=TEKS2)
    fig.tight_layout(rect=(0, 0.02, 1, 0.94))
    fig.savefig(keluar, dpi=130)
    plt.close(fig)


def gambar_waktu(hasil, keluar: Path, beban=f'{S.BEBAN_EVALUASI[-1]:g} kg'):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from lengan_kinematika import kinematika as K
    fig, axs = plt.subplots(4, 1, figsize=(12, 10), sharex=True)
    for k in URUT:
        d = hasil[('pnp_kuintik', beban)][k][3]
        t = d[:, M.IDX['t']]
        q, qr = M.kolom(d, 'q'), M.kolom(d, 'qr')
        eu = 1e3 * np.linalg.norm(np.array([K.fk(a) for a in qr[::5]]) - np.array([K.fk(a) for a in q[::5]]), axis=1)
        axs[0].plot(t[::5], eu, color=WARNA[k], linewidth=1.5, label=NAMA[k])
        axs[1].plot(t, 1e3 * (qr[:, 2] - q[:, 2]), color=WARNA[k], linewidth=1.2)
        axs[2].plot(t, M.kolom(d, 'tau')[:, 2], color=WARNA[k], linewidth=1.2)
    d = hasil[('pnp_kuintik', beban)]['fuzzy'][3]
    d0 = hasil[('pnp_kuintik', beban)]['pid_nominal'][3]
    t = d[:, M.IDX['t']]
    for nama, gaya in (('kp', '-'), ('kd', '--'), ('ki', ':')):
        axs[3].plot(t, M.kolom(d, nama)[:, 2] / M.kolom(d0, nama)[0, 2], color=WARNA['fuzzy'],
                    linestyle=gaya, linewidth=1.4, label=f'{nama.capitalize()}/{nama.capitalize()}0 j3')
    _gaya(axs[0], f'pnp kuintik {beban}: galat ujung', 'mm')
    _gaya(axs[1], 'galat sendi j3 (siku)', 'mrad')
    _gaya(axs[2], 'torsi perintah j3', 'N·m')
    _gaya(axs[3], 'faktor gain PID-fuzzy j3', '× nominal')
    axs[0].legend(frameon=False, fontsize=8, ncol=3, loc='upper right')
    axs[3].legend(frameon=False, fontsize=8, ncol=3, loc='upper right')
    for ax in axs:
        ax.axvline(S.T_MULAI, color=TEKS2, linewidth=0.8, linestyle=':')
    axs[3].set_xlabel('waktu kontroler (s)', fontsize=8, color=TEKS2)
    fig.tight_layout()
    fig.savefig(keluar, dpi=130)
    plt.close(fig)


def gambar_semua(hasil, akar: Path):
    from .evaluasi import BENIH_DERAU
    docs = Path.home() / 'ros2_ws' / 'docs' / 'gambar'
    docs.mkdir(parents=True, exist_ok=True)
    for nama, fn in (('tahap5_evaluasi_utama.png', lambda p: gambar_utama(hasil, p)),
                     ('tahap5_evaluasi_derau.png', lambda p: gambar_derau(hasil, p, BENIH_DERAU)),
                     ('tahap5_evaluasi_waktu.png', lambda p: gambar_waktu(hasil, p))):
        fn(akar / nama)
        awalan = SK.awalan_docs()          # None = docs tidak ditimpa (LENGAN_HASIL diset)
        if awalan is not None:
            (docs / f'{awalan}{nama}').write_bytes((akar / nama).read_bytes())
