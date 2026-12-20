"""Tabel dan grafik laporan mode produksi dari analisis.json (ros2 run lengan_pnp laporan_produksi).

Keluaran: docs/produksi_hasil/{tabel.md, ringkasan.json, rtf_rss.png, waktu_siklus.png}.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

from lengan_kinematika import skala as SK

KETAHANAN = [('fuzzy', 'ketahanan_fuzzy_n100'), ('pid_nominal', 'ketahanan_pid_nominal_n30'),
             ('pid_tinggi', 'ketahanan_pid_tinggi_n30')]
UJI = ['fungsi_n4', 'uji_gagal_awal2', 'uji_gagal_geser3', 'uji_berhenti2_n20', 'demo_n4', 'gui_n4']


def _ya(b):
    return 'LULUS' if b else 'GAGAL'


def muat(label):
    f = SK.akar_hasil() / 'produksi' / label / 'analisis.json'
    return json.loads(f.read_text()) if f.exists() else None


def siklus_lama() -> dict:
    out = {}
    for k in ('fuzzy', 'pid_nominal', 'pid_tinggi'):
        f = SK.akar_hasil() / 'tahap7' / '7D' / k / f'massa_{SK.massa(0.2):g}' / 'analisis.json'
        if f.exists():
            w = json.loads(f.read_text())['waktu_siklus_s']
            out[k] = {'median': float(np.median(w)), 'min': float(min(w)), 'maks': float(max(w))}
    return out


def tabel(keluar: Path) -> dict:
    lama = siklus_lama()
    baris = ['| kontroler | transfer selesai / rencana | berhasil K1–K5 | Wilson 95 % | K6 | K7 | (b) | (c) | (d) | (e) RTF menit 5 → akhir | (f) kubus / terpasang / RSS menit 5 → akhir | waktu siklus median [min, maks] s | mode lama median s |',
             '|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    ringkas = {}
    for k, lab in KETAHANAN:
        h = muat(lab)
        if h is None:
            baris.append(f'| {k} | belum ada hasil | | | | | | | | | | | |')
            continue
        e, f, w = h['e'], h['f'], h['waktu_siklus_s'] or {}
        lo, hi = h['wilson95']
        rtf = (f"{e.get('rtf_menit5', float('nan')):.3f} → {e.get('rtf_terakhir', float('nan')):.3f} "
               f"(rasio {e.get('rasio', float('nan')):.3f}) {_ya(e['lulus'])}")
        rss = (f"{f['kubus_model']} / {f['terpasang_akhir']} / {f['rss_menit5_mb'] or float('nan'):.0f} → "
               f"{f['rss_akhir_mb'] or float('nan'):.0f} MB (rasio {f['rss_rasio'] or float('nan'):.3f}) {_ya(f['lulus'])}")
        d = h['d']
        baris.append(
            f"| {k} | {h['n_transfer_selesai']} / {h['n_rencana']} | {h['n_berhasil']} / {h['n_transfer_selesai']} | "
            f"[{lo:.3f}, {hi:.3f}] | {_ya(h['K6']['lulus'])} | {_ya(h['K7'])} | {_ya(h['b']['lulus'])} | "
            f"{_ya(h['c']['lulus'])} | {_ya(d['lulus'])} (link {1e3 * d['ukur_link_m']:.0f}, gripper "
            f"{1e3 * d['ukur_gripper_m']:.0f}, objek–sabuk {1e3 * d['ukur_objek_sabuk_m']:.2f} mm) | {rtf} | {rss} | "
            f"{w.get('median', float('nan')):.2f} [{w.get('min', float('nan')):.2f}, {w.get('maks', float('nan')):.2f}] | "
            f"{lama.get(k, {}).get('median', float('nan')):.2f} |")
        ringkas[k] = {x: h[x]['lulus'] for x in 'bcdef'} | {'a_K7': h['K7'], 'n_berhasil': h['n_berhasil'],
                                                            'n': h['n_transfer_selesai'], 'wilson95': h['wilson95']}
    uji = ['| run | transfer selesai | berhasil | coba ulang | berhenti bersih | K6 | catatan |', '|---|---|---|---|---|---|---|']
    for lab in UJI:
        h = muat(lab)
        if h is None:
            continue
        b = h.get('berhenti')
        uji.append(f"| `{lab}` | {h['n_transfer_selesai']} | {h['n_berhasil']} | {len(h.get('coba_ulang') or {})} | "
                   f"{('—' if b is None else _ya(b['lulus']) + ' (' + str(b['titik']) + ')')} | {_ya(h['K6']['lulus'])} | "
                   f"{h['catatan']}, faktor {h['faktor']} |")
    teks = '## Ketahanan (kriteria a–f)\n\n' + '\n'.join(baris) + '\n\n## Uji fungsi, kegagalan, berhenti bersih, demo, GUI\n\n' + '\n'.join(uji) + '\n'
    (keluar / 'tabel.md').write_text(teks)
    (keluar / 'ringkasan.json').write_text(json.dumps({'ketahanan': ringkas, 'mode_lama': lama}, indent=1))
    return ringkas


def grafik(keluar: Path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from lengan_eksperimen.grafik_evaluasi import GRID, NAMA, TEKS, TEKS2, WARNA
    fig, ax = plt.subplots(1, 2, figsize=(11, 3.8))
    for k, lab in KETAHANAN:
        h = muat(lab)
        if h is None:
            continue
        j = h['e'].get('jendela', [])
        ax[0].plot(np.arange(1, len(j) + 1), j, color=WARNA[k], lw=2, label=NAMA[k].split(' (')[0])
        rss = json.loads((SK.akar_hasil() / 'produksi' / lab / 'analisis.json').read_text())
        f = SK.akar_hasil() / 'produksi' / lab / 'rtf.csv'
        d = np.genfromtxt(f, delimiter=',', names=True)
        m = ~np.isnan(d['rss_gz_mb'])
        t0 = rss['e'].get('dinding_kirim_s', 0.0)
        ax[1].plot((d['dinding_s'][m] - t0) / 60, d['rss_gz_mb'][m], color=WARNA[k], lw=2, label=NAMA[k].split(' (')[0])
    ax[0].axvline(5, color='#999999', lw=0.8, ls='--')
    ax[0].set_ylim(0.6, 1.02)
    h5 = [muat(lab)['e'].get('rtf_menit5') for _, lab in KETAHANAN if muat(lab)]
    if h5 and all(x is not None for x in h5):
        b = 0.8 * max(h5)
        ax[0].axhline(b, color='#999999', lw=1, ls=':')
        ax[0].text(0.5, b + 0.008, f'batas (e) = 0,8 × RTF menit ke-5 ({b:.3f}, terbesar dari ketiga run)', fontsize=7.5,
                   color=TEKS2)
    ax[0].set_title('RTF per jendela 60 s waktu dinding (garis putus: menit ke-5)', fontsize=9, color=TEKS, loc='left')
    ax[0].set_xlabel('jendela ke- (menit sejak referensi dikirim)', fontsize=8, color=TEKS2)
    ax[1].set_title('RSS proses gz sim (MB)', fontsize=9, color=TEKS, loc='left')
    ax[1].set_xlabel('menit sejak referensi dikirim', fontsize=8, color=TEKS2)
    for a in ax:
        a.grid(axis='y', color=GRID, lw=0.8)
        a.tick_params(labelsize=8, colors=TEKS2, length=0)
        for s in ('top', 'right', 'left'):
            a.spines[s].set_visible(False)
        a.legend(fontsize=8, frameon=False)
    fig.tight_layout()
    fig.savefig(keluar / 'rtf_rss.png', dpi=130)
    plt.close(fig)
    fig, ax = plt.subplots(figsize=(7, 3.4))
    for k, lab in KETAHANAN:
        h = muat(lab)
        if h is None:
            continue
        w = [s['waktu_siklus_s'] for s in h['transfer']]
        ax.plot(np.arange(len(w)), w, color=WARNA[k], lw=1.6, marker='o', ms=3, label=NAMA[k].split(' (')[0])
    lama = siklus_lama()
    if lama:
        ax.axhline(next(iter(lama.values()))['median'], color='#999999', lw=1, ls='--')
        ax.text(40, next(iter(lama.values()))['median'] - 0.45, 'mode lama (arsip 7D, median 29,98 s)', fontsize=8,
                color=TEKS2)
    ax.set_title('Waktu siklus per transfer (waktu simulasi)', fontsize=9, color=TEKS, loc='left')
    ax.set_xlabel('transfer ke-', fontsize=8, color=TEKS2)
    ax.set_ylabel('s', fontsize=8, color=TEKS2)
    ax.grid(axis='y', color=GRID, lw=0.8)
    ax.tick_params(labelsize=8, colors=TEKS2, length=0)
    for s in ('top', 'right', 'left'):
        ax.spines[s].set_visible(False)
    ax.legend(fontsize=8, frameon=False)
    fig.tight_layout()
    fig.savefig(keluar / 'waktu_siklus.png', dpi=130)
    plt.close(fig)


def main(argv=None):
    keluar = Path(sys.argv[1] if len(sys.argv) > 1 else 'docs/produksi_hasil')
    keluar.mkdir(parents=True, exist_ok=True)
    r = tabel(keluar)
    grafik(keluar)
    print(json.dumps(r, indent=1))
    return 0


if __name__ == '__main__':
    sys.exit(main())
