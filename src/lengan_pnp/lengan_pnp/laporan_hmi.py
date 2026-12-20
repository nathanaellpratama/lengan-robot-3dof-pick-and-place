"""Tabel hasil mode panel (K-H1..K-H9) dari analisis_hmi.json setiap run → docs/hmi_hasil/.

Pakai: python3 -m lengan_pnp.laporan_hmi [--hasil hasil/skala4/panel] [--keluar docs/hmi_hasil] [--awalan a4_]
Tanpa ROS. Run yang dibaca: <awalan>stop_fuzzy, beku_fuzzy, rem_<kontroler> (rancangan beku), kh9_fuzzy_n30,
acak_<benih>; tanpa awalan juga f1 dan v2_rem_<kontroler> (varian H20 ditolak). Dengan awalan a4_ (amandemen 1):
K-H11 dari kh11.json (a1_baseline_<kontroler> vs a4_lanjut_<kontroler>), K-H10 dari a4_stop2_<kontroler>.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

KONTROLER = ('fuzzy', 'pid_nominal', 'pid_tinggi')
HASIL = Path('hasil/skala4/panel')


def muat(folder: Path, label: str) -> dict | None:
    p = folder / label / 'analisis_hmi.json'
    return json.loads(p.read_text()) if p.exists() else None


def ya(b) -> str:
    return 'lulus' if b else ('—' if b is None else '**gagal**')


def f(x, n=3):
    return '—' if x is None else f'{x:.{n}f}'


def tabel_kh11() -> list[str]:
    out = ['| kontroler | kasus | jeda baseline (s sim) | jeda amandemen (s sim) | jeda dinding (s) | RTF | lompat ujung '
           '(mm) / sendi (mrad) | Δτ v3 maks / acuan (N·m per 1 ms) | lulus |', '|---|---|---|---|---|---|---|---|---|']
    n = n_l = 0
    for c in KONTROLER:
        pb, pa = HASIL / f'a1_baseline_{c}' / 'kh11.json', HASIL / f'a4_lanjut_{c}' / 'kh11.json'
        if not pa.exists():
            continue
        a = json.loads(pa.read_text())
        b = json.loads(pb.read_text()) if pb.exists() else []
        for x in a:
            y = next((z for z in b if z['fase'] == x['fase'] and z['jenis'] == x['jenis']), None)
            if x.get('dinilai'):
                n += 1
                n_l += bool(x['lulus'])
            dv = max(range(3), key=lambda j: x['dtau_v3'][j] / max(x['dtau_acuan_v3'][j], 1e-12))
            nama = x['fase'] + ('' if x.get('dinilai') else ' (informasi)')
            out.append(f"| {c} | {nama} | {f(y['jeda_sim_s'] if y else None)} | {f(x['jeda_sim_s'])} | "
                       f"{f(x['jeda_dinding_s'])} | {f(x['rtf'], 2)} | {x['lompat_ujung_mm']:.3f} / "
                       f"{1e3 * x['lompat_sendi_rad']:.3f} | j{dv + 1} {x['dtau_v3'][dv]:.4f} / "
                       f"{x['dtau_acuan_v3'][dv]:.4f} | {ya(x['lulus']) if x.get('dinilai') else '—'} |")
    out += ['', f'Lulus {n_l}/{n} (target jeda ≤ 0,5 s sim, lompatan ≤ 1 mm dan ≤ 0,01 rad, Δτ v3 ≤ acuan; H33, H37).']
    return out


def tabel_kh10(h_semua: dict) -> list[str]:
    out = ['| kontroler | dari | fase | k | berbalik (s) | tiba HOME (s) | celah link / gripper (mm) | gripper–kubus '
           '(mm, info) | terpasang | kubus geser (mm) / yaw (°) | misi diulang | lulus |',
           '|---|---|---|---|---|---|---|---|---|---|---|---|']
    n = n_l = 0
    for c in KONTROLER:
        h = h_semua.get(f'a4_stop2_{c}')
        if h is None:
            continue
        for x in h.get('K-H10', []):
            n += 1
            n_l += bool(x['lulus'])
            if x['kosong']:
                u = x['ulang']
                ul = f"k={u['k']} {u['kubus']} {ya(u['berhasil'])}" if u else '—'
                jg = x.get('jarak_gripper_kubus_min_m')
                out.append(f"| {c} | {x['dari']} | {x['fase']} | {x['k']} | {f(x.get('t_balik_s'), 2)} | "
                           f"{f(x['tiba_setelah_s'], 2)} | {1e3 * x['celah_link_min_m']:.1f} / "
                           f"{1e3 * x['celah_gripper_min_m']:.1f} | {f(None if jg is None else 1e3 * jg, 1)} | "
                           f"{x['terpasang_selama']} | {f(x['geser_kubus_mm'], 3)} / {f(x['yaw_kubus_deg'], 3)} | {ul} | "
                           f"{ya(x['lulus'])} |")
            else:
                tr = x.get('transfer') or {}
                out.append(f"| {c} | {x['dari']} | menjepit | {tr.get('k', '—')} | — | {f(x['tiba_setelah_s'], 2)} | "
                           f"— | — | {x['terpasang_tiba']} | — | misi selesai {ya(tr.get('berhasil'))} | "
                           f"{ya(x['lulus'])} |")
    out += ['', f'Lulus {n_l}/{n}. Kosong: HOME dalam TOL_HOME, celah ≥ 8 mm, 0 terpasang, kubus ≤ 1 mm / ≤ 0,1°, '
            'Start berikutnya mengulang transfer k yang sama dan lulus K1–K5. Menjepit: misi diselesaikan lalu HOME.']
    return out


def tabel_kh2(h_semua: dict, awalan: str, aw: str = '') -> list[str]:
    out = ['| kontroler | fase | t_cmd (s) | \\|qd\\| maks [t+0,5, reset] (rad/s) | geser ujung 10 s (mm) | jarak rem (mm) '
           '| kubus tetap terpasang | celah link / gripper (m) | objek–sabuk (m) | lulus |',
           '|---|---|---|---|---|---|---|---|---|---|']
    n_l = n = 0
    for c in KONTROLER:
        h = h_semua.get(f'{awalan}rem_{c}')
        if h is None:
            continue
        # fase dari skenario (analisis tidak mengenali segmen rem varian H20)
        st = json.loads((HASIL / f'{aw}{awalan}rem_{c}' / 'status.json').read_text())
        fase = [e.get('fase') for e in st.get('skenario_terjadi', []) if e['perintah'] == 'lengan_estop']
        for i, x in enumerate(h['K-H2']):
            if not x['segmen'] and i < len(fase):
                x['segmen'] = f'({fase[i]})'
            n += 1
            n_l += bool(x['lulus'])
            out.append(f"| {c} | {x['segmen'] or '—'} | {x['t_cmd']:.2f} | {x['qd_maks_setelah_05s']:.4f} | "
                       f"{x['geser_ujung_10s_mm']:.2f} | {x['jarak_rem_mm']:.1f} | "
                       f"{'ya' if x['kubus_tetap_terpasang'] else 'tidak'} ({', '.join(x['dipegang']) or 'kosong'}) | "
                       f"{x['celah_link_min_m']:.3f} / {x['celah_gripper_min_m']:.3f} | {x['objek_sabuk_min_m']:.3f} | "
                       f"{ya(x['lulus'])} |")
    out.append('')
    out.append(f'Lulus {n_l}/{n}. Ambang: \\|qd\\| < 0,02 rad/s, geser ≤ 5 mm, kubus tetap terpasang, celah (d).')
    return out


def tabel_produksi(h: dict) -> str:
    p = h.get('produksi') or {}
    if not p:
        return '—'
    ws = p.get('waktu_siklus_s') or {}
    ef = (f", e {ya(p['e']['lulus'])} (rasio {f(p['e'].get('rasio'))}), f {ya(p['f']['lulus'])}"
          if p['e'].get('rasio') is not None else ', e/f tidak berlaku (run pendek, H28)')
    return (f"b {ya(p['b']['lulus'])}, c {ya(p['c']['lulus'])}, d {ya(p['d']['lulus'])}{ef}, K6 {ya(p['K6']['lulus'])}, "
            f"K7 {ya(p['K7'])}, transfer berhasil {p['n_berhasil']}/{p['n_transfer_selesai']}, "
            f"siklus median {f(ws.get('median'))} s")


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--hasil', default='hasil/skala4/panel')
    ap.add_argument('--keluar', default='docs/hmi_hasil')
    ap.add_argument('--awalan', default='')
    ap.add_argument('--nama', default='tabel_hmi.md')
    a = ap.parse_args(argv)
    aw = a.awalan
    global HASIL
    hasil, keluar = Path(a.hasil), Path(a.keluar)
    HASIL = hasil
    keluar.mkdir(parents=True, exist_ok=True)
    if aw:
        label = [f'{aw}{x}' for x in ['stop_fuzzy', 'beku_fuzzy', 'foto', 'kh9_fuzzy_n30'] + [f'rem_{c}' for c in KONTROLER]
                 + [f'stop2_{c}' for c in KONTROLER] + [f'acak_{b}' for b in range(3030, 3060)]]
    else:
        label = ['f1', 'stop_fuzzy', 'beku_fuzzy', 'kh9_fuzzy_n30'] + [f'rem_{c}' for c in KONTROLER] + \
            [f'v2_rem_{c}' for c in KONTROLER] + [f'acak_{b}' for b in range(3030, 3050)]
    H = {lb: muat(hasil, lb) for lb in label}
    H = {(k[len(aw):] if aw and k.startswith(aw) and not k.startswith(aw + 'stop2') else k): v
         for k, v in H.items() if v is not None}
    t = ['# Hasil mode panel (dibuat otomatis oleh `laporan_hmi`)', '']

    t += ['## Referensi kontinu (semua run)', '',
          '| run | lompat sendi maks (rad) | lompat ujung maks (mm) | celah log | lulus |', '|---|---|---|---|---|']
    for lb, h in H.items():
        r = h['referensi']
        t.append(f"| {lb} | {r['lompat_sendi_maks_rad']:.5f} | {r['lompat_ujung_maks_mm']:.3f} | "
                 f"{len(r.get('celah_log', []))} | {ya(r['lulus'])} |")
    t.append('')

    if aw:
        t += ['## K-H11 Jeda lanjut setelah E-Stop → Reset → Start (amandemen 1)', ''] + tabel_kh11() + ['']
        t += ['## K-H10 Stop hibrida (amandemen 1)', ''] + tabel_kh10(H) + ['']
    t += ['## K-H2 E-Stop lengan (rancangan beku: henti 1 ms)', ''] + tabel_kh2(H, '', aw) + ['']
    if not aw:
        t += ['## K-H2 varian H20 (perlambatan sepanjang jalur T_REM = 0,35 s, ditolak)', ''] + tabel_kh2(H, 'v2_') + ['']

    h = H.get('stop_fuzzy')
    if h:
        t += ['## K-H3 Stop lengan (fuzzy)', '',
              '| t_cmd (s) | dari | tiba HOME setelah (s) | galat HOME (mm) | gripper terpasang | keadaan | menara | lulus |',
              '|---|---|---|---|---|---|---|---|']
        for x in h['K-H3']:
            t.append(f"| {x['t_cmd']:.2f} | {x['dari']} | {x['t_tiba'] - x['t_cmd']:.2f} | {x['galat_home_mm']:.2e} | "
                     f"{x['terpasang']} | {x['keadaan']} | {x['menara']} | {ya(x['lulus'])} |")
        t += ['', '## K-H4 Stop konveyor / KURAS (fuzzy)', '',
              '| t_cmd (s) | pelepasan setelah perintah | kubus keluar diparkir (lulus/semua) | BERHENTI setelah (s) '
              '| geser kubus/rusuk saat BERHENTI (mm) | stasiun ambil geser maks (mm) | portal merah | lulus |',
              '|---|---|---|---|---|---|---|---|']
        for x in h['K-H4']:
            if 'terputus_oleh' in x:
                t.append(f"| {x['t_cmd']:.2f} | KURAS terputus oleh {x['terputus_oleh']} pada {x['t_sela']:.2f} s "
                         f"| — | — | — | — | — | tidak berlaku |")
                continue
            pk = x['parkir_keluar']
            st = x.get('stasiun_ambil_geser') or {}
            d = x.get('diam_saat_berhenti') or {}
            t.append(f"| {x['t_cmd']:.2f} | {len(x['pelepasan_setelah'])} | {sum(p['lulus'] for p in pk)}/{len(pk)} | "
                     f"{(x['t_berhenti'] or 0) - x['t_cmd']:.2f} | {f(d.get('kubus_geser_mm'), 3)} / "
                     f"{f(d.get('rusuk_geser_mm'), 3)} | {f(max(st.values()) if st else 0.0, 3)} | "
                     f"{all(v == [True, False] or v == (True, False) for v in (x.get('portal_merah_hijau') or {}).values())} "
                     f"| {ya(x['lulus'])} |")
        t += ['', f"Produksi run stop: {tabel_produksi(h)}", '']

    h = H.get('beku_fuzzy')
    if h:
        t += ['## K-H5 E-Stop konveyor (fuzzy)', '',
              '| t_cmd (s) | kubus bergerak saat perintah | geser per sampel maks (mm) | geser 10 s maks (mm) '
              '| lompatan > 5 mm setelah lanjut | lulus |', '|---|---|---|---|---|---|']
        for x in h['K-H5']:
            lp = x['lompatan_setelah_lanjut']
            t.append(f"| {x['t_cmd']:.2f} | {', '.join(x['kubus_bergerak_saat_cmd']) or '—'} | "
                     f"{x['geser_per_sampel_maks_mm']:.4f} | {x['geser_10s_maks_mm']:.4f} | {lp['n']} | {ya(x['lulus'])} |")
        t += ['', f"Produksi run beku: {tabel_produksi(h)}", '']

    t += ['## K-H6 Interlock dan K-H7 lampu', '',
          '| run | urutan = siklus(k) | tumpukan | pelanggaran letak | pemulihan (s) | K-H6 | menara cocok | '
          'portal merah saat beku | K-H7 |', '|---|---|---|---|---|---|---|---|---|']
    for lb, h in H.items():
        if lb.startswith('acak_'):
            continue
        k6, k7 = h['K-H6'], h['K-H7']
        pm = k6.get('pemulihan')
        pul = f"{pm['t_transfer_berikut'] - pm['t_start']:.1f}" if pm and pm.get('t_transfer_berikut') else '—'
        nm = sum(c['lulus'] for c in k7['menara'])
        t.append(f"| {lb} | {k6['urutan_benar']} | {len(k6['tumpukan'])} | {len(k6['pelanggaran_letak'])} | {pul} | "
                 f"{ya(k6['lulus'])} | {nm}/{len(k7['menara'])} | {k7['portal_beku_merah']} | {ya(k7['lulus'])} |")
    t.append('')

    acak = {lb: h for lb, h in H.items() if lb.startswith('acak_') and 'K-H8' in h}
    if acak:
        t += ['## K-H8 Uji acak (fuzzy, 120 s perintah acak + normalisasi + 60 s)', '',
              '| benih | perintah diterima/semua | validasi gagal | celah link/gripper (m) | objek–sabuk/lain (m) | kubus '
              '| terpasang saat HOME | tumpukan | kode | RSS beda (MB) | pulih (s) | transfer | menara | lulus |',
              '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
        n_l = 0
        for lb, h in acak.items():
            k = h['K-H8']
            pm = k.get('pemulihan') or {}
            pul = f"{pm['t_transfer_berikut'] - pm['t_start']:.1f}" if pm.get('t_transfer_berikut') else '—'
            sk = h.get('skenario') or {}
            n_l += bool(k['lulus'])
            t.append(f"| {lb[5:]} | {sk.get('diterima', '—')}/{sk.get('semua', '—')} | {k['validasi_gagal']} | "
                     f"{k['celah_link_min_m']:.3f}/{k['celah_gripper_min_m']:.3f} | "
                     f"{k['objek_sabuk_min_m']:.3f}/{k['objek_lain_min_m']:.3f} | {k['kubus_model']} | "
                     f"{len(k['terpasang_saat_home'])} | {len(k['tumpukan'])} | {k['kode']} | {f(k['rss_beda_mb'], 1)} | "
                     f"{pul} | {h['status'].get('transfer_selesai')} | {ya(h['K-H7']['menara_lulus'])} | {ya(k['lulus'])} |")
        t += ['', f'Lulus {n_l}/{len(acak)}.', '']

    h = H.get('kh9_fuzzy_n30')
    if h:
        t += ['## K-H9 Otomatis (`--panel --otomatis --n 30`, fuzzy)', '', tabel_produksi(h), '']
        p = h.get('produksi') or {}
        t += ['```', json.dumps({k: p.get(k) for k in ('waktu_siklus_s', 'n_berhasil', 'n_transfer_selesai')},
                                default=str), '```', '']
    (keluar / a.nama).write_text('\n'.join(t) + '\n')
    (keluar / a.nama.replace('tabel_', 'ringkasan_').replace('.md', '.json')).write_text(
        json.dumps(H, indent=1, default=str))
    print(f'tabel di {keluar / a.nama}')


if __name__ == '__main__':
    main()
