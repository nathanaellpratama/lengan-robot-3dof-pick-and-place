"""Evaluasi akhir tahap 5: PID nominal vs PID bergain tinggi vs PID-fuzzy (c = 4, beku).

Dijalankan SEKALI setelah c dibekukan (konfirmasi pengguna 2026-12-12); tidak ada penyetelan di sini.
  - skenario evaluasi beku (S.SKENARIO_EVALUASI): tahan, step, pnp_kuintik, pnp_kubik pada
    beban S.BEBAN_EVALUASI (0, 0.1, 0.2 kg), N = 3 run per kasus (aturan agregasi langkah 2)
  - pnp_derau (beban tetap 0.1 kg) dengan 5 benih derau BENIH_DERAU, 1 run per benih
  - metrik: metrik.hitung (definisi langkah 2) untuk semua kontroler, semuanya dilaporkan

    ros2 run lengan_eksperimen evaluasi --rencana       # daftar run, tidak menjalankan
    ros2 run lengan_eksperimen evaluasi                 # jalankan (kasus yang lengkap dilewati)
    ros2 run lengan_eksperimen evaluasi --hanya-hitung  # tabel + grafik dari CSV yang ada
"""
import argparse
import json
import math
import re
import subprocess
import sys
from pathlib import Path

import numpy as np
import yaml

from lengan_kinematika import skala as SK

from . import metrik as M
from . import penyetelan as P
from . import skenario as S

# c fuzzy: satu sumber = fuzzy.c di berkas kontroler skala ini (skala 1: 4.0, dipilih di langkah 6,
# dikonfirmasi pengguna 2026-12-12; skala lain: hasil penyetelan ulang S3)
def _c_dari_yaml() -> float:
    f = SK.path_kontroler()
    return float(yaml.safe_load(f.read_text())['kontroler_sendi']['ros__parameters']['fuzzy']['c'])


C_FUZZY = _c_dari_yaml()
# benih derau: 2026 (beku) + 4 benih lain, ditetapkan 2026-12-12 sebelum evaluasi. Aliran derau
# sendi j memakai benih + j (j = 0..2), jadi benih berjarak >= 3 agar alirannya tidak tumpang tindih
BENIH_DERAU = (2026, 3026, 4026, 5026, 6026)
N_ULANG = 3
SKENARIO_BEBAN = ('tahan', 'step', 'pnp_kuintik', 'pnp_kubik')   # x S.BEBAN_EVALUASI
KONTROLER = ('pid_nominal', 'pid_tinggi', 'fuzzy')
NAMA_KONTROLER = {'pid_nominal': 'PID nominal', 'pid_tinggi': 'PID tinggi', 'fuzzy': 'PID-fuzzy'}
AKAR = SK.akar_hasil() / 'tahap5' / 'evaluasi'


def cek_definisi():
    assert set(SKENARIO_BEBAN) | {'pnp_derau'} == set(S.SKENARIO_EVALUASI)
    assert not set(S.SKENARIO_EVALUASI) & set(S.SKENARIO_PENYETELAN)
    assert C_FUZZY in P.NILAI_C
    assert len(set(BENIH_DERAU)) == 5 and S.DERAU['benih'] in BENIH_DERAU
    b = sorted(BENIH_DERAU)
    assert min(np.diff(b)) >= 3                       # aliran per sendi tidak tumpang tindih


def gain_kontroler(nama: str):
    """Isi file --gain untuk tiap kontroler (None = config/kontroler.yaml apa adanya)."""
    if nama == 'pid_nominal':
        return None
    from ament_index_python.packages import get_package_share_directory
    f = Path(get_package_share_directory('lengan_kontroler')) / 'config' / SK.berkas_kontroler()
    p = yaml.safe_load(f.read_text())['kontroler_sendi']['ros__parameters']
    if nama == 'pid_tinggi':                          # 1.5 Kp0, Ki0, 2 Kd0, mode tetap
        return dict(penentu_gain='tetap', kp=[1.5 * x for x in p['kp']], ki=list(p['ki']),
                    kd=[2.0 * x for x in p['kd']])
    if nama == 'fuzzy':
        return dict(penentu_gain='fuzzy', fuzzy={**p['fuzzy'], 'c': C_FUZZY})
    raise ValueError(nama)


def daftar_tugas():
    """(kontroler, label folder, skenario, argumen jalankan, jumlah run)."""
    out = []
    for k in KONTROLER:
        for b in S.BEBAN_EVALUASI:
            for sk in SKENARIO_BEBAN:
                out.append((k, f'beban_{b:g}', sk, ['--beban', str(b), '--ulang', str(N_ULANG)], N_ULANG))
        for s in BENIH_DERAU:
            out.append((k, f'derau_{s}', 'pnp_derau', ['--benih', str(s), '--ulang', '1'], 1))
    return out


def folder(k, label, sk) -> Path:
    return AKAR / k / label / sk


def lengkap(f: Path, n: int) -> bool:
    return all((f / f'run{i}.csv').exists() for i in range(1, n + 1)) and (f / 'metrik.json').exists()


def cek_param(f: Path, k: str, sk: str, benih=None):
    """Pastikan parameter yang dipakai kontroler sesuai kontroler dan benih yang dimaksud."""
    p = yaml.safe_load((f / 'param_kontroler.yaml').read_text())['kontroler_sendi']['ros__parameters']
    g = gain_kontroler(k)
    assert p['penentu_gain'] == ('fuzzy' if k == 'fuzzy' else 'tetap'), f
    if k == 'pid_tinggi':
        assert np.allclose(p['kp'], g['kp']) and np.allclose(p['kd'], g['kd']), f
    log = (f / 'run1_launch.log').read_text(errors='replace')
    if k == 'fuzzy':
        r = re.search(r'fuzzy: tabel \d+x\d+, E=\[([^\]]+)\]', log)
        E = np.array([float(x) for x in r.group(1).split()])
        assert np.allclose(E, C_FUZZY * np.array(g['fuzzy']['E0']), rtol=1e-3), f
    else:
        assert 'fuzzy: tabel' not in log, f
    if sk == 'pnp_derau':
        assert p['derau']['aktif'] and p['derau']['benih'] == benih, f
    else:
        assert not p.get('derau', {}).get('aktif', False), f


def jalankan_semua(domain: int, kontroler=None):
    AKAR.mkdir(parents=True, exist_ok=True)
    tugas = [t for t in daftar_tugas() if kontroler is None or t[0] in kontroler]
    for i, (k, label, sk, arg, n) in enumerate(tugas, 1):
        f = folder(k, label, sk)
        if lengkap(f, n):
            print(f'[{i:2d}/{len(tugas)}] {k} {label} {sk}: sudah ada, dilewati', flush=True)
            continue
        print(f'[{i:2d}/{len(tugas)}] {k} {label} {sk}: {n} run', flush=True)
        cmd = ['ros2', 'run', 'lengan_eksperimen', 'jalankan', '--skenario', sk, *arg,
               '--keluaran', str(AKAR / k), '--label', label, '--domain', str(domain)]
        g = gain_kontroler(k)
        if g is not None:
            fg = AKAR / f'gain_{k}.yaml'
            fg.write_text(yaml.safe_dump(g))
            cmd += ['--gain', str(fg)]
        r = subprocess.run(cmd)
        if r.returncode != 0 or not lengkap(f, n):
            print(f'GAGAL menjalankan {k} {label} {sk} (kode {r.returncode}); berhenti', flush=True)
            return 2
        cek_param(f, k, sk, int(label.split('_')[1]) if sk == 'pnp_derau' else None)
    return 0


# ------------------------------------------------------------------ ringkasan metrik
def muat(f: Path, sk: str, beban: float):
    """Metrik tiap run, dihitung ulang dari CSV (sama untuk semua kontroler) + data run 1."""
    rencana = S.siapkan(sk, beban)
    runs, data1 = [], None
    for c in sorted(f.glob('run*.csv'), key=lambda x: int(x.stem[3:])):
        d = np.loadtxt(c, delimiter=',', skiprows=1)
        if data1 is None:
            data1 = d
        runs.append(M.hitung(d, rencana))
    return runs, data1, rencana


def _henti(m, nama):
    for h in m['henti']:
        if h['nama'] == nama:
            return h
    return None


def angka(m: dict, sk: str) -> dict:
    """Semua metrik langkah 2 dari satu run sebagai skalar bernama (vektor dipecah per sendi)."""
    v = {}

    def vek(kunci, x, skala=1.0):
        for j in range(3):
            v[f'{kunci} j{j + 1}'] = skala * float(x[j])

    pl, tq, aw, ak = m['pelacakan'], m['torsi'], m['awal'], m['akhir']
    v['RMSE ujung (mm)'] = pl['rmse_ujung_mm']
    v['galat ujung maks (mm)'] = pl['galat_ujung_maks_mm']
    vek('RMSE (mrad)', pl['rmse_rad'], 1e3)
    vek('galat maks (mrad)', pl['galat_maks_rad'], 1e3)
    if sk == 'step':
        h = _henti(m, 'step')
        vek('overshoot step (%)', h['overshoot_persen'])
        vek('settling 2% (s)', h['settling_sendi_s'])
        v['settling 2% maks (s)'] = h['settling_s']
    elif sk != 'tahan':
        for nama in ('ambil', 'letak', 'home'):
            h = _henti(m, nama)
            if h is None:
                continue
            vek(f'overshoot {nama} (mrad)', h['overshoot_rad'], 1e3)
            if nama != 'home':
                for j in (1, 2):
                    v[f'overshoot {nama} (%) j{j + 1}'] = float(h['overshoot_persen'][j])
            v[f'settling 1 mm {nama} (s)'] = h['settling_s']
            v[f'settling halus 0.1 mm {nama} (s)'] = h['settling_halus_s']
            v[f'galat ujung akhir diam {nama} (mm)'] = h['galat_ujung_akhir_mm']
    v['simpangan awal (mm)'] = aw['dev_ujung_maks_mm']
    vek('lompatan torsi awal (mN·m)', aw['lompatan_torsi_maks'], 1e3)
    vek('torsi maks (N·m)', tq['maks'])
    vek('torsi RMS (N·m)', tq['rms'])
    vek('jenuh (%)', tq['persen_jenuh'])
    vek('lompatan torsi maks (mN·m)', tq['lompatan_maks'], 1e3)
    vek('variasi torsi (N·m/s)', tq['variasi_per_s'])
    v['variasi torsi Σ (N·m/s)'] = float(np.sum(tq['variasi_per_s']))
    v['galat ujung akhir (mm)'] = ak['galat_ujung_mm']
    vek('rentang galat 0.5 s akhir (mrad)', ak['galat_rentang_05s_rad'], 1e3)
    vek('|qd| maks 0.5 s akhir (rad/s)', ak['qd_maks_05s'])
    vek('RMS qd 0.5 s akhir (rad/s)', ak['qd_rms_05s'])
    vek('rentang q 0.5 s akhir (mrad)', ak['q_rentang_05s_rad'], 1e3)
    vek('integral akhir (N·m)', ak['integral'])
    v['z terendah jalur (mm)'] = m['jalur_aktual']['z_min_mm']
    v['berhasil'] = 1.0 if m['keberhasilan']['berhasil'] else 0.0
    return v


def agregat(runs, sk):
    """{metrik: (rata, std ddof=1, jumlah tidak settle, n)}; nan (tidak settle) tidak dirata-rata."""
    A = [angka(m, sk) for m in runs]
    out = {}
    for k in A[0]:
        x = np.array([a[k] for a in A], float)
        ok = ~np.isnan(x)
        rata = float(x[ok].mean()) if ok.any() else float('nan')
        sd = float(x[ok].std(ddof=1)) if ok.sum() > 1 else 0.0
        out[k] = (rata, sd, int((~ok).sum()), len(x))
    gagal = sorted({n for m in runs for n, ok in m['keberhasilan']['syarat'].items() if not ok})
    return out, gagal


# resolusi langkah 2 per jenis satuan; selisih berarti bila relatif >= 5% DAN absolut >= resolusi
def resolusi(nama: str):
    if '(mm)' in nama:
        return 0.01
    if '(mrad)' in nama:
        return 0.01
    if '(s)' in nama:
        return 0.001
    if '(%)' in nama:
        return 0.1
    if 'mN·m' in nama:
        return 0.1
    if '(N·m)' in nama:
        return 1e-4
    return None


def tanda(a, b, nama, ts_a=0, ts_b=0):
    """Banding b terhadap a (lebih kecil = lebih baik): '+' b lebih baik berarti, '−' lebih buruk
    berarti, '' tidak berarti / tidak berlaku.
    - metrik tanpa resolusi di langkah 2 (variasi torsi, N·m/s): hanya syarat relatif 5%
    - settling: tidak settle (semua run) lebih buruk daripada settle; keduanya tidak settle -> ''"""
    if ts_a or ts_b:
        if ts_a and not ts_b:
            return '+'
        if ts_b and not ts_a:
            return '−'
        return ''
    if any(isinstance(x, float) and math.isnan(x) for x in (a, b)):
        return ''
    res = resolusi(nama)
    d = b - a
    if (res is not None and abs(d) < res) or abs(d) < 0.05 * max(abs(a), 1e-300):
        return ''
    return '+' if d < 0 else '−'


# metrik utama (langkah 2, daftar tetap) per jenis skenario; tanda dihitung untuk ini saja
UTAMA = {
    'pnp': ['RMSE ujung (mm)', 'galat ujung maks (mm)',
            'overshoot ambil (%) j2', 'overshoot ambil (%) j3', 'overshoot letak (%) j2', 'overshoot letak (%) j3',
            'settling halus 0.1 mm ambil (s)', 'settling halus 0.1 mm letak (s)', 'simpangan awal (mm)',
            'lompatan torsi maks (mN·m) j1', 'lompatan torsi maks (mN·m) j2', 'lompatan torsi maks (mN·m) j3',
            'variasi torsi Σ (N·m/s)'],
    'step': ['overshoot step (%) j1', 'overshoot step (%) j2', 'overshoot step (%) j3', 'settling 2% maks (s)',
             'simpangan awal (mm)', 'lompatan torsi maks (mN·m) j1', 'lompatan torsi maks (mN·m) j2',
             'lompatan torsi maks (mN·m) j3', 'variasi torsi Σ (N·m/s)'],
    'tahan': ['simpangan awal (mm)', 'RMSE ujung (mm)', 'galat ujung maks (mm)', 'variasi torsi Σ (N·m/s)'],
}


def jenis(sk):
    return 'step' if sk == 'step' else 'tahan' if sk == 'tahan' else 'pnp'


def fmt(x, n_ts=0, n=1, sd=0.0):
    if n_ts:
        return f'> jendela ({n_ts}/{n})' if n_ts == n else f'{x:.4g} ({n_ts}/{n} tidak settle)'
    s = f'{x:.4g}'
    if sd and sd > 1e-9 * max(abs(x), 1e-12):         # sebaran pembulatan float (~1e-16) tidak ditulis
        s += f' ± {sd:.2g}'
    return s


def kumpulkan():
    """hasil[(sk, label)][k] = (agregat, gagal, runs, data1, rencana)."""
    hasil = {}
    for k in KONTROLER:
        for b in S.BEBAN_EVALUASI:
            for sk in SKENARIO_BEBAN:
                f = folder(k, f'beban_{b:g}', sk)
                runs, d1, r = muat(f, sk, b)
                hasil.setdefault((sk, f'{b:g} kg'), {})[k] = (*agregat(runs, sk), runs, d1, r)
        runs_d, d1d = [], {}
        for s in BENIH_DERAU:
            rr, d1, r = muat(folder(k, f'derau_{s}', 'pnp_derau'), 'pnp_derau', 0.1)
            runs_d += rr
            d1d[s] = d1
        hasil.setdefault(('pnp_derau', f"{S.SKENARIO['pnp_derau']['beban']:g} kg, {len(BENIH_DERAU)} benih"), {})[k] = (
            *agregat(runs_d, 'pnp_derau'), runs_d, d1d, r)
    return hasil


def markdown(hasil) -> str:
    L = ['# Evaluasi tahap 5: PID nominal vs PID tinggi vs PID-fuzzy (c = 4)', '',
         f'N = {N_ULANG} run per kasus (deterministik); pnp_derau: 1 run x {len(BENIH_DERAU)} benih '
         f'{BENIH_DERAU} (rata-rata ± simpangan baku antar-benih).',
         'Kolom tanda (hanya metrik utama): + = lebih baik dari PID nominal secara berarti, − = lebih buruk '
         'secara berarti (relatif ≥ 5% dan ≥ resolusi; variasi torsi tanpa resolusi di langkah 2: relatif ≥ 5% saja; '
         'tidak settle lebih buruk dari settle), kosong = tidak berarti. Semua metrik lebih kecil = lebih baik.', '']
    for (sk, lab), per_k in hasil.items():
        a0 = per_k['pid_nominal'][0]
        L += [f'## {sk}, {lab}', '']
        L.append('| | ' + ' | '.join(f'{NAMA_KONTROLER[k]} berhasil {int(round(per_k[k][0]["berhasil"][0] * per_k[k][0]["berhasil"][3]))}/{per_k[k][0]["berhasil"][3]}' for k in KONTROLER) + ' |')
        L.append('|---|---|---|---|')
        L.append('| syarat gagal | ' + ' | '.join(', '.join(per_k[k][1]) or '–' for k in KONTROLER) + ' |')
        L += ['', '| metrik | PID nominal | PID tinggi | ± | PID-fuzzy | ± | fuzzy vs tinggi |', '|---|---|---|---|---|---|---|']
        utama = UTAMA[jenis(sk)]
        for nama in [n for n in utama if n in a0] + [n for n in a0 if n not in utama and n != 'berhasil']:
            sel = []
            for k in KONTROLER:
                x, sd, ts, n = per_k[k][0][nama]
                sel.append(fmt(x, ts, n, sd))
            if nama in utama:
                a1, a2 = per_k['pid_tinggi'][0][nama], per_k['fuzzy'][0][nama]
                t1 = tanda(a0[nama][0], a1[0], nama, a0[nama][2], a1[2])
                t2 = tanda(a0[nama][0], a2[0], nama, a0[nama][2], a2[2])
                t3 = tanda(a1[0], a2[0], nama, a1[2], a2[2])
                nm = f'**{nama}**'
            else:
                t1 = t2 = t3 = ''
                nm = nama
            L.append(f'| {nm} | {sel[0]} | {sel[1]} | {t1} | {sel[2]} | {t2} | {t3} |')
        L.append('')
    return '\n'.join(L)


KETERANGAN = ('N = 3 run per kasus (deterministik, sebaran 0); pnp_derau: rata-rata ± simpangan baku 5 benih. '
              '(+) / (−) = lebih baik / lebih buruk dari PID nominal secara berarti (relatif ≥ 5% dan ≥ resolusi '
              'langkah 2; variasi torsi: relatif ≥ 5% saja; tidak settle lebih buruk dari settle). '
              'Semua metrik: lebih kecil = lebih baik. Tabel semua metrik: tahap5_evaluasi_tabel_lengkap.md.')


def ringkasan_utama(hasil) -> str:
    """Tabel ringkas: metrik utama per skenario dan beban, ketiga kontroler berdampingan."""
    L = ['| skenario | beban | metrik | PID nominal | PID tinggi | PID-fuzzy |', '|---|---|---|---|---|---|']
    for (sk, lab), per_k in hasil.items():
        utama = [n for n in UTAMA[jenis(sk)] if n in per_k['pid_nominal'][0]]
        for nama in utama + ['berhasil']:
            sel = []
            for k in KONTROLER:
                x, sd, ts, n = per_k[k][0][nama]
                if nama == 'berhasil':
                    sel.append(f'{int(round(x * n))}/{n}')
                    continue
                s = fmt(x, ts, n, sd)
                if k != 'pid_nominal':
                    a0 = per_k['pid_nominal'][0][nama]
                    t = tanda(a0[0], x, nama, a0[2], ts)
                    s += {'+': ' (+)', '−': ' (−)'}.get(t, '')
                sel.append(s)
            L.append(f'| {sk} | {lab} | {nama} | ' + ' | '.join(sel) + ' |')
    return '\n'.join(L)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--domain', type=int, default=87)
    ap.add_argument('--rencana', action='store_true')
    ap.add_argument('--hanya-hitung', action='store_true')
    ap.add_argument('--kontroler', nargs='*', choices=KONTROLER,
                    help='hanya kontroler ini (untuk menjalankan beberapa proses paralel, domain berbeda)')
    a = ap.parse_args(argv)
    cek_definisi()
    if a.rencana:
        t = daftar_tugas()
        for i, (k, label, sk, arg, n) in enumerate(t, 1):
            print(f'{i:2d}. {k:12s} {label:12s} {sk:12s} {n} run  {" ".join(arg)}')
        print(f'total {sum(x[4] for x in t)} run')
        return 0
    if not a.hanya_hitung:
        kode = jalankan_semua(a.domain, a.kontroler)
        if kode:
            sys.exit(kode)
        if a.kontroler:
            return 0                  # sebagian kontroler: tabel dibuat setelah semua selesai
    hasil = kumpulkan()
    docs = Path.home() / 'ros2_ws' / 'docs'
    awalan = SK.awalan_docs()         # None = jangan menimpa docs (LENGAN_HASIL diset)
    for nama, isi in (('tabel_lengkap.md', markdown(hasil)),
                      ('tabel_ringkas.md', '# Evaluasi tahap 5: metrik utama\n\n' + KETERANGAN + '\n\n'
                       + ringkasan_utama(hasil) + '\n')):
        (AKAR / nama).write_text(isi)
        if awalan is not None:
            (docs / f'{awalan}tahap5_evaluasi_{nama}').write_text(isi)
    from .grafik_evaluasi import gambar_semua
    gambar_semua(hasil, AKAR)
    print(ringkasan_utama(hasil))
    print(f'ditulis: {AKAR}/tabel_lengkap.md, tabel_ringkas.md, grafik *.png')
    return 0


if __name__ == '__main__':
    sys.exit(main())
