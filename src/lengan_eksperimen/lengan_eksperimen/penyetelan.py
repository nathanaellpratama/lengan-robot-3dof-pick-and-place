"""Penyetelan skalar normalisasi c untuk PID-fuzzy (tahap 5 langkah 6).

Aturan dibekukan di docs/penjelasan.md (Tahap 5, "Langkah 3 (lanjutan)" poin 1, dan keputusan
opsi A). Ringkas:
  - hanya skenario penyetelan (S.SKENARIO_PENYETELAN) x beban penyetelan (S.BEBAN_PENYETELAN);
    skenario dan beban evaluasi tidak pernah dipakai di sini
  - 7 nilai c x 2 skenario x 2 beban = 28 run Gazebo, 1 run per kasus (deterministik)
  - J(c) = rata-rata 18 rasio metrik fuzzy / metrik PID tetap nominal pada kasus yang sama
  - syarat mutlak: semua run berhasil; jenuh setel_pnp = 0; sumbangan perubahan gain
    max_k(|dKp e| + |dKd de|) <= 1 mN·m di setel_pnp, di JENDELA PELACAKAN t_k >= T_MULAI
    (jendela langkah 2; masa awal dan setel_step hanya dilaporkan, keputusan pengguna)
  - pilih c dengan J terkecil di antara c yang lolos; c lain dalam 1% dari minimum -> c terbesar
  - bila sumbangan perubahan gain di setel_pnp melanggar batas: BERHENTI dan tanya pengguna

    ros2 run lengan_eksperimen setel_c --rencana       # tampilkan urutan run, tidak menjalankan
    ros2 run lengan_eksperimen setel_c                 # jalankan (run yang sudah ada dilewati)
    ros2 run lengan_eksperimen setel_c --hanya-hitung  # tabel J(c) dari CSV yang ada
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
from . import skenario as S

NILAI_C = (0.5, 0.71, 1.0, 1.41, 2.0, 2.83, 4.0)      # dibekukan
URUTAN_C = tuple(sorted(NILAI_C, reverse=True))       # run: c terbesar (paling dekat nominal) dulu
BATAS_SUMBANGAN = SK.torsi(1.0e-3)                               # N·m, hanya di setel_pnp (opsi A)
TOLERANSI_SERI = 0.01                                  # J dalam 1% dari minimum dianggap seri
AKAR_HASIL = SK.akar_hasil() / 'tahap5'
AKAR_PID = AKAR_HASIL / 'setel_pid_beban_{b}'          # penyebut: PID tetap nominal, sudah dijalankan

# 18 metrik: (skenario, kunci, keterangan, satuan, resolusi langkah 2 atau None)
_r = SK.panjang(0.01)      # resolusi jarak (mm) skala 1 = 0.01, x s
METRIK_PNP = (('rmse_ujung', 'RMSE ujung', 'mm', _r),
              ('galat_ujung_maks', 'galat ujung maks', 'mm', _r),
              ('os_mrad', 'overshoot ambil/letak (Σ sendi, maks)', 'mrad', 0.01),
              ('settling_halus', 'settling halus ambil/letak (maks)', 's', 0.001),
              ('simpangan_awal', 'simpangan awal', 'mm', _r),
              ('variasi_torsi', 'variasi torsi Σ', 'N·m/s', None))
METRIK_STEP = (('os_persen', 'overshoot maks antar-sendi', '%', 0.1),
               ('settling_2', 'settling 2%', 's', 0.001),
               ('variasi_torsi', 'variasi torsi Σ', 'N·m/s', None))


def cek_pemisahan():
    """Penyetelan tidak boleh memakai skenario atau beban evaluasi."""
    assert set(S.SKENARIO_PENYETELAN).isdisjoint(S.SKENARIO_EVALUASI)
    assert set(S.BEBAN_PENYETELAN).isdisjoint(S.BEBAN_EVALUASI)
    assert set(S.SKENARIO_PENYETELAN) == {'setel_pnp', 'setel_step'}


def daftar_kasus():
    """Kasus yang masuk J: (skenario, beban, kunci, keterangan, satuan, resolusi); urutan tetap."""
    out = []
    for sk, daftar in (('setel_pnp', METRIK_PNP), ('setel_step', METRIK_STEP)):
        for b in S.BEBAN_PENYETELAN:
            out += [(sk, b) + m for m in daftar]
    return out


# ------------------------------------------------------------------ metrik J dari satu run
def _settling(nilai, jendela):
    """Tidak settle (nan) -> jendela + 0.5 s (dibekukan; untuk ambil/letak = 1.0 s)."""
    return (jendela + 0.5, True) if (nilai is None or math.isnan(nilai)) else (nilai, False)


def metrik_j(m: dict, skenario: str) -> dict:
    """Ambil metrik J dari hasil metrik.hitung(). Juga kembalikan penanda 'tidak_settle'."""
    vt = float(np.sum(m['torsi']['variasi_per_s']))
    if skenario == 'setel_pnp':
        h = [x for x in m['henti'] if x['nama'] in ('ambil', 'letak')]
        assert len(h) == 2, 'setel_pnp harus punya titik henti ambil dan letak'
        st = [_settling(x['settling_halus_s'], x['jendela']) for x in h]
        return dict(rmse_ujung=m['pelacakan']['rmse_ujung_mm'],
                    galat_ujung_maks=m['pelacakan']['galat_ujung_maks_mm'],
                    os_mrad=max(1000.0 * float(np.sum(x['overshoot_rad'])) for x in h),
                    settling_halus=max(s for s, _ in st),
                    simpangan_awal=m['awal']['dev_ujung_maks_mm'],
                    variasi_torsi=vt, tidak_settle=any(t for _, t in st))
    h = [x for x in m['henti'] if x['nama'] == 'step']
    assert len(h) == 1, 'setel_step harus punya satu titik henti step'
    s, ts = _settling(h[0]['settling_s'], h[0]['jendela'])
    return dict(os_persen=float(np.nanmax(h[0]['overshoot_persen'])), settling_2=s,
                variasi_torsi=vt, tidak_settle=ts)


def sumbangan_gain(data):
    """max_k (|Kp_k - Kp_{k-1}| |e_k| + |Kd_k - Kd_{k-1}| |de_k|) per sendi (N·m) dan waktunya,
    terpisah untuk jendela pelacakan (t_k >= T_MULAI, termasuk perubahan tepat di T_MULAI, sama
    dengan lompatan torsi di metrik langkah 2) dan masa awal (t_k < T_MULAI; berisi artefak langkah
    fisika pertama tanpa torsi). e dan de seperti yang dipakai kontroler: qr - qu dan qdr - qd.
    Hasil: {'pelacakan': (maks[3], t[3]), 'awal': (maks[3], t[3])}."""
    t = data[:, M.IDX['t']]
    kp, kd = M.kolom(data, 'kp'), M.kolom(data, 'kd')
    qu = M.kolom(data, 'qu') if 'qu1' in M.IDX and data.shape[1] > M.IDX['qu1'] else M.kolom(data, 'q')
    e = M.kolom(data, 'qr') - qu
    de = M.kolom(data, 'qdr') - M.kolom(data, 'qd')
    s = np.abs(np.diff(kp, axis=0) * e[1:]) + np.abs(np.diff(kd, axis=0) * de[1:])
    tk = t[1:]
    out = {}
    for nama, m in (('pelacakan', tk >= S.T_MULAI), ('awal', tk < S.T_MULAI)):
        if not m.any():
            out[nama] = (np.zeros(3), np.full(3, np.nan))
            continue
        k = s[m].argmax(axis=0)
        out[nama] = (s[m].max(axis=0), tk[m][k])
    return out


# ------------------------------------------------------------------ satu kasus dari disk
def folder_kasus(akar: Path, c, b, sk) -> Path:
    return akar / f'c_{c:g}' / f'beban_{b:g}' / sk


def baca_kasus(folder: Path, sk: str, b: float):
    """(metrik lengkap, metrik J, sumbangan gain per jendela) dari run1.csv; None bila belum ada."""
    f = folder / 'run1.csv'
    if not f.exists():
        return None
    data = np.loadtxt(f, delimiter=',', skiprows=1)
    m = M.hitung(data, S.siapkan(sk, b))      # dari CSV, sama untuk PID dan fuzzy
    return m, metrik_j(m, sk), sumbangan_gain(data)


def cek_c_dipakai(folder: Path, c: float):
    """Pastikan kontroler di run itu memang memakai E = c E0 (dari log launch)."""
    log = (folder / 'run1_launch.log').read_text(errors='replace')
    r = re.search(r'fuzzy: tabel \d+x\d+, E=\[([^\]]+)\]', log)
    if r is None:
        raise RuntimeError(f'{folder}: baris "fuzzy: tabel" tidak ada di log (bukan mode fuzzy?)')
    E = np.array([float(x) for x in r.group(1).split()])
    E0 = np.array(param_fuzzy()['E0'])
    if not np.allclose(E, c * E0, rtol=1e-3):
        raise RuntimeError(f'{folder}: E di log {E} != c E0 = {c * E0}')


# ------------------------------------------------------------------ J dan pemilihan c
def rasio(nilai_fuzzy: dict, nilai_pid: dict) -> dict:
    """18 rasio; penyebut di bawah resolusi diganti resolusi (aturan yang dibekukan)."""
    out = {}
    for sk, b, kunci, _, _, res in daftar_kasus():
        pen = nilai_pid[(sk, b)][kunci]
        if res is not None and pen < res:
            pen = res
        out[(sk, b, kunci)] = nilai_fuzzy[(sk, b)][kunci] / pen
    return out


def pilih_c(J: dict, lolos: dict):
    """c dengan J terkecil di antara yang lolos; seri dalam 1% -> c terbesar. None bila tak ada."""
    kandidat = [c for c in J if lolos[c]]
    if not kandidat:
        return None
    jmin = min(J[c] for c in kandidat)
    return max(c for c in kandidat if J[c] <= jmin * (1.0 + TOLERANSI_SERI))


# ------------------------------------------------------------------ menjalankan
def param_fuzzy() -> dict:
    from ament_index_python.packages import get_package_share_directory
    f = Path(get_package_share_directory('lengan_kontroler')) / 'config' / SK.berkas_kontroler()
    return dict(yaml.safe_load(f.read_text())['kontroler_sendi']['ros__parameters']['fuzzy'])


def tulis_gain(akar: Path, c: float) -> Path:
    fz = param_fuzzy()
    fz['c'] = float(c)
    f = akar / f'c_{c:g}' / 'gain.yaml'
    f.parent.mkdir(parents=True, exist_ok=True)
    f.write_text(yaml.safe_dump({'penentu_gain': 'fuzzy', 'fuzzy': fz}))
    return f


def rencana_run():
    return [(c, b, sk) for c in URUTAN_C for b in S.BEBAN_PENYETELAN for sk in S.SKENARIO_PENYETELAN]


def jalankan_semua(akar: Path, domain: int, berhenti: bool = True):
    """Jalankan run yang belum ada; berhenti bila sumbangan gain setel_pnp melanggar batas
    (berhenti=False: hanya dicatat, c itu gugur di tabel; dipakai setelah pengguna memutuskan)."""
    for i, (c, b, sk) in enumerate(rencana_run(), 1):
        folder = folder_kasus(akar, c, b, sk)
        if (folder / 'run1.csv').exists():
            print(f'[{i:2d}/28] c={c:g} beban={b:g} {sk}: sudah ada, dilewati', flush=True)
        else:
            print(f'[{i:2d}/28] c={c:g} beban={b:g} {sk}: menjalankan Gazebo', flush=True)
            gain = tulis_gain(akar, c)
            r = subprocess.run(['ros2', 'run', 'lengan_eksperimen', 'jalankan', '--skenario', sk,
                                '--beban', str(b), '--ulang', '1', '--gain', str(gain),
                                '--keluaran', str(akar / f'c_{c:g}'), '--label', f'beban_{b:g}',
                                '--domain', str(domain)])
            if r.returncode != 0 or not (folder / 'run1.csv').exists():
                print(f'run gagal dijalankan (kode {r.returncode}); berhenti', flush=True)
                return 2
        cek_c_dipakai(folder, c)
        sg = sumbangan_gain(np.loadtxt(folder / 'run1.csv', delimiter=',', skiprows=1))
        for nama in ('pelacakan', 'awal'):
            print(f'        sumbangan perubahan gain maks, {nama}: {np.round(1e3 * sg[nama][0], 3)} mN·m '
                  f'(t = {np.round(sg[nama][1], 3)} s)', flush=True)
        if sk == 'setel_pnp' and sg['pelacakan'][0].max() > BATAS_SUMBANGAN:
            if not berhenti:
                print(f'        c={c:g} GUGUR (sumbangan gain pelacakan > {1e3 * BATAS_SUMBANGAN:g} mN·m), run lain tetap '
                      'dijalankan untuk kelengkapan tabel', flush=True)
                continue
            print(f'BERHENTI: sumbangan perubahan gain di jendela pelacakan setel_pnp (c={c:g}, beban '
                  f'{b:g} kg) {1e3 * sg["pelacakan"][0].max():.3f} mN·m > {1e3 * BATAS_SUMBANGAN:g} mN·m. Sesuai keputusan '
                  'pengguna, tanya dulu sebelum melanjutkan (pembatas laju tidak ditambahkan '
                  'otomatis).', flush=True)
            return 3
    return 0


# ------------------------------------------------------------------ tabel
def hitung_tabel(akar: Path):
    pid = {}
    for sk in S.SKENARIO_PENYETELAN:
        for b in S.BEBAN_PENYETELAN:
            hasil = baca_kasus(Path(str(AKAR_PID).format(b=f'{b:g}')) / sk, sk, b)
            if hasil is None:
                raise RuntimeError(f'penyebut PID {sk} {b} kg tidak ada')
            pid[(sk, b)] = hasil[1]
    baris = {}
    for c in NILAI_C:
        kasus = {}
        for sk in S.SKENARIO_PENYETELAN:
            for b in S.BEBAN_PENYETELAN:
                kasus[(sk, b)] = baca_kasus(folder_kasus(akar, c, b, sk), sk, b)
        if any(v is None for v in kasus.values()):
            continue
        nilai = {k: v[1] for k, v in kasus.items()}
        R = rasio(nilai, pid)
        berhasil = {k: bool(v[0]['keberhasilan']['berhasil']) for k, v in kasus.items()}
        gagal_syarat = {k: [n for n, ok in v[0]['keberhasilan']['syarat'].items() if not ok]
                        for k, v in kasus.items()}
        jenuh = {b: float(np.max(kasus[('setel_pnp', b)][0]['torsi']['persen_jenuh']))
                 for b in S.BEBAN_PENYETELAN}
        sg = {k: v[2] for k, v in kasus.items()}
        sg_pnp = max(float(sg[('setel_pnp', b)]['pelacakan'][0].max()) for b in S.BEBAN_PENYETELAN)
        syarat = dict(berhasil=all(berhasil.values()),
                      jenuh_pnp_nol=all(j == 0.0 for j in jenuh.values()),
                      sumbangan_pnp=sg_pnp <= BATAS_SUMBANGAN)
        baris[c] = dict(rasio=R, J=float(np.mean(list(R.values()))), nilai=nilai, syarat=syarat,
                        lolos=all(syarat.values()), berhasil=berhasil, gagal_syarat=gagal_syarat,
                        jenuh=jenuh, sumbangan=sg,
                        tidak_settle={k: v['tidak_settle'] for k, v in nilai.items()})
    terpilih = pilih_c({c: r['J'] for c, r in baris.items()}, {c: r['lolos'] for c, r in baris.items()}) \
        if len(baris) == len(NILAI_C) else None
    return pid, baris, terpilih


def markdown(pid, baris, terpilih) -> str:
    cs = sorted(baris)
    L = ['# Penyetelan c (PID-fuzzy), tahap 5 langkah 6', '',
         'Rasio = metrik fuzzy / metrik PID tetap nominal pada kasus yang sama (< 1 = fuzzy lebih baik).', '',
         '| skenario | beban | metrik | PID (penyebut) | ' + ' | '.join(f'c = {c:g}' for c in cs) + ' |',
         '|---|---|---|---|' + '---|' * len(cs)]
    for sk, b, kunci, ket, sat, _ in daftar_kasus():
        sel = []
        for c in cs:
            ts = baris[c]['tidak_settle'][(sk, b)] and kunci.startswith('settling')
            sel.append(f"{baris[c]['rasio'][(sk, b, kunci)]:.3f}" + (' (ts)' if ts else ''))
        L.append(f'| {sk} | {b:g} | {ket} | {pid[(sk, b)][kunci]:.4g} {sat} | ' + ' | '.join(sel) + ' |')
    L.append('| **J(c)** | | rata-rata 18 rasio | 1 | ' + ' | '.join(f"**{baris[c]['J']:.4f}**" for c in cs) + ' |')
    ya = lambda v: 'ya' if v else '**TIDAK**'
    L.append('| syarat | | semua run berhasil | | ' + ' | '.join(ya(baris[c]['syarat']['berhasil']) for c in cs) + ' |')
    L.append('| syarat | | jenuh setel_pnp = 0 | | ' + ' | '.join(ya(baris[c]['syarat']['jenuh_pnp_nol']) for c in cs) + ' |')
    for jendela in ('pelacakan', 'awal'):
        for sk in S.SKENARIO_PENYETELAN:
            for b in S.BEBAN_PENYETELAN:
                ket = f'syarat ≤ {1e3 * BATAS_SUMBANGAN:g}' if (sk == 'setel_pnp' and jendela == 'pelacakan') else 'dilaporkan'
                L.append(f'| sumbangan gain maks {jendela} (mN·m, j1/j2/j3) | {b:g} | {sk} ({ket}) | 0 | '
                         + ' | '.join('/'.join(f'{1e3 * v:.2f}' for v in baris[c]['sumbangan'][(sk, b)][jendela][0])
                                      for c in cs) + ' |')
    L.append('| **lolos syarat mutlak** | | | | ' + ' | '.join(ya(baris[c]['lolos']) for c in cs) + ' |')
    L += ['', '(ts) = tidak settle dalam jendela, dihitung jendela + 0.5 s (aturan yang dibekukan).', '']
    for c in cs:
        g = {f'{k[0]} {k[1]:g}': v for k, v in baris[c]['gagal_syarat'].items() if v}
        if g:
            L.append(f'- c = {c:g}: syarat keberhasilan gagal: {g}')
    L += ['', f'**c terpilih: {terpilih:g}**' if terpilih is not None else
          '**Tidak ada c yang lolos semua syarat mutlak (atau run belum lengkap).**', '']
    return '\n'.join(L)


def ke_json(x):
    if isinstance(x, dict):
        return {(' '.join(f'{v:g}' if isinstance(v, float) else str(v) for v in k)
                 if isinstance(k, tuple) else str(k)): ke_json(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [ke_json(v) for v in x]
    if isinstance(x, np.ndarray):
        return x.tolist()
    if isinstance(x, (np.floating, np.integer, np.bool_)):
        return x.item()
    return x


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--keluaran', default=str(AKAR_HASIL / 'penyetelan'))
    ap.add_argument('--domain', type=int, default=86)
    ap.add_argument('--rencana', action='store_true', help='hanya tampilkan urutan run')
    ap.add_argument('--hanya-hitung', action='store_true', help='tanpa Gazebo: tabel dari CSV yang ada')
    ap.add_argument('--tanpa-berhenti', action='store_true',
                    help='jangan berhenti saat syarat sumbangan gain dilanggar (c tetap gugur di tabel); '
                         'hanya setelah pengguna memutuskan')
    a = ap.parse_args(argv)
    cek_pemisahan()
    akar = Path(a.keluaran)
    if a.rencana:
        for i, (c, b, sk) in enumerate(rencana_run(), 1):
            print(f'{i:2d}. c = {c:g}, beban {b:g} kg, {sk} -> {folder_kasus(akar, c, b, sk)}')
        return 0
    if not a.hanya_hitung:
        kode = jalankan_semua(akar, a.domain, berhenti=not a.tanpa_berhenti)
        if kode:
            sys.exit(kode)
    pid, baris, terpilih = hitung_tabel(akar)
    md = markdown(pid, baris, terpilih)
    (akar / 'tabel_J.md').write_text(md)
    (akar / 'tabel_J.json').write_text(json.dumps(ke_json(dict(
        nilai_c=list(NILAI_C), terpilih=terpilih, pid=pid,
        hasil={f'{c:g}': r for c, r in baris.items()})), indent=1))
    print(md)
    print(f'ditulis: {akar}/tabel_J.md dan tabel_J.json')
    return 0


if __name__ == '__main__':
    sys.exit(main())
