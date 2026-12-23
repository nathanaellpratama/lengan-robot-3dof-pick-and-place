"""Tahap 7C/S8: misi pick and place dengan objek (referensi kuintik kita, gripper G2).

    ros2 run lengan_pnp tahap7 --pasangan              # bangkitkan + K1 pasangan pilot (2029) dan evaluasi (2028)
    ros2 run lengan_pnp tahap7 --pilot                 # pilot: PID nominal, 0 / 0.1 s^3 / 0.2 s^3 kg
    ros2 run lengan_pnp tahap7 --utama                 # misi utama: 3 kontroler x 3 massa
    ros2 run lengan_pnp tahap7 --evaluasi [--kontroler k]   # 20 pasangan x 3 massa (butuh kriteria beku)
    ros2 run lengan_pnp tahap7 --hanya-hitung --evaluasi    # hitung ulang kriteria dari data

Satu run = Gazebo baru; run yang sudah ada (run1.csv + kriteria.json) dilewati.
"""
from __future__ import annotations

import argparse
import contextlib
import json
import math
import os
import subprocess
import sys
from pathlib import Path

import numpy as np

from lengan_eksperimen import jalankan as J
from lengan_eksperimen import skenario as S
from lengan_kinematika import skala as SK
from lengan_pnp import gripper as GR
from lengan_pnp import kriteria as KR
from lengan_pnp import misi as MI
from lengan_pnp import pasangan as PS

AKAR = SK.akar_hasil() / 'tahap7'
BENIH_PILOT, BENIH_EVALUASI, N_EVALUASI = 2029, 2028, 20
MASSA = (0.0, SK.massa(0.1), SK.massa(0.2))
KONTROLER = ('pid_nominal', 'pid_tinggi', 'fuzzy')
UTAMA = PS.Pasangan('utama', tuple(S.OBJEK), tuple(S.TUJUAN))
TAG_BEKU = 'kriteria-beku-tahap7'


def f_pasangan(nama) -> Path:
    return AKAR / 'pasangan' / f'{nama}.json'


def simpan_pasangan():
    out = {}
    for nama, benih, n, awalan in (('pilot', BENIH_PILOT, 1, 'pilot'),
                                   ('evaluasi', BENIH_EVALUASI, N_EVALUASI, 'p')):
        simpan = {}

        def k1(p):
            ok, inf = PS.cek_k1(p)
            simpan[p.nama] = inf
            return ok, inf
        ps, info = PS.bangkitkan(benih, n, awalan, k1)
        k1 = {p.nama: simpan[p.nama] for p in ps}
        d = {'benih': benih, 'aturan': {'phi_maks_deg': 3.0, 'selisih_maks_deg': 2.0,
                                        'beda_azimut_min_rad': PS.BEDA_AZIMUT_MIN,
                                        'rentang_rho_m': info['rentang_rho']},
             'dicoba': info['dicoba'], 'gugur': info['gugur'],
             'pasangan': [p.ke_dict() for p in ps], 'k1': k1}
        f_pasangan(nama).parent.mkdir(parents=True, exist_ok=True)
        sementara = f_pasangan(nama).with_suffix(f'.{os.getpid()}.tmp')   # ganti sekaligus: aman bila dua proses bersamaan
        sementara.write_text(json.dumps(J.ke_json(d), indent=1))
        sementara.replace(f_pasangan(nama))
        out[nama] = d
        print(f'{nama}: {n} pasangan, dicoba {info["dicoba"]}, gugur {len(info["gugur"])} '
              f'({", ".join(sorted({g["alasan"] for g in info["gugur"]}))})', flush=True)
    ok, info = PS.cek_k1(UTAMA)
    (AKAR / 'pasangan' / 'utama_k1.json').write_text(json.dumps(J.ke_json(info), indent=1))
    print('utama K1:', ok, info['syarat'], flush=True)
    return out


def muat_pasangan(nama) -> list[PS.Pasangan]:
    if not f_pasangan(nama).exists():      # hasil/ tidak dilacak git: klon baru membuatnya lagi dari benih
        with contextlib.redirect_stdout(sys.stderr):
            simpan_pasangan()
    d = json.loads(f_pasangan(nama).read_text())
    return [PS.Pasangan(p['nama'], tuple(p['objek']), tuple(p['tujuan'])) for p in d['pasangan']]


def folder_run(kel, p, k, m) -> Path:
    return AKAR / kel / p.nama / k / f'massa_{m:g}'


def satu(kel: str, p: PS.Pasangan, k: str, m: float, hanya_hitung=False, foto='') -> dict:
    f = folder_run(kel, p, k, m)
    fk = f / 'kriteria.json'
    r = PS.rencana(p, m + GR.massa_total())          # K1: torsi model dengan objek + gripper
    if not (hanya_hitung or (f / 'run1.csv').exists()):
        timeout = False
        try:
            MI.jalankan(r, PS.dunia(p, r, m), k, f, 1, foto=foto)
        except RuntimeError as e:
            timeout = True
            (f / 'galat.txt').write_text(str(e))
        if timeout:
            h = {'massa': m, 'syarat': {'K7': False}, 'berhasil': False, 'kategori_gagal': 'K7',
                 'galat': (f / 'galat.txt').read_text()}
            fk.write_text(json.dumps(h, indent=1))
            return h
    if not (f / 'run1.csv').exists():
        return json.loads(fk.read_text()) if fk.exists() else {}
    h = KR.nilai(f, 1, r, p.tujuan, m)
    h['pasangan'] = p.ke_dict()
    h['kontroler'] = k
    fk.write_text(json.dumps(J.ke_json(h), indent=1))
    return h


def ringkas(h: dict) -> str:
    s = h.get('syarat', {})
    oa = h.get('objek_akhir', {})
    kj = h.get('kejadian', {}).get('lekat', {})
    return (f"berhasil={h.get('berhasil')} gagal={h.get('kategori_gagal')} "
            f"K={','.join(f'{k}:{int(v) if v is not None else "-"}' for k, v in s.items())} "
            f"lekat jarak={1e3 * kj.get('jarak', float('nan')):.3f}mm qd={kj.get('qd_maks', float('nan')):.2e} "
            f"objek xy={oa.get('xy_ke_tujuan_mm', float('nan')):.2f}mm z={oa.get('z_minus_a2_mm', float('nan')):.3f}mm "
            f"miring={oa.get('miring_deg', float('nan')):.3f}deg angkat_maks={h.get('jendela_angkat', {}).get('galat_ujung_maks_mm', float('nan')):.2f}mm")


def tag_ada() -> bool:
    r = subprocess.run(['git', '-C', str(SK.akar_ws()), 'tag', '-l', TAG_BEKU],
                       capture_output=True, text=True)
    return r.stdout.strip() == TAG_BEKU


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--pasangan', action='store_true')
    ap.add_argument('--pilot', action='store_true')
    ap.add_argument('--utama', action='store_true')
    ap.add_argument('--evaluasi', action='store_true')
    ap.add_argument('--kontroler', nargs='*', default=list(KONTROLER))
    ap.add_argument('--massa', nargs='*', type=float, default=list(MASSA))
    ap.add_argument('--hanya-hitung', action='store_true')
    ap.add_argument('--domain', type=int, default=int(os.environ.get('UJI_DOMAIN', 104)))
    a = ap.parse_args(argv)
    os.environ['ROS_DOMAIN_ID'] = str(a.domain)
    if a.pasangan:
        simpan_pasangan()
    tugas = []
    if a.pilot:
        tugas += [('pilot', p, 'pid_nominal', m) for p in muat_pasangan('pilot') for m in a.massa]
    if a.utama:
        tugas += [('utama', UTAMA, k, m) for k in a.kontroler for m in a.massa]
    if a.evaluasi:
        if not tag_ada():
            print(f'PERINGATAN: tag {TAG_BEKU} tidak ada di klon ini; kriteria tetap yang ada di kode', flush=True)
        tugas += [('evaluasi', p, k, m) for p in muat_pasangan('evaluasi') for k in a.kontroler for m in a.massa]
    for i, (kel, p, k, m) in enumerate(tugas, 1):
        print(f'[{i}/{len(tugas)}] {kel} {p.nama} {k} {m:g} kg', flush=True)
        h = satu(kel, p, k, m, a.hanya_hitung)
        print('   ', ringkas(h), flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
