"""Buat berkas parameter kontroler untuk skala LENGAN_SKALA (S3): lengan_kontroler/config/kontroler_s<s>.yaml.

    LENGAN_SKALA=4 ros2 run lengan_eksperimen buat_konfigurasi_skala [--E0 e1 e2 e3] [--c C]
    LENGAN_SKALA=1 ros2 run lengan_eksperimen buat_konfigurasi_skala --cek   # bandingkan dg kontroler.yaml

Satu sumber: struktur dan nilai non-skala dari kontroler.yaml (skala 1); yang diturunkan ulang:
  - gain PID: rumus penempatan kutub tuning.gain, omega = 30 rad/s (sama dengan tahap 4), M_jj maks
    sepanjang pnp_kuintik + HOME pada skala ini, dibulatkan 4 angka penting (seperti kontroler.yaml)
  - tau_maks = effort skala.yaml; gravitasi: massa link2/link3 dan panjang dari skala.yaml
  - fuzzy.E0: galat maks PID nominal di setel_pnp beban penyetelan berat (aturan tahap 5), lewat --E0
  - fuzzy.c: hasil penyetelan ulang (aturan J(c) beku), lewat --c
Nilai E0/c yang belum diberikan diambil dari berkas skala itu yang sudah ada; bila belum ada,
E0 = nilai skala 1 dan c = 1.0 SEMENTARA (hanya untuk menjalankan PID; fuzzy belum boleh dipakai).
"""
from __future__ import annotations

import argparse
import math
from pathlib import Path

import numpy as np
import yaml

from lengan_kinematika import dinamika as D
from lengan_kinematika import kinematika as K
from lengan_kinematika import skala as SK

from . import tuning as TU

OMEGA = 30.0
KONFIG = Path(__file__).resolve().parents[2] / 'lengan_kontroler' / 'config'


def bulat(x, n=4):
    return float(f'{x:.{n}g}')


def gain_skala() -> dict:
    m_maks, _ = TU.inersia_lintasan()
    g = TU.gain([OMEGA] * 3, m_maks)
    return {k: [bulat(v) for v in g[k]] for k in ('kp', 'ki', 'kd')}, m_maks


def isi(E0, c, gain, m_maks, catatan) -> str:
    dasar = yaml.safe_load((KONFIG / 'kontroler.yaml').read_text())
    p = dasar['kontroler_sendi']['ros__parameters']
    f = p['fuzzy']
    d = p['derau']
    t = SK.EFFORT_MAKS
    return f"""# Parameter kontroler pada skala {SK.LABEL} (S3, cabang skala4). DIBUAT OTOMATIS oleh
#   LENGAN_SKALA={SK.LABEL} ros2 run lengan_eksperimen buat_konfigurasi_skala
# Jangan diedit tangan: ubah sumbernya (kontroler.yaml, lengan_description/config/skala.yaml) atau
# argumen --E0/--c. {catatan}
controller_manager:
  ros__parameters:
    update_rate: {dasar['controller_manager']['ros__parameters']['update_rate']}

    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster

    kontroler_sendi:
      type: lengan_kontroler/KontrolerSendi

kontroler_sendi:
  ros__parameters:
    joints: [joint1, joint2, joint3]
    penentu_gain: {p['penentu_gain']}
    # penempatan kutub (s + {OMEGA:g})^3, M_jj maks pnp_kuintik + HOME = {[bulat(x) for x in m_maks]} kg m^2
    kp: {gain['kp']}
    ki: {gain['ki']}
    kd: {gain['kd']}
    tau_maks: [{t}, {t}, {t}]
    kompensasi_gravitasi: {str(p['kompensasi_gravitasi']).lower()}
    gravitasi:                   # massa LENGAN saja, tanpa beban
      g: {p['gravitasi']['g']}
      m2: {D.MASSA[1]!r}
      m3: {D.MASSA[2]!r}
      l2: {K.L2!r}
      c2: {K.L2 / 2!r}
      c3: {K.L3 / 2!r}
    log_setiap: {p['log_setiap']}
    fuzzy:
      tabel: "{f['tabel']}"
      E0: {[float(x) for x in E0]}
      c: {float(c)!r}
      omega: {f['omega']}
      faktor_kp: {f['faktor_kp']}
      faktor_kd: {f['faktor_kd']}
      faktor_ki: {f['faktor_ki']}
    derau:
      aktif: {str(d['aktif']).lower()}
      bit: {d['bit']}
      sigma: {d['sigma']}
      tau_v: {d['tau_v']}
      benih: {d['benih']}
"""


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--E0', type=float, nargs=3)
    ap.add_argument('--c', type=float)
    ap.add_argument('--cek', action='store_true', help='hanya bandingkan gain hasil rumus dengan berkas skala ini')
    a = ap.parse_args(argv)
    gain, m_maks = gain_skala()
    berkas = KONFIG / SK.berkas_kontroler()
    if a.cek:
        p = yaml.safe_load(berkas.read_text())['kontroler_sendi']['ros__parameters']
        ok = all(np.allclose(gain[k], p[k], rtol=0, atol=0) for k in gain)
        print(f'gain rumus {gain}\ngain berkas { {k: p[k] for k in gain} }\nSAMA: {ok}')
        return 0 if ok else 1
    if SK.S == 1.0:
        raise SystemExit('skala 1 memakai kontroler.yaml (ditulis tangan, beku); pakai --cek')
    lama = yaml.safe_load(berkas.read_text())['kontroler_sendi']['ros__parameters']['fuzzy'] \
        if berkas.exists() else None
    E0 = a.E0 or (lama['E0'] if lama else None)
    c = a.c if a.c is not None else (lama['c'] if lama else None)
    catatan = []
    if E0 is None:
        E0 = yaml.safe_load((KONFIG / 'kontroler.yaml').read_text())['kontroler_sendi']['ros__parameters']['fuzzy']['E0']
        catatan.append('E0 SEMENTARA (nilai skala 1)')
    if c is None:
        c = 1.0
        catatan.append('c SEMENTARA (1.0)')
    berkas.write_text(isi(E0, c, gain, m_maks, '; '.join(catatan) or 'E0 dan c final (lihat docs).'))
    print(f'ditulis {berkas}: {gain}, E0 {E0}, c {c} {catatan}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
