"""Penurunan batas sendi untuk skala LENGAN_SKALA (S3). Tanpa Gazebo.

    LENGAN_SKALA=4 ros2 run lengan_eksperimen batas_skala

1. Batas kecepatan: ujung lengan <= V_UJUNG (2 m/s) pada jangkauan penuh L2 + L3.
2. Batas torsi: TORSI_MARGIN x puncak kebutuhan misi terberat, dibulatkan ke atas ke kelipatan 10 N m
   (skala 1: 1 N m), sama untuk ketiga sendi (seperti skala 1). Kebutuhan = torsi model (invers
   dinamika M qdd + c + B qd + G) dengan beban terberat (0.2 kg x s^3) + massa gripper (0.02 kg x s^3)
   sebagai massa titik di tool0, di sepanjang referensi misi beku (pnp_kuintik, pnp_kubik,
   setel_pnp) setiap 1 ms, dan torsi statis di titik kerja ruang tugas (grid rho x z, ik_aman).
3. Batas percepatan MoveIt: aturan R4 tahap 6 yang dibekukan, eta = 0.4 (docs/penjelasan.md).
   Jerk = 10 x percepatan (aturan langkah C tahap 6).
"""
from __future__ import annotations

import argparse
import itertools
import json
import math

import numpy as np

from lengan_kinematika import dinamika as D
from lengan_kinematika import kinematika as K
from lengan_kinematika import skala as SK
from lengan_kinematika import trajektori as T
from lengan_kinematika import validasi as V

V_UJUNG = 2.0                 # m/s, permintaan pengguna (S3)
TORSI_MARGIN = 2.0            # x puncak kebutuhan (rentang pengguna 1.5-2; dipilih ujung konservatif)
ETA = 0.4                     # R4, dibekukan tahap 6
FAKTOR_JERK = 10.0            # jerk = 10 a (dibekukan tahap 6 langkah C)
MISI = ('pnp_kuintik', 'pnp_kubik', 'setel_pnp')
GRID_Q2, GRID_Q3 = 63, 105    # R4: grid pose q2 x q3


def beban_terberat() -> float:
    return SK.massa(0.2) + SK.massa(0.02)          # objek terberat + gripper (titik di tool0)


def batas_kecepatan() -> float:
    """Dibulatkan ke bawah ke 0.1 rad/s (ujung tidak melebihi V_UJUNG)."""
    return math.floor(V_UJUNG / (K.L2 + K.L3) * 10 + 1e-9) / 10


def puncak_misi(beban: float) -> dict:
    from lengan_eksperimen import skenario as S
    out = {}
    for nama in MISI:
        r = S.siapkan(nama, beban)
        h = T.validasi_lintasan(r.traj, beban=beban, tau_maks=np.inf, v_maks=np.inf)
        out[nama] = np.asarray(h.tau_maks).tolist()
    return out


def puncak_statis(beban: float) -> dict:
    """Torsi gravitasi maksimum di titik kerja: rho 0.05..0.275 m x s, z 0.04..0.16 m x s."""
    G = np.zeros(3)
    n = 0
    for rho in np.linspace(SK.panjang(0.05), SK.panjang(0.275), 46):
        for z in np.linspace(SK.panjang(0.04), SK.panjang(0.16), 25):
            try:
                q = V.ik_aman(np.array([rho, 0.0, z]), 'atas').q
            except K.IKError:
                continue
            G = np.maximum(G, np.abs(D.gravitasi(np.array(q), beban)))
            n += 1
    return {'G_maks': G.tolist(), 'n_titik': n}


def pose_aman():
    Q = []
    for q2 in np.linspace(K.BATAS[1][0], K.BATAS[1][1], GRID_Q2):
        for q3 in np.linspace(K.BATAS[2][0], K.BATAS[2][1], GRID_Q3):
            q = np.array([0.0, q2, q3])
            if V.validasi(q).aman:
                Q.append(q)
    return Q


def batas_percepatan(tau_maks: float, beban: float, v: float, eta: float = ETA) -> dict:
    """Aturan R4: sum_k |M_jk| a_k + |G_j| + max|c_j| + B v <= eta tau_maks (maks atas pose aman)."""
    Q = pose_aman()
    Mm = np.zeros((3, 3))
    Gm = np.zeros(3)
    cm = np.zeros(3)
    kombinasi = [np.array(x) for x in itertools.product((-v, -v / 2, 0.0, v / 2, v), repeat=3)]
    for q in Q:
        Mm = np.maximum(Mm, np.abs(D.matriks_inersia(q, beban)))
        Gm = np.maximum(Gm, np.abs(D.gravitasi(q, beban)))
        for qd in kombinasi:
            cm = np.maximum(cm, np.abs(D.coriolis(q, qd, beban)))
    sisa = eta * tau_maks - Gm - cm - D.B_SENDI * v
    a1 = sisa[0] / Mm[0, 0]
    a23 = min(sisa[1] / (Mm[1, 1] + Mm[1, 2]), sisa[2] / (Mm[1, 2] + Mm[2, 2]))
    return {'n_pose': len(Q), 'M_maks': Mm.tolist(), 'G_maks': Gm.tolist(), 'c_maks': cm.tolist(),
            'sisa': sisa.tolist(), 'a': [a1, a23, a23], 'layak': bool(a1 > 0 and a23 > 0)}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--tau', type=float, help='hanya hitung R4 untuk batas torsi ini')
    ap.add_argument('--v', type=float, help='kecepatan untuk suku c dan B v di R4 (bawaan V_MAKS skenario)')
    ap.add_argument('--beban-r4', type=float, help='beban R4 (bawaan 0.2 kg x s^3)')
    a = ap.parse_args(argv)
    from lengan_eksperimen import skenario as S
    v = a.v if a.v is not None else S.V_MAKS
    out = {'skala': SK.S, 'L': [K.L1, K.L2, K.L3], 'massa': list(D.MASSA), 'B': D.B_SENDI,
           'V_MAKS_skenario': S.V_MAKS}
    if a.tau is None:
        out['kecepatan_batas'] = batas_kecepatan()
        bb = beban_terberat()
        out['beban_kebutuhan'] = bb
        out['misi'] = puncak_misi(bb)
        out['statis'] = puncak_statis(bb)
        puncak = max(max(x) for x in out['misi'].values())
        puncak = max(puncak, max(out['statis']['G_maks']))
        langkah = 10.0 if SK.S >= 2 else 1.0
        out['puncak'] = puncak
        out['effort_batas'] = math.ceil(TORSI_MARGIN * puncak / langkah - 1e-9) * langkah
        tau = out['effort_batas']
    else:
        tau = a.tau
    br4 = a.beban_r4 if a.beban_r4 is not None else SK.massa(0.2)
    out['r4'] = {'tau': tau, 'beban': br4, 'v': v, **batas_percepatan(tau, br4, v)}
    out['r4']['jerk'] = [FAKTOR_JERK * x for x in out['r4']['a']]
    print(json.dumps(out, indent=1))


if __name__ == '__main__':
    raise SystemExit(main())
