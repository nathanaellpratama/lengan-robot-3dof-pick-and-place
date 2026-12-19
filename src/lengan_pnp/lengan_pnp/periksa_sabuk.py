"""Poles visual4 E3: rusuk sabuk mengikuti kubus? Perpindahan rusuk (tanpa lompatan periode) vs kubus di sabuk.

Pakai: LENGAN_SKALA=4 python3 -m lengan_pnp.periksa_sabuk hasil/skala4/produksi/<label>
"""
import json, sys
import numpy as np
from pathlib import Path
from lengan_pnp import analisis_produksi as A, uji_7b as U, konveyor as KV

F = Path(sys.argv[1])
kp, pose = A.muat_pose(F / 'run1_pose.csv')
t = U.kolom(kp, pose, 't_sim')
kubus = sorted({c[:-6] for c in kp if c.endswith('_lekat')})
out = {}
for nama in KV.STASIUN:
    g = KV.garis_sabuk(nama)
    c, u = KV.sabuk()[nama].kotak_terus()
    xg = U.kolom(kp, pose, f'garis_{nama}_x')
    d = np.diff(xg)
    lompat = d < -g['periode'] / 2                      # pengembalian satu periode
    d_un = np.where(lompat, d + g['periode'], d)
    sel = []
    for nm in kubus:
        x, y = U.kolom(kp, pose, f'{nm}_x'), U.kolom(kp, pose, f'{nm}_y')
        lek = U.kolom(kp, pose, f'{nm}_lekat') > 0.5
        di = (x[:-1] >= c[0] - u[0] / 2) & (x[:-1] <= c[0] + u[0] / 2) & (np.abs(y[:-1] - c[1]) < u[1] / 2) \
            & ~lek[:-1] & (np.abs(np.diff(x)) < 0.05)   # tanpa teleport
        gerak = di & (np.abs(np.diff(x)) > 1e-6)
        if gerak.any():
            sel.append(np.abs(np.diff(x)[gerak] - d_un[gerak]))
            # jarak total
    e = np.concatenate(sel) if sel else np.array([0.0])
    dt = np.diff(t)
    v_garis = d_un / dt
    out[nama] = {'n_lompat_periode': int(lompat.sum()),
                 'v_garis_maks': float(np.abs(v_garis).max()),
                 'selisih_perpindahan_per_sampel_maks_mm': float(1e3 * e.max()),
                 'selisih_perpindahan_rata_mm': float(1e3 * e.mean()),
                 'sampel_kubus_bergerak': int(sum(len(s) for s in sel)),
                 'offset_min_maks_m': [float((xg - g['x0']).min()), float((xg - g['x0']).max())],
                 'langkah_maju_maks_mm': float(1e3 * d_un.max()), 'langkah_mundur_min_mm': float(1e3 * d_un.min()),
                 'fraksi_sampel_garis_bergerak': float((np.abs(d_un) > 1e-7).mean())}
    print(nama, json.dumps(out[nama]))
(F / 'cek_garis.json').write_text(json.dumps(out, indent=1))
