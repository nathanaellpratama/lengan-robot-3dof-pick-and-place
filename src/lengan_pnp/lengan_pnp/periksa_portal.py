"""Poles visual4 E4: kubus tidak pernah muncul/hilang mendadak di tempat terlihat (mode --terus).

Dari berkas pose run: setiap teleport kubus (lompatan > 5 cm dalam satu sampel) harus berawal DAN berakhir di
posisi yang tersembunyi penuh (kardus visual seluruhnya di dalam rumah portal + pengumpan, di bawah atas bukaan).
Juga: saat pertama terlihat sesudah dilepas di sabuk masuk, yaw kubus terhadap sumbu sabuk = 0 dan kubus di tengah
lebar sabuk. Pakai: LENGAN_SKALA=4 python3 -m lengan_pnp.periksa_portal hasil/skala4/produksi/<label>
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

from lengan_pnp import analisis_produksi as A
from lengan_pnp import konveyor as KV
from lengan_pnp import misi as MI
from lengan_pnp import tampilan as TP
from lengan_pnp import uji_7b as U

LOMPAT = 0.05                    # m per sampel pose (10 ms): jauh di atas laju sabuk/lengan


def yaw_q(qw, qx, qy, qz):
    return np.arctan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy ** 2 + qz ** 2))


def tersembunyi(x, y, z, yaw) -> bool:
    """Kardus visual seluruhnya di dalam portal + pengumpan salah satu sabuk (pusat kubus x, y, z)."""
    w, tinggi = TP.ukuran_kardus_visual(MI.A)
    ext = w / 2 * (abs(math.cos(yaw)) + abs(math.sin(yaw)))
    for b, s in KV.sabuk().items():
        arah = -1 if b.startswith('masuk') else 1
        x0, x1 = TP.rentang_pengumpan(s.x_ujung_luar(), arah)
        lb = 1.25 * KV.LEBAR
        atas_bukaan = KV.H_SABUK + 2 * MI.A
        if x0 < x - ext and x + ext < x1 and abs(y - s.pusat[1]) + ext < lb / 2 \
                and z - MI.A / 2 + tinggi < atas_bukaan:
            return True
    return False


def periksa(folder: Path) -> dict:
    kp, pose = A.muat_pose(folder / 'run1_pose.csv')
    kubus = sorted({c[:-6] for c in kp if c.endswith('_lekat')})
    hasil = {'teleport': 0, 'teleport_terlihat': [], 'muncul_pertama': [], 'muncul_buruk': []}
    for nm in kubus:
        k = {a: U.kolom(kp, pose, f'{nm}_{a}') for a in ('x', 'y', 'z', 'qw', 'qx', 'qy', 'qz')}
        t = U.kolom(kp, pose, 't_sim')
        yaw = yaw_q(k['qw'], k['qx'], k['qy'], k['qz'])
        lompat = np.hypot(np.diff(k['x']), np.diff(k['y'])) > LOMPAT
        for i in np.flatnonzero(lompat):
            hasil['teleport'] += 1
            a = tersembunyi(k['x'][i], k['y'][i], k['z'][i], yaw[i])
            b = tersembunyi(k['x'][i + 1], k['y'][i + 1], k['z'][i + 1], yaw[i + 1])
            if not (a and b):
                hasil['teleport_terlihat'].append({'kubus': nm, 't': float(t[i + 1]), 'sebelum_tersembunyi': a,
                                                   'sesudah_tersembunyi': b})
            # dilepas ke sabuk masuk: cari sampel pertama yang tidak tersembunyi lagi
            z_sabuk = KV.H_SABUK + MI.A / 2
            if abs(k['z'][i + 1] - z_sabuk) < 0.01:
                j = i + 1
                while j < len(t) and tersembunyi(k['x'][j], k['y'][j], k['z'][j], yaw[j]):
                    j += 1
                if j < len(t):
                    s = min(KV.sabuk().values(), key=lambda s: abs(s.pusat[1] - k['y'][j]))
                    m = {'kubus': nm, 't': float(t[j]), 'yaw_deg': float(math.degrees(yaw[j])),
                         'dy_mm': float(1e3 * (k['y'][j] - s.pusat[1])), 'x': float(k['x'][j])}
                    hasil['muncul_pertama'].append(m)
                    if abs(m['yaw_deg']) > 0.5 or abs(m['dy_mm']) > 1.0:
                        hasil['muncul_buruk'].append(m)
    hasil['lulus'] = not hasil['teleport_terlihat'] and not hasil['muncul_buruk'] and hasil['teleport'] > 0
    return hasil


def main():
    folder = Path(sys.argv[1])
    h = periksa(folder)
    (folder / 'periksa_portal.json').write_text(json.dumps(h, indent=1))
    print(json.dumps({k: (v if not isinstance(v, list) or len(v) < 6 else f'{len(v)} item') for k, v in h.items()},
                     indent=1))
    sys.exit(0 if h['lulus'] else 1)


if __name__ == '__main__':
    main()
