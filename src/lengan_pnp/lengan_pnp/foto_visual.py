"""Gambar diam sel kerja konveyor dari pose kamera bernama (cabang visual, langkah V0/V6).

Gazebo dijalankan tanpa jendela dengan kamera virtual (mode foto pnp.launch.py), lengan ditahan di
HOME, objek di sabuk masuk. Tidak ada trajektori yang dikirim; hasil tidak dipakai metrik.

    ros2 run lengan_pnp foto_visual --keluar docs/gambar/visual/sebelum
    ros2 run lengan_pnp foto_visual --keluar <folder> --pose depan_miring atas --kamera-gui
Pose memakai ukuran skala 1 (dikali s), format sama dengan argumen launch `kamera` (dari, ke).
"""
from __future__ import annotations

import argparse
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

# pose kamera bernama: (dari xyz, ke xyz), skala 1
POSE = {
    'depan_miring': ((0.95, -1.40, 0.92), (0.0, 0.08, 0.04)),
    'atas': ((0.0, -0.02, 2.15), (0.0, 0.0, 0.0)),
    'samping': ((1.75, -0.62, 0.50), (0.0, 0.05, 0.10)),
}
POSE_GUI = 'depan_miring'      # pose awal jendela Gazebo (launch konveyor/visual)


def teks_kamera(nama: str) -> str:
    dari, ke = POSE[nama]
    return ','.join(f'{x:g}' for x in (*dari, *ke))


def dunia_konveyor(folder: Path) -> Path:
    """Potongan world misi konveyor (objek di sabuk masuk + visual konveyor + plugin G2, tanpa run)."""
    from lengan_kinematika import skala as SK
    from lengan_kinematika import trajektori as T
    from lengan_pnp import gripper as GR
    from lengan_pnp import konveyor as KV
    from lengan_pnp import misi as MI

    class _Aman:
        aman = True

    T.validasi_lintasan = lambda *a, **k: _Aman()    # hanya untuk jadwal objek; tidak ada trajektori dikirim
    m = SK.massa(0.2)
    rk = KV.buat_rencana(4, m + GR.massa_total())
    d = KV.dunia(rk, m)
    d.kejadian = []                                  # tanpa gerak sabuk/lekat: pemandangan diam
    folder.mkdir(parents=True, exist_ok=True)
    f = folder / 'dunia.sdf'
    f.write_text(MI.sdf_g2(d, folder, 'foto'))
    return f


def foto(nama: str, keluar: Path, tambahan: Path, domain: int, tunggu_png: int = 6, batas_s: int = 240) -> Path:
    png = Path(tempfile.mkdtemp(prefix=f'foto_{nama}_'))
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), GZ_PARTITION=f'foto_{os.getpid()}_{time.time_ns()}')
    log = open(keluar / f'{nama}_launch.log', 'w')
    p = subprocess.Popen(['ros2', 'launch', 'lengan_pnp', 'pnp.launch.py', 'gui:=false', 'meja:=false',
                          'objek:=false', f'tambahan:={tambahan}', f'foto:={png}', f'kamera:={teks_kamera(nama)}'],
                         stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True)
    sub = subprocess.Popen(['gz', 'topic', '-e', '-t', '/world/lengan/model/kamera_foto/link/l/sensor/cam/image'],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, env=env, start_new_session=True)
    t0, hasil = time.time(), None
    try:
        while time.time() - t0 < batas_s:
            daftar = sorted(png.glob('*.png'), key=lambda x: x.stat().st_mtime)
            if len(daftar) >= tunggu_png:
                time.sleep(0.5)
                hasil = keluar / f'{nama}.png'
                shutil.copy(daftar[tunggu_png - 1], hasil)
                break
            time.sleep(1)
    finally:
        for q, sig in ((sub, signal.SIGKILL), (p, signal.SIGINT)):
            try:
                os.killpg(q.pid, sig)
            except ProcessLookupError:
                pass
        for _ in range(100):
            if p.poll() is not None:
                break
            time.sleep(0.1)
        try:
            os.killpg(p.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        log.close()
        shutil.rmtree(png, ignore_errors=True)
    if hasil is None:
        raise RuntimeError(f'foto {nama}: PNG tidak muncul dalam {batas_s} s (lihat {nama}_launch.log)')
    return hasil


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--keluar', required=True)
    ap.add_argument('--pose', nargs='*', default=list(POSE))
    ap.add_argument('--domain', type=int, default=80)
    a = ap.parse_args(argv)
    keluar = Path(a.keluar).resolve()
    keluar.mkdir(parents=True, exist_ok=True)
    kerja = Path(tempfile.mkdtemp(prefix='foto_visual_'))
    tambahan = dunia_konveyor(kerja)
    for nama in a.pose:
        print(nama, '->', foto(nama, kerja, tambahan, a.domain), flush=True)
        shutil.copy(kerja / f'{nama}.png', keluar / f'{nama}.png')
    print('folder kerja (log):', kerja)
    return 0


if __name__ == '__main__':
    sys.exit(main())
