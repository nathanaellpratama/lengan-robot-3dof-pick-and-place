"""Hitung perkiraan jumlah segitiga dan jumlah visual sel kerja konveyor (FASE 1 malam, D1).

Sumber = SDF/URDF yang sama dengan yang dimuat Gazebo:
- world sel (`tata_letak.sdf_world` atas world tahap 3): lantai, garis bahaya, pagar, pedestal, lampu
- model konveyor (`konveyor.visual_konveyor`): sabuk, portal, stasiun
- satu kubus (`tata_letak.sdf_kubus`) x jumlah kubus aktif
- lengan + gripper (Xacro `lengan_pnp.urdf.xacro`, tampilan industri)

Tesselasi primitif Gazebo (gz-common MeshManager): kotak 12, bidang 2, silinder 32 segmen
(sisi 64 + tutup 64 = 128), bola 32 x 32 cincin (2048). Mesh STL: jumlah segitiga di berkas.

    LENGAN_SKALA=4 ros2 run lengan_pnp hitung_segitiga [--kubus 6] [--rinci]
"""
from __future__ import annotations

import argparse
import os
import re
import struct
import subprocess
import xml.etree.ElementTree as ET
from collections import Counter
from functools import lru_cache
from pathlib import Path

SEGITIGA_PRIMITIF = {'box': 12, 'plane': 2, 'cylinder': 128, 'sphere': 2048}


@lru_cache(maxsize=None)
def segitiga_stl(path: str) -> int:
    with open(path, 'rb') as f:
        kepala = f.read(84)
    return struct.unpack('<I', kepala[80:84])[0]


@lru_cache(maxsize=None)
def segitiga_obj(path: str) -> int:
    return Path(path).read_bytes().count(b'\nf ')


def path_mesh(uri: str) -> str:
    if uri.startswith('package://'):
        from ament_index_python.packages import get_package_share_directory
        pkg, rest = uri[len('package://'):].split('/', 1)
        return os.path.join(get_package_share_directory(pkg), rest)
    if uri.startswith('file://'):
        return uri[len('file://'):]
    return uri


def hitung_xml(teks: str) -> tuple[int, int, Counter]:
    """(segitiga, jumlah visual, rincian per awalan nama) dari teks yang berisi elemen <visual>."""
    teks = re.sub(r'<\?xml[^>]*\?>', '', teks)
    akar = ET.fromstring(f'<akar>{teks}</akar>')
    n_tri, n_vis, rinci = 0, 0, Counter()
    for v in akar.iter('visual'):
        g = v.find('geometry')
        if g is None:
            continue
        t = 0
        for jenis, n in SEGITIGA_PRIMITIF.items():
            if g.find(jenis) is not None:
                t = n
        m = g.find('mesh')
        if m is not None:
            uri = m.findtext('uri') or m.get('filename')
            p = path_mesh(uri.strip())
            t = segitiga_obj(p) if p.endswith('.obj') else segitiga_stl(p)
        n_tri += t
        n_vis += 1
        rinci[re.sub(r'[_0-9]+$', '', v.get('name') or 'tanpa_nama').split('_')[0]] += t
    return n_tri, n_vis, rinci


def sumber() -> dict[str, str]:
    from ament_index_python.packages import get_package_share_directory
    from lengan_kinematika import skala as SK
    from lengan_pnp import konveyor as KV
    from lengan_pnp import tata_letak as TL
    dasar = (Path(get_package_share_directory('lengan_gazebo')) / 'worlds' / 'lengan.sdf').read_text()
    gui = '<!-- GUI plugins --><plugin><camera_pose>0 0 0 0 0 0</camera_pose></plugin>'
    # penanda dalam komentar: sdf_world memilih skenario sel konveyor (model konveyor dihitung terpisah di bawah)
    world = TL.sdf_world(dasar, gui, TL.pose_kamera(*TL.POSE_KAMERA['depan_miring']),
                         '<!-- <model name="konveyor"> -->')
    xacro = os.path.join(get_package_share_directory('lengan_pnp'), 'urdf', 'lengan_pnp.urdf.xacro')
    urdf = subprocess.run(['xacro', xacro, f'skala:={SK.S:g}', 'gripper:=true', 'tampilan:=industri',
                           'controllers:=/x.yaml'], check=True, capture_output=True, text=True).stdout
    urdf = re.sub(r'<\?xml[^>]*\?>', '', urdf)
    return {'world': world, 'konveyor': KV.visual_konveyor(), 'kubus': TL.sdf_kubus(SK.massa(0.2)), 'lengan': urdf}


def hitung(kubus: int = 6) -> dict:
    out = {}
    for nama, teks in sumber().items():
        t, v, r = hitung_xml(teks)
        k = kubus if nama == 'kubus' else 1
        out[nama] = {'segitiga': t * k, 'visual': v * k, 'rinci': dict(r.most_common())}
    out['total'] = {'segitiga': sum(x['segitiga'] for x in out.values()),
                    'visual': sum(x['visual'] for x in out.values())}
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--kubus', type=int, default=6, help='jumlah kubus aktif (bawaan 6)')
    ap.add_argument('--rinci', action='store_true')
    a = ap.parse_args(argv)
    h = hitung(a.kubus)
    for nama, x in h.items():
        print(f'{nama:10s} segitiga {x["segitiga"]:8d}  visual {x["visual"]:6d}')
        if a.rinci and 'rinci' in x:
            for k, n in list(x['rinci'].items())[:12]:
                print(f'    {k:24s} {n:8d}')


if __name__ == '__main__':
    main()
