"""Skala lengan dari satu sumber: lengan_description/config/skala.yaml (S2).

Skala dipilih dengan variabel lingkungan LENGAN_SKALA (bawaan 1 = tahap 1-6). Launch membaca
variabel yang sama dan meneruskannya ke argumen Xacro `skala`, jadi Python dan model Gazebo/RViz
selalu memakai skala yang sama selama variabel itu tidak diubah di tengah jalan.

Hukum skala (analisis dimensi, docs/kajian_skala.md): panjang x s, massa x s^3, inersia x s^5,
redaman x s^4.5, torsi x s^4, waktu x s^0.5. Batas effort/kecepatan per skala adalah keputusan
desain (bagian `batas` di YAML).
"""
from __future__ import annotations

import os
from functools import lru_cache
from pathlib import Path

import yaml


def _berkas_yaml() -> Path:
    lokal = Path(__file__).resolve().parents[2] / 'lengan_description' / 'config' / 'skala.yaml'
    if lokal.exists():
        return lokal
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('lengan_description')) / 'config' / 'skala.yaml'


@lru_cache(maxsize=1)
def cfg() -> dict:
    return yaml.safe_load(_berkas_yaml().read_text())


S = float(os.environ.get('LENGAN_SKALA', '1'))
if not S > 0:
    raise ValueError(f'LENGAN_SKALA harus > 0, bukan {S}')
LABEL = f'{S:g}'


def faktor(jenis: str) -> float:
    """Faktor skala untuk satu jenis besaran (panjang, massa, inersia, redaman, torsi, waktu)."""
    return S ** cfg()['pangkat'][jenis]


def nilai(nama: str):
    """Parameter `dasar` pada skala S (daftar diskalakan per elemen)."""
    v, f = cfg()['dasar'][nama], faktor(cfg()['jenis'][nama])
    return [x * f for x in v] if isinstance(v, list) else v * f


def panjang(x):
    return x * faktor('panjang')


def massa(x):
    return x * faktor('massa')


def torsi(x):
    return x * faktor('torsi')


def batas() -> dict:
    """Batas effort/kecepatan skala ini. Skala yang belum punya entri memberi NaN (hanya untuk
    skrip yang MENURUNKAN batas itu, batas_skala); Xacro/launch gagal untuk skala seperti itu."""
    b = cfg()['batas']
    if LABEL not in b:
        return {'effort': float('nan'), 'kecepatan': float('nan')}
    return b[LABEL]


EFFORT_MAKS = float(batas()['effort'])
KECEPATAN_MAKS = float(batas()['kecepatan'])


def akar_ws() -> Path:
    """Akar workspace: folder yang memuat src/lengan_kinematika, dicari dari letak modul ini
    (src/, build/, atau install/), jadi nama dan letak workspace bebas. LENGAN_WS menimpanya."""
    if os.environ.get('LENGAN_WS'):
        return Path(os.environ['LENGAN_WS']).expanduser()
    sini = Path(__file__)
    for induk in (*sini.absolute().parents, *sini.resolve().parents):
        if (induk / 'src' / 'lengan_kinematika' / 'package.xml').exists():
            return induk
    return Path.cwd()


def akar_docs() -> Path:
    """Folder keluaran tabel dan grafik (docs/ di akar workspace, tidak dilacak git)."""
    d = akar_ws() / 'docs'
    d.mkdir(parents=True, exist_ok=True)
    return d


def akar_hasil() -> Path:
    """Folder hasil: hasil/ (skala 1) atau hasil/skala<s>/; LENGAN_HASIL menimpa keduanya."""
    if os.environ.get('LENGAN_HASIL'):
        return Path(os.environ['LENGAN_HASIL'])
    dasar = akar_ws() / 'hasil'
    return dasar if S == 1.0 else dasar / f'skala{LABEL}'


def path_kontroler() -> Path:
    """Path berkas parameter kontroler skala ini (sumber di src bila ada, kalau tidak share)."""
    lokal = Path(__file__).resolve().parents[2] / 'lengan_kontroler' / 'config' / berkas_kontroler()
    if lokal.exists():
        return lokal
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('lengan_kontroler')) / 'config' / berkas_kontroler()


def awalan_docs():
    """Awalan nama berkas yang ditulis ke docs/: '' (skala 1), 'skala<s>_' (skala lain), atau
    None bila LENGAN_HASIL diset (run regresi/percobaan: docs tidak ditimpa)."""
    if os.environ.get('LENGAN_HASIL'):
        return None
    return '' if S == 1.0 else f'skala{LABEL}_'


def berkas_kontroler() -> str:
    """Nama berkas parameter kontroler di lengan_kontroler/config untuk skala ini."""
    return 'kontroler.yaml' if S == 1.0 else f'kontroler_s{LABEL}.yaml'


def berkas_batas_moveit() -> str:
    return 'joint_limits.yaml' if S == 1.0 else f'joint_limits_s{LABEL}.yaml'
