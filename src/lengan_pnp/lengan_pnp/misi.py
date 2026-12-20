"""Tahap 7B/7C: misi pick and place dengan gripper G2 (plugin world terjadwal).

Satu run = referensi kuintik kita (sama dengan tahap 4-5, titik objek/tujuan bebas) + jadwal
kejadian gripper pada WAKTU SIMULASI. Jadwal, objek, dan plugin ditulis ke potongan SDF yang
disisipkan ke world tahap 7 saat launch (argumen `tambahan`), sehingga tidak ada perintah
lewat topik selama run: run dapat diulang bit demi bit.

Waktu: kontroler menghitung waktu = jumlah langkah x 1 ms sejak aktif; plugin memakai waktu
simulasi. Selisihnya tetap (OFFSET_T, diukur di 7B dan diperiksa ulang tiap run dari data).

    ros2 run lengan_pnp misi --uji U1 U2 U4 U5      # uji fungsi 7B
"""
from __future__ import annotations

import math
import os
import re
import signal
import subprocess
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml
from ament_index_python.packages import get_package_prefix

from lengan_eksperimen import jalankan as J
from lengan_eksperimen import skenario as S
from lengan_kinematika import skala as SK
from lengan_pnp import tata_letak as TL

_p = SK.panjang
A = TL.SISI_KUBUS
TINGGI_CENGKERAM = A / 2 + _p(0.010)     # titik cengkeram di atas pusat kubus (= tool0 di ambil)
T_LEKAT = 0.25                           # s setelah tiba di ambil/letak (rancangan, sebelum pilot)
# syarat lekat (rancangan tahap 7; jarak x s, sudut dan kecepatan sudut tetap)
TOL_JARAK = _p(1e-3)
TOL_QD = 0.01
TOL_GESER = _p(1e-3)
TOL_MIRING = math.radians(1.0)
OFFSET_T = 0.002                         # s, t_sim = t_kontroler + OFFSET_T (diukur di 7B: FK cocok 1.8e-6 m)
SENDI = 'joint1 joint2 joint3'


@dataclass
class Objek:
    nama: str
    massa: float
    x: float
    y: float
    yaw: float | None = None             # None = menghadap sumbu kolom
    z_dasar: float = 0.0                 # tinggi alas objek (lantai 0; sabuk konveyor H_SABUK)
    pose6: tuple | None = None           # (x, y, z, roll, pitch, yaw) lengkap, hanya E3 tahap 8

    def pose(self):
        yaw = TL.yaw_titik((self.x, self.y)) if self.yaw is None else self.yaw
        return (self.x, self.y, self.z_dasar + A / 2, yaw)


@dataclass
class Kejadian:
    jenis: str                           # lekat, lepas, gerak
    objek: str
    t: float                             # waktu simulasi
    t_akhir: float | None = None         # gerak
    vx: float = 0.0
    vy: float = 0.0
    x: float = 0.0                       # lekat: posisi horizontal harapan objek
    y: float = 0.0


@dataclass
class Dunia:
    objek: list[Objek] = field(default_factory=list)
    kejadian: list[Kejadian] = field(default_factory=list)
    visual: str = ''                     # model visual tambahan (meja, zona, konveyor)
    pose_setiap: int = 1                 # langkah per baris berkas pose
    tol: dict = field(default_factory=dict)   # ganti syarat lekat (jarak, qd, geser, miring); hanya E3


def _isi_model(sdf: str) -> str:
    """Ambil <model>...</model> dari dokumen SDF lengkap."""
    m = re.search(r'<model .*</model>', sdf, re.S)
    return m.group(0)


def model_kubus(o: Objek) -> str:
    if o.pose6 is None:
        x, y, z, yaw = o.pose()
        roll = pitch = 0
    else:
        x, y, z, roll, pitch, yaw = o.pose6
    isi = _isi_model(TL.sdf_kubus(o.massa, o.nama))
    isi = re.sub(r'\s*<plugin filename="gz-sim-pose-publisher-system".*?</plugin>', '', isi, flags=re.S)
    return isi.replace(f'<model name="{o.nama}">',
                       f'<model name="{o.nama}"><pose>{x!r} {y!r} {z!r} {roll!r} {pitch!r} {yaw!r}</pose>', 1)


def sdf_g2(d: Dunia, folder: Path, nama_run: str) -> str:
    """Potongan SDF: objek + plugin G2 dengan jadwal kejadian dan berkas keluaran."""
    so = Path(get_package_prefix('lengan_gripper')) / 'lib' / 'liblengan_gripper_g2.so'
    kj = []
    for k in d.kejadian:
        s = f'<kejadian><jenis>{k.jenis}</jenis><objek>{k.objek}</objek><t>{k.t!r}</t>'
        if k.jenis == 'gerak':
            s += f'<t_akhir>{k.t_akhir!r}</t_akhir><vx>{k.vx!r}</vx><vy>{k.vy!r}</vy>'
        if k.jenis == 'lekat':
            s += f'<x>{k.x!r}</x><y>{k.y!r}</y>'
        kj.append(s + '</kejadian>')
    tol = {'jarak': TOL_JARAK, 'qd': TOL_QD, 'geser': TOL_GESER, 'miring': TOL_MIRING, **d.tol}
    plugin = (f'<plugin filename="{so}" name="lengan_gripper::GripperTerjadwal">'
              f'<robot>lengan</robot><link>link3</link><titik_alat>{_p(0.15)!r} 0 0</titik_alat>'
              f'<sendi>{SENDI}</sendi><tinggi_cengkeram>{TINGGI_CENGKERAM!r}</tinggi_cengkeram>'
              f'<tol_jarak>{tol["jarak"]!r}</tol_jarak><tol_qd>{tol["qd"]!r}</tol_qd>'
              f'<tol_geser>{tol["geser"]!r}</tol_geser><tol_miring>{tol["miring"]!r}</tol_miring>'
              f'<pose_setiap>{d.pose_setiap}</pose_setiap>'
              f'<berkas_kejadian>{folder / (nama_run + "_kejadian.csv")}</berkas_kejadian>'
              f'<berkas_pose>{folder / (nama_run + "_pose.csv")}</berkas_pose>'
              + ''.join(f'<objek><nama>{o.nama}</nama></objek>' for o in d.objek)
              + ''.join(kj) + '</plugin>')
    return '\n'.join([model_kubus(o) for o in d.objek] + [d.visual, plugin])


def visual_meja(objek_xy, tujuan_xy) -> str:
    return _isi_model(TL.sdf_meja(objek_xy, tujuan_xy))


# ------------------------------------------------------------------ peluncur Gazebo
def kelas_gazebo(tambahan: Path, foto: str = '', gripper: str = 'true', kamera: str = '', panel_gui: bool = False,
                 partisi: str | None = None):
    """Pengganti jalankan.Gazebo: pnp.launch.py dengan potongan world G2 (objek ada sejak t = 0).
    panel_gui / partisi hanya dipakai mode panel (HMI): plugin GUI panel dimuat, GZ_PARTITION sama dengan runner
    (string kosong = tanpa GZ_PARTITION, seperti shell pengguna)."""

    class GazeboG2:
        def __init__(self, params_yaml, log, gui=False, beban=0.0):
            env = dict(os.environ, GZ_PARTITION=f'tahap7_{os.getpid()}_{time.time_ns()}')
            if partisi is not None:
                env.pop('GZ_PARTITION', None)
                if partisi:
                    env['GZ_PARTITION'] = partisi
            self.f = open(log, 'w')
            arg = ['gui:=' + str(gui).lower(), f'params_kontroler:={params_yaml}', f'massa_beban:={beban}',
                   f'gripper:={gripper}', 'meja:=false', 'objek:=false', f'tambahan:={tambahan}']
            if foto:
                arg.append(f'foto:={foto}')
            if kamera:
                arg.append(f'kamera:={kamera}')
            if panel_gui and gui:
                arg.append('panel:=true')
            self.p = subprocess.Popen(['ros2', 'launch', 'lengan_pnp', 'pnp.launch.py', *arg],
                                      stdout=self.f, stderr=subprocess.STDOUT, env=env,
                                      start_new_session=True)
            self.foto = None
            if foto:
                self.foto = subprocess.Popen(
                    ['gz', 'topic', '-e', '-t', '/world/lengan/model/kamera_foto/link/l/sensor/cam/image'],
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, env=env, start_new_session=True)

        def tutup(self):
            for p in (self.foto, self.p):
                if p is None:
                    continue
                try:
                    os.killpg(p.pid, signal.SIGINT if p is self.p else signal.SIGKILL)
                    for _ in range(100):
                        if p.poll() is not None:
                            break
                        time.sleep(0.1)
                    os.killpg(p.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
            self.f.close()

    return GazeboG2


def param_kontroler(kontroler: str) -> dict:
    """Parameter kontroler (sama dengan evaluasi tahap 5): pid_nominal, pid_tinggi, fuzzy."""
    from lengan_eksperimen import evaluasi as EV
    return {**J.gain_bawaan(), **(EV.gain_kontroler(kontroler) or {})}


def jalankan(rencana: S.Rencana, dunia: Dunia, kontroler: str, folder: Path, i: int = 1,
             foto: str = '', gripper: str = 'true', kamera: str = '', gui: bool = False):
    """Satu run Gazebo: world + G2, referensi `rencana`, log kontroler + kejadian + pose objek."""
    folder.mkdir(parents=True, exist_ok=True)
    nama_run = f'run{i}'
    for akhiran in ('_kejadian.csv', '_pose.csv'):
        (folder / (nama_run + akhiran)).unlink(missing_ok=True)
    ft = folder / f'{nama_run}_world.sdf'
    ft.write_text(sdf_g2(dunia, folder, nama_run))
    J.Gazebo = kelas_gazebo(ft, foto, gripper, kamera)
    data, cek = J.jalankan_satu(rencana, param_kontroler(kontroler), folder, i, gui, 0.0)
    return data, cek


def baca_pose(f: Path) -> tuple[list[str], np.ndarray]:
    """Berkas pose plugin; baris terakhir yang terpotong (Gazebo dimatikan saat menulis) diabaikan."""
    baris = f.read_text().split('\n')
    kepala = baris[0].strip().split(',')
    isi = [b for b in baris[1:] if b.count(',') == len(kepala) - 1 and not b.endswith(',')]
    return kepala, np.loadtxt(isi, delimiter=',', ndmin=2)


def baca_kejadian(f: Path) -> list[dict]:
    if not f.exists():
        return []
    baris = f.read_text().strip().splitlines()
    kunci = baris[0].split(',')
    out = []
    for b in baris[1:]:
        v = b.split(',')
        d = dict(zip(kunci, v))
        for k in ('t_jadwal', 't_sim', 'jarak', 'qd_maks', 'geser', 'miring'):
            d[k] = float(d[k])
        d['iterasi'], d['berhasil'] = int(d['iterasi']), d['berhasil'] == '1'
        out.append(d)
    return out


def yaml_dump(x, f: Path):
    f.write_text(yaml.safe_dump(J.ke_json(x), sort_keys=False, allow_unicode=True))
