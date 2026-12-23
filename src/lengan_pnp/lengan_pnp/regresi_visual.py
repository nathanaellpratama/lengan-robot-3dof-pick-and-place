"""Regresi cabang `visual`: tampilan boleh berubah, fisika tidak.

Dua pemeriksaan (langkah V0, dijalankan lagi setelah setiap langkah visual):

1. **Sidik fisika model** (cepat, tanpa Gazebo): Xacro lengan (skala 1 dan 4, gripper false/true,
   dengan/tanpa beban) diubah ke URDF dan ke SDF (`gz sdf -p`), lalu semua collision, inertial,
   joint (origin, axis, limit, dynamics), link, plugin, dan ros2_control diekstrak. Hal yang sama
   untuk world: fisika world dasar, world tahap 7 hasil `tata_letak.sdf_world`, potongan SDF misi E1
   (objek, meja, plugin G2) dan dunia konveyor. Elemen <visual>, <material>, <light>, <gui>,
   <scene> diabaikan. Hasilnya harus SAMA dengan baseline JSON (test/data/baseline_visual_model.json).

2. **Run Gazebo** (lambat): 3 run E1 headless, pasangan p01, 12.8 kg x s^3/64, satu per kontroler.
   Log kontroler (tanpa kolom waktu dinding), pose objek, dan kejadian gripper harus identik bit demi
   bit dengan run baseline yang direkam di master. Opsi --konveyor menjalankan uji konveyor 7D
   (10 siklus x 3 kontroler x 2 massa = 60 siklus) dan membandingkannya dengan arsip 7D.

    ros2 run lengan_pnp regresi_visual --model-baseline      # sekali, di master
    ros2 run lengan_pnp regresi_visual --model               # banding sidik fisika
    ros2 run lengan_pnp regresi_visual --run-baseline        # sekali, di master (hasil/skala4/visual/baseline)
    ros2 run lengan_pnp regresi_visual --run --label V1      # banding 3 run E1 dengan baseline
    ros2 run lengan_pnp regresi_visual --konveyor --label V0 # uji konveyor 60 siklus + banding arsip 7D
Semua run memakai LENGAN_SKALA=4.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory

DATA = Path(__file__).resolve().parents[1] / 'test' / 'data'
BASELINE_MODEL = DATA / 'baseline_visual_model.json'
BASELINE_RUN = DATA / 'baseline_visual_run.json'
KONTROLER = ('pid_nominal', 'pid_tinggi', 'fuzzy')
DOMAIN = {'pid_nominal': 71, 'pid_tinggi': 72, 'fuzzy': 73}
TAG_TAMPILAN = {'visual', 'material', 'light', 'gui', 'scene', 'plugin_gui'}


# ------------------------------------------------------------------ sidik fisika
def _rapi(e: ET.Element) -> dict:
    """Elemen XML -> dict (atribut, teks, anak) tanpa elemen tampilan; angka dinormalisasi."""
    out = {'tag': e.tag, 'attr': dict(sorted(e.attrib.items()))}
    teks = (e.text or '').strip()
    if teks:
        out['teks'] = ' '.join(teks.split())
    anak = [_rapi(c) for c in e if c.tag not in TAG_TAMPILAN]
    if anak:
        out['anak'] = anak
    return out


def xacro(berkas: str, **arg) -> str:
    cmd = ['xacro', berkas] + [f'{k}:={v}' for k, v in arg.items()]
    return subprocess.run(cmd, check=True, capture_output=True, text=True, timeout=120).stdout


def sidik_urdf(teks: str) -> dict:
    r = ET.fromstring(teks)
    out = {'link': {}, 'joint': {}, 'lain': []}
    for c in r:
        if c.tag == 'link':
            out['link'][c.get('name')] = [_rapi(x) for x in c if x.tag in ('inertial', 'collision')]
        elif c.tag == 'joint':
            out['joint'][c.get('name')] = _rapi(c)
        elif c.tag == 'gazebo':
            # blok <gazebo reference=...> yang hanya berisi <visual> adalah tampilan; sisanya fisika/plugin
            isi = [_rapi(x) for x in c if x.tag not in TAG_TAMPILAN]
            if isi:
                out['lain'].append({'gazebo': c.get('reference', ''), 'isi': isi})
        elif c.tag not in TAG_TAMPILAN:
            out['lain'].append(_rapi(c))
    return out


def sidik_sdf(teks: str) -> dict:
    """SDF (model atau world): semua elemen kecuali tampilan, per model dan link."""
    r = ET.fromstring(teks)
    return _rapi(r)


def urdf_ke_sdf(urdf: str) -> str:
    with tempfile.TemporaryDirectory() as d:
        f = Path(d) / 'm.urdf'
        f.write_text(urdf)
        return subprocess.run(['gz', 'sdf', '-p', str(f)], check=True, capture_output=True, text=True,
                              timeout=120).stdout


def _ganti_path(teks: str) -> str:
    """Path folder run dan instalasi diganti placeholder (berbeda antar-mesin, bukan fisika)."""
    teks = re.sub(r'/[^<>\s"]*/(run1_(?:kejadian|pose)\.csv)', r'FOLDER/\1', teks)
    return teks.replace(get_package_prefix('lengan_gripper'), 'PREFIX')


def _sidik_potongan(teks: str) -> dict:
    return sidik_sdf('<sdf version="1.9"><world name="w">' + _ganti_path(teks) + '</world></sdf>')


def sidik_dunia(skala: str) -> dict:
    """World dan potongan SDF yang dipakai run (dihitung di subproses dengan LENGAN_SKALA=skala)."""
    kode = (
        'import json,sys\n'
        'from lengan_pnp import regresi_visual as R\n'
        'print(json.dumps(R._sidik_dunia_di_sini()))\n')
    env = dict(os.environ, LENGAN_SKALA=skala)
    keluar = subprocess.run([sys.executable, '-c', kode], check=True, capture_output=True, text=True,
                            env=env, timeout=300).stdout
    return json.loads(keluar.strip().splitlines()[-1])


def _gui_config() -> str:
    return open(os.path.join(get_package_prefix('gz_sim_vendor'), 'opt', 'gz_sim_vendor', 'share', 'gz',
                             'gz-sim8', 'gui', 'gui.config')).read()


class _ValidasiDilewati:
    """Pengganti validasi_lintasan saat membuat sidik: yang dibandingkan hanya teks SDF, dan validasi
    lintasan konveyor 1 ms memakan beberapa menit. Run Gazebo tetap memakai validasi penuh."""
    aman = True

    def __str__(self):
        return 'dilewati (sidik SDF)'


def _sidik_dunia_di_sini() -> dict:
    from lengan_kinematika import trajektori as T
    T.validasi_lintasan = lambda *a, **k: _ValidasiDilewati()
    from lengan_kinematika import skala as SK
    from lengan_pnp import konveyor as KV
    from lengan_pnp import misi as MI
    from lengan_pnp import tahap8 as T8
    from lengan_pnp import tata_letak as TL
    dasar = open(os.path.join(get_package_share_directory('lengan_gazebo'), 'worlds', 'lengan.sdf')).read()
    out = {'world_dasar': sidik_sdf(dasar),
           'world_tahap7': sidik_sdf(TL.sdf_world(dasar, _gui_config(), TL.pose_kamera())),
           'kubus': sidik_sdf(TL.sdf_kubus(SK.massa(0.2))),
           'meja': sidik_sdf(TL.sdf_meja())}
    pas = ['utama'] + (['p01'] if SK.S == 4 else [])    # pasangan acak hanya ada pada skala 4
    for p in pas:
        _, d = T8.rencana_dunia(T8.Tugas('E1_acak', p, 'fuzzy', SK.massa(0.2)))
        out[f'misi_e1_{p}'] = _sidik_potongan(MI.sdf_g2(d, Path('/x'), 'run1'))
    rk = KV.buat_rencana(10, SK.massa(0.2) + KV.GR.massa_total())
    out['misi_konveyor'] = _sidik_potongan(MI.sdf_g2(KV.dunia(rk, SK.massa(0.2)), Path('/x'), 'run1'))
    return out


def sidik_model() -> dict:
    share = get_package_share_directory('lengan_pnp')
    xf = os.path.join(share, 'urdf', 'lengan_pnp.urdf.xacro')
    out = {}
    for s in ('1', '4'):
        m_beban = {'1': 0.2, '4': 12.8}[s]
        for g in ('false', 'true'):
            for b in (0.0, m_beban):
                kunci = f'skala{s}_gripper_{g}_beban_{b:g}'
                u = xacro(xf, skala=s, gripper=g, massa_beban=b, controllers='CONTROLLERS',
                          q1_awal=0.0, q2_awal=0.5, q3_awal=-1.0)
                out[kunci] = {'urdf': sidik_urdf(u), 'sdf': sidik_sdf(urdf_ke_sdf(u))}
        # model tampilan RViz (lengan_description) dipakai MoveIt/RViz; collision dan joint ikut dicek
        ud = xacro(os.path.join(get_package_share_directory('lengan_description'), 'urdf', 'lengan.urdf.xacro'),
                   skala=s)
        out[f'skala{s}_description'] = {'urdf': sidik_urdf(ud)}
        out[f'skala{s}_dunia'] = sidik_dunia(s)
    return out


def beda(a, b, jalur='') -> list[str]:
    """Daftar jalur yang berbeda (paling banyak 20)."""
    if type(a) is not type(b):
        return [f'{jalur}: tipe {type(a).__name__} vs {type(b).__name__}']
    if isinstance(a, dict):
        out = []
        for k in sorted(set(a) | set(b)):
            if k not in a or k not in b:
                out.append(f'{jalur}/{k}: hanya di {"baru" if k in a else "baseline"}')
            else:
                out += beda(a[k], b[k], f'{jalur}/{k}')
        return out[:20]
    if isinstance(a, list):
        if len(a) != len(b):
            return [f'{jalur}: panjang {len(a)} vs {len(b)}']
        out = []
        for i, (x, y) in enumerate(zip(a, b)):
            out += beda(x, y, f'{jalur}[{i}]')
        return out[:20]
    return [] if a == b else [f'{jalur}: {a!r} vs {b!r}']


# ------------------------------------------------------------------ run Gazebo
def akar() -> Path:
    from lengan_kinematika import skala as SK
    return SK.akar_hasil() / 'visual'


def jalankan_e1(kontroler: str, folder: Path):
    """Satu run E1 (pasangan p01, 12.8 kg pada s = 4), alur sama dengan tahap8.jalankan_satu."""
    from lengan_eksperimen import jalankan as J
    from lengan_kinematika import skala as SK
    from lengan_pnp import misi as MI
    from lengan_pnp import tahap8 as T8
    t = T8.Tugas('E1_acak', 'p01', kontroler, SK.massa(0.2))
    r, d = T8.rencana_dunia(t)
    folder.mkdir(parents=True, exist_ok=True)
    ft = folder / 'run1_world.sdf'
    ft.write_text(MI.sdf_g2(d, folder, 'run1'))
    J.Gazebo = MI.kelas_gazebo(ft)
    J.jalankan_satu(r, T8.param(t), folder, 1)


def jalankan_konveyor(kontroler: str, massa: float, folder: Path, n: int = 10):
    """Satu run konveyor 7D (sama dengan `konveyor --jalankan`, folder lain)."""
    from lengan_pnp import gripper as GR
    from lengan_pnp import konveyor as KV
    from lengan_pnp import misi as MI
    from lengan_kinematika import skala as SK
    rk = KV.buat_rencana(n, max(SK.massa(0.1), SK.massa(0.2)) + GR.massa_total())
    d = KV.dunia(rk, massa)
    d.pose_setiap = 5
    MI.jalankan(rk.rencana, d, kontroler, folder, 1)
    h = KV.analisis(folder, rk, massa)
    from lengan_eksperimen import jalankan as J
    (folder / 'analisis.json').write_text(json.dumps(J.ke_json(h), indent=1))


def jalankan_tampilan(mode: str, folder: Path, n: int = 2):
    """Run konveyor pendek (fuzzy, 12.8 kg x s^3/64) yang MERENDER: mode 'gui' (jendela Gazebo) atau
    'foto' (kamera virtual di server). Hanya untuk mengukur RTF; tidak dipakai metrik."""
    from lengan_kinematika import skala as SK
    from lengan_pnp import gripper as GR
    from lengan_pnp import konveyor as KV
    from lengan_pnp import misi as MI
    if os.path.exists('/dev/dxg'):                       # hanya WSL; Linux biasa memakai driver bawaannya
        os.environ.setdefault('GALLIUM_DRIVER', 'd3d12')
    m = SK.massa(0.2)
    rk = KV.buat_rencana(n, m + GR.massa_total())
    d = KV.dunia(rk, m)
    d.pose_setiap = 5
    folder.mkdir(parents=True, exist_ok=True)
    if mode == 'gui':
        MI.jalankan(rk.rencana, d, 'fuzzy', folder, 1, kamera=KV.KAMERA, gui=True)
    else:
        (folder / 'png').mkdir(exist_ok=True)
        MI.jalankan(rk.rencana, d, 'fuzzy', folder, 1, foto=str(folder / 'png'), kamera=KV.KAMERA)


def banding_run(baru: Path, acuan: Path) -> dict:
    from lengan_pnp import analisis_tahap8 as A
    from lengan_pnp import regresi_7a as R7
    if not (baru / 'run1.csv').exists() or not (acuan / 'run1.csv').exists():
        return {'identik': False, 'alasan': 'run1.csv tidak ada'}
    c = R7.banding_csv(baru / 'run1.csv', acuan / 'run1.csv')
    pose = A.pose_sama(baru / 'run1_pose.csv', acuan / 'run1_pose.csv')
    kej = (baru / 'run1_kejadian.csv').read_bytes() == (acuan / 'run1_kejadian.csv').read_bytes()
    return {'identik': bool(c.get('identik')) and pose and kej, 'log_kontroler': c, 'pose_objek': pose,
            'kejadian': kej}


def rtf(folder: Path) -> float:
    from lengan_eksperimen import metrik as M
    import numpy as np
    d = np.loadtxt(folder / 'run1.csv', delimiter=',', skiprows=1)
    t, tw = d[:, M.KOLOM.index('t')], d[:, M.KOLOM.index('t_dinding')]
    return float((t[-1] - t[0]) / (tw[-1] - tw[0]))


def _paralel(tugas: list[tuple[list[str], int]], batas_s: int) -> list[int]:
    """Jalankan subproses (argumen, domain) serentak, masing-masing dengan batas waktu."""
    ps = []
    for arg, dom in tugas:
        env = dict(os.environ, ROS_DOMAIN_ID=str(dom))
        ps.append(subprocess.Popen(['timeout', '-k', '20', str(batas_s), sys.executable, '-m',
                                    'lengan_pnp.regresi_visual', *arg], env=env))
    return [p.wait() for p in ps]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--model-baseline', action='store_true')
    ap.add_argument('--model', action='store_true')
    ap.add_argument('--run-baseline', action='store_true')
    ap.add_argument('--run', action='store_true')
    ap.add_argument('--konveyor', action='store_true')
    ap.add_argument('--rtf-tampilan', action='store_true', help='RTF run konveyor pendek dengan GUI dan kamera')
    ap.add_argument('--label', default='banding')
    ap.add_argument('--satu', nargs=2, metavar=('KONTROLER', 'FOLDER'), help='internal: satu run E1')
    ap.add_argument('--satu-tampilan', nargs=2, metavar=('MODE', 'FOLDER'), help='internal')
    ap.add_argument('--satu-konveyor', nargs=3, metavar=('KONTROLER', 'MASSA', 'FOLDER'), help='internal')
    ap.add_argument('--konveyor-kecil', action='store_true',
                    help='mode produksi: satu run konveyor lama n = 2 (fuzzy, 12.8 kg) vs baseline konveyor_kecil')
    ap.add_argument('--konveyor-kecil-baseline', action='store_true', help='rekam baseline --konveyor-kecil')
    ap.add_argument('--satu-konveyor-n', type=int, default=10, help='internal')
    a = ap.parse_args(argv)
    rc = 0
    if a.satu:
        jalankan_e1(a.satu[0], Path(a.satu[1]))
        return 0
    if a.satu_tampilan:
        jalankan_tampilan(a.satu_tampilan[0], Path(a.satu_tampilan[1]))
        return 0
    if a.rtf_tampilan:
        out = {}
        for mode in ('gui', 'foto'):          # berurutan: run serentak akan saling memperlambat
            f = akar() / a.label / 'rtf' / mode
            kode = _paralel([(['--satu-tampilan', mode, str(f)], 79)], 600)[0]
            out[mode] = {'kode_keluar': kode, 'rtf': rtf(f) if (f / 'run1.csv').exists() else None,
                         'png': len(list((f / 'png').glob('*.png'))) if mode == 'foto' else None}
        (akar() / a.label / 'rtf_tampilan.json').write_text(json.dumps(out, indent=1))
        print('RTF tampilan:', json.dumps(out))
    if a.satu_konveyor:
        jalankan_konveyor(a.satu_konveyor[0], float(a.satu_konveyor[1]), Path(a.satu_konveyor[2]),
                          a.satu_konveyor_n)
        return 0
    if a.konveyor_kecil or a.konveyor_kecil_baseline:
        # FASE 2 (produksi): uji mode konveyor lama dengan n kecil setelah setiap langkah
        from lengan_kinematika import skala as SK
        label = 'konveyor_kecil_baseline' if a.konveyor_kecil_baseline else a.label
        f = akar() / label / 'konveyor_kecil'
        m = SK.massa(0.2)
        kode = _paralel([(['--satu-konveyor', 'fuzzy', repr(m), str(f), '--satu-konveyor-n', '2'], 78)], 1200)[0]
        h = json.loads((f / 'analisis.json').read_text()) if (f / 'analisis.json').exists() else {}
        out = {'kode_keluar': kode, 'n_berhasil': h.get('n_berhasil'), 'berhasil_semua': h.get('berhasil_semua')}
        if a.konveyor_kecil:
            out['banding_baseline'] = banding_run(f, akar() / 'konveyor_kecil_baseline' / 'konveyor_kecil')
            out['identik'] = out['banding_baseline']['identik']
            rc |= not out['identik']
        (akar() / label / 'konveyor_kecil.json').write_text(json.dumps(out, indent=1))
        print('konveyor kecil:', json.dumps({k: v for k, v in out.items() if k != 'banding_baseline'}))
    if a.model_baseline or a.model:
        t0 = time.time()
        s = sidik_model()
        if a.model_baseline:
            DATA.mkdir(parents=True, exist_ok=True)
            BASELINE_MODEL.write_text(json.dumps(s, indent=0, sort_keys=True))
            print(f'baseline sidik fisika ditulis: {BASELINE_MODEL} ({len(s)} konfigurasi, {time.time() - t0:.0f} s)')
        else:
            d = beda(s, json.loads(BASELINE_MODEL.read_text()))
            print('sidik fisika:', 'IDENTIK' if not d else 'BERBEDA', f'({time.time() - t0:.0f} s)')
            for x in d:
                print('  ', x)
            rc |= bool(d)
    if a.run_baseline or a.run:
        label = 'baseline' if a.run_baseline else a.label
        f = {k: akar() / label / 'e1_p01_12.8' / k for k in KONTROLER}
        kode = _paralel([(['--satu', k, str(f[k])], DOMAIN[k]) for k in KONTROLER], 420)
        hasil = {'label': label, 'kode_keluar': dict(zip(KONTROLER, kode)), 'rtf': {}, 'banding': {}}
        for k in KONTROLER:
            if (f[k] / 'run1.csv').exists():
                hasil['rtf'][k] = rtf(f[k])
            if a.run:
                hasil['banding'][k] = banding_run(f[k], akar() / 'baseline' / 'e1_p01_12.8' / k)
            else:
                from lengan_pnp import tahap7 as T7
                from lengan_kinematika import skala as SK
                arsip = T7.folder_run('evaluasi', next(p for p in T7.muat_pasangan('evaluasi') if p.nama == 'p01'),
                                      k, SK.massa(0.2))
                hasil['banding'][k] = banding_run(f[k], arsip)     # baseline vs arsip tahap 7
        ok = all(v['identik'] for v in hasil['banding'].values()) and not any(kode)
        hasil['identik'] = ok
        (akar() / label / 'e1_hasil.json').write_text(json.dumps(hasil, indent=1, default=str))
        if a.run_baseline:
            BASELINE_RUN.write_text(json.dumps({'run': {k: {'rtf': hasil['rtf'].get(k),
                                                            'sha256_run1_csv_tanpa_waktu_dinding': _hash(f[k])}
                                                        for k in KONTROLER},
                                                'sama_dengan_arsip_tahap7': ok}, indent=1))
        print(json.dumps({k: {'identik': v['identik'], 'rtf': hasil['rtf'].get(k)} for k, v in hasil['banding'].items()}))
        print('run E1:', 'IDENTIK' if ok else 'BERBEDA')
        rc |= not ok
    if a.konveyor:
        from lengan_kinematika import skala as SK
        from lengan_pnp import tahap7 as T7  # noqa: F401  (memastikan paket lengkap)
        akar7d = SK.akar_hasil() / 'tahap7' / '7D'
        kasus = [(k, m) for m in (SK.massa(0.1), SK.massa(0.2)) for k in KONTROLER]
        f = {(k, m): akar() / a.label / 'konveyor' / k / f'massa_{m:g}' for k, m in kasus}
        kode = []
        for i in range(0, len(kasus), 3):
            kode += _paralel([(['--satu-konveyor', k, str(m), str(f[k, m])], 74 + j)
                              for j, (k, m) in enumerate(kasus[i:i + 3])], 1500)
        hasil = {'label': a.label, 'kode_keluar': kode, 'kasus': {}}
        n_ok = n_total = 0
        for k, m in kasus:
            x = {}
            fa = f[k, m] / 'analisis.json'
            if fa.exists():
                h = json.loads(fa.read_text())
                x = {'berhasil': h['n_berhasil'], 'n': h['n'], 'K6': h['K6'], 'rtf': rtf(f[k, m])}
                n_ok += h['n_berhasil']
                n_total += h['n']
            x['banding_arsip_7D'] = banding_run(f[k, m], akar7d / k / f'massa_{m:g}')
            hasil['kasus'][f'{k}/{m:g}'] = x
        hasil['siklus_berhasil'] = f'{n_ok}/{n_total}'
        hasil['identik_arsip'] = all(v['banding_arsip_7D']['identik'] for v in hasil['kasus'].values())
        (akar() / a.label / 'konveyor_hasil.json').write_text(json.dumps(hasil, indent=1, default=str))
        print(json.dumps({k: {kk: vv for kk, vv in v.items() if kk != 'banding_arsip_7D'} | {
            'identik_arsip': v['banding_arsip_7D']['identik']} for k, v in hasil['kasus'].items()}, indent=1))
        print('konveyor:', hasil['siklus_berhasil'], 'siklus;', 'IDENTIK dengan arsip 7D' if hasil['identik_arsip']
              else 'BERBEDA dari arsip 7D')
        rc |= not (hasil['identik_arsip'] and n_ok == n_total == 60)
    return int(rc)


def _hash(folder: Path) -> str:
    """SHA-256 dari run1.csv tanpa kolom waktu dinding (t_dinding, t_ros)."""
    import hashlib
    from lengan_pnp import regresi_7a as R7
    baris = (folder / 'run1.csv').read_text().splitlines()
    kepala = baris[0].split(',')
    buang = {kepala.index(k) for k in R7.KOLOM_WAKTU_DINDING if k in kepala}
    h = hashlib.sha256()
    for b in baris:
        h.update((','.join(v for i, v in enumerate(b.split(',')) if i not in buang) + '\n').encode())
    return h.hexdigest()


if __name__ == '__main__':
    sys.exit(main())
