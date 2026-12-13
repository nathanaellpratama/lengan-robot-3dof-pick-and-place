"""Jalankan skenario uji berulang di Gazebo, simpan CSV (referensi, aktual, torsi), hitung metrik.

    ros2 run lengan_eksperimen jalankan --ulang 3                       # semua skenario
    ros2 run lengan_eksperimen jalankan --skenario step pnp_kuintik --ulang 5
    ros2 run lengan_eksperimen jalankan --gain gain_coba.yaml --label coba   # tuning
    ros2 run lengan_eksperimen jalankan --beban 0.2 --keluaran ~/ros2_ws/hasil/tahap5 --label pid_m0.2

Setiap run memakai Gazebo BARU (tanpa GUI), sehingga semua run mulai dari keadaan yang sama.
Hasil: ~/ros2_ws/hasil/tahap4/<label>/<skenario>/run<i>.csv, metrik.json, ringkasan.md.
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import yaml

from lengan_kinematika import skala as SK

from lengan_kinematika import trajektori as T

from . import metrik as M
from . import skenario as S

NAMA_KONTROLER = 'kontroler_sendi'
SENDI = ['joint1', 'joint2', 'joint3']


# ------------------------------------------------------------------ Gazebo per run
class Gazebo:
    """Satu proses `ros2 launch lengan_kontroler kontrol.launch.py` dalam process group sendiri,
    dengan GZ_PARTITION unik (transport Gazebo tidak dipisahkan oleh ROS_DOMAIN_ID)."""

    def __init__(self, params_yaml: Path, log: Path, gui: bool = False, beban: float = 0.0):
        env = dict(os.environ, GZ_PARTITION=f'eksperimen_{os.getpid()}_{time.time_ns()}')
        self.f = open(log, 'w')
        self.p = subprocess.Popen(
            ['ros2', 'launch', 'lengan_kontroler', 'kontrol.launch.py', f'gui:={str(gui).lower()}',
             f'params_kontroler:={params_yaml}', f'massa_beban:={beban}'],
            stdout=self.f, stderr=subprocess.STDOUT, env=env, start_new_session=True)

    def tutup(self):
        try:
            os.killpg(self.p.pid, signal.SIGINT)
            for _ in range(100):
                if self.p.poll() is not None:
                    break
                time.sleep(0.1)
            os.killpg(self.p.pid, signal.SIGKILL)   # sisa proses anak (gz sim) bila ada
        except ProcessLookupError:
            pass
        self.f.close()


# ------------------------------------------------------------------ node perekam
class Perekam:
    def __init__(self):
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from std_msgs.msg import Float64MultiArray
        from trajectory_msgs.msg import JointTrajectory
        self.rclpy = rclpy
        rclpy.init()
        self.node = Node('perekam_eksperimen')
        self.baris = []
        qos = QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE)
        self.node.create_subscription(Float64MultiArray, f'/{NAMA_KONTROLER}/log', self._cb, qos)
        self.pub = self.node.create_publisher(JointTrajectory, f'/{NAMA_KONTROLER}/trajektori',
                                              QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))

    def _cb(self, m):
        self.baris.extend(np.reshape(m.data, (-1, len(M.KOLOM))))

    def spin_sampai(self, syarat, batas_s):
        t0 = time.time()
        while not syarat():
            if time.time() - t0 > batas_s:
                return False
            self.rclpy.spin_once(self.node, timeout_sec=0.05)
        return True

    def kirim(self, traj: T.Trajektori, t_mulai: float):
        from builtin_interfaces.msg import Duration, Time
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        msg = JointTrajectory()
        msg.header.stamp = Time(sec=int(t_mulai), nanosec=int(round((t_mulai % 1) * 1e9)))
        msg.joint_names = SENDI
        for p in traj.titik:
            pt = JointTrajectoryPoint()
            pt.positions = [float(x) for x in p.q]
            pt.velocities = [float(x) for x in p.qd]
            if traj.profil == 'kuintik':
                pt.accelerations = [float(x) for x in p.qdd]
            sec = int(np.floor(p.t))
            pt.time_from_start = Duration(sec=sec, nanosec=int(round((p.t - sec) * 1e9)))
            msg.points.append(pt)
        self.pub.publish(msg)

    def tutup(self):
        self.node.destroy_node()
        self.rclpy.try_shutdown()


# ------------------------------------------------------------------ satu run
def gain_bawaan() -> dict:
    from ament_index_python.packages import get_package_share_directory
    f = Path(get_package_share_directory('lengan_kontroler')) / 'config' / SK.berkas_kontroler()
    p = yaml.safe_load(f.read_text())[NAMA_KONTROLER]['ros__parameters']
    return {k: p[k] for k in ('kp', 'ki', 'kd', 'kompensasi_gravitasi', 'penentu_gain')}


def jalankan_satu(rencana: S.Rencana, param: dict, folder: Path, i: int, gui=False, beban=0.0):
    folder.mkdir(parents=True, exist_ok=True)
    fp = folder / 'param_kontroler.yaml'
    fp.write_text(yaml.safe_dump({NAMA_KONTROLER: {'ros__parameters': param}}))
    # node perekam baru di setiap run: node yang hidup sepanjang suite berhenti menerima log
    # setelah beberapa kali Gazebo/controller_manager dibuat ulang (discovery DDS)
    rek = Perekam()
    gz = Gazebo(fp, folder / f'run{i}_launch.log', gui, beban)
    try:
        if not rek.spin_sampai(lambda: len(rek.baris) > 0, 120):
            raise RuntimeError('kontroler tidak aktif dalam 120 s (lihat log launch)')
        t_kirim = rek.baris[-1][0]
        if rencana.traj is not None:
            if not rek.spin_sampai(lambda: rek.pub.get_subscription_count() > 0, 20):
                raise RuntimeError('subscriber trajektori kontroler tidak ditemukan')
            t_kirim = rek.baris[-1][0]
            rek.kirim(rencana.traj, S.T_MULAI)
        ok = rek.spin_sampai(lambda: rek.baris and rek.baris[-1][0] >= rencana.t_akhir - 1e-9,
                             rencana.t_akhir * 3 + 60)
        if not ok:
            raise RuntimeError('rekaman tidak selesai (simulasi terlalu lambat?)')
    finally:
        gz.tutup()
        rek.tutup()
    data = np.array(rek.baris)
    data = data[data[:, 0] <= rencana.t_akhir + 1e-9]
    np.savetxt(folder / f'run{i}.csv', data, delimiter=',', header=','.join(M.KOLOM), comments='',
               fmt='%.9g')
    # referensi yang dipakai kontroler harus sama dengan referensi Python yang sudah divalidasi
    cek = {'t_kirim': float(t_kirim)}
    if rencana.traj is not None:
        t = M.kolom(data, 't')
        q_py, qd_py, _ = rencana.traj.sampel(t - S.T_MULAI)
        # sebelum mulai: kontroler menahan pose terukur saat aktif (HOME setelah satu langkah
        # fisika tanpa torsi), bukan HOME persis
        q_py[t < S.T_MULAI] = M.kolom(data, 'qr')[0]
        qd_py[t < S.T_MULAI] = 0.0
        cek['selisih_ref_maks'] = float(max(np.abs(M.kolom(data, 'qr') - q_py).max(),
                                            np.abs(M.kolom(data, 'qdr') - qd_py).max()))
        if cek['selisih_ref_maks'] > 1e-9 or t_kirim >= S.T_MULAI:
            raise RuntimeError(f'referensi kontroler tidak sama dengan rencana: {cek}')
    return data, cek


# ------------------------------------------------------------------ ringkasan dan grafik
def ke_json(x):
    if isinstance(x, dict):
        return {k: ke_json(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [ke_json(v) for v in x]
    if isinstance(x, np.ndarray):
        return x.tolist()
    if isinstance(x, (np.floating, np.integer, np.bool_)):
        return x.item()
    return x


def fmt(r, skala=1.0, d=2):
    """'rata ± std' untuk skalar atau array per sendi."""
    rata, std = np.atleast_1d(r['rata']) * skala, np.atleast_1d(r['std']) * skala
    return ' / '.join('–' if np.isnan(a) else f'{a:.{d}f} ± {s:.{d}f}' for a, s in zip(rata, std))


def fmt_settling(r, n_gagal, nrun, jendela):
    if n_gagal:
        return f'> {jendela:.2f} s ({n_gagal}/{nrun})'
    return fmt(r, d=3)


def ringkas_skenario(metrik_runs, data_runs):
    R = {}
    ambil = lambda f: M.ringkas_angka([f(m) for m in metrik_runs])  # noqa: E731
    R['rmse_rad'] = ambil(lambda m: m['pelacakan']['rmse_rad'])
    R['galat_maks_rad'] = ambil(lambda m: m['pelacakan']['galat_maks_rad'])
    R['rmse_ujung_mm'] = ambil(lambda m: m['pelacakan']['rmse_ujung_mm'])
    R['galat_ujung_maks_mm'] = ambil(lambda m: m['pelacakan']['galat_ujung_maks_mm'])
    R['torsi_maks'] = ambil(lambda m: m['torsi']['maks'])
    R['persen_jenuh'] = ambil(lambda m: m['torsi']['persen_jenuh'])
    R['torsi_rms'] = ambil(lambda m: m['torsi']['rms'])
    R['lompatan_torsi_maks'] = ambil(lambda m: m['torsi']['lompatan_maks'])
    R['variasi_torsi_per_s'] = ambil(lambda m: m['torsi']['variasi_per_s'])
    R['berhasil'] = dict(jumlah=int(sum(m['keberhasilan']['berhasil'] for m in metrik_runs)),
                         dari=len(metrik_runs),
                         gagal=sorted({k for m in metrik_runs
                                       for k, v in m['keberhasilan']['syarat'].items() if not v}))
    R['awal_dev_ujung_mm'] = ambil(lambda m: m['awal']['dev_ujung_maks_mm'])
    R['awal_lompatan_torsi'] = ambil(lambda m: m['awal']['lompatan_torsi_maks'])
    R['rtf'] = ambil(lambda m: m['loop']['rtf'])
    R['dinding_std_ms'] = ambil(lambda m: m['loop']['dinding_per_langkah_ms']['std'])
    R['dinding_maks_ms'] = ambil(lambda m: m['loop']['dinding_per_langkah_ms']['maks'])
    R['frekuensi_hz'] = ambil(lambda m: m['loop']['frekuensi_hz'])
    R['z_min_aktual_mm'] = ambil(lambda m: m['jalur_aktual']['z_min_mm'])
    R['akhir_galat_rad'] = ambil(lambda m: m['akhir']['galat_rad'])
    R['akhir_galat_maks_05s_rad'] = ambil(lambda m: m['akhir']['galat_maks_05s_rad'])
    R['akhir_qd_maks_05s'] = ambil(lambda m: m['akhir']['qd_maks_05s'])
    R['akhir_qd_rms_05s'] = ambil(lambda m: m['akhir']['qd_rms_05s'])
    R['akhir_q_rentang_05s_rad'] = ambil(lambda m: m['akhir']['q_rentang_05s_rad'])
    R['akhir_integral'] = ambil(lambda m: m['akhir']['integral'])
    hen = {}
    for k, h in enumerate(metrik_runs[0]['henti']):
        hen[f"{k}:{h['nama']}"] = dict(
            jendela=h['jendela'],
            overshoot_rad=ambil(lambda m: m['henti'][k]['overshoot_rad']),
            overshoot_persen=ambil(lambda m: np.nan_to_num(m['henti'][k]['overshoot_persen'])),
            settling_s=ambil(lambda m: m['henti'][k]['settling_s']),
            settling_halus_s=ambil(lambda m: m['henti'][k].get('settling_halus_s', np.nan)),
            # settling NaN = belum masuk pita sampai akhir jendela; dihitung, bukan dibuang
            tidak_settle=int(sum(np.isnan(m['henti'][k]['settling_s']) for m in metrik_runs)),
            tidak_settle_halus=int(sum(np.isnan(m['henti'][k].get('settling_halus_s', np.nan))
                                       for m in metrik_runs)),
            galat_ujung_akhir_mm=ambil(lambda m: m['henti'][k]['galat_ujung_akhir_mm']))
    R['henti'] = hen
    # determinisme: selisih q antar-run pada langkah yang sama
    n = min(len(d) for d in data_runs)
    qs = np.array([M.kolom(d[:n], 'q') for d in data_runs])
    R['sebaran_q_antar_run_rad'] = (qs.max(axis=0) - qs.min(axis=0)).max(axis=0)
    return R


def tulis_markdown(folder: Path, label, param, hasil, beban=0.0):
    L = [f'# Hasil eksperimen: {label}', '',
         f'Beban di ujung lengan: {beban} kg (G(q) kontroler tanpa beban)', '',
         f'Parameter kontroler: `{json.dumps(ke_json(param))}`', '',
         'Nilai = rata-rata ± simpangan baku dari semua run; per sendi ditulis j1 / j2 / j3.', '']
    for nama, (rencana, R, nrun) in hasil.items():
        L += [f'## {nama} ({nrun} run)', '', f'- validasi referensi: {rencana.validasi}',
              f"- RMSE sendi (mrad): {fmt(R['rmse_rad'], 1000)}",
              f"- galat maks sendi (mrad): {fmt(R['galat_maks_rad'], 1000)}",
              f"- RMSE ujung (mm): {fmt(R['rmse_ujung_mm'])}; galat ujung maks (mm): {fmt(R['galat_ujung_maks_mm'])}",
              f"- torsi maks (N·m): {fmt(R['torsi_maks'], d=3)}; RMS (N·m): {fmt(R['torsi_rms'], d=3)}; "
              f"persen langkah jenuh: {fmt(R['persen_jenuh'])}",
              f"- lompatan torsi maks per langkah (mN·m): {fmt(R['lompatan_torsi_maks'], 1000, d=3)}; "
              f"variasi torsi (N·m/s): {fmt(R['variasi_torsi_per_s'], d=3)}",
              f"- berhasil: {R['berhasil']['jumlah']}/{R['berhasil']['dari']} run"
              + (f" (syarat gagal: {', '.join(R['berhasil']['gagal'])})" if R['berhasil']['gagal'] else ''),
              f"- simpangan ujung sebelum referensi bergerak (mm): {fmt(R['awal_dev_ujung_mm'], d=3)}; "
              f"lompatan torsi saat start (mN·m): {fmt(R['awal_lompatan_torsi'], 1000, d=3)}",
              f"- jalur aktual: z terendah (mm) {fmt(R['z_min_aktual_mm'], d=1)}",
              f"- akhir rekaman: galat (mrad) {fmt(R['akhir_galat_rad'], 1000, d=4)}; "
              f"0.5 s terakhir: galat maks (mrad) {fmt(R['akhir_galat_maks_05s_rad'], 1000, d=4)}, "
              f"|qd| maks (rad/s) {fmt(R['akhir_qd_maks_05s'], d=5)}, RMS qd (rad/s) "
              f"{fmt(R['akhir_qd_rms_05s'], d=5)}, rentang q (mrad) {fmt(R['akhir_q_rentang_05s_rad'], 1000, d=4)}; "
              f"integral akhir (N·m) "
              f"{fmt(R['akhir_integral'], d=4)}",
              f"- loop: frekuensi {fmt(R['frekuensi_hz'], d=1)} Hz, RTF {fmt(R['rtf'], d=4)}, "
              f"std waktu dinding per langkah {fmt(R['dinding_std_ms'], d=3)} ms (maks {fmt(R['dinding_maks_ms'], d=2)} ms)",
              f"- sebaran q antar-run pada langkah yang sama (rad): {np.array2string(R['sebaran_q_antar_run_rad'], precision=3)}"]
        if R['henti']:
            L += ['', 'Settling: step = pita 2% per sendi; titik henti lain = galat ujung <= 1 mm '
                  '(dan <= 0.1 mm, kolom halus). "> jendela (n/N)" = n dari N run belum masuk pita '
                  'sampai akhir jendela.', '',
                  '| titik henti | overshoot (mrad) | overshoot (%) | settling (s) | settling halus (s) | galat ujung akhir (mm) |',
                  '|---|---|---|---|---|---|']
            for k, h in R['henti'].items():
                L.append(f"| {k} | {fmt(h['overshoot_rad'], 1000)} | {fmt(h['overshoot_persen'], d=1)} | "
                         f"{fmt_settling(h['settling_s'], h['tidak_settle'], nrun, h['jendela'])} | "
                         f"{fmt_settling(h['settling_halus_s'], h['tidak_settle_halus'], nrun, h['jendela'])} | "
                         f"{fmt(h['galat_ujung_akhir_mm'], d=3)} |")
        L.append('')
    (folder / 'ringkasan.md').write_text('\n'.join(L))


def gambar(folder: Path, nama, rencana, data):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    t = M.kolom(data, 't')
    q, qr, tau = M.kolom(data, 'q'), M.kolom(data, 'qr'), M.kolom(data, 'tau')
    fig, ax = plt.subplots(3, 3, figsize=(13, 8), sharex=True)
    for j in range(3):
        ax[0, j].plot(t, qr[:, j], color='#9a9a9a', lw=2.5, label='referensi')
        ax[0, j].plot(t, q[:, j], color='#1f6fd1', lw=1.1, label='aktual')
        ax[0, j].set_title(f'joint{j + 1}', fontsize=9)
        ax[1, j].plot(t, 1000 * (qr[:, j] - q[:, j]), color='#c0392b', lw=1)
        ax[2, j].plot(t, tau[:, j], color='#2e8b57', lw=1)
        ax[2, j].set_xlabel('t kontroler (s)', fontsize=8)
        for a in ax[:, j]:
            a.tick_params(labelsize=7)
            a.axvline(S.T_MULAI, color='k', lw=0.5, ls=':')
    ax[0, 0].set_ylabel('q (rad)', fontsize=8)
    ax[1, 0].set_ylabel('galat (mrad)', fontsize=8)
    ax[2, 0].set_ylabel('torsi (N·m)', fontsize=8)
    ax[0, 0].legend(fontsize=7)
    fig.suptitle(f'{nama}: referensi vs aktual, galat, torsi (run 1)', fontsize=10)
    fig.tight_layout()
    fig.savefig(folder / 'grafik.png', dpi=100)
    plt.close(fig)


def hitung_ulang(akar: Path, daftar, label, beban=0.0):
    hasil = {}
    param = {}
    for nama in daftar:
        folder = akar / nama
        csv = sorted(folder.glob('run*.csv'), key=lambda f: int(f.stem[3:]))
        if not csv:
            continue
        rencana = S.siapkan(nama, beban)
        param = {k: v for k, v in yaml.safe_load((folder / 'param_kontroler.yaml').read_text())
                 [NAMA_KONTROLER]['ros__parameters'].items() if k not in rencana.param}
        data_runs = [np.loadtxt(f, delimiter=',', skiprows=1) for f in csv]
        lama = json.loads((folder / 'metrik.json').read_text())['runs']
        metrik_runs = []
        for d, ml in zip(data_runs, lama):
            m = M.hitung(d, rencana)
            m['cek'] = ml.get('cek', {})
            metrik_runs.append(m)
        R = ringkas_skenario(metrik_runs, data_runs)
        (folder / 'metrik.json').write_text(json.dumps(ke_json({'runs': metrik_runs, 'ringkasan': R}),
                                                       indent=1))
        gambar(folder, nama, rencana, data_runs[0])
        hasil[nama] = (rencana, R, len(metrik_runs))
        print(f'{nama}: {len(csv)} run dihitung ulang', flush=True)
    tulis_markdown(akar, label, param, hasil, beban)
    print(f'hasil: {akar}/ringkasan.md')


# ------------------------------------------------------------------ main
def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--skenario', nargs='*', default=list(S.SKENARIO))
    ap.add_argument('--ulang', type=int, default=3)
    ap.add_argument('--gain', help='YAML berisi kp/ki/kd (menimpa config/kontroler.yaml)')
    ap.add_argument('--label', default='pid')
    ap.add_argument('--keluaran', default=str(SK.akar_hasil() / 'tahap4'))
    ap.add_argument('--domain', type=int, default=int(os.environ.get('UJI_DOMAIN', 85)))
    ap.add_argument('--gui', action='store_true')
    ap.add_argument('--beban', type=float, default=0.0,
                    help='kg, beban kubus menempel di ujung lengan (G(q) kontroler tetap tanpa beban)')
    ap.add_argument('--benih', type=int, default=None,
                    help='benih derau sensor (hanya skenario berderau; bawaan dari skenario)')
    ap.add_argument('--hitung-ulang', action='store_true',
                    help='tanpa Gazebo: hitung ulang metrik dari run*.csv yang sudah ada')
    a = ap.parse_args(argv)
    os.environ['ROS_DOMAIN_ID'] = str(a.domain)       # terpisah dari sesi ROS lain

    dasar = gain_bawaan()
    if a.gain:
        dasar.update(yaml.safe_load(Path(a.gain).read_text()))
    akar = Path(a.keluaran) / a.label
    if a.hitung_ulang:
        return hitung_ulang(akar, a.skenario, a.label, a.beban)
    hasil, gagal = {}, []
    for nama in a.skenario:
        rencana = S.siapkan(nama, a.beban)         # validasi seluruh titik dulu
        beban = a.beban if rencana.beban is None else rencana.beban
        if beban != a.beban:
            print(f'   catatan: {nama} memakai beban tetap {beban} kg (bukan --beban {a.beban})', flush=True)
        param = {**dasar, **rencana.param}
        if a.benih is not None:
            if 'derau' not in param:
                raise SystemExit(f'--benih hanya untuk skenario berderau ({nama} tanpa derau)')
            param['derau'] = {**param['derau'], 'benih': int(a.benih)}
        print(f'== {nama}: {rencana.validasi}', flush=True)
        folder = akar / nama
        metrik_runs, data_runs = [], []
        for i in range(1, a.ulang + 1):
            try:
                data, cek = jalankan_satu(rencana, param, folder, i, a.gui, beban)
            except RuntimeError as ex:
                print(f'   run {i}: GAGAL: {ex}', flush=True)
                gagal.append(f'{nama} run {i}: {ex}')
                continue
            m = M.hitung(data, rencana)
            m['cek'] = cek
            m['beban_kg'] = beban
            metrik_runs.append(m)
            data_runs.append(data)
            pl = m['pelacakan']
            print(f"   run {i}: RMSE ujung {pl['rmse_ujung_mm']:.3f} mm, galat ujung maks "
                  f"{pl['galat_ujung_maks_mm']:.3f} mm, RTF {m['loop']['rtf']:.4f}, "
                  f"selisih ref {cek.get('selisih_ref_maks', 0):.1e}", flush=True)
        if not metrik_runs:
            continue
        R = ringkas_skenario(metrik_runs, data_runs)
        (folder / 'metrik.json').write_text(json.dumps(ke_json({'runs': metrik_runs, 'ringkasan': R}),
                                                       indent=1))
        gambar(folder, nama, rencana, data_runs[0])
        hasil[nama] = (rencana, R, len(metrik_runs))
        tulis_markdown(akar, a.label, dasar, hasil, a.beban)
    print(f'hasil: {akar}/ringkasan.md')
    if gagal:
        print('RUN GAGAL:\n  ' + '\n  '.join(gagal))
        sys.exit(1)


if __name__ == '__main__':
    main()
