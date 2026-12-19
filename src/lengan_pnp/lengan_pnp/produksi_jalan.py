"""Runner mode produksi kontinu: `ros2 run lengan_pnp konveyor --terus [...]` (FASE 2, P3-P5).

Rancangan beku: docs/produksi_rancangan.md. Satu run Gazebo (pnp.launch.py + potongan world G2 dengan
kolam kubus), satu referensi panjang ke kontroler (stamp T_MULAI), log kontroler ditulis mengalir ke
berkas biner float64 (36 kolom, metrik.KOLOM) tanpa menahan semua baris di memori.

Saat run, runner memantau:
  - berkas kejadian plugin: lekat gagal -> satu kali coba ulang; coba ulang gagal / cek_letak gagal
    -> berhenti bersih;
  - waktu dinding vs waktu kontroler (RTF per detik) dan RSS proses `gz sim` (tiap 10 s);
  - SIGINT (Ctrl+C) atau --durasi -> berhenti bersih: selesaikan sampai titik henti tanpa objek
    berikutnya (>= 1 s ke depan), lalu HOME, kejadian sabuk berikutnya dibatalkan.
Perubahan referensi selalu berawalan identik dengan referensi yang sedang berjalan dan stamp sama,
sehingga hasil tidak bergantung pada kapan pesan tiba (selama sebelum titik potong; diperiksa).
"""
from __future__ import annotations

import csv
import json
import math
import os
import signal
import subprocess
import time
from pathlib import Path

import numpy as np
import yaml

from lengan_eksperimen import jalankan as J
from lengan_eksperimen import metrik as M
from lengan_eksperimen import skenario as S
from lengan_kinematika import skala as SK
from lengan_pnp import antar_misi as AM
from lengan_pnp import misi as MI
from lengan_pnp import produksi as P

MARGIN_POTONG = 1.0            # s (waktu simulasi) minimum dari sekarang ke titik potong
LABEL_DEMO = 'demo, tidak tervalidasi untuk laporan'
NK = len(M.KOLOM)


def sdf_produksi(r: P.RencanaProduksi, folder: Path, nama_run: str, pose_setiap: int = 10,
                 visual: str = '') -> str:
    """Potongan SDF: kolam kubus + plugin G2 (kejadian produksi, tol cek_letak = K5, topik perintah)."""
    from ament_index_python.packages import get_package_prefix
    from lengan_pnp import kriteria as KR
    so = Path(get_package_prefix('lengan_gripper')) / 'lib' / 'liblengan_gripper_g2.so'
    _p = SK.panjang
    plugin = (f'<plugin filename="{so}" name="lengan_gripper::GripperTerjadwal">'
              f'<robot>lengan</robot><link>link3</link><titik_alat>{_p(0.15)!r} 0 0</titik_alat>'
              f'<sendi>{MI.SENDI}</sendi><tinggi_cengkeram>{MI.TINGGI_CENGKERAM!r}</tinggi_cengkeram>'
              f'<tol_jarak>{MI.TOL_JARAK!r}</tol_jarak><tol_qd>{MI.TOL_QD!r}</tol_qd>'
              f'<tol_geser>{MI.TOL_GESER!r}</tol_geser><tol_miring>{MI.TOL_MIRING!r}</tol_miring>'
              f'<tol_letak_xy>{KR.K5_XY!r}</tol_letak_xy><tol_letak_z>{KR.K5_Z!r}</tol_letak_z>'
              f'<berkas_perintah>{folder / (nama_run + "_perintah.txt")}</berkas_perintah>'
              f'<pose_setiap>{pose_setiap}</pose_setiap>'
              f'<berkas_kejadian>{folder / (nama_run + "_kejadian.csv")}</berkas_kejadian>'
              f'<berkas_pose>{folder / (nama_run + "_pose.csv")}</berkas_pose>'
              + ''.join(f'<objek><nama>{o.nama}</nama></objek>' for o in r.objek)
              + sel_aktif() + ''.join(k.xml() for k in r.kejadian) + '</plugin>')
    return '\n'.join([MI.model_kubus(o) for o in r.objek] + [visual, plugin])


def sel_aktif() -> str:
    """Blok <sel_aktif> plugin G2 (poles visual4 E2/E3; hanya --terus): lampu tumpuk, lampu portal, LED sensor,
    pad, dan model rusuk sabuk. Hanya tampilan."""
    from lengan_pnp import tampilan as TP
    from lengan_pnp import tata_letak as TL
    KV = P.KV

    def rgb(c):
        return ' '.join(f'{x:g}' for x in c)
    out = ['<sel_aktif>', f'<menara_awal>{P.MENARA_AWAL}</menara_awal>',
           '<menara>menara_kanan menara_kiri</menara>',
           f'<warna_menara>{" ".join(rgb(c) for c in TP.MENARA_WARNA)}</warna_menara>',
           '<redup>0.3</redup>', f'<warna_hijau>{rgb(TP.LAMPU_HIJAU)}</warna_hijau>',
           f'<warna_merah>{rgb(TP.LAMPU_MERAH)}</warna_merah>', f'<tol_sensor>{MI.A / 2!r}</tol_sensor>']
    for nama, s in KV.sabuk().items():
        c, u = s.kotak_terus()
        masuk = nama.startswith('masuk')
        g = KV.garis_sabuk(nama)
        out.append(
            f'<sabuk><nama>{nama}</nama><jenis>{"masuk" if masuk else "keluar"}</jenis>'
            f'<x0>{c[0] - u[0] / 2!r}</x0><x1>{c[0] + u[0] / 2!r}</x1><y>{c[1]!r}</y><lebar>{u[1]!r}</lebar>'
            f'<sx>{s.stasiun[0]!r}</sx><sy>{s.stasiun[1]!r}</sy>'
            + (f'<garis>{g["model"]}</garis><periode>{g["periode"]!r}</periode><x_dasar>{g["x0"]!r}</x_dasar>'
               if g else '')
            + f'<lampu_hijau>portal_lampu1_{nama}</lampu_hijau><lampu_merah>portal_lampu0_{nama}</lampu_merah>'
            + (f'<led>sensor_led_{nama}</led>' if masuk else '')
            + f'<pad>pad_{nama}</pad><warna_pad>{rgb(TL.WARNA_AMBIL if masuk else TL.WARNA_LETAK)}</warna_pad>'
            '</sabuk>')
    out.append('</sel_aktif>')
    return ''.join(out)


# ------------------------------------------------------------------ perubahan rencana saat run
def sisip_coba_ulang(r: P.RencanaProduksi, k: int) -> tuple[P.RencanaProduksi, float, list, float]:
    """Rencana baru dengan coba ulang ambil transfer k: setelah naik ke atas_ambil, turun lagi, diam,
    lekat ulang, naik; sisa rencana digeser Delta. Mengembalikan (rencana, Delta, kejadian baru yang
    harus ditambahkan (waktu sim), t_batal (waktu sim))."""
    import copy
    tr = r.transfer[k]
    qa_atas, qa = AM.q_stasiun(tr.masuk, True), AM.q_stasiun(tr.masuk, False)
    sisip = [AM.gerak(qa_atas, qa, faktor=r.faktor, label=f'turun_ulang_{k}'),
             AM.tahan(qa, S.T_DIAM, label=f'diam_ulang_{k}'),
             AM.gerak(qa, qa_atas, faktor=r.faktor, label=f'naik_ulang_{k}', bawa=True)]
    delta = round(sum(s.durasi for s in sisip), 6)
    i = tr.i_seg_naik_ambil
    r2 = copy.deepcopy(r)
    r2.segmen = r.segmen[:i] + sisip + r.segmen[i:]
    off = MI.OFFSET_T
    t_batal = tr.t_naik_ambil + off - 1e-6
    lama = [e for e in r.kejadian if e.t >= t_batal]
    baru = [e.geser(delta) for e in lama]
    t_lekat2 = tr.t_naik_ambil + sisip[0].durasi + MI.T_LEKAT
    sx, sy = P.KV.stasiun(tr.masuk)
    lek = P.Kejadian('lekat', tr.kubus, t_lekat2 + off, x=sx, y=sy, transfer=k)
    r2.kejadian = [e for e in r.kejadian if e.t < t_batal] + sorted(baru + [lek], key=lambda e: e.t)
    t_naik_baru = tr.t_naik_ambil + delta
    for t2 in r2.transfer[k:]:
        for nm, v in list(t2.__dict__.items()):
            if nm.startswith('t_') and isinstance(v, float) and v >= tr.t_naik_ambil - 1e-9:
                setattr(t2, nm, v + delta)
        if t2.k > k:
            t2.i_seg_naik_ambil += 3
        t2.i_seg_naik_letak += 3
    r2.transfer[k].t_naik_ambil = t_naik_baru
    r2.transfer[k].i_seg_naik_ambil = i + 3
    r2.transfer[k].t_lekat_ulang = t_lekat2
    r2.potong = [p for p in r.potong if p.t < tr.t_naik_ambil] + \
        [P.Potong(tr.t_naik_ambil + delta, i + 3, qa_atas.copy(), f'atas_ambil_ulang_{k}')] + \
        [P.Potong(p.t + delta, p.i_seg + 3, p.q, p.label) for p in r.potong if p.t >= tr.t_naik_ambil]
    r2.t_akhir_ref = r.t_akhir_ref + delta
    return r2, delta, baru + [lek], t_batal


def segmen_pulang_unik(r: P.RencanaProduksi) -> list:
    """Segmen ke HOME dari setiap pose titik potong yang berbeda (4 pose: atas stasiun ambil/letak).
    Diperiksa sebelum run (X12), sehingga berhenti bersih tidak memeriksa apa pun saat run."""
    unik = {}
    for p in r.potong:
        sg = AM.gerak(p.q, S.HOME, faktor=r.faktor, label='ke_home_potong')
        unik.setdefault(sg.kunci(), sg)
    return list(unik.values())


def potong_ke_home(r: P.RencanaProduksi, t_sekarang: float, pemeriksa=None):
    """(rencana baru berakhir di HOME, titik potong) untuk berhenti bersih, atau (None, None)."""
    import copy
    for p in r.potong:
        if p.t >= t_sekarang + MARGIN_POTONG:
            r2 = copy.deepcopy(r)
            pulang = AM.gerak(p.q, S.HOME, faktor=r.faktor, label='ke_home_potong')
            if pemeriksa is not None:
                h = pemeriksa(pulang)
                if not h.aman:
                    continue
            r2.segmen = r.segmen[:p.i_seg] + [pulang]
            r2.kejadian = [e for e in r.kejadian if e.t < p.t + MI.OFFSET_T - 1e-6] + \
                [P.lampu_merah(p.t + MI.OFFSET_T - 1e-6)]    # merah tepat di titik potong (visual saja)
            r2.t_akhir_ref = p.t + pulang.durasi
            return r2, p
    return None, None


# ------------------------------------------------------------------ perekam mengalir
class PerekamAlir:
    """Node ROS: log kontroler -> berkas biner; penerbit trajektori."""

    def __init__(self, berkas: Path):
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from std_msgs.msg import Float64MultiArray
        from trajectory_msgs.msg import JointTrajectory
        self.rclpy = rclpy
        rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
        self.node = Node('perekam_produksi')
        self.f = open(berkas, 'wb')
        self.n = 0
        self.akhir = None
        qos = QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE)
        self.node.create_subscription(Float64MultiArray, f'/{J.NAMA_KONTROLER}/log', self._cb, qos)
        self.pub = self.node.create_publisher(JointTrajectory, f'/{J.NAMA_KONTROLER}/trajektori',
                                              QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))

    def _cb(self, m):
        a = np.asarray(m.data, np.float64).reshape(-1, NK)
        a.tofile(self.f)
        self.n += len(a)
        self.akhir = a[-1].copy()

    @property
    def t(self) -> float:
        return -1.0 if self.akhir is None else float(self.akhir[0])

    def spin(self, detik: float):
        t0 = time.time()
        while time.time() - t0 < detik:
            self.rclpy.spin_once(self.node, timeout_sec=0.02)

    def kirim(self, traj, t_mulai: float):
        J.Perekam.kirim(self, traj, t_mulai)

    def tutup(self):
        self.f.close()
        self.node.destroy_node()
        self.rclpy.try_shutdown()


class Perintah:
    """Perintah ke plugin G2 lewat berkas teks (parameter `berkas_perintah`): satu baris per perintah,
    dibaca plugin tiap 10 langkah fisika, diterapkan di awal langkah itu dan dicatat di berkas kejadian
    (batal / tambah_<jenis>). Keputusan X11: menggantikan topik gz-transport (pesan tidak tercatat di
    uji berhenti bersih pertama)."""

    def __init__(self, berkas: Path):
        self.berkas = berkas
        berkas.write_text('')

    def kirim(self, teks: list[str]):
        with self.berkas.open('a') as f:
            f.write(''.join(b + '\n' for b in teks))
            f.flush()
            os.fsync(f.fileno())


def rss_gz(pgid: int) -> float:
    """RSS (MB) proses `gz sim` server di process group run ini."""
    try:
        out = subprocess.run(['ps', '-eo', 'pgid,rss,args'], capture_output=True, text=True, timeout=10).stdout
    except subprocess.TimeoutExpired:
        return float('nan')
    rss = [int(b.split()[1]) for b in out.splitlines()[1:]
           if b.split()[0] == str(pgid) and 'gz sim' in b and ' -g' not in b]
    return max(rss) / 1024 if rss else float('nan')


# ------------------------------------------------------------------ run
def jalankan(a) -> int:
    """a: argumen konveyor (terus, n, durasi, kecepatan, uji_gagal, kontroler, massa, domain, gui, foto,
    kamera, label)."""
    t_dinding0 = time.time()
    massa = a.massa[-1]
    kontroler = a.kontroler[0]
    faktor, cek_demo = 1.0, None
    if a.kecepatan == 'demo':
        faktor, cek_demo = P.faktor_demo(massa=massa)
        print(f'kecepatan demo: faktor {faktor} ({LABEL_DEMO})', flush=True)
    label = a.label or f'{kontroler}_{massa:g}_n{a.n}' + ('' if faktor == 1.0 else f'_demo{faktor:g}')
    folder = SK.akar_hasil() / 'produksi' / label
    folder.mkdir(parents=True, exist_ok=True)
    for f in list(folder.glob('run1*')) + list(folder.glob('foto/*.png')):
        f.unlink()
    r = P.buat(a.n, massa, faktor, a.uji_gagal)
    pm = AM.Pemeriksa(massa + P.GR.massa_total(), a.kecepatan == 'demo')
    print(f'Memeriksa rencana {a.n} transfer ({len(r.segmen)} segmen) ...', flush=True)
    h = P.periksa_rencana(r, cek_percepatan=a.kecepatan == 'demo', pemeriksa=pm)
    for sg in segmen_pulang_unik(r):
        hp = pm(sg)
        if not hp.aman:
            h['aman'] = False
            h['pelanggaran'].append(f'ke_home_potong: {hp.pelanggaran}')
    h['segmen_unik'] = len(pm.cache)
    info = {'label': label, 'kontroler': kontroler, 'massa': massa, 'n': a.n, 'durasi': a.durasi,
            'kecepatan': a.kecepatan, 'faktor': faktor, 'uji_gagal': a.uji_gagal,
            'catatan': LABEL_DEMO if a.kecepatan == 'demo' else 'valid',
            'rencana': P.ringkas(r), 'periksa': {k: v for k, v in h.items() if k != 'pelanggaran'},
            'pelanggaran': h['pelanggaran'][:20], 'skala': SK.S}
    if cek_demo is not None:
        info['periksa_demo'] = {k: v for k, v in cek_demo.items() if k != 'pelanggaran'}
    (folder / 'rencana.json').write_text(json.dumps(J.ke_json(info), indent=1))
    if not h['aman']:
        print('RENCANA TIDAK AMAN:', h['pelanggaran'][:5], flush=True)
        return 2
    print(f'Rencana aman ({time.time() - t_dinding0:.0f} s): durasi referensi {r.statistik["durasi_ref_s"]:.1f} s, '
          f'celah min {({k: round(v, 4) for k, v in h["celah_min"].items()})}', flush=True)
    os.environ['ROS_DOMAIN_ID'] = str(a.domain)
    nama_run = 'run1'
    ft = folder / f'{nama_run}_world.sdf'
    ft.write_text(sdf_produksi(r, folder, nama_run, visual=P.KV.visual_konveyor(terus=True)))
    fp = folder / 'param_kontroler.yaml'
    fp.write_text(yaml.safe_dump({J.NAMA_KONTROLER: {'ros__parameters': MI.param_kontroler(kontroler)}}))
    foto = str(folder / 'foto') if a.foto else ''
    if foto:
        (folder / 'foto').mkdir(exist_ok=True)
    Gz = MI.kelas_gazebo(ft, foto, 'true', a.kamera if (a.gui or a.foto) else '')
    rek = PerekamAlir(folder / f'{nama_run}_log.f64')
    henti = {'minta': None}

    def sigint(_s, _f):
        if henti['minta'] is None:
            henti['minta'] = 'sigint'
            print('\nCtrl+C: berhenti bersih (selesaikan siklus, ke HOME) ...', flush=True)
        else:
            raise KeyboardInterrupt
    lama = signal.signal(signal.SIGINT, sigint)
    gz = Gz(fp, folder / f'{nama_run}_launch.log', a.gui, 0.0)
    perintah = Perintah(folder / f'{nama_run}_perintah.txt')
    f_kj = folder / f'{nama_run}_kejadian.csv'
    f_rtf = open(folder / 'rtf.csv', 'w', newline='')
    w_rtf = csv.writer(f_rtf)
    w_rtf.writerow(['dinding_s', 't_kontroler', 'rss_gz_mb'])
    f_sik = open(folder / 'siklus_runtime.csv', 'w', newline='')
    w_sik = csv.writer(f_sik)
    w_sik.writerow(['k', 'kubus', 'dari', 'ke', 't_mulai', 't_selesai', 'waktu_siklus_s', 'lekat', 'coba_ulang',
                    'cek_letak', 'rtf_siklus', 'dinding_s', 'status'])
    ditulis = set()
    status = {'kode': 0, 'peristiwa': [], 'coba_ulang': {}, 'gagal_ambil': [], 'gagal_letak': [],
              'potong': None, 'terlambat': []}
    try:
        if not rek_tunggu(rek, lambda: rek.t >= 0, 180):
            raise RuntimeError('kontroler tidak aktif dalam 180 s')
        if not rek_tunggu(rek, lambda: rek.pub.get_subscription_count() > 0, 30):
            raise RuntimeError('subscriber trajektori kontroler tidak ditemukan')
        t_kirim = rek.t
        rek.kirim(r.traj, S.T_MULAI)
        status['t_kirim'] = t_kirim
        status['dinding_kirim'] = time.time()
        status['dinding_kirim_rel'] = status['dinding_kirim'] - t_dinding0
        (folder / 'pid').write_text(str(os.getpid()))
        print(f'Referensi dikirim pada t = {t_kirim:.3f} s (domain {a.domain}); '
              f'{r.n} transfer, selesai sekitar t = {r.t_akhir_ref:.0f} s', flush=True)
        dibaca, k_tulis, rtf_akhir, rss_t = 0, 0, (time.time(), rek.t), 0.0
        sik_dinding = {}
        t_selesai = r.t_akhir_ref + S.T_TUNGGU
        while rek.t < t_selesai:
            rek.spin(0.2)
            now = time.time()
            if now - rtf_akhir[0] >= 1.0:
                rss = rss_gz(os.getpgid(gz.p.pid)) if now - rss_t >= 10 else float('nan')
                if not math.isnan(rss):
                    rss_t = now
                w_rtf.writerow([round(now - t_dinding0, 3), rek.t, rss])
                rtf_akhir = (now, rek.t)
            if a.gui is False and now - t_dinding0 > 3 * (t_selesai + 120) + 600:
                raise RuntimeError('rekaman tidak selesai (simulasi terlalu lambat?)')
            # kejadian plugin baru
            if f_kj.exists():
                baris = f_kj.read_text().splitlines()[1:]
                for b in baris[dibaca:]:
                    v = b.split(',')
                    if len(v) < 6:
                        break
                    dibaca += 1
                    jenis, objek, tj, ok = v[0], v[1], float(v[2]), v[5] == '1'
                    if jenis in ('tambah_lekat', 'tambah_gerak', 'tambah_pindah', 'tambah_lepas',
                                 'tambah_cek_letak', 'tambah_putar', 'batal') and not ok:
                        status['terlambat'].append(b)
                    if jenis == 'lekat' and not ok:
                        k = cari_transfer(r, objek, tj, 't_lekat', 'lekat')
                        status['gagal_ambil'].append({'k': k, 'baris': b})
                        if k is not None and k not in status['coba_ulang'] and henti['minta'] is None:
                            tr = r.transfer[k]
                            if rek.t < tr.t_naik_ambil - 0.3:
                                r_lama = r
                                r, delta, baru, t_batal = sisip_coba_ulang(r, k)
                                n_cache = len(pm.cache)
                                rel = AM.rel_objek(AM.q_stasiun(tr.masuk, False), P.KV.stasiun(tr.masuk))
                                h2 = [pm(s, rel if s.bawa else None)
                                      for s in r.segmen[tr.i_seg_naik_ambil:tr.i_seg_naik_ambil + 3]]
                                if len(pm.cache) != n_cache:
                                    status['peristiwa'].append('segmen coba ulang diperiksa saat run')
                                rek.spin(0.02)
                                if rek.t >= tr.t_naik_ambil - 0.2:
                                    r = r_lama
                                    henti['minta'] = f'coba ulang transfer {k} terlambat dikirim'
                                    continue
                                if not all(x.aman for x in h2):
                                    henti['minta'] = f'coba ulang transfer {k} tidak aman'
                                    continue
                                rek.kirim(r.traj, S.T_MULAI)
                                perintah.kirim([f'batal {t_batal!r}'] + [e.teks() for e in baru])
                                status['coba_ulang'][k] = {'delta_s': delta, 't_kirim': rek.t,
                                                           'batas': tr.t_naik_ambil}
                                t_selesai = r.t_akhir_ref + S.T_TUNGGU
                                print(f'lekat gagal (transfer {k}): coba ulang, sisa rencana +{delta:.3f} s',
                                      flush=True)
                            else:
                                henti['minta'] = f'lekat gagal transfer {k}, terlambat untuk coba ulang'
                        elif k is not None and k in status['coba_ulang'] and henti['minta'] is None:
                            henti['minta'] = f'coba ulang ambil gagal (transfer {k})'
                    if jenis == 'cek_letak' and not ok:
                        k = cari_transfer(r, objek, tj, 't_cek_letak', 'cek_letak')
                        status['gagal_letak'].append({'k': k, 'baris': b})
                        if henti['minta'] is None:
                            henti['minta'] = f'gagal letak (transfer {k})'
            if a.durasi and henti['minta'] is None and rek.t >= S.T_MULAI + a.durasi:
                henti['minta'] = f'durasi {a.durasi} s tercapai'
            if henti['minta'] is not None and status['potong'] is None:
                rek.spin(0.05)                    # t log terbaru sebelum memilih titik potong
                n_cache = len(pm.cache)
                r2, p = potong_ke_home(r, rek.t + MI.OFFSET_T, pm)
                if len(pm.cache) != n_cache:
                    status['peristiwa'].append('segmen pulang diperiksa saat run (tidak di cache)')
                if r2 is None:
                    print('tidak ada titik potong yang aman: rencana dijalankan sampai selesai', flush=True)
                    status['potong'] = {'alasan': henti['minta'], 'titik': None}
                elif rek.t >= p.t - 0.2:
                    status['potong'] = {'alasan': henti['minta'], 'titik': None, 'terlambat': True}
                    status['peristiwa'].append(f'titik potong {p.label} sudah terlalu dekat saat dikirim')
                else:
                    rek.kirim(r2.traj, S.T_MULAI)
                    perintah.kirim([f'batal {p.t + MI.OFFSET_T - 1e-6!r}', r2.kejadian[-1].teks()])
                    status['potong'] = {'alasan': henti['minta'], 'titik': p.label, 't_potong': p.t,
                                        't_kirim': rek.t}
                    print(f'berhenti bersih ({henti["minta"]}): potong di {p.label} t = {p.t:.3f} s, '
                          f'lalu HOME', flush=True)
                    r = r2
                    t_selesai = r.t_akhir_ref + S.T_TUNGGU
            # baris CSV per siklus (setelah lengan naik dari letak)
            while k_tulis < len(r.transfer) and rek.t >= r.transfer[k_tulis].t_naik_letak + 0.1:
                tr = r.transfer[k_tulis]
                sik_dinding[k_tulis] = now
                d0 = sik_dinding.get(k_tulis - 1, t_dinding_awal(status, now))
                ts0 = r.transfer[k_tulis - 1].t_naik_letak if k_tulis else S.T_MULAI
                kj = baca_kj(f_kj)
                lek = [x for x in kj if x[0] == 'lekat' and x[1] == tr.kubus and abs(x[2] - tr.t_lekat - MI.OFFSET_T)
                       < 5]
                cek = [x for x in kj if x[0] == 'cek_letak' and x[1] == tr.kubus
                       and abs(x[2] - tr.t_cek_letak - MI.OFFSET_T) < 1e-6]
                w_sik.writerow([tr.k, tr.kubus, tr.masuk, tr.keluar, round(ts0, 3), round(tr.t_naik_letak, 3),
                                round(tr.t_naik_letak - ts0, 3), int(bool(lek) and lek[-1][3]),
                                int(tr.k in status['coba_ulang']), int(bool(cek) and cek[-1][3]),
                                round((tr.t_naik_letak - ts0) / max(now - d0, 1e-9), 4), round(now - t_dinding0, 1),
                                'selesai'])
                ditulis.add(tr.k)
                f_sik.flush()
                if status['potong'] and tr.t_naik_letak >= status['potong'].get('t_potong', np.inf) - 1e-9:
                    k_tulis = len(r.transfer)
                    break
                k_tulis += 1
                if k_tulis == 1:
                    print(f'transfer pertama selesai ({now - t_dinding0:.0f} s dinding)', flush=True)
                if k_tulis % 10 == 0:
                    print(f'{k_tulis}/{r.n} transfer, t = {rek.t:.0f} s', flush=True)
    except KeyboardInterrupt:
        status['kode'] = 130
        status['peristiwa'].append('Ctrl+C kedua: dihentikan paksa')
    except Exception as e:      # noqa: BLE001
        status['kode'] = 1
        status['peristiwa'].append(f'galat: {e!r}')
        print('GALAT:', e, flush=True)
    finally:
        signal.signal(signal.SIGINT, lama)
        # transfer yang sudah mulai tetapi dipotong (berhenti bersih): tetap dicatat sebagai dibatalkan
        t_c = (status.get('potong') or {}).get('t_potong')
        if t_c is not None:
            kj = baca_kj(f_kj)
            for tr in r.transfer:
                if tr.k not in ditulis and tr.t_mulai_siklus < t_c - 1e-9 < tr.t_naik_letak:
                    lek = [x for x in kj if x[0] == 'lekat' and x[1] == tr.kubus
                           and tr.t_mulai_siklus <= x[2] - MI.OFFSET_T <= tr.t_naik_ambil]
                    w_sik.writerow([tr.k, tr.kubus, tr.masuk, tr.keluar, round(tr.t_mulai_siklus, 3), 'nan', 'nan',
                                    int(bool(lek) and lek[-1][3]), int(tr.k in status['coba_ulang']), 0, 'nan',
                                    round(time.time() - t_dinding0, 1), 'dibatalkan'])
        f_rtf.close()
        f_sik.close()
        gz.tutup()
        rek.tutup()
    status['baris_log'] = rek.n
    status['t_akhir'] = rek.t
    status['dinding_s'] = time.time() - t_dinding0
    status['t_akhir_ref'] = r.t_akhir_ref
    simpan_rencana(folder, r)
    (folder / 'status.json').write_text(json.dumps(J.ke_json(status), indent=1))
    print(f'selesai: kode {status["kode"]}, {rek.n} baris log, t akhir {rek.t:.1f} s, '
          f'{status["dinding_s"]:.0f} s dinding -> {folder}', flush=True)
    return status['kode']


def t_dinding_awal(status, now):
    return status.setdefault('dinding_kirim', now)


def rek_tunggu(rek, syarat, batas):
    t0 = time.time()
    while not syarat():
        if time.time() - t0 > batas:
            return False
        rek.spin(0.05)
    return True


def baca_kj(f: Path) -> list:
    if not f.exists():
        return []
    out = []
    for b in f.read_text().splitlines()[1:]:
        v = b.split(',')
        if len(v) >= 6:
            try:
                out.append((v[0], v[1], float(v[2]), v[5] == '1'))
            except ValueError:
                pass
    return out


def cari_transfer(r, objek, t_jadwal, medan, jenis):
    """Indeks transfer dengan kubus `objek` yang kejadian `jenis`-nya dijadwalkan paling dekat t_jadwal."""
    calon = [(abs(e.t - t_jadwal), e.transfer) for e in r.kejadian if e.jenis == jenis and e.objek == objek]
    calon = [c for c in calon if c[0] < 1e-6]
    return calon[0][1] if calon else None


def simpan_rencana(folder: Path, r: P.RencanaProduksi):
    """Rencana akhir (setelah coba ulang/potong) untuk analisis: transfer, kejadian, potong, segmen."""
    d = {'n': r.n, 'massa': r.massa, 'faktor': r.faktor, 't_akhir_ref': r.t_akhir_ref,
         'transfer': [tr.__dict__ for tr in r.transfer],
         'kejadian': [e.__dict__ for e in r.kejadian],
         'segmen': [{'label': s.label, 'jenis': s.jenis, 'durasi': s.durasi, 'bawa': s.bawa,
                     'q0': s.q0, 'q1': s.q1} for s in r.segmen]}
    (folder / 'rencana_akhir.json').write_text(json.dumps(J.ke_json(d)))
