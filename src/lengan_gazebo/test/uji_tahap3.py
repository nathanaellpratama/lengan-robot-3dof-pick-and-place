#!/usr/bin/env python3
"""Uji tahap 3: Gazebo + ros2_control effort, dibandingkan dengan model dinamika.

Prasyarat: gazebo.launch.py (gui:=false) sudah berjalan dan kedua kontroler aktif.
Jalankan lewat test/uji_tahap3.sh.

Tanpa PID: semua torsi di sini open-loop (tidak ada umpan balik posisi). Untuk membawa
lengan ke pose awal yang diketahui, torsi gravitasi model G(q) dinaikkan perlahan
sepanjang lintasan dari pose rebah di lantai ke q0 (ramp 5 s), lalu ditahan di
G(q0). Di bawah garis horizontal titik setimbang ini stabil (seperti pegas). Ramp
diperlukan karena redaman sendi kecil: kalau G(q0) diberikan mendadak, lengan
kelebihan energi, melewati horizontal, dan terbalik ke batas atas.

Uji:
  A  joint_states terbaca (nama, laju), lengan jatuh karena gravitasi saat torsi 0
  B  setimbang statis: tau = G_model(q0) -> lengan diam di q0 (validasi massa dan pusat massa)
  C  jatuh bebas dari q0 dengan torsi 0, dibanding model (validasi inersia dan gravitasi)
  D  arah torsi: +-delta pada tiap sendi, sendi itu bergerak searah torsi, dibanding model
  E  batas torsi 5 N·m dan batas kecepatan 3 rad/s (joint1)
  F  stabilitas: torsi 0 selama 10 s, tidak meledak, akhirnya diam
"""
import json
import os
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from lengan_kinematika import dinamika as D
from lengan_kinematika import kinematika as K
from lengan_kinematika import skala as SK
from lengan_kinematika import validasi as V

Q0 = np.array([0.0, -0.15, -0.10])       # pose tahan (stabil, 18.5 mm di atas lantai)
DELTA = np.array([0.05, 0.2, 0.01])      # N·m, dorongan uji arah torsi per sendi
JENDELA = 0.12                           # s, jendela banding model maksimum
T_RAMP = 5.0                             # s
OUT = os.path.expanduser(os.environ.get('UJI_OUT', str(SK.akar_ws() / 'hasil' / 'tahap3')))


class Uji(Node):
    def __init__(self):
        super().__init__('uji_tahap3')
        self.data = []  # (t, q[3], qd[3], effort[3])
        self.create_subscription(JointState, 'joint_states', self.cb, QoSProfile(depth=5000))
        self.pub = self.create_publisher(Float64MultiArray, 'effort_controller/commands', 10)
        self.tau = np.zeros(3)

    def cb(self, m):
        idx = [m.name.index(n) for n in ('joint1', 'joint2', 'joint3')]
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        ambil = lambda arr: np.array([arr[i] for i in idx]) if len(arr) else np.full(3, np.nan)  # noqa: E731
        self.data.append((t, ambil(m.position), ambil(m.velocity), ambil(m.effort)))

    # ---------------------------------------------------------------- utilitas waktu
    def kirim(self, tau):
        self.tau = np.asarray(tau, float)
        self.pub.publish(Float64MultiArray(data=[float(v) for v in self.tau]))

    def spin_sampai(self, kondisi, batas_wall=60.0):
        t0 = time.time()
        while not kondisi():
            rclpy.spin_once(self, timeout_sec=0.01)
            if time.time() - t0 > batas_wall:
                return False
        return True

    def t_sim(self):
        return self.data[-1][0] if self.data else 0.0

    def tunggu_sim(self, detik):
        t_akhir = self.t_sim() + detik
        self.spin_sampai(lambda: self.t_sim() >= t_akhir, batas_wall=detik * 5 + 5)

    def tunggu_diam(self, ambang=2e-3, lama=0.5, batas=25.0):
        """Tunggu |qd| < ambang di semua sendi selama `lama` detik (waktu sim)."""
        t_mulai = self.t_sim()

        def selesai():
            t = self.t_sim()
            if t - t_mulai > batas:
                return True
            jendela = [d for d in self.data[-int(lama * 1000) - 5:] if d[0] >= t - lama]
            return t - t_mulai > lama and all(np.abs(d[2]).max() < ambang for d in jendela)
        self.spin_sampai(selesai, batas_wall=batas * 5 + 10)
        return self.t_sim() - t_mulai <= batas

    # ---------------------------------------------------------------- manuver
    def ke_lantai(self):
        self.kirim(np.zeros(3))
        self.tunggu_diam(batas=10)

    def naik_ke_q0(self):
        """Ramp torsi gravitasi model dari pose sekarang ke q0, lalu tahan G(q0)."""
        q_mulai = self.data[-1][1].copy()
        q_tujuan = Q0.copy()
        q_tujuan[0] = q_mulai[0]  # G tidak bergantung pada yaw; yaw dibiarkan di tempat
        t_mulai = self.t_sim()
        while True:
            s = min((self.t_sim() - t_mulai) / T_RAMP, 1.0)
            s = s * s * (3 - 2 * s)
            self.kirim(D.gravitasi(q_mulai + s * (q_tujuan - q_mulai)))
            if s >= 1.0:
                break
            self.tunggu_sim(0.01)
        return self.tunggu_diam()

    def dorong(self, tau_baru, jendela):
        """Kirim torsi baru, deteksi onset dari effort di joint_states, rekam setelahnya."""
        n0 = len(self.data)
        target = np.clip(tau_baru, -D.TORSI_MAKS, D.TORSI_MAKS)
        eff_lama = self.data[-1][3]
        # effort di joint_states adalah gaya sendi terukur, bukan salinan perintah
        # (offset ~ +-0.003 N·m), jadi toleransi dibuat relatif terhadap perubahan
        tol = 0.2 * np.abs(target - eff_lama) + 5e-3
        self.kirim(tau_baru)

        def sudah(k):
            return bool((np.abs(self.data[k][3] - target) < tol).all())
        self.spin_sampai(lambda: any(sudah(k) for k in range(n0, len(self.data))), 10)
        i = next(k for k in range(n0, len(self.data)) if sudah(k))
        t_akhir = self.data[i][0] + jendela + 0.01
        self.spin_sampai(lambda: self.t_sim() >= t_akhir, 10)
        return self.data[i - 1], self.data[i:]


def banding_model(sebelum, sesudah, tau, jendela=JENDELA):
    """Integrasi model dari keadaan tepat sebelum onset, bandingkan dengan rekaman.

    Sisa ketidakpastian onset (perintah dibaca di update ros2_control, gaya dipakai di
    langkah fisika berikutnya) dicari dalam 0-3 ms. Jendela dipotong saat model
    memprediksi kontak (validasi fisik) atau kecepatan > 2.9 rad/s (batas 3 rad/s).
    """
    t_ref, q_ref, qd_ref, _ = sebelum
    t = np.array([d[0] for d in sesudah]) - t_ref
    q = np.array([d[1] for d in sesudah])
    tt = np.arange(0.0, jendela + 1e-9, 0.001)
    qm, qdm = D.simulasikan(q_ref, qd_ref, tau, tt)
    potong = next((i for i in range(len(tt))
                   if not V.validasi(qm[i]).aman or np.abs(qdm[i]).max() > 2.9), len(tt))
    t_akhir = tt[max(potong - 1, 1)]
    terbaik = None
    for tunda in np.arange(0.0, 0.0035, 0.001):
        pilih = (t >= tunda) & (t <= tunda + t_akhir)
        if pilih.sum() < 5:
            continue
        q_mod = np.array([np.interp(t[pilih] - tunda, tt, qm[:, j]) for j in range(3)]).T
        galat = np.abs(q[pilih] - q_mod).max(axis=0)
        if terbaik is None or galat.sum() < terbaik['galat'].sum():
            terbaik = dict(tunda=tunda, t_akhir=t_akhir, galat=galat,
                           gerak=np.abs(q_mod - q_ref).max(axis=0), n=int(pilih.sum()),
                           t=t[pilih] - tunda, q=q[pilih], q_mod=q_mod,
                           sebab_potong='kontak/kecepatan' if potong < len(tt) else 'jendela')
    return terbaik


def main():
    rclpy.init()
    u = Uji()
    hasil, lulus = {'q0': Q0.tolist()}, True

    def cek(nama, ok, ket):
        nonlocal lulus
        lulus &= bool(ok)
        print(f'  [{"LULUS" if ok else "GAGAL"}] {nama}: {ket}', flush=True)
        hasil.setdefault('cek', []).append(dict(nama=nama, ok=bool(ok), ket=ket))

    def cek_banding(nama, b):
        ok = all(b['galat'][j] < max(0.1 * b['gerak'][j], 2e-4) for j in range(3))
        cek(nama, ok, f"jendela {b['t_akhir'] * 1000:.0f} ms ({b['n']} sampel, dipotong: "
                      f"{b['sebab_potong']}), tunda {b['tunda'] * 1000:.0f} ms, gerak model "
                      f"{np.round(b['gerak'], 4)} rad, galat maks {np.round(b['galat'], 5)} rad")

    # ---- A
    print('A. joint_states dan gravitasi saat torsi nol', flush=True)
    ok = u.spin_sampai(lambda: len(u.data) > 2000 and u.pub.get_subscription_count() > 0, 60)
    cek('joint_states terbaca', ok, f'{len(u.data)} pesan, sendi joint1..joint3')
    dt = np.diff([d[0] for d in u.data[-1000:]])
    cek('laju joint_states', abs(1 / dt.mean() - 1000) < 50, f'{1 / dt.mean():.0f} Hz (waktu sim)')
    q_awal = u.data[0][1]
    u.tunggu_diam(batas=10)
    q_jatuh = u.data[-1][1].copy()
    v = V.validasi(q_jatuh)
    cek('lengan jatuh karena gravitasi (torsi 0, mulai q = 0)', q_jatuh[1] < -0.2,
        f'q pertama terbaca {np.round(q_awal, 3)}, diam di {np.round(q_jatuh, 3)}; '
        f'z terendah link3 {v.z_min["link3"] * 1000:+.1f} mm (bertumpu di lantai)')
    hasil['A'] = dict(q_awal=q_awal, q_jatuh=q_jatuh, z_min=v.z_min)

    # ---- B
    print('B. setimbang statis tau = G_model(q0), dicapai dengan ramp', flush=True)
    diam = u.naik_ke_q0()
    tau_tahan = D.gravitasi(Q0)
    q_eq = np.mean([d[1] for d in u.data[-200:]], axis=0)
    sisa = tau_tahan - D.gravitasi(q_eq)
    cek('lengan diam di dekat q0', diam and np.abs(q_eq[1:] - Q0[1:]).max() < 0.02,
        f'q_eq = {np.round(q_eq, 4)} vs q0 = {Q0}; selisih pitch {np.round((q_eq - Q0)[1:], 4)} rad')
    cek('sisa torsi gravitasi tau - G_model(q_eq)', np.abs(sisa[1:]).max() < 2e-3,
        f'{np.round(sisa[1:] * 1000, 3)} mN·m (tau = G(q0) = {np.round(tau_tahan[1:], 4)} N·m)')
    hasil['B'] = dict(tau=tau_tahan, q_eq=q_eq, sisa=sisa)

    # ---- C
    print('C. jatuh bebas dari q0 (torsi 0) vs model', flush=True)
    sebelum, sesudah = u.dorong(np.zeros(3), JENDELA)
    b = banding_model(sebelum, sesudah, np.zeros(3))
    b.update(nama='jatuh_bebas', tau=np.zeros(3), q0=sebelum[1])
    cek('q2 turun', b['q'][-1][1] < b['q0'][1] - 0.005, f"q2 {b['q0'][1]:+.4f} -> {b['q'][-1][1]:+.4f}")
    cek_banding('jatuh bebas cocok model (galat < 10% gerak)', b)
    hasil['C'] = b
    u.ke_lantai()

    # ---- D
    print('D. arah torsi tiap sendi (tau = G(q0) +- delta)', flush=True)
    hasil['D'] = []
    for j in range(3):
        for s in (+1, -1):
            u.naik_ke_q0()
            dtau = np.zeros(3)
            dtau[j] = s * DELTA[j]
            tau = D.gravitasi(Q0) + dtau
            sebelum, sesudah = u.dorong(tau, JENDELA)
            b = banding_model(sebelum, sesudah, tau)
            b.update(nama=f'joint{j + 1} {s * DELTA[j]:+.2f} Nm', tau=tau, q0=sebelum[1])
            dq = b['q'][-1][j] - b['q0'][j]
            cek(f'joint{j + 1} {s * DELTA[j]:+.2f} N·m: arah gerak', np.sign(dq) == s,
                f'dq{j + 1} = {dq:+.5f} rad dalam {b["t_akhir"] * 1000:.0f} ms')
            cek_banding(f'joint{j + 1} {s * DELTA[j]:+.2f} N·m: cocok model', b)
            hasil['D'].append(b)
            u.ke_lantai()

    # ---- E
    print('E. batas torsi 5 N·m dan batas kecepatan 3 rad/s (joint1)', flush=True)
    u.naik_ke_q0()
    tau_e = D.gravitasi(Q0) + np.array([6.0, 0, 0])
    sebelum, sesudah = u.dorong(tau_e, 0.03)
    u.kirim(D.gravitasi(Q0))
    t = np.array([d[0] for d in sesudah]) - sebelum[0]
    q1 = np.array([d[1][0] for d in sesudah]) - sebelum[1][0]
    qd1 = np.array([d[2][0] for d in sesudah])
    eff1 = np.array([d[3][0] for d in sesudah])
    I11 = D.matriks_inersia(sebelum[1])[0, 0]
    # q1 = 0.5 a (t - t0)^2 pada 8 ms pertama (kecepatan masih < 3 rad/s)
    terbaik = None
    for t0 in np.arange(-0.001, 0.0035, 0.0005):
        m = (t > t0) & (t <= t0 + 0.008)
        x = 0.5 * (t[m] - t0) ** 2
        a = float(x @ q1[m] / (x @ x))
        r = float(np.abs(q1[m] - a * x).max())
        if terbaik is None or r < terbaik[2]:
            terbaik = (t0, a, r)
    a_ukur = terbaik[1]
    a5, a6 = 5.0 / I11, 6.0 / I11
    cek('perintah 6 N·m dipotong menjadi 5 N·m', abs(a_ukur - a5) < 0.1 * a5,
        f'effort terbaca {eff1.max():.3f} N·m; percepatan q1 terukur {a_ukur:.1f} rad/s^2, '
        f'model 5 N·m {a5:.1f}, model 6 N·m {a6:.1f}')
    cek('kecepatan dibatasi 3 rad/s', abs(np.abs(qd1).max() - 3.0) < 0.05,
        f'|qd1| maks {np.abs(qd1).max():.3f} rad/s (tanpa batas akan mencapai '
        f'{a5 * (t[-1] - terbaik[0]):.1f} rad/s)')
    hasil['E'] = dict(a_ukur=a_ukur, a5=a5, a6=a6, qd_maks=float(np.abs(qd1).max()),
                      eff_maks=float(eff1.max()))
    u.ke_lantai()

    # ---- F
    print('F. stabilitas: torsi 0 selama 10 s', flush=True)
    u.kirim(np.zeros(3))
    n0 = len(u.data)
    u.tunggu_sim(10.0)
    rek = u.data[n0:]
    q = np.array([d[1] for d in rek])
    qd = np.array([d[2] for d in rek])
    lo = np.array([b[0] for b in K.BATAS]) - 0.05
    hi = np.array([b[1] for b in K.BATAS]) + 0.05
    cek('tidak ada NaN/inf', np.isfinite(q).all() and np.isfinite(qd).all(), f'{len(rek)} sampel')
    cek('|qd| tidak meledak', np.abs(qd).max() < 3.5, f'|qd| maks {np.abs(qd).max():.2e} rad/s')
    cek('dalam batas sendi (+-0.05 rad)', ((q >= lo) & (q <= hi)).all(),
        f'q min {np.round(q.min(axis=0), 3)}, maks {np.round(q.max(axis=0), 3)}')
    akhir = np.abs(qd[-1000:]).max()
    cek('diam di akhir', akhir < 5e-3, f'|qd| maks 1 s terakhir {akhir:.1e} rad/s, q akhir {np.round(q[-1], 3)}')
    hasil['F'] = dict(qd_maks=float(np.abs(qd).max()), q_akhir=q[-1], qd_akhir=float(akhir))

    simpan(hasil)
    u.destroy_node()
    rclpy.shutdown()
    print('SEMUA LULUS' if lulus else 'ADA YANG GAGAL')
    sys.exit(0 if lulus else 1)


def simpan(hasil):
    os.makedirs(OUT, exist_ok=True)

    def bersih(x):
        if isinstance(x, dict):
            return {k: bersih(v) for k, v in x.items()}
        if isinstance(x, (list, tuple)):
            return [bersih(v) for v in x]
        if isinstance(x, np.ndarray):
            return x.tolist()
        if isinstance(x, (np.floating, np.integer, np.bool_)):
            return x.item()
        return x
    with open(os.path.join(OUT, 'hasil.json'), 'w') as f:
        json.dump(bersih(hasil), f, indent=1)
    gambar(hasil)


def gambar(hasil):
    """Plot dq = q - q(awal) dalam mrad; rentang sumbu minimum 1 mrad supaya
    sendi yang praktis diam tidak tampil sebagai derau pembulatan."""
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        return
    uji = [hasil['C']] + hasil['D']
    fig, ax = plt.subplots(len(uji), 3, figsize=(12, 1.9 * len(uji)), sharex=False)
    for i, b in enumerate(uji):
        t = np.asarray(b['t']) * 1000
        q, qm = np.asarray(b['q']), np.asarray(b['q_mod'])
        for j in range(3):
            a = ax[i, j]
            dm = (qm[:, j] - qm[0, j]) * 1000
            dg = (q[:, j] - qm[0, j]) * 1000
            a.plot(t, dm, color='#9a9a9a', lw=3.5, label='model')
            a.plot(t, dg, color='#1f6fd1', lw=1.3, label='Gazebo')
            lo, hi = min(dm.min(), dg.min()), max(dm.max(), dg.max())
            if hi - lo < 1.0:
                c = 0.5 * (hi + lo)
                a.set_ylim(c - 0.6, c + 0.6)
            a.ticklabel_format(axis='y', useOffset=False, style='plain')
            a.tick_params(labelsize=7)
            if j == 0:
                a.set_ylabel(b['nama'], fontsize=8)
            if i == 0:
                a.set_title(f'Δq{j + 1} (mrad)', fontsize=9)
            if i == len(uji) - 1:
                a.set_xlabel('t sejak torsi berubah (ms)', fontsize=8)
    ax[0, 0].legend(fontsize=7)
    fig.suptitle('Tahap 3: respons Gazebo vs model dinamika (torsi open-loop), Δq relatif ke keadaan awal',
                 fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, 'banding_model.png'), dpi=110)

if __name__ == '__main__':
    main()
