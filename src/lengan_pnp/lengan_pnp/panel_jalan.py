"""Runner mode panel kontrol (HMI): `ros2 run lengan_pnp konveyor --panel [--otomatis] [...]`.

Rancangan beku: docs/hmi_rancangan.md (tag `hmi-rancangan-beku`). Lengan dan konveyor dikendalikan sendiri-sendiri
dari panel (tombol gz-gui, `gz topic -p -t /panel/perintah`, atau skenario uji). Semua logika di sini; mesin keadaan
murni di `panel.py`.

Lengan: segmen beku produksi (antar_misi / produksi), dikomit tepat waktu (LA sebelum dimulai) sebagai satu pesan
JointTrajectory berawalan identik sejak batas segmen terakhir yang sudah dimulai. ESTOP = awalan sampai t_e lalu tahan
q_ref(t_e) dengan kecepatan referensi nol. Lanjut = segmen jembatan diam-ke-diam ke akhir segmen terpotong.

Konveyor: model kubus di runner + kejadian plugin G2 (pindah, gerak, putar) dikirim tepat waktu lewat berkas perintah;
ESTOP = `jeda` / `lanjut` plugin (semua kejadian konveyor ditunda dan digeser).

Waktu: t = waktu kontroler (log); kejadian plugin memakai waktu simulasi = t + MI.OFFSET_T.
"""
from __future__ import annotations

import csv
import json
import math
import os
import signal
import time
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml

from lengan_eksperimen import jalankan as J
from lengan_eksperimen import skenario as S
from lengan_kinematika import dinamika as DN
from lengan_kinematika import kinematika as KN
from lengan_kinematika import skala as SK
from lengan_kinematika import trajektori as T
from lengan_kinematika import validasi as VL
from lengan_pnp import antar_misi as AM
from lengan_pnp import gripper as GR
from lengan_pnp import konveyor as KV
from lengan_pnp import misi as MI
from lengan_pnp import panel as PN
from lengan_pnp import produksi as P
from lengan_pnp import produksi_jalan as PJ

LA = 0.15                      # s, komit tepat waktu (H8)
MARGIN = 0.05                  # s, margin latensi perintah (rem, jeda, lampu)
PERIODE = 0.02                 # s, siklus runner
OFF = MI.OFFSET_T
TOPIK_PERINTAH = '/panel/perintah'
TOPIK_STATUS = '/panel/status'
BEBAS_DT = P.BEBAS_KELUAR / KV.V_SABUK + 0.1     # pad letak bebas setelah kubus sebelumnya mulai bergerak
ISIAN = ('tunggu', 'tahan_', 'estop_tahan')        # label segmen isian (tahan menunggu), dibuat ulang saat komit
# Rem darurat lengan. Bawaan T_REM = 0: rancangan beku (H5): referensi q(t_e) dengan kecepatan/percepatan
# kuintik, lalu diam 1 ms kemudian. T_REM > 0 (hanya lewat LENGAN_T_REM, H20 ditolak): perlambatan sepanjang jalur
# dalam T_REM detik, skala waktu sigma = 1 - 10u^3 + 15u^4 - 6u^5, lalu ditahan.
T_REM = float(os.environ.get('LENGAN_T_REM', '0'))
DT_REM = 0.005                 # s, jarak titik perlambatan (kontroler menginterpolasi kuintik di antaranya)
KEDIP = 0.5                    # s, setengah periode kedip tombol E-stop pagar saat ESTOP (H8, visual saja)
VISUAL_ESTOP = 'estop_jamur'   # visual jamur tombol E-stop (tampilan._estop)
BATAS_BATAL_LEPAS = 0.04                         # s, pelepasan yang pindah-nya < sekarang + ini dianggap sudah lepas
# Amandemen 1. Jembatan lanjut dan jalur batal misi = sub-jalur garis segmen yang sudah diperiksa sebelum run, dengan
# kecepatan <= V_MAKS dan percepatan <= batas R4 (aman tanpa menunggu); AM.periksa penuh tetap dijalankan di latar
# (audit, N_AUDIT proses hangat, potongan berselang) dan audit gagal => ESTOP otomatis (H34, H35).
N_AUDIT = 6
A_PUNCAK = 10.0 / math.sqrt(3.0)                 # puncak |s''| kuintik henti-ke-henti, s = 10u^3 - 15u^4 + 6u^5
V_PUNCAK = 1.875                                 # puncak |s'|
TOL_GARIS = 1e-7                                 # rad, titik dianggap pada garis segmen teruji
F_JERK = 0.8                                     # jerk puncak jembatan/batal <= F_JERK x segmen induk (H38, H39)


def ceil_ms(t: float) -> float:
    return math.ceil(round(t * 1000, 6)) / 1000


# ------------------------------------------------------------------ segmen dikomit
@dataclass
class Spec:
    seg: AM.Segmen
    k: int = -1
    ev: list = field(default_factory=list)     # (jenis, dt relatif awal segmen, dict medan Kejadian)


@dataclass
class Komit:
    spec: Spec
    t0: float
    rem: tuple | None = None                   # (t_e, q_diam, titik [(t, q, qd, qdd)]) bila dipotong rem darurat

    @property
    def t1(self) -> float:
        return round(self.rem[2][-1][0] + 0.001, 6) if self.rem else round(self.t0 + self.spec.seg.durasi, 6)

    @property
    def label(self) -> str:
        return self.spec.seg.label

    @property
    def q_akhir(self) -> np.ndarray:
        return self.rem[1] if self.rem else self.spec.seg.q1


@dataclass
class Kubus:
    nama: str
    lingkar: str
    slot: tuple
    status: str = 'parkir'          # parkir | masuk | dibawa | keluar_pad | keluar
    sabuk: str = ''
    t_ada: float = 0.0
    t_pindah: float = math.nan
    t_siap: float = math.nan
    putar_selesai: bool = False
    t_putar_selesai: float = math.nan
    t_gerak_keluar: float = math.nan
    t_parkir: float = math.nan
    transfer: int = -1


def titik_rem(traj, s0: float, t_e: float, durasi: float, t_rem: float = None, dt: float = DT_REM) -> list:
    """Titik referensi perlambatan sepanjang jalur segmen (rest-to-rest) mulai posisi waktu s0 pada t_e.
    tau(t) = s0 + T int sigma; qd = q'(tau) sigma; qdd = q''(tau) sigma^2 + q'(tau) sigma'. Bila tau mencapai akhir
    segmen, q' = q'' = 0 sehingga titik berhenti tepat di q1. Titik terakhir: kecepatan dan percepatan nol."""
    t_rem = T_REM if t_rem is None else t_rem
    if t_rem <= 0:
        q, qd, qdd = traj.sampel(s0)
        return [(round(t_e, 6), q[0].copy(), qd[0].copy(), qdd[0].copy())]
    n = max(1, int(round(t_rem / dt)))
    out = []
    for i in range(n + 1):
        u = i / n
        sig = 1 - 10 * u ** 3 + 15 * u ** 4 - 6 * u ** 5
        dsig = (-30 * u ** 2 + 60 * u ** 3 - 30 * u ** 4) / t_rem
        tau = s0 + t_rem * (u - 2.5 * u ** 4 + 3 * u ** 5 - u ** 6)
        if tau >= durasi:
            tau, sig, dsig = durasi, 0.0, 0.0
        q, qd, qdd = traj.sampel(tau)
        if i == n:
            sig = dsig = 0.0
        out.append((round(t_e + i * t_rem / n, 6), q[0].copy(), qd[0] * sig, qdd[0] * sig ** 2 + qd[0] * dsig))
        if tau >= durasi:
            break
    return out


def segmen_garis(q0, q1, label: str, bawa: bool = False) -> AM.Segmen:
    """Segmen kuintik henti-ke-henti q0 -> q1: durasi aturan produksi (puncak kecepatan <= V_MAKS, T.durasi_segmen)
    diperpanjang bila perlu agar puncak percepatan <= batas R4 (amandemen 1, H34)."""
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    dq = np.abs(q1 - q0)
    d_v = T.durasi_segmen(q0, q1, S.V_MAKS)
    d_a = math.sqrt(float((A_PUNCAK * dq / AM.batas_percepatan()).max()))
    return AM.Segmen(q0.copy(), q1.copy(), ceil_ms(max(d_v, d_a)), 'gerak', label, bawa)


def pada_garis(q, a, b, tol: float = TOL_GARIS):
    """Parameter lambda in [0, 1] bila q terletak pada ruas garis a-b di ruang sendi (jarak <= tol), selain itu None."""
    q, a, b = (np.asarray(x, float) for x in (q, a, b))
    v = b - a
    n2 = float(v @ v)
    if n2 < 1e-18:
        return 0.0 if np.linalg.norm(q - a) <= tol else None
    lam = float((q - a) @ v / n2)
    if lam < -1e-9 or lam > 1 + 1e-9:
        return None
    return lam if np.linalg.norm(q - (a + lam * v)) <= tol else None


# ------------------------------------------------------------------ audit latar (potongan berselang, H35)
def _audit_bagian(arg):
    """Satu potongan AM.periksa: titik waktu indeks i, i+n, ... (validasi 1 ms dan celah). Hasil digabung
    `gabung_audit` identik dengan AM.periksa utuh (diuji pytest)."""
    titik, jenis, bawa, beban, rel, i, n = arg
    traj = T.Trajektori([T.Titik(t, np.asarray(q, float), np.asarray(qd, float), np.asarray(qdd, float))
                         for t, q, qd, qdd in titik])
    t = np.arange(0.0, traj.durasi + 0.5e-3, 1e-3)[i::n]
    pel, z_min, c_kolom, tau_m = [], np.inf, np.inf, np.zeros(3)
    vm, am = np.zeros(3), np.zeros(3)
    if len(t):
        q, qd, qdd = traj.sampel(t)
        for j in range(len(t)):
            if not KN.dalam_batas(q[j]):
                pel.append(f't={t[j]:.3f}: di luar batas sendi')
            h = VL.validasi(q[j], 0.0)
            z_min = min(z_min, min(h.z_min.values()))
            c_kolom = min(c_kolom, h.celah_kolom)
            if not h.aman:
                pel.append(f't={t[j]:.3f}: {h}')
            tau = DN.matriks_inersia(q[j], beban) @ qdd[j] + DN.coriolis(q[j], qd[j], beban) \
                + DN.B_SENDI * qd[j] + DN.gravitasi(q[j], beban)
            tau_m = np.maximum(tau_m, np.abs(tau))
        vm, am = np.abs(qd).max(axis=0), np.abs(qdd).max(axis=0)
    dt_c = 0.004 * SK.faktor('waktu')
    ts = (np.arange(0.0, traj.durasi + 0.5 * dt_c, dt_c) if jenis == 'gerak' else np.array([0.0]))[i::n]
    celah = {}
    if len(ts):
        qs, _, _ = traj.sampel(ts)
        kotak = AM.kotak_rintangan()
        for qi in qs:
            for k, v in AM.celah_pose(qi, rel if bawa else None, kotak).items():
                celah[k] = min(celah.get(k, np.inf), v)
    return {'pel': pel, 'z_min': z_min, 'celah_kolom': c_kolom, 'vm': vm, 'tau': tau_m, 'am': am, 'celah': celah}


def gabung_audit(bagian: list):
    """Gabungan potongan menjadi hasil setara AM.periksa (aman, v_maks, a_maks, tau_maks, celah, pelanggaran)."""
    from types import SimpleNamespace
    pel = [x for b in bagian for x in b['pel']]
    vm = np.max([b['vm'] for b in bagian], axis=0)
    tau = np.max([b['tau'] for b in bagian], axis=0)
    am = np.max([b['am'] for b in bagian], axis=0)
    celah = {}
    for b in bagian:
        for k, v in b['celah'].items():
            celah[k] = min(celah.get(k, np.inf), v)
    if (vm > SK.KECEPATAN_MAKS).any():
        pel.append(f'kecepatan referensi {np.round(vm, 3)} > {SK.KECEPATAN_MAKS} rad/s')
    if (tau > DN.TORSI_MAKS).any():
        pel.append(f'torsi model {np.round(tau, 3)} > {DN.TORSI_MAKS} N·m')
    if celah['link'] < AM.CELAH or celah['gripper'] < AM.CELAH:
        pel.append(f'celah rintangan {celah} < {AM.CELAH}')
    if 'objek_sabuk' in celah and (celah['objek_sabuk'] < AM.CELAH_OBJEK_SABUK or celah['objek_lain'] < AM.CELAH):
        pel.append(f'celah objek dibawa {celah}')
    return SimpleNamespace(aman=not pel, v_maks=vm, a_maks=am, tau_maks=tau, celah=celah, pelanggaran=pel)


def _titik_seg(seg: AM.Segmen) -> list:
    z = [0.0, 0.0, 0.0]
    return [(0.0, list(seg.q0), z, z), (seg.durasi, list(seg.q1), z, z)]


def _hangat(_):
    return os.getpid()


# ------------------------------------------------------------------ runner
class RunnerPanel:
    def __init__(self, a, folder: Path, perintah: PJ.Perintah, rek, kirim_status, log_panel, n_maks):
        self.a = a
        self.folder = folder
        self.pp = perintah
        self.rek = rek
        self.kirim_status = kirim_status
        self.wlog = log_panel
        self.n_maks = n_maks
        self.massa = a.massa[-1]
        self.pn = PN.Panel()
        self.pm = AM.Pemeriksa(self.massa + GR.massa_total())
        self.komit: list[Komit] = []
        self.t_akhir_kirim = -1.0
        self.q_tahan = S.HOME.copy()
        self.k = 0                      # transfer berikut / berjalan
        self.posisi = 'home'            # ujung komit: home | atas_ambil | atas_letak_bawa | atas_letak | pulang
        self.henti = False
        self.rem_aktif = None           # dict: komit terpotong + sisa spec langkah
        self.tunggu = None              # (alasan, t mulai) saat lengan menunggu syarat
        self.transfer: dict[int, dict] = {}
        self.transfer_selesai: list[dict] = []
        self.jadwal_internal: list = []  # (t, sub, nama)
        self.menara_akhir = P.MENARA_AWAL
        # konveyor
        self.kubus = {P.nama_kubus(L, i): Kubus(P.nama_kubus(L, i), L, P.slot_parkir(L, i))
                      for L in P.LINGKAR for i in range(P.P_KOLAM)}
        self.kolam = {L: deque(P.nama_kubus(L, i) for i in range(P.P_KOLAM)) for L in P.LINGKAR}
        self.t_lepas_akhir = {b: -math.inf for b, _ in P.LINGKAR.values()}
        self.t_kosong = {b: -math.inf for b, _ in P.LINGKAR.values()}   # sabuk masuk kosong sejak
        self.n_lepas = {b: 0 for b, _ in P.LINGKAR.values()}
        self.beku = None                # t_jeda (waktu kontroler) saat konveyor beku
        self.kj_dibaca = 0
        self.f_kj = None
        self.exe = None
        self.lanjut_tunda = False
        self.kedip_t = None             # waktu kejadian kedip E-stop berikutnya (None = padam)
        self.kedip_x = 1
        self.kj = []
        self.peristiwa = []
        self.selesai_alasan = None
        self.t_home_akhir = None
        self.garis: list = []               # (q0, q1, bawa, durasi) segmen diperiksa sebelum run (amandemen 1)
        self.audit: list = []               # dict: label, t0, t1, futures, hasil
        self.node_batal = None              # node tujuan segmen batal_k yang sedang berjalan
        self.n_audit_gagal = 0

    # -------------------------------------------------------------- utilitas
    @property
    def now(self) -> float:
        return self.rek.t

    def catat(self, sumber, h: PN.Hasil | None = None, teks=''):
        t = self.now
        if h is not None:
            self.wlog.writerow([f'{t:.4f}', f'{time.time():.3f}', sumber, h.perintah, h.subsistem, int(h.diterima),
                                h.dari, h.ke, '+'.join(h.aksi), h.alasan])
        else:
            self.wlog.writerow([f'{t:.4f}', f'{time.time():.3f}', sumber, teks, '-', 1, '', '', '', ''])
        self.kirim_status(self.status())

    def status(self) -> dict:
        return {'t': round(self.now, 3), 'lengan': self.pn.lengan, 'konveyor': self.pn.konveyor,
                'transfer_selesai': len(self.transfer_selesai), 'transfer_berikut': self.k,
                'menunggu': self.tunggu[0] if self.tunggu else '',
                'menara': ['hijau', 'kuning', 'merah'][self.pn.menara()],
                'pesan': self.peristiwa[-1] if self.peristiwa else ''}

    def tambah(self, kej: list):
        self.pp.kirim([e.teks() for e in kej])

    def perbarui_estop(self):
        """H8: tombol E-stop pagar berkedip (0,5 s) selama subsistem mana pun ESTOP; padam setelah reset."""
        aktif = PN.ESTOP in (self.pn.lengan, self.pn.konveyor)
        now = self.now
        if aktif:
            if self.kedip_t is None:
                self.kedip_t, self.kedip_x = ceil_ms(now + MARGIN), 1
            kirim = []
            while self.kedip_t <= now + 1.0:
                kirim.append(P.Kejadian('lampu', 'estop', self.kedip_t + OFF, x=float(self.kedip_x)).teks())
                self.kedip_t, self.kedip_x = round(self.kedip_t + KEDIP, 6), 1 - self.kedip_x
            if kirim:
                self.pp.kirim(kirim)
        elif self.kedip_t is not None:
            t = ceil_ms(now + MARGIN)
            self.pp.kirim([f'batal_pilih lampu estop {t + OFF - 1e-6!r}',
                           P.Kejadian('lampu', 'estop', t + OFF, x=0.0).teks()])
            self.kedip_t = None

    def perbarui_menara(self, t: float):
        """Lampu menara: batalkan kejadian lampu sejak t, kirim warna keadaan sekarang pada t, lalu warna setiap
        kejadian internal lengan terjadwal (simulasi mesin keadaan) pada waktunya."""
        t = ceil_ms(t)
        sim = PN.Panel(lengan=self.pn.lengan)
        kej = [P.Kejadian('lampu', 'menara', t + OFF, x=float(sim.menara()))]
        for t_j, s_j, n_j in sorted(self.jadwal_internal):
            if s_j == 'lengan' and sim.kejadian('lengan', n_j, t_j).diterima:
                kej.append(P.Kejadian('lampu', 'menara', max(t_j, t) + OFF, x=float(sim.menara())))
        self.pp.kirim([f'batal_pilih lampu menara {t + OFF - 1e-6!r}'] + [e.teks() for e in kej])
        self.menara_akhir = self.pn.menara()

    # -------------------------------------------------------------- perintah panel
    def perintah(self, teks: str, sumber: str):
        mj = True
        if str(teks).strip().lower() == 'lengan_stop':
            mj = self.menjepit(ceil_ms(self.now + MARGIN))
        hasil = self.pn.perintah(teks, self.now, menjepit=mj)
        for h in hasil:
            self.catat(sumber, h)
            if not h.diterima:
                continue
            for aksi in h.aksi:
                getattr(self, f'_{h.subsistem}_{aksi}')()
            if h.subsistem == 'lengan':
                self.perbarui_menara(self.now + MARGIN)

    # lengan
    def _lengan_mulai(self):
        self.henti = False

    def _lengan_batal_henti(self):
        self.henti = False
        self.jadwal_internal = [j for j in self.jadwal_internal if j[2] != 'tiba_home']

    def terjadwal(self, nama) -> bool:
        return any(j[2] == nama for j in self.jadwal_internal)

    def _lengan_henti_bertahap(self):
        self.henti = True

    # -------------------------------------------------------------- Stop hibrida (amandemen 1, K-H10)
    def menjepit(self, t_c: float) -> bool:
        """Batas beku A1.3: menjepit bila lekat kubus transfer berjalan sudah tercatat berhasil atau terjadwal
        <= t_c (= t_cmd + MARGIN). Membawa / sesudah melepas (posisi atas_letak) dan pulang: perilaku lama."""
        if self.posisi in ('atas_letak', 'pulang', 'home'):
            return True
        if self.posisi == 'atas_ambil':
            return False
        k = self.k
        nm = self.transfer.get(k, {}).get('kubus', '')
        if not nm:
            return False
        kb = self.kubus.get(nm)
        if self.sudah('lekat', nm, k) or (kb is not None and kb.status == 'dibawa'):
            return True
        if self.rem_aktif is not None:
            return False                                 # rem membatalkan lekat yang belum terjadi
        for c in self.komit:
            if c.label == f'diam_ambil_{k}' and not c.rem:
                if any(j == 'lekat' and c.t0 + dt <= t_c + 1e-9 for j, dt, _ in c.spec.ev):
                    return True
        return False

    def _lengan_batal_misi(self):
        """Gripper belum menjepit: batalkan misi k, lekat dibatalkan, lengan langsung pulang lewat garis teruji."""
        t_c = ceil_ms(self.now + MARGIN)
        k = self.k
        nm = self.transfer.get(k, {}).get('kubus', '')
        if nm:
            self.pp.kirim([f'batal_pilih lekat {nm} {t_c + OFF - 1e-6!r}'])
        self.jadwal_internal = [j for j in self.jadwal_internal if j[1] != 'lengan']
        self.tunggu = None
        if self.rem_aktif is not None:                   # dari TAHAN: pulang dari titik beku
            r = self.rem_aktif
            self.rem_aktif = None
            self.lanjut_tunda = False
            q_s = r['q'].copy()
            c = r['terpotong']
            lab = c.label if c is not None else (r['sisa'][0].seg.label if r['sisa'] else
                                                  (self.komit[-1].label if self.komit else 'tunggu'))
            t_mulai = max(self.t_ujung, t_c)
        else:
            q_s, lab, t_mulai = self.potong_untuk_batal(t_c)
        self.transfer.pop(k, None)
        kb = self.kubus.get(nm) if nm else None
        if kb is not None and kb.transfer == k:
            kb.transfer = -1
        self.henti = True
        self.posisi = 'pulang'
        specs = self.rute_batal(q_s, lab, k)
        if specs:
            self.komit_spec(specs, t_mulai)
        else:
            self.kirim_traj()
        self.jadwal('lengan', 'tiba_home', self.t_ujung)
        self.peristiwa.append(f'batal misi {k} dari {lab} (t_c={t_c:.3f})')
        self.catat('runner', teks=f'batal misi {k} dari {lab} t_c={t_c:.4f}')

    def potong_untuk_batal(self, t_c: float):
        """Potong komit pada t_c: segmen gerak diperlambat sepanjang jalurnya (<= 0,9 R4), tahan berhenti di tempat.
        Mengembalikan (q diam, label garis, waktu mulai jalur pulang)."""
        j = next((i for i, c in enumerate(self.komit) if c.t0 <= t_c < c.t1 - 1e-9), None)
        if j is None:
            self.komit = [c for c in self.komit if c.t0 < t_c - 1e-9]
            self.kirim_traj()
            lab = self.komit[-1].label if self.komit else 'tunggu'
            return self.q_ujung.copy(), lab, max(self.t_ujung, t_c)
        c = self.komit[j]
        lab = c.label
        if c.label.startswith(ISIAN) and j + 1 < len(self.komit):
            lab = self.komit[j + 1].label                # garis segmen sesudah isian (q isian = awal garis itu)
        self.komit = self.komit[:j + 1]
        s0 = round(t_c - c.t0, 6)
        if c.spec.seg.jenis == 'gerak' and s0 > 0 and c.rem is None:
            titik = self.rem_jalur(c, s0, t_c)
            c.rem = (t_c, titik[-1][1].copy(), titik)
            self.mulai_audit(f'perlambatan {c.label}',
                             [(0.0, list(titik[0][1]), list(titik[0][2]), list(titik[0][3]))]
                             + [(round(t - t_c, 6), list(q), list(qd), list(qdd)) for t, q, qd, qdd in titik[1:]],
                             'gerak', c.spec.seg.bawa, c.spec.k, t_c, c.t1)
        elif c.rem is None:
            q0 = c.spec.seg.q0.copy()
            c.rem = (t_c, q0, [(t_c, q0, np.zeros(3), np.zeros(3))])
        self.kirim_traj()
        return c.q_akhir.copy(), lab, c.t1

    def rem_jalur(self, c: Komit, s0: float, t_c: float) -> list:
        """Titik perlambatan sepanjang jalur (titik_rem) dengan T terkecil sehingga |qdd| titik <= 0,9 batas R4."""
        traj = c.spec.seg.trajektori()
        _, qd, _ = traj.sampel(s0)
        a_lim = AM.batas_percepatan()
        # mulai dari batas bawah (suku qd·sigma' saja, puncak 1,875 |qd| / T <= 0,9 R4), naik 10 % sampai lolos (H40)
        t_r = max(0.2, float((V_PUNCAK * np.abs(qd[0]) / (0.9 * a_lim)).max()))
        titik = []
        for _ in range(40):
            t_r = math.ceil(round(t_r / DT_REM, 6)) * DT_REM
            titik = titik_rem(traj, s0, t_c, c.spec.seg.durasi, t_rem=t_r)
            if (np.max([np.abs(x[3]) for x in titik], axis=0) <= 0.9 * a_lim).all():
                break
            t_r *= 1.1
        return titik

    def node_garis(self, lab: str, k: int, q_s):
        """Titik awal garis teruji tempat q_s berada (tujuan mundur), menurut label segmen."""
        if lab.startswith('batal_') and self.node_batal is not None:
            return self.node_batal.copy()
        if lab.startswith('dari_home_'):
            return S.HOME.copy()
        if lab.startswith('jalur_a_') and k >= 1:
            return AM.q_stasiun(KV.siklus(k - 1)[1], True)
        if lab.startswith(('turun_ambil_', 'diam_ambil_', 'tahan_ambil_')):
            return AM.q_stasiun(KV.siklus(k)[0], True)
        return np.asarray(q_s, float).copy()

    def rute_batal(self, q_s, lab: str, k: int) -> list:
        """Mundur sepanjang garis ke node (HOME / atas stasiun), lalu ke_home dari node (segmen teruji sebelum run).
        Bila syarat analitik tidak terpenuhi (tidak terjadi pada segmen produksi): satu segmen langsung ke HOME
        diperiksa penuh lebih dulu (cadangan, dicatat)."""
        q_s = np.asarray(q_s, float)
        node = self.node_garis(lab, k, q_s)
        specs = []
        if np.abs(q_s - node).max() > 1e-9:
            sg = self.segmen_sub(q_s, node, f'batal_{k}')
            if not self.aman_analitik(sg):
                return self.rute_cadangan(q_s, k, f'{lab}: batal tidak analitik')
            specs.append(Spec(sg, -1))
            self.mulai_audit(sg.label, _titik_seg(sg), 'gerak', False, -1, self.t_ujung, math.inf)
        self.node_batal = node.copy()
        if np.abs(node - S.HOME).max() > 1e-9:
            hp = AM.gerak(node, S.HOME, label='ke_home')
            if not self.sub_jalur(node, S.HOME, False):
                return self.rute_cadangan(q_s, k, f'{lab}: node tanpa ke_home teruji')
            specs.append(Spec(hp))
        return specs

    def rute_cadangan(self, q_s, k: int, alasan: str) -> list:
        self.catat('runner', teks=f'batal cadangan ({alasan}): periksa penuh segmen langsung ke HOME')
        sg = segmen_garis(q_s, S.HOME, f'batal_{k}')
        h = AM.periksa(sg, self.pm.beban)
        self.node_batal = S.HOME.copy()
        if not h.aman:
            self.catat('runner', teks=f'batal cadangan tidak aman: {h.pelanggaran[:2]}; lengan ditahan')
            return []
        return [Spec(sg, -1)]

    def _lengan_rem(self):
        self.rem(self.now + MARGIN)

    def _lengan_buka(self):
        pass

    def _lengan_lanjut(self):
        if self.pn.lengan == PN.JALAN:
            self.henti = False           # Start dari TAHAN membatalkan niat berhenti sebelum ESTOP (uji acak 3037)
        self.lanjut_rem()

    # konveyor
    def _konveyor_mulai(self):
        pass

    def _konveyor_kuras(self):
        self.batal_pelepasan()

    def _konveyor_rem(self):
        if self.beku is None:
            self.beku = ceil_ms(self.now + MARGIN)
            self.pp.kirim([f'jeda {self.beku + OFF!r}'])
            self.potong_letak_bila_beku()

    def _konveyor_buka(self):
        pass

    def _konveyor_lanjut(self):
        if self.beku is None:
            return
        t_l = ceil_ms(self.now + MARGIN)
        d = round(t_l - self.beku, 6)
        self.pp.kirim([f'lanjut {t_l + OFF!r}'])
        for kb in self.kubus.values():
            for nm in ('t_pindah', 't_siap', 't_gerak_keluar', 't_parkir'):
                v = getattr(kb, nm)
                if math.isfinite(v) and v > self.beku - 1e-9:
                    setattr(kb, nm, round(v + d, 6))
        for b in self.t_lepas_akhir:
            if self.t_lepas_akhir[b] > self.beku:
                self.t_lepas_akhir[b] += d
        self.peristiwa.append(f'konveyor lanjut, geser {d:.3f} s')
        self.beku = None

    # -------------------------------------------------------------- trajektori
    def kirim_traj(self):
        """Pesan berisi semua segmen sejak batas segmen terakhir yang sudah dimulai (stamp = batas itu)."""
        if not self.komit:
            return
        t = self.now
        i0 = 0
        for i, c in enumerate(self.komit):
            if c.t0 <= t + 1e-9:
                i0 = i
        base = self.komit[i0].t0
        z = np.zeros(3)
        titik = [T.Titik(0.0, self.komit[i0].spec.seg.q0.copy(), z, z)]
        for c in self.komit[i0:]:
            if c.rem:
                for t_i, q, qd, qdd in c.rem[2]:
                    titik.append(T.Titik(round(t_i - base, 6), q.copy(), qd.copy(), qdd.copy()))
                titik.append(T.Titik(round(c.t1 - base, 6), c.rem[1].copy(), z, z))
            else:
                titik.append(T.Titik(round(c.t1 - base, 6), c.spec.seg.q1.copy(), z, z))
        self.rek.kirim(T.Trajektori(titik), base)
        self.t_akhir_kirim = self.komit[-1].t1

    @property
    def t_ujung(self) -> float:
        return self.komit[-1].t1 if self.komit else S.T_MULAI

    @property
    def q_ujung(self) -> np.ndarray:
        return self.komit[-1].q_akhir if self.komit else S.HOME.copy()

    def komit_spec(self, specs: list[Spec], t_mulai: float, label_tunggu: str = 'tunggu'):
        """Tambah segmen mulai t_mulai (>= ujung); celah diisi segmen tahan. Kejadian dikirim ke plugin."""
        t = self.t_ujung
        if t_mulai > t + 1e-9:
            d = round(t_mulai - t, 6)
            self.komit.append(Komit(Spec(AM.tahan(self.q_ujung, d, label=label_tunggu)), t))
            t = self.komit[-1].t1
        kej = []
        for sp in specs:
            c = Komit(sp, t)
            self.komit.append(c)
            for jenis, dt, medan in sp.ev:
                m = dict(medan)
                kej.append(P.Kejadian(jenis, m.pop('objek'), t + dt + OFF, transfer=sp.k, **m))
            self.catat_waktu_transfer(c)
            t = c.t1
        if kej:
            self.tambah(kej)
        self.kirim_traj()

    def catat_waktu_transfer(self, c: Komit):
        lab, k = c.label, c.spec.k
        if k < 0 or k not in self.transfer:
            return
        tr = self.transfer[k]
        for awal, medan_t0, medan_t1 in (('turun_ambil_', 't_turun_ambil', 't_tiba_ambil'),
                                         ('naik_ambil_', None, 't_naik_ambil'),
                                         ('turun_letak_', None, 't_tiba_letak'),
                                         ('naik_letak_', None, 't_naik_letak')):
            if lab.startswith(awal):
                if medan_t0 and medan_t0 not in tr:
                    tr[medan_t0] = c.t0
                tr[medan_t1] = c.t1
        for jenis, dt, medan in c.spec.ev:
            if jenis == 'lekat':
                tr['t_lekat'] = c.t0 + dt
            elif jenis == 'lepas':
                tr['t_lepas'] = c.t0 + dt
            elif jenis == 'cek_letak':
                tr['t_cek_letak'] = c.t0 + dt

    # -------------------------------------------------------------- spec misi
    def spec_ke_ambil(self, k):
        b_in = KV.siklus(k)[0]
        lab = 'dari_home' if self.posisi == 'home' else 'jalur_a'
        return [Spec(AM.gerak(self.q_ujung, AM.q_stasiun(b_in, True), label=f'{lab}_{k}'), k)]

    def spec_ambil(self, k, kubus):
        b_in, b_out = KV.siklus(k)
        qa_atas, qa = AM.q_stasiun(b_in, True), AM.q_stasiun(b_in, False)
        ql_atas = AM.q_stasiun(b_out, True)
        sx, sy = KV.stasiun(b_in)
        return [Spec(AM.gerak(qa_atas, qa, label=f'turun_ambil_{k}'), k),
                Spec(AM.tahan(qa, S.T_DIAM, label=f'diam_ambil_{k}'), k,
                     [('lekat', MI.T_LEKAT, {'objek': kubus, 'x': sx, 'y': sy})]),
                Spec(AM.gerak(qa, qa_atas, label=f'naik_ambil_{k}', bawa=True), k),
                Spec(AM.gerak(qa_atas, ql_atas, label=f'ayun_{k}', bawa=True), k)]

    def spec_letak(self, k, kubus, lepas=True, cek=True, dt_cek=P.T_MULAI_CEK_LETAK):
        b_out = KV.siklus(k)[1]
        ql_atas, ql = AM.q_stasiun(b_out, True), AM.q_stasiun(b_out, False)
        ox, oy = KV.stasiun(b_out)
        ev = []
        if lepas:
            ev.append(('lepas', MI.T_LEKAT, {'objek': kubus}))
        if cek:
            ev.append(('cek_letak', dt_cek, {'objek': kubus, 'x': ox, 'y': oy, 'z': KV.H_SABUK + MI.A / 2}))
        return [Spec(AM.gerak(ql_atas, ql, label=f'turun_letak_{k}', bawa=True), k),
                Spec(AM.tahan(ql, S.T_DIAM, label=f'diam_letak_{k}', bawa=True), k, ev),
                Spec(AM.gerak(ql, ql_atas, label=f'naik_letak_{k}'), k)]

    def spec_pulang(self):
        return [Spec(AM.gerak(self.q_ujung, S.HOME, label='ke_home'))]

    # -------------------------------------------------------------- rencana lengan tiap siklus runner
    def rencanakan_lengan(self):
        if not PN.lengan_bekerja(self.pn.lengan) or self.rem_aktif is not None:
            return
        now = self.now
        t_u = self.t_ujung
        if self.posisi == 'pulang':
            if self.terjadwal('tiba_home') or now < t_u - LA:
                return
            self.posisi = 'home'                        # start saat berhenti bertahap: lanjut dari HOME
        if now < t_u - LA:
            return
        t0 = max(t_u, ceil_ms(now + MARGIN))
        batas = self.n_maks is not None and self.k >= self.n_maks
        if self.posisi == 'home':
            if self.henti or batas:
                if not self.terjadwal('tiba_home'):
                    self.jadwal('lengan', 'tiba_home', max(t_u, now))
                return
            t0 = max(t0, S.T_MULAI)
            self.mulai_transfer(self.k, t0)
            self.komit_spec(self.spec_ke_ambil(self.k), t0)
            self.posisi = 'atas_ambil'
        elif self.posisi == 'atas_letak':
            if self.henti or batas:
                self.komit_pulang(t0)
                return
            self.mulai_transfer(self.k, t0)
            self.komit_spec(self.spec_ke_ambil(self.k), t0)
            self.posisi = 'atas_ambil'
        elif self.posisi == 'atas_ambil':
            if self.henti:
                self.transfer.pop(self.k, None)        # misi belum dimulai (H9)
                self.komit_pulang(t0)
                return
            k = self.k
            b_in = KV.siklus(k)[0]
            kb = self.kubus_di(b_in)
            t_siap = None
            if kb is not None and kb.putar_selesai:
                t_siap = max(kb.t_siap, kb.t_putar_selesai + P.T_ENDAP)
            if t_siap is None or not PN.boleh_ambil(True):
                self.mulai_tunggu('kubus belum siap di ' + b_in, t_u)
                return
            ts = max(t0, ceil_ms(t_siap))
            if now < ts - LA:
                self.mulai_tunggu('kubus belum siap di ' + b_in, t_u)
                return
            tr = self.transfer[k]
            tr['kubus'] = kb.nama
            tr['t_siap'] = kb.t_siap
            tr['t_lepas_sabuk'] = kb.t_pindah
            kb.transfer = k
            self.akhiri_tunggu(ts)
            self.komit_spec(self.spec_ambil(k, kb.nama), ts, label_tunggu=f'tahan_ambil_{k}')
            self.posisi = 'atas_letak_bawa'
        elif self.posisi == 'atas_letak_bawa':
            k = self.k
            tr = self.transfer[k]
            kb = self.kubus.get(tr.get('kubus', ''))
            if kb is None or kb.status != 'dibawa':
                return                                  # lekat belum tercatat (atau gagal: ditangani di baca_kejadian)
            b_out = KV.siklus(k)[1]
            t_bebas = self.t_pad_bebas(b_out)
            if t_bebas is None or not PN.boleh_letak(False, self.pn.konveyor):
                why = 'sabuk keluar ESTOP' if self.pn.konveyor == PN.ESTOP else 'pad letak terisi'
                self.mulai_tunggu(why + ' ' + b_out, t_u)
                return
            ts = max(t0, ceil_ms(t_bebas)) if math.isfinite(t_bebas) else t0
            if now < ts - LA:
                self.mulai_tunggu('pad letak terisi ' + b_out, t_u)
                return
            self.akhiri_tunggu(ts)
            self.komit_spec(self.spec_letak(k, kb.nama), ts, label_tunggu=f'tahan_letak_{k}')
            self.posisi = 'atas_letak'
            self.k += 1

    def komit_pulang(self, t0):
        self.akhiri_tunggu(t0)
        self.komit_spec(self.spec_pulang(), t0)
        self.posisi = 'pulang'
        self.jadwal('lengan', 'tiba_home', self.t_ujung)

    def mulai_transfer(self, k, t0):
        b_in, b_out = KV.siklus(k)
        self.transfer[k] = {'k': k, 'lingkar': P.lingkar_dari(b_in), 'masuk': b_in, 'keluar': b_out, 'kubus': '',
                            't_mulai_siklus': t0}

    def mulai_tunggu(self, alasan, t):
        if self.tunggu is None or self.tunggu[0] != alasan:
            if self.tunggu is None:
                self.jadwal('lengan', 'tunggu', max(t, self.now))
            self.tunggu = (alasan, t)

    def akhiri_tunggu(self, ts):
        if self.tunggu is not None:
            self.tunggu = None
            self.jadwal_internal = [j for j in self.jadwal_internal if not (j[2] == 'tunggu' and j[0] >= ts)]
            self.jadwal('lengan', 'syarat_ok', ts)

    def jadwal(self, sub, nama, t):
        self.jadwal_internal.append((t, sub, nama))
        if sub == 'lengan':
            self.perbarui_menara(self.now + MARGIN)

    def proses_internal(self):
        now = self.now
        sisa = []
        for t_j, s_j, n_j in sorted(self.jadwal_internal):
            if t_j <= now + 1e-9:
                h = self.pn.kejadian(s_j, n_j, t_j)
                if h.diterima:
                    self.catat('internal', h)
                    if n_j == 'tiba_home' and s_j == 'lengan':
                        self.posisi = 'home'
                        self.henti = False
                        self.t_home_akhir = t_j
            else:
                sisa.append((t_j, s_j, n_j))
        self.jadwal_internal = sisa

    # -------------------------------------------------------------- rem darurat lengan
    def rem(self, t_e):
        t_e = ceil_ms(t_e)
        # batalkan kejadian lengan dan lampu yang belum terjadi, jadwal internal lengan
        self.pp.kirim([f'batal_pilih {j} * {t_e + OFF!r}' for j in ('lekat', 'lepas', 'cek_letak')])
        self.jadwal_internal = [j for j in self.jadwal_internal if j[1] != 'lengan']
        self.perbarui_menara(t_e)
        self.tunggu = None
        j = next((i for i, c in enumerate(self.komit) if c.t0 <= t_e < c.t1 - 1e-9), None)
        sisa = []
        if j is None:
            # lengan diam di ujung komit (atau semua komit di depan): buang komit masa depan
            buang = [c for c in self.komit if c.t0 >= t_e - 1e-9]
            self.komit = [c for c in self.komit if c.t0 < t_e - 1e-9]
            sisa = [c.spec for c in buang if not c.label.startswith(ISIAN)]
            terpotong = None
        else:
            c = self.komit[j]
            sisa = [x.spec for x in self.komit[j + 1:] if not x.label.startswith(ISIAN)]
            self.komit = self.komit[:j + 1]
            s = round(t_e - c.t0, 6)
            batal = c.rem is not None                    # komit sudah diperlambat oleh Stop hibrida
            if batal and t_e > c.rem[0] + 1e-9:
                # ESTOP di tengah perlambatan Stop (amandemen 1): referensi perlambatan pada t_e, lalu diam 1 ms.
                # Titik awal (0, q0) + titik perlambatan mereproduksi segmen asli sampai t_c (kuintik Hermite unik).
                z = np.zeros(3)
                pts = [T.Titik(0.0, c.spec.seg.q0.copy(), z, z)]
                pts += [T.Titik(round(t - c.t0, 6), q, qd, qdd) for t, q, qd, qdd in c.rem[2]]
                qe, qde, qdde = T.Trajektori(pts).sampel(min(s, pts[-1].t))
                titik = [x for x in c.rem[2] if x[0] < t_e - 1e-9] + [(t_e, qe[0].copy(), qde[0].copy(),
                                                                         qdde[0].copy())]
                c.rem = (t_e, qe[0].copy(), titik)
            elif c.spec.seg.jenis == 'gerak' and s > 0:
                titik = titik_rem(c.spec.seg.trajektori(), s, t_e, c.spec.seg.durasi)
                c.rem = (t_e, titik[-1][1].copy(), titik)
            else:                                        # tahan, atau tepat di awal gerak: diam
                q0 = c.spec.seg.q0.copy()
                c.rem = (t_e, q0, [(t_e, q0, np.zeros(3), np.zeros(3))])
            # komit yang sedang diperlambat Stop: lanjut meneruskan jalur batal (sisa), bukan segmen asli
            terpotong = None if (batal or c.label.startswith(ISIAN)) else c
        self.kirim_traj()
        self.lanjut_tunda = False
        self.rem_aktif = {'t_e': t_e, 'terpotong': terpotong, 'sisa': sisa, 'jembatan': None, 'fut': None,
                          'q': self.q_ujung.copy()}
        # transfer: waktu yang dipengaruhi rem dihitung ulang saat lanjut
        self.peristiwa.append(f'ESTOP lengan t_e={t_e:.3f}' + (f' di {terpotong.label}' if terpotong else ''))
        # jembatan (amandemen 1, H34): sub-jalur garis segmen terpotong ke ujungnya, aturan gerak produksi + R4.
        # Aman analitik => siap seketika, AM.periksa penuh berjalan di latar (audit). Selain itu (tidak terjadi pada
        # segmen produksi) jembatan menunggu pemeriksaan penuh seperti H21.
        if terpotong is not None and terpotong.spec.seg.jenis == 'gerak':
            sg = terpotong.spec.seg
            jb = self.segmen_sub(self.rem_aktif['q'], sg.q1, sg.label, sg.bawa)
            self.rem_aktif['jb'] = jb
            if self.aman_analitik(jb):
                self.rem_aktif['jembatan'] = jb
                self.mulai_audit(f'jembatan {sg.label}', _titik_seg(jb), 'gerak', sg.bawa, terpotong.spec.k,
                                 math.inf, math.inf)
                self.rem_aktif['audit'] = self.audit[-1]
            else:
                self.catat('runner', teks=f'jembatan {sg.label} tidak analitik: menunggu pemeriksaan penuh')
                self.rem_aktif['fut'] = self.pelaksana().submit(
                    AM.periksa, jb, self.pm.beban, self.rel_bawa(terpotong.spec.k) if sg.bawa else None)

    def pelaksana(self):
        if self.exe is None:
            import concurrent.futures as CF
            import multiprocessing as mp
            self.exe = CF.ProcessPoolExecutor(N_AUDIT, mp_context=mp.get_context('spawn'))
        return self.exe

    def hangatkan(self):
        """Mulai proses audit sebelum kontroler aktif (impor modul tidak menunda perintah panel)."""
        for f in [self.pelaksana().submit(_hangat, i) for i in range(N_AUDIT)]:
            f.result()

    # -------------------------------------------------------------- keamanan analitik + audit (amandemen 1)
    def sub_jalur(self, q0, q1, bawa: bool) -> bool:
        """q0 dan q1 pada ruas garis segmen yang diperiksa sebelum run (bawa: diperiksa dengan objek)."""
        return self.garis_induk(q0, q1, bawa) is not None

    def garis_induk(self, q0, q1, bawa: bool):
        """(a, b, durasi) segmen teruji yang ruas garisnya memuat q0 dan q1, atau None."""
        for a, b, bw, d in self.garis:
            if (bw or not bawa) and pada_garis(q0, a, b) is not None and pada_garis(q1, a, b) is not None:
                return a, b, d
        return None

    def segmen_sub(self, q0, q1, label: str, bawa: bool = False) -> AM.Segmen:
        """segmen_garis + batas jerk (H38, H39): puncak jerk kuintik 60 |dq| / D^3 <= F_JERK x segmen teruji induknya,
        D >= D_induk (|dq| / (F_JERK |dq_induk|))^(1/3)."""
        sg = segmen_garis(q0, q1, label, bawa)
        g = self.garis_induk(q0, q1, bawa)
        if g is None:
            return sg
        a, b, d0 = g
        r = float(np.abs(sg.q1 - sg.q0).max() / max(float(np.abs(b - a).max()), 1e-12))
        return AM.Segmen(sg.q0, sg.q1, ceil_ms(max(sg.durasi, d0 * (r / F_JERK) ** (1.0 / 3.0))), 'gerak', label, bawa)

    def aman_analitik(self, seg: AM.Segmen) -> bool:
        """Sub-jalur garis teruji + puncak kecepatan <= V_MAKS + puncak percepatan <= R4."""
        dq = np.abs(seg.q1 - seg.q0)
        d = seg.durasi
        return bool((V_PUNCAK * dq / d <= S.V_MAKS + 1e-9).all()
                    and (A_PUNCAK * dq / d ** 2 <= AM.batas_percepatan() + 1e-9).all()
                    and self.sub_jalur(seg.q0, seg.q1, seg.bawa))

    def mulai_audit(self, label: str, titik: list, jenis: str, bawa: bool, k: int, t0: float, t1: float):
        rel = self.rel_bawa(k) if bawa and k >= 0 else None
        fut = [self.pelaksana().submit(_audit_bagian, (titik, jenis, bawa, self.pm.beban, rel, i, N_AUDIT))
               for i in range(N_AUDIT)]
        self.audit.append({'label': label, 't0': t0, 't1': t1, 'fut': fut, 'dinding0': time.time()})

    def periksa_audit(self):
        """Hasil audit latar: dicatat; gagal pada segmen yang belum selesai => ESTOP otomatis."""
        sisa = []
        for a in self.audit:
            if not all(f.done() for f in a['fut']):
                sisa.append(a)
                continue
            h = gabung_audit([f.result() for f in a['fut']])
            self.catat('runner', teks=f'audit {a["label"]} aman={int(h.aman)} '
                                      f'dinding={time.time() - a["dinding0"]:.2f}s')
            if not h.aman:
                self.n_audit_gagal += 1
                self.peristiwa.append(f'audit gagal {a["label"]}: {h.pelanggaran[:2]}')
                if self.rem_aktif is not None and self.rem_aktif.get('audit') is a:
                    self.rem_aktif['jembatan'] = False          # lanjut ditolak (lengan masih ditahan)
                elif self.now < a['t1'] and self.pn.lengan != PN.ESTOP:
                    self.perintah('lengan_estop', 'audit')
        self.audit = sisa


    def jembatan_siap(self) -> bool:
        """Hasil pemeriksaan jembatan sudah ada (atau tidak diperlukan)."""
        r = self.rem_aktif
        if r is None or r['fut'] is None:
            return True
        if not r['fut'].done():
            return False
        h = r['fut'].result()
        r['fut'] = None
        self.catat('runner', teks=f'pemeriksaan jembatan selesai aman={int(h.aman)}')
        r['jembatan'] = r['jb'] if h.aman else False
        if not h.aman:
            self.peristiwa.append(f'jembatan tidak aman: {h.pelanggaran[:2]}')
        return True

    def lanjut_rem(self):
        r = self.rem_aktif
        if r is None:
            return
        if not self.jembatan_siap():
            # lanjut ditunda sampai pemeriksaan selesai (lengan tetap ditahan; lihat H21)
            if not self.lanjut_tunda:
                self.catat('runner', teks='lanjut menunggu pemeriksaan jembatan')
            self.lanjut_tunda = True
            return
        self.lanjut_tunda = False
        if r['jembatan'] is False:
            self.catat('runner', teks='lanjut ditolak: jembatan tidak aman')
            return
        t0 = max(self.t_ujung, ceil_ms(self.now + MARGIN))          # amandemen 1: MARGIN (dulu LA)
        specs = []
        c = r['terpotong']
        if c is not None:
            sg = c.spec.seg
            if sg.jenis == 'gerak':
                specs.append(Spec(r['jembatan'], c.spec.k, []))
                if r.get('audit') is not None:
                    r['audit']['t0'] = t0
                    r['audit']['t1'] = t0 + r['jembatan'].durasi
            else:
                specs.append(Spec(AM.tahan(sg.q1, sg.durasi, label=sg.label, bawa=sg.bawa), c.spec.k,
                                  self.ev_belum(c.spec)))
        for sp in r['sisa']:
            specs.append(Spec(sp.seg, sp.k, self.ev_belum(sp)))
        if c is None and specs and specs[0].seg.jenis == 'gerak' \
                and np.abs(specs[0].seg.q0 - self.q_ujung).max() > 1e-9:
            sg = specs[0].seg
            jb = self.segmen_sub(self.q_ujung, sg.q1, sg.label, sg.bawa)
            if not self.aman_analitik(jb):
                self.catat('runner', teks=f'lanjut ditolak: {sg.label} dari titik beku tidak analitik')
                self.rem_aktif = r
                return
            specs[0] = Spec(jb, specs[0].k, specs[0].ev)
            self.mulai_audit(f'jembatan {sg.label}', _titik_seg(jb), 'gerak', sg.bawa, specs[0].k, t0,
                             t0 + jb.durasi)
        self.rem_aktif = None
        # transfer yang dipotong: hapus waktu lama agar dicatat ulang dari komit baru
        if specs:
            self.komit_spec(specs, t0, label_tunggu='estop_tahan')
            self.selaraskan_posisi(specs[-1].seg.label)
        else:
            self.kirim_traj()
            if self.posisi == 'pulang' and not self.terjadwal('tiba_home') and (self.henti or self.batas_tercapai()):
                self.jadwal('lengan', 'tiba_home', max(self.t_ujung, self.now))
        self.peristiwa.append(f'lanjut dari titik beku t={t0:.3f}')
        self.catat('runner', teks=f'lanjut dikirim t0={t0:.4f}')

    def ev_belum(self, sp: Spec) -> list:
        """Kejadian spec yang belum terjadi (dibaca dari berkas kejadian plugin)."""
        out = []
        for jenis, dt, medan in sp.ev:
            nm = medan.get('objek')
            sudah = any(x[0] == jenis and x[1] == nm and x[3] for x in self.kj_transfer(jenis, nm, sp.k))
            if not sudah:
                out.append((jenis, dt if jenis != 'cek_letak' or not self.sudah('lepas', nm, sp.k)
                            else P.T_MULAI_CEK_LETAK - MI.T_LEKAT, dict(medan)))
        return out

    def kj_transfer(self, jenis, nm, k):
        tr = self.transfer.get(k, {})
        t0 = tr.get('t_mulai_siklus', -1) + OFF
        return [x for x in self.kj if x[0] == jenis and x[1] == nm and x[2] >= t0 - 1e-6]

    def sudah(self, jenis, nm, k) -> bool:
        return any(x[3] for x in self.kj_transfer(jenis, nm, k))

    def selaraskan_posisi(self, label):
        if label.startswith(('dari_home_', 'jalur_a_')):
            self.posisi = 'atas_ambil'
        elif label.startswith('ayun_'):
            self.posisi = 'atas_letak_bawa'
        elif label.startswith('naik_letak_'):
            self.posisi = 'atas_letak'
        elif label == 'ke_home' or (label.startswith('batal_') and np.abs(self.q_ujung - S.HOME).max() < 1e-9):
            self.posisi = 'pulang'
            if self.henti or self.batas_tercapai():
                self.jadwal('lengan', 'tiba_home', self.t_ujung)

    def batas_tercapai(self) -> bool:
        return self.n_maks is not None and self.k >= self.n_maks

    def rel_bawa(self, k):
        b_in = KV.siklus(k)[0]
        return AM.rel_objek(AM.q_stasiun(b_in, False), KV.stasiun(b_in))

    def potong_letak_bila_beku(self):
        """Konveyor beku: turun letak yang sudah dikomit tetapi belum mulai dan padnya belum bebas dipotong (H12)."""
        if self.posisi != 'atas_letak' or self.rem_aktif is not None:
            return
        k = self.k - 1
        i = next((i for i, c in enumerate(self.komit) if c.label == f'turun_letak_{k}' and not c.rem), None)
        if i is None:
            return
        c = self.komit[i]
        b_out = KV.siklus(k)[1]
        t_bebas = self.t_pad_bebas(b_out, kecuali=self.transfer.get(k, {}).get('kubus'))
        if c.t0 < self.beku + 1e-9 or (t_bebas is not None and t_bebas <= self.beku):
            return                                       # sudah mulai turun / pad sudah bebas
        t_cut = c.t0
        nm = self.transfer[k]['kubus']
        self.pp.kirim([f'batal_pilih {j} {nm} {t_cut + OFF!r}' for j in ('lepas', 'cek_letak')])
        self.komit = self.komit[:i]
        while self.komit and self.komit[-1].label.startswith('tahan_letak_'):
            if self.komit[-1].t0 < self.now + MARGIN:
                break
            self.komit.pop()
        self.kirim_traj()
        self.posisi = 'atas_letak_bawa'
        self.k = k
        for m in ('t_tiba_letak', 't_lepas', 't_cek_letak', 't_naik_letak'):
            self.transfer[k].pop(m, None)
        self.jadwal_internal = [j for j in self.jadwal_internal if not (j[1] == 'lengan' and j[0] >= t_cut)]
        self.peristiwa.append(f'turun letak {k} dipotong (konveyor beku)')

    # -------------------------------------------------------------- konveyor
    def kubus_di(self, b_in) -> Kubus | None:
        calon = [kb for kb in self.kubus.values() if kb.status == 'masuk' and kb.sabuk == b_in]
        return min(calon, key=lambda kb: kb.t_pindah) if calon else None

    def t_pad_bebas(self, b_out, kecuali=None):
        """Waktu pad stasiun letak b_out bebas (None = tidak diketahui: kubus menunggu angkut)."""
        t = -math.inf
        for kb in self.kubus.values():
            if kb.sabuk != b_out or kb.nama == kecuali:
                continue
            if kb.status == 'keluar_pad':
                return None
            if kb.status == 'keluar':
                t = max(t, kb.t_gerak_keluar + BEBAS_DT)
        if self.beku is not None and t > self.beku:
            return None
        return t

    def sisa_transfer(self, b) -> bool:
        if self.n_maks is None:
            return True
        perlu = sum(1 for k in range(self.n_maks) if KV.siklus(k)[0] == b)
        return self.n_lepas[b] < perlu

    def rencanakan_konveyor(self):
        if self.beku is not None:
            return
        now = self.now
        angkut = PN.konveyor_angkut(self.pn.konveyor)
        # pelepasan
        for b in self.t_lepas_akhir:
            kosong = self.kubus_di(b) is None
            L = P.lingkar_dari(b)
            ada = bool(self.kolam[L])
            if not PN.boleh_lepas_kubus(self.pn.konveyor, kosong, ada, self.sisa_transfer(b)):
                continue
            kb = self.kubus[self.kolam[L][0]]
            t_r = max(self.t_kosong[b], self.t_lepas_akhir[b] + P.JEDA_MIN, kb.t_ada, KV.T_SABUK_AWAL - OFF)
            if not math.isfinite(t_r):
                continue                                 # sabuk belum kosong (kubus belum terangkat penuh)
            t_r = ceil_ms(max(t_r, now + MARGIN))
            if now < t_r - LA:
                continue
            self.kolam[L].popleft()
            self.lepas_kubus(kb, b, t_r)
        # angkut keluar
        if angkut:
            for kb in self.kubus.values():
                if kb.status != 'keluar_pad':
                    continue
                tr = self.transfer.get(kb.transfer, {})
                t_nl = tr.get('t_naik_letak', math.inf)
                if tr and not self.naik_letak_terkomit(kb.transfer):
                    continue
                if not math.isfinite(t_nl):
                    continue
                t_g = ceil_ms(max(t_nl, now + MARGIN))
                if now < t_g - LA:
                    continue
                self.angkut_keluar(kb, t_g)
        # parkir selesai -> kolam
        for kb in self.kubus.values():
            if kb.status == 'keluar' and now >= kb.t_parkir + 1e-9:
                kb.status, kb.sabuk = 'parkir', ''
                kb.t_ada = round(kb.t_parkir + P.T_SIAP_PARKIR, 6)
                self.kolam[kb.lingkar].append(kb.nama)
        # KURAS -> BERHENTI
        if self.pn.konveyor == PN.KURAS and self.konveyor_kosong():
            h = self.pn.kejadian('konveyor', 'kosong', now)
            if h.diterima:
                self.catat('internal', h)

    def naik_letak_terkomit(self, k) -> bool:
        return any(c.label == f'naik_letak_{k}' and not c.rem for c in self.komit)

    def konveyor_kosong(self) -> bool:
        now = self.now
        for kb in self.kubus.values():
            if kb.status == 'keluar':
                return False
            if kb.status == 'masuk' and not (kb.putar_selesai and now >= kb.t_siap):
                return False
        return True

    def lepas_kubus(self, kb: Kubus, b, t_r):
        sx, sy = KV.stasiun(b)
        x0 = P.x_awal_masuk(b)
        durasi = (sx - x0) / KV.V_SABUK
        t_g = t_r + P.T_GERAK_SETELAH_PINDAH
        t_p = t_g + durasi
        kej = [P.Kejadian('pindah', kb.nama, t_r + OFF, x=x0, y=sy, z=KV.H_SABUK + MI.A / 2, yaw=P.YAW_MASUK),
               P.Kejadian('gerak', kb.nama, t_g + OFF, t_g + durasi + OFF, vx=KV.V_SABUK, vy=0.0),
               P.Kejadian('putar', kb.nama, t_p + OFF, t_p + P.T_TUNGGU_GERAK + P.t_putar(b) + OFF, vx=P.W_PUTAR,
                          yaw=P.yaw_ambil(b))]
        self.tambah(kej)
        kb.status, kb.sabuk, kb.t_pindah = 'masuk', b, t_r
        kb.t_siap = t_p + P.T_TUNGGU_GERAK + P.t_putar(b) + P.T_ENDAP
        kb.putar_selesai, kb.t_putar_selesai = False, math.nan
        self.t_lepas_akhir[b] = t_r
        self.n_lepas[b] += 1

    def angkut_keluar(self, kb: Kubus, t_g):
        b = kb.sabuk
        ox = KV.stasiun(b)[0]
        d_out = P.x_akhir_keluar(b) - ox
        t_ujung = t_g + d_out / KV.V_SABUK
        t_parkir = ceil_ms(t_ujung + P.T_PARKIR)
        px, py = kb.slot
        self.tambah([P.Kejadian('gerak', kb.nama, t_g + OFF, t_ujung + OFF, vx=KV.V_SABUK, vy=0.0),
                     P.Kejadian('pindah', kb.nama, t_parkir + OFF, x=px, y=py, z=MI.A / 2, yaw=P.YAW_MASUK)])
        kb.status, kb.t_gerak_keluar, kb.t_parkir = 'keluar', t_g, t_parkir

    def batal_pelepasan(self):
        """KURAS: pelepasan yang pindah-nya belum terjadi dibatalkan, kubus kembali ke kolam (depan)."""
        now = self.now
        for kb in sorted(self.kubus.values(), key=lambda x: -x.t_pindah if math.isfinite(x.t_pindah) else 0):
            if kb.status == 'masuk' and kb.t_pindah > now + BATAS_BATAL_LEPAS:
                self.pp.kirim([f'batal_pilih * {kb.nama} {OFF + now!r}'])
                kb.status, kb.sabuk = 'parkir', ''
                self.kolam[kb.lingkar].appendleft(kb.nama)
                self.n_lepas[self._sabuk_dari(kb)] -= 1
                self.peristiwa.append(f'pelepasan {kb.nama} dibatalkan (KURAS)')

    def _sabuk_dari(self, kb):
        return P.LINGKAR[kb.lingkar][0]

    # -------------------------------------------------------------- berkas kejadian plugin
    def baca_kejadian(self, f_kj: Path):
        """Baris baru berkas kejadian plugin (dibaca bertahap; baris belum lengkap ditunda)."""
        if self.f_kj is None:
            if not f_kj.exists():
                return
            self.f_kj = f_kj.open()
            self.f_kj.readline()                         # kepala
        while True:
            pos = self.f_kj.tell()
            b = self.f_kj.readline()
            if not b or not b.endswith('\n'):
                self.f_kj.seek(pos)
                break
            v = b.rstrip('\n').split(',')
            if len(v) < 6:
                continue
            self.kj_dibaca += 1
            try:
                x = (v[0], v[1], float(v[2]), v[5] == '1', float(v[3]))
            except ValueError:
                continue
            self.kj.append(x)
            self.terapkan_kejadian(x)

    def terapkan_kejadian(self, x):
        jenis, nm, t_j, ok, t_sim = x
        kb = self.kubus.get(nm)
        if jenis == 'putar' and kb is not None:
            kb.putar_selesai, kb.t_putar_selesai = True, t_sim - OFF
        elif jenis == 'lekat' and kb is not None:
            k = kb.transfer
            if ok:
                kb.status = 'dibawa'
                self.t_kosong[kb.sabuk] = self.transfer.get(k, {}).get('t_naik_ambil', t_sim - OFF)
                # naik_ambil dapat bergeser karena rem: diperbarui saat komit ulang (lihat perbarui_kosong)
            else:
                self.peristiwa.append(f'lekat gagal {nm} transfer {k}')
                self.gagal_lekat(k)
        elif jenis == 'lepas' and kb is not None:
            kb.status = 'keluar_pad'
            b_out = KV.siklus(kb.transfer)[1]
            kb.sabuk = b_out
        elif jenis == 'cek_letak' and kb is not None:
            tr = self.transfer.get(kb.transfer)
            if tr is not None:
                tr['cek_letak_ok'] = ok
                if not ok:
                    self.peristiwa.append(f'cek_letak gagal {nm} transfer {kb.transfer}')
        elif jenis == 'lanjut':
            d = float(x[2])
            self.peristiwa.append(f'plugin lanjut t={t_sim:.3f}')
        elif jenis == 'jeda':
            self.peristiwa.append(f'plugin jeda t={t_sim:.3f}')

    def perbarui_kosong(self):
        """t_kosong sabuk masuk = akhir naik_ambil (terkomit, tidak terpotong) kubus yang sedang dibawa."""
        for kb in self.kubus.values():
            if kb.status == 'dibawa' and kb.transfer in self.transfer:
                k = kb.transfer
                b_in = KV.siklus(k)[0]
                c = next((c for c in reversed(self.komit) if c.label == f'naik_ambil_{k}' and not c.rem), None)
                self.t_kosong[b_in] = c.t1 if c is not None else math.inf

    def gagal_lekat(self, k):
        """H15: tanpa coba ulang; lengan naik kosong lalu pulang; transfer k diulang pada start berikutnya."""
        i = next((i for i, c in enumerate(self.komit) if c.label == f'ayun_{k}'), None)
        if i is not None and self.komit[i].t0 > self.now + MARGIN:
            self.komit = self.komit[:i]
            self.kirim_traj()
        self.transfer.pop(k, None)
        kb = next((kb for kb in self.kubus.values() if kb.transfer == k), None)
        if kb is not None:
            kb.transfer = -1
        self.posisi = 'atas_ambil' if self.komit and self.komit[-1].label.startswith('naik_ambil_') else self.posisi
        self.henti = True
        h = self.pn.perintah('lengan_stop', self.now)
        for x in h:
            self.catat('lekat_gagal', x)
        self.perbarui_menara(self.now + MARGIN)

    # -------------------------------------------------------------- transfer selesai
    def periksa_transfer_selesai(self, w_sik, rtf_fn):
        now = self.now
        for k in sorted(self.transfer):
            tr = self.transfer[k]
            if 't_naik_letak' not in tr or now < tr['t_naik_letak'] + 0.05 or tr.get('ditulis'):
                continue
            if not self.naik_letak_terkomit(k) or self.rem_aktif is not None:
                continue
            nm = tr['kubus']
            lek = [x for x in self.kj_transfer('lekat', nm, k)]
            lep = [x for x in self.kj_transfer('lepas', nm, k) if x[3]]
            cek = [x for x in self.kj_transfer('cek_letak', nm, k)]
            if not cek:
                continue
            tr['t_lepas'] = lep[-1][2] - OFF if lep else tr.get('t_lepas')
            tr['t_cek_letak'] = cek[-1][2] - OFF
            tr['ditulis'] = True
            t_mulai = tr['t_mulai_siklus']
            prev = self.transfer_selesai[-1]['t_naik_letak'] if self.transfer_selesai else S.T_MULAI
            w_sik.writerow([k, nm, tr['masuk'], tr['keluar'], f'{t_mulai:.3f}', f'{tr["t_naik_letak"]:.3f}',
                            f'{tr["t_naik_letak"] - prev:.3f}', int(bool(lek) and lek[-1][3]), 0,
                            int(cek[-1][3]), rtf_fn(), f'{time.time():.1f}', 'selesai'])
            self.transfer_selesai.append(dict(tr))
            self.catat('runner', teks=f'transfer {k} selesai')

    # -------------------------------------------------------------- rekaman akhir
    def simpan(self):
        # garis waktu kontigu sejak T_MULAI (celah sebelum komit pertama = tahan HOME)
        seg = []
        t = S.T_MULAI
        for c in self.komit:
            if c.t0 > t + 1e-9:
                seg.append({'label': 'tunggu', 'jenis': 'tahan', 'durasi': round(c.t0 - t, 6), 'bawa': False,
                            'q0': c.spec.seg.q0, 'q1': c.spec.seg.q0})
            s = c.spec.seg
            seg.append({'label': s.label, 'jenis': 'rem' if c.rem else s.jenis, 'durasi': round(c.t1 - c.t0, 6),
                        'bawa': s.bawa, 'q0': s.q0, 'q1': c.q_akhir, 't0': c.t0})
            t = c.t1
        tr = []
        for x in self.transfer_selesai:
            d = {k: v for k, v in x.items() if k != 'ditulis'}
            tr.append(d)
        d = {'n': len(self.transfer_selesai), 'massa': self.massa, 'faktor': 1.0,
             't_akhir_ref': self.t_ujung, 'transfer': tr, 'kejadian': [], 'segmen': seg}
        (self.folder / 'rencana_akhir.json').write_text(json.dumps(J.ke_json(d)))


# ------------------------------------------------------------------ skenario uji
class Skenario:
    """Perintah uji: daftar entri berurutan; entri berikut menunggu pemicunya setelah entri sebelumnya terjadi.
    {"t": 30.0, "perintah": "..."}                      waktu kontroler mutlak
    {"setelah": 12.0, "perintah": "..."}                relatif terhadap entri sebelumnya
    {"fase": "turun_ambil_1", "frac": 0.4, "perintah"}  saat segmen berlabel itu (dikomit) mencapai fraksi frac
                                                        (dikurangi MARGIN agar titik rem jatuh pada frac)
    {"saat": {"lengan": "SIAP_HOME"}, "setelah": 1.0, "perintah"}  setelah keadaan tercapai
    {"kondisi": "kosong", "atau_t": 40.0, "perintah"}      lengan di fase gripper kosong (paling lambat atau_t)"""

    def __init__(self, entri: list):
        self.entri = list(entri)
        self.i = 0
        self.t_lalu = None
        self.t_saat = None
        self.terjadi = []

    def berikut(self, rn: RunnerPanel):
        if self.i >= len(self.entri):
            return None
        e = self.entri[self.i]
        now = rn.now
        ok = False
        if 't' in e:
            ok = now >= e['t']
        elif 'fase' in e:
            c = next((c for c in rn.komit if c.label == e['fase'] and not c.rem
                      and (self.t_lalu is None or c.t0 >= self.t_lalu - 1e-9)), None)
            if c is not None:
                ok = now >= c.t0 + e.get('frac', 0.0) * (c.t1 - c.t0) - MARGIN
        elif e.get('kondisi') == 'putar_aktif':
            ok = any(kb.status == 'masuk' and not kb.putar_selesai and kb.t_siap - P.T_ENDAP - 0.9 <= now
                     <= kb.t_siap - P.T_ENDAP - 0.6 for kb in rn.kubus.values()) and rn.beku is None
        elif e.get('kondisi') == 'dua_sabuk':
            # kubus bergerak di sabuk masuk dan di sabuk keluar pada saat yang sama (K-H5)
            ks = rn.kubus.values()
            masuk = any(kb.status == 'masuk' and kb.t_pindah + 0.1 <= now <= kb.t_siap - P.T_ENDAP - 1.6
                        for kb in ks)
            keluar = any(kb.status == 'keluar' and kb.t_gerak_keluar + 0.1 <= now <= kb.t_gerak_keluar + 11.2
                         for kb in ks)
            ok = masuk and keluar and rn.beku is None
        elif e.get('kondisi') == 'kosong':
            # amandemen 1 (K-H8 tambahan): lengan bekerja di fase gripper kosong; paling lambat atau_t
            ok = ((rn.pn.lengan in (PN.JALAN, PN.TUNGGU) and rn.posisi in ('atas_ambil', 'atas_letak_bawa')
                   and not rn.menjepit(ceil_ms(now + MARGIN))) or now >= e.get('atau_t', math.inf))
        elif 'saat' in e:
            if self.t_saat is None and all(getattr(rn.pn, k) == v for k, v in e['saat'].items()):
                self.t_saat = now
            ok = self.t_saat is not None and now >= self.t_saat + e.get('setelah', 0.0)
        elif 'setelah' in e:
            ok = self.t_lalu is not None and now >= self.t_lalu + e['setelah'] or (self.t_lalu is None and
                                                                                   now >= e['setelah'])
        if not ok:
            return None
        self.i += 1
        self.t_lalu = now
        self.t_saat = None
        self.terjadi.append({**e, 't_kontroler': now})
        return e['perintah']


# ------------------------------------------------------------------ gz-transport
class KanalPanel:
    """/panel/perintah (masuk) dan /panel/status (keluar) lewat binding Python gz.transport13 (H4)."""

    def __init__(self):
        self.antre = deque()
        try:
            from gz.msgs10.stringmsg_pb2 import StringMsg
            from gz.transport13 import Node
        except ImportError as e:            # pragma: no cover
            print(f'gz.transport13 tidak tersedia ({e}); panel hanya dari skenario', flush=True)
            self.node = None
            return
        self.StringMsg = StringMsg
        self.node = Node()
        self.pub = self.node.advertise(TOPIK_STATUS, StringMsg)
        self.node.subscribe(StringMsg, TOPIK_PERINTAH, self._cb)

    def _cb(self, m):
        self.antre.append(m.data)

    def ambil(self):
        while self.antre:
            yield self.antre.popleft()

    def status(self, d: dict):
        if self.node is None:
            return
        m = self.StringMsg()
        m.data = json.dumps(d)
        self.pub.publish(m)


# ------------------------------------------------------------------ pemeriksaan paralel sebelum run
class _Rekam:
    """Pemeriksa tiruan: mencatat (segmen, rel) yang akan diperiksa periksa_rencana."""

    def __init__(self):
        self.daftar, self.cache = [], {}

    def __call__(self, seg, rel=None):
        from types import SimpleNamespace
        self.daftar.append((seg, rel))
        return SimpleNamespace(aman=True, pelanggaran=[], celah={})


def _periksa_satu(arg):
    seg, beban, rel = arg
    return AM.periksa(seg, beban, rel)


def periksa_paralel(pm: AM.Pemeriksa, daftar: list):
    """Isi cache Pemeriksa untuk semua (segmen, rel) unik secara paralel (hasil sama dengan berurutan)."""
    from multiprocessing import get_context
    unik = {}
    for seg, rel in daftar:
        k = seg.kunci() + ((None,) if rel is None else (tuple(np.round(rel[1], 9)),))
        if k not in pm.cache:
            unik.setdefault(k, (seg, rel))
    if not unik:
        return
    with get_context('spawn').Pool(min(len(unik), max(1, (os.cpu_count() or 4) - 2))) as pool:
        hasil = pool.map(_periksa_satu, [(seg, pm.beban, rel) for seg, rel in unik.values()])
    for k, h in zip(unik, hasil):
        pm.cache[k] = h


# ------------------------------------------------------------------ run
def jalankan(a) -> int:
    t_dinding0 = time.time()
    massa = a.massa[-1]
    kontroler = a.kontroler[0]
    label = a.label or f'panel_{kontroler}_{massa:g}'
    folder = SK.akar_hasil() / 'panel' / label
    folder.mkdir(parents=True, exist_ok=True)
    for f in list(folder.glob('run1*')) + list(folder.glob('foto/*.png')):
        f.unlink()
    n_maks = a.n if a.n_diberikan else None
    skenario = Skenario(json.loads(Path(a.skenario).read_text())) if a.skenario else None
    # pemeriksaan semua segmen unik sebelum run (rencana produksi 4 transfer + dari HOME + pulang)
    print('Memeriksa segmen unik ...', flush=True)
    r4 = P.buat(4, massa)
    pm = AM.Pemeriksa(massa + GR.massa_total())
    ekstra = [AM.gerak(S.HOME, AM.q_stasiun(b, True), label='dari_home') for b, _ in P.LINGKAR.values()]
    ekstra += [AM.gerak(AM.q_stasiun(b, True), S.HOME, label='ke_home') for b in KV.sabuk()]
    rekam = _Rekam()
    P.periksa_rencana(r4, pemeriksa=rekam)
    t_c = time.time()
    periksa_paralel(pm, rekam.daftar + [(sg, None) for sg in ekstra])
    h = P.periksa_rencana(r4, pemeriksa=pm)
    print(f'  {len(pm.cache)} segmen unik diperiksa dalam {time.time() - t_c:.0f} s', flush=True)
    for sg in ekstra:
        hp = pm(sg)
        for kk, v in hp.celah.items():
            h['celah_min'][kk] = min(h['celah_min'].get(kk, np.inf), v)
        if not hp.aman:
            h['aman'] = False
            h['pelanggaran'].append(f'{sg.label}: {hp.pelanggaran}')
    info = {'label': label, 'kontroler': kontroler, 'massa': massa, 'n': n_maks, 'durasi': a.durasi,
            'kecepatan': 'valid', 'faktor': 1.0, 'catatan': 'valid', 'panel': True, 'otomatis': a.otomatis,
            'skenario': a.skenario, 'periksa': {k: v for k, v in h.items() if k != 'pelanggaran'},
            'pelanggaran': h['pelanggaran'][:20], 'skala': SK.S, 'LA': LA, 'MARGIN': MARGIN}
    (folder / 'rencana.json').write_text(json.dumps(J.ke_json(info), indent=1))
    if not h['aman']:
        print('SEGMEN TIDAK AMAN:', h['pelanggaran'][:5], flush=True)
        return 2
    os.environ['ROS_DOMAIN_ID'] = str(a.domain)
    nama_run = 'run1'
    ft = folder / f'{nama_run}_world.sdf'
    r0 = P.RencanaProduksi(0, massa, 1.0, [], [], [], r4.objek, [], S.T_MULAI)
    sdf = PJ.sdf_produksi(r0, folder, nama_run, visual=KV.visual_konveyor(terus=True))
    sdf = sdf.replace('<pose_setiap>', f'<berkas_visual>{folder / (nama_run + "_visual.csv")}</berkas_visual>'
                      '<pose_setiap>', 1)
    sdf = sdf.replace('<sel_aktif>', f'<sel_aktif><estop>{VISUAL_ESTOP}</estop>', 1)      # H8
    ft.write_text(sdf)
    fp = folder / 'param_kontroler.yaml'
    fp.write_text(yaml.safe_dump({J.NAMA_KONTROLER: {'ros__parameters': MI.param_kontroler(kontroler)}}))
    foto = str(folder / 'foto') if a.foto else ''
    if foto:
        (folder / 'foto').mkdir(exist_ok=True)
    Gz = MI.kelas_gazebo(ft, foto, 'true', a.kamera if (a.gui or a.foto) else '', panel_gui=a.gui,
                         partisi=os.environ.get('GZ_PARTITION', ''))
    rek = PJ.PerekamAlir(folder / f'{nama_run}_log.f64')
    henti = {'minta': None}

    def sigint(_s, _f):
        if henti['minta'] is None:
            henti['minta'] = 'sigint'
            print('\nCtrl+C: runner panel berhenti', flush=True)
        else:
            raise KeyboardInterrupt
    lama = signal.signal(signal.SIGINT, sigint)
    gz = Gz(fp, folder / f'{nama_run}_launch.log', a.gui, 0.0)
    kanal = None
    f_kj = folder / f'{nama_run}_kejadian.csv'
    f_rtf = open(folder / 'rtf.csv', 'w', newline='')
    w_rtf = csv.writer(f_rtf)
    w_rtf.writerow(['dinding_s', 't_kontroler', 'rss_gz_mb'])
    f_sik = open(folder / 'siklus_runtime.csv', 'w', newline='')
    w_sik = csv.writer(f_sik)
    w_sik.writerow(['k', 'kubus', 'dari', 'ke', 't_mulai', 't_selesai', 'waktu_siklus_s', 'lekat', 'coba_ulang',
                    'cek_letak', 'rtf_siklus', 'dinding_s', 'status'])
    f_pl = open(folder / 'panel_log.csv', 'w', newline='')
    w_pl = csv.writer(f_pl)
    w_pl.writerow(['t_kontroler', 'dinding', 'sumber', 'perintah', 'subsistem', 'diterima', 'dari', 'ke', 'aksi',
                   'alasan'])
    f_st = open(folder / 'status_panel.jsonl', 'w')
    status = {'kode': 0, 'peristiwa': [], 'coba_ulang': {}, 'gagal_ambil': [], 'gagal_letak': [], 'potong': None,
              'terlambat': [], 't_rem': T_REM}
    rn = None
    try:
        kanal = KanalPanel()
        st_akhir = {'d': None, 't': 0.0}

        def kirim_status(d):
            st_akhir['d'] = d
            kanal.status(d)
            f_st.write(json.dumps(d) + '\n')
        perintah = PJ.Perintah(folder / f'{nama_run}_perintah.txt')
        rn = RunnerPanel(a, folder, perintah, rek, kirim_status, w_pl, n_maks)
        # garis teruji (amandemen 1): semua segmen gerak yang diperiksa aman sebelum run
        rn.garis = [(sg.q0.copy(), sg.q1.copy(), bool(sg.bawa), sg.durasi) for sg, _ in rekam.daftar
                    if sg.jenis == 'gerak']
        rn.garis += [(sg.q0.copy(), sg.q1.copy(), False, sg.durasi) for sg in ekstra]
        rn.hangatkan()
        if not PJ.rek_tunggu(rek, lambda: rek.t >= 0, 180):
            raise RuntimeError('kontroler tidak aktif dalam 180 s')
        if not PJ.rek_tunggu(rek, lambda: rek.pub.get_subscription_count() > 0, 30):
            raise RuntimeError('subscriber trajektori kontroler tidak ditemukan')
        status['t_kirim'] = rek.t
        status['dinding_kirim'] = time.time()
        status['dinding_kirim_rel'] = status['dinding_kirim'] - t_dinding0
        (folder / 'pid').write_text(str(os.getpid()))
        print(f'Panel siap pada t = {rek.t:.3f} s (domain {a.domain}, GZ_PARTITION '
              f'{os.environ.get("GZ_PARTITION", "(kosong)")}); perintah: gz topic -t {TOPIK_PERINTAH} '
              f'-m gz.msgs.StringMsg -p \'data: "lengan_start"\'; status: gz topic -e -t {TOPIK_STATUS}', flush=True)
        rn.catat('runner', teks='panel siap')
        if a.otomatis:
            rn.perintah('lengan_start', 'otomatis')
            rn.perintah('konv_start', 'otomatis')
        rtf_akhir, rss_t = (time.time(), rek.t), 0.0
        pgid = os.getpgid(gz.p.pid)
        t_status = 0.0
        rtf_info = {'rtf': ''}
        while True:
            rek.spin(PERIODE)
            now_d = time.time()
            if now_d - rtf_akhir[0] >= 1.0:
                rtf_info['rtf'] = f'{(rek.t - rtf_akhir[1]) / (now_d - rtf_akhir[0]):.3f}'
                rss = ''
                if now_d - rss_t >= 10.0:
                    rss, rss_t = f'{PJ.rss_gz(pgid):.1f}', now_d
                w_rtf.writerow([f'{now_d - t_dinding0:.2f}', f'{rek.t:.3f}', rss])
                f_rtf.flush()
                rtf_akhir = (now_d, rek.t)
            if gz.p.poll() is not None:
                raise RuntimeError('proses Gazebo berhenti')
            for teks in kanal.ambil():
                rn.perintah(teks, 'topik')
            if skenario is not None:
                p = skenario.berikut(rn)
                if p is not None:
                    rn.perintah(p, 'skenario')
            rn.baca_kejadian(f_kj)
            rn.proses_internal()
            rn.perbarui_estop()
            rn.perbarui_kosong()
            rn.rencanakan_konveyor()
            if rn.lanjut_tunda and rn.jembatan_siap() and rn.pn.lengan == PN.JALAN:
                rn.lanjut_rem()
            rn.rencanakan_lengan()
            rn.periksa_audit()
            rn.periksa_transfer_selesai(w_sik, lambda: rtf_info['rtf'])
            f_sik.flush()
            f_pl.flush()
            if now_d - t_status >= 0.2:
                kirim_status(rn.status())
                t_status = now_d
            if henti['minta']:
                rn.selesai_alasan = henti['minta']
                break
            if a.durasi and rek.t >= a.durasi:
                rn.selesai_alasan = 'durasi'
                break
            if (a.otomatis and n_maks is not None and len(rn.transfer_selesai) >= n_maks
                    and rn.pn.lengan == PN.SIAP_HOME and rn.konveyor_kosong()
                    and rn.t_home_akhir is not None and rek.t >= rn.t_home_akhir + S.T_TUNGGU):
                rn.selesai_alasan = 'n_tercapai'
                break
        rek.spin(0.3)
        rn.baca_kejadian(f_kj)
    except Exception as e:  # noqa: BLE001
        import traceback
        traceback.print_exc()
        status['kode'] = 1
        status['galat'] = repr(e)
    finally:
        signal.signal(signal.SIGINT, lama)
        gz.tutup()
        status['baris_log'] = rek.n
        status['t_akhir'] = rek.t
        status['dinding_s'] = time.time() - t_dinding0
        if rn is not None:
            status['peristiwa'] = rn.peristiwa
            status['selesai'] = rn.selesai_alasan
            status['t_akhir_ref'] = rn.t_ujung
            status['keadaan_akhir'] = {'lengan': rn.pn.lengan, 'konveyor': rn.pn.konveyor}
            status['transfer_selesai'] = len(rn.transfer_selesai)
            status['audit_gagal'] = rn.n_audit_gagal
            if skenario is not None:
                status['skenario_terjadi'] = skenario.terjadi
            rn.simpan()
            if rn.exe is not None:
                rn.exe.shutdown(wait=False, cancel_futures=True)
            info['n'] = len(rn.transfer_selesai)
            (folder / 'rencana.json').write_text(json.dumps(J.ke_json(info), indent=1))
        rek.tutup()
        for f in (f_rtf, f_sik, f_pl, f_st):
            f.close()
        (folder / 'status.json').write_text(json.dumps(J.ke_json(status), indent=1))
    print(f'Selesai: {status.get("transfer_selesai")} transfer, alasan {status.get("selesai")}, kode {status["kode"]}, '
          f'hasil di {folder}', flush=True)
    return status['kode']
