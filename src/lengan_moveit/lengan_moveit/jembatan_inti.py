"""Logika jembatan FollowJointTrajectory -> kontroler sendi, tanpa ROS (bisa diuji pytest).

Alur satu goal (rancangan tahap 6, docs/penjelasan.md):
  1. ubah titik goal ke Trajektori (urutan sendi joint1..3, cek format sama dengan plugin C++)
  2. titik pertama harus dekat referensi yang sedang ditahan kontroler (TOL_AWAL), lalu
     diganti PERSIS dengan referensi itu supaya referensi tidak melompat
  3. validasi SETIAP 1 ms (interpolasi identik C++): batas sendi, lantai/kolom (validasi.validasi),
     |qd| <= 3 rad/s, torsi model <= 5 N·m dengan beban 0.2 kg
  3b. (opsional, tahap 7D) link2/link3 berjarak >= 2 mm x s dari rintangan kotak (konveyor)
  2b. pose AKHIR harus bahu depan / siku atas (cabang.jaga_cabang; tambahan setelah langkah B:
     ik_aman dengan q_ref bisa memberi cabang lain di dekat sumbu)
  4. selesai ditentukan dari /joint_states (R2): waktu >= durasi dan |q - q_akhir| <= TOL_SELESAI
     terus-menerus selama JENDELA_SELESAI; batas waktu durasi + TAMBAHAN_TIMEOUT
"""
from __future__ import annotations

import numpy as np

from concurrent.futures import ProcessPoolExecutor

from lengan_kinematika import dinamika as D
from lengan_kinematika import skala as SK
from lengan_kinematika import kinematika as K
from lengan_kinematika import trajektori as T
from lengan_kinematika import validasi as V

from . import cabang as C
from . import rintangan as RT

SENDI = ('joint1', 'joint2', 'joint3')
TOL_AWAL = 0.01            # rad, titik pertama vs referensi yang sedang ditahan
TOL_SELESAI = 2e-3         # rad, |q - q_akhir| per sendi (<= 0.7 mm di ujung pada 0.35 m)
JENDELA_SELESAI = 0.1      # s, lama berturut-turut dalam toleransi
TAMBAHAN_TIMEOUT = 2.0     # s, batas waktu = durasi + ini
BEBAN_VALIDASI = SK.massa(0.2)       # kg, beban terberat evaluasi (torsi model dicek dengan beban ini)
V_MAKS_FISIK = SK.KECEPATAN_MAKS         # rad/s, batas URDF
# Pose aman (margin 5 mm) yang jalur lurus sendinya dari HOME menembus lantai (link3, -10 mm):
# contoh uji bahwa validasi memeriksa SELURUH lintasan, bukan hanya kedua ujung
KASUS_LANTAI_DARI_HOME = (0.0, 0.05, -2.55)


class GoalDitolak(Exception):
    """Goal tidak dieksekusi (format, titik awal, atau validasi lintasan gagal)."""


def dari_titik(nama_sendi, titik) -> T.Trajektori:
    """titik = daftar (t, pos, vel, acc) dengan urutan sesuai nama_sendi; vel/acc boleh kosong.
    Syarat sama dengan plugin C++: semua sendi ada, titik pertama t = 0, waktu naik.
    Percepatan harus ada di semua titik (kuintik) atau tidak ada sama sekali (kubik)."""
    nama_sendi = list(nama_sendi)
    if sorted(nama_sendi) != sorted(SENDI):
        raise GoalDitolak(f'sendi harus {SENDI}, diterima {nama_sendi}')
    idx = [nama_sendi.index(s) for s in SENDI]
    if not titik:
        raise GoalDitolak('tidak ada titik')
    ada_acc = [len(p[3]) > 0 for p in titik]
    if any(ada_acc) and not all(ada_acc):
        raise GoalDitolak('percepatan hanya ada di sebagian titik')
    hasil, t_lalu = [], None
    for t, pos, vel, acc in titik:
        if len(pos) != 3 or len(vel) not in (0, 3) or len(acc) not in (0, 3):
            raise GoalDitolak('ukuran posisi/kecepatan/percepatan tidak 3')
        if (t_lalu is None and t != 0.0) or (t_lalu is not None and t <= t_lalu):
            raise GoalDitolak('waktu titik harus mulai 0 dan naik')
        ambil = lambda v: np.array([v[i] for i in idx], float) if len(v) else np.zeros(3)
        hasil.append(T.Titik(float(t), ambil(pos), ambil(vel), ambil(acc)))
        t_lalu = t
    return T.Trajektori(hasil, 'kuintik' if all(ada_acc) else 'kubik')


def ganti_titik_awal(traj: T.Trajektori, q_ref, tol: float = TOL_AWAL) -> float:
    """Titik pertama := referensi yang sedang ditahan (bila selisih <= tol). Kembalikan selisih."""
    q_ref = np.asarray(q_ref, float)
    selisih = float(np.abs(traj.titik[0].q - q_ref).max())
    if selisih > tol:
        raise GoalDitolak(f'titik pertama berjarak {selisih * 1000:.1f} mrad dari referensi '
                          f'saat ini (toleransi {tol * 1000:.1f} mrad)')
    traj.titik[0].q = q_ref.copy()
    return selisih


def _periksa_potongan(traj, t, beban, rintangan=()):
    """Isi loop trajektori.validasi_lintasan untuk sebagian waktu t (fungsi dasar yang sama)."""
    q, qd, qdd = traj.sampel(t)
    pel, z_min, celah, tau_m = [], np.inf, np.inf, np.zeros(3)
    for i in range(len(t)):
        if not K.dalam_batas(q[i]):
            pel.append(f't={t[i]:.3f}: di luar batas sendi')
        h = V.validasi(q[i], 0.0)
        z_min = min(z_min, min(h.z_min.values()))
        celah = min(celah, h.celah_kolom)
        if not h.aman:
            pel.append(f't={t[i]:.3f}: {h}')
        if rintangan:                         # tahap 7D: kotak statis (konveyor)
            c = RT.celah(q[i], rintangan)
            if c < RT.CELAH_MIN:
                pel.append(f't={t[i]:.3f}: link ke rintangan {1e3 * c:.1f} mm < {1e3 * RT.CELAH_MIN:.1f} mm')
        tau = D.matriks_inersia(q[i], beban) @ qdd[i] + D.coriolis(q[i], qd[i], beban) \
            + D.B_SENDI * qd[i] + D.gravitasi(q[i], beban)
        tau_m = np.maximum(tau_m, np.abs(tau))
    return pel, z_min, celah, np.abs(qd).max(axis=0), tau_m


def validasi_paralel(traj: T.Trajektori, beban: float = BEBAN_VALIDASI,
                     v_maks: float = V_MAKS_FISIK, pool: ProcessPoolExecutor | None = None,
                     n_potong: int = 1, rintangan=()) -> T.HasilLintasan:
    """Hasil SAMA PERSIS dengan trajektori.validasi_lintasan(traj, dt=1 ms, margin=0, v_maks, beban)
    (dicek test_jembatan), tetapi waktu dibagi ke beberapa proses: validasi Python ~1.4 ms per
    titik terlalu lambat untuk dijalankan berurutan sebelum eksekusi."""
    dt = 0.001
    t = np.arange(0.0, traj.durasi + 0.5 * dt, dt)
    potong = [x for x in np.array_split(t, max(1, min(n_potong, len(t)))) if len(x)]
    if pool is None:
        bagian = [_periksa_potongan(traj, x, beban, rintangan) for x in potong]
    else:
        bagian = list(pool.map(_periksa_potongan, [traj] * len(potong), potong,
                               [beban] * len(potong), [rintangan] * len(potong)))
    pel = [x for b in bagian for x in b[0]]
    z_min = min(b[1] for b in bagian)
    celah = min(b[2] for b in bagian)
    vm = np.max([b[3] for b in bagian], axis=0)
    tau_m = np.max([b[4] for b in bagian], axis=0)
    if (vm > v_maks).any():
        pel.append(f'kecepatan referensi {np.round(vm, 3)} > {v_maks} rad/s')
    if (tau_m > D.TORSI_MAKS).any():
        pel.append(f'torsi model {np.round(tau_m, 3)} > {D.TORSI_MAKS} N·m')
    return T.HasilLintasan(len(t), float(z_min), float(celah), vm, tau_m, pel)


def periksa_lintasan(traj: T.Trajektori, beban: float = BEBAN_VALIDASI, pool=None,
                     n_potong: int = 1, rintangan=()) -> T.HasilLintasan:
    """Validasi setiap 1 ms; raise GoalDitolak bila ada titik yang gagal."""
    h = validasi_paralel(traj, beban, V_MAKS_FISIK, pool, n_potong, rintangan)
    if not h.aman:
        raise GoalDitolak(f'lintasan ditolak validasi: {h}')
    return h


def siapkan(nama_sendi, titik, q_ref, beban: float = BEBAN_VALIDASI, tol_awal: float = TOL_AWAL,
            pool=None, n_potong: int = 1, rintangan=()):
    """Langkah 1-3. Kembalikan (trajektori siap kirim, selisih titik awal, hasil validasi)."""
    traj = dari_titik(nama_sendi, titik)
    try:
        C.jaga_cabang(traj.titik[-1].q, 'pose akhir')
    except C.CabangDitolak as e:
        raise GoalDitolak(str(e)) from None
    selisih = ganti_titik_awal(traj, q_ref, tol_awal)
    h = periksa_lintasan(traj, beban, pool, n_potong, rintangan)
    return traj, selisih, h


def trajektori_tahan(q) -> T.Trajektori:
    """Satu titik di t = 0: kontroler langsung menahan q (dipakai saat goal dibatalkan)."""
    return T.Trajektori([T.Titik(0.0, np.asarray(q, float).copy(), np.zeros(3), np.zeros(3))],
                        'kuintik')


class PenandaSelesai:
    """Status goal dari /joint_states (R2). Waktu = waktu simulasi (s)."""

    def __init__(self, q_akhir, durasi: float, t_kirim: float, tol: float = TOL_SELESAI,
                 jendela: float = JENDELA_SELESAI, tambahan: float = TAMBAHAN_TIMEOUT):
        self.q_akhir = np.asarray(q_akhir, float)
        self.durasi, self.t_kirim = durasi, t_kirim
        self.tol, self.jendela, self.tambahan = tol, jendela, tambahan
        self.t_masuk = None
        self.galat = np.full(3, np.nan)

    def perbarui(self, t: float, q) -> str:
        """'berjalan', 'selesai', atau 'timeout'."""
        s = t - self.t_kirim
        self.galat = np.asarray(q, float) - self.q_akhir
        if s >= self.durasi and np.abs(self.galat).max() <= self.tol:
            if self.t_masuk is None:
                self.t_masuk = t
            if t - self.t_masuk >= self.jendela - 1e-9:
                return 'selesai'
        else:
            self.t_masuk = None
        if s > self.durasi + self.tambahan:
            return 'timeout'
        return 'berjalan'
