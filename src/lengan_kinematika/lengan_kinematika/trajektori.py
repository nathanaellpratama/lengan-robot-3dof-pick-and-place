"""Trajektori ruang sendi kubik/kuintik dengan via point, dan validasi SELURUH titik lintasan.

Trajektori = daftar titik (waktu, q, qd, qdd). Di antara dua titik berurutan dipakai polinomial:
- kuintik (derajat 5): posisi, kecepatan, percepatan cocok di kedua ujung
- kubik (derajat 3): posisi dan kecepatan cocok di kedua ujung

Rumus `_koefisien` sama persis dengan `interpolasi()` di plugin C++ lengan_kontroler, sehingga
referensi yang divalidasi di sini adalah referensi yang dijalankan kontroler (dicek uji tahap 4).

Tanpa ROS; bisa diuji dengan pytest.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from . import dinamika as D
from . import kinematika as K
from . import skala as SK
from . import validasi as V

PROFIL = ('kuintik', 'kubik')


@dataclass
class Titik:
    t: float                 # s, relatif terhadap awal trajektori
    q: np.ndarray
    qd: np.ndarray
    qdd: np.ndarray


@dataclass
class Trajektori:
    titik: list[Titik]
    profil: str = 'kuintik'

    @property
    def durasi(self) -> float:
        return self.titik[-1].t

    def sampel(self, t):
        """q, qd, qdd pada waktu t (skalar atau array). Sebelum 0: titik pertama;
        sesudah durasi: titik terakhir dengan kecepatan dan percepatan nol."""
        t = np.atleast_1d(np.asarray(t, float))
        q = np.empty((t.size, 3)); qd = np.zeros_like(q); qdd = np.zeros_like(q)
        waktu = np.array([p.t for p in self.titik])
        for i, ti in enumerate(t):
            if ti < 0.0:
                q[i] = self.titik[0].q
                continue
            if ti >= waktu[-1]:
                q[i] = self.titik[-1].q
                continue
            k = min(int(np.searchsorted(waktu, ti, side='right')) - 1, len(waktu) - 2)
            a, b = self.titik[k], self.titik[k + 1]
            c = _koefisien(a, b, self.profil)
            s = ti - a.t
            pw = s ** np.arange(6)
            q[i] = c @ pw
            qd[i] = (c[:, 1:] * np.arange(1, 6)) @ pw[:5]
            qdd[i] = (c[:, 2:] * np.array([2, 6, 12, 20])) @ pw[:4]
        return q, qd, qdd


def _koefisien(a: Titik, b: Titik, profil: str) -> np.ndarray:
    """Koefisien polinomial c[j, 0..5] per sendi untuk segmen a -> b (variabel s = t - a.t)."""
    T = b.t - a.t
    h = b.q - a.q
    v0, v1 = a.qd, b.qd
    c = np.zeros((3, 6))
    c[:, 0] = a.q
    c[:, 1] = v0
    if profil == 'kuintik':
        a0, a1 = a.qdd, b.qdd
        c[:, 2] = a0 / 2.0
        c[:, 3] = (20 * h - (8 * v1 + 12 * v0) * T - (3 * a0 - a1) * T ** 2) / (2 * T ** 3)
        c[:, 4] = (-30 * h + (14 * v1 + 16 * v0) * T + (3 * a0 - 2 * a1) * T ** 2) / (2 * T ** 4)
        c[:, 5] = (12 * h - 6 * (v1 + v0) * T + (a1 - a0) * T ** 2) / (2 * T ** 5)
    elif profil == 'kubik':
        c[:, 2] = (3 * h - (2 * v0 + v1) * T) / T ** 2
        c[:, 3] = (-2 * h + (v0 + v1) * T) / T ** 3
    else:
        raise ValueError(f'profil harus salah satu dari {PROFIL}')
    return c


def kecepatan_via(q_via, waktu, henti) -> np.ndarray:
    """Kecepatan di tiap via point (heuristik Spong). Titik awal, akhir, dan titik 'henti'
    berkecepatan nol. Titik lain: rata-rata kemiringan dua segmen di sekitarnya bila
    tandanya sama, nol bila tanda berbeda (sendi berbalik arah di titik itu)."""
    q_via = np.asarray(q_via, float)
    v = np.zeros_like(q_via)
    for i in range(1, len(q_via) - 1):
        if henti[i]:
            continue
        m1 = (q_via[i] - q_via[i - 1]) / (waktu[i] - waktu[i - 1])
        m2 = (q_via[i + 1] - q_via[i]) / (waktu[i + 1] - waktu[i])
        v[i] = np.where(np.sign(m1) == np.sign(m2), 0.5 * (m1 + m2), 0.0)
    return v


def durasi_segmen(qa, qb, v_maks: float, t_min: float = 0.5) -> float:
    """Durasi segmen supaya kecepatan puncak kuintik (1.875 |dq| / T) tidak melebihi v_maks.
    Durasi yang sama dipakai untuk profil kubik (puncak 1.5 |dq| / T) agar adil.
    Hasil dibulatkan ke atas ke kelipatan 1 ms."""
    dq = float(np.max(np.abs(np.asarray(qb) - np.asarray(qa))))
    # dibulatkan ke atas ke kelipatan 1 ms (= langkah kontroler): titik trajektori jatuh tepat
    # pada langkah kontroler dan waktu titik terkirim tanpa pembulatan nanodetik
    return max(t_min, np.ceil(round(1.875 * dq / v_maks * 1000, 6)) / 1000)


def buat(q_via, durasi, profil: str = 'kuintik', henti=None) -> Trajektori:
    """Trajektori melalui via point q_via[0..n] dengan durasi segmen durasi[0..n-1].
    henti[i] = True -> lengan berhenti di titik i (kecepatan nol), mis. saat mengambil objek.
    Percepatan di via point = 0 (kuintik)."""
    q_via = np.asarray(q_via, float)
    if len(durasi) != len(q_via) - 1:
        raise ValueError('jumlah durasi harus = jumlah via point - 1')
    if profil not in PROFIL:
        raise ValueError(f'profil harus salah satu dari {PROFIL}')
    waktu = np.concatenate([[0.0], np.cumsum(durasi)])
    henti = [True] * len(q_via) if henti is None else list(henti)
    v = kecepatan_via(q_via, waktu, henti)
    return Trajektori([Titik(float(waktu[i]), q_via[i].copy(), v[i], np.zeros(3))
                       for i in range(len(q_via))], profil)


def dari_kartesian(p_via, q_awal, v_maks: float, profil: str = 'kuintik', henti=None,
                   t_min: float = 0.5, margin: float = 0.0, diam: float = 0.0):
    """Via point Kartesian (posisi ujung) -> sudut sendi dengan ik_aman (siku atas, solusi
    terdekat dengan titik sebelumnya) -> trajektori. q_awal = pose saat ini (titik ke-0).
    henti[i] = True -> lengan berhenti di p_via[i]; bila diam > 0, lengan juga DIAM selama
    `diam` detik di titik henti (kecuali titik terakhir), mis. untuk menutup/membuka gripper.
    Mengembalikan (Trajektori, q_via) dengan q_via = [q_awal, q(p_via[0]), ...]."""
    q_via = [np.asarray(q_awal, float)]
    for p in p_via:
        s = V.ik_aman(np.asarray(p, float), siku='atas', q_ref=q_via[-1], margin=margin)
        q_via.append(np.asarray(s.q, float))
    henti = [True] * len(p_via) if henti is None else list(henti)
    q_list, durasi, hen = [q_via[0]], [], [True]
    for i in range(1, len(q_via)):
        durasi.append(durasi_segmen(q_list[-1], q_via[i], v_maks, t_min))
        q_list.append(q_via[i]); hen.append(henti[i - 1])
        if henti[i - 1] and diam > 0 and i < len(q_via) - 1:
            durasi.append(diam)                  # segmen diam: titik sama, kecepatan nol
            q_list.append(q_via[i]); hen.append(True)
    return buat(q_list, durasi, profil, hen), np.array(q_via)


@dataclass
class HasilLintasan:
    jumlah_titik: int
    z_min: float                     # titik terendah lengan sepanjang lintasan (m)
    celah_kolom_min: float           # celah link3-kolom terkecil (m)
    qd_maks: np.ndarray              # kecepatan referensi maksimum per sendi (rad/s)
    tau_maks: np.ndarray             # torsi model maksimum (dengan beban bila diberikan) per sendi (N·m)
    pelanggaran: list[str] = field(default_factory=list)

    @property
    def aman(self) -> bool:
        return not self.pelanggaran

    def __str__(self):
        ringkas = (f'{self.jumlah_titik} titik, z_min {self.z_min * 1000:.1f} mm, '
                   f'celah kolom {self.celah_kolom_min * 1000:.1f} mm, '
                   f'|qd| maks {np.round(self.qd_maks, 3)}, |tau| maks {np.round(self.tau_maks, 3)}')
        return ('AMAN: ' if self.aman else 'TIDAK AMAN: ' + '; '.join(self.pelanggaran[:5]) + ' | ') + ringkas


def validasi_lintasan(traj: Trajektori, dt: float = 0.001, margin: float = 0.0,
                      v_maks: float = SK.KECEPATAN_MAKS, tau_maks: float = D.TORSI_MAKS,
                      beban: float = 0.0) -> HasilLintasan:
    """Cek SETIAP titik referensi (tiap dt, sama dengan laju kontroler):
    batas sendi, lantai dan kolom (validasi.validasi), kecepatan <= v_maks, dan torsi model
    M qdd + c + B qd + G (termasuk `beban` kg di ujung) <= tau_maks. Pose akhir aman saja tidak cukup:
    interpolasi bisa melewati pose yang menembus lantai walaupun kedua ujungnya aman."""
    t = np.arange(0.0, traj.durasi + 0.5 * dt, dt)
    q, qd, qdd = traj.sampel(t)
    pel = []
    z_min, celah = np.inf, np.inf
    tau_m = np.zeros(3)
    for i in range(len(t)):
        if not K.dalam_batas(q[i]):
            pel.append(f't={t[i]:.3f}: di luar batas sendi')
        h = V.validasi(q[i], margin)
        z_min = min(z_min, min(h.z_min.values()))
        celah = min(celah, h.celah_kolom)
        if not h.aman:
            pel.append(f't={t[i]:.3f}: {h}')
        tau = D.matriks_inersia(q[i], beban) @ qdd[i] + D.coriolis(q[i], qd[i], beban) \
            + D.B_SENDI * qd[i] + D.gravitasi(q[i], beban)
        tau_m = np.maximum(tau_m, np.abs(tau))
    vm = np.abs(qd).max(axis=0)
    if (vm > v_maks).any():
        pel.append(f'kecepatan referensi {np.round(vm, 3)} > {v_maks} rad/s')
    if (tau_m > tau_maks).any():
        pel.append(f'torsi model {np.round(tau_m, 3)} > {tau_maks} N·m')
    return HasilLintasan(len(t), float(z_min), float(celah), vm, tau_m, pel)
