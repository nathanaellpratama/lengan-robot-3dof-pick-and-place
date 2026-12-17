"""Skenario uji yang bisa diulang persis. Dipakai SAMA untuk PID (tahap 4) dan PID-fuzzy (tahap 5).

Setiap run: Gazebo baru, lengan muncul di HOME dan langsung ditahan kontroler, referensi mulai
pada waktu kontroler T_MULAI (detik sejak kontroler aktif, dihitung dari jumlah langkah fisika,
jadi sama persis di setiap run), lalu direkam sampai T_TUNGGU detik setelah referensi berhenti.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from lengan_kinematika import kinematika as K
from lengan_kinematika import skala as SK
from lengan_kinematika import trajektori as T
from lengan_kinematika import validasi as V

HOME = np.array([0.0, 0.5, -1.0])          # pose awal/home (tidak singular)
T_MULAI = 2.0                              # s, waktu kontroler saat referensi mulai
T_TUNGGU = 2.0                             # s, rekam setelah referensi selesai

# Pick and place: posisi objek dan tujuan diketahui (tanpa penglihatan), ketinggian di atasnya.
# Nilai skala 1; pada skala s: posisi x s, beban x s^3, V_MAKS x s^-0.5 (Froude), sudut dan waktu tetap.
_p, _m = SK.panjang, SK.massa
OBJEK = (_p(0.22), _p(0.12), _p(0.04))
TUJUAN = (_p(0.18), _p(-0.18), _p(0.04))
TINGGI_ATAS = _p(0.08)
V_MAKS = 1.0 * SK.S ** -0.5                # rad/s, kecepatan puncak referensi tiap segmen
T_DIAM = 0.5                               # s, diam di titik ambil/letak (waktu gripper)

# Tahap 5: skenario PENYETELAN (hanya untuk memilih parameter fuzzy c) dipisah dari skenario
# EVALUASI (dipakai untuk membandingkan kontroler). Posisi, target step, dan beban berbeda.
BEBAN_PENYETELAN = (_m(0.05), _m(0.15))    # kg (skala 1)
BEBAN_EVALUASI = (_m(0.0), _m(0.1), _m(0.2))  # kg (skala 1)
SKENARIO_PENYETELAN = ('setel_pnp', 'setel_step')
SKENARIO_EVALUASI = ('tahan', 'step', 'pnp_kuintik', 'pnp_kubik', 'pnp_derau')
# hanya untuk memeriksa kode berjalan benar (bukan penyetelan, bukan evaluasi kinerja)
SKENARIO_UJI_FUNGSI = ('uji_fungsi', 'uji_fungsi_derau')

# Derau/kuantisasi sensor (dibekukan tahap 5 langkah 3): encoder 14-bit + Gaussian, kecepatan dari
# beda mundur posisi terkuantisasi + tapis orde 1. Diterapkan di plugin pada nilai yang DIBACA
# kontroler; metrik tetap dari keadaan asli simulator.
DERAU = dict(aktif=True, bit=14, sigma=1.0e-4, tau_v=0.005, benih=2026)

SKENARIO = {
    # syarat 4: G(q) saja (semua gain nol), lengan harus bertahan di HOME
    'g_saja': dict(jenis='tahan', durasi=10.0, param=dict(kp=[0.0] * 3, ki=[0.0] * 3, kd=[0.0] * 3)),
    # menahan HOME dengan PID + G(q): respons awal setelah spawn
    'tahan': dict(jenis='tahan', durasi=5.0),
    # respons step (overshoot, settling time klasik); juga menguji saturasi dan anti-windup
    'step': dict(jenis='step', target=(0.3, 0.75, -1.35)),
    # pick and place lengkap dengan via point, kuintik dan kubik (durasi segmen sama)
    'pnp_kuintik': dict(jenis='pnp', profil='kuintik'),
    'pnp_kubik': dict(jenis='pnp', profil='kubik'),
    # pembanding syarat 3: kompensasi gravitasi dimatikan, gain sama
    'pnp_kuintik_tanpa_g': dict(jenis='pnp', profil='kuintik', param=dict(kompensasi_gravitasi=False)),
    # --- penyetelan (tahap 5): posisi objek/tujuan lain, arah gerak lain, ketinggian lain ---
    'setel_pnp': dict(jenis='pnp', profil='kuintik', objek=(_p(0.26), _p(-0.08), _p(0.05)),
                      tujuan=(_p(0.10), _p(0.24), _p(0.04)), tinggi=_p(0.06)),
    'setel_step': dict(jenis='step', target=(-0.25, 0.70, -1.20)),
    # --- evaluasi dengan derau sensor (beban tetap 0.1 kg) ---
    'pnp_derau': dict(jenis='pnp', profil='kuintik', beban=_m(0.1), param=dict(derau=DERAU)),
    # --- uji fungsi kode (galat besar -> gain di batas, lalu kembali nominal; derau saat diam) ---
    'uji_fungsi': dict(jenis='step', target=(0.05, 0.55, -1.05)),
    'uji_fungsi_derau': dict(jenis='tahan', durasi=3.0, param=dict(derau=DERAU)),
}


@dataclass
class Henti:
    """Titik di mana referensi berhenti (untuk overshoot dan settling time)."""
    t_tiba: float          # waktu kontroler saat referensi tiba (step: saat lompat)
    t_lanjut: float        # waktu kontroler saat referensi bergerak lagi / akhir rekaman
    q_awal_segmen: np.ndarray
    q_target: np.ndarray
    nama: str


@dataclass
class Rencana:
    nama: str
    jenis: str
    traj: T.Trajektori | None
    t_akhir: float                          # waktu kontroler akhir rekaman
    henti: list[Henti] = field(default_factory=list)
    param: dict = field(default_factory=dict)
    validasi: str = ''
    p_via: list = field(default_factory=list)
    beban: float | None = None              # kg; None = ditentukan runner (--beban)
    derau: bool = False                     # sensor berderau (syarat 'stabil' khusus derau)


def titik_pnp(objek=OBJEK, tujuan=TUJUAN, tinggi=TINGGI_ATAS) -> tuple[list, list[bool], list[str]]:
    """Via point Kartesian pick and place dan penanda berhenti."""
    atas_o = (objek[0], objek[1], objek[2] + tinggi)
    atas_t = (tujuan[0], tujuan[1], tujuan[2] + tinggi)
    p = [atas_o, objek, atas_o, atas_t, tujuan, atas_t, tuple(K.fk(HOME))]
    henti = [False, True, False, False, True, False, True]
    nama = ['atas_objek', 'ambil', 'atas_objek', 'atas_tujuan', 'letak', 'atas_tujuan', 'home']
    return p, henti, nama


def siapkan(nama: str, beban: float = 0.0) -> Rencana:
    """Bangun referensi skenario dan VALIDASI seluruh titiknya sebelum dijalankan.
    `beban` (kg di ujung) hanya mempengaruhi cek torsi model; referensinya sama untuk semua beban."""
    s = SKENARIO[nama]
    if s.get('beban') is not None:
        beban = s['beban']                  # skenario dengan beban tetap (mis. pnp_derau)
    r = _siapkan(nama, s, beban)
    r.beban = s.get('beban')
    r.derau = bool(s.get('param', {}).get('derau', {}).get('aktif', False))
    return r


def _siapkan(nama: str, s: dict, beban: float) -> Rencana:
    param = dict(s.get('param', {}))
    if s['jenis'] == 'tahan':
        return Rencana(nama, 'tahan', None, s['durasi'], [], param, 'tanpa gerak (tahan HOME)')

    if s['jenis'] == 'step':
        q1 = np.asarray(s['target'], float)
        # referensi melompat; jalur gerak aktual tidak diketahui sebelumnya, jadi divalidasi
        # garis lurus ruang sendi HOME -> target (pendekatan) + pose akhir; jalur aktual
        # dicek lagi dari data rekaman
        jalur = T.buat([HOME, q1], [1.0], 'kuintik')
        h = T.validasi_lintasan(jalur, v_maks=np.inf, tau_maks=np.inf)
        if not h.aman:
            raise V.TabrakanFisik(f'step {nama}: {h}')
        traj = T.Trajektori([T.Titik(0.0, q1, np.zeros(3), np.zeros(3))], 'kuintik')
        t_akhir = T_MULAI + 3.0
        return Rencana(nama, 'step', traj, t_akhir,
                       [Henti(T_MULAI, t_akhir, HOME.copy(), q1, 'step')], param,
                       f'garis sendi HOME->target: {h}')

    # pick and place
    p, henti, label = titik_pnp(s.get('objek', OBJEK), s.get('tujuan', TUJUAN),
                                s.get('tinggi', TINGGI_ATAS))
    traj, q_via = T.dari_kartesian(p, HOME, V_MAKS, s['profil'], henti, diam=T_DIAM)
    h = T.validasi_lintasan(traj, beban=beban)
    if not h.aman:
        raise V.TabrakanFisik(f'{nama}: {h}')
    t_akhir = T_MULAI + traj.durasi + T_TUNGGU
    # titik henti = titik berkecepatan nol yang dicapai dari posisi berbeda (termasuk via point
    # yang kecepatannya nol karena sendi berbalik arah di sana); referensi bergerak
    # lagi setelah segmen diam (bila ada) atau langsung, titik terakhir sampai akhir rekaman
    hs, k_via = [], 1
    titik = traj.titik
    for i in range(1, len(titik)):
        a_, b_ = titik[i - 1], titik[i]
        if np.allclose(b_.qd, 0) and not np.allclose(a_.q, b_.q):
            # awal segmen menuju titik ini = titik henti sebelumnya (untuk overshoot relatif)
            j = i - 1
            while j > 0 and not np.allclose(titik[j].qd, 0):
                j -= 1
            if i == len(titik) - 1:
                t_lanjut = t_akhir
            elif np.allclose(titik[i + 1].q, b_.q):
                t_lanjut = T_MULAI + titik[i + 1].t
            else:
                t_lanjut = T_MULAI + b_.t
            while not np.allclose(q_via[k_via], b_.q):     # cari nama via point ini
                k_via += 1
            hs.append(Henti(T_MULAI + b_.t, t_lanjut, titik[j].q.copy(), b_.q.copy(),
                            label[k_via - 1]))
    return Rencana(nama, 'pnp', traj, t_akhir, hs, param, str(h), p)
