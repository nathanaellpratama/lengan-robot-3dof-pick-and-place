"""Mode produksi (FASE 2, P1): segmen gerak henti-ke-henti, Jalur A antar-misi, dan pemeriksaannya.

Lihat docs/produksi_rancangan.md bagian 3-4. Tanpa ROS (bisa diuji dengan pytest).

Segmen = gerak kuintik henti-ke-henti (kecepatan dan percepatan nol di kedua ujung) atau tahan
(pose tetap). Trajektori produksi = rangkaian segmen; karena setiap sambungan diam, memeriksa
setiap segmen unik sekali (cache) sama dengan memeriksa seluruh trajektori.

Jalur A: atas_letak(c) -> atas_ambil(c+1) pada z_aman. Kedua stasiun pada rho yang sama, jadi
solusi IK siku atas hanya berbeda di q1 dan titik alat bergerak di busur horizontal setinggi z_aman.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from lengan_eksperimen import skenario as S
from lengan_kinematika import skala as SK
from lengan_kinematika import trajektori as T
from lengan_kinematika import validasi as V
from lengan_pnp import gripper as GR
from lengan_pnp import konveyor as KV
from lengan_pnp import misi as MI
from lengan_pnp import tampilan as TP
from lengan_pnp import uji_7a as U7

_p = SK.panjang
Z_AMAN = KV.Z_ALAT + KV.TINGGI_ATAS            # z tool0 titik aman (rancangan bagian 3)
CELAH = KV.CELAH_RINTANGAN                      # 2 mm x s
CELAH_OBJEK_SABUK = -_p(1e-3)                   # sudut objek dibawa boleh masuk sabuk <= 1 mm x s


def z_aman_syarat() -> dict:
    """Angka-angka bagian 3 rancangan (untuk laporan dan uji)."""
    alas_dibawa = Z_AMAN - MI.TINGGI_CENGKERAM - MI.A / 2
    tinggi_kardus = TP.ukuran_kardus_visual(MI.A)[1]
    return {'z_aman': Z_AMAN, 'z_alat': KV.Z_ALAT, 'alas_dibawa': alas_dibawa,
            'di_atas_sabuk': alas_dibawa - KV.H_SABUK,
            'di_atas_kardus_berdiri': alas_dibawa - (KV.H_SABUK + tinggi_kardus)}


def q_titik(p, q_ref=None) -> np.ndarray:
    """IK aman siku atas (seperti trajektori.dari_kartesian) dengan penjaga cabang bahu depan."""
    s = V.ik_aman(np.asarray(p, float), siku='atas', q_ref=q_ref)
    return np.asarray(s.q, float)


def q_stasiun(nama: str, atas: bool) -> np.ndarray:
    x, y = KV.stasiun(nama)
    return q_titik((x, y, Z_AMAN if atas else KV.Z_ALAT))


# ------------------------------------------------------------------ segmen
@dataclass
class Segmen:
    q0: np.ndarray
    q1: np.ndarray
    durasi: float
    jenis: str = 'gerak'                 # gerak | tahan
    label: str = ''
    bawa: bool = False                   # membawa objek (antara lekat dan lepas)

    def kunci(self):
        return (self.jenis, self.bawa, round(self.durasi, 6), tuple(np.round(self.q0, 12)),
                tuple(np.round(self.q1, 12)))

    def trajektori(self) -> T.Trajektori:
        z = np.zeros(3)
        return T.Trajektori([T.Titik(0.0, self.q0.copy(), z, z), T.Titik(self.durasi, self.q1.copy(), z, z)])


def gerak(q0, q1, v_maks=S.V_MAKS, faktor=1.0, label='', bawa=False) -> Segmen:
    """Segmen kuintik henti-ke-henti; durasi = durasi_segmen (V_MAKS tahap 4) / faktor, 1 ms."""
    d = T.durasi_segmen(q0, q1, v_maks)
    if faktor != 1.0:
        d = max(1e-3, math.ceil(round(d / faktor * 1000, 6)) / 1000)
    return Segmen(np.asarray(q0, float), np.asarray(q1, float), d, 'gerak', label, bawa)


def tahan(q, durasi, label='', bawa=False) -> Segmen:
    d = math.ceil(round(durasi * 1000, 6)) / 1000
    return Segmen(np.asarray(q, float), np.asarray(q, float), d, 'tahan', label, bawa)


def jalur_a(dari: str, ke: str, faktor=1.0) -> Segmen:
    """Jalur A: atas_letak(dari) -> atas_ambil(ke), satu segmen kuintik pada z_aman."""
    return gerak(q_stasiun(dari, True), q_stasiun(ke, True), faktor=faktor, label=f'jalur_a_{dari}_{ke}')


def gabung(segmen: list[Segmen]) -> T.Trajektori:
    """Rangkaian segmen -> satu trajektori (titik henti di setiap sambungan)."""
    z = np.zeros(3)
    titik = [T.Titik(0.0, segmen[0].q0.copy(), z, z)]
    t = 0.0
    for s in segmen:
        if not np.allclose(s.q0, titik[-1].q, atol=1e-12):
            raise ValueError(f'segmen {s.label} tidak bersambung')
        t = round(t + s.durasi, 6)
        titik.append(T.Titik(t, s.q1.copy(), z, z))
    return T.Trajektori(titik)


# ------------------------------------------------------------------ rintangan
def kotak_rintangan() -> list[tuple[str, np.ndarray, np.ndarray]]:
    """(nama, pusat, ukuran) kotak sabuk (collision), kotak portal (rentang visual), dan pagar."""
    out = []
    for nama, s in KV.sabuk().items():
        c, u = s.kotak()
        out.append((f'sabuk_{nama}', c, u))
        masuk = nama.startswith('masuk')
        x_ujung = c[0] - u[0] / 2 if masuk else c[0] + u[0] / 2
        x0, x1 = TP.rentang_portal(x_ujung, -1 if masuk else 1)
        lebar = 1.25 * u[1] + 2 * _p(TP.PORTAL_DINDING) + _p(0.004)
        z0 = TP.z_lantai()
        z1 = u[2] + 2.0 * MI.A + _p(TP.PORTAL_ATAP) + _p(0.04)       # atap + panel lampu
        out.append((f'portal_{nama}', np.array([(x0 + x1) / 2, c[1], (z0 + z1) / 2]),
                    np.array([x1 - x0, lebar, z1 - z0])))
    z0, z1 = TP.z_lantai(), _p(TP.PAGAR_TINGGI - TP.DALAM)
    t = _p(0.02)
    zc, zh = (z0 + z1) / 2, z1 - z0
    yd, yb, xs = _p(TP.PAGAR_Y_DEPAN), _p(TP.PAGAR_Y), _p(TP.PAGAR_X)
    out.append(('pagar_belakang', np.array([0.0, yb, zc]), np.array([2 * xs + t, t, zh])))
    for nm, x in (('pagar_kiri', -xs), ('pagar_kanan', xs)):
        out.append((nm, np.array([x, (yd + yb) / 2, zc]), np.array([t, yb - yd, zh])))
    return out


def celah_titik(P, kotak) -> dict:
    return {nm: float(U7.jarak_kotak(P, c, np.eye(3), u / 2).min()) for nm, c, u in kotak}


SUDUT_KUBUS = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]) * MI.A / 2


def rel_objek(q_ambil, stasiun_xy) -> tuple[np.ndarray, np.ndarray]:
    """Pose objek relatif frame gripper, dikunci di pose ambil nominal (seperti konveyor.cek_rintangan)."""
    sx, sy = stasiun_xy
    c0 = np.array([sx, sy, KV.H_SABUK + MI.A / 2])
    R0 = U7.D._Rz(math.atan2(sy, sx))
    RG, oG = GR.frame_gripper(q_ambil)
    return RG.T @ R0, RG.T @ (c0 - oG)


def celah_pose(q, rel=None, kotak=None) -> dict:
    """Jarak minimum link2/link3, gripper, dan (bila rel) sudut objek dibawa ke setiap rintangan."""
    kotak = kotak or kotak_rintangan()
    out = {'link': min(celah_titik(KV.titik_link(q), kotak).values()),
           'gripper': min(celah_titik(GR.titik_gripper_world(q, _p(0.006)), kotak).values())}
    if rel is not None:
        RG, oG = GR.frame_gripper(q)
        rR, rp = rel
        Pk = oG + RG @ rp + SUDUT_KUBUS @ (RG @ rR).T
        sabuk = [k for k in kotak if k[0].startswith('sabuk')]
        lain = [k for k in kotak if not k[0].startswith('sabuk')]
        out['objek_sabuk'] = min(celah_titik(Pk, sabuk).values())
        out['objek_lain'] = min(celah_titik(Pk, lain).values())
    return out


# ------------------------------------------------------------------ pemeriksaan segmen
def batas_percepatan() -> np.ndarray:
    """Batas percepatan beku R4 tahap 6 (skala 1: 42.7, 6.6, 6.6 rad/s^2 dari joint_limits s4 x 4), x 1/s."""
    return np.array([10.675, 1.65, 1.65]) * 4.0 / SK.S


@dataclass
class HasilSegmen:
    aman: bool
    validasi: str
    v_maks: np.ndarray
    a_maks: np.ndarray
    tau_maks: np.ndarray
    celah: dict
    pelanggaran: list = field(default_factory=list)


def periksa(seg: Segmen, beban: float, rel=None, dt_celah: float | None = None,
            cek_percepatan: bool = False) -> HasilSegmen:
    """validasi_lintasan setiap 1 ms (batas, lantai/kolom, |qd|, torsi model dengan `beban`) +
    jarak minimum ke sabuk/portal/pagar sepanjang segmen (+ objek dibawa bila rel)."""
    traj = seg.trajektori()
    h = T.validasi_lintasan(traj, beban=beban)
    t = np.arange(0.0, traj.durasi + 0.5e-3, 1e-3)
    _, _, qdd = traj.sampel(t)
    a_maks = np.abs(qdd).max(axis=0)
    pel = list(h.pelanggaran)
    if cek_percepatan and (a_maks > batas_percepatan() + 1e-9).any():
        pel.append(f'percepatan {np.round(a_maks, 3)} > {np.round(batas_percepatan(), 3)} rad/s^2')
    dt_celah = dt_celah or 0.004 * SK.faktor('waktu')
    ts = np.arange(0.0, traj.durasi + 0.5 * dt_celah, dt_celah) if seg.jenis == 'gerak' else np.array([0.0])
    q, _, _ = traj.sampel(ts)
    kotak = kotak_rintangan()
    celah = {}
    for qi in q:
        for k, v in celah_pose(qi, rel if seg.bawa else None, kotak).items():
            celah[k] = min(celah.get(k, np.inf), v)
    if celah['link'] < CELAH or celah['gripper'] < CELAH:
        pel.append(f'celah rintangan {celah} < {CELAH}')
    if 'objek_sabuk' in celah and (celah['objek_sabuk'] < CELAH_OBJEK_SABUK or celah['objek_lain'] < CELAH):
        pel.append(f'celah objek dibawa {celah}')
    return HasilSegmen(not pel, str(h), h.qd_maks, a_maks, h.tau_maks, celah, pel)


class Pemeriksa:
    """Cache pemeriksaan per segmen unik (kunci = jenis, bawa, durasi, q0, q1)."""

    def __init__(self, beban: float, cek_percepatan: bool = False):
        self.beban = beban
        self.cek_percepatan = cek_percepatan
        self.cache: dict = {}

    def __call__(self, seg: Segmen, rel=None) -> HasilSegmen:
        k = seg.kunci() + ((None,) if rel is None else (tuple(np.round(rel[1], 9)),))
        if k not in self.cache:
            self.cache[k] = periksa(seg, self.beban, rel, cek_percepatan=self.cek_percepatan)
        return self.cache[k]
