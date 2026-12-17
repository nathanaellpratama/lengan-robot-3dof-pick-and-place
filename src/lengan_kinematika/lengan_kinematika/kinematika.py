"""Kinematika lengan robot 3-DOF (yaw-pitch-pitch).

Modul ini murni Python + numpy, tanpa ROS, supaya mudah diuji dan dipakai ulang
oleh node lain (trajektori, pick and place).

Konvensi (sama dengan urdf/lengan.urdf.xacro):
    q1  yaw pangkal, sumbu +z
    q2  pitch bahu, positif = lengan atas naik
    q3  pitch siku, positif = lengan bawah naik relatif terhadap lengan atas
    q = (0, 0, 0): lengan terentang mendatar ke arah +x

Parameter Denavit-Hartenberg standar (theta, d, a, alpha):
    1: (q1, L1, 0,  +pi/2)
    2: (q2, 0,  L2, 0)
    3: (q3, 0,  L3, 0)
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from lengan_kinematika import skala as SK

# Geometri dan batas sendi: dari lengan_description/config/skala.yaml pada skala SK.S (sama dengan
# Xacro, dicek oleh test_kinematika.py). Skala 1: L = 0.10/0.20/0.15, R = 0.030/0.020/0.015 m.
L1, L2, L3 = SK.nilai('L1'), SK.nilai('L2'), SK.nilai('L3')
R1, R2, R3 = SK.nilai('r1'), SK.nilai('r2'), SK.nilai('r3')   # jari-jari link1 (kolom), link2, link3
R_ALAS, T_ALAS = SK.nilai('r_alas'), SK.nilai('t_alas')       # jari-jari dan tebal pelat alas
BATAS = ((-math.pi, math.pi), (-0.5, 2.6), (-2.6, 2.6))  # rad, (bawah, atas) tiap sendi

# Jangkauan jarak ujung dari sumbu bahu (titik (0, 0, L1))
JANGKAU_MAKS = L2 + L3                                              # siku lurus, q3 = 0
JANGKAU_MIN = math.sqrt(L2**2 + L3**2 + 2 * L2 * L3 * math.cos(BATAS[2][1]))  # |q3| = 2.6

TOL_BATAS = 1e-9      # toleransi pembulatan saat mengecek batas sendi / jangkauan
TOL_SINGULAR = 1e-3   # ambang |sin q3| dan r (m) untuk dianggap dekat singular

DH = (  # (theta_offset, d, a, alpha); theta = q_i + offset
    (0.0, L1, 0.0, math.pi / 2),
    (0.0, 0.0, L2, 0.0),
    (0.0, 0.0, L3, 0.0),
)


# ---------------------------------------------------------------- forward kinematics

def matriks_dh(theta: float, d: float, a: float, alpha: float) -> np.ndarray:
    """Matriks transformasi homogen 4x4 satu baris DH standar."""
    ct, st = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(alpha), math.sin(alpha)
    return np.array([
        [ct, -st * ca, st * sa, a * ct],
        [st, ct * ca, -ct * sa, a * st],
        [0.0, sa, ca, d],
        [0.0, 0.0, 0.0, 1.0],
    ])


def fk_dh(q) -> np.ndarray:
    """FK lewat perkalian matriks DH: T_0^3 = A1 A2 A3 (4x4)."""
    T = np.eye(4)
    for qi, (off, d, a, alpha) in zip(q, DH):
        T = T @ matriks_dh(qi + off, d, a, alpha)
    return T


def fk(q) -> np.ndarray:
    """FK bentuk tertutup: posisi ujung lengan (x, y, z) dalam frame world."""
    q1, q2, q3 = q
    r = L2 * math.cos(q2) + L3 * math.cos(q2 + q3)
    z = L1 + L2 * math.sin(q2) + L3 * math.sin(q2 + q3)
    return np.array([r * math.cos(q1), r * math.sin(q1), z])


def posisi_siku(q) -> np.ndarray:
    """Posisi sendi siku (x, y, z), berguna untuk membedakan siku atas/bawah."""
    q1, q2, _ = q
    r = L2 * math.cos(q2)
    return np.array([r * math.cos(q1), r * math.sin(q1), L1 + L2 * math.sin(q2)])


# ---------------------------------------------------------------- Jacobian dan singularitas

def jacobian(q) -> np.ndarray:
    """Jacobian posisi 3x3, dp/dq."""
    q1, q2, q3 = q
    c1, s1 = math.cos(q1), math.sin(q1)
    r = L2 * math.cos(q2) + L3 * math.cos(q2 + q3)
    h = L2 * math.sin(q2) + L3 * math.sin(q2 + q3)
    a = L3 * math.sin(q2 + q3)
    b = L3 * math.cos(q2 + q3)
    return np.array([
        [-r * s1, -h * c1, -a * c1],
        [r * c1, -h * s1, -a * s1],
        [0.0, r, b],
    ])


def det_jacobian(q) -> float:
    """det J = -L2 L3 r sin(q3), dengan r jarak horizontal ujung dari sumbu z."""
    _, q2, q3 = q
    r = L2 * math.cos(q2) + L3 * math.cos(q2 + q3)
    return -L2 * L3 * r * math.sin(q3)


def cek_singularitas(q, tol: float = TOL_SINGULAR) -> list[str]:
    """Daftar jenis singularitas yang (hampir) terjadi pada konfigurasi q."""
    _, q2, q3 = q
    hasil = []
    if abs(math.sin(q3)) < tol:
        hasil.append('siku lurus/terlipat (sin q3 = 0): batas ruang kerja, '
                     'tidak bisa bergerak menjauh/mendekat sepanjang lengan')
    r = L2 * math.cos(q2) + L3 * math.cos(q2 + q3)
    if abs(r) < tol:
        hasil.append('ujung tepat di atas sumbu z (r = 0): q1 tidak berpengaruh '
                     'pada posisi, IK punya tak hingga solusi q1')
    return hasil


# ---------------------------------------------------------------- inverse kinematics

class IKError(ValueError):
    """Titik target tidak punya solusi IK yang dapat dipakai."""


class DiLuarJangkauan(IKError):
    """Target terlalu jauh atau terlalu dekat dengan bahu."""


class DiLuarBatasSendi(IKError):
    """Target terjangkau secara geometri, tetapi semua solusi melanggar batas sendi."""


@dataclass(frozen=True)
class SolusiIK:
    q: tuple[float, float, float]
    bahu: str          # 'depan' (q1 menghadap target) atau 'belakang' (q1 + pi, pi - q2, -q3):
                       # posisi link sama persis dengan solusi depan berlabel siku sama
    siku: str          # 'atas', 'bawah' (posisi siku relatif garis bahu-target), atau 'lurus'
    dalam_batas: bool  # semua sudut dalam batas sendi

    def __str__(self):
        q = ', '.join(f'{v:+.4f}' for v in self.q)
        return (f'q=({q})  bahu={self.bahu:8s} siku={self.siku:5s} '
                f'{"OK" if self.dalam_batas else "melanggar batas"}')


def bungkus_sudut(x: float) -> float:
    """Bungkus sudut ke (-pi, pi]."""
    y = math.atan2(math.sin(x), math.cos(x))
    return math.pi if y == -math.pi else y


def dalam_batas(q, tol: float = TOL_BATAS) -> bool:
    return all(lo - tol <= qi <= hi + tol for qi, (lo, hi) in zip(q, BATAS))


def jarak_dari_bahu(p) -> float:
    x, y, z = p
    return math.sqrt(x * x + y * y + (z - L1) ** 2)


def ik_semua(p, q1_ref: float = 0.0) -> list[SolusiIK]:
    """Semua solusi IK geometris untuk posisi p = (x, y, z), termasuk yang melanggar batas.

    Ada hingga 4 solusi: bahu {depan, belakang} x siku {atas, bawah}. Solusi belakang
    (q1 + pi, pi - q2, -q3) menempatkan semua link di posisi yang sama dengan solusi
    depan berlabel siku sama, jadi secara fisik hanya 2 pose berbeda. Solusi kembar
    (misalnya saat siku lurus) dibuang. Jika target di sumbu z (r = 0), q1 bebas
    dan diisi q1_ref.

    Raise DiLuarJangkauan bila jarak target dari bahu di luar [|L2-L3|, L2+L3].
    """
    x, y, z = (float(v) for v in p)
    rho = math.hypot(x, y)
    s = z - L1
    D = (rho**2 + s**2 - L2**2 - L3**2) / (2 * L2 * L3)  # = cos q3
    if D > 1 + TOL_BATAS:
        raise DiLuarJangkauan(
            f'target {jarak_dari_bahu(p):.4f} m dari bahu, melebihi jangkauan maksimum '
            f'{JANGKAU_MAKS:.4f} m')
    if D < -1 - TOL_BATAS:
        raise DiLuarJangkauan(
            f'target {jarak_dari_bahu(p):.4f} m dari bahu, lebih dekat dari |L2-L3| = '
            f'{abs(L2 - L3):.4f} m')
    D = max(-1.0, min(1.0, D))
    if 1.0 - abs(D) < 1e-12:
        # acos sangat peka di dekat +-1: galat pembulatan 1e-16 pada D menjadi ~1e-8 rad
        # pada q3. Bulatkan supaya siku lurus memberi satu solusi, bukan dua kembar.
        D = math.copysign(1.0, D)
    q3_abs = math.acos(D)

    q1_depan = math.atan2(y, x) if rho > TOL_BATAS else bungkus_sudut(q1_ref)
    hasil: list[SolusiIK] = []
    for bahu, q1, r in (('depan', q1_depan, rho),
                        ('belakang', bungkus_sudut(q1_depan + math.pi), -rho)):
        for q3 in (-q3_abs + 0.0, q3_abs):  # + 0.0 menghindari -0.0 saat q3_abs = 0
            q2 = bungkus_sudut(math.atan2(s, r)
                               - math.atan2(L3 * math.sin(q3), L2 + L3 * math.cos(q3)))
            q = (q1, q2, q3)
            # Siku atas jika siku berada di sisi kiri (berlawanan jarum jam) vektor
            # bahu->target pada bidang (r, z) dengan r menunjuk ke target.
            er, ez = L2 * math.cos(q2) * (1 if bahu == 'depan' else -1), L2 * math.sin(q2)
            silang = rho * ez - s * er  # komponen z dari (target x siku) pada bidang
            if q3_abs < 1e-9:
                siku = 'lurus'  # atas dan bawah berimpit (singular)
            else:
                siku = 'atas' if silang > 0 else 'bawah'
            if any(math.dist(q, h.q) < 1e-9 for h in hasil):
                continue
            hasil.append(SolusiIK(q, bahu, siku, dalam_batas(q)))
    return hasil


def ik(p, siku: str = 'atas', q_ref=None) -> SolusiIK:
    """Satu solusi IK yang dalam batas sendi.

    Urutan pilihan: jika q_ref diberikan, solusi valid terdekat dengan q_ref
    (gerakan sendi paling kecil). Jika tidak, utamakan bahu 'depan' lalu siku sesuai
    argumen `siku`.

    Raise DiLuarJangkauan atau DiLuarBatasSendi bila tidak ada solusi valid.
    """
    if siku not in ('atas', 'bawah'):
        raise ValueError("siku harus 'atas' atau 'bawah'")
    q1_ref = q_ref[0] if q_ref is not None else 0.0
    semua = ik_semua(p, q1_ref)
    valid = [s for s in semua if s.dalam_batas]
    if not valid:
        detail = '; '.join(str(s) for s in semua)
        jarak_bahu = jarak_dari_bahu(p)
        sebab = (f'target {jarak_bahu:.4f} m dari bahu, lebih dekat dari jangkauan minimum '
                 f'{JANGKAU_MIN:.4f} m akibat batas |q3| <= {BATAS[2][1]}; '
                 if jarak_bahu < JANGKAU_MIN - TOL_BATAS else '')
        raise DiLuarBatasSendi(f'{sebab}semua solusi melanggar batas sendi: {detail}')
    return pilih_solusi(valid, siku, q_ref)


def jarak_sendi(qa, qb) -> float:
    """Jarak Euclid di ruang sendi, TANPA membungkus q1.

    joint1 dibatasi [-pi, pi] dan tidak bisa menyeberang dari +pi ke -pi, jadi
    perpindahan q1 dari 3.0 ke -3.0 rad memang 6.0 rad, bukan 0.28 rad.
    """
    return math.sqrt(sum((a - b) ** 2 for a, b in zip(qa, qb)))


def varian_batas_q1(sol: SolusiIK) -> list[SolusiIK]:
    """q1 = +pi dan q1 = -pi adalah pose yang sama tetapi posisi sendi yang berbeda
    (keduanya sah). atan2 hanya memberi +pi, jadi tambahkan kembarannya."""
    if abs(abs(sol.q[0]) - math.pi) < 1e-12:
        kembar = SolusiIK((-sol.q[0], sol.q[1], sol.q[2]), sol.bahu, sol.siku, sol.dalam_batas)
        return [sol, kembar]
    return [sol]


def pilih_solusi(kandidat, siku: str = 'atas', q_ref=None) -> SolusiIK:
    """Pilih satu solusi dari kandidat (semuanya dianggap sudah lolos pengecekan).

    Dengan q_ref: solusi dengan jarak_sendi terkecil ke q_ref (q1 tidak dibungkus).
    Tanpa q_ref: utamakan bahu 'depan', lalu siku sesuai argumen.
    """
    if not kandidat:
        raise IKError('tidak ada kandidat solusi')
    if q_ref is not None:
        semua = [v for s in kandidat for v in varian_batas_q1(s)]
        return min(semua, key=lambda sol: jarak_sendi(sol.q, q_ref))
    return min(kandidat, key=lambda sol: (sol.bahu != 'depan', sol.siku != siku))
