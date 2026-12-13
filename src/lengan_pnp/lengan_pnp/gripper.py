"""Geometri dan dinamika gripper statis tahap 7 (tanpa ROS). Ukuran dari config/gripper.yaml,
sumber yang sama dengan urdf/gripper.xacro.

Frame G = tool0 diputar `sudut_pasang` di sumbu y tool0. Karena link3 di world = Rz(q1) Ry(-(q2+q3)),
maka G di world = Rz(q1) Ry(sudut_pasang - (q2+q3)): kemiringan gripper (rotasi di sumbu
tangensial) = sudut_pasang - (q2 + q3); nol berarti sumbu z G tegak dan telapak datar.
"""
from __future__ import annotations

import math
from functools import lru_cache
from pathlib import Path

import numpy as np
import yaml

from lengan_kinematika import dinamika as D
from lengan_kinematika import kinematika as K
from lengan_kinematika import skala as SK


def _path_cfg() -> Path:
    lokal = Path(__file__).resolve().parent.parent / 'config' / 'gripper.yaml'
    if lokal.exists():
        return lokal
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('lengan_pnp')) / 'config' / 'gripper.yaml'


@lru_cache(maxsize=1)
def cfg() -> dict:
    return yaml.safe_load(_path_cfg().read_text())


def sudut_pasang() -> float:
    return float(cfg()['sudut_pasang'])


def kotak() -> list[tuple[str, np.ndarray, np.ndarray, float]]:
    """(nama, pusat di frame G, ukuran (sx, sy, sz), massa) untuk telapak dan dua jari."""
    tp, jr = cfg()['telapak'], cfg()['jari']
    p, m = SK.panjang, SK.massa                     # YAML = skala 1
    yj = p(jr['jarak_dalam'] / 2 + jr['tebal'] / 2)
    zj = p(-tp['tebal'] - jr['panjang'] / 2)
    uj = p(np.array([jr['sx'], jr['tebal'], jr['panjang']]))
    return [('telapak', np.array([0, 0, p(-tp['tebal'] / 2)]),
             p(np.array([tp['sx'], tp['sy'], tp['tebal']])), m(tp['massa'])),
            ('jari_kiri', np.array([0, yj, zj]), uj, m(jr['massa'])),
            ('jari_kanan', np.array([0, -yj, zj]), uj, m(jr['massa']))]


def massa_total() -> float:
    return sum(k[3] for k in kotak())


def kemiringan(q) -> float:
    """Kemiringan gripper terhadap tegak (rad), rotasi di sumbu tangensial."""
    return sudut_pasang() - (q[1] + q[2])


def frame_gripper(q):
    """(R_G, o_G) di world; o_G = tool0."""
    R3, o3 = D.frame_link(q)[2]
    R = R3 @ D._Ry(sudut_pasang())
    return R, o3 + R3 @ np.array([K.L3, 0, 0])


def titik_kotak(pusat, ukuran, langkah=None) -> np.ndarray:
    """Titik di permukaan kotak (frame lokal kotak), jarak antar titik <= langkah."""
    langkah = langkah or SK.panjang(0.001)
    h = ukuran / 2
    sumbu = [np.linspace(-h[i], h[i], max(2, int(math.ceil(ukuran[i] / langkah)) + 1)) for i in range(3)]
    P = []
    for i in range(3):
        j, k = [a for a in range(3) if a != i]
        A, B = np.meshgrid(sumbu[j], sumbu[k], indexing='ij')
        for s in (-h[i], h[i]):
            p = np.zeros((A.size, 3))
            p[:, i], p[:, j], p[:, k] = s, A.ravel(), B.ravel()
            P.append(p)
    return np.unique(np.vstack(P), axis=0) + pusat


def titik_gripper_world(q, langkah=None) -> np.ndarray:
    R, o = frame_gripper(q)
    P = np.vstack([titik_kotak(c, u, langkah) for _, c, u, _ in kotak()])
    return o + P @ R.T


def sudut_kotak_world(q) -> np.ndarray:
    """8 sudut tiap kotak gripper di world (24 x 3)."""
    R, o = frame_gripper(q)
    s = np.array([[a, b, c] for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)]) / 2
    return np.vstack([o + (c + s * u) @ R.T for _, c, u, _ in kotak()])


# ------------------------------------------------------------------ dinamika
def _jv_titik(q, p_G, h=1e-7):
    """Jacobian linear titik tetap di frame G (beda pusat; hanya untuk pelaporan)."""
    J = np.zeros((3, 3))
    for k in range(3):
        dq = np.zeros(3)
        dq[k] = h
        Rp, op = frame_gripper(np.asarray(q) + dq)
        Rm, om = frame_gripper(np.asarray(q) - dq)
        J[:, k] = ((op + Rp @ p_G) - (om + Rm @ p_G)) / (2 * h)
    return J


def matriks_inersia_gripper(q) -> np.ndarray:
    """Sumbangan gripper ke M(q): sum m Jv^T Jv + Jw3^T R I R^T Jw3 (kotak padat)."""
    R, _ = frame_gripper(q)
    Jw3 = D.jacobian_sudut(q)[2]
    M = np.zeros((3, 3))
    for _, c, u, m in kotak():
        I = m / 12 * np.diag([u[1]**2 + u[2]**2, u[0]**2 + u[2]**2, u[0]**2 + u[1]**2])
        Jv = _jv_titik(q, c)
        M += m * Jv.T @ Jv + Jw3.T @ (R @ I @ R.T) @ Jw3
    return M


def gravitasi_gripper(q) -> np.ndarray:
    """Torsi gravitasi gripper (TIDAK dikompensasi kontroler: G(q) hanya massa lengan)."""
    return sum(m * D.GRAV * _jv_titik(q, c)[2, :] for _, c, _, m in kotak())
