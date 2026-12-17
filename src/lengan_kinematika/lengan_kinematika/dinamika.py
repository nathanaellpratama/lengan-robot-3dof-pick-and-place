"""Model dinamika lengan 3-DOF (rigid body), untuk memvalidasi simulasi Gazebo.

    M(q) qdd + c(q, qd) + B qd + G(q) = tau

M  matriks inersia 3x3, dari  sum_i  m_i Jv_i^T Jv_i + Jw_i^T R_i I_i R_i^T Jw_i
c  gaya Coriolis/sentrifugal (dari simbol Christoffel, turunan M numerik)
B  redaman viskos sendi (URDF <dynamics damping>)
G  torsi gravitasi = dV/dq, V = sum_i m_i g z_ci

Massa, pusat massa, dan inersia sama dengan Xacro (dicek oleh test_dinamika.py).
Modul ini hanya dipakai untuk validasi; belum ada kontroler di sini.

Argumen `beban` (kg, default 0): kubus padat sisi SISI_BEBAN dengan pusat massa di ujung
lengan (tool0), menempel kaku ke link3, sama dengan argumen Xacro `massa_beban`.
"""
from __future__ import annotations

import math

import numpy as np

from lengan_kinematika import kinematika as K
from lengan_kinematika import skala as SK

GRAV = 9.81
MASSA = (SK.nilai('m1'), SK.nilai('m2'), SK.nilai('m3'))   # kg, link1..link3 (skala 1: 0.5/0.3/0.2)
B_SENDI = SK.nilai('redaman')        # N·m·s/rad, sama untuk ketiga sendi (skala 1: 0.05)
TORSI_MAKS = SK.EFFORT_MAKS          # N·m, <limit effort> (skala 1: 5)
SISI_BEBAN = SK.nilai('sisi_kubus')  # m, sisi kubus beban di ujung lengan (skala 1: 0.03)


def _inersia_silinder(m, r, L, arah):
    ia = m * r**2 / 2
    ir = m * (3 * r**2 + L**2) / 12
    return np.diag([ir, ir, ia]) if arah == 'z' else np.diag([ia, ir, ir])


# Inersia terhadap pusat massa, dalam frame link (sama dengan makro link_silinder)
INERSIA = (
    _inersia_silinder(MASSA[0], K.R1, K.L1, 'z'),
    _inersia_silinder(MASSA[1], K.R2, K.L2, 'x'),
    _inersia_silinder(MASSA[2], K.R3, K.L3, 'x'),
)
PUSAT_MASSA = (np.array([0, 0, K.L1 / 2]), np.array([K.L2 / 2, 0, 0]), np.array([K.L3 / 2, 0, 0]))


def _Rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def _Ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def frame_link(q):
    """(R_i, o_i) tiap link dalam world. Sumbu pitch -y: putaran q = Ry(-q)."""
    q1, q2, q3 = q
    R1 = _Rz(q1)
    R2 = R1 @ _Ry(-q2)
    R3 = R1 @ _Ry(-(q2 + q3))
    o1 = np.zeros(3)
    o2 = np.array([0, 0, K.L1])
    o3 = o2 + R2 @ np.array([K.L2, 0, 0])
    return (R1, o1), (R2, o2), (R3, o3)


def posisi_pusat_massa(q):
    return [o + R @ c for (R, o), c in zip(frame_link(q), PUSAT_MASSA)]


def _jacobian_titik(q, a2, a3):
    """Jacobian titik p = ((a2 c2 + a3 c23) c1, (...) s1, L1 + a2 s2 + a3 s23).

    Analitik (bukan beda hingga) supaya turunan M untuk Coriolis tidak berderau.
    """
    q1, q2, q3 = q
    c1, s1 = math.cos(q1), math.sin(q1)
    r = a2 * math.cos(q2) + a3 * math.cos(q2 + q3)
    h = a2 * math.sin(q2) + a3 * math.sin(q2 + q3)
    a, b = a3 * math.sin(q2 + q3), a3 * math.cos(q2 + q3)
    return np.array([[-r * s1, -h * c1, -a * c1],
                     [r * c1, -h * s1, -a * s1],
                     [0.0, r, b]])


def jacobian_pusat_massa(q):
    """Jv_i (3x3) tiap link. Pusat massa link1 diam di sumbu z."""
    return [np.zeros((3, 3)),
            _jacobian_titik(q, K.L2 / 2, 0.0),
            _jacobian_titik(q, K.L2, K.L3 / 2)]


def jacobian_ujung(q):
    """Jv titik ujung lengan (tool0) = pusat massa beban."""
    return _jacobian_titik(q, K.L2, K.L3)


def jacobian_sudut(q):
    """Jw_i: kolom k = sumbu sendi k di world bila sendi k menggerakkan link i."""
    R1 = _Rz(q[0])
    z1 = np.array([0, 0, 1.0])
    z2 = R1 @ np.array([0, -1.0, 0])
    kolom = (z1, z2, z2)
    return [np.column_stack([kolom[k] if k <= i else np.zeros(3) for k in range(3)])
            for i in range(3)]


def matriks_inersia(q, beban: float = 0.0) -> np.ndarray:
    Jv, Jw = jacobian_pusat_massa(q), jacobian_sudut(q)
    M = np.zeros((3, 3))
    for i, ((R, _), m, I) in enumerate(zip(frame_link(q), MASSA, INERSIA)):
        M += m * Jv[i].T @ Jv[i] + Jw[i].T @ (R @ I @ R.T) @ Jw[i]
    if beban > 0:
        # kubus: inersia isotropik m a^2/6 (sama di semua sumbu, rotasi tidak berpengaruh)
        Ju = jacobian_ujung(q)
        M += beban * Ju.T @ Ju + beban * SISI_BEBAN**2 / 6 * Jw[2].T @ Jw[2]
    return M


def gravitasi(q, beban: float = 0.0) -> np.ndarray:
    """G(q) = dV/dq: torsi yang dibutuhkan untuk menahan lengan diam di q."""
    Jv = jacobian_pusat_massa(q)
    G = sum(m * GRAV * J[2, :] for m, J in zip(MASSA, Jv))
    if beban > 0:
        G = G + beban * GRAV * jacobian_ujung(q)[2, :]
    return G


def coriolis(q, qd, beban: float = 0.0, h=1e-6) -> np.ndarray:
    """c_k = sum_ij (dM_kj/dq_i - 1/2 dM_ij/dq_k) qd_i qd_j."""
    q, qd = np.asarray(q, float), np.asarray(qd, float)
    dM = []
    for i in range(3):
        e = np.zeros(3)
        e[i] = h
        dM.append((matriks_inersia(q + e, beban) - matriks_inersia(q - e, beban)) / (2 * h))
    c = np.zeros(3)
    for k in range(3):
        for i in range(3):
            for j in range(3):
                c[k] += (dM[i][k, j] - 0.5 * dM[k][i, j]) * qd[i] * qd[j]
    return c


def percepatan(q, qd, tau, beban: float = 0.0) -> np.ndarray:
    """Dinamika maju: qdd = M^-1 (tau - c - B qd - G)."""
    qd = np.asarray(qd, float)
    return np.linalg.solve(matriks_inersia(q, beban),
                           np.asarray(tau, float) - coriolis(q, qd, beban) - B_SENDI * qd
                           - gravitasi(q, beban))


def simulasikan(q0, qd0, tau, t, beban: float = 0.0):
    """Integrasi model dari (q0, qd0) dengan torsi konstan, dikembalikan q pada waktu t."""
    from scipy.integrate import solve_ivp
    t = np.asarray(t, float)

    def f(_, x):
        return np.concatenate([x[3:], percepatan(x[:3], x[3:], tau, beban)])

    sol = solve_ivp(f, (t[0], t[-1]), np.concatenate([q0, qd0]), t_eval=t,
                    rtol=1e-8, atol=1e-10, method="RK45")
    return sol.y[:3].T, sol.y[3:].T
