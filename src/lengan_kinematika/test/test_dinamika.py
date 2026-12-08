"""Unit test model dinamika (pembanding untuk Gazebo)."""
import math
import os
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from lengan_kinematika import dinamika as D
from lengan_kinematika import kinematika as K

rng = np.random.default_rng(11)


def q_acak(n):
    lo = np.array([b[0] for b in K.BATAS])
    hi = np.array([b[1] for b in K.BATAS])
    return lo + (hi - lo) * rng.random((n, 3))


def _urdf():
    xacro = pytest.importorskip('xacro')
    try:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('lengan_description'),
                            'urdf', 'lengan.urdf.xacro')
    except Exception:  # noqa: BLE001
        here = os.path.dirname(os.path.realpath(__file__))
        path = os.path.join(here, '..', '..', 'lengan_description', 'urdf', 'lengan.urdf.xacro')
    return ET.fromstring(xacro.process_file(path).toxml())


def test_massa_inersia_redaman_sama_dengan_urdf():
    root = _urdf()
    link = {ln.get('name'): ln for ln in root.iter('link')}
    for i, nama in enumerate(['link1', 'link2', 'link3']):
        inr = link[nama].find('inertial')
        assert float(inr.find('mass').get('value')) == pytest.approx(D.MASSA[i])
        xyz = [float(v) for v in inr.find('origin').get('xyz').split()]
        assert xyz == pytest.approx(D.PUSAT_MASSA[i])
        t = inr.find('inertia')
        diag = [float(t.get(k)) for k in ('ixx', 'iyy', 'izz')]
        assert diag == pytest.approx(np.diag(D.INERSIA[i]).tolist())
        assert all(float(t.get(k)) == 0 for k in ('ixy', 'ixz', 'iyz'))
    for j in root.iter('joint'):
        if j.get('type') == 'revolute':
            assert float(j.find('dynamics').get('damping')) == pytest.approx(D.B_SENDI)
            assert float(j.find('limit').get('effort')) == pytest.approx(D.TORSI_MAKS)


def test_inersia_fisis():
    """Inersia positif dan memenuhi ketaksamaan segitiga (Ixx + Iyy >= Izz, dst.)."""
    for I in D.INERSIA:
        a, b, c = np.diag(I)
        assert min(a, b, c) > 0
        assert a + b >= c and b + c >= a and a + c >= b


def test_M_pada_nol_analitik():
    m2, m3 = D.MASSA[1], D.MASSA[2]
    I2, I3 = D.INERSIA[1][1, 1], D.INERSIA[2][1, 1]        # iyy: sumbu pitch
    I1z, I2z, I3z = D.INERSIA[0][2, 2], D.INERSIA[1][2, 2], D.INERSIA[2][2, 2]
    lc2, lc3 = K.L2 / 2, K.L3 / 2
    M = D.matriks_inersia((0, 0, 0))
    assert M[0, 0] == pytest.approx(I1z + I2z + m2 * lc2**2 + I3z + m3 * (K.L2 + lc3)**2, rel=1e-6)
    assert M[1, 1] == pytest.approx(I2 + m2 * lc2**2 + I3 + m3 * (K.L2 + lc3)**2, rel=1e-6)
    assert M[1, 2] == pytest.approx(I3 + m3 * (lc3**2 + K.L2 * lc3), rel=1e-6)
    assert M[2, 2] == pytest.approx(I3 + m3 * lc3**2, rel=1e-6)
    assert M[0, 1] == pytest.approx(0, abs=1e-9) and M[0, 2] == pytest.approx(0, abs=1e-9)


def test_M_simetris_definit_positif():
    for q in q_acak(200):
        M = D.matriks_inersia(q)
        assert M == pytest.approx(M.T, abs=1e-9)
        assert np.linalg.eigvalsh(M).min() > 0


def test_G_pada_nol_analitik():
    G = D.gravitasi((0, 0, 0))
    m2, m3 = D.MASSA[1], D.MASSA[2]
    assert G[0] == pytest.approx(0, abs=1e-9)
    assert G[1] == pytest.approx(D.GRAV * (m2 * K.L2 / 2 + m3 * (K.L2 + K.L3 / 2)), rel=1e-6)
    assert G[2] == pytest.approx(D.GRAV * m3 * K.L3 / 2, rel=1e-6)


def test_G_sama_dengan_gradien_energi_potensial():
    def V(q):
        return sum(m * D.GRAV * p[2] for m, p in zip(D.MASSA, D.posisi_pusat_massa(q)))
    h = 1e-6
    for q in q_acak(100):
        grad = [(V(q + h * e) - V(q - h * e)) / (2 * h) for e in np.eye(3)]
        assert D.gravitasi(q) == pytest.approx(grad, abs=1e-6)


def test_energi_turun_karena_redaman():
    """Tanpa torsi, energi total hanya boleh turun, dengan laju -B |qd|^2."""
    def E(q, qd):
        return 0.5 * qd @ D.matriks_inersia(q) @ qd + sum(
            m * D.GRAV * p[2] for m, p in zip(D.MASSA, D.posisi_pusat_massa(q)))
    t = np.linspace(0, 0.5, 51)
    q, qd = D.simulasikan(np.array([0.3, 0.8, -0.5]), np.array([1.0, 0.0, 0.0]), np.zeros(3), t)
    energi = np.array([E(a, b) for a, b in zip(q, qd)])
    assert np.all(np.diff(energi) <= 1e-7)
    disipasi = np.trapz([D.B_SENDI * b @ b for b in qd], t)
    assert energi[0] - energi[-1] == pytest.approx(disipasi, rel=2e-3)


def test_pose_tahan_stabil():
    """Pose q0 = (0, -0.1, -0.1) dipakai uji Gazebo: dengan tau = G(q0) konstan,
    q0 harus setimbang stabil (Hessian energi efektif = dG/dq definit positif)."""
    q0 = np.array([0.0, -0.1, -0.1])
    h = 1e-6
    H = np.column_stack([(D.gravitasi(q0 + h * e) - D.gravitasi(q0 - h * e)) / (2 * h)
                         for e in np.eye(3)])
    assert np.linalg.eigvalsh(0.5 * (H[1:, 1:] + H[1:, 1:].T)).min() > 0


def test_jacobian_pusat_massa_vs_beda_hingga():
    h = 1e-6
    for q in q_acak(100):
        J = D.jacobian_pusat_massa(q)
        for k, e in enumerate(np.eye(3)):
            plus, minus = D.posisi_pusat_massa(q + h * e), D.posisi_pusat_massa(q - h * e)
            for i in range(3):
                assert J[i][:, k] == pytest.approx((plus[i] - minus[i]) / (2 * h), abs=1e-8)
