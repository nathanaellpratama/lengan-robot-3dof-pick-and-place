"""Amandemen 1 mode panel (K-H10, K-H11): jembatan/jalur batal analitik, audit berpotongan = AM.periksa, rute pulang."""
from types import SimpleNamespace

import math
import numpy as np
import pytest

from lengan_eksperimen import skenario as S
from lengan_pnp import antar_misi as AM
from lengan_pnp import gripper as GR
from lengan_pnp import konveyor as KV
from lengan_pnp import panel_jalan as PJN
from lengan_pnp import produksi as P



def _runner():
    massa = P.MASSA_BAWAAN if hasattr(P, 'MASSA_BAWAAN') else 12.8
    a = SimpleNamespace(massa=[massa])
    rn = PJN.RunnerPanel(a, None, SimpleNamespace(kirim=lambda x: None), SimpleNamespace(t=0.0, kirim=lambda *x: None),
                         lambda d: None, SimpleNamespace(writerow=lambda x: None), None)
    rekam = PJN._Rekam()
    P.periksa_rencana(P.buat(4, massa), pemeriksa=rekam)
    rn.garis = [(sg.q0.copy(), sg.q1.copy(), bool(sg.bawa), sg.durasi) for sg, _ in rekam.daftar
                if sg.jenis == 'gerak']
    for b in KV.sabuk():
        sg = AM.gerak(AM.q_stasiun(b, True), S.HOME)
        rn.garis.append((sg.q0, sg.q1, False, sg.durasi))
    for b, _ in P.LINGKAR.values():
        sg = AM.gerak(S.HOME, AM.q_stasiun(b, True))
        rn.garis.append((sg.q0, sg.q1, False, sg.durasi))
    return rn


def test_audit_berpotongan_sama_dengan_periksa():
    b_in, b_out = KV.siklus(0)
    qa, qa_atas = AM.q_stasiun(b_in, False), AM.q_stasiun(b_in, True)
    beban = 12.8 + GR.massa_total()
    rel = AM.rel_objek(qa, KV.stasiun(b_in))
    for sg, r in ((AM.gerak(qa_atas, qa), None), (AM.gerak(qa, qa_atas, bawa=True), rel)):
        h = AM.periksa(sg, beban, r)
        g = PJN.gabung_audit([PJN._audit_bagian((PJN._titik_seg(sg), 'gerak', sg.bawa, beban, r, i, 4))
                              for i in range(4)])
        assert g.aman == h.aman
        assert np.array_equal(g.v_maks, h.v_maks) and np.array_equal(g.tau_maks, h.tau_maks)
        assert np.array_equal(g.a_maks, h.a_maks)
        assert g.celah == h.celah


@pytest.mark.parametrize('frac', [0.0, 0.03, 0.3, 0.7, 0.999])
def test_segmen_garis_batas(frac):
    q0, q1 = S.HOME, AM.q_stasiun(KV.siklus(0)[0], True)
    qm = q0 + frac * (q1 - q0)
    sg = PJN.segmen_garis(qm, q1, 'x')
    dq = np.abs(q1 - qm)
    assert (1.875 * dq / sg.durasi <= S.V_MAKS + 1e-9).all()
    assert (PJN.A_PUNCAK * dq / sg.durasi ** 2 <= AM.batas_percepatan() + 1e-9).all()
    assert PJN.pada_garis(qm, q0, q1) is not None and PJN.pada_garis(q1, q0, q1) is not None
    assert PJN.pada_garis(qm + np.array([0, 1e-4, 0]), q0, q1) is None


@pytest.mark.parametrize('lab,k', [('dari_home_0', 0), ('jalur_a_1', 1), ('turun_ambil_0', 0), ('turun_ambil_1', 1),
                                   ('diam_ambil_0', 0), ('tahan_ambil_0', 0)])
@pytest.mark.parametrize('frac', [0.0, 0.2, 0.6, 1.0])
def test_rute_batal_analitik_ke_home(lab, k, frac):
    """Rute pulang dari titik mana pun di garis fase gripper kosong: semua segmen analitik, berakhir di HOME."""
    rn = _runner()
    b_in = KV.siklus(k)[0]
    if lab.startswith('dari_home'):
        a, b = S.HOME, AM.q_stasiun(b_in, True)
    elif lab.startswith('jalur_a'):
        a, b = AM.q_stasiun(KV.siklus(k - 1)[1], True), AM.q_stasiun(b_in, True)
    elif lab.startswith('turun_ambil'):
        a, b = AM.q_stasiun(b_in, True), AM.q_stasiun(b_in, False)
    elif lab.startswith('diam_ambil'):
        a = b = AM.q_stasiun(b_in, False)
    else:
        a = b = AM.q_stasiun(b_in, True)
    q_s = a + frac * (b - a)
    specs = rn.rute_batal(q_s, lab, k)
    q = q_s
    for sp in specs:
        assert np.abs(sp.seg.q0 - q).max() < 1e-9
        assert rn.aman_analitik(sp.seg) or sp.seg.label == 'ke_home'
        assert rn.sub_jalur(sp.seg.q0, sp.seg.q1, False)
        q = sp.seg.q1
    assert np.abs(q - S.HOME).max() < 1e-9 or (not specs and np.abs(q_s - S.HOME).max() < 1e-9)
    assert all(sp.k == -1 for sp in specs)


@pytest.mark.parametrize('frac', [0.05, 0.5, 0.95])
def test_rem_jalur_percepatan(frac):
    rn = _runner()
    sg = AM.gerak(S.HOME, AM.q_stasiun(KV.siklus(0)[0], True), label='dari_home_0')
    c = PJN.Komit(PJN.Spec(sg, 0), 10.0)
    s0 = round(frac * sg.durasi, 3)
    titik = rn.rem_jalur(c, s0, 10.0 + s0)
    a = np.max([np.abs(x[3]) for x in titik], axis=0)
    assert (a <= 0.9 * AM.batas_percepatan() + 1e-12).all()
    assert np.abs(titik[-1][2]).max() == 0.0
    a0, b0 = sg.q0, sg.q1
    assert all(PJN.pada_garis(x[1], a0, b0) is not None for x in titik)


@pytest.mark.parametrize('frac', [0.1, 0.5, 0.9, 0.99])
@pytest.mark.parametrize('lab', ['dari_home', 'naik_ambil', 'ayun'])
def test_jembatan_jerk_tidak_melebihi_induk(lab, frac):
    """H38: jembatan dari titik beku pada garis segmen produksi: jerk puncak <= induk, kecepatan/percepatan <= induk."""
    rn = _runner()
    b_in, b_out = KV.siklus(0)
    induk = {'dari_home': AM.gerak(S.HOME, AM.q_stasiun(b_in, True)),
             'naik_ambil': AM.gerak(AM.q_stasiun(b_in, False), AM.q_stasiun(b_in, True), bawa=True),
             'ayun': AM.gerak(AM.q_stasiun(b_in, True), AM.q_stasiun(b_out, True), bawa=True)}[lab]
    q, _, _ = induk.trajektori().sampel(frac * induk.durasi)
    jb = rn.segmen_sub(q[0], induk.q1, lab, induk.bawa)
    d0, d1 = np.abs(induk.q1 - induk.q0), np.abs(jb.q1 - jb.q0)
    assert (60 * d1 / jb.durasi ** 3 <= PJN.F_JERK * 60 * d0 / induk.durasi ** 3 + 1e-9).all()
    assert (1.875 * d1 / jb.durasi <= 1.875 * d0 / induk.durasi + 1e-9).all()
    assert rn.aman_analitik(jb)


@pytest.mark.parametrize('frac', [0.3, 0.5, 0.7])
def test_rem_jalur_terkecil(frac):
    """H40: T perlambatan dicari dari batas bawah (naik 10 %), tetap <= 0,9 R4 dan tidak lebih lama dari cara lama."""
    rn = _runner()
    b_in = KV.siklus(0)[0]
    sg = AM.gerak(AM.q_stasiun(b_in, True), AM.q_stasiun(b_in, False), label='turun_ambil_0')
    c = PJN.Komit(PJN.Spec(sg, 0), 10.0)
    s0 = round(frac * sg.durasi, 3)
    titik = rn.rem_jalur(c, s0, 10.0 + s0)
    t_r = titik[-1][0] - (10.0 + s0)
    lim = 0.9 * AM.batas_percepatan()
    assert (np.max([np.abs(x[3]) for x in titik], axis=0) <= lim + 1e-12).all()
    # tidak lebih lama dari tebakan awal lama (puncak qd·sigma' <= 0,5 R4) yang selalu lolos tanpa pencarian
    _, qd, _ = sg.trajektori().sampel(s0)
    t_lama = max(0.2, float((PJN.V_PUNCAK * np.abs(qd[0]) / (0.5 * AM.batas_percepatan())).max()))
    assert t_r <= t_lama + PJN.DT_REM
