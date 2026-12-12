"""Penjaga cabang (bahu depan / siku atas) di lapisan misi dan jembatan, diuji dengan target
dekat_sumbu langkah B yang membuat ik_aman memberi bahu belakang / siku bawah."""
import numpy as np
import pytest

from lengan_kinematika import kinematika as K
from lengan_moveit import cabang as C
from lengan_moveit import jembatan_inti as J
from lengan_moveit import uji_ik as U

HOME = np.array([0.0, 0.5, -1.0])


def target_dekat_sumbu():
    ts, _ = U.target_batas()
    return [t for t in ts if t['kelompok'] == 'dekat_sumbu']


def test_tujuh_target_dekat_sumbu_ditolak():
    ts = target_dekat_sumbu()
    salah = [t for t in ts if C.label_cabang(t['q_aman'])[:2] != ('depan', 'atas')]
    assert len(ts) == 10 and len(salah) == 7           # angka langkah B
    for t in salah:
        assert C.label_cabang(t['q_aman'])[:2] == ('belakang', 'bawah')
        with pytest.raises(C.CabangDitolak, match='bahu belakang/siku bawah'):
            C.jaga_cabang(t['q_aman'], t['id'])          # lapisan misi
        nol = [0.0] * 3
        with pytest.raises(J.GoalDitolak, match='pose akhir: solusi bahu belakang/siku bawah'):
            J.siapkan(J.SENDI, [(0.0, list(HOME), nol, nol), (4.0, list(t['q_aman']), nol, nol)], HOME)
    for t in ts:
        if t not in salah:
            assert C.jaga_cabang(t['q_aman']) == ('depan', 'atas')


def test_semua_cabang_lain_ditolak():
    p = (0.22, 0.12, 0.12)
    for s in K.ik_semua(p):
        if (s.bahu, s.siku) == ('depan', 'atas'):
            assert C.jaga_cabang(s.q) == ('depan', 'atas')
        else:
            with pytest.raises(C.CabangDitolak, match=f'bahu {s.bahu}/siku {s.siku}'):
                C.jaga_cabang(s.q)


def test_titik_pnp_tahap4_lolos():
    from lengan_eksperimen import skenario as S
    r = S.siapkan('pnp_kuintik', 0.0)
    for p in r.traj.titik:
        assert C.jaga_cabang(p.q) == ('depan', 'atas')
