"""Bagian misi langkah C tanpa ROS: urutan titik, segmen kuintik, semua joint goal lolos penjaga."""
import numpy as np

from lengan_eksperimen import skenario as S
from lengan_kinematika import trajektori as T
from lengan_kinematika import validasi as V
from lengan_moveit import cabang as C
from lengan_moveit import jembatan_inti as J
from lengan_moveit import misi_moveit as MI


def q_goals():
    p, _ = MI.titik_misi()
    q, out = S.HOME, []
    for x in p:
        q = np.array(V.ik_aman(x, 'atas', q).q)
        out.append(q)
    return out


def test_urutan_titik_sama_dengan_tahap4():
    p, nama = MI.titik_misi()
    assert nama == ['atas_objek', 'ambil', 'atas_objek', 'atas_tujuan', 'letak', 'atas_tujuan', 'home']
    assert np.allclose(p[1], S.OBJEK) and np.allclose(p[4], S.TUJUAN)


def test_segmen_kuintik_valid_dan_dijaga():
    qg = q_goals()
    seg = MI.segmen_kuintik(qg)
    assert len(seg) == 7
    q_prev = S.HOME
    for (titik, sendi), q in zip(seg, qg):
        assert C.jaga_cabang(q) == ('depan', 'atas')
        tr, _, h = J.siapkan(sendi, titik, q_prev)
        assert h.aman and np.allclose(tr.titik[-1].q, q)
        assert tr.durasi == T.durasi_segmen(q_prev, q, S.V_MAKS)
        q_prev = q
