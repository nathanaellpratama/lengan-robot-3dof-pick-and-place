"""Label cabang solusi IK dan penjaga "hanya bahu depan / siku atas" (lapisan misi dan jembatan).

Alasan (tahap 6 langkah B): ik_aman(p, 'atas', q_ref) memilih solusi aman TERDEKAT ke q_ref dan
mengabaikan argumen siku (kinematika.pilih_solusi, kode tahap 2, sengaja tidak diubah). Di dekat
sumbu z hasilnya bisa bahu belakang/siku bawah (fisik siku bawah). Penjaga ini menolak solusi
seperti itu di luar ik_aman dan menampilkan labelnya.
"""
from __future__ import annotations

import math

import numpy as np

from lengan_kinematika import kinematika as K

CABANG_DIIZINKAN = ('depan', 'atas')


class CabangDitolak(Exception):
    """Solusi sendi bukan bahu depan / siku atas."""


def _beda_sudut(a, b):
    d = np.asarray(a, float) - np.asarray(b, float)
    d[0] = (d[0] + math.pi) % (2 * math.pi) - math.pi
    return float(np.linalg.norm(d))


def label_cabang(q):
    """(bahu, siku, beda) dari solusi ik_semua(fk(q)) terdekat dengan q (q1 dibungkus hanya
    untuk pencocokan label). beda = jarak q ke solusi yang labelnya dipakai."""
    sol = K.ik_semua(K.fk(q), q[0])
    s = min(sol, key=lambda x: _beda_sudut(x.q, q))
    return s.bahu, s.siku, _beda_sudut(s.q, q)


def jaga_cabang(q, konteks: str = ''):
    """Raise CabangDitolak bila q bukan bahu depan / siku atas. Kembalikan label bila lolos."""
    bahu, siku, _ = label_cabang(q)
    if (bahu, siku) != CABANG_DIIZINKAN:
        raise CabangDitolak(f'{konteks + ": " if konteks else ""}solusi bahu {bahu}/siku {siku} '
                            f'ditolak (hanya bahu depan/siku atas), q = {np.round(q, 4).tolist()}')
    return bahu, siku
