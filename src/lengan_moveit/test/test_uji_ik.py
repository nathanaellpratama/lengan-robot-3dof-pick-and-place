"""Uji definisi langkah B (tanpa ROS): target deterministik, valid, dalam rentang; label cabang."""
import math

import numpy as np

from lengan_kinematika import kinematika as K
from lengan_kinematika import validasi as V
from lengan_moveit import uji_ik as U


def test_target_deterministik_dan_valid():
    a, da = U.semua_target()
    b, db = U.semua_target()
    assert da == db and [t['p'] for t in a] == [t['p'] for t in b]
    assert sum(t['set'] == 'utama' for t in a) == 500 and sum(t['set'] == 'batas' for t in a) == 30
    for t in a:
        assert V.validasi(t['q_aman']).aman
        assert np.allclose(K.fk(t['q_aman']), t['p'], atol=1e-12)


def test_rentang_utama_dan_batas():
    ts, _ = U.semua_target()
    for t in ts:
        x, y, z = t['p']
        rho, d = math.hypot(x, y), K.jarak_dari_bahu(t['p'])
        if t['kelompok'] == 'utama':
            assert 0.10 <= rho <= 0.30 and 0.02 <= z <= 0.15 and abs(math.atan2(y, x)) <= math.pi / 2
        elif t['kelompok'] == 'jangkau_maks':
            assert 0.340 <= d <= 0.349
        elif t['kelompok'] == 'jangkau_min':
            assert K.JANGKAU_MIN + 0.001 <= d <= K.JANGKAU_MIN + 0.010
        else:
            assert 0.003 <= rho <= 0.020 and 0.15 <= z <= 0.40


def test_tebakan():
    ts, _ = U.semua_target()
    for t in ts:
        assert t['tebakan']['a_ik_aman'] == t['q_aman']
        assert t['tebakan']['b_home'] == [0.0, 0.5, -1.0]
        assert K.dalam_batas(t['tebakan']['c_acak'])


def test_label_dan_nilai():
    t = {'p': (0.22, 0.12, 0.12)}
    s = {(x.bahu, x.siku): x for x in K.ik_semua(t['p'])}
    t['q_aman'] = list(s[('depan', 'atas')].q)
    r = U.nilai(t, s[('depan', 'atas')].q, True)
    assert r['berhasil'] and r['jarak'] == 0.0 and (r['bahu'], r['siku']) == ('depan', 'atas')
    r = U.nilai(t, s[('belakang', 'atas')].q, True)       # pose fisik sama, sendi jauh -> kasus
    assert r['kasus'] and r['bahu'] == 'belakang' and r['siku'] == 'atas'
    r = U.nilai(t, s[('depan', 'bawah')].q, True)
    assert r['kasus'] and r['siku'] == 'bawah'
    assert U.nilai(t, None, False) == {'konvergen': False, 'berhasil': False}
