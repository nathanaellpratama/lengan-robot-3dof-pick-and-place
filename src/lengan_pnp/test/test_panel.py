"""Mesin keadaan panel (H2): semua transisi, perintah tidak sah, interlock, lampu. Waktu palsu."""
import itertools

import pytest

from lengan_pnp import panel as PN

L, K = PN.KEADAAN_LENGAN, PN.KEADAAN_KONVEYOR

# Tabel harapan ditulis ulang di sini dari docs/hmi_rancangan.md 3.1-3.2 (bukan disalin dari modul)
HARAP_LENGAN = {
    ('SIAP_HOME', 'lengan_start'): 'JALAN', ('SIAP_HOME', 'lengan_estop'): 'ESTOP',
    ('JALAN', 'lengan_stop'): 'BERHENTI_BERTAHAP', ('JALAN', 'lengan_estop'): 'ESTOP',
    ('TUNGGU', 'lengan_stop'): 'BERHENTI_BERTAHAP', ('TUNGGU', 'lengan_estop'): 'ESTOP',
    ('BERHENTI_BERTAHAP', 'lengan_start'): 'JALAN', ('BERHENTI_BERTAHAP', 'lengan_estop'): 'ESTOP',
    ('TAHAN', 'lengan_start'): 'JALAN', ('TAHAN', 'lengan_stop'): 'BERHENTI_BERTAHAP',
    ('TAHAN', 'lengan_estop'): 'ESTOP', ('ESTOP', 'reset'): 'TAHAN',
}
HARAP_KONV = {
    ('BERHENTI', 'konv_start'): 'JALAN', ('BERHENTI', 'konv_estop'): 'ESTOP',
    ('JALAN', 'konv_stop'): 'KURAS', ('JALAN', 'konv_estop'): 'ESTOP',
    ('KURAS', 'konv_start'): 'JALAN', ('KURAS', 'konv_estop'): 'ESTOP',
    ('TAHAN', 'konv_start'): 'JALAN', ('TAHAN', 'konv_stop'): 'KURAS', ('TAHAN', 'konv_estop'): 'ESTOP',
    ('ESTOP', 'reset'): 'TAHAN',
}


@pytest.mark.parametrize('s,p', list(itertools.product(L, PN.PERINTAH)))
def test_semua_pasangan_lengan(s, p):
    pn = PN.Panel(lengan=s, konveyor='JALAN')
    h = pn.perintah(p, 1.0)
    if p.startswith('konv_'):
        assert pn.lengan == s
        return
    harap = HARAP_LENGAN.get((s, p))
    if harap is None:
        assert pn.lengan == s
        assert not any(x.diterima and x.subsistem == 'lengan' for x in h)
        assert all(x.alasan for x in h if not x.diterima)
    else:
        assert pn.lengan == harap
        x = next(x for x in h if x.subsistem == 'lengan')
        assert x.diterima and x.dari == s and x.ke == harap and x.aksi


@pytest.mark.parametrize('s,p', list(itertools.product(K, PN.PERINTAH)))
def test_semua_pasangan_konveyor(s, p):
    pn = PN.Panel(lengan='JALAN', konveyor=s)
    h = pn.perintah(p, 1.0)
    if p.startswith('lengan_'):
        assert pn.konveyor == s
        return
    harap = HARAP_KONV.get((s, p))
    if harap is None:
        assert pn.konveyor == s
        assert not any(x.diterima and x.subsistem == 'konveyor' for x in h)
    else:
        assert pn.konveyor == harap


def test_aksi_utama():
    pn = PN.Panel()
    assert pn.perintah('lengan_start', 0)[0].aksi == (PN.MULAI,)
    assert pn.perintah('lengan_estop', 1)[0].aksi == (PN.REM,)
    assert pn.perintah('reset', 2)[0].aksi == (PN.BUKA,)
    assert pn.perintah('lengan_stop', 3)[0].aksi == (PN.LANJUT, PN.HENTI_BERTAHAP)
    assert pn.perintah('lengan_start', 4)[0].aksi == (PN.BATAL_HENTI,)
    assert pn.perintah('konv_start', 5)[0].aksi == (PN.MULAI,)
    assert pn.perintah('konv_stop', 6)[0].aksi == (PN.KURAS_AKSI,)
    assert pn.perintah('konv_estop', 7)[0].aksi == (PN.REM,)
    assert pn.perintah('reset', 8)[0].aksi == (PN.BUKA,)
    assert pn.perintah('konv_start', 9)[0].aksi == (PN.LANJUT, PN.MULAI)


def test_estop_terkunci_sampai_reset():
    pn = PN.Panel(lengan='JALAN', konveyor='JALAN')
    pn.perintah('lengan_estop', 1.0)
    for p in ('lengan_start', 'lengan_stop', 'lengan_estop'):
        h = pn.perintah(p, 2.0)
        assert not h[0].diterima and 'terkunci' in h[0].alasan
        assert pn.lengan == 'ESTOP'
    pn.perintah('konv_estop', 3.0)
    for p in ('konv_start', 'konv_stop'):
        assert not pn.perintah(p, 4.0)[0].diterima
    h = pn.perintah('reset', 5.0)          # satu RESET membuka keduanya
    assert {x.subsistem for x in h} == {'lengan', 'konveyor'}
    assert pn.lengan == 'TAHAN' and pn.konveyor == 'TAHAN'
    assert pn.menara() == PN.MENARA_KUNING


def test_reset_tanpa_estop_dan_tidak_dikenal():
    pn = PN.Panel()
    h = pn.perintah('reset', 0.0)
    assert len(h) == 1 and not h[0].diterima and h[0].alasan == 'tidak ada subsistem ESTOP'
    for teks in ('', 'start', 'LENGAN-START', 'rm -rf /', None, 123):
        h = pn.perintah(teks, 0.0)
        assert not h[0].diterima and h[0].alasan == 'perintah tidak dikenal'
    assert pn.lengan == 'SIAP_HOME' and pn.konveyor == 'BERHENTI'
    # huruf besar dan spasi diterima
    assert pn.perintah('  LENGAN_START \n', 0.0)[0].diterima
    assert len(pn.log) == 8


def test_reset_hanya_subsistem_estop():
    pn = PN.Panel(lengan='JALAN', konveyor='ESTOP')
    h = pn.perintah('reset', 1.0)
    assert [x.subsistem for x in h] == ['konveyor'] and pn.lengan == 'JALAN' and pn.konveyor == 'TAHAN'


def test_kejadian_internal():
    pn = PN.Panel(lengan='JALAN')
    assert pn.kejadian('lengan', 'tunggu', 1).diterima and pn.lengan == 'TUNGGU'
    assert pn.menara() == PN.MENARA_KUNING
    assert pn.kejadian('lengan', 'syarat_ok', 2).diterima and pn.lengan == 'JALAN'
    assert pn.menara() == PN.MENARA_HIJAU
    pn.perintah('lengan_stop', 3)
    assert not pn.kejadian('lengan', 'tunggu', 4).diterima and pn.lengan == 'BERHENTI_BERTAHAP'
    assert pn.kejadian('lengan', 'tiba_home', 5).diterima and pn.lengan == 'SIAP_HOME'
    # kejadian tidak berlaku di ESTOP/TAHAN
    pn.perintah('lengan_estop', 6)
    for nm in ('tunggu', 'syarat_ok', 'tiba_home'):
        assert not pn.kejadian('lengan', nm, 7).diterima and pn.lengan == 'ESTOP'
    pn2 = PN.Panel(konveyor='KURAS')
    assert pn2.kejadian('konveyor', 'kosong', 1).diterima and pn2.konveyor == 'BERHENTI'
    assert not pn2.kejadian('konveyor', 'kosong', 2).diterima


def test_lampu_menara_tabel():
    harap = {'JALAN': 0, 'TUNGGU': 1, 'BERHENTI_BERTAHAP': 1, 'SIAP_HOME': 1, 'TAHAN': 1, 'ESTOP': 2}
    assert {s: PN.menara(s) for s in L} == harap


def test_interlock():
    # letak: pad terisi atau sabuk keluar ESTOP -> tunggu; TAHAN/BERHENTI tidak menghalangi
    for kk in K:
        assert PN.boleh_letak(False, kk) == (kk != 'ESTOP')
        assert not PN.boleh_letak(True, kk)
    assert PN.boleh_ambil(True) and not PN.boleh_ambil(False)
    # pelepasan hanya JALAN dan semua syarat
    for kk in K:
        assert PN.boleh_lepas_kubus(kk, True, True, True) == (kk == 'JALAN')
    for syarat in itertools.product((True, False), repeat=3):
        assert PN.boleh_lepas_kubus('JALAN', *syarat) == all(syarat)
    assert [kk for kk in K if PN.konveyor_beku(kk)] == ['TAHAN', 'ESTOP']
    assert [kk for kk in K if PN.konveyor_angkut(kk)] == ['JALAN', 'KURAS']
    assert [s for s in L if PN.lengan_bekerja(s)] == ['JALAN', 'TUNGGU', 'BERHENTI_BERTAHAP']


def test_urutan_skenario():
    """Urutan tombol khas: start keduanya, ESTOP lengan, reset, lanjut, stop, stop konveyor."""
    pn = PN.Panel()
    seq = [('lengan_start', 'JALAN', 'BERHENTI'), ('konv_start', 'JALAN', 'JALAN'),
           ('lengan_estop', 'ESTOP', 'JALAN'), ('lengan_start', 'ESTOP', 'JALAN'),
           ('reset', 'TAHAN', 'JALAN'), ('lengan_start', 'JALAN', 'JALAN'),
           ('konv_estop', 'JALAN', 'ESTOP'), ('reset', 'JALAN', 'TAHAN'), ('konv_stop', 'JALAN', 'KURAS'),
           ('lengan_stop', 'BERHENTI_BERTAHAP', 'KURAS')]
    for i, (p, sl, sk) in enumerate(seq):
        pn.perintah(p, float(i))
        assert (pn.lengan, pn.konveyor) == (sl, sk), p
    assert [round(h.t) for h in pn.log] == list(range(len(seq)))


# ------------------------------------------------------------------ amandemen 1 (K-H10): Stop hibrida
@pytest.mark.parametrize('s,p', list(itertools.product(L, PN.PERINTAH)))
def test_stop_kosong_semua_pasangan(s, p):
    """Gripper belum menjepit: keadaan tujuan sama dengan tabel 3.1; hanya aksi lengan_stop yang berubah."""
    pn = PN.Panel(lengan=s, konveyor='JALAN')
    h = pn.perintah(p, 1.0, menjepit=False)
    harap = HARAP_LENGAN.get((s, p)) if p.startswith('lengan_') else None
    if p.startswith('lengan_'):
        assert h[0].diterima == (harap is not None)
        assert pn.lengan == (harap or s)
        if p == 'lengan_stop' and harap is not None:
            assert h[0].aksi == (PN.BATAL_MISI,)


@pytest.mark.parametrize('s', ['JALAN', 'TUNGGU', 'TAHAN'])
def test_stop_menjepit_aksi_lama(s):
    """Sudah menjepit (bawaan): aksi lama tidak berubah (K-H3)."""
    pn = PN.Panel(lengan=s)
    a = pn.perintah('lengan_stop', 1.0, menjepit=True)[0].aksi
    assert a == ((PN.LANJUT, PN.HENTI_BERTAHAP) if s == 'TAHAN' else (PN.HENTI_BERTAHAP,))
    pn2 = PN.Panel(lengan=s)
    assert pn2.perintah('lengan_stop', 1.0)[0].aksi == a


def test_stop_kosong_lalu_start_ulang():
    """Batal misi -> BERHENTI_BERTAHAP -> tiba_home -> SIAP_HOME (kuning) -> start = JALAN (misi diulang runner)."""
    pn = PN.Panel(lengan='JALAN')
    assert pn.perintah('lengan_stop', 1.0, menjepit=False)[0].aksi == (PN.BATAL_MISI,)
    assert pn.lengan == 'BERHENTI_BERTAHAP' and pn.menara() == PN.MENARA_KUNING
    assert pn.kejadian('lengan', 'tiba_home', 5.0).diterima
    assert pn.lengan == 'SIAP_HOME' and pn.menara() == PN.MENARA_KUNING
    assert pn.perintah('lengan_start', 6.0)[0].aksi == (PN.MULAI,)


def test_stop_kosong_tidak_berlaku_di_luar_tabel():
    for s in ('SIAP_HOME', 'BERHENTI_BERTAHAP', 'ESTOP'):
        pn = PN.Panel(lengan=s)
        assert not pn.perintah('lengan_stop', 1.0, menjepit=False)[0].diterima
        assert pn.lengan == s
