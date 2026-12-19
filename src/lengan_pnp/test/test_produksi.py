"""Mode produksi (FASE 2): Jalur A, perencana, kolam kubus, jadwal sabuk, coba ulang, berhenti bersih.
Tanpa Gazebo. Rancangan beku: docs/produksi_rancangan.md."""
import math

import numpy as np
import pytest

from lengan_eksperimen import skenario as S
from lengan_kinematika import kinematika as K
from lengan_kinematika import skala as SK
from lengan_pnp import antar_misi as AM
from lengan_pnp import gripper as GR
from lengan_pnp import konveyor as KV
from lengan_pnp import misi as MI
from lengan_pnp import produksi as P
from lengan_pnp import tampilan as TP

MASSA = SK.massa(0.2)


@pytest.fixture(scope='module')
def r6():
    return P.buat(6, MASSA)


def test_z_aman_mengikuti_skala_dan_berjarak():
    z = AM.z_aman_syarat()
    assert z['z_aman'] == pytest.approx(KV.Z_ALAT + S.TINGGI_ATAS)
    assert z['di_atas_sabuk'] == pytest.approx(SK.panjang(0.08))
    assert z['di_atas_kardus_berdiri'] > SK.panjang(0.04)


@pytest.mark.parametrize('dari,ke', [('keluar_bawah', 'masuk_bawah'), ('keluar_atas', 'masuk_atas')])
def test_jalur_a_hanya_q1_dan_tinggi_tetap(dari, ke):
    s = AM.jalur_a(dari, ke)
    assert np.allclose(s.q0[1:], s.q1[1:], atol=1e-9)              # hanya q1 berubah
    q, _, _ = s.trajektori().sampel(np.linspace(0, s.durasi, 50))
    p = np.array([K.fk(x) for x in q])
    assert np.allclose(p[:, 2], AM.Z_AMAN, atol=1e-9)               # busur horizontal pada z_aman
    assert np.allclose(np.hypot(p[:, 0], p[:, 1]), KV.RHO, atol=1e-9)


def test_jalur_a_lulus_pemeriksaan_dan_celah_rintangan():
    h = AM.periksa(AM.jalur_a('keluar_bawah', 'masuk_bawah'), MASSA + GR.massa_total())
    assert h.aman, h.pelanggaran
    assert h.celah['link'] >= AM.CELAH and h.celah['gripper'] >= AM.CELAH


def test_rencana_bersambung_mulai_dan_akhir_home(r6):
    tr = r6.traj
    assert np.allclose(tr.titik[0].q, S.HOME) and np.allclose(tr.titik[-1].q, S.HOME)
    for s in r6.segmen:
        assert abs(s.durasi * 1000 - round(s.durasi * 1000)) < 1e-6      # kelipatan 1 ms
    # HOME hanya di awal dan akhir
    home = [i for i, p in enumerate(tr.titik) if np.allclose(p.q, S.HOME)]
    assert home == [0, len(tr.titik) - 1]


def test_kedua_sabuk_masuk_kosong_di_awal_melepas_satu_kubus(r6):
    awal = [e for e in r6.kejadian if e.jenis == 'pindah' and e.t < 1.0]
    assert sorted(e.objek for e in awal) == ['kubus_a0', 'kubus_b0']
    assert all(e.t == pytest.approx(KV.T_SABUK_AWAL) for e in awal)


def test_lengan_lebih_cepat_dari_sabuk_menahan_di_atas_stasiun():
    r = P.buat(4, MASSA, v_sabuk=KV.V_SABUK / 6)
    assert r.statistik['tahan_ambil_n'] > 0
    for tr in r.transfer:
        d_turun = next(s.durasi for s in r.segmen if s.label == f'turun_ambil_{tr.k}')
        assert tr.t_tiba_ambil - d_turun >= tr.t_siap - 1e-9            # turun hanya setelah kubus siap


def test_kolam_cukup_maks_satu_menunggu_satu_jalan_dan_kubus_tetap():
    r = P.buat(40, MASSA)
    assert r.statistik['tunda_kolam'] == 0
    assert r.statistik['maks_di_sabuk'] <= 2
    assert len(r.objek) == 2 * P.P_KOLAM                            # jumlah kubus aktif tetap
    assert P.cek_urutan_kolam(r) == []
    # n kubus diproses = n pelepasan ke sabuk (tanpa pramuat)
    lepas_sabuk = [e for e in r.kejadian if e.jenis == 'pindah' and e.z > MI.A]
    assert len(lepas_sabuk) == 40


def test_stasiun_keluar_kosong_sebelum_letak_berikutnya():
    r = P.buat(12, MASSA)
    for b in ('keluar_atas', 'keluar_bawah'):
        trs = [t for t in r.transfer if t.keluar == b]
        for a, c in zip(trs, trs[1:]):
            assert c.t_tiba_letak >= a.t_naik_letak + P.BEBAS_KELUAR / KV.V_SABUK


def test_waktu_siklus_lebih_singkat_dari_mode_lama(r6):
    assert P.ringkas(r6)['waktu_siklus_median_s'] < 30.0 * SK.faktor('waktu') / 2


def test_parkir_tersembunyi_di_rumah_portal():
    # poles visual4 E4: slot parkir di belakang ujung segmen sabuk --terus, di dalam portal + pengumpan
    for L, (masuk, _) in P.LINGKAR.items():
        x0, x1 = TP.rentang_pengumpan(P.x_ujung_luar(masuk), -1)
        w, tinggi = TP.ukuran_kardus_visual(MI.A)
        lb = 1.25 * KV.LEBAR
        for i in range(P.P_KOLAM):
            x, y = P.slot_parkir(L, i)
            assert x0 < x - w / 2 and x + w / 2 < x1
            assert abs(y - KV.stasiun(masuk)[1]) + w / 2 < lb / 2
            assert x + MI.A / 2 < P.x_ujung_terus(masuk)            # tidak menembus kotak sabuk --terus
        assert tinggi < KV.H_SABUK + 2 * MI.A                       # puncak kardus di bawah atas bukaan


def test_kejadian_lama_tidak_berubah_dan_baru_hanya_di_produksi():
    e = P.Kejadian('lekat', 'k', 1.0, x=0.1, y=0.2)
    assert e.xml() == '<kejadian><jenis>lekat</jenis><objek>k</objek><t>1.0</t><x>0.1</x><y>0.2</y></kejadian>'
    assert len(P.Kejadian('pindah', 'k', 1.0).teks().split()) == 11


def test_potong_ke_home_berakhir_home_tanpa_kejadian_sesudahnya(r6):
    from lengan_pnp import produksi_jalan as PJ
    t_now = r6.transfer[2].t_tiba_ambil
    r2, p = PJ.potong_ke_home(r6, t_now)
    assert p.t >= t_now + PJ.MARGIN_POTONG
    assert np.allclose(r2.traj.titik[-1].q, S.HOME)
    assert all(e.t < p.t + MI.OFFSET_T for e in r2.kejadian)
    # awalan identik dengan rencana lama sampai titik potong
    t = np.arange(0, p.t - S.T_MULAI, 0.01)
    assert np.array_equal(r2.traj.sampel(t)[0], r6.traj.sampel(t)[0])


def test_sisip_coba_ulang_awalan_identik_dan_sisa_bergeser(r6):
    from lengan_pnp import produksi_jalan as PJ
    k = 1
    r2, delta, baru, t_batal = PJ.sisip_coba_ulang(r6, k)
    tr = r6.transfer[k]
    t = np.arange(0, tr.t_naik_ambil - S.T_MULAI, 0.01)
    assert np.array_equal(r2.traj.sampel(t)[0], r6.traj.sampel(t)[0])
    assert r2.traj.durasi == pytest.approx(r6.traj.durasi + delta)
    assert any(e.jenis == 'lekat' and e.objek == tr.kubus and e.t > t_batal for e in baru)
    assert r2.transfer[k + 1].t_tiba_ambil == pytest.approx(r6.transfer[k + 1].t_tiba_ambil + delta)


def test_fk_banyak_sama_dengan_fk_dan_wilson():
    from lengan_pnp import analisis_produksi as A
    rng = np.random.default_rng(2026)
    q = rng.uniform(-2, 2, (50, 3))
    assert np.allclose(A.fk_banyak(q), np.array([K.fk(x) for x in q]), atol=1e-12)
    lo, hi = A.wilson(100, 100)
    assert hi == pytest.approx(1.0) and lo == pytest.approx(0.963, abs=1e-3)
    lo, hi = A.wilson(30, 30)
    assert lo == pytest.approx(0.886, abs=1e-3)


def test_tanpa_terus_konveyor_tidak_memuat_produksi():
    import subprocess
    import sys
    kode = ('import sys; from lengan_pnp import konveyor; '
            'assert "lengan_pnp.produksi_jalan" not in sys.modules; assert "lengan_pnp.produksi" not in sys.modules')
    subprocess.run([sys.executable, '-c', kode], check=True, timeout=120)


def test_segmen_pulang_unik_empat_pose_dan_semua_titik_potong_tanpa_objek(r6):
    from lengan_pnp import produksi_jalan as PJ
    seg = PJ.segmen_pulang_unik(r6)
    assert len(seg) == 4                                     # atas dua stasiun ambil + dua stasiun letak
    assert all(np.allclose(s.q1, S.HOME) and not s.bawa for s in seg)
    for p in r6.potong:                                      # titik potong: lengan tidak membawa objek
        sebelum = r6.segmen[p.i_seg - 1]
        assert not sebelum.bawa or sebelum.label.startswith('naik_letak')


def test_visual4_kubus_dilepas_lurus_dan_diputar_meja_putar():
    import math
    r = P.buat(4)
    pindah = [e for e in r.kejadian if e.jenis == 'pindah']
    assert pindah and all(e.yaw == 0.0 for e in pindah)
    put = [e for e in r.kejadian if e.jenis == 'putar']
    assert len(put) == 4
    for e in put:
        assert e.yaw in (P.yaw_ambil('masuk_atas'), P.yaw_ambil('masuk_bawah'))
        assert abs(math.degrees(e.yaw)) == pytest.approx(35.0, abs=1e-9)
    # pelepasan ke sabuk: di tengah lebar sabuk (y = y pusat sabuk)
    ke_sabuk = [e for e in pindah if abs(e.z - (KV.H_SABUK + MI.A / 2)) < 1e-12]
    assert ke_sabuk
    for e in ke_sabuk:
        assert any(abs(e.y - s.pusat[1]) < 1e-12 for s in KV.sabuk().values())


def test_visual4_lampu_menara_dari_segmen():
    r = P.buat(4)
    lam = [e for e in r.kejadian if e.jenis == 'lampu']
    assert lam[0].objek == 'menara' and lam[-1].x == P.MENARA_MERAH
    assert lam[-1].t == pytest.approx(r.t_akhir_ref + MI.OFFSET_T)
    # berganti keadaan setiap kejadian; kuning hanya di segmen tahan
    assert all(a.x != b.x for a, b in zip(lam, lam[1:]))
    t = S.T_MULAI
    for s in r.segmen:
        aktif = [e for e in lam if e.t <= t + MI.OFFSET_T + 1e-9][-1]
        if s.label.startswith(('tahan_ambil_', 'tahan_letak_')):
            assert aktif.x == P.MENARA_KUNING
        else:
            assert aktif.x == P.MENARA_HIJAU
        t = round(t + s.durasi, 6)


def test_visual4_sel_aktif_hanya_di_terus():
    from lengan_pnp import produksi_jalan as PJ
    blok = PJ.sel_aktif()
    assert blok.count('<sabuk>') == 4 and 'menara_kanan menara_kiri' in blok
    assert '<sel_aktif>' not in KV.visual_konveyor()


def test_visual4_sabuk_bergerak_hanya_terus_tanpa_collision():
    import xml.etree.ElementTree as ET
    lama = KV.visual_konveyor()
    assert 'garis_' not in lama
    root = ET.fromstring('<w>' + KV.visual_konveyor(terus=True) + '</w>')
    garis = [m for m in root.findall('model') if m.get('name').startswith('garis_')]
    assert len(garis) == 4
    for m in garis:
        nama = m.get('name')[len('garis_'):]
        g = KV.garis_sabuk(nama)
        assert m.find('static') is None and m.find('link/gravity').text == 'false'
        assert not list(m.iter('collision'))
        assert len(m.findall('link/visual')) == g['n']
        # rusuk menutupi tepat panjang sabuk visual di antara pusat rol (n periode)
        c, u = KV.sabuk()[nama].kotak_terus()
        assert g['n'] * g['periode'] == pytest.approx(u[0] - 2 * KV._p(0.006))


def test_visual4_lepas_dan_akhir_keluar_tersembunyi_sabuk_lama_tetap():
    import xml.etree.ElementTree as ET
    w, tinggi = TP.ukuran_kardus_visual(MI.A)
    for b in KV.STASIUN:
        s = KV.sabuk()[b]
        arah = -1 if b.startswith('masuk') else 1
        x0, x1 = TP.rentang_pengumpan(s.x_ujung_luar(), arah)
        if arah < 0:
            x, ext = P.x_awal_masuk(b), w / 2                         # dilepas yaw 0
        else:
            x, ext = P.x_akhir_keluar(b), w / 2 * (math.cos(math.radians(35)) + math.sin(math.radians(35)))
        assert x0 < x - ext and x + ext < x1
        # bukaan menutup kardus; tirai di atas kardus
        assert KV.H_SABUK + tinggi < KV.H_SABUK + 2 * MI.A * (1 - TP.TIRAI_TINGGI)
        # segmen --terus = kotak lama diperpanjang (sambungan rata: z, lebar, tinggi sama)
        c, u = s.kotak()
        ct, ut = s.kotak_terus()
        assert ut[0] == pytest.approx(u[0] + KV.PANJANG_DALAM_PORTAL) and (ut[1:] == u[1:]).all()
        assert ct[2] == c[2] and ct[1] == c[1]
        assert ct[0] - arah * ut[0] / 2 == pytest.approx(c[0] - arah * u[0] / 2)   # ujung dalam tetap
    # mode lama: collision sabuk tidak berubah
    lama = ET.fromstring(KV.visual_konveyor())
    for e in lama.iter('collision'):
        b = e.get('name')[2:]
        c, u = KV.sabuk()[b].kotak()
        assert [float(v) for v in e.find('pose').text.split()[:3]] == pytest.approx(list(c))
        assert [float(v) for v in e.find('geometry/box/size').text.split()] == pytest.approx(list(u))
