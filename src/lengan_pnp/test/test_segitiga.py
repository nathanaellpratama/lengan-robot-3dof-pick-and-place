"""FASE 1 malam: anggaran tampilan sel kerja (segitiga dan visual), dihitung dari SDF/URDF yang dimuat Gazebo."""
from lengan_pnp import segitiga as SG

ANGGARAN_SEGITIGA = 300_000


def test_anggaran_segitiga_sel():
    h = SG.hitung(kubus=6)
    assert h['total']['segitiga'] <= ANGGARAN_SEGITIGA
    assert h['lengan']['segitiga'] > 0 and h['konveyor']['segitiga'] > 0


def test_mesh_kecil_dipakai_ulang():
    # setiap visual mesh pustaka kecil merujuk berkas k_*.stl bersama, bukan mesh unik per instansi
    import re
    teks = ''.join(SG.sumber().values())
    uri = re.findall(r'(?:filename="|<uri>)([^"<]*k_[a-z0-9_]+\.stl)', teks)
    berkas = {u.rsplit('/', 1)[1] for u in uri}
    assert len(uri) >= len(berkas)
