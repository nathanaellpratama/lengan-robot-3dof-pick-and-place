"""Tampilan sel kerja gaya industri (cabang visual): potongan SDF yang HANYA berisi <visual>.

Tidak ada collision, inertial, link, atau joint baru:
- kubus kardus  -> visual kubus (tata_letak.sdf_kubus), collision/massa tidak berubah
- konveyor      -> visual di link `konveyor` yang sudah ada (collision kotak sabuk tetap)
- portal        -> visual di link `konveyor` yang sama, di ujung luar tiap sabuk
- lantai, garis bahaya, pagar -> visual tambahan di link `lantai` (world tahap 3) yang sudah ada
- lampu         -> elemen <light> world
Semua ukuran di sini = skala 1 dan dikali s (SK.panjang), jadi skala 1 dan 4 sama-sama benar.
Tekstur: lengan_pnp.tekstur (PNG buatan sendiri).
"""
from __future__ import annotations

import math

from lengan_kinematika import skala as SK
from lengan_pnp import tekstur as TX

_p = SK.panjang

# warna (rgb 0..1)
ALUMINIUM = (0.78, 0.79, 0.81)
ALUMINIUM_GELAP = (0.52, 0.54, 0.57)
SABUK_GELAP = (0.18, 0.18, 0.20)
SABUK_POLOS = (0.037, 0.037, 0.040)     # --terus (E3): setara linear tekstur sabuk 0.21 (sRGB)
KARDUS = (0.60, 0.43, 0.25)
KARDUS_GELAP = (0.42, 0.29, 0.16)     # alur lipatan kardus (malam D7)
LAKBAN = (0.80, 0.67, 0.46)
PORTAL_RUMAH = (0.90, 0.91, 0.92)
PORTAL_BINGKAI = (0.42, 0.44, 0.47)
PORTAL_LUBANG = (0.03, 0.03, 0.035)
PORTAL_DUDUKAN = (0.16, 0.17, 0.19)
PORTAL_PANEL_BAWAH = (0.72, 0.73, 0.75)
PANEL = (0.12, 0.12, 0.13)
LAMPU_MERAH = (0.95, 0.08, 0.06)
LAMPU_HIJAU = (0.10, 0.90, 0.20)
KUNING_PAGAR = (0.96, 0.77, 0.06)

# --------------------------------------------------------------------------- ukuran (skala 1)
# portal (lihat prompt V3): bukaan 1.25 x lebar sabuk, tinggi 2 x kubus, tebal rumah 0.1 (s = 4: 0.4 m)
PORTAL_TEBAL = 0.10
PORTAL_DINDING = 0.03
PORTAL_ATAP = 0.03
PORTAL_MASUK = -0.005          # ujung sabuk masuk sejauh ini ke rumah portal (negatif: portal mulai 5 mm x s di
                               # luar ujung sabuk). Kardus VISUAL antrean terjauh (A4, lebar 5/3) tepat sampai
                               # ujung sabuk; muka dalam portal (dengan tonjolan) 2 mm x s di luarnya
PORTAL_TONJOL = 0.003          # bukaan gelap menonjol dari kedua muka rumah
PORTAL_PLINTH = 0.008          # plinth gelap portal di lantai visual (A2)
# sel kerja: garis bahaya (bujur sangkar)
BAHAYA_SETENGAH = 0.42
BAHAYA_LEBAR = 0.02
LANTAI_SISI = 6.0              # visual lantai (collision bidang tak terbatas, tidak berubah)
# lantai visual diturunkan (pass visual kedua, A1). Permukaan sabuk TIDAK digeser (posisi ambil/letak);
# yang turun hanya tampilan lantai sedalam DALAM, sehingga sabuk tampak setinggi meja kerja.
# Collision lantai tetap di z = 0 (bidang tak terlihat; lihat keputusan W2).
SABUK_ATAS = 0.025             # = konveyor.H_SABUK / s (dicek test_tampilan)
TINGGI_SABUK_SASARAN = 0.85 / 4   # tinggi permukaan sabuk dari lantai baru: 0.85 m x (s/4)
DALAM_MIN, DALAM_MAKS = 0.3 / 4, 0.7 / 4


def kedalaman_lantai(sabuk_atas: float = SABUK_ATAS) -> float:
    """h (skala 1) = 0.85/4 - tinggi sabuk, dibatasi ke [0.3/4, 0.7/4]; dikali s untuk meter."""
    return min(max(TINGGI_SABUK_SASARAN - sabuk_atas, DALAM_MIN), DALAM_MAKS)


DALAM = kedalaman_lantai()     # skala 1: 0.175 (s = 4: 0.70 m; sabuk 0.80 m di atas lantai baru)
WARNA_PEDESTAL = (0.30, 0.32, 0.36)
WARNA_BAUT = (0.62, 0.63, 0.66)
# pagar (pass visual kedua, A3): tiga sisi, depan terbuka; ukuran skala 1
PAGAR_PANEL = 0.24             # lebar panel nominal sisi belakang (jumlah panel = round(lebar / PAGAR_PANEL))
Z_LENGAN_MAKS = 0.295          # titik tertinggi selubung visual lengan di atas z = 0 (68 run arsip: 0.2904)
PAGAR_TINGGI = max(1.9 / 4, Z_LENGAN_MAKS + DALAM + 0.3 / 4)   # dari lantai baru (s = 4: 2.18 m)
JARING_JARAK = 0.2 / 4         # jarak kawat (s = 4: 0.20 m; malam D6, sebelumnya 0.10 m: moire)
# sabuk yang menembus sisi kiri/kanan (dicek sama dengan konveyor.sabuk() oleh test_tampilan)
SABUK_Y = (-0.13766, 0.13766)  # pusat y sabuk bawah/atas
SABUK_LEBAR = 0.09
BUKAAN_LEBAR = 1.2 * SABUK_LEBAR
BUKAAN_ATAS = SABUK_ATAS + 2 * 0.03 + 0.01   # z (di atas z = 0) palang atas bukaan: sabuk + tinggi bukaan
                                              # portal (2 x kubus) + 1 cm
WARNA_JARING = (1, 1, 1)
MERAH_ESTOP = (0.85, 0.05, 0.04)

# --------------------------------------------------------------------------- geometri sel (poles visual4 E1)
# Garis bahaya = kotak kerja + BAHAYA_MARGIN di tiap sisi (margin sama); pagar tiga sisi = garis bahaya +
# PAGAR_JARAK (jarak sama di kiri, kanan, belakang; ujung depan sisi samping dicerminkan dari belakang, depan
# terbuka). Kotak kerja dihitung dari parameter geometri (skala 1; dikali s saat SDF dibuat):
#   konveyor: lingkaran sapuan lengan R = maks(jangkau horizontal gripper di HOME, rho stasiun + setengah
#             diagonal kardus visual) -> bujur sangkar +-R di sekitar lengan (keempat stasiun di dalamnya).
#   meja    : kotak meja kerja tahap 7 (meja tidak digeser) digabung dengan jangkau gripper di HOME.
# Bukaan sabuk dan pintu tetap di sisi samping pada y yang sama (SABUK_Y, belakang sabuk atas).
STASIUN_RHO = 0.24             # = konveyor.RHO / s (dicek test_tampilan)
HOME = (0.0, 0.5, -1.0)        # = skenario.HOME (dicek test_tampilan)
MEJA_KOTAK = (-0.15, 0.45, -0.40, 0.40)   # x0, x1, y0, y1 meja tahap 7 = tata_letak.MEJA_* (dicek test)
BAHAYA_MARGIN = 0.09           # skala 1 (s = 4: 0.36 m); konveyor: garis tetap di +-0.42 seperti sebelumnya
PAGAR_JARAK = 0.12             # skala 1 (s = 4: 0.48 m) dari tepi luar garis bahaya
SKENARIO_SEL = ('konveyor', 'meja')


def jangkau_home() -> float:
    """Jangkau horizontal terjauh gripper di HOME (skala 1)."""
    import numpy as np
    from lengan_pnp import gripper as GR
    P = GR.titik_gripper_world(np.array(HOME))
    return float(np.hypot(P[:, 0], P[:, 1]).max()) / SK.S


def kotak_kerja(skenario: str = 'konveyor') -> tuple[float, float, float, float]:
    """(x0, x1, y0, y1) kotak kerja (skala 1)."""
    rh = jangkau_home()
    if skenario == 'konveyor':
        lebar_k = FAKTOR_KUBUS_VISUAL * 0.03
        R = max(rh, STASIUN_RHO + lebar_k / math.sqrt(2))
        return (-R, R, -R, R)
    if skenario == 'meja':
        x0, x1, y0, y1 = MEJA_KOTAK
        return (min(x0, -0.0), max(x1, rh), y0, y1)
    raise ValueError(skenario)


def geometri_sel(skenario: str = 'konveyor') -> dict:
    """Garis bahaya (x0, x1, y0, y1; garis tengah garis) dan pagar (x_kiri, x_kanan, y_belakang, y_depan)."""
    x0, x1, y0, y1 = kotak_kerja(skenario)
    m = BAHAYA_MARGIN
    bahaya = (x0 - m, x1 + m, y0 - m, y1 + m)
    d = PAGAR_JARAK + BAHAYA_LEBAR / 2
    return {'skenario': skenario, 'kerja': (x0, x1, y0, y1), 'bahaya': bahaya,
            'x_kiri': bahaya[0] - d, 'x_kanan': bahaya[1] + d, 'y_belakang': bahaya[3] + d,
            'y_depan': bahaya[2] - d}


_SEL = None                    # geometri skenario yang sedang ditulis (lihat atur_sel)


def sel() -> dict:
    global _SEL
    if _SEL is None:
        _SEL = geometri_sel('konveyor')
    return _SEL


class atur_sel:
    """with atur_sel('meja'): ... -> fungsi visual pagar/garis/lampu memakai geometri skenario itu."""

    def __init__(self, skenario: str):
        self.g = geometri_sel(skenario)

    def __enter__(self):
        global _SEL
        self.lama, _SEL = sel(), self.g
        return self.g

    def __exit__(self, *a):
        global _SEL
        _SEL = self.lama


def __getattr__(nama):
    """PAGAR_X/PAGAR_Y/PAGAR_Y_DEPAN/LAMPU_KERJA_U = nilai skenario konveyor (dipakai test dan sel_rviz)."""
    g = geometri_sel('konveyor')
    if nama == 'PAGAR_X':
        return g['x_kanan']
    if nama == 'PAGAR_Y':
        return g['y_belakang']
    if nama == 'PAGAR_Y_DEPAN':
        return g['y_depan']
    if nama == 'LAMPU_KERJA_U':
        return lampu_kerja_u(g)
    raise AttributeError(nama)


# PBR sederhana (A6): semua visual memakai alur kerja metal (roughness/metalness). Tanpa peta lingkungan
# (tidak ada cubemap buatan sendiri), permukaan logam tinggi tampil gelap karena tidak ada pantulan, jadi
# metalness dibatasi; nilai `logam` pemanggil tetap menyatakan niat (aluminium > cat > plastik).
LOGAM_MAKS = 0.35


def material(rgb, tekstur: str | None = None, emisi=None, kasar: float = 0.7, logam: float = 0.0,
             dua_sisi: bool = False) -> str:
    s = f'{rgb[0]:.4g} {rgb[1]:.4g} {rgb[2]:.4g} 1'
    e = '' if emisi is None else f'<emissive>{emisi[0]:.4g} {emisi[1]:.4g} {emisi[2]:.4g} 1</emissive>'
    d = '<double_sided>true</double_sided>' if dua_sisi else ''
    peta = f'<albedo_map>{TX.path(tekstur)}</albedo_map>' if tekstur else ''
    pbr = (f'<pbr><metal>{peta}<metalness>{min(logam, LOGAM_MAKS):.3g}</metalness>'
           f'<roughness>{kasar:.3g}</roughness></metal></pbr>')
    return f'<material><ambient>{s}</ambient><diffuse>{s}</diffuse>{e}{d}{pbr}</material>'


BAYANGAN_MIN = 0.030                    # x s: benda dengan ukuran terbesar di bawah ini (12 cm di s = 4) tanpa bayangan
STRIP_TEBAL, STRIP_LEBAR = 0.004, 0.020   # x s: strip/celah tipis yang menempel pada benda lain


def _bayangan_tak_perlu(v: str) -> bool:
    """True bila bayangan visual ini tidak terlihat: benda kecil, strip tipis, baut/mur, atau tempelan datar."""
    import re
    def angka(tag):                                                                    # noqa: E306
        m = re.search(f'<{tag}>([^<]+)</{tag}>', v)
        return [float(x) / SK.S for x in m[1].split()] if m else []
    if '<box>' in v:
        u = angka('size')
    elif '<cylinder>' in v:
        d = 2 * angka('radius')[0]
        u = [d, d] + angka('length')
    elif '<sphere>' in v:
        u = [2 * angka('radius')[0]] * 3
    elif '<plane>' in v:
        return 'jaring_' not in v                   # stiker, garis, tulisan; jaring pagar tetap berbayang
    else:
        return 'k_baut.stl' in v or 'k_mur.stl' in v
    u.sort()
    return u[2] < BAYANGAN_MIN or (u[0] < STRIP_TEBAL and u[1] < STRIP_LEBAR)


def ringankan_bayangan(teks: str) -> str:
    """Matikan bayangan detail kecil di seluruh SDF world (keputusan L11). Tiap benda berbayang digambar lagi untuk
    peta bayangan, dan driver grafis WSL membocorkan memori GUI per benda per frame. Bentuk/warna tidak berubah."""
    import re
    def ganti(m):                                                                      # noqa: E306
        v = m[0]
        if '<cast_shadows>' in v or not _bayangan_tak_perlu(v):
            return v
        i = v.index('>') + 1
        return v[:i] + '<cast_shadows>false</cast_shadows>' + v[i:]
    return re.sub(r'<visual name=.*?</visual>', ganti, teks, flags=re.S)


def kotak(nama, x, y, z, sx, sy, sz, rgb, yaw=0.0, **m) -> str:
    """Kotak visual; ukuran dan posisi sudah dalam meter (sudah dikali s)."""
    return (f'<visual name="{nama}"><pose>{x!r} {y!r} {z!r} 0 0 {yaw!r}</pose>'
            f'<geometry><box><size>{sx!r} {sy!r} {sz!r}</size></box></geometry>{material(rgb, **m)}</visual>')


def silinder(nama, x, y, z, r, l, rgb, roll=0.0, pitch=0.0, yaw=0.0, **m) -> str:
    return (f'<visual name="{nama}"><pose>{x!r} {y!r} {z!r} {roll!r} {pitch!r} {yaw!r}</pose>'
            f'<geometry><cylinder><radius>{r!r}</radius><length>{l!r}</length></cylinder></geometry>'
            f'{material(rgb, **m)}</visual>')


def bidang(nama, x, y, z, sx, sy, rgb, normal=(0, 0, 1), roll=0.0, yaw=0.0, **m) -> str:
    n = ' '.join(f'{v:g}' for v in normal)
    return (f'<visual name="{nama}"><pose>{x!r} {y!r} {z!r} {roll!r} 0 {yaw!r}</pose>'
            f'<geometry><plane><normal>{n}</normal><size>{sx!r} {sy!r}</size></plane></geometry>'
            f'{material(rgb, **m)}</visual>')


def path_mesh_kecil(jenis: str) -> str:
    """Path absolut mesh pustaka kecil (lengan_description/meshes/<jenis>.stl, buat_mesh.py)."""
    from ament_index_python.packages import get_package_share_directory
    return f'{get_package_share_directory("lengan_description")}/meshes/{jenis}.stl'


def mesh(nama, jenis, x, y, z, sx, sy, sz, rgb, roll=0.0, pitch=0.0, yaw=0.0, **m) -> str:
    """Visual mesh pustaka kecil (satu berkas dipakai ulang), ukuran satuan dikali (sx, sy, sz) meter."""
    return (f'<visual name="{nama}"><pose>{x!r} {y!r} {z!r} {roll!r} {pitch!r} {yaw!r}</pose>'
            f'<geometry><mesh><uri>{path_mesh_kecil(jenis)}</uri><scale>{sx!r} {sy!r} {sz!r}</scale></mesh>'
            f'</geometry>{material(rgb, **m)}</visual>')


# --------------------------------------------------------------------------- kubus kardus (V2, A4)
# Kubus tampak lebih besar (pass visual kedua, A4): HANYA visual; ukuran, massa, dan collision tetap.
FAKTOR_KUBUS_VISUAL = 5 / 3      # lebar visual / sisi fisik (s = 4: 0.12 -> 0.20 m)
# Tinggi visual dibatasi: saat dipegang, sisi atas kubus fisik hanya CELAH_ATAS_KUBUS di bawah tool0 dan
# telapak gripper setebal TEBAL_TELAPAK di bawah tool0 (skala 1). Kubus seragam 5/3 atau 1.4 yang alasnya
# sejajar alas collision menembus telapak dan flens (keputusan W9, gambar a4_p1/a4_p2), jadi tinggi visual
# = sisi fisik + celah sisa ke telapak - SISA_CELAH: kardus lebar agak pipih (s = 4: 0.20 x 0.20 x 0.126 m).
CELAH_ATAS_KUBUS = 0.010         # = (misi.TINGGI_CENGKERAM - A/2) / s (dicek test)
TEBAL_TELAPAK = 0.008            # = config/gripper.yaml telapak.tebal (dicek test)
SISA_CELAH = 0.0005
CELAH_JARI = 0.0012              # celah visual jari ke kardus visual per sisi (skala 1)


def ukuran_kardus_visual(a: float) -> tuple[float, float]:
    """(lebar, tinggi) visual kardus untuk kubus fisik bersisi a (meter)."""
    w = FAKTOR_KUBUS_VISUAL * a
    return w, min(w, a + _p(CELAH_ATAS_KUBUS - TEBAL_TELAPAK - SISA_CELAH))


def jarak_dalam_jari_visual() -> float:
    """Jarak antar-muka dalam jari visual (skala 1) = lebar kardus visual + 2 celah."""
    return FAKTOR_KUBUS_VISUAL * SK.nilai('sisi_kubus') / SK.S + 2 * CELAH_JARI


def visual_kardus(a: float) -> str:
    """Kotak kardus cokelat + strip lakban melingkar (atas dan dua sisi). Alas visual sejajar alas
    collision (pusat digeser ke atas setengah selisih tinggi), jadi kardus tidak tenggelam di sabuk."""
    w, t = ukuran_kardus_visual(a)
    dz = (t - a) / 2
    e = w * 0.004                                   # lakban sedikit di luar badan, tanpa berkedip
    out = (kotak('visual', 0.0, 0.0, dz, w, w, t, KARDUS, kasar=0.95)
           + kotak('lakban', 0.0, 0.0, dz, w + 2 * e, 0.24 * w, t + 2 * e, LAKBAN, kasar=0.5))
    # malam D7: alur lipatan tutup di atas (dua garis sejajar lakban dekat tepi +-y, satu garis tengah
    # tertutup lakban), garis lipatan tegak di keempat sudut, dan stiker persegi bergaris (tanpa teks)
    # di muka +x dan -x di samping lakban. Semua setebal <= e di luar badan (tidak melewati lakban).
    za = dz + t / 2
    for i, sy in enumerate((-1, 1)):
        out += kotak(f'lipatan{i}', 0.0, sy * (w / 2 - 0.10 * w), za + e * 0.25, w * 0.995, w * 0.012, e * 0.5,
                     KARDUS_GELAP, kasar=1.0)
    for i, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
        out += kotak(f'sudut{i}', sx * (w / 2 - w * 0.004), sy * (w / 2 - w * 0.004), dz, w * 0.012, w * 0.012,
                     t * 0.98, KARDUS_GELAP, kasar=1.0)
    sk = min(0.26 * w, 0.6 * t)
    for i, sx in enumerate((1, -1)):               # dua stiker, simetri titik (muka +x dan -x)
        out += kotak(f'stiker{i}', sx * (w / 2 + e * 0.5), sx * 0.27 * w, dz + 0.05 * t, e, sk, sk, (1, 1, 1),
                     tekstur='stiker', kasar=0.6)
    return out


# --------------------------------------------------------------------------- konveyor (V3)
def jumlah_pasang_kaki(panjang: float) -> int:
    """2-3 pasang kaki per sabuk, jarak mengikuti panjang (skala 1: 0.7 -> 3 pasang)."""
    return max(2, min(3, round(panjang / _p(0.30)) + 1))


def visual_sabuk(nama: str, cx: float, cy: float, panjang: float, lebar: float, h: float,
                 bergaris: bool = True) -> list[str]:
    """Konveyor sabuk berkaki (pass visual kedua, A2). Bagian atas tetap di dalam kotak collision sabuk
    (x: panjang, y: lebar, z: h - rangka .. h) kecuali rel yang 1.5 mm (x s) di atas sabuk; kaki,
    palang, pelat kaki, dan motor penggerak turun ke lantai visual (z_lantai). Tanpa fisika."""
    v = []
    zl = z_lantai()
    t_rangka = _p(0.006)                            # tebal balok samping
    d_rangka = _p(0.016)                            # tinggi profil rangka samping
    r_rol = _p(0.006)
    lebar_sabuk = lebar - 2 * t_rangka - _p(0.002)
    z_sabuk_atas = h - _p(0.0002)                   # di bawah alas kubus (z = h)
    t_sabuk = _p(0.003)
    logam = dict(kasar=0.35, logam=0.5)
    # sabuk: di antara pusat kedua rol, tekstur garis melintang (u = y kotak, lihat tekstur.py)
    if bergaris:
        v.append(kotak(f'sabuk_{nama}', cx, cy, z_sabuk_atas - t_sabuk / 2, panjang - 2 * r_rol, lebar_sabuk,
                       t_sabuk, (1, 1, 1), tekstur='sabuk', kasar=0.85))
    else:                                           # mode --terus: polos, pola dari rusuk bergerak (E3)
        v.append(kotak(f'sabuk_{nama}', cx, cy, z_sabuk_atas - t_sabuk / 2, panjang - 2 * r_rol, lebar_sabuk,
                       t_sabuk, SABUK_POLOS, kasar=0.85))
    for i, xr in enumerate((cx - panjang / 2 + r_rol, cx + panjang / 2 - r_rol)):
        v.append(silinder(f'rol{i}_{nama}', xr, cy, z_sabuk_atas - r_rol, r_rol, lebar_sabuk, ALUMINIUM_GELAP,
                          roll=math.pi / 2, kasar=0.4, logam=0.6))
    # rangka samping (profil aluminium) + rel
    z0 = h - d_rangka
    z1 = h + _p(0.0015)
    for i, s in enumerate((-1, 1)):
        yb = cy + s * (lebar / 2 - t_rangka / 2)
        v.append(kotak(f'rangka{i}_{nama}', cx, yb, (z0 + z1) / 2, panjang, t_rangka, z1 - z0, ALUMINIUM, **logam))
    v.append(kotak(f'balik_{nama}', cx, cy, z0 + _p(0.002), panjang - 2 * r_rol, lebar_sabuk, _p(0.002),
                   SABUK_GELAP))
    # kaki profil persegi dari lantai visual ke bawah rangka, pelat kaki, palang
    t_kaki = _p(0.009)
    n = jumlah_pasang_kaki(panjang)
    sisip = _p(0.06)
    xs = [cx - panjang / 2 + sisip + k * (panjang - 2 * sisip) / (n - 1) for k in range(n)]
    yk = [cy + s * (lebar / 2 - t_kaki / 2) for s in (-1, 1)]
    for k, xk in enumerate(xs):
        for i, y in enumerate(yk):
            v.append(kotak(f'kaki{k}{i}_{nama}', xk, y, (zl + z0) / 2, t_kaki, t_kaki, z0 - zl, ALUMINIUM_GELAP,
                           **logam))
            v.append(kotak(f'pelat_kaki{k}{i}_{nama}', xk, y, zl + _p(0.001), _p(0.024), _p(0.024), _p(0.002),
                           PORTAL_DUDUKAN, kasar=0.6))
        # palang silang antar-kaki (melintang)
        v.append(kotak(f'palang{k}_{nama}', xk, cy, zl + 0.3 * (z0 - zl), t_kaki * 0.8, lebar - 2 * t_kaki,
                       t_kaki * 0.8, ALUMINIUM_GELAP, **logam))
    # palang memanjang di kedua sisi, setinggi palang melintang
    for i, y in enumerate(yk):
        v.append(kotak(f'palang_panjang{i}_{nama}', (xs[0] + xs[-1]) / 2, y, zl + 0.3 * (z0 - zl), xs[-1] - xs[0],
                       t_kaki * 0.7, t_kaki * 0.7, ALUMINIUM_GELAP, **logam))
    # motor penggerak (silinder hitam + kotak gir) di bawah ujung yang dekat lengan
    xm = cx + (1 if abs(cx + panjang / 2) < abs(cx - panjang / 2) else -1) * (panjang / 2 - _p(0.03))
    v.append(kotak(f'gir_{nama}', xm, cy - lebar / 2 - _p(0.008), z0 - _p(0.004), _p(0.02), _p(0.012), _p(0.018),
                   PORTAL_BINGKAI, kasar=0.5, logam=0.4))
    v.append(silinder(f'motor_{nama}', xm, cy - lebar / 2 - _p(0.022), z0 - _p(0.004), _p(0.008), _p(0.022),
                      (0.06, 0.06, 0.07), roll=math.pi / 2, kasar=0.5))
    v += detail_sabuk(nama, cx, cy, panjang, lebar, h, xs, xm)
    return v


# --------------------------------------------------------------------------- detail konveyor (malam D4)
GELAP_ALUR = (0.20, 0.21, 0.23)        # garis alur T-slot dan celah
BIRU_MOTOR = (0.16, 0.30, 0.52)
LENSA = (0.10, 0.45, 0.85)


def _baut(nama, x, y, z, ukuran, arah='z', rgb=WARNA_BAUT):
    """Kepala baut pustaka (k_baut, lebar kunci = ukuran meter) menghadap arah +z, +y, -y, +x, -x."""
    rpy = {'z': (0, 0, 0), '+y': (-math.pi / 2, 0, 0), '-y': (math.pi / 2, 0, 0),
           '+x': (0, math.pi / 2, 0), '-x': (0, -math.pi / 2, 0)}[arah]
    return mesh(nama, 'k_baut', x, y, z, ukuran, ukuran, ukuran, rgb, *rpy, kasar=0.4, logam=0.3)


def detail_sabuk(nama, cx, cy, panjang, lebar, h, xs, xm) -> list[str]:
    """Detail bentuk konveyor (visual saja): alur T-slot di rangka dan kaki, pelat sambung + baut di tiap
    sambungan kaki-rangka, penyetel kaki (mur + baut jangkar), pelat sudut palang, tutup ujung rol + baut,
    rel pemandu samping dengan braket dan baut penyetel, penutup rantai dan kotak terminal motor,
    penegang sabuk di ujung lain, jalur kabel, tepi sabuk. Semua di bawah permukaan sabuk (z = h) kecuali
    rel pemandu (sampai h + 7 mm x s, di luar lebar kardus visual dan di luar jangkauan jari)."""
    v = []
    zl = z_lantai()
    t_rangka, d_rangka, r_rol = _p(0.006), _p(0.016), _p(0.006)
    z0, z1 = h - d_rangka, h + _p(0.0015)
    t_kaki = _p(0.009)
    zp = zl + 0.3 * (z0 - zl)
    lebar_sabuk = lebar - 2 * t_rangka - _p(0.002)
    yk = [cy + s * (lebar / 2 - t_kaki / 2) for s in (-1, 1)]
    for i, s in enumerate((-1, 1)):
        yo = cy + s * lebar / 2                       # muka luar rangka
        arah = '+y' if s > 0 else '-y'
        # alur T-slot: dua garis gelap di muka luar rangka
        for j, dz in enumerate((-_p(0.004), _p(0.004))):
            v.append(kotak(f'alur{i}{j}_{nama}', cx, yo + s * _p(0.0003), (z0 + z1) / 2 + dz, panjang * 0.995,
                           _p(0.0006), _p(0.0014), GELAP_ALUR))
        # tutup ujung rol (rumah bantalan) + baut di sumbu rol
        for k, xr in enumerate((cx - panjang / 2 + r_rol, cx + panjang / 2 - r_rol)):
            v.append(silinder(f'tutup_rol{k}{i}_{nama}', xr, yo + s * _p(0.0015), h - _p(0.0002) - r_rol,
                              1.25 * r_rol, _p(0.003), ALUMINIUM_GELAP, roll=math.pi / 2, kasar=0.4, logam=0.4))
            v.append(_baut(f'baut_rol{k}{i}_{nama}', xr, yo + s * _p(0.003), h - _p(0.0002) - r_rol, _p(0.004), arah))
        # rel pemandu di atas tepi sabuk + braket + baut penyetel
        yr = cy + s * (lebar / 2 - t_rangka - _p(0.0015))
        v.append(kotak(f'rel_pemandu{i}_{nama}', cx, yr, h + _p(0.0045), panjang * 0.92, _p(0.002), _p(0.005),
                       ALUMINIUM, kasar=0.35, logam=0.5))
        for k in range(4):
            xb = cx - 0.4 * panjang + k * 0.8 * panjang / 3
            v.append(kotak(f'braket_rel{i}{k}_{nama}', xb, cy + s * (lebar / 2 - _p(0.003)), z1 + _p(0.0012),
                           _p(0.006), _p(0.010), _p(0.0024), ALUMINIUM_GELAP, kasar=0.4, logam=0.4))
            v.append(_baut(f'baut_rel{i}{k}_{nama}', xb, yo + s * _p(0.0012), z1 + _p(0.0012), _p(0.003), arah))
        # tepi sabuk (strip gelap) di bawah permukaan sabuk
        v.append(kotak(f'tepi_sabuk{i}_{nama}', cx, cy + s * (lebar_sabuk / 2 - _p(0.0015)), h - _p(0.00014),
                       panjang - 2 * r_rol, _p(0.003), _p(0.0001), (0.08, 0.08, 0.09), kasar=0.9))
    for k, xk in enumerate(xs):
        for i, (y, s) in enumerate(zip(yk, (-1, 1))):
            arah = '+y' if s > 0 else '-y'
            yo = y + s * t_kaki / 2
            # alur di muka luar kaki
            v.append(kotak(f'alur_kaki{k}{i}_{nama}', xk, yo + s * _p(0.0003), (zl + z0) / 2, _p(0.0014),
                           _p(0.0006), z0 - zl - _p(0.01), GELAP_ALUR))
            # pelat sambung kaki-rangka + dua baut
            v.append(kotak(f'pelat_sambung{k}{i}_{nama}', xk, cy + s * (lebar / 2 + _p(0.0006)), z0 + _p(0.002),
                           _p(0.022), _p(0.0012), _p(0.016), ALUMINIUM_GELAP, kasar=0.4, logam=0.4))
            for j, dx in enumerate((-_p(0.006), _p(0.006))):
                v.append(_baut(f'baut_sambung{k}{i}{j}_{nama}', xk + dx, cy + s * (lebar / 2 + _p(0.0012)),
                               z0 + _p(0.004), _p(0.0035), arah))
            # penyetel kaki: mur besar + baut jangkar di pelat kaki
            v.append(mesh(f'penyetel{k}{i}_{nama}', 'k_mur', xk, y, zl + _p(0.002), _p(0.013), _p(0.013),
                          _p(0.006), ALUMINIUM_GELAP, kasar=0.4, logam=0.4))
            v.append(_baut(f'jangkar{k}{i}_{nama}', xk + _p(0.008), y + _p(0.008), zl + _p(0.002), _p(0.004)))
            # pelat sudut palang melintang (satu muka)
            v.append(kotak(f'pelat_sudut{k}{i}_{nama}', xk + t_kaki * 0.4 + _p(0.0006), y - s * _p(0.008),
                           zp + _p(0.008), _p(0.0012), _p(0.014), _p(0.014), ALUMINIUM_GELAP))
    # penutup rantai (ujung penggerak) + kotak terminal + tutup kipas motor
    xr = cx + (panjang / 2 - r_rol if xm > cx else -(panjang / 2 - r_rol))
    yg = cy - lebar / 2 - _p(0.006)
    v.append(kotak(f'penutup_rantai_{nama}', (xm + xr) / 2, yg, (z0 - _p(0.004) + h - r_rol) / 2,
                   abs(xr - xm) + _p(0.018), _p(0.004), h - r_rol - z0 + _p(0.016), BIRU_MOTOR, kasar=0.5))
    v.append(kotak(f'terminal_motor_{nama}', xm, cy - lebar / 2 - _p(0.022), z0 + _p(0.0055), _p(0.008),
                   _p(0.008), _p(0.005), (0.06, 0.06, 0.07)))
    v.append(silinder(f'kipas_motor_{nama}', xm, cy - lebar / 2 - _p(0.034), z0 - _p(0.004), _p(0.0075), _p(0.003),
                      ALUMINIUM_GELAP, roll=math.pi / 2, kasar=0.6))
    # penegang sabuk di ujung lain (kedua sisi): blok + batang ulir + mur
    xt = cx - (panjang / 2 - _p(0.012) if xm > cx else -(panjang / 2 - _p(0.012)))
    for i, s in enumerate((-1, 1)):
        yo = cy + s * (lebar / 2 + _p(0.002))
        v.append(kotak(f'penegang{i}_{nama}', xt, yo, h - r_rol, _p(0.016), _p(0.004), _p(0.008), ALUMINIUM_GELAP,
                       kasar=0.4, logam=0.4))
        v.append(silinder(f'ulir_penegang{i}_{nama}', xt + (1 if xm > cx else -1) * _p(0.012), yo, h - r_rol,
                          _p(0.0012), _p(0.014), ALUMINIUM, pitch=math.pi / 2, kasar=0.3, logam=0.5))
    # jalur kabel (kanal) di bawah rangka sisi motor
    v.append(kotak(f'jalur_kabel_{nama}', cx, cy - lebar / 2 + _p(0.012), z0 - _p(0.006), panjang * 0.8, _p(0.012),
                   _p(0.004), (0.25, 0.26, 0.28), kasar=0.6))
    return v


def visual_sensor(nama: str, sx: float, cy: float, lebar: float, h: float) -> list[str]:
    """Sensor fotolistrik di stasiun ambil (hulu 30 mm x s): braket, badan, lensa menghadap melintang
    sabuk, dan reflektor di sisi seberang. Di luar lebar sabuk, jauh dari jari gripper."""
    x = sx - _p(0.03)
    yo = cy - lebar / 2 - _p(0.004)
    yr = cy + lebar / 2 + _p(0.003)
    z = h + _p(0.0075)
    return [
        kotak(f'sensor_braket_{nama}', x, yo, h + _p(0.002), _p(0.008), _p(0.003), _p(0.010), ALUMINIUM_GELAP),
        kotak(f'sensor_badan_{nama}', x, yo - _p(0.002), z, _p(0.008), _p(0.006), _p(0.010), (0.12, 0.12, 0.13)),
        silinder(f'sensor_lensa_{nama}', x, yo + _p(0.0012), z, _p(0.0022), _p(0.0008), LENSA, roll=math.pi / 2,
                 emisi=(0.05, 0.2, 0.4), kasar=0.2),
        kotak(f'sensor_led_{nama}', x, yo - _p(0.002), z + _p(0.0052), _p(0.002), _p(0.002), _p(0.0006),
              (1.0, 0.55, 0.05), emisi=(0.8, 0.4, 0.0)),
        kotak(f'reflektor_{nama}', x, yr, z, _p(0.008), _p(0.0015), _p(0.008), (0.85, 0.15, 0.1), kasar=0.3),
    ]


def visual_portal(nama: str, x_ujung: float, arah_luar: int, cy: float, lebar: float, h: float,
                  sisi_kubus: float) -> list[str]:
    """Portal di ujung luar sabuk. arah_luar = -1 (ujung kiri, sabuk masuk) atau +1 (kanan, keluar).
    Rumah putih, bukaan persegi gelap dengan bingkai, dudukan bawah gelap, panel dua lampu."""
    T = _p(PORTAL_TEBAL)
    xc = x_ujung + arah_luar * (T / 2 - _p(PORTAL_MASUK))
    lb = 1.25 * lebar                               # lebar bukaan
    tb = 2.0 * sisi_kubus                           # tinggi bukaan
    dind = _p(PORTAL_DINDING)
    atap = _p(PORTAL_ATAP)
    lebar_rumah = lb + 2 * dind
    z_atas = h + tb + atap
    zp = z_lantai() + _p(PORTAL_PLINTH)           # atas plinth
    v = [
        # plinth gelap di lantai visual (A1) + panel bawah di antara dinding, di bawah bukaan
        kotak(f'portal_dudukan_{nama}', xc, cy, z_lantai() + _p(PORTAL_PLINTH) / 2, T + _p(0.004),
              lebar_rumah + _p(0.004), _p(PORTAL_PLINTH), PORTAL_DUDUKAN),
        kotak(f'portal_panel_bawah_{nama}', xc, cy, (zp + h) / 2, T - _p(0.004), lb, h - zp, PORTAL_PANEL_BAWAH,
              kasar=0.5),
        # dua dinding dan atap, putih
        kotak(f'portal_atap_{nama}', xc, cy, h + tb + atap / 2, T, lebar_rumah, atap, PORTAL_RUMAH, kasar=0.4),
    ]
    for i, s in enumerate((-1, 1)):
        v.append(kotak(f'portal_dinding{i}_{nama}', xc, cy + s * (lb / 2 + dind / 2), (zp + h + tb) / 2,
                       T, dind, h + tb - zp, PORTAL_RUMAH, kasar=0.4))
    # bingkai (sedikit menonjol dari kedua muka) lalu bukaan gelap (lebih menonjol lagi)
    bk = _p(0.006)
    v.append(kotak(f'portal_bingkai_{nama}', xc, cy, h + tb / 2, T + _p(0.004), lb + 2 * bk, tb + bk,
                   PORTAL_BINGKAI))
    v.append(kotak(f'portal_bukaan_{nama}', xc, cy, h + tb / 2 + _p(0.0005), T + 2 * _p(PORTAL_TONJOL), lb,
                   tb - _p(0.001),
                   PORTAL_LUBANG, kasar=1.0))
    # panel lampu di atap, menghadap ke lengan (ke dalam sel)
    pz = z_atas + _p(0.0125)
    v.append(kotak(f'portal_panel_{nama}', xc, cy, pz, _p(0.02), _p(0.05), _p(0.025), PANEL))
    muka = xc - arah_luar * (_p(0.01) + _p(0.002))
    for i, (dy, rgb) in enumerate(((-_p(0.012), LAMPU_MERAH), (_p(0.012), LAMPU_HIJAU))):
        v.append(silinder(f'portal_lampu{i}_{nama}', muka, cy + dy, pz, _p(0.0065), _p(0.004), rgb,
                          pitch=math.pi / 2, emisi=tuple(0.8 * c for c in rgb), kasar=0.2))
    v += detail_portal(nama, xc, arah_luar, cy, lb, tb, h, T, dind, zp)
    return v


TIRAI = (0.10, 0.10, 0.11)
TIRAI_TEBAL = 0.0015                   # skala 1; tirai karet di muka dalam bukaan
TIRAI_JARAK = 0.0003
TIRAI_TINGGI = 0.42                    # bagian atas bukaan yang ditutup tirai (kardus visual lewat di bawahnya)


PENGUMPAN_TEBAL = 0.10                 # skala 1, rumah pengumpan di belakang muka luar portal (--terus, E4)


def visual_sabuk_dalam(nama: str, x_ujung: float, x_ujung_terus: float, cy: float, lebar: float,
                       h: float) -> list[str]:
    """Permukaan sabuk polos dari rol ujung luar sampai ujung segmen --terus di dalam portal (visual, E4)."""
    t_rangka, r_rol = _p(0.006), _p(0.006)
    lebar_sabuk = lebar - 2 * t_rangka - _p(0.002)
    z_sabuk_atas, t_sabuk = h - _p(0.0002), _p(0.003)
    arah = 1.0 if x_ujung_terus > x_ujung else -1.0
    x0 = x_ujung - arah * r_rol                    # pusat rol ujung luar (sabuk visual lama berakhir di sini)
    return [kotak(f'sabuk_dalam_{nama}', (x0 + x_ujung_terus) / 2, cy, z_sabuk_atas - t_sabuk / 2,
                  abs(x_ujung_terus - x0), lebar_sabuk, t_sabuk, SABUK_POLOS, kasar=0.85)]


def visual_pengumpan(nama: str, x_ujung: float, arah_luar: int, cy: float, lebar: float, h: float,
                     sisi_kubus: float) -> list[str]:
    """Rumah pengumpan tertutup (visual, hanya --terus) yang menempel di muka luar portal: menutup ujung
    segmen sabuk di dalam portal dan slot parkir kubus, sehingga pelepasan/daur ulang (teleport) tidak pernah
    terlihat."""
    T = _p(PORTAL_TEBAL)
    D = _p(PENGUMPAN_TEBAL)
    xc = x_ujung + arah_luar * (T / 2 - _p(PORTAL_MASUK))
    lb = 1.25 * lebar
    tb = 2.0 * sisi_kubus
    dind = _p(PORTAL_DINDING)
    lebar_rumah = lb + 2 * dind
    z_atas = h + tb + _p(PORTAL_ATAP)
    zl = z_lantai()
    xp = xc + arah_luar * (T / 2 + _p(0.0005) + D / 2)
    v = [kotak(f'pengumpan_{nama}', xp, cy, (zl + _p(PORTAL_PLINTH) + z_atas) / 2, D, lebar_rumah - _p(0.004),
               z_atas - zl - _p(PORTAL_PLINTH), PORTAL_RUMAH, kasar=0.4),
         kotak(f'pengumpan_dudukan_{nama}', xp, cy, zl + _p(PORTAL_PLINTH) / 2, D + _p(0.004), lebar_rumah,
               _p(PORTAL_PLINTH), PORTAL_DUDUKAN)]
    for i, s in enumerate((-1, 1)):                 # alur sambungan panel dan kisi di kedua sisi (tanpa teks)
        yo = cy + s * (lebar_rumah / 2 - _p(0.002))
        v.append(kotak(f'pengumpan_sambung{i}_{nama}', xp, yo + s * _p(0.0004), (zl + z_atas) / 2, _p(0.0012),
                       _p(0.0008), z_atas - zl - _p(0.02), GELAP_ALUR))
        for k in range(4):
            v.append(kotak(f'pengumpan_kisi{i}{k}_{nama}', xp + arah_luar * D * 0.2, yo + s * _p(0.0006),
                           h + k * _p(0.0045), 0.35 * D, _p(0.0006), _p(0.0018), PANEL))
    return v


def rentang_pengumpan(x_ujung: float, arah_luar: int) -> tuple[float, float]:
    """Rentang x tertutup portal + pengumpan (mode --terus) dari muka dalam portal ke muka luar pengumpan."""
    T, D = _p(PORTAL_TEBAL), _p(PENGUMPAN_TEBAL)
    muka = x_ujung - arah_luar * _p(PORTAL_MASUK)
    jauh = muka + arah_luar * (T + _p(0.0005) + D)
    return (min(muka, jauh), max(muka, jauh))


def detail_portal(nama, xc, arah_luar, cy, lb, tb, h, T, dind, zp) -> list[str]:
    """Detail portal (malam D5, visual saja): panel berlapis bergaris sambungan di kedua dinding luar,
    kisi ventilasi, tirai karet (strip tegak) di muka dalam bukaan, panel kontrol dengan layar gelap dan
    dua tombol, jalur kabel dari atap ke lantai, baut dudukan."""
    v = []
    zl = z_lantai()
    lebar_rumah = lb + 2 * dind
    zt = h + tb                                    # bawah atap
    tinggi = zt - zp
    for i, s in enumerate((-1, 1)):
        yo = cy + s * lebar_rumah / 2
        # dua panel berlapis (bawah, atas) sedikit menonjol, celah gelap di antaranya = garis sambungan
        for j, (za, zb) in enumerate(((zp + _p(0.004), zp + 0.55 * tinggi - _p(0.002)),
                                      (zp + 0.55 * tinggi + _p(0.002), zt - _p(0.004)))):
            v.append(kotak(f'portal_lapis{i}{j}_{nama}', xc, yo + s * _p(0.0008), (za + zb) / 2, T - _p(0.008),
                           _p(0.0016), zb - za, (0.94, 0.95, 0.96), kasar=0.45))
        v.append(kotak(f'portal_sambung{i}_{nama}', xc, yo + s * _p(0.0004), zp + 0.55 * tinggi, T - _p(0.004),
                       _p(0.0008), _p(0.0012), GELAP_ALUR))
        # kisi ventilasi: 6 bilah gelap di panel atas
        for k in range(6):
            v.append(kotak(f'portal_kisi{i}{k}_{nama}', xc, yo + s * _p(0.0018),
                           zp + 0.72 * tinggi + k * _p(0.0045), 0.5 * T, _p(0.0006), _p(0.0018), PANEL))
        # baut dudukan: dua per sisi di atas plinth
        for k, dx in enumerate((-0.35 * T, 0.35 * T)):
            v.append(_baut(f'portal_baut{i}{k}_{nama}', xc + dx, yo + s * _p(0.004), zl + _p(PORTAL_PLINTH),
                           _p(0.004)))
    # tirai karet: strip tegak di muka dalam (menghadap lengan), menggantung dari atas bukaan dan menutup
    # TIRAI_TINGGI bagian atas bukaan (poles visual4 E4: kardus visual lewat di bawahnya tanpa menembus)
    xt = xc - arah_luar * (T / 2 + _p(PORTAL_TONJOL) + _p(TIRAI_JARAK) + _p(TIRAI_TEBAL) / 2)
    n = 7
    w = lb / n
    ht = tb * TIRAI_TINGGI
    for k in range(n):
        yk = cy - lb / 2 + (k + 0.5) * w
        v.append(kotak(f'portal_tirai{k}_{nama}', xt, yk, h + tb - ht / 2 - _p(0.0005), _p(TIRAI_TEBAL),
                       w - _p(0.0012), ht, TIRAI, kasar=0.9))
    # panel kontrol di muka dalam dinding +y: kotak, layar gelap, dua tombol
    xm = xc - arah_luar * (T / 2 + _p(0.002))
    yp = cy + lb / 2 + dind / 2
    zc = h + 0.45 * tb
    v.append(kotak(f'portal_kontrol_{nama}', xm, yp, zc, _p(0.004), _p(0.022), _p(0.032), (0.80, 0.81, 0.83)))
    v.append(kotak(f'portal_layar_{nama}', xm - arah_luar * _p(0.0022), yp, zc + _p(0.006), _p(0.0006),
                   _p(0.016), _p(0.010), (0.02, 0.03, 0.05), emisi=(0.0, 0.04, 0.08), kasar=0.1))
    for k, (dy, rgb) in enumerate(((-_p(0.005), (0.1, 0.75, 0.2)), (_p(0.005), (0.85, 0.1, 0.08)))):
        v.append(silinder(f'portal_tombol{k}_{nama}', xm - arah_luar * _p(0.0025), yp + dy, zc - _p(0.008),
                          _p(0.0025), _p(0.002), rgb, pitch=math.pi / 2, kasar=0.3))
    # jalur kabel: dari atap turun di muka luar (jauh dari lengan) dinding -y ke lantai
    xk = xc + arah_luar * (T / 2 + _p(0.003))
    yk = cy - lb / 2 - dind / 2
    v.append(kotak(f'portal_kabel_{nama}', xk, yk, (zl + zt + _p(PORTAL_ATAP)) / 2, _p(0.006), _p(0.008),
                   zt + _p(PORTAL_ATAP) - zl, (0.30, 0.31, 0.33), kasar=0.6))
    return v


def rentang_portal(x_ujung: float, arah_luar: int) -> tuple[float, float]:
    """Rentang x portal termasuk tonjolan bukaan (untuk uji: objek antrean dan stasiun tidak tertutup)."""
    T = _p(PORTAL_TEBAL)
    xc = x_ujung + arah_luar * (T / 2 - _p(PORTAL_MASUK))
    # muka dalam (ke arah lengan) termasuk tirai karet (malam D5); muka luar: jalur kabel 6 mm x s
    dalam = T / 2 + _p(PORTAL_TONJOL) + _p(TIRAI_JARAK) + _p(TIRAI_TEBAL)
    luar = T / 2 + _p(0.006)
    return (xc - (luar if arah_luar < 0 else dalam), xc + (dalam if arah_luar < 0 else luar))


# --------------------------------------------------------------------------- lingkungan (V4)
def z_lantai() -> float:
    """z (meter) permukaan lantai visual = -DALAM x s."""
    return -_p(DALAM)


def visual_lantai() -> str:
    """Pengganti visual lantai world tahap 3: bidang bertekstur beton epoksi (visual5), LANTAI_SISI x s,
    diturunkan ke z_lantai() (collision lantai tetap di z = 0)."""
    L = _p(LANTAI_SISI)
    return bidang('visual', 0.0, 0.0, z_lantai(), L, L, (1, 1, 1), tekstur='lantai', kasar=0.35)


def visual_pedestal() -> list[str]:
    """Alas penyangga lengan dari lantai baru sampai bawah pelat dasar lengan (z = 0): pelat atas,
    kolom, empat sirip, pelat bawah, dan baut. Visual saja di link lantai; pelat dasar lengan
    (2.2 r_alas) duduk di atas pelat atas."""
    zl = z_lantai()
    v = []
    t_atas, t_bawah = _p(0.006), _p(0.008)
    s_atas, s_kolom, s_bawah = _p(0.150), _p(0.100), _p(0.190)
    v.append(kotak('pedestal_pelat_atas', 0.0, 0.0, -t_atas / 2, s_atas, s_atas, t_atas, WARNA_PEDESTAL,
                   kasar=0.5, logam=0.3))
    tinggi = -t_atas - (zl + t_bawah)
    v.append(kotak('pedestal_kolom', 0.0, 0.0, zl + t_bawah + tinggi / 2, s_kolom, s_kolom, tinggi, WARNA_PEDESTAL,
                   kasar=0.5, logam=0.3))
    v.append(kotak('pedestal_pelat_bawah', 0.0, 0.0, zl + t_bawah / 2, s_bawah, s_bawah, t_bawah, WARNA_PEDESTAL,
                   kasar=0.5, logam=0.3))
    # sirip penguat di bawah dan atas kolom (empat sisi)
    ts, ls, hs = _p(0.004), _p(0.040), _p(0.035)
    for i, (dx, dy, yaw) in enumerate(((1, 0, 0), (-1, 0, 0), (0, 1, math.pi / 2), (0, -1, math.pi / 2))):
        jarak = s_kolom / 2 + ls / 2
        v.append(kotak(f'pedestal_sirip{i}', dx * jarak, dy * jarak, zl + t_bawah + hs / 2, ls, ts, hs,
                       WARNA_PEDESTAL, yaw=yaw, kasar=0.5, logam=0.3))
    # malam D7: alas grout beton di bawah pelat bawah, baut jangkar (ujung ulir + mur + ring) dua per sisi
    # pelat bawah, baut pelat atas dari mesh pustaka, pelat penutup kabel di satu sisi kolom
    v.append(kotak('pedestal_grout', 0.0, 0.0, zl + _p(0.0006), s_bawah + _p(0.016), s_bawah + _p(0.016),
                   _p(0.0012), (0.70, 0.70, 0.68), kasar=0.95))
    z_atas_bawah = zl + t_bawah
    d = s_bawah / 2 - _p(0.012)
    for i, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
        for j, (x, y) in enumerate(((sx * d, sy * d * 0.45), (sx * d * 0.45, sy * d))):   # dua per sudut
            nm = f'pedestal_jangkar{i}{j}'
            v.append(silinder(f'{nm}_ring', x, y, z_atas_bawah + _p(0.0005), _p(0.0075), _p(0.001), WARNA_BAUT,
                              kasar=0.35, logam=0.7))
            v.append(mesh(f'{nm}_mur', 'k_mur', x, y, z_atas_bawah + _p(0.001), _p(0.011), _p(0.011), _p(0.005),
                          WARNA_BAUT, kasar=0.35, logam=0.7))
            v.append(silinder(f'{nm}_ulir', x, y, z_atas_bawah + _p(0.0075), _p(0.0028), _p(0.006), WARNA_BAUT,
                              kasar=0.3, logam=0.8))
        dd = s_atas / 2 - _p(0.009)
        v.append(mesh(f'pedestal_baut_atas{i}', 'k_baut', sx * dd, sy * dd, -t_atas, _p(0.009), _p(0.009),
                      -_p(0.004), WARNA_BAUT, kasar=0.3, logam=0.8))
    v.append(kotak('pedestal_tutup_kabel', -s_kolom / 2 - _p(0.001), 0.0, zl + t_bawah + tinggi * 0.35, _p(0.002),
                   _p(0.05), _p(0.07), (0.24, 0.26, 0.29), kasar=0.5, logam=0.3))
    for i, (dy, dz) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1))):
        v.append(_baut(f'pedestal_tutup_baut{i}', -s_kolom / 2 - _p(0.002), dy * _p(0.02),
                       zl + t_bawah + tinggi * 0.35 + dz * _p(0.03), _p(0.004), '-x'))
    return v


def visual_garis_bahaya() -> list[str]:
    """Persegi garis kuning-hitam di lantai mengelilingi kotak kerja dengan margin sama (geometri_sel), bertepi
    hitam tipis di kedua sisi (malam D7), ditambah sambungan muai lantai (garis gelap tiap SAMBUNGAN_JARAK).
    Sisi yang panjangnya berbeda dari panjang tekstur dibagi beberapa bidang agar garis tidak memanjang."""
    bx0, bx1, by0, by1 = sel()['bahaya']
    w = BAHAYA_LEBAR
    cx, cy = (bx0 + bx1) / 2, (by0 + by1) / 2
    L_tekstur = rasio_garis_bahaya() * w
    te = BAHAYA_TEPI
    v = []
    # (pusat sisi, panjang, yaw, dz)
    sisi = (((cx, by0), bx1 - bx0 + w, 0.0, 0), ((cx, by1), bx1 - bx0 + w, math.pi, 0),
            ((bx0, cy), by1 - by0 + w, math.pi / 2, 1), ((bx1, cy), by1 - by0 + w, -math.pi / 2, 1))
    for i, ((x, y), L, yaw, dz) in enumerate(sisi):
        n = max(1, round(L / L_tekstur))
        ux, uy = math.cos(yaw), math.sin(yaw)
        for k in range(n):
            o = (k + 0.5) * L / n - L / 2
            nama = f'bahaya{i}' if n == 1 else f'bahaya{i}_{k}'
            v.append(bidang(nama, _p(x + o * ux), _p(y + o * uy), z_lantai() + _p(0.0003 + 0.0001 * dz),
                            _p(L / n), _p(w), (1, 1, 1), yaw=yaw, tekstur='bahaya', kasar=0.6))
        # tepi: satu bidang gelap sedikit lebih lebar di bawah garis (tampak sebagai pinggiran 2 mm x s)
        v.append(bidang(f'bahaya_tepi{i}', _p(x), _p(y), z_lantai() + _p(0.0002), _p(L + 2 * te), _p(w + 2 * te),
                        (0.08, 0.08, 0.08), yaw=yaw, kasar=0.7))
    v += visual_sambungan_lantai()
    return v


SAMBUNGAN_JARAK = 0.75         # skala 1 (s = 4: 3 m), sambungan muai beton
SAMBUNGAN_LEBAR = 0.0015       # skala 1 (s = 4: 6 mm)
BAHAYA_TEPI = 0.0015


def visual_sambungan_lantai() -> list[str]:
    """Garis sambungan muai lantai (gelap) di seluruh lantai visual, di bawah garis bahaya."""
    v = []
    L = _p(LANTAI_SISI)
    n = int(LANTAI_SISI / 2 / SAMBUNGAN_JARAK)
    for k in range(-n, n + 1):
        c = _p(k * SAMBUNGAN_JARAK + SAMBUNGAN_JARAK / 2)
        if abs(c) >= L / 2:
            continue
        for i, yaw in enumerate((0.0, math.pi / 2)):
            x, y = (0.0, c) if i == 0 else (c, 0.0)
            v.append(bidang(f'sambungan{i}_{k + n}', x, y, z_lantai() + _p(0.0001), L, _p(SAMBUNGAN_LEBAR),
                            (0.30, 0.30, 0.31), yaw=yaw, kasar=0.95))
    return v


def rasio_garis_bahaya() -> float:
    """Panjang / lebar satu bidang garis bahaya (= jumlah pasang garis di tekstur): sisi persegi konveyor."""
    return (2 * BAHAYA_SETENGAH + BAHAYA_LEBAR) / BAHAYA_LEBAR


def kunci_jaring(lebar: float, tinggi: float) -> str:
    """Nama tekstur jaring untuk panel lebar x tinggi (skala 1): jumlah sel = ukuran / JARING_JARAK."""
    return f'jaring_{max(1, round(lebar / JARING_JARAK))}x{max(1, round(tinggi / JARING_JARAK))}'


def _jaring(nama, x, y, z, lebar, tinggi, yaw) -> str:
    """Panel jaring tegak (skala 1 -> meter), bidang dua sisi beralpha; u gambar = sepanjang ruas."""
    return bidang(nama, _p(x), _p(y), _p(z), _p(lebar), _p(tinggi), WARNA_JARING, normal=(0, 1, 0), yaw=yaw,
                  tekstur=kunci_jaring(lebar, tinggi), kasar=0.6, logam=0.0, dua_sisi=True)


def _kuning(nama, x, y, z, sx, sy, sz, yaw=0.0) -> str:
    return kotak(nama, _p(x), _p(y), _p(z), _p(sx), _p(sy), _p(sz), KUNING_PAGAR, yaw=yaw, kasar=0.45, logam=0.2)


def bay_pagar() -> dict[str, list[tuple]]:
    """Ruas pagar per sisi: (awal, akhir, jenis) di sepanjang sisi (skala 1). jenis: jaring, bukaan, pintu.
    Sisi kiri/kanan berjalan di y dari depan ke belakang; sisi belakang di x dari kiri ke kanan."""
    g = sel()
    b = BUKAAN_LEBAR / 2
    yb, ya = SABUK_Y
    samping = [(g['y_depan'], yb - b, 'jaring'), (yb - b, yb + b, 'bukaan'), (yb + b, ya - b, 'jaring'),
               (ya - b, ya + b, 'bukaan')]
    xk, xn = g['x_kiri'], g['x_kanan']
    n = n_panel_belakang(g)
    belakang = [(xk + k * (xn - xk) / n, xk + (k + 1) * (xn - xk) / n, 'jaring') for k in range(n)]
    return {'kiri': samping + [(ya + b, g['y_belakang'], 'pintu')],
            'kanan': samping + [(ya + b, g['y_belakang'], 'jaring')],
            'belakang': belakang}


def n_panel_belakang(g: dict) -> int:
    return max(2, int(round((g['x_kanan'] - g['x_kiri']) / PAGAR_PANEL)))


def lampu_kerja_u(g: dict | None = None) -> tuple[float, float]:
    """x tiang kedua dari kiri dan dari kanan di pagar belakang (rumah lampu kerja)."""
    g = g or sel()
    n = n_panel_belakang(g)
    w = (g['x_kanan'] - g['x_kiri']) / n
    return (g['x_kiri'] + w, g['x_kanan'] - w)


def _titik(sisi: str, u: float) -> tuple[float, float, float]:
    """(x, y, yaw) titik pada sisi pagar di koordinat sepanjang sisi u (skala 1)."""
    g = sel()
    if sisi == 'belakang':
        return u, g['y_belakang'], 0.0
    return (g['x_kiri'] if sisi == 'kiri' else g['x_kanan']), u, math.pi / 2


def visual_pagar() -> list[str]:
    """Pagar tiga sisi (belakang, kiri, kanan; depan terbuka): tiang + kaki pelat kuning, rel atas,
    rel tengah setinggi palang bukaan, panel jaring terang beralpha, bukaan persegi untuk dua sabuk di
    tiap sisi samping (dengan palang atas), satu pintu (sisi kiri) dengan gagang dan sakelar pengaman,
    dan tombol E-stop merah di tiang depan sisi kanan. Semua visual, ukuran skala 1 x s."""
    zl = -DALAM                                   # skala 1
    H = PAGAR_TINGGI
    zt = zl + H                                   # atas pagar
    zm = BUKAAN_ATAS                              # rel tengah / palang bukaan (di atas z = 0)
    tt, tr = 0.012, 0.008                         # tiang, rel
    v = []
    tiang = set()
    for sisi, bays in bay_pagar().items():
        for k, (u0, u1, jenis) in enumerate(bays):
            for u in (u0, u1):
                x, y, _ = _titik(sisi, u)
                kunci = (round(x, 6), round(y, 6))
                if kunci not in tiang:
                    tiang.add(kunci)
                    n = len(tiang)
                    v.append(_kuning(f'pagar_tiang{n}', x, y, zl + H / 2, tt, tt, H))
                    v.append(_kuning(f'pagar_kaki{n}', x, y, zl + 0.0015, 0.032, 0.032, 0.003))
                    for j, (dx, dy) in enumerate(((0.011, 0.011), (-0.011, -0.011), (0.011, -0.011),
                                                  (-0.011, 0.011))):
                        v.append(_baut(f'pagar_baut{n}{j}', _p(x + dx), _p(y + dy), _p(zl + 0.003), _p(0.006)))
            um = (u0 + u1) / 2
            x, y, yaw = _titik(sisi, um)
            L = u1 - u0
            nm = f'pagar_{sisi}{k}'
            v.append(_kuning(f'{nm}_rel_atas', x, y, zt - tr / 2, L, tr, tr, yaw))
            lebar_panel = L - tt
            if jenis == 'pintu':
                v += _pintu(nm, sisi, u0, u1, zl, zt, tt, tr)
                continue
            v.append(_kuning(f'{nm}_rel_tengah', x, y, zm, L, tr, tr, yaw))
            if jenis == 'jaring':                  # rel bawah (malam D6): bingkai panel bawah
                v.append(_kuning(f'{nm}_rel_bawah', x, y, zl + 0.02 + tr / 2, L, tr * 0.8, tr, yaw))
            v.append(_jaring(f'{nm}_jaring_atas', x, y, (zm + tr / 2 + zt - tr) / 2, lebar_panel,
                             zt - tr - zm - tr / 2, yaw))
            if jenis == 'jaring':
                v.append(_jaring(f'{nm}_jaring_bawah', x, y, (zl + 0.02 + zm - tr / 2) / 2, lebar_panel,
                                 zm - tr / 2 - zl - 0.02, yaw))
            else:                                  # bukaan: rel tengah = palang atas bukaan, bawah kosong
                v.append(_kuning(f'{nm}_palang_bukaan', x, y, zm - tr, L, tr * 0.8, tr, yaw))
    v += _estop()
    v += _lampu_menara()
    v += _papan_peringatan()
    return v


def _papan_peringatan() -> list[str]:
    """Papan peringatan piktogram (malam D6, tanpa teks): pelat kuning + segitiga dan tanda seru hitam
    (mesh k_segitiga), di rel atas jaring. Belakang: dua papan menghadap ke dalam sel (-y);
    kanan: satu papan menghadap ke luar (+x), terlihat dari kamera depan_miring."""
    v = []
    z = PAGAR_TINGGI - DALAM - 0.11
    g = sel()
    n = n_panel_belakang(g)
    w = (g['x_kanan'] - g['x_kiri']) / n
    ya_b = SABUK_Y[1] + BUKAAN_LEBAR / 2
    tempat = [('belakang', g['x_kiri'] + 1.5 * w, -math.pi / 2), ('belakang', g['x_kanan'] - 1.5 * w, -math.pi / 2),
              ('kanan', (ya_b + g['y_belakang']) / 2, 0.0)]
    for i, (sisi, u, yaw_muka) in enumerate(tempat):
        x, y, _ = _titik(sisi, u)
        n = (0.0, -1.0) if sisi == 'belakang' else (1.0, 0.0)          # arah muka papan
        d = 0.006
        xp, yp = x + n[0] * d, y + n[1] * d
        yaw = 0.0 if sisi == 'belakang' else math.pi / 2
        v.append(kotak(f'papan{i}', _p(xp), _p(yp), _p(z), _p(0.05 if sisi == 'belakang' else 0.002),
                       _p(0.002 if sisi == 'belakang' else 0.05), _p(0.05), KUNING_PAGAR, kasar=0.4))
        # k_segitiga di bidang xy (puncak +y, tebal +z) -> roll +pi/2: puncak ke +z, tebal ke -y (muka -y)
        k = 0.017
        xs, ys = xp + n[0] * 0.001, yp + n[1] * 0.001
        v.append(mesh(f'papan{i}_piktogram', 'k_segitiga', _p(xs), _p(ys), _p(z - 0.003), _p(k), _p(k),
                      _p(0.0008), (0.05, 0.05, 0.05), math.pi / 2, 0.0, yaw, kasar=0.6))
    return v


MENARA_WARNA = ((0.10, 0.85, 0.20), (0.95, 0.70, 0.05), (0.90, 0.08, 0.06))   # hijau, kuning, merah
MENARA_REDUP = 0.55


def nama_menara(sisi: str, i: int) -> str:
    """Nama visual tabung lampu tumpuk: sisi kiri/kanan, i = 0 hijau, 1 kuning, 2 merah."""
    return f'menara_{sisi}_{i}'


def _lampu_menara() -> list[str]:
    """Dua lampu tumpuk merah-kuning-hijau di puncak tiang depan kiri dan kanan (poles visual4 E1: kiri =
    cermin kanan): dudukan gelap, tiga tabung warna, tutup abu. Statis (hijau menyala) kecuali mode --terus
    (plugin G2 mengubah material saat runtime, poles visual4 E2)."""
    g = sel()
    z = -DALAM + PAGAR_TINGGI
    r, t = 0.009, 0.014
    v = []
    for sisi, x in (('kanan', g['x_kanan']), ('kiri', g['x_kiri'])):
        y = g['y_depan']
        v += [silinder(f'menara_{sisi}_dudukan', _p(x), _p(y), _p(z + 0.004), _p(0.008), _p(0.008), PANEL,
                       kasar=0.5),
              silinder(f'menara_{sisi}_tiang', _p(x), _p(y), _p(z + 0.014), _p(0.003), _p(0.012), ALUMINIUM,
                       kasar=0.3, logam=0.6)]
        zc = z + 0.020
        for i, rgb in enumerate(MENARA_WARNA):
            nyala = i == 0
            warna = rgb if nyala else tuple(MENARA_REDUP * c for c in rgb)
            v.append(silinder(nama_menara(sisi, i), _p(x), _p(y), _p(zc + (i + 0.5) * t), _p(r), _p(t * 0.96),
                              warna, emisi=tuple(0.9 * c for c in rgb) if nyala else None, kasar=0.25))
        v.append(silinder(f'menara_{sisi}_tutup', _p(x), _p(y), _p(zc + 3 * t + 0.002), _p(r), _p(0.004),
                          (0.55, 0.56, 0.58), kasar=0.4))
    return v


def _pintu(nm, sisi, u0, u1, zl, zt, tt, tr) -> list[str]:
    """Pintu kecil di satu ruas: bingkai kuning sendiri, jaring, engsel, gagang, sakelar pengaman."""
    v = []
    g = 0.006                                     # celah bingkai pintu ke tiang
    a0, a1 = u0 + tt / 2 + g, u1 - tt / 2 - g
    z0, z1 = zl + 0.012, zt - tr - g
    um = (a0 + a1) / 2
    x, y, yaw = _titik(sisi, um)
    tb = 0.008
    v.append(_kuning(f'{nm}_pintu_atas', x, y, z1 - tb / 2, a1 - a0, tb, tb, yaw))
    v.append(_kuning(f'{nm}_pintu_bawah', x, y, z0 + tb / 2, a1 - a0, tb, tb, yaw))
    v.append(_kuning(f'{nm}_pintu_tengah', x, y, (z0 + z1) / 2, a1 - a0, tb * 0.8, tb, yaw))
    for i, u in enumerate((a0 + tb / 2, a1 - tb / 2)):
        xs, ys, _ = _titik(sisi, u)
        v.append(_kuning(f'{nm}_pintu_sisi{i}', xs, ys, (z0 + z1) / 2, tb, tb, z1 - z0, yaw))
    zc = (z0 + z1) / 2
    for i, (za, zb) in enumerate(((z0 + tb, zc - tb * 0.4), (zc + tb * 0.4, z1 - tb))):
        v.append(_jaring(f'{nm}_pintu_jaring{i}', x, y, (za + zb) / 2, a1 - a0 - 2 * tb, zb - za, yaw))
    # engsel (dua silinder kecil) di sisi u1, gagang tegak di sisi u0 (menghadap ke luar sel)
    luar = -1 if sisi == 'kiri' else 1
    yaw_sisi = 0.0 if sisi == 'belakang' else math.pi / 2
    for i, ze in enumerate((z0 + 0.04, (z0 + z1) / 2, z1 - 0.07)):       # engsel mesh k_engsel (malam D6)
        xe, ye, _ = _titik(sisi, a1 + g / 2)
        v.append(mesh(f'{nm}_engsel{i}', 'k_engsel', _p(xe + luar * 0.004), _p(ye), _p(ze), _p(0.02), _p(0.02),
                      _p(0.03), PORTAL_BINGKAI, 0.0, 0.0, yaw_sisi, kasar=0.3, logam=0.8))
    xg, yg, _ = _titik(sisi, a0 + 0.03)
    v.append(silinder(f'{nm}_gagang', _p(xg + luar * 0.012), _p(yg), _p(zc), _p(0.003), _p(0.06),
                      PORTAL_BINGKAI, kasar=0.3, logam=0.8))
    for i, dz in enumerate((-0.024, 0.024)):                             # dudukan gagang
        v.append(kotak(f'{nm}_gagang_dudukan{i}', _p(xg + luar * 0.006), _p(yg), _p(zc + dz), _p(0.012),
                       _p(0.005), _p(0.005), PORTAL_BINGKAI, kasar=0.3, logam=0.8))
    xl, yl, _ = _titik(sisi, a0 + 0.006)                                 # lidah sakelar di bingkai pintu
    v.append(kotak(f'{nm}_lidah', _p(xl + luar * 0.010), _p(yl), _p(zc + 0.03), _p(0.008), _p(0.006),
                   _p(0.012), (0.70, 0.71, 0.73), kasar=0.3, logam=0.7))
    # sakelar pengaman pintu di tiang u0: kotak hitam + kepala kuning
    xs, ys, _ = _titik(sisi, u0)
    v.append(kotak(f'{nm}_sakelar', _p(xs + luar * 0.012), _p(ys), _p(zc + 0.03), _p(0.012), _p(0.018), _p(0.03),
                   PANEL, kasar=0.5))
    v.append(kotak(f'{nm}_sakelar_kepala', _p(xs + luar * 0.012), _p(ys), _p(zc + 0.05), _p(0.012), _p(0.018),
                   _p(0.01), KUNING_PAGAR, kasar=0.4))
    return v


def kunci_jaring_dipakai() -> set[str]:
    """Nama tekstur jaring yang dipakai visual_pagar (untuk tekstur.semua_tekstur)."""
    import re
    out = set()
    for sk in SKENARIO_SEL:
        with atur_sel(sk):
            out |= set(re.findall(r'(jaring_\d+x\d+)\.png', ''.join(visual_pagar())))
    return out


def _estop() -> list[str]:
    """Tombol E-stop: kotak kuning di tiang depan sisi kanan, jamur merah menghadap ke depan (-y)."""
    x, y = sel()['x_kanan'], sel()['y_depan']
    z = -DALAM + 0.27
    return [kotak('estop_kotak', _p(x), _p(y - 0.012), _p(z), _p(0.022), _p(0.014), _p(0.022), KUNING_PAGAR,
                  kasar=0.45),
            silinder('estop_jamur', _p(x), _p(y - 0.022), _p(z), _p(0.008), _p(0.006), MERAH_ESTOP,
                     roll=math.pi / 2, emisi=(0.25, 0.0, 0.0), kasar=0.3),
            silinder('estop_leher', _p(x), _p(y - 0.0175), _p(z), _p(0.005), _p(0.004), PANEL, roll=math.pi / 2,
                     kasar=0.5),
            # malam D6: pelat dasar abu di tiang, kerah kuning di sekeliling jamur, kabel turun
            kotak('estop_pelat', _p(x), _p(y - 0.0045), _p(z), _p(0.03), _p(0.002), _p(0.04), (0.55, 0.56, 0.58),
                  kasar=0.5),
            silinder('estop_kerah', _p(x), _p(y - 0.0195), _p(z), _p(0.0105), _p(0.003), KUNING_PAGAR,
                     roll=math.pi / 2, kasar=0.4),
            kotak('estop_kabel', _p(x), _p(y - 0.010), _p((-DALAM + z - 0.011) / 2), _p(0.004), _p(0.004),
                  _p(z - 0.011 + DALAM), PANEL, kasar=0.6)]


def visual_sel(skenario: str = 'konveyor') -> str:
    """Semua visual tambahan untuk link `lantai`: garis bahaya, pagar, lampu kerja, pedestal lengan.
    Garis bahaya dan pagar mengikuti kotak kerja skenario (konveyor atau meja; geometri_sel)."""
    with atur_sel(skenario):
        return ''.join(visual_garis_bahaya() + visual_pagar() + visual_lampu_kerja() + visual_pedestal())


# Cahaya pabrik (A6). Hanya matahari yang memberi bayangan (satu peta bayangan: murah); cahaya isi dan
# ambient diturunkan agar bayangan lebih jelas, ditambah dua lampu sorot kerja (tanpa bayangan) dari
# rumah lampu di tiang pagar belakang, warna sedikit hangat (lampu LED pabrik 4000 K).
AMBIENT_SCENE = 0.30          # sebelumnya 0.45
MATAHARI_DIFUS = 0.95         # sebelumnya 0.8 (world tahap 3; diganti hanya di world sel)
MATAHARI_ARAH = (-0.45, 0.30, -0.84)   # sebelumnya (-0.5, 0.1, -0.9): bayangan jatuh ke depan-kanan
# visual6 M1: SEMUA lampu harus terarah (directional). Lampu titik/sorot tanpa bayangan dihitung Ogre lewat jalur
# Forward+ (daftar lampu per petak layar, tiga salinan penyangga yang diputar per frame). Pada driver Mesa d3d12
# (WSLg), setelah jendela terbuka beberapa menit, salah satu salinan sesaat terbaca kosong: seluruh lampu titik dan
# sorot hilang tepat satu frame (kedip). Lampu terarah dikirim lewat jalur lain dan tidak terdampak. Kuatnya
# dicocokkan (NNLS) dengan gambar sebelum visual6 pada kamera `pabrik`.
ISI_DIFUS = 0.34              # lampu isi terarah dari depan (sebelum visual6: 0.20)
PENGISI_DIFUS = 0.20          # lampu pengisi terarah dari kanan (sebelum visual6: lampu titik 0.22)
PENGISI_ARAH = (-0.80, 0.25, -0.50)
KERJA_DIFUS = 0.075           # tiap lampu kerja (sebelum visual6: lampu sorot 0.55 berjangkauan 2.5 x s)
LAMPU_KERJA_TINGGI = 0.05     # di atas puncak pagar (skala 1)
WARNA_LAMPU = (1.0, 0.96, 0.88)


def lampu(skenario: str = 'konveyor') -> str:
    """Lampu tambahan (tanpa bayangan); matahari world tahap 3 tetap satu-satunya pemberi bayangan."""
    with atur_sel(skenario):
        return _lampu()


def _lampu() -> str:
    out = (f'<light type="directional" name="lampu_isi_depan"><visualize>false</visualize><cast_shadows>false</cast_shadows>'
           f'<pose>0 0 {_p(2.0)} 0 0 0</pose><diffuse>{ISI_DIFUS} {ISI_DIFUS} {ISI_DIFUS * 1.05:.3g} 1</diffuse>'
           f'<specular>0.05 0.05 0.05 1</specular><direction>0.3 0.6 -0.75</direction></light>')
    z = _p(-DALAM + PAGAR_TINGGI + LAMPU_KERJA_TINGGI)
    for i, u in enumerate(lampu_kerja_u()):
        c = ' '.join(f'{KERJA_DIFUS * w:.3g}' for w in WARNA_LAMPU)
        out += (f'<light type="directional" name="lampu_kerja_{i}"><visualize>false</visualize>'
                f'<cast_shadows>false</cast_shadows>'
                f'<pose>{_p(u)} {_p(sel()["y_belakang"] - 0.03)} {z} 0 0 0</pose><diffuse>{c} 1</diffuse>'
                f'<specular>0.03 0.03 0.03 1</specular><direction>{-u * 0.6:.3g} -0.75 -0.65</direction></light>')
    return out


def visual_lampu_kerja() -> list[str]:
    """Rumah lampu kerja di puncak tiang pagar belakang: lengan pendek + kotak lampu dengan muka bercahaya."""
    out = []
    z0 = -DALAM + PAGAR_TINGGI
    for i, u in enumerate(lampu_kerja_u()):
        x, y = u, sel()['y_belakang']
        out.append(kotak(f'lampu_kerja_{i}_tiang', _p(x), _p(y), _p(z0 + 0.5 * LAMPU_KERJA_TINGGI), _p(0.006),
                         _p(0.006), _p(LAMPU_KERJA_TINGGI), PORTAL_DUDUKAN, kasar=0.6))
        out.append(kotak(f'lampu_kerja_{i}_rumah', _p(x), _p(y - 0.01), _p(z0 + LAMPU_KERJA_TINGGI), _p(0.06),
                         _p(0.025), _p(0.016), PORTAL_DUDUKAN, kasar=0.5, logam=0.3))
        out.append(kotak(f'lampu_kerja_{i}_muka', _p(x), _p(y - 0.0228), _p(z0 + LAMPU_KERJA_TINGGI), _p(0.052),
                         _p(0.0008), _p(0.011), WARNA_LAMPU, emisi=WARNA_LAMPU, kasar=0.3))
    return out


# --------------------------------------------------------------------------- RViz (V5)
def rviz_berskala(berkas: str) -> str:
    """Salinan berkas .rviz (ukuran skala 1) dengan grid, skala TF, dan kamera orbit dikali s."""
    import os
    import tempfile

    import yaml
    d = yaml.safe_load(open(berkas))
    s = SK.S
    for disp in d['Visualization Manager']['Displays']:
        if disp.get('Class') == 'rviz_default_plugins/Grid':
            disp['Cell Size'] = disp['Cell Size'] * s
        if disp.get('Class') == 'rviz_default_plugins/TF':
            disp['Marker Scale'] = disp.get('Marker Scale', 1.0) * s
    v = d['Visualization Manager']['Views']['Current']
    v['Distance'] = v['Distance'] * s
    v['Focal Point'] = {k: x * s for k, x in v['Focal Point'].items()}
    f = os.path.join(tempfile.mkdtemp(prefix='lengan_rviz_'), os.path.basename(berkas))
    yaml.safe_dump(d, open(f, 'w'), sort_keys=False)
    return f
