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
KARDUS = (0.60, 0.43, 0.25)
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
PORTAL_MASUK = 0.004           # ujung sabuk masuk sejauh ini ke dalam rumah portal (objek antrean terjauh
                               # berjarak 0.01 dari ujung luar sabuk; sisa celah 3 mm setelah tonjolan bukaan)
PORTAL_TONJOL = 0.003          # bukaan gelap menonjol dari kedua muka rumah
PORTAL_PLINTH = 0.008          # plinth gelap portal di lantai visual (A2)
# sel kerja: garis bahaya (bujur sangkar), pagar di belakang (+y) dan dua sisi pendek
BAHAYA_SETENGAH = 0.42
BAHAYA_LEBAR = 0.02
PAGAR_Y = 0.46                 # sisi belakang
PAGAR_X = 0.625                # ujung kiri/kanan pagar belakang = letak pagar samping
PAGAR_Y_SAMPING = 0.21         # pagar samping dari y ini sampai PAGAR_Y (tepi sabuk atas y = 0.183)
PAGAR_PANEL = 0.25             # lebar satu panel jaring
PAGAR_TINGGI = 0.45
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


def material(rgb, tekstur: str | None = None, emisi=None, kasar: float = 0.7, logam: float = 0.0,
             dua_sisi: bool = False) -> str:
    s = f'{rgb[0]:.4g} {rgb[1]:.4g} {rgb[2]:.4g} 1'
    e = '' if emisi is None else f'<emissive>{emisi[0]:.4g} {emisi[1]:.4g} {emisi[2]:.4g} 1</emissive>'
    d = '<double_sided>true</double_sided>' if dua_sisi else ''
    pbr = ''
    if tekstur:
        pbr = (f'<pbr><metal><albedo_map>{TX.path(tekstur)}</albedo_map><metalness>{logam}</metalness>'
               f'<roughness>{kasar}</roughness></metal></pbr>')
    return f'<material><ambient>{s}</ambient><diffuse>{s}</diffuse>{e}{d}{pbr}</material>'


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


# --------------------------------------------------------------------------- kubus kardus (V2)
def visual_kardus(a: float) -> str:
    """Kotak kardus cokelat sisi a + strip lakban melingkar (atas dan dua sisi). Pusat di origin link."""
    e = a * 0.004                                   # lakban sedikit di luar badan, tanpa berkedip
    return (kotak('visual', 0.0, 0.0, 0.0, a, a, a, KARDUS, kasar=0.95)
            + kotak('lakban', 0.0, 0.0, 0.0, a + 2 * e, 0.24 * a, a + 2 * e, LAKBAN, kasar=0.5))


# --------------------------------------------------------------------------- konveyor (V3)
def jumlah_pasang_kaki(panjang: float) -> int:
    """2-3 pasang kaki per sabuk, jarak mengikuti panjang (skala 1: 0.7 -> 3 pasang)."""
    return max(2, min(3, round(panjang / _p(0.30)) + 1))


def visual_sabuk(nama: str, cx: float, cy: float, panjang: float, lebar: float, h: float) -> list[str]:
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
    v.append(kotak(f'sabuk_{nama}', cx, cy, z_sabuk_atas - t_sabuk / 2, panjang - 2 * r_rol, lebar_sabuk, t_sabuk,
                   (1, 1, 1), tekstur='sabuk', kasar=0.85))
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
    return v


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
    return v


def rentang_portal(x_ujung: float, arah_luar: int) -> tuple[float, float]:
    """Rentang x portal termasuk tonjolan bukaan (untuk uji: objek antrean dan stasiun tidak tertutup)."""
    T = _p(PORTAL_TEBAL)
    xc = x_ujung + arah_luar * (T / 2 - _p(PORTAL_MASUK))
    return (xc - T / 2 - _p(PORTAL_TONJOL), xc + T / 2 + _p(PORTAL_TONJOL))


# --------------------------------------------------------------------------- lingkungan (V4)
def z_lantai() -> float:
    """z (meter) permukaan lantai visual = -DALAM x s."""
    return -_p(DALAM)


def visual_lantai() -> str:
    """Pengganti visual lantai world tahap 3: bidang bertekstur beton + grid, LANTAI_SISI x s,
    diturunkan ke z_lantai() (collision lantai tetap di z = 0)."""
    L = _p(LANTAI_SISI)
    return bidang('visual', 0.0, 0.0, z_lantai(), L, L, (1, 1, 1), tekstur='lantai', kasar=0.9)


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
    # baut: empat di pelat bawah, empat di pelat atas
    rb, hb = _p(0.0055), _p(0.005)
    for i, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
        d = s_bawah / 2 - _p(0.014)
        v.append(silinder(f'pedestal_baut_bawah{i}', sx * d, sy * d, zl + t_bawah + hb / 2, rb, hb, WARNA_BAUT,
                          kasar=0.3, logam=0.8))
        d = s_atas / 2 - _p(0.009)
        v.append(silinder(f'pedestal_baut_atas{i}', sx * d, sy * d, -t_atas - hb / 2, rb * 0.8, hb, WARNA_BAUT,
                          kasar=0.3, logam=0.8))
    return v


def visual_garis_bahaya() -> list[str]:
    """Bujur sangkar garis kuning-hitam di lantai di sekeliling sel (empat bidang tipis)."""
    hb, wb = _p(BAHAYA_SETENGAH), _p(BAHAYA_LEBAR)
    L = 2 * hb + wb
    v = []
    for i, (x, y, yaw, dz) in enumerate(((0, -hb, 0, 0), (0, hb, math.pi, 0),
                                         (-hb, 0, math.pi / 2, 1), (hb, 0, -math.pi / 2, 1))):
        v.append(bidang(f'bahaya{i}', x, y, z_lantai() + _p(0.0003 + 0.0001 * dz), L, wb, (1, 1, 1), yaw=yaw,
                        tekstur='bahaya', kasar=0.6))
    return v


def rasio_garis_bahaya() -> float:
    """Panjang / lebar satu sisi garis bahaya (= jumlah pasang garis di tekstur, agar garis tidak memanjang)."""
    return (2 * BAHAYA_SETENGAH + BAHAYA_LEBAR) / BAHAYA_LEBAR


def _ruas_pagar(nama: str, a: tuple, b: tuple, n_panel: int, tiang_awal: bool, tiang_akhir: bool) -> list[str]:
    """Pagar lurus dari a ke b (xy, skala 1): tiang + kaki pelat kuning, rel atas/tengah kuning,
    panel jaring (bidang beralpha). Ukuran skala 1, dikali s di sini."""
    ax, ay, bx, by = (_p(c) for c in (*a, *b))
    L = math.hypot(bx - ax, by - ay)
    ux, uy = (bx - ax) / L, (by - ay) / L
    yaw = math.atan2(uy, ux)
    H = _p(PAGAR_TINGGI)
    t_tiang, t_rel = _p(0.012), _p(0.008)
    zl = z_lantai()
    v = []
    for k in range(n_panel + 1):
        if (k == 0 and not tiang_awal) or (k == n_panel and not tiang_akhir):
            continue
        f = k / n_panel
        x, y = ax + f * (bx - ax), ay + f * (by - ay)
        v.append(kotak(f'{nama}_tiang{k}', x, y, zl + H / 2, t_tiang, t_tiang, H, KUNING_PAGAR, yaw=yaw, kasar=0.5))
        v.append(kotak(f'{nama}_kaki{k}', x, y, zl + _p(0.0015), _p(0.032), _p(0.032), _p(0.003), KUNING_PAGAR,
                       yaw=yaw, kasar=0.5))
    xm, ym = (ax + bx) / 2, (ay + by) / 2
    v.append(kotak(f'{nama}_rel_atas', xm, ym, zl + H - t_rel / 2, L, t_rel, t_rel, KUNING_PAGAR, yaw=yaw, kasar=0.5))
    v.append(kotak(f'{nama}_rel_tengah', xm, ym, zl + 0.5 * H, L, t_rel * 0.8, t_rel, KUNING_PAGAR, yaw=yaw, kasar=0.5))
    z0, z1 = zl + _p(0.02), zl + H - t_rel
    for k in range(n_panel):
        f = (k + 0.5) / n_panel
        x, y = ax + f * (bx - ax), ay + f * (by - ay)
        # bidang tegak: normal (0,1,0) pada yaw 0 -> sejajar ruas; sumbu u gambar = sepanjang ruas
        v.append(bidang(f'{nama}_jaring{k}', x, y, (z0 + z1) / 2, L / n_panel - t_tiang, z1 - z0, (1, 1, 1),
                        normal=(0, 1, 0), yaw=yaw, tekstur='jaring', kasar=0.6, dua_sisi=True))
    return v


def visual_pagar() -> list[str]:
    """Pagar di belakang sel (y = +PAGAR_Y) dan dua sisi pendek yang tidak menutupi sabuk."""
    n = round(2 * PAGAR_X / PAGAR_PANEL)
    v = _ruas_pagar('pagar_belakang', (-PAGAR_X, PAGAR_Y), (PAGAR_X, PAGAR_Y), n, True, True)
    m = max(1, round((PAGAR_Y - PAGAR_Y_SAMPING) / PAGAR_PANEL))
    v += _ruas_pagar('pagar_kiri', (-PAGAR_X, PAGAR_Y_SAMPING), (-PAGAR_X, PAGAR_Y), m, True, False)
    v += _ruas_pagar('pagar_kanan', (PAGAR_X, PAGAR_Y_SAMPING), (PAGAR_X, PAGAR_Y), m, True, False)
    return v


def visual_sel() -> str:
    """Semua visual tambahan untuk link `lantai`: garis bahaya, pagar, pedestal lengan."""
    return ''.join(visual_garis_bahaya() + visual_pagar() + visual_pedestal())


def lampu() -> str:
    """Lampu tambahan (tanpa bayangan); matahari world tahap 3 tetap satu-satunya pemberi bayangan."""
    return (f'<light type="directional" name="lampu_isi_depan"><cast_shadows>false</cast_shadows>'
            f'<pose>0 0 {_p(2.0)} 0 0 0</pose><diffuse>0.28 0.28 0.30 1</diffuse>'
            f'<specular>0.05 0.05 0.05 1</specular><direction>0.3 0.6 -0.75</direction></light>')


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
