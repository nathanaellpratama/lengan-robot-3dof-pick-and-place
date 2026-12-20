"""Tahap 7D: dua konveyor masuk (kiri) dan dua konveyor keluar (kanan), misi bergantian.

Tata letak (ukuran skala 1 dikali s; s = 4: sabuk 2.8 x 0.36 m, tinggi 0.10 m, stasiun rho 0.96 m):
    masuk_atas  stasiun azimut 145 deg     keluar_atas  stasiun azimut  35 deg
    masuk_bawah stasiun azimut 215 deg     keluar_bawah stasiun azimut 325 deg
Sabuk sejajar sumbu x; aliran +x (kiri -> kanan). Sabuk adalah benda statis dengan collision
(permukaan atas z = H_SABUK); objek bergerak dengan perintah kecepatan terjadwal dari plugin G2
(jadwal tetap dalam langkah simulasi, sama untuk semua kontroler), tidak ada sistem penglihatan.

Siklus c (c = 0..N-1): masuk_atas -> keluar_bawah bila c genap, masuk_bawah -> keluar_atas bila ganjil.
Konveyor masuk berhenti dengan objek terdepan di stasiun; setelah objek diangkat (ujung kembali
di atas stasiun), konveyor maju satu jarak antar-objek. Konveyor keluar maju satu jarak setelah
lengan naik dari objek yang baru diletakkan.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from lengan_eksperimen import skenario as S
from lengan_kinematika import kinematika as K
from lengan_kinematika import skala as SK
from lengan_kinematika import trajektori as T
from lengan_kinematika import validasi as V
from lengan_pnp import gripper as GR
from lengan_pnp import misi as MI
from lengan_pnp import tampilan as TP
from lengan_pnp import tata_letak as TL
from lengan_pnp import uji_7a as U7

_p = SK.panjang
H_SABUK = _p(0.025)                     # permukaan atas sabuk (s = 4: 0.10 m)
RHO = _p(0.24)                          # radius stasiun (s = 4: 0.96 m; kemiringan gripper ~0)
PANJANG = _p(0.70)                      # 2.8 m
LEBAR = _p(0.09)                        # 0.36 m
LEWAT = _p(0.05)                        # ujung sabuk melewati stasiun (ke arah lengan)
JARAK_OBJEK = _p(0.125)                 # jarak antar-objek di sabuk (s = 4: 0.5 m)
V_SABUK = 0.125 * SK.S ** 0.5           # m/s (Froude; s = 4: 0.25 m/s)
T_SABUK = JARAK_OBJEK / V_SABUK         # s, lama satu langkah sabuk
T_SABUK_AWAL = 0.5                      # s, konveyor masuk maju satu langkah di awal run
TINGGI_ATAS = S.TINGGI_ATAS             # via point di atas stasiun (sama dengan tahap 4-6)
Z_ALAT = H_SABUK + MI.A / 2 + MI.TINGGI_CENGKERAM   # z tool0 di ambil/letak
CELAH_RINTANGAN = _p(2e-3)              # celah minimum lengan/gripper/objek dibawa ke sabuk
PANJANG_DALAM_PORTAL = _p(0.095)        # --terus (E4): perpanjangan sabuk ke dalam rumah portal (s = 4: 0.38 m)
STASIUN = {'masuk_atas': 145.0, 'masuk_bawah': 215.0, 'keluar_atas': 35.0, 'keluar_bawah': 325.0}
WARNA_SABUK = (0.18, 0.18, 0.20)
KAMERA = 'depan_miring'                  # kamera GUI/foto konveyor (tata_letak.POSE_KAMERA; sebelum
                                         # cabang visual: '0.05,-0.80,0.62,0.0,0.02,0.0')
WARNA_RANGKA = (0.55, 0.57, 0.60)


@dataclass
class Sabuk:
    nama: str
    pusat: tuple                        # (x, y) pusat sabuk
    stasiun: tuple                      # (x, y) stasiun

    def kotak(self):
        """(pusat 3D, ukuran) kotak padat sabuk dari lantai sampai permukaan."""
        return (np.array([self.pusat[0], self.pusat[1], H_SABUK / 2]), np.array([PANJANG, LEBAR, H_SABUK]))

    def kotak_terus(self):
        """Kotak sabuk mode --terus (poles visual4 E4): kotak collision yang SAMA, diperpanjang
        PANJANG_DALAM_PORTAL ke arah ujung luar sampai di dalam rumah portal. Satu benda collision, jadi
        sambungan rata tanpa celah, permukaan dan gesekan sama; kubus dibawa perintah `gerak` yang sama."""
        c, u = self.kotak()
        arah = -1.0 if self.nama.startswith('masuk') else 1.0       # arah ujung luar
        c, u = c.copy(), u.copy()
        u[0] += PANJANG_DALAM_PORTAL
        c[0] += arah * PANJANG_DALAM_PORTAL / 2
        return c, u

    def x_ujung_luar(self, terus: bool = False) -> float:
        """x ujung luar kotak sabuk (mode lama, atau segmen --terus yang diperpanjang ke dalam portal)."""
        c, u = self.kotak_terus() if terus else self.kotak()
        return c[0] - u[0] / 2 if self.nama.startswith('masuk') else c[0] + u[0] / 2


# sabuk bergerak (poles visual4 E3, hanya --terus): rusuk melintang di model visual terpisah (tanpa collision,
# tanpa gravitasi) yang dibawa plugin G2 dengan laju perintah `gerak` objek di sabuk itu dan dikembalikan satu
# periode setiap kali bergeser satu periode. Rusuk menutupi tepat panjang sabuk visual (di antara pusat kedua
# rol), sehingga rusuk muncul dan hilang tepat di tepi rol (seperti melingkari rol), bukan di tengah sabuk.
GARIS_PERIODE = 0.03                     # skala 1, periode sasaran (dibulatkan agar panjang = n periode)
GARIS_TEBAL = 0.0047                     # skala 1, tebal rusuk searah sabuk (5/32 periode, seperti tekstur)
WARNA_GARIS = (0.012, 0.012, 0.013)      # setara linear garis tekstur sabuk 0.11 (sRGB)


def garis_sabuk(nama):
    """dict(model, periode, x0, n, cy, z, lebar) model rusuk sabuk `nama` (mode --terus)."""
    c, u = sabuk()[nama].kotak_terus()
    r_rol = _p(0.006)
    x0, x1 = c[0] - u[0] / 2 + r_rol, c[0] + u[0] / 2 - r_rol
    n = max(2, round((x1 - x0) / _p(GARIS_PERIODE)))
    lebar_sabuk = u[1] - 2 * _p(0.006) - _p(0.002)
    z = H_SABUK - _p(0.0002) + _p(Z_GARIS_SABUK) / 2
    return {'model': f'garis_{nama}', 'periode': (x1 - x0) / n, 'x0': x0, 'n': n, 'cy': c[1], 'z': z,
            'lebar': 0.96 * lebar_sabuk}


def sdf_garis(nama) -> str:
    g = garis_sabuk(nama)
    v = ''.join(TP.kotak(f'garis_{nama}_{k}', k * g['periode'], 0.0, 0.0, _p(GARIS_TEBAL), g['lebar'],
                         _p(Z_GARIS_SABUK), WARNA_GARIS, kasar=0.8) for k in range(g['n']))
    return (f'<model name="{g["model"]}"><pose>{g["x0"]!r} {g["cy"]!r} {g["z"]!r} 0 0 0</pose>'
            f'<link name="l"><gravity>false</gravity><inertial><mass>1</mass><inertia><ixx>0.1</ixx><iyy>0.1</iyy>'
            f'<izz>0.1</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>{v}</link></model>')


def stasiun(nama) -> tuple:
    a = math.radians(STASIUN[nama])
    return (RHO * math.cos(a), RHO * math.sin(a))


def sabuk() -> dict[str, Sabuk]:
    out = {}
    for nama in STASIUN:
        sx, sy = stasiun(nama)
        if nama.startswith('masuk'):    # sabuk berakhir LEWAT setelah stasiun (ke +x)
            cx = sx + LEWAT - PANJANG / 2
        else:                           # sabuk mulai LEWAT sebelum stasiun
            cx = sx - LEWAT + PANJANG / 2
        out[nama] = Sabuk(nama, (cx, sy), (sx, sy))
    return out


def siklus(c: int) -> tuple[str, str]:
    return ('masuk_atas', 'keluar_bawah') if c % 2 == 0 else ('masuk_bawah', 'keluar_atas')


def titik_alat(nama) -> tuple:
    x, y = stasiun(nama)
    return (x, y, Z_ALAT)


# ------------------------------------------------------------------ referensi
@dataclass
class RencanaKonveyor:
    rencana: S.Rencana
    n: int
    t_ambil: list                       # waktu kontroler tiba di ambil tiap siklus
    t_letak: list
    t_naik_ambil: list                  # ujung kembali di atas stasiun masuk (sabuk masuk boleh maju)
    t_naik_letak: list


def buat_rencana(n: int, beban: float) -> RencanaKonveyor:
    """Satu trajektori kuintik untuk n siklus (setiap siklus berakhir di HOME)."""
    p, henti, label = [], [], []
    for c in range(n):
        a, b = siklus(c)
        pp, hh, ll = S.titik_pnp(titik_alat(a), titik_alat(b), TINGGI_ATAS)
        p += pp
        henti += hh
        label += [f'{x}_{c}' for x in ll]
    traj, q_via = T.dari_kartesian(p, S.HOME, S.V_MAKS, 'kuintik', henti, diam=S.T_DIAM)
    h = T.validasi_lintasan(traj, beban=beban)
    if not h.aman:
        raise V.TabrakanFisik(f'konveyor: {h}')
    t_akhir = S.T_MULAI + traj.durasi + S.T_TUNGGU
    # titik henti (sama dengan skenario._siapkan): titik kecepatan nol yang dicapai dari posisi lain
    hs, k_via, titik = [], 1, traj.titik
    for i in range(1, len(titik)):
        a_, b_ = titik[i - 1], titik[i]
        if np.allclose(b_.qd, 0) and not np.allclose(a_.q, b_.q):
            j = i - 1
            while j > 0 and not np.allclose(titik[j].qd, 0):
                j -= 1
            if i == len(titik) - 1:
                t_lanjut = t_akhir
            elif np.allclose(titik[i + 1].q, b_.q):
                t_lanjut = S.T_MULAI + titik[i + 1].t
            else:
                t_lanjut = S.T_MULAI + b_.t
            while not np.allclose(q_via[k_via], b_.q):
                k_via += 1
            hs.append(S.Henti(S.T_MULAI + b_.t, t_lanjut, titik[j].q.copy(), b_.q.copy(), label[k_via - 1]))
    r = S.Rencana(f'konveyor_{n}', 'pnp', traj, t_akhir, hs, {}, str(h), p)
    t_amb = [next(x.t_tiba for x in hs if x.nama == f'ambil_{c}') for c in range(n)]
    t_let = [next(x.t_tiba for x in hs if x.nama == f'letak_{c}') for c in range(n)]
    # waktu ujung kembali setinggi via point "atas" setelah ambil/letak (dari referensi 1 ms)
    t = np.arange(0, traj.durasi + 1e-9, 0.001)
    q, _, _ = traj.sampel(t)
    z = np.array([K.fk(x)[2] for x in q])
    tk = t + S.T_MULAI

    def naik(t0):
        i = np.where((tk > t0 + S.T_DIAM) & (z >= Z_ALAT + TINGGI_ATAS - 1e-6))[0][0]
        return float(tk[i])
    return RencanaKonveyor(r, n, t_amb, t_let, [naik(x) for x in t_amb], [naik(x) for x in t_let])


# ------------------------------------------------------------------ dunia + jadwal sabuk
def nama_objek(c):
    return f'kubus{c:02d}'


def dunia(rk: RencanaKonveyor, massa: float) -> MI.Dunia:
    """Objek di sabuk masuk (antre, satu jarak di hulu stasiun) + jadwal lekat/lepas/gerak."""
    sb = sabuk()
    antre = {'masuk_atas': [], 'masuk_bawah': []}
    for c in range(rk.n):
        antre[siklus(c)[0]].append(c)
    d = MI.Dunia([], [], visual_konveyor())
    posisi = {}
    for nama, cs in antre.items():
        sx, sy = sb[nama].stasiun
        yaw = math.atan2(sy, sx)
        for j, c in enumerate(cs):
            x = sx - (j + 1) * JARAK_OBJEK
            d.objek.append(MI.Objek(nama_objek(c), massa, x, sy, yaw, H_SABUK))
            posisi[c] = nama
    # objek dalam pose awal duduk di atas sabuk
    di_sabuk = {n: list(cs) for n, cs in antre.items()}
    di_sabuk.update({'keluar_atas': [], 'keluar_bawah': []})

    def maju(nama, t0):
        for c in di_sabuk[nama]:
            d.kejadian.append(MI.Kejadian('gerak', nama_objek(c), t0 + MI.OFFSET_T, t0 + T_SABUK + MI.OFFSET_T,
                                          vx=V_SABUK, vy=0.0))
    for nama in antre:
        maju(nama, T_SABUK_AWAL - MI.OFFSET_T)
    for c in range(rk.n):
        a, b = siklus(c)
        sx, sy = sb[a].stasiun
        d.kejadian.append(MI.Kejadian('lekat', nama_objek(c), rk.t_ambil[c] + MI.T_LEKAT + MI.OFFSET_T, x=sx, y=sy))
        d.kejadian.append(MI.Kejadian('lepas', nama_objek(c), rk.t_letak[c] + MI.T_LEKAT + MI.OFFSET_T))
        di_sabuk[a].remove(c)
        maju(a, rk.t_naik_ambil[c])
        di_sabuk[b].append(c)
        maju(b, rk.t_naik_letak[c])
    d.kejadian.sort(key=lambda k: k.t)
    return d


def visual_konveyor(terus: bool = False) -> str:
    """Model statis: kotak sabuk (collision, TIDAK berubah) + tampilan (visual saja, cabang visual):
    rangka aluminium, kaki, rel, rol, sabuk bergaris statis, portal di ujung luar, penanda stasiun."""
    v, col = [], []
    for nama, s in sabuk().items():
        cc, uc = s.kotak_terus() if terus else s.kotak()        # collision (--terus: masuk ke dalam portal)
        col.append(f'<collision name="c_{nama}"><pose>{cc[0]!r} {cc[1]!r} {cc[2]!r} 0 0 0</pose>'
                   f'<geometry><box><size>{uc[0]!r} {uc[1]!r} {uc[2]!r}</size></box></geometry></collision>')
        c, u = s.kotak()                                         # rangka visual tetap di dalam sel
        v += TP.visual_sabuk(nama, c[0], c[1], u[0], u[1], u[2], bergaris=not terus)
        masuk = nama.startswith('masuk')          # masuk: ujung luar di kiri (-x); keluar: di kanan
        arah = -1 if masuk else 1
        v += TP.visual_portal(nama, s.x_ujung_luar(), arah, c[1], u[1], u[2], SK.nilai('sisi_kubus'))
        if terus:                                 # E4: permukaan sabuk di dalam portal + rumah pengumpan
            v += TP.visual_sabuk_dalam(nama, s.x_ujung_luar(), s.x_ujung_luar(True), c[1], u[1], u[2])
            v += TP.visual_pengumpan(nama, s.x_ujung_luar(), arah, c[1], u[1], u[2], SK.nilai('sisi_kubus'))
        sx, sy = s.stasiun
        if masuk:                                 # malam D4: sensor fotolistrik di stasiun ambil (visual)
            v += TP.visual_sensor(nama, sx, c[1], u[1], u[2])
        v += visual_pad(nama)
    out = (f'<model name="konveyor"><static>true</static><link name="link">'
           + ''.join(col) + ''.join(v) + '</link></model>')
    if terus:
        out += ''.join(sdf_garis(nama) for nama in STASIUN)
    return out


# ------------------------------------------------------------------ pad stasiun (poles visual4 E1)
# Pad = bingkai tipis di sekeliling kardus visual dengan margin merata, berpusat di posisi diam kubus terukur
# dan diputar ke yaw diam kubus. Hasil ukur mode --terus (s = 4, 15 transfer per stasiun, run ketahanan
# produksi-selesai PID nominal; docs/laporan_visual4.md): offset |dx|, |dy| <= 0.03 mm (jauh di bawah 1 mm),
# yaw diam = azimut stasiun mod 90 deg = -35 / +35 deg terhadap sumbu sabuk. Karena offset << 1 mm, OFFSET_PAD
# nol (pusat pad = stasiun). Stasiun ambil diberi meja putar (cakram gelap) di bawah pad.
OFFSET_PAD = {n: (0.0, 0.0) for n in STASIUN}        # skala 1, dari pengukuran (lihat di atas)
PAD_MARGIN = 0.004                                   # skala 1, celah kardus visual ke tepi dalam bingkai
PAD_LEBAR = 0.003                                    # skala 1, lebar bingkai
WARNA_MEJA_PUTAR = (0.22, 0.23, 0.25)
Z_GARIS_SABUK = 0.0004                               # skala 1, tinggi rusuk sabuk bergerak (E3) di atas sabuk
Z_MEJA_PUTAR = 0.0006                                # skala 1, atas cakram meja putar
Z_PAD = 0.0008                                       # skala 1, atas bingkai pad


def yaw_pad(nama) -> float:
    """Yaw diam kubus di stasiun = azimut mod 90 deg, dalam [-45, 45] deg."""
    sx, sy = stasiun(nama)
    return math.remainder(math.atan2(sy, sx), math.pi / 2)


def nama_pad(nama, k) -> str:
    return f'pad_{nama}_{k}'


def visual_pad(nama) -> list[str]:
    sx, sy = stasiun(nama)
    ox, oy = OFFSET_PAD[nama]
    cx, cy = sx + _p(ox), sy + _p(oy)
    yaw = yaw_pad(nama)
    warna = TL.WARNA_AMBIL if nama.startswith('masuk') else TL.WARNA_LETAK
    w_k = TP.ukuran_kardus_visual(SK.nilai('sisi_kubus') / SK.S)[0]
    h_dalam = w_k / 2 + PAD_MARGIN                   # setengah sisi dalam bingkai (skala 1)
    v = []
    for k in range(4):
        # sisi k: normal ke arah (cos, sin) dari yaw + k*90 deg; panjang = sisi luar bingkai
        a = yaw + k * math.pi / 2
        d = h_dalam + PAD_LEBAR / 2
        px, py = cx + _p(d) * math.cos(a), cy + _p(d) * math.sin(a)
        v.append(TP.kotak(nama_pad(nama, k), px, py, H_SABUK + _p(Z_PAD) / 2, _p(PAD_LEBAR),
                          _p(2 * (h_dalam + PAD_LEBAR)), _p(Z_PAD), warna, yaw=a, kasar=0.5))
    if nama.startswith('masuk'):
        r = w_k / math.sqrt(2) + PAD_MARGIN
        v.append(TP.silinder(f'meja_putar_{nama}', cx, cy, H_SABUK + _p(Z_MEJA_PUTAR) / 2, _p(r), _p(Z_MEJA_PUTAR),
                             WARNA_MEJA_PUTAR, kasar=0.6, logam=0.3))
    return v


# ------------------------------------------------------------------ K1 dengan rintangan sabuk
def celah_kotak(P, pusat, ukuran) -> float:
    return float(U7.jarak_kotak(P, pusat, np.eye(3), ukuran / 2).min())


def titik_link(q, n=60, n_sud=24):
    """Titik permukaan silinder link2 dan link3 (berujung datar)."""
    bahu, siku, ujung = np.array([0, 0, K.L1]), K.posisi_siku(q), K.fk(q)
    sud = np.linspace(0, 2 * np.pi, n_sud, endpoint=False)
    P = []
    for pa, pb, rr in ((bahu, siku, K.R2), (siku, ujung, K.R3)):
        u = (pb - pa) / np.linalg.norm(pb - pa)
        e1 = np.cross(u, [0, 0, 1.0])
        e1 = e1 / np.linalg.norm(e1) if np.linalg.norm(e1) > 1e-9 else np.array([1.0, 0, 0])
        e2 = np.cross(u, e1)
        ling = np.cos(sud)[:, None] * e1 + np.sin(sud)[:, None] * e2
        s_ = np.linspace(0, 1, n)[:, None, None]
        P.append((pa + s_ * (pb - pa) + rr * ling).reshape(-1, 3))
        for fr in (0.5, 1.0):
            P.append(pb + fr * rr * ling)
    return np.vstack(P)


def cek_rintangan(rk: RencanaKonveyor, dt=None) -> dict:
    """K1 tambahan: link2/link3, gripper, dan objek dibawa vs kotak sabuk, sepanjang referensi.
    Objek dibawa: pose relatif dikunci di pose ambil nominal (seperti pasangan.geometri)."""
    dt = dt or 0.004 * SK.faktor('waktu')
    traj = rk.rencana.traj
    t = np.arange(0, traj.durasi + 1e-9, dt)
    q, _, _ = traj.sampel(t)
    tk = t + S.T_MULAI
    kotak = [s.kotak() for s in sabuk().values()]
    a = MI.A
    sudut = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]) * a / 2
    hasil = dict(link_min=np.inf, gripper_min=np.inf, objek_dibawa_min=np.inf)
    rel = {}
    for c in range(rk.n):
        qa = traj.sampel(np.array([rk.t_ambil[c] - S.T_MULAI]))[0][0]
        nm, _ = siklus(c)
        sx, sy = stasiun(nm)
        c0 = np.array([sx, sy, H_SABUK + a / 2])
        R0 = U7.D._Rz(math.atan2(sy, sx))
        RG, oG = GR.frame_gripper(qa)
        rel[c] = (RG.T @ R0, RG.T @ (c0 - oG))
    for i, qi in enumerate(q):
        Pl = titik_link(qi)
        Pg = GR.titik_gripper_world(qi, _p(0.006))
        dl = min(celah_kotak(Pl, *k) for k in kotak)
        dg = min(celah_kotak(Pg, *k) for k in kotak)
        hasil['link_min'] = min(hasil['link_min'], dl)
        hasil['gripper_min'] = min(hasil['gripper_min'], dg)
        for c in range(rk.n):
            if rk.t_ambil[c] + MI.T_LEKAT < tk[i] < rk.t_letak[c] + MI.T_LEKAT:
                RG, oG = GR.frame_gripper(qi)
                rR, rp = rel[c]
                Pk = oG + RG @ rp + sudut @ (RG @ rR).T
                # sudut objek terendah boleh menyentuh permukaan sabuk stasiun (seperti lantai):
                # yang dicek: tidak masuk ke dalam sabuk lebih dari 1 mm x s
                hasil['objek_dibawa_min'] = min(hasil['objek_dibawa_min'],
                                                min(celah_kotak(Pk, *k) for k in kotak))
    hasil = {k: float(v) for k, v in hasil.items()}
    hasil['lulus'] = (hasil['link_min'] >= CELAH_RINTANGAN and hasil['gripper_min'] >= CELAH_RINTANGAN
                      and hasil['objek_dibawa_min'] >= -_p(1e-3))
    return hasil


def keterjangkauan() -> dict:
    """IK siku atas di keempat stasiun (ambil/letak dan di atasnya) + kemiringan gripper."""
    out = {}
    for nama in STASIUN:
        x, y = stasiun(nama)
        for lab, z in (('stasiun', Z_ALAT), ('atas', Z_ALAT + TINGGI_ATAS)):
            s = V.ik_aman(np.array([x, y, z]), 'atas')
            q = np.asarray(s.q)
            out[f'{nama}_{lab}'] = {'q': q.tolist(), 'galat_fk_m': float(np.linalg.norm(K.fk(q) - [x, y, z])),
                                    'kemiringan_gripper_deg': math.degrees(GR.kemiringan(q)),
                                    'det_J': float(K.det_jacobian(q)), 'validasi': str(V.validasi(q))}
    return out


# ------------------------------------------------------------------ analisis per siklus
def analisis(folder, rk: RencanaKonveyor, massa: float, i: int = 1) -> dict:
    """Metrik tiap siklus: lekat (K2), terbawa kaku (K3), objek di stasiun keluar (K5 versi
    konveyor: sebelum sabuk keluar maju), galat ujung saat lekat/lepas, waktu siklus."""
    from lengan_eksperimen import metrik as M
    from lengan_pnp import kriteria as KR
    from lengan_pnp import uji_7b as U
    from pathlib import Path
    folder = Path(folder)
    data = np.loadtxt(folder / f'run{i}.csv', delimiter=',', skiprows=1)
    t = M.kolom(data, 't')
    q = M.kolom(data, 'q')
    m = M.hitung(data, rk.rencana)
    e = np.linalg.norm(np.array([K.fk(x) for x in q]) - np.array([K.fk(x) for x in M.kolom(data, 'qr')]), axis=1)
    kp, pose = MI.baca_pose(folder / f'run{i}_pose.csv')
    ts = U.kolom(kp, pose, 't_sim')
    tk = ts - MI.OFFSET_T
    it = U.kolom(kp, pose, 'iterasi')
    kj = MI.baca_kejadian(folder / f'run{i}_kejadian.csv')
    gagal_v = int(sum(not V.validasi(x).aman for x in q[::5]))
    out = {'massa': massa, 'n': rk.n, 'validasi_q_ukur_gagal_tiap5ms': gagal_v,
           'tahap5': {'keberhasilan': m['keberhasilan'], 'rmse_ujung_mm': m['pelacakan'].get('rmse_ujung_mm'),
                      'galat_ujung_maks_mm': m['pelacakan'].get('galat_ujung_maks_mm'),
                      'torsi_maks': m['torsi']['maks'], 'persen_jenuh': m['torsi'].get('persen_jenuh')},
           'K6': bool(m['keberhasilan']['syarat']['akhir'] and m['keberhasilan']['syarat']['stabil']),
           'siklus': []}
    for c in range(rk.n):
        nm = nama_objek(c)
        a, b = siklus(c)
        po = np.column_stack([U.kolom(kp, pose, f'{nm}_{k}') for k in 'xyz'])
        lek = U.kolom(kp, pose, f'{nm}_lekat') > 0.5
        ev = {x['jenis']: x for x in kj if x['objek'] == nm and x['jenis'] in ('lekat', 'lepas')}
        s = {'siklus': c, 'dari': a, 'ke': b, 'objek': nm,
             'lekat': ev.get('lekat'), 'K2': bool(ev.get('lekat', {}).get('berhasil'))}
        if s['K2']:
            harus = (it >= ev['lekat']['iterasi']) & (it < ev['lepas']['iterasi'])
            rel = U.rel_tool(kp, pose, nm)[harus]
            s['rel_berubah_maks_mm'] = float(1e3 * np.linalg.norm(rel - rel[0], axis=1).max())
            s['K3'] = bool(lek[harus].all() and s['rel_berubah_maks_mm'] <= 1e3 * KR.K3_REL_MAKS)
        else:
            s['K3'] = False
        # objek di stasiun keluar: rata-rata 0.2 s sebelum sabuk keluar maju
        sx, sy = stasiun(b)
        w = (tk >= rk.t_naik_letak[c] - 0.2) & (tk < rk.t_naik_letak[c])
        pa = po[w].mean(axis=0)
        s['letak_xy_mm'] = float(1e3 * math.hypot(pa[0] - sx, pa[1] - sy))
        s['letak_z_mm'] = float(1e3 * (pa[2] - (H_SABUK + MI.A / 2)))
        s['K5'] = bool(s['letak_xy_mm'] <= 1e3 * KR.K5_XY and abs(s['letak_z_mm']) <= 1e3 * KR.K5_Z)
        s['miring_letak_deg'] = float(U.miring_objek(kp, pose, nm)[w].mean())
        for nama_k, tkk in (('lekat', rk.t_ambil[c] + MI.T_LEKAT), ('lepas', rk.t_letak[c] + MI.T_LEKAT)):
            s[f'galat_ujung_saat_{nama_k}_mm'] = float(1e3 * e[int(np.argmin(np.abs(t - tkk)))])
        # galat ujung maks di jendela angkat (1.5 s setelah akhir diam ambil)
        w_a = (t >= rk.t_ambil[c] + S.T_DIAM) & (t <= rk.t_ambil[c] + S.T_DIAM + KR.JENDELA_ANGKAT)
        s['angkat_galat_maks_mm'] = float(1e3 * e[w_a].max())
        s['berhasil'] = bool(s['K2'] and s['K3'] and s['K5'])
        out['siklus'].append(s)
    t_home = [h.t_tiba for h in rk.rencana.henti if h.nama.startswith('home_')]
    t0 = [S.T_MULAI] + t_home[:-1]
    out['waktu_siklus_s'] = [float(b - a) for a, b in zip(t0, t_home)]
    out['n_berhasil'] = int(sum(s['berhasil'] for s in out['siklus']))
    out['berhasil_semua'] = bool(out['n_berhasil'] == rk.n and out['K6'] and gagal_v == 0)
    return out


def main(argv=None):
    """ros2 run lengan_pnp konveyor [--cek] [--jalankan] [--foto] [--n 10] [--kontroler ...]"""
    import argparse
    import json
    import os
    import time
    from lengan_eksperimen import jalankan as J
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--cek', action='store_true', help='keterjangkauan + K1 rintangan (tanpa Gazebo)')
    ap.add_argument('--jalankan', action='store_true')
    ap.add_argument('--hanya-hitung', action='store_true')
    ap.add_argument('--foto', action='store_true', help='satu run dengan kamera virtual (tidak dipakai metrik)')
    ap.add_argument('--gui', action='store_true',
                    help='satu run dengan jendela Gazebo untuk ditonton (folder gui/, tidak dipakai metrik)')
    ap.add_argument('--kamera', default=KAMERA,
                    help='pose kamera awal --gui (nama tata_letak.POSE_KAMERA atau 6 angka skala 1)')
    ap.add_argument('--n', type=int, default=None,
                    help='jumlah siklus/transfer (bawaan 10; --panel: batas transfer, bawaan tanpa batas)')
    # mode produksi kontinu (FASE 2, docs/produksi_rancangan.md); tanpa --terus tidak ada yang berubah
    ap.add_argument('--terus', action='store_true', help='mode produksi kontinu (lihat produksi_jalan)')
    ap.add_argument('--durasi', type=float, default=0.0, help='--terus: berhenti bersih setelah t detik simulasi')
    ap.add_argument('--kecepatan', choices=['valid', 'demo'], default='valid', help='--terus: kecepatan')
    ap.add_argument('--uji-gagal', choices=['', 'awal', 'geser'], default='', help='--terus: uji kegagalan')
    ap.add_argument('--label', default='', help='--terus: nama folder hasil/produksi/<label>')
    ap.add_argument('--kontroler', nargs='*', default=['pid_nominal', 'pid_tinggi', 'fuzzy'])
    ap.add_argument('--massa', nargs='*', type=float, default=[SK.massa(0.1), SK.massa(0.2)])
    ap.add_argument('--domain', type=int, default=int(os.environ.get('UJI_DOMAIN', 89)))   # <= 101
    # mode panel kontrol HMI (docs/hmi_rancangan.md); tanpa --panel tidak ada yang berubah
    ap.add_argument('--panel', action='store_true',
                    help='mode panel kontrol (HMI, menyiratkan --terus): mulai diam, lengan dan konveyor menunggu '
                         'Start dari panel GUI atau `gz topic -t /panel/perintah -m gz.msgs.StringMsg -p '
                         '\'data: "lengan_start"\'`; perintah: lengan_start|lengan_stop|lengan_estop|konv_start|'
                         'konv_stop|konv_estop|reset; status JSON di /panel/status')
    ap.add_argument('--otomatis', action='store_true',
                    help='hanya dengan --panel: kirim lengan_start dan konv_start pada t = 0 (panel tetap aktif)')
    ap.add_argument('--skenario', default='', help='--panel: berkas JSON perintah uji (lihat panel_jalan.Skenario)')
    a = ap.parse_args(argv)
    a.n_diberikan = a.n is not None
    if a.n is None:
        a.n = 10
    if a.otomatis and not a.panel:
        ap.error('--otomatis hanya bersama --panel')
    if a.panel:
        from lengan_pnp import panel_jalan as PNJ
        if a.massa == ap.get_default('massa'):
            a.massa = [SK.massa(0.2)]
        if a.kontroler == ap.get_default('kontroler'):
            a.kontroler = ['fuzzy']
        return PNJ.jalankan(a)
    if a.terus:
        from lengan_pnp import produksi_jalan as PJ
        if a.massa == ap.get_default('massa'):
            a.massa = [SK.massa(0.2)]               # ketahanan: 12.8 kg pada s = 4
        if a.kontroler == ap.get_default('kontroler'):
            a.kontroler = ['fuzzy']
        return PJ.jalankan(a)
    os.environ['ROS_DOMAIN_ID'] = str(a.domain)
    akar = SK.akar_hasil() / 'tahap7' / '7D'
    akar.mkdir(parents=True, exist_ok=True)
    if a.cek:
        rk = buat_rencana(a.n, max(a.massa) + GR.massa_total())
        hasil = {'keterjangkauan': keterjangkauan(), 'rintangan': cek_rintangan(rk),
                 'validasi_lintasan': rk.rencana.validasi, 'durasi_referensi_s': rk.rencana.traj.durasi,
                 't_ambil': rk.t_ambil, 't_letak': rk.t_letak,
                 'tata_letak': {n: {'pusat': s.pusat, 'stasiun': s.stasiun} for n, s in sabuk().items()},
                 'parameter': dict(H_SABUK=H_SABUK, RHO=RHO, PANJANG=PANJANG, LEBAR=LEBAR, JARAK_OBJEK=JARAK_OBJEK,
                                   V_SABUK=V_SABUK, T_SABUK=T_SABUK, Z_ALAT=Z_ALAT)}
        (akar / 'cek.json').write_text(json.dumps(J.ke_json(hasil), indent=1))
        from lengan_moveit import rintangan as RT
        RT.tulis(akar / 'rintangan_konveyor.yaml', kotak_rintangan())   # untuk jembatan_ftj rintangan:=
        from lengan_moveit import jembatan_inti as JI
        hj = JI.validasi_paralel(rk.rencana.traj, max(a.massa) + GR.massa_total(), n_potong=1,
                                 rintangan=tuple(kotak_rintangan()))
        hasil['validasi_jembatan_dengan_rintangan'] = str(hj)
        print('validasi jembatan + rintangan konveyor:', hj, flush=True)
        print(json.dumps(J.ke_json({k: v for k, v in hasil.items() if k != 'keterjangkauan'}), indent=1)[:3000])
        for k, v in hasil['keterjangkauan'].items():
            print(k, np.round(v['q'], 4), f"phi {v['kemiringan_gripper_deg']:+.3f} deg", v['validasi'])
    if a.gui:
        a.foto = False
        t0 = time.time()
        print(f'Menyiapkan rencana {a.n} siklus dan memvalidasi lintasan setiap 1 ms '
              f'(sekitar {30 * a.n} s, tanpa keluaran). Jendela Gazebo terbuka setelah ini ...', flush=True)
        rk = buat_rencana(a.n, max(a.massa) + GR.massa_total())
        print(f'Rencana siap ({time.time() - t0:.0f} s), membuka Gazebo (ROS_DOMAIN_ID={a.domain}) ...', flush=True)
        f = akar / 'gui' / f'massa_{a.massa[-1]:g}'
        for x in f.glob('run1*'):
            x.unlink()
        d = dunia(rk, a.massa[-1])
        d.pose_setiap = 5
        print(f'== GUI {a.kontroler[0]} {a.massa[-1]:g} kg: {rk.n} siklus, {rk.rencana.traj.durasi:.1f} s', flush=True)
        MI.jalankan(rk.rencana, d, a.kontroler[0], f, 1, kamera=a.kamera, gui=True)
        return 0
    if a.jalankan or a.hanya_hitung or a.foto:
        rk = None
        for k in (a.kontroler[:1] if a.foto else a.kontroler):
            for m in (a.massa[-1:] if a.foto else a.massa):
                rk = rk or buat_rencana(a.n, max(a.massa) + GR.massa_total())
                f = akar / ('foto' if a.foto else k) / f'massa_{m:g}'
                foto = ''
                if a.foto:
                    foto = str(f / 'png')
                    os.makedirs(foto, exist_ok=True)
                if not a.hanya_hitung and not (f / 'run1.csv').exists():
                    d = dunia(rk, m)
                    d.pose_setiap = 5
                    print(f'== {k} {m:g} kg: {rk.n} siklus, durasi referensi {rk.rencana.traj.durasi:.1f} s', flush=True)
                    MI.jalankan(rk.rencana, d, k, f, 1, foto=foto, kamera=KAMERA if a.foto else '')
                if a.foto:
                    continue
                h = analisis(f, rk, m)
                h['kontroler'] = k
                (f / 'analisis.json').write_text(json.dumps(J.ke_json(h), indent=1))
                print(f'   {k} {m:g} kg: berhasil {h["n_berhasil"]}/{rk.n}, K6 {h["K6"]}, '
                      f'letak xy maks {max(s["letak_xy_mm"] for s in h["siklus"]):.2f} mm, '
                      f'galat lekat maks {max(s["galat_ujung_saat_lekat_mm"] for s in h["siklus"]):.3f} mm', flush=True)
    return 0


def kotak_rintangan():
    """Kotak sabuk sebagai rintangan jembatan MoveIt (lengan_moveit.rintangan)."""
    from lengan_moveit import rintangan as RT
    return [RT.Kotak(s.nama, tuple(s.kotak()[0]), tuple(s.kotak()[1])) for s in sabuk().values()]
