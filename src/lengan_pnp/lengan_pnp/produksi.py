"""Mode produksi kontinu (FASE 2): perencana siklus, siklus hidup kubus, dan jadwal sabuk.

Rancangan beku: docs/produksi_rancangan.md (tag `rancangan-beku-produksi`). Tanpa ROS.

Satu rencana = rangkaian segmen henti-ke-henti (antar_misi.Segmen) untuk n transfer + jadwal kejadian
plugin G2 (pindah, gerak, lekat, lepas, cek_letak) pada waktu simulasi. Lengan mulai dan berakhir di
HOME; di antara transfer lengan langsung dari atas_letak ke atas_ambil berikutnya (Jalur A).

Kolam kubus: dua lingkar (A: masuk_atas -> keluar_bawah, B: masuk_bawah -> keluar_atas), P_KOLAM kubus
fisik per lingkar, parkir di dalam rumah portal masuk (bidang collision z = 0, tertutup visual portal).
Pelepasan berbasis kejadian: kubus berikutnya dilepas saat kubus stasiun sabuk itu terangkat (lengan
tiba di atas_ambil), dengan jeda minimum JEDA_MIN antar-pelepasan pada sabuk yang sama.

Waktu: `t` di rencana = waktu kontroler (detik sejak kontroler aktif; referensi mulai S.T_MULAI);
kejadian plugin memakai waktu simulasi = t + MI.OFFSET_T (sama dengan tahap 7).
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field

import numpy as np

from lengan_eksperimen import skenario as S
from lengan_kinematika import skala as SK
from lengan_kinematika import validasi as V
from lengan_pnp import antar_misi as AM
from lengan_pnp import gripper as GR
from lengan_pnp import konveyor as KV
from lengan_pnp import misi as MI
from lengan_pnp import tampilan as TP

_p = SK.panjang
LINGKAR = {'A': ('masuk_atas', 'keluar_bawah'), 'B': ('masuk_bawah', 'keluar_atas')}
P_KOLAM = 4                              # kubus fisik per lingkar
T_ENDAP = 0.3                            # s, kubus diam di stasiun sebelum lengan turun
T_GERAK_SETELAH_PINDAH = 0.01            # s, gerak dijadwalkan setelah teleport diterapkan fisika
T_PARKIR = 0.5                           # s setelah tiba di ujung sabuk keluar
T_SIAP_PARKIR = 0.1                      # s setelah parkir, kubus boleh dilepas lagi
MARGIN_UJUNG = _p(0.02)                  # pusat kubus dari ujung sabuk = MARGIN_UJUNG + A/2
JARAK_SLOT = _p(0.04)
CELAH_PARKIR = _p(0.005)                 # E4: celah slot parkir ke ujung kotak sabuk --terus
JEDA_MIN = KV.T_SABUK                    # s, jeda minimum antar-pelepasan pada sabuk yang sama
BEBAS_KELUAR = MI.A + _p(0.002)          # stasiun keluar bebas bila kubus sebelumnya bergeser sejauh ini
T_MULAI_CEK_LETAK = S.T_DIAM             # cek_letak pada t_tiba_letak + T_DIAM (0.25 s setelah lepas)
GESER_UJI = _p(0.006)                    # uji gagal: kubus bergeser menyamping
# poles visual4 E1 (keputusan Z3): kubus dilepas lurus dengan sabuk (yaw 0) di tengah lebar sabuk; meja putar
# di stasiun ambil memutarnya ke yaw ambil (sisi sejajar radial, jari gripper statis di sisi tangensial)
# sebelum lengan turun. Yaw ambil = azimut stasiun mod 90 deg (kubus simetris 90 deg): -35 / +35 deg.
YAW_MASUK = 0.0                          # rad, yaw kubus saat dilepas dan saat parkir (sejajar sumbu sabuk x)
W_PUTAR = math.radians(35.0)             # rad/s, laju maks meja putar (35 deg dalam 1 s)
T_TUNGGU_GERAK = 0.5                     # s, gerak plugin selesai 0.1-0.4 s setelah t_akhir (temuan X7)


def lingkar_dari(masuk: str) -> str:
    return next(L for L, (a, _) in LINGKAR.items() if a == masuk)


def nama_kubus(L: str, i: int) -> str:
    return f'kubus_{L.lower()}{i}'


def x_ujung_luar(nama: str) -> float:
    c, u = KV.sabuk()[nama].kotak()
    return c[0] - u[0] / 2 if nama.startswith('masuk') else c[0] + u[0] / 2


def pusat_portal(nama: str) -> tuple[float, float]:
    """Pusat rumah portal (sama dengan tampilan.visual_portal)."""
    T_ = _p(TP.PORTAL_TEBAL)
    arah = -1 if nama.startswith('masuk') else 1
    return (x_ujung_luar(nama) + arah * (T_ / 2 - _p(TP.PORTAL_MASUK)), KV.sabuk()[nama].stasiun[1])


def x_ujung_terus(nama: str) -> float:
    """x ujung luar segmen sabuk mode --terus (diperpanjang ke dalam rumah portal, poles visual4 E4)."""
    return KV.sabuk()[nama].x_ujung_luar(terus=True)


def slot_parkir(L: str, i: int) -> tuple[float, float]:
    """Slot parkir kubus i lingkar L: 2 x 2 di bidang z = 0, di belakang ujung segmen sabuk --terus (di dalam
    rumah portal masuk + pengumpan, tertutup), celah CELAH_PARKIR ke kotak sabuk (E4, keputusan Z9)."""
    b = LINGKAR[L][0]
    yc = KV.sabuk()[b].stasiun[1]
    x1 = x_ujung_terus(b) - CELAH_PARKIR - MI.A / 2         # sabuk masuk: ujung luar di -x
    return (x1 - (i % 2) * JARAK_SLOT, yc + (i // 2 - 0.5) * JARAK_SLOT)


def yaw_sabuk(nama: str) -> float:
    sx, sy = KV.stasiun(nama)
    return math.atan2(sy, sx)


def yaw_ambil(nama: str) -> float:
    """Yaw kubus di stasiun ambil setara azimut stasiun (mod 90 deg, dalam [-45, 45] deg)."""
    return math.remainder(yaw_sabuk(nama), math.pi / 2)


def t_putar(nama: str) -> float:
    return abs(yaw_ambil(nama) - YAW_MASUK) / W_PUTAR


# Rumus beku (rancangan 5): pusat kubus MARGIN_UJUNG + A/2 dari ujung sabuk. Sejak E4 "ujung sabuk" = ujung
# segmen --terus di dalam portal, sehingga pelepasan dan akhir sabuk keluar tersembunyi di dalam portal.
def x_awal_masuk(nama: str) -> float:
    return x_ujung_terus(nama) + MARGIN_UJUNG + MI.A / 2


def x_akhir_keluar(nama: str) -> float:
    return x_ujung_terus(nama) - MARGIN_UJUNG - MI.A / 2


@dataclass
class Kejadian:
    """Kejadian plugin G2 (waktu simulasi). Jenis lama: lekat, lepas, gerak. Baru: pindah, cek_letak."""
    jenis: str
    objek: str
    t: float
    t_akhir: float | None = None
    vx: float = 0.0
    vy: float = 0.0
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    yaw: float = 0.0
    transfer: int = -1                   # indeks transfer (untuk analisis; tidak dikirim)

    def xml(self) -> str:
        s = f'<kejadian><jenis>{self.jenis}</jenis><objek>{self.objek}</objek><t>{self.t!r}</t>'
        if self.jenis in ('gerak', 'putar'):
            s += f'<t_akhir>{self.t_akhir!r}</t_akhir><vx>{self.vx!r}</vx><vy>{self.vy!r}</vy>'
        if self.jenis == 'putar':
            s += f'<yaw>{self.yaw!r}</yaw>'
        if self.jenis in ('lekat', 'pindah', 'cek_letak', 'lampu'):
            s += f'<x>{self.x!r}</x><y>{self.y!r}</y>'
        if self.jenis in ('pindah', 'cek_letak'):
            s += f'<z>{self.z!r}</z><yaw>{self.yaw!r}</yaw>'
        return s + '</kejadian>'

    def teks(self) -> str:
        """Baris perintah `tambah` untuk topik /lengan_gripper/perintah (10 medan tetap)."""
        ta = self.t if self.t_akhir is None else self.t_akhir
        return (f'tambah {self.jenis} {self.objek} {self.t!r} {ta!r} {self.vx!r} {self.vy!r} {self.x!r} '
                f'{self.y!r} {self.z!r} {self.yaw!r}')

    def geser(self, dt: float) -> 'Kejadian':
        k = Kejadian(**self.__dict__)
        k.t += dt
        if k.t_akhir is not None:
            k.t_akhir += dt
        return k


@dataclass
class Transfer:
    k: int
    lingkar: str
    masuk: str
    keluar: str
    kubus: str
    t_lepas_sabuk: float = 0.0           # waktu kontroler kubus ini dilepas dari parkir
    t_siap: float = 0.0                  # kubus diam di stasiun masuk
    t_tiba_atas_ambil: float = 0.0
    tahan_ambil: float = 0.0             # lengan menunggu kubus di atas stasiun masuk
    t_tiba_ambil: float = 0.0
    t_lekat: float = 0.0
    t_naik_ambil: float = 0.0
    tahan_letak: float = 0.0             # lengan menunggu stasiun keluar kosong
    t_tiba_letak: float = 0.0
    t_lepas: float = 0.0
    t_cek_letak: float = 0.0
    t_naik_letak: float = 0.0
    t_tiba_ujung_keluar: float = 0.0
    t_parkir: float = 0.0
    t_mulai_siklus: float = 0.0          # lengan mulai bergerak ke atas_ambil transfer ini
    i_seg_naik_ambil: int = 0            # indeks segmen terakhir sebelum lengan tiba di atas_ambil (naik)
    i_seg_naik_letak: int = 0


@dataclass
class Potong:
    """Titik henti tempat lengan tidak membawa objek (kandidat berhenti bersih)."""
    t: float
    i_seg: int                           # jumlah segmen sampai titik ini
    q: np.ndarray
    label: str


@dataclass
class RencanaProduksi:
    n: int
    massa: float
    faktor: float
    segmen: list
    transfer: list
    kejadian: list
    objek: list                          # MI.Objek awal (parkir)
    potong: list
    t_akhir_ref: float                   # waktu kontroler lengan tiba di HOME
    statistik: dict = field(default_factory=dict)

    @property
    def traj(self):
        return AM.gabung(self.segmen)

    def t_seg(self, i: int) -> float:
        """Waktu kontroler pada akhir segmen ke-(i-1) (awal segmen i)."""
        return S.T_MULAI + sum(s.durasi for s in self.segmen[:i])


class RencanaTidakSah(RuntimeError):
    pass


def buat(n: int, massa: float = SK.massa(0.2), faktor: float = 1.0, uji_gagal: str = '',
         p_kolam: int = P_KOLAM, v_sabuk: float = KV.V_SABUK) -> RencanaProduksi:
    """Rencana n transfer bergantian (siklus genap: masuk_atas -> keluar_bawah, ganjil: masuk_bawah
    -> keluar_atas). Tidak memeriksa lintasan (lihat periksa_rencana)."""
    off = MI.OFFSET_T
    seg: list[AM.Segmen] = []
    kj: list[Kejadian] = []
    trf: list[Transfer] = []
    potong: list[Potong] = []
    stat = {'tunda_kolam': 0, 'tahan_ambil_n': 0, 'tahan_letak_n': 0, 'maks_di_sabuk': 0}
    t = S.T_MULAI
    q = S.HOME.copy()

    def tambah(s: AM.Segmen):
        nonlocal t, q
        seg.append(s)
        t = round(t + s.durasi, 6)
        q = s.q1.copy()

    kolam = {L: deque((nama_kubus(L, i), 0.0) for i in range(p_kolam)) for L in LINGKAR}
    objek = [MI.Objek(nama_kubus(L, i), massa, *slot_parkir(L, i), YAW_MASUK, 0.0)
             for L in LINGKAR for i in range(p_kolam)]
    slot = {nama_kubus(L, i): slot_parkir(L, i) for L in LINGKAR for i in range(p_kolam)}
    antre = {b: deque() for b, _ in LINGKAR.values()}                 # (kubus, t_lepas, t_siap)
    sisa = {b: sum(1 for k in range(n) if KV.siklus(k)[0] == b) for b in antre}
    t_lepas_akhir = {b: -np.inf for b in antre}
    keluar_bebas = {b: -np.inf for _, b in LINGKAR.values()}

    def lepas_kubus(b: str, t_minta: float):
        L = lingkar_dari(b)
        kubus, t_ada = kolam[L].popleft()
        t_r = max(t_minta, t_lepas_akhir[b] + JEDA_MIN)
        if t_ada > t_r:
            stat['tunda_kolam'] += 1
            t_r = t_ada
        t_r = math.ceil(round(t_r * 1000, 6)) / 1000
        sx, sy = KV.stasiun(b)
        x0 = x_awal_masuk(b)
        jarak = sx - x0
        t_g = t_r + T_GERAK_SETELAH_PINDAH
        durasi = jarak / v_sabuk
        vy = 0.0
        kj.append(Kejadian('pindah', kubus, t_r + off, x=x0, y=sy, z=KV.H_SABUK + MI.A / 2, yaw=YAW_MASUK))
        kj.append(Kejadian('gerak', kubus, t_g + off, t_g + durasi + off, vx=v_sabuk, vy=vy))
        ev_gerak = kj[-1]
        # meja putar: mulai setelah gerak selesai (plugin menunggu), lalu kubus diam T_ENDAP
        t_p = t_g + durasi
        kj.append(Kejadian('putar', kubus, t_p + off, t_p + T_TUNGGU_GERAK + t_putar(b) + off, vx=W_PUTAR,
                           yaw=yaw_ambil(b)))
        antre[b].append([kubus, t_r, t_p + T_TUNGGU_GERAK + t_putar(b) + T_ENDAP, ev_gerak])
        stat['maks_di_sabuk'] = max(stat['maks_di_sabuk'], len(antre[b]))
        if len(antre[b]) > 2:
            raise RencanaTidakSah(f'sabuk {b}: lebih dari 1 menunggu + 1 dalam perjalanan')
        sisa[b] -= 1
        t_lepas_akhir[b] = t_r

    for b in antre:                                  # awal: tiap sabuk masuk melepas satu kubus
        if sisa[b] > 0:
            lepas_kubus(b, KV.T_SABUK_AWAL - off)
    for k in range(n):
        b_in, b_out = KV.siklus(k)
        L = lingkar_dari(b_in)
        tr = Transfer(k, L, b_in, b_out, '', t_mulai_siklus=t)
        qa_atas, qa = AM.q_stasiun(b_in, True), AM.q_stasiun(b_in, False)
        ql_atas, ql = AM.q_stasiun(b_out, True), AM.q_stasiun(b_out, False)
        lab = 'jalur_a' if k > 0 else 'dari_home'
        tambah(AM.gerak(q, qa_atas, faktor=faktor, label=f'{lab}_{k}'))
        tr.t_tiba_atas_ambil = t
        potong.append(Potong(t, len(seg), q.copy(), f'atas_ambil_{k}'))
        kubus, t_lepas, t_siap, ev_gerak = antre[b_in].popleft()
        tr.kubus, tr.t_lepas_sabuk, tr.t_siap = kubus, t_lepas, t_siap
        if uji_gagal == 'geser' and k == 1:
            # uji coba ulang gagal: kubus transfer ke-2 berhenti GESER_UJI menyamping dari stasiun
            ev_gerak.vy = GESER_UJI / (ev_gerak.t_akhir - ev_gerak.t)
        if t_siap > t:
            tr.tahan_ambil = math.ceil(round((t_siap - t) * 1000, 6)) / 1000
            stat['tahan_ambil_n'] += 1
            tambah(AM.tahan(qa_atas, tr.tahan_ambil, label=f'tahan_ambil_{k}'))
            potong.append(Potong(t, len(seg), q.copy(), f'atas_ambil_tahan_{k}'))
        tambah(AM.gerak(qa_atas, qa, faktor=faktor, label=f'turun_ambil_{k}'))
        tr.t_tiba_ambil = t
        tr.t_lekat = t + MI.T_LEKAT
        t_lekat_jadwal = tr.t_lekat - (0.3 + MI.T_LEKAT if uji_gagal == 'awal' and k == 1 else 0.0)
        sx, sy = KV.stasiun(b_in)
        kj.append(Kejadian('lekat', kubus, t_lekat_jadwal + off, x=sx, y=sy, transfer=k))
        tambah(AM.tahan(qa, S.T_DIAM, label=f'diam_ambil_{k}'))
        tambah(AM.gerak(qa, qa_atas, faktor=faktor, label=f'naik_ambil_{k}', bawa=True))
        tr.i_seg_naik_ambil = len(seg)
        tr.t_naik_ambil = t
        if sisa[b_in] > 0:
            lepas_kubus(b_in, t)
        tambah(AM.gerak(qa_atas, ql_atas, faktor=faktor, label=f'ayun_{k}', bawa=True))
        if keluar_bebas[b_out] > t:
            tr.tahan_letak = math.ceil(round((keluar_bebas[b_out] - t) * 1000, 6)) / 1000
            stat['tahan_letak_n'] += 1
            tambah(AM.tahan(ql_atas, tr.tahan_letak, label=f'tahan_letak_{k}', bawa=True))
        tambah(AM.gerak(ql_atas, ql, faktor=faktor, label=f'turun_letak_{k}', bawa=True))
        tr.t_tiba_letak = t
        tr.t_lepas = t + MI.T_LEKAT
        tr.t_cek_letak = t + T_MULAI_CEK_LETAK
        ox, oy = KV.stasiun(b_out)
        kj.append(Kejadian('lepas', kubus, tr.t_lepas + off, transfer=k))
        kj.append(Kejadian('cek_letak', kubus, tr.t_cek_letak + off, x=ox, y=oy, z=KV.H_SABUK + MI.A / 2,
                           transfer=k))
        tambah(AM.tahan(ql, S.T_DIAM, label=f'diam_letak_{k}', bawa=True))
        tambah(AM.gerak(ql, ql_atas, faktor=faktor, label=f'naik_letak_{k}'))
        tr.i_seg_naik_letak = len(seg)
        tr.t_naik_letak = t
        potong.append(Potong(t, len(seg), q.copy(), f'atas_letak_{k}'))
        d_out = x_akhir_keluar(b_out) - ox
        kj.append(Kejadian('gerak', kubus, t + off, t + d_out / v_sabuk + off, vx=v_sabuk, vy=0.0, transfer=k))
        keluar_bebas[b_out] = t + BEBAS_KELUAR / v_sabuk + 0.1
        tr.t_tiba_ujung_keluar = t + d_out / v_sabuk
        tr.t_parkir = math.ceil(round((tr.t_tiba_ujung_keluar + T_PARKIR) * 1000, 6)) / 1000
        px, py = slot[kubus]
        kj.append(Kejadian('pindah', kubus, tr.t_parkir + off, x=px, y=py, z=MI.A / 2, yaw=YAW_MASUK,
                           transfer=k))
        kolam[L].append((kubus, tr.t_parkir + T_SIAP_PARKIR))
        trf.append(tr)
    tambah(AM.gerak(q, S.HOME, faktor=faktor, label='ke_home'))
    kj += kejadian_menara(seg, t)
    kj.sort(key=lambda e: e.t)
    stat['durasi_ref_s'] = t - S.T_MULAI
    stat['kubus_aktif'] = 2 * p_kolam
    return RencanaProduksi(n, massa, faktor, seg, trf, kj, objek, potong, t, stat)


# ------------------------------------------------------------------ indikator (poles visual4 E2)
MENARA_HIJAU, MENARA_KUNING, MENARA_MERAH = 0, 1, 2
MENARA_AWAL = MENARA_KUNING              # sebelum referensi mulai: lengan diam di HOME menunggu


def keadaan_menara(label: str) -> int:
    """Hijau: lengan bekerja (bergerak, diam ambil/letak); kuning: lengan menunggu (tahan_ambil menunggu kubus
    siap, tahan_letak menunggu stasiun keluar kosong)."""
    return MENARA_KUNING if label.startswith(('tahan_ambil_', 'tahan_letak_')) else MENARA_HIJAU


def kejadian_menara(segmen: list, t_akhir_ref: float) -> list:
    """Kejadian `lampu` menara dari segmen rencana (waktu simulasi), hanya saat keadaan berubah; merah saat
    lengan tiba di HOME di akhir rencana. Berhenti bersih menambah merah di titik potong (produksi_jalan)."""
    off = MI.OFFSET_T
    out, t, lama = [], S.T_MULAI, MENARA_AWAL
    for s in segmen:
        k = keadaan_menara(s.label)
        if k != lama:
            out.append(Kejadian('lampu', 'menara', t + off, x=float(k)))
            lama = k
        t = round(t + s.durasi, 6)
    out.append(Kejadian('lampu', 'menara', t_akhir_ref + off, x=float(MENARA_MERAH)))
    return out


def lampu_merah(t_sim: float) -> Kejadian:
    return Kejadian('lampu', 'menara', t_sim, x=float(MENARA_MERAH))


# ------------------------------------------------------------------ pemeriksaan rencana
def periksa_rencana(r: RencanaProduksi, cek_percepatan: bool = False, pemeriksa=None) -> dict:
    """Setiap segmen unik: validasi_lintasan 1 ms (beban = massa + gripper) + celah rintangan
    (+ objek dibawa). Juga urutan kejadian kolam (lepas sebelum pindah, tanpa sendi menggantung)."""
    pm = pemeriksa or AM.Pemeriksa(r.massa + GR.massa_total(), cek_percepatan)
    pel, celah = [], {}
    rel = {}
    for tr in r.transfer:
        qa = AM.q_stasiun(tr.masuk, False)
        rel[tr.k] = AM.rel_objek(qa, KV.stasiun(tr.masuk))
    k_aktif = None
    for s in r.segmen:
        if s.label.startswith('naik_ambil_'):
            k_aktif = int(s.label.rsplit('_', 1)[1])
        h = pm(s, rel.get(k_aktif) if s.bawa else None)
        for kk, v in h.celah.items():
            celah[kk] = min(celah.get(kk, np.inf), v)
        if not h.aman:
            pel.append(f'{s.label}: {h.pelanggaran}')
    pel += cek_urutan_kolam(r)
    return {'aman': not pel, 'pelanggaran': pel, 'celah_min': celah, 'segmen_unik': len(pm.cache),
            'percepatan_dicek': cek_percepatan}


def cek_urutan_kolam(r: RencanaProduksi) -> list[str]:
    """Setiap kubus: pindah ke sabuk -> lekat -> lepas -> pindah ke parkir, tanpa tumpang tindih;
    pindah tidak pernah terjadi saat kubus terlekat."""
    pel = []
    per = {}
    for e in r.kejadian:
        per.setdefault(e.objek, []).append(e)
    for nm, ev in per.items():
        lekat = False
        for e in ev:
            if e.jenis == 'lekat':
                if lekat:
                    pel.append(f'{nm}: lekat ganda t={e.t:.3f}')
                lekat = True
            elif e.jenis == 'lepas':
                if not lekat:
                    pel.append(f'{nm}: lepas tanpa lekat t={e.t:.3f}')
                lekat = False
            elif e.jenis == 'pindah' and lekat:
                pel.append(f'{nm}: pindah saat terlekat t={e.t:.3f}')
        if lekat:
            pel.append(f'{nm}: sendi gripper menggantung di akhir')
    return pel


def _periksa_faktor(arg) -> dict:
    n, massa, f = arg
    h = periksa_rencana(buat(n, massa, f), cek_percepatan=True)
    return {'faktor': f, **h}


def faktor_demo(n: int = 4, massa: float = SK.massa(0.2), mulai: float = 1.5) -> tuple[float, dict]:
    """Faktor demo terbesar <= mulai (langkah 0.05, turun sampai 1.0) yang lulus semua pemeriksaan pada
    12.8 kg + gripper, termasuk batas percepatan beku R4. Semua kandidat diperiksa paralel; hasilnya sama
    dengan menurunkan f satu per satu (diambil kandidat lulus terbesar). Mengembalikan (faktor, hasil)."""
    from multiprocessing import get_context
    kandidat = [round(mulai - 0.05 * i, 2) for i in range(int(round((mulai - 1.0) / 0.05)) + 1)]
    with get_context('spawn').Pool(min(len(kandidat), 12)) as pool:
        hasil = pool.map(_periksa_faktor, [(n, massa, f) for f in kandidat])
    lulus = [h for h in hasil if h['aman']]
    pilih = max(lulus, key=lambda h: h['faktor']) if lulus else next(h for h in hasil if h['faktor'] == 1.0)
    pilih['kandidat'] = {h['faktor']: (h['aman'], h['pelanggaran'][:3]) for h in hasil}
    return (pilih['faktor'] if lulus else 1.0), pilih


def ringkas(r: RencanaProduksi) -> dict:
    dt = [b.t_naik_letak - a.t_naik_letak for a, b in zip(r.transfer, r.transfer[1:])]
    return {'n': r.n, 'durasi_ref_s': r.statistik['durasi_ref_s'], 'segmen': len(r.segmen),
            'kejadian': len(r.kejadian), 'waktu_siklus_median_s': float(np.median(dt)) if dt else None,
            **{k: v for k, v in r.statistik.items() if k != 'durasi_ref_s'}}


def validasi_pose(q) -> bool:
    return V.validasi(q).aman
