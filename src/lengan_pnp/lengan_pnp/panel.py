"""Mode panel kontrol (HMI): mesin keadaan murni lengan dan konveyor, tanpa ROS/Gazebo.

Rancangan beku: docs/hmi_rancangan.md bagian 3 (tag `hmi-rancangan-beku`).

Perintah dari tombol panel (atau `gz topic`, atau skenario uji) masuk ke `Panel.perintah(teks, t)`. Hasilnya daftar
`Hasil` (satu per subsistem yang terdampak) berisi keadaan baru dan aksi yang harus dijalankan runner. Perintah yang
tidak sah di keadaannya atau tidak dikenal diabaikan dan dicatat (`diterima = False`), tidak pernah melempar exception.

Kejadian internal dari runner (lengan menunggu syarat, tiba di HOME, konveyor kosong) masuk lewat `Panel.kejadian`.
Interlock berupa fungsi murni yang dipanggil runner pada titik keputusan.
"""
from __future__ import annotations

from dataclasses import dataclass, field

# ------------------------------------------------------------------ keadaan dan perintah
SIAP_HOME, JALAN, TUNGGU, BERHENTI_BERTAHAP, TAHAN, ESTOP = (
    'SIAP_HOME', 'JALAN', 'TUNGGU', 'BERHENTI_BERTAHAP', 'TAHAN', 'ESTOP')
BERHENTI, KURAS = 'BERHENTI', 'KURAS'
KEADAAN_LENGAN = (SIAP_HOME, JALAN, TUNGGU, BERHENTI_BERTAHAP, TAHAN, ESTOP)
KEADAAN_KONVEYOR = (BERHENTI, JALAN, KURAS, TAHAN, ESTOP)
PERINTAH = ('lengan_start', 'lengan_stop', 'lengan_estop', 'konv_start', 'konv_stop', 'konv_estop', 'reset')

# Aksi untuk runner
MULAI = 'mulai'                  # lengan: mulai misi berikutnya / konveyor: mulai melepas kubus
LANJUT = 'lanjut'                # lanjut dari titik beku (setelah TAHAN)
HENTI_BERTAHAP = 'henti_bertahap'  # lengan: selesaikan misi lalu HOME
BATAL_HENTI = 'batal_henti'      # lengan: batalkan berhenti bertahap, terus bekerja
REM = 'rem'                      # lengan: rem darurat / konveyor: bekukan semua
BUKA = 'buka'                    # reset: buka kunci ESTOP (tetap beku)
KURAS_AKSI = 'kuras'             # konveyor: tanpa pelepasan baru, habiskan kubus di sabuk
BATAL_MISI = 'batal_misi'        # lengan (amandemen 1, K-H10): gripper belum menjepit -> batalkan misi, langsung HOME

# Tabel transisi (keadaan, perintah) -> (keadaan baru, aksi). Pasangan yang tidak ada = diabaikan.
TABEL_LENGAN = {
    (SIAP_HOME, 'lengan_start'): (JALAN, (MULAI,)),
    (SIAP_HOME, 'lengan_estop'): (ESTOP, (REM,)),
    (JALAN, 'lengan_stop'): (BERHENTI_BERTAHAP, (HENTI_BERTAHAP,)),
    (JALAN, 'lengan_estop'): (ESTOP, (REM,)),
    (TUNGGU, 'lengan_stop'): (BERHENTI_BERTAHAP, (HENTI_BERTAHAP,)),
    (TUNGGU, 'lengan_estop'): (ESTOP, (REM,)),
    (BERHENTI_BERTAHAP, 'lengan_start'): (JALAN, (BATAL_HENTI,)),
    (BERHENTI_BERTAHAP, 'lengan_estop'): (ESTOP, (REM,)),
    (TAHAN, 'lengan_start'): (JALAN, (LANJUT,)),
    (TAHAN, 'lengan_stop'): (BERHENTI_BERTAHAP, (LANJUT, HENTI_BERTAHAP)),
    (TAHAN, 'lengan_estop'): (ESTOP, (REM,)),
    (ESTOP, 'reset'): (TAHAN, (BUKA,)),
}
TABEL_KONVEYOR = {
    (BERHENTI, 'konv_start'): (JALAN, (MULAI,)),
    (BERHENTI, 'konv_estop'): (ESTOP, (REM,)),
    (JALAN, 'konv_stop'): (KURAS, (KURAS_AKSI,)),
    (JALAN, 'konv_estop'): (ESTOP, (REM,)),
    (KURAS, 'konv_start'): (JALAN, (MULAI,)),
    (KURAS, 'konv_estop'): (ESTOP, (REM,)),
    (TAHAN, 'konv_start'): (JALAN, (LANJUT, MULAI)),
    (TAHAN, 'konv_stop'): (KURAS, (LANJUT, KURAS_AKSI)),
    (TAHAN, 'konv_estop'): (ESTOP, (REM,)),
    (ESTOP, 'reset'): (TAHAN, (BUKA,)),
}
# Amandemen 1 (K-H10): Stop saat gripper BELUM menjepit kardus menggantikan baris lengan_stop di atas.
# Batas menjepit ditentukan runner (lekat tercatat berhasil atau terjadwal <= t_cmd + MARGIN).
TABEL_STOP_KOSONG = {
    (JALAN, 'lengan_stop'): (BERHENTI_BERTAHAP, (BATAL_MISI,)),
    (TUNGGU, 'lengan_stop'): (BERHENTI_BERTAHAP, (BATAL_MISI,)),
    (TAHAN, 'lengan_stop'): (BERHENTI_BERTAHAP, (BATAL_MISI,)),
}
# Kejadian internal (keadaan, kejadian) -> keadaan baru
INTERNAL_LENGAN = {
    (JALAN, 'tunggu'): TUNGGU,
    (TUNGGU, 'syarat_ok'): JALAN,
    (BERHENTI_BERTAHAP, 'tiba_home'): SIAP_HOME,
    (JALAN, 'tiba_home'): SIAP_HOME,          # batas --n transfer tercapai
    (TUNGGU, 'tiba_home'): SIAP_HOME,
}
INTERNAL_KONVEYOR = {
    (KURAS, 'kosong'): BERHENTI,
}

# Lampu menara (indeks plugin: 0 hijau, 1 kuning, 2 merah)
MENARA_HIJAU, MENARA_KUNING, MENARA_MERAH = 0, 1, 2


def menara(keadaan_lengan: str) -> int:
    """Hijau = JALAN; merah = hanya ESTOP; kuning = TUNGGU, BERHENTI_BERTAHAP, SIAP_HOME, TAHAN."""
    if keadaan_lengan == JALAN:
        return MENARA_HIJAU
    if keadaan_lengan == ESTOP:
        return MENARA_MERAH
    return MENARA_KUNING


def _alasan_tolak(sub: str, keadaan: str, perintah: str) -> str:
    if keadaan == ESTOP:
        return f'{sub} terkunci ESTOP (tekan RESET)'
    if perintah == 'reset':
        return f'{sub} tidak ESTOP'
    return f'{perintah} tidak berlaku saat {sub} {keadaan}'


@dataclass
class Hasil:
    perintah: str
    t: float
    subsistem: str                       # lengan | konveyor | - (tidak dikenal)
    diterima: bool
    dari: str = ''
    ke: str = ''
    aksi: tuple = ()
    alasan: str = ''


@dataclass
class Panel:
    lengan: str = SIAP_HOME
    konveyor: str = BERHENTI
    log: list = field(default_factory=list)

    def perintah(self, teks: str, t: float, menjepit: bool = True) -> list[Hasil]:
        """Satu perintah panel. Mengembalikan satu Hasil per subsistem yang dituju (reset: keduanya).
        `menjepit` (hanya untuk lengan_stop): False = gripper belum menjepit kardus -> aksi BATAL_MISI (K-H10)."""
        p = str(teks).strip().lower()
        if p not in PERINTAH:
            h = [Hasil(p, t, '-', False, alasan='perintah tidak dikenal')]
        elif p == 'reset':
            h = [self._terapkan('lengan', p, t), self._terapkan('konveyor', p, t)]
            if not any(x.diterima for x in h):
                h = [Hasil(p, t, '-', False, alasan='tidak ada subsistem ESTOP')]
            else:
                h = [x for x in h if x.diterima]
        else:
            h = [self._terapkan('lengan' if p.startswith('lengan_') else 'konveyor', p, t, menjepit)]
        self.log += h
        return h

    def _terapkan(self, sub: str, p: str, t: float, menjepit: bool = True) -> Hasil:
        tabel = TABEL_LENGAN if sub == 'lengan' else TABEL_KONVEYOR
        dari = getattr(self, sub)
        if sub == 'lengan' and not menjepit and (dari, p) in TABEL_STOP_KOSONG:
            tabel = TABEL_STOP_KOSONG
        if (dari, p) not in tabel:
            return Hasil(p, t, sub, False, dari, dari, (), _alasan_tolak(sub, dari, p))
        ke, aksi = tabel[(dari, p)]
        setattr(self, sub, ke)
        return Hasil(p, t, sub, True, dari, ke, aksi)

    def kejadian(self, sub: str, nama: str, t: float) -> Hasil:
        """Kejadian internal dari runner; diabaikan (diterima False) bila tidak berlaku di keadaan sekarang."""
        tabel = INTERNAL_LENGAN if sub == 'lengan' else INTERNAL_KONVEYOR
        dari = getattr(self, sub)
        ke = tabel.get((dari, nama))
        h = Hasil(nama, t, sub, ke is not None, dari, ke or dari, (), '' if ke else 'tidak berlaku')
        if ke is not None:
            setattr(self, sub, ke)
            self.log.append(h)
        return h

    def menara(self) -> int:
        return menara(self.lengan)


# ------------------------------------------------------------------ interlock (bagian 3.3)
def konveyor_beku(keadaan: str) -> bool:
    """Semua kejadian konveyor ditunda (ESTOP, TAHAN)."""
    return keadaan in (ESTOP, TAHAN)


def konveyor_angkut(keadaan: str) -> bool:
    """Kubus yang sudah di sabuk diangkut (dalam perjalanan masuk, keluar ke portal)."""
    return keadaan in (JALAN, KURAS)


def boleh_lepas_kubus(keadaan: str, sabuk_kosong: bool, kolam_ada: bool, sisa_transfer: bool) -> bool:
    """Pelepasan kubus baru ke sabuk masuk: hanya JALAN, sabuk itu kosong (tidak ada kubus dalam perjalanan maupun
    di stasiun yang belum terangkat), ada kubus kolam siap, dan masih ada transfer yang memerlukannya."""
    return keadaan == JALAN and sabuk_kosong and kolam_ada and sisa_transfer


def boleh_ambil(kubus_siap: bool) -> bool:
    """Lengan mulai turun ambil hanya bila kubus siap (putar selesai + T_ENDAP), di keadaan konveyor apa pun."""
    return bool(kubus_siap)


def boleh_letak(pad_terisi: bool, keadaan_konveyor: str) -> bool:
    """Lengan mulai turun letak hanya bila pad stasiun letak bebas dan sabuk keluar tidak ESTOP."""
    return not pad_terisi and keadaan_konveyor != ESTOP


def lengan_bekerja(keadaan: str) -> bool:
    """Eksekutor boleh mengomit segmen baru (bukan ESTOP/TAHAN/SIAP_HOME)."""
    return keadaan in (JALAN, TUNGGU, BERHENTI_BERTAHAP)
