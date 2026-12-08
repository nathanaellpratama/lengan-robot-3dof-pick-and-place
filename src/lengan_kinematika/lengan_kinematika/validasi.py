"""Validasi fisik konfigurasi lengan: lantai dan tabrakan dengan kolom/alas.

Dipisah dari kinematika.py supaya uji matematika IK (FK -> IK -> FK) tetap bisa
dijalankan pada seluruh ruang sendi, termasuk pose yang secara fisik menembus lantai.

Model geometri (sama dengan Xacro):
    lantai          bidang z = 0
    alas            silinder tegak jari-jari R_ALAS, z dalam [0, T_ALAS]
    kolom (link1)   silinder tegak jari-jari R1, z dalam [0, L1]
    link2           silinder jari-jari R2 dari bahu ke siku (tutup datar)
    link3           silinder jari-jari R3 dari siku ke ujung (tutup datar)

Pasangan link yang bersebelahan (kolom-link2, link2-link3) tidak dicek, karena
silinder sederhana yang bertemu di satu sumbu sendi selalu tumpang-tindih di dekat
sendinya. Ini sama dengan matriks "allowed collision" pada MoveIt.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from lengan_kinematika import kinematika as K

Z_LANTAI = 0.0
TOL = 1e-9  # m, agar galat pembulatan (mis. z = -1e-17) tidak dihitung tabrakan


@dataclass
class HasilValidasi:
    z_min: dict[str, float]          # titik terendah: ujung, siku, link2, link3 (m)
    celah_kolom: float               # celah permukaan link3 ke kolom link1 (m), < 0 = tembus
    celah_alas: float                # celah permukaan link3 ke pelat alas (m)
    pelanggaran: list[str] = field(default_factory=list)

    @property
    def aman(self) -> bool:
        return not self.pelanggaran

    def __str__(self):
        return 'aman' if self.aman else '; '.join(self.pelanggaran)


class TabrakanFisik(K.IKError):
    """Target terjangkau dan dalam batas sendi, tetapi semua solusinya menabrak."""


# ---------------------------------------------------------------- geometri dasar

def titik_link(q):
    """Titik bahu, siku, dan ujung lengan (world)."""
    bahu = np.array([0.0, 0.0, K.L1])
    return bahu, K.posisi_siku(q), K.fk(q)


def z_terendah_silinder(a, b, r: float) -> float:
    """z terendah silinder bertutup datar dengan sumbu dari a ke b dan jari-jari r.

    Titik terendah ada di tepi salah satu tutup: tutup berupa cakram tegak lurus
    sumbu u, dan z terendah cakram = z_pusat - r * sqrt(1 - u_z^2).
    """
    a, b = np.asarray(a, float), np.asarray(b, float)
    u = (b - a) / np.linalg.norm(b - a)
    return float(min(a[2], b[2]) - r * math.sqrt(max(0.0, 1.0 - u[2] ** 2)))


def jarak_titik_silinder_tegak(p, R: float, H: float) -> float:
    """Jarak titik p ke silinder pejal tegak (sumbu z, jari-jari R, z dalam [0, H])."""
    d_rho = max(math.hypot(p[0], p[1]) - R, 0.0)
    d_z = max(p[2] - H, -p[2], 0.0)
    return math.hypot(d_rho, d_z)


def jarak_segmen_silinder_tegak(a, b, R: float, H: float, iterasi: int = 80) -> float:
    """Jarak minimum segmen a-b ke silinder pejal tegak.

    Jarak ke himpunan konveks adalah fungsi konveks, sehingga di sepanjang segmen
    fungsinya unimodal dan minimumnya bisa dicari dengan golden-section search.
    """
    a, b = np.asarray(a, float), np.asarray(b, float)
    f = lambda t: jarak_titik_silinder_tegak(a + t * (b - a), R, H)  # noqa: E731
    g = (math.sqrt(5) - 1) / 2
    lo, hi = 0.0, 1.0
    x1, x2 = hi - g * (hi - lo), lo + g * (hi - lo)
    f1, f2 = f(x1), f(x2)
    for _ in range(iterasi):
        if f1 <= f2:
            hi, x2, f2 = x2, x1, f1
            x1 = hi - g * (hi - lo)
            f1 = f(x1)
        else:
            lo, x1, f1 = x1, x2, f2
            x2 = lo + g * (hi - lo)
            f2 = f(x2)
    return min(f(0.0), f(1.0), f1, f2)


# ---------------------------------------------------------------- pengecekan

def cek_lantai(q, margin: float = 0.0) -> tuple[dict[str, float], list[str]]:
    """z terendah ujung, siku, badan link2, badan link3 (radius diperhitungkan)."""
    bahu, siku, ujung = titik_link(q)
    z = {
        'ujung': float(ujung[2]),
        'siku': float(siku[2]),
        'link2': z_terendah_silinder(bahu, siku, K.R2),
        'link3': z_terendah_silinder(siku, ujung, K.R3),
    }
    pel = [f'{nama} menembus lantai (z terendah {nilai * 1000:+.1f} mm)'
           for nama, nilai in z.items() if nilai < Z_LANTAI + margin - TOL]
    return z, pel


def cek_tabrakan_kolom(q, margin: float = 0.0) -> tuple[float, float, list[str]]:
    """Celah link3 ke kolom link1 dan ke pelat alas.

    link3 dimodelkan sebagai kapsul (segmen + jari-jari R3). Kapsul sedikit lebih
    besar dari silinder bertutup datar di kedua ujungnya (maks. R3 = 15 mm), jadi
    pengecekan ini konservatif: tidak pernah melewatkan tabrakan, tetapi bisa
    menolak pose yang sebenarnya masih lolos tipis.
    """
    _, siku, ujung = titik_link(q)
    celah_kolom = jarak_segmen_silinder_tegak(siku, ujung, K.R1, K.L1) - K.R3
    celah_alas = jarak_segmen_silinder_tegak(siku, ujung, K.R_ALAS, K.T_ALAS) - K.R3
    pel = []
    if celah_kolom < margin - TOL:
        pel.append(f'link3 menabrak kolom link1 (celah {celah_kolom * 1000:+.1f} mm)')
    if celah_alas < margin - TOL:
        pel.append(f'link3 menabrak pelat alas (celah {celah_alas * 1000:+.1f} mm)')
    return celah_kolom, celah_alas, pel


def validasi(q, margin: float = 0.0) -> HasilValidasi:
    """Gabungan cek_lantai dan cek_tabrakan_kolom. margin = jarak aman minimum (m)."""
    z, pel_lantai = cek_lantai(q, margin)
    celah_kolom, celah_alas, pel_kolom = cek_tabrakan_kolom(q, margin)
    return HasilValidasi(z, celah_kolom, celah_alas, pel_lantai + pel_kolom)


def ik_aman(p, siku: str = 'atas', q_ref=None, margin: float = 0.0) -> K.SolusiIK:
    """Seperti kinematika.ik(), tetapi hanya memilih solusi yang lolos validasi fisik.

    Raise DiLuarJangkauan / DiLuarBatasSendi (dari kinematika.ik) atau TabrakanFisik.
    """
    K.ik(p, siku, q_ref)  # memunculkan error jangkauan/batas sendi bila ada
    semua = K.ik_semua(p, q_ref[0] if q_ref is not None else 0.0)
    valid = [s for s in semua if s.dalam_batas]
    hasil = {s: validasi(s.q, margin) for s in valid}
    aman = [s for s in valid if hasil[s].aman]
    if not aman:
        detail = '; '.join(f'{s.bahu}/{s.siku}: {hasil[s]}' for s in valid)
        raise TabrakanFisik(f'semua solusi dalam batas sendi menabrak: {detail}')
    return K.pilih_solusi(aman, siku, q_ref)
