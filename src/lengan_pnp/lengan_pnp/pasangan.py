"""Tahap 7: pasangan (objek, tujuan), referensi kuintik, dan kriteria K1 (sebelum run, tanpa Gazebo).

Aturan pasangan (rancangan tahap 7 + revisi A, skala s):
    - kemiringan sumbu gripper |phi(rho)| <= 3 deg di objek dan di tujuan
      (phi = q2 + q3 - theta_ref pada z_tool0 = 0.04 s, IK siku atas), sehingga
      rho kira-kira [0.244, 0.261] s
    - selisih kemiringan ambil-letak <= 2 deg
    - azimut objek dan tujuan di [-pi/2, pi/2], beda azimut >= 0.4 rad
    - lolos K1; pasangan yang gugur diganti dan jumlahnya dicatat
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass

import numpy as np

from lengan_eksperimen import skenario as S
from lengan_kinematika import kinematika as K
from lengan_kinematika import skala as SK
from lengan_kinematika import trajektori as T
from lengan_kinematika import validasi as V
from lengan_pnp import gripper as GR
from lengan_pnp import misi as MI
from lengan_pnp import tata_letak as TL
from lengan_pnp import uji_7a as U7

_p = SK.panjang
Z_ALAT = S.OBJEK[2]                     # z tool0 di ambil/letak (0.04 s)
PHI_MAKS = math.radians(3.0)
SELISIH_MAKS = math.radians(2.0)
BEDA_AZIMUT_MIN = 0.4
AZIMUT = (-math.pi / 2, math.pi / 2)
# ambang K1 (jarak x s); lihat docs/skala4_kriteria_tahap7.md
K1_CELAH_LINK_OBJEK = _p(2e-3)          # link2/link3 (badan) ke objek, sebelum lekat dan setelah lepas
K1_CELAH_GRIPPER_OBJEK = _p(1e-3)       # gripper (telapak/jari) ke objek, sebelum lekat dan setelah lepas
K1_GRIPPER_LANTAI = _p(2e-3)
K1_GRIPPER_LINK2 = _p(2e-3)
K1_KOLOM = _p(10e-3)                    # gripper dan objek dibawa ke kolom/alas
K1_SUDUT_OBJEK_Z = -_p(1e-3)            # sudut objek dibawa, z minimum


@dataclass
class Pasangan:
    nama: str
    objek: tuple                       # (x, y, z_tool0)
    tujuan: tuple

    def ke_dict(self):
        return asdict(self)


def kemiringan_rho(rho: float) -> float:
    q = V.ik_aman(np.array([rho, 0.0, Z_ALAT]), 'atas').q
    return GR.kemiringan(q)


def rentang_rho() -> tuple[float, float]:
    """rho dengan |phi| <= PHI_MAKS (phi turun monoton terhadap rho di sekitar rho_ref)."""
    def cari(target, a, b):
        fa = kemiringan_rho(a) - target
        for _ in range(60):
            m = 0.5 * (a + b)
            fm = kemiringan_rho(m) - target
            if (fm > 0) == (fa > 0):
                a, fa = m, fm
            else:
                b = m
        return 0.5 * (a + b)
    lo, hi = _p(0.22), _p(0.28)
    return cari(PHI_MAKS, lo, hi), cari(-PHI_MAKS, lo, hi)


def titik(rho, az):
    return (rho * math.cos(az), rho * math.sin(az), Z_ALAT)


def bangkitkan(benih: int, n: int, awalan: str, k1=None) -> tuple[list[Pasangan], dict]:
    """n pasangan lolos K1 dari generator numpy benih tetap. `k1(p)` -> (lolos, info)."""
    g = np.random.default_rng(benih)
    lo, hi = rentang_rho()
    out, gugur, dicoba = [], [], 0
    while len(out) < n:
        dicoba += 1
        ro, ao = g.uniform(lo, hi), g.uniform(*AZIMUT)
        rt, at = g.uniform(lo, hi), g.uniform(*AZIMUT)
        if abs(at - ao) < BEDA_AZIMUT_MIN:
            gugur.append({'alasan': 'beda azimut', 'rho': [ro, rt], 'az': [ao, at]})
            continue
        if abs(kemiringan_rho(ro) - kemiringan_rho(rt)) > SELISIH_MAKS:
            gugur.append({'alasan': 'selisih kemiringan', 'rho': [ro, rt], 'az': [ao, at]})
            continue
        p = Pasangan(f'{awalan}{len(out) + 1:02d}', titik(ro, ao), titik(rt, at))
        if k1 is not None:
            ok, info = k1(p)
            if not ok:
                gugur.append({'alasan': 'K1', 'rho': [ro, rt], 'az': [ao, at], 'info': info})
                continue
        out.append(p)
    return out, {'benih': benih, 'dicoba': dicoba, 'gugur': gugur, 'rentang_rho': [lo, hi]}


def rencana(p: Pasangan, beban: float) -> S.Rencana:
    """Referensi kuintik tahap 4-5 (ik_aman siku atas, via point sama) untuk pasangan p."""
    return S._siapkan(f'pnp_{p.nama}', dict(jenis='pnp', profil='kuintik', objek=p.objek,
                                            tujuan=p.tujuan), beban)


def dunia(p: Pasangan, r: S.Rencana, massa: float, t_lekat: float = MI.T_LEKAT) -> MI.Dunia:
    """Objek + jadwal lekat/lepas; massa 0 = tanpa objek (tanpa kejadian)."""
    d = MI.Dunia([], [], MI.visual_meja(p.objek, p.tujuan))
    if massa > 0:
        d.objek = [MI.Objek('kubus', massa, p.objek[0], p.objek[1])]
        ta = next(h.t_tiba for h in r.henti if h.nama == 'ambil')
        tl = next(h.t_tiba for h in r.henti if h.nama == 'letak')
        d.kejadian = [MI.Kejadian('lekat', 'kubus', ta + t_lekat + MI.OFFSET_T, x=p.objek[0], y=p.objek[1]),
                      MI.Kejadian('lepas', 'kubus', tl + t_lekat + MI.OFFSET_T)]
    return d


def geometri(p: Pasangan, r: S.Rencana, dt=None) -> dict:
    """Cek geometri K1 sepanjang referensi: gripper vs lantai/kolom/link2, gripper/link vs objek
    sebelum lekat dan setelah lepas, objek dibawa (pose relatif dikunci di pose ambil nominal)."""
    dt = dt or 0.004 * SK.faktor('waktu')
    t = np.arange(0, r.traj.durasi + 1e-9, dt)
    q, _, _ = r.traj.sampel(t)
    t_amb = next(h.t_tiba for h in r.henti if h.nama == 'ambil') - S.T_MULAI
    t_let = next(h.t_tiba for h in r.henti if h.nama == 'letak') - S.T_MULAI
    q_amb, _, _ = r.traj.sampel(np.array([t_amb]))
    q_let, _, _ = r.traj.sampel(np.array([t_let]))
    q_amb, q_let = q_amb[0], q_let[0]
    a = TL.SISI_KUBUS
    c0 = np.array([p.objek[0], p.objek[1], a / 2])
    R0 = U7.D._Rz(TL.yaw_titik(p.objek))
    RG_a, oG_a = GR.frame_gripper(q_amb)
    rel_R, rel_p = RG_a.T @ R0, RG_a.T @ (c0 - oG_a)
    RG_l, oG_l = GR.frame_gripper(q_let)
    c1, R1 = oG_l + RG_l @ rel_p, RG_l @ rel_R
    sudut = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]) * a / 2
    r_ = dict(z_gripper_min=np.inf, kolom_gripper_min=np.inf, link2_gripper_min=np.inf,
              gripper_objek_sebelum=np.inf, gripper_objek_sesudah=np.inf,
              link_objek_sebelum=np.inf, link_objek_sesudah=np.inf,
              z_objek_dibawa_min=np.inf, kolom_objek_dibawa_min=np.inf)

    def link_objek(qi, c, R):
        """Jarak permukaan silinder link2/link3 (sesuai URDF: silinder berujung datar) ke kubus."""
        bahu, siku, ujung = np.array([0, 0, K.L1]), K.posisi_siku(qi), K.fk(qi)
        d = np.inf
        sud = np.linspace(0, 2 * np.pi, 36, endpoint=False)
        for pa, pb, rr in ((bahu, siku, K.R2), (siku, ujung, K.R3)):
            u = (pb - pa) / np.linalg.norm(pb - pa)
            e1 = np.cross(u, [0, 0, 1.0])
            e1 = e1 / np.linalg.norm(e1) if np.linalg.norm(e1) > 1e-9 else np.array([1.0, 0, 0])
            e2 = np.cross(u, e1)
            ling = np.cos(sud)[:, None] * e1 + np.sin(sud)[:, None] * e2
            s_ = np.linspace(0, 1, 80)[:, None, None]
            P = [(pa + s_ * (pb - pa) + rr * ling).reshape(-1, 3)]
            for fr in (0.25, 0.5, 0.75, 1.0):        # tutup ujung (cakram) di pb
                P.append(pb + fr * rr * ling)
            d = min(d, float(U7.jarak_kotak(np.vstack(P), c, R, np.full(3, a / 2)).min()))
        return d

    for i, ti in enumerate(t):
        qi = q[i]
        Sg = GR.sudut_kotak_world(qi)
        r_['z_gripper_min'] = min(r_['z_gripper_min'], Sg[:, 2].min())
        dekat_ambil = abs(ti - t_amb) < 1.5 and ti <= t_amb + 1e-9
        dekat_letak = ti >= t_let - 1e-9 and ti <= t_let + 1.5
        if i % 5 and not (dekat_ambil or dekat_letak):
            continue
        Pg = GR.titik_gripper_world(qi, _p(0.004))
        r_['kolom_gripper_min'] = min(r_['kolom_gripper_min'], U7.jarak_ke_kolom(Pg))
        bahu, siku = np.array([0, 0, K.L1]), K.posisi_siku(qi)
        u = siku - bahu
        s = np.clip((Pg - bahu) @ u / (u @ u), 0, 1)
        r_['link2_gripper_min'] = min(r_['link2_gripper_min'],
                                      np.linalg.norm(Pg - bahu - np.outer(s, u), axis=1).min() - K.R2)
        if ti <= t_amb + 1e-9:
            if dekat_ambil:
                r_['gripper_objek_sebelum'] = min(r_['gripper_objek_sebelum'], U7.jarak_gripper_kubus(qi, c0, R0))
            r_['link_objek_sebelum'] = min(r_['link_objek_sebelum'], link_objek(qi, c0, R0))
        elif ti <= t_let + 1e-9:
            RG, oG = GR.frame_gripper(qi)
            Pk = oG + RG @ rel_p + sudut @ (RG @ rel_R).T
            r_['z_objek_dibawa_min'] = min(r_['z_objek_dibawa_min'], Pk[:, 2].min())
            r_['kolom_objek_dibawa_min'] = min(r_['kolom_objek_dibawa_min'], U7.jarak_ke_kolom(Pk))
        else:
            if dekat_letak:
                r_['gripper_objek_sesudah'] = min(r_['gripper_objek_sesudah'], U7.jarak_gripper_kubus(qi, c1, R1))
            r_['link_objek_sesudah'] = min(r_['link_objek_sesudah'], link_objek(qi, c1, R1))
    r_ = {k: float(v) for k, v in r_.items()}
    r_['phi_ambil_deg'] = math.degrees(GR.kemiringan(q_amb))
    r_['phi_letak_deg'] = math.degrees(GR.kemiringan(q_let))
    r_['miring_objek_letak_deg'] = U7.sudut_dari_tegak(R1)
    r_['xy_objek_letak_ke_tujuan'] = float(math.hypot(c1[0] - p.tujuan[0], c1[1] - p.tujuan[1]))
    return r_


def cek_k1(p: Pasangan, massa: float = SK.massa(0.2)) -> tuple[bool, dict]:
    """K1: referensi aman (validasi_lintasan, beban = massa objek + gripper) + geometri objek/gripper."""
    try:
        r = rencana(p, massa + GR.massa_total())
    except (V.TabrakanFisik, K.IKError) as e:
        return False, {'lintasan': str(e)}
    g = geometri(p, r)
    syarat = {
        'gripper_lantai': g['z_gripper_min'] >= K1_GRIPPER_LANTAI,
        'gripper_kolom': g['kolom_gripper_min'] >= K1_KOLOM,
        'gripper_link2': g['link2_gripper_min'] >= K1_GRIPPER_LINK2,
        'gripper_objek': min(g['gripper_objek_sebelum'], g['gripper_objek_sesudah']) >= K1_CELAH_GRIPPER_OBJEK,
        'link_objek': min(g['link_objek_sebelum'], g['link_objek_sesudah']) >= K1_CELAH_LINK_OBJEK,
        'objek_dibawa_z': g['z_objek_dibawa_min'] >= K1_SUDUT_OBJEK_Z,
        'objek_dibawa_kolom': g['kolom_objek_dibawa_min'] >= K1_KOLOM,
    }
    return all(syarat.values()), {'syarat': syarat, 'geometri': g, 'validasi': r.validasi}
