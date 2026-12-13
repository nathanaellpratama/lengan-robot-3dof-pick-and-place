"""Uji statis tahap 7A (tanpa Gazebo): identitas model gripper:=false, tool0 tetap, kemiringan
gripper/kubus, geometri gripper-kubus-lantai-kolom sepanjang lintasan pick and place, dan
perubahan inersia akibat gripper. Hasil: hasil/tahap7/7A/statis.json dan statis.md.

    ros2 run lengan_pnp uji_7a
"""
from __future__ import annotations

import json
import math
import re
import subprocess
import tempfile
from pathlib import Path

import numpy as np

from lengan_eksperimen import skenario as S
from lengan_kinematika import dinamika as D
from lengan_kinematika import kinematika as K
from lengan_kinematika import skala as SK
from lengan_kinematika import validasi as V
from lengan_pnp import gripper as GR
from lengan_pnp import tata_letak as TL

AKAR = SK.akar_hasil() / 'tahap7' / '7A'
ARG_XACRO = ['q1_awal:=0.0', 'q2_awal:=0.5', 'q3_awal:=-1.0', 'massa_beban:=0.0', f'skala:={SK.LABEL}']


# ------------------------------------------------------------------ 1. identitas model
def share(paket):
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory(paket))


def xacro(path, *arg) -> str:
    ctrl = share('lengan_kontroler') / 'config' / SK.berkas_kontroler()
    return subprocess.run(['xacro', str(path), *ARG_XACRO, f'controllers:={ctrl}', *arg],
                          check=True, capture_output=True, text=True).stdout


def ke_sdf(urdf: str) -> str:
    with tempfile.NamedTemporaryFile('w', suffix='.urdf', delete=False) as f:
        f.write(urdf)
    return subprocess.run(['gz', 'sdf', '-p', f.name], check=True, capture_output=True,
                          text=True).stdout


def tanpa_komentar(s: str) -> str:
    return re.sub(r'<!--.*?-->\s*', '', s, flags=re.S)


def uji_identitas() -> dict:
    lama = xacro(share('lengan_gazebo') / 'urdf' / 'lengan_gazebo.urdf.xacro')
    salah = xacro(share('lengan_pnp') / 'urdf' / 'lengan_pnp.urdf.xacro', 'gripper:=false')
    benar = xacro(share('lengan_pnp') / 'urdf' / 'lengan_pnp.urdf.xacro', 'gripper:=true')
    s_lama, s_salah = ke_sdf(lama), ke_sdf(salah)
    return {
        'urdf_tanpa_komentar_identik': tanpa_komentar(lama) == tanpa_komentar(salah),
        'urdf_beda_hanya_komentar': [l for l in set(lama.splitlines()) ^ set(salah.splitlines())],
        'sdf_identik_byte': s_lama == s_salah,
        'sdf_bytes': len(s_lama),
    }, benar, salah


# ------------------------------------------------------------------ 2. FK dari URDF
def _rpy(r, p, y):
    return D._Rz(y) @ D._Ry(p) @ np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)],
                                            [0, math.sin(r), math.cos(r)]])


def _rot_sumbu(a, t):
    a = np.asarray(a, float) / np.linalg.norm(a)
    Kx = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(t) * Kx + (1 - math.cos(t)) * Kx @ Kx


def fk_urdf(urdf: str, q, link: str):
    """(R, p) link di frame world, dari rantai sendi URDF (bukan dari kinematika.py)."""
    from urdf_parser_py.urdf import URDF
    rob = URDF.from_xml_string(urdf)
    nilai = dict(zip(['joint1', 'joint2', 'joint3'], q))
    rantai = rob.get_chain('world', link, links=False)
    R, p = np.eye(3), np.zeros(3)
    for nj in rantai:
        j = rob.joint_map[nj]
        o = j.origin
        Ro = _rpy(*(o.rpy if o and o.rpy else (0, 0, 0)))
        po = np.array(o.xyz if o and o.xyz else (0, 0, 0))
        p, R = p + R @ po, R @ Ro
        if j.type == 'revolute':
            R = R @ _rot_sumbu(j.axis, nilai[nj])
    return R, p


def uji_fk(benar: str, salah: str, n=300, benih=7) -> dict:
    rng = np.random.default_rng(benih)
    Q = np.column_stack([rng.uniform(*b, n) for b in K.BATAS])
    Q = np.vstack([Q, S.HOME, *pose_misi()])
    g_benar = max(np.linalg.norm(fk_urdf(benar, q, 'tool0')[1] - K.fk(q)) for q in Q)
    g_salah = max(np.linalg.norm(fk_urdf(salah, q, 'tool0')[1] - K.fk(q)) for q in Q)
    g_R = max(np.abs(fk_urdf(benar, q, 'tool0')[0] - fk_urdf(salah, q, 'tool0')[0]).max() for q in Q)
    g_G = max(np.abs(fk_urdf(benar, q, 'gripper')[0] - GR.frame_gripper(q)[0]).max() for q in Q)
    return {'n_pose': len(Q), 'galat_tool0_gripper_true_m': g_benar,
            'galat_tool0_gripper_false_m': g_salah, 'beda_orientasi_tool0_true_vs_false': g_R,
            'beda_frame_gripper_urdf_vs_python': g_G}


# ------------------------------------------------------------------ 3. kemiringan
def pose_misi():
    """q ik_aman siku atas di 7 titik pick and place (urutan titik_pnp)."""
    p, _, nama = S.titik_pnp()
    return [np.array(V.ik_aman(np.array(pi), 'atas').q) for pi in p]


def sudut_dari_tegak(R) -> float:
    """Sudut (deg) sumbu z frame R terhadap sumbu z world."""
    return math.degrees(math.acos(min(1.0, R[2, 2])))


def uji_kemiringan(benar: str) -> dict:
    qs = pose_misi()
    q_amb, q_let = qs[1], qs[4]
    out = {}
    for nama, q in (('ambil', q_amb), ('letak', q_let), ('home', S.HOME)):
        R = fk_urdf(benar, q, 'gripper')[0]
        out[f'gripper_{nama}_deg'] = math.degrees(GR.kemiringan(q))
        out[f'gripper_{nama}_dari_urdf_deg'] = sudut_dari_tegak(R)
    # kubus dicengkeram saat datar di lantai; pose relatif terhadap G dikunci saat lekat
    c0, R0 = kubus_awal()
    RG_a, oG_a = GR.frame_gripper(q_amb)
    rel_R, rel_p = RG_a.T @ R0, RG_a.T @ (c0 - oG_a)
    RG_l, oG_l = GR.frame_gripper(q_let)
    R_kubus_letak = RG_l @ rel_R
    out['kubus_ambil_deg'] = sudut_dari_tegak(R0)
    out['kubus_letak_pose_relatif_dikunci_deg'] = sudut_dari_tegak(R_kubus_letak)
    out['kubus_letak_bila_diluruskan_ke_gripper_deg'] = sudut_dari_tegak(RG_l)
    out['kubus_letak_tanpa_sudut_pasang_deg'] = math.degrees(abs((q_let[1] + q_let[2]) - (q_amb[1] + q_amb[2])))
    a = TL.SISI_KUBUS
    for nama, Rk in (('dikunci', R_kubus_letak), ('diluruskan', RG_l)):
        c = oG_l + RG_l @ rel_p if nama == 'dikunci' else None
        if c is None:   # pusat kubus diluruskan: (0, 0, -(celah + a/2)) di frame G
            c = oG_l + RG_l @ np.array([0, 0, -(SK.panjang(0.010) + a / 2)])
        sd = c + (np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]) * a / 2) @ Rk.T
        out[f'kubus_letak_{nama}_z_sudut_min_mm'] = 1e3 * sd[:, 2].min()
        out[f'kubus_letak_{nama}_xy_ke_tujuan_mm'] = 1e3 * math.hypot(c[0] - S.TUJUAN[0], c[1] - S.TUJUAN[1])
    return out


def kubus_awal():
    x, y, z, yaw = TL.pose_kubus_awal()
    return np.array([x, y, z]), D._Rz(yaw)


# ------------------------------------------------------------------ 4. geometri sepanjang lintasan
def jarak_kotak(P, c, R, h):
    L = (P - c) @ R
    d = np.abs(L) - h
    return np.linalg.norm(np.maximum(d, 0), axis=1) + np.minimum(d.max(axis=1), 0)


def jarak_gripper_kubus(q, c, Rk, langkah=None) -> float:
    """Jarak bertanda (m) gripper-kubus, dua arah (titik permukaan gripper ke kubus dan
    titik permukaan kubus ke tiap kotak gripper). Negatif = bertumpang."""
    a = TL.SISI_KUBUS
    langkah = langkah or SK.panjang(0.001)
    d1 = jarak_kotak(GR.titik_gripper_world(q, langkah), c, Rk, np.full(3, a / 2)).min()
    Pk = c + GR.titik_kotak(np.zeros(3), np.full(3, a), langkah) @ Rk.T
    RG, oG = GR.frame_gripper(q)
    d2 = min(jarak_kotak(Pk, oG + RG @ cg, RG, u / 2).min() for _, cg, u, _ in GR.kotak())
    return min(d1, d2)


def jarak_ke_kolom(P) -> float:
    """Jarak horizontal minimum titik ke kolom link1 (z <= L1) / pelat alas (z <= T_ALAS)."""
    rho = np.hypot(P[:, 0], P[:, 1])
    d = np.full(len(P), np.inf)
    m1 = P[:, 2] <= K.L1 + K.R2
    d[m1] = rho[m1] - K.R1
    m0 = P[:, 2] <= K.T_ALAS
    d[m0] = np.minimum(d[m0], rho[m0] - K.R_ALAS)
    return float(d.min())


def lintasan_kuintik():
    r = S.siapkan('pnp_kuintik')
    t = np.arange(0, r.traj.durasi + 1e-9, 0.002 * SK.faktor('waktu'))
    q, _, _ = r.traj.sampel(t)
    return t, q


def lintasan_pilz():
    qs = [S.HOME] + pose_misi()
    q = np.vstack([qa + (qb - qa) * s for qa, qb in zip(qs[:-1], qs[1:]) for s in np.linspace(0, 1, 300)])
    return np.arange(len(q)) * 1.0, q


def fase(q, q_amb, q_let):
    """Indeks lekat (akhir tiba di ambil) dan lepas (akhir tiba di letak) dari jarak ke pose."""
    i_a = int(np.where(np.linalg.norm(q - q_amb, axis=1) < 1e-9)[0][0])
    i_l = int(np.where(np.linalg.norm(q - q_let, axis=1) < 1e-9)[0][0])
    return i_a, i_l


def uji_geometri(nama, t, q, langkah_kubus=5) -> dict:
    qs = pose_misi()
    q_amb, q_let = qs[1], qs[4]
    i_a, i_l = fase(q, q_amb, q_let)
    c0, R0 = kubus_awal()
    RG_a, oG_a = GR.frame_gripper(q_amb)
    rel_R, rel_p = RG_a.T @ R0, RG_a.T @ (c0 - oG_a)
    RG_l, oG_l = GR.frame_gripper(q_let)
    c_akhir, R_akhir = oG_l + RG_l @ rel_p, RG_l @ rel_R
    a = TL.SISI_KUBUS
    sudut = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]) * a / 2
    r = dict(z_gripper_min_mm=np.inf, kolom_gripper_min_mm=np.inf, link2_gripper_min_mm=np.inf,
             gripper_kubus_sebelum_lekat_mm=np.inf, gripper_kubus_setelah_lepas_mm=np.inf,
             z_kubus_dibawa_min_mm=np.inf, kolom_kubus_dibawa_min_mm=np.inf)
    for i, qi in enumerate(q):
        Sg = GR.sudut_kotak_world(qi)
        r['z_gripper_min_mm'] = min(r['z_gripper_min_mm'], 1e3 * Sg[:, 2].min())
        if i % langkah_kubus == 0 or i in (i_a, i_l):
            Pg = GR.titik_gripper_world(qi, SK.panjang(0.004))
            r['kolom_gripper_min_mm'] = min(r['kolom_gripper_min_mm'], 1e3 * jarak_ke_kolom(Pg))
            bahu, siku = np.array([0, 0, K.L1]), K.posisi_siku(qi)
            u = siku - bahu
            s = np.clip((Pg - bahu) @ u / (u @ u), 0, 1)
            r['link2_gripper_min_mm'] = min(r['link2_gripper_min_mm'],
                                            1e3 * (np.linalg.norm(Pg - bahu - np.outer(s, u), axis=1).min() - K.R2))
            if i <= i_a:
                r['gripper_kubus_sebelum_lekat_mm'] = min(r['gripper_kubus_sebelum_lekat_mm'],
                                                          1e3 * jarak_gripper_kubus(qi, c0, R0))
            elif i <= i_l:
                RG, oG = GR.frame_gripper(qi)
                Pk = oG + RG @ rel_p + sudut @ (RG @ rel_R).T
                r['z_kubus_dibawa_min_mm'] = min(r['z_kubus_dibawa_min_mm'], 1e3 * Pk[:, 2].min())
                r['kolom_kubus_dibawa_min_mm'] = min(r['kolom_kubus_dibawa_min_mm'], 1e3 * jarak_ke_kolom(Pk))
            else:
                r['gripper_kubus_setelah_lepas_mm'] = min(r['gripper_kubus_setelah_lepas_mm'],
                                                          1e3 * jarak_gripper_kubus(qi, c_akhir, R_akhir))
    r['gripper_kubus_di_ambil_mm'] = 1e3 * jarak_gripper_kubus(q_amb, c0, R0, SK.panjang(0.0005))
    return {k: float(v) for k, v in r.items()}


# ------------------------------------------------------------------ 5. inersia
def uji_inersia() -> dict:
    t, q = lintasan_kuintik()
    qs = pose_misi()
    out = {'massa_gripper_kg': GR.massa_total()}
    for nama, qq in (('home', S.HOME), ('ambil', qs[1]), ('letak', qs[4])):
        M0 = D.matriks_inersia(qq)
        Mg = GR.matriks_inersia_gripper(qq)
        out[f'{nama}_M33'] = [M0[2, 2], M0[2, 2] + Mg[2, 2], Mg[2, 2] / M0[2, 2]]
        out[f'{nama}_M22'] = [M0[1, 1], M0[1, 1] + Mg[1, 1], Mg[1, 1] / M0[1, 1]]
        out[f'{nama}_G_gripper'] = GR.gravitasi_gripper(qq).tolist()
    idx = np.arange(0, len(q), 25)
    m33 = np.array([D.matriks_inersia(q[i])[2, 2] for i in idx])
    m33g = np.array([GR.matriks_inersia_gripper(q[i])[2, 2] for i in idx])
    m22 = np.array([D.matriks_inersia(q[i])[1, 1] for i in idx])
    m22g = np.array([GR.matriks_inersia_gripper(q[i])[1, 1] for i in idx])
    gg = np.array([GR.gravitasi_gripper(q[i]) for i in idx])
    out['pnp_M33_maks'] = [float(m33.max()), float((m33 + m33g).max())]
    out['pnp_M22_maks'] = [float(m22.max()), float((m22 + m22g).max())]
    out['pnp_tambah_M33_relatif'] = [float((m33g / m33).min()), float((m33g / m33).max())]
    out['pnp_G_gripper_maks'] = np.abs(gg).max(axis=0).tolist()
    from lengan_eksperimen import tuning as TU
    out['M_desain_gain'] = TU.inersia_lintasan()[0].tolist()
    return out


# ------------------------------------------------------------------ laporan
def main(argv=None):
    AKAR.mkdir(parents=True, exist_ok=True)
    idn, benar, salah = uji_identitas()
    hasil = {'identitas': idn, 'fk': uji_fk(benar, salah), 'kemiringan': uji_kemiringan(benar),
             'geometri_kuintik': uji_geometri('kuintik', *lintasan_kuintik()),
             'geometri_pilz': uji_geometri('pilz', *lintasan_pilz()),
             'inersia': uji_inersia()}
    (AKAR / 'statis.json').write_text(json.dumps(hasil, indent=2))
    L = ['# Tahap 7A: uji statis (tanpa Gazebo)', '']
    for bag, isi in hasil.items():
        L += [f'## {bag}', '', '| besaran | nilai |', '|---|---|']
        for k, v in isi.items():
            if isinstance(v, float):
                v = f'{v:.6g}'
            elif isinstance(v, list):
                v = ', '.join(f'{x:.6g}' if isinstance(x, float) else str(x) for x in v) or '(kosong)'
            L.append(f'| {k} | {v} |')
        L.append('')
    (AKAR / 'statis.md').write_text('\n'.join(L))
    print('\n'.join(L))
    ok = (idn['urdf_tanpa_komentar_identik'] and idn['sdf_identik_byte']
          and hasil['fk']['galat_tool0_gripper_true_m'] < 1e-12)
    print('IDENTITAS + FK:', 'LULUS' if ok else 'GAGAL')
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
