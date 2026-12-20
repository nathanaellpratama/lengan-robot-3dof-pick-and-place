"""Analisis run mode produksi (docs/produksi_rancangan.md bagian 10, kriteria b-f; K1-K7 per transfer).

    ros2 run lengan_pnp analisis_produksi <folder> [<folder> ...]

Masukan (folder hasil/skala<s>/produksi/<label>/): run1_log.f64 (log kontroler, 36 kolom float64),
run1_pose.csv, run1_kejadian.csv, rencana.json, rencana_akhir.json, status.json, rtf.csv,
siklus_runtime.csv. Keluaran: analisis.json dan siklus.csv (satu baris per transfer).
"""
from __future__ import annotations

import csv
import json
import math
import os
import sys
from multiprocessing import get_context
from pathlib import Path

import numpy as np

from lengan_eksperimen import metrik as M
from lengan_kinematika import kinematika as K
from lengan_kinematika import skala as SK
from lengan_kinematika import validasi as V
from lengan_pnp import antar_misi as AM
from lengan_pnp import konveyor as KV
from lengan_pnp import kriteria as KR
from lengan_pnp import misi as MI
from lengan_pnp import uji_7b as U

NK = len(M.KOLOM)
LANGKAH_CEK = 5                # tiap 5 ms (q terukur): validasi K4 dan jarak rintangan (d)
JENDELA_RTF = 60.0             # s waktu dinding
_p = SK.panjang


def muat_log(folder: Path) -> np.ndarray:
    f = folder / 'run1_log.f64'
    n = f.stat().st_size // (8 * NK)
    return np.memmap(f, dtype=np.float64, mode='r', shape=(n, NK))


def muat_pose(f: Path):
    kepala = f.open().readline().strip().split(',')
    with f.open('rb') as b:
        n_baris = sum(blok.count(b'\n') for blok in iter(lambda: b.read(1 << 24), b''))
    data = np.loadtxt(f, delimiter=',', skiprows=1, max_rows=max(n_baris - 1, 0), ndmin=2)
    return kepala, data


def fk_banyak(q: np.ndarray) -> np.ndarray:
    """FK tervektor (sama dengan kinematika.fk; diuji di test_produksi)."""
    q1, q2, q3 = q[:, 0], q[:, 1], q[:, 2]
    r = K.L2 * np.cos(q2) + K.L3 * np.cos(q2 + q3)
    return np.column_stack([r * np.cos(q1), r * np.sin(q1), K.L1 + K.L2 * np.sin(q2) + K.L3 * np.sin(q2 + q3)])


def _celah_potong(qs: np.ndarray) -> np.ndarray:
    kotak = AM.kotak_rintangan()
    out = np.empty((len(qs), 2))
    for i, q in enumerate(qs):
        c = AM.celah_pose(q, kotak=kotak)
        out[i] = c['link'], c['gripper']
    return out


def _validasi_potong(qs: np.ndarray) -> np.ndarray:
    return np.array([V.validasi(q).aman for q in qs], dtype=bool)


def paralel(fungsi, q: np.ndarray, proses: int) -> np.ndarray:
    potong = np.array_split(q, max(1, min(len(q) // 2000, proses * 4)))
    with get_context('spawn').Pool(proses) as pool:
        return np.concatenate(pool.map(fungsi, potong))


def sudut_objek_world(kp, pose, nm) -> np.ndarray:
    """(n, 8, 3) sudut kubus fisik dari pose plugin."""
    po = np.column_stack([U.kolom(kp, pose, f'{nm}_{k}') for k in 'xyz'])
    qw, qx, qy, qz = (U.kolom(kp, pose, f'{nm}_q{k}') for k in 'wxyz')
    R = np.empty((len(qw), 3, 3))
    R[:, 0, 0] = 1 - 2 * (qy**2 + qz**2); R[:, 0, 1] = 2 * (qx * qy - qz * qw); R[:, 0, 2] = 2 * (qx * qz + qy * qw)
    R[:, 1, 0] = 2 * (qx * qy + qz * qw); R[:, 1, 1] = 1 - 2 * (qx**2 + qz**2); R[:, 1, 2] = 2 * (qy * qz - qx * qw)
    R[:, 2, 0] = 2 * (qx * qz - qy * qw); R[:, 2, 1] = 2 * (qy * qz + qx * qw); R[:, 2, 2] = 1 - 2 * (qx**2 + qy**2)
    return po[:, None, :] + np.einsum('nij,kj->nki', R, AM.SUDUT_KUBUS)


def jendela_rtf(rtf_csv: Path, dinding_kirim: float) -> dict:
    d = np.genfromtxt(rtf_csv, delimiter=',', names=True)
    if d.size < 3:
        return {'jendela': []}
    w, ts, rss = d['dinding_s'], d['t_kontroler'], d['rss_gz_mb']
    ok = ts > 0
    w, ts, rss = w[ok], ts[ok], rss[ok]
    jendela = []
    a = dinding_kirim
    while a + JENDELA_RTF <= w[-1] + 1e-9:
        b = a + JENDELA_RTF
        jendela.append(float((np.interp(b, w, ts) - np.interp(a, w, ts)) / JENDELA_RTF))
        a = b
    m_rss = ~np.isnan(rss)
    out = {'jendela': jendela, 'dinding_kirim_s': dinding_kirim}
    if len(jendela) >= 5:
        out['rtf_menit5'] = jendela[4]
        out['rtf_terakhir'] = jendela[-1]
        out['rasio'] = jendela[-1] / jendela[4]
    if m_rss.any():
        wr, rr = w[m_rss], rss[m_rss]
        out['rss_mb'] = {'t_dinding': wr.tolist(), 'mb': rr.tolist()}
        t5 = dinding_kirim + 5 * JENDELA_RTF
        if wr[-1] >= t5:
            out['rss_menit5_mb'] = float(rr[np.argmin(np.abs(wr - t5))])
            out['rss_akhir_mb'] = float(rr[-1])
            out['rss_rasio'] = out['rss_akhir_mb'] / out['rss_menit5_mb']
    return out


def analisis(folder: Path, proses: int = 8) -> dict:
    folder = Path(folder)
    st = json.loads((folder / 'status.json').read_text())
    info = json.loads((folder / 'rencana.json').read_text())
    ra = json.loads((folder / 'rencana_akhir.json').read_text())
    off = MI.OFFSET_T
    log = muat_log(folder)
    t = np.array(log[:, M.IDX['t']])
    q = np.array(M.kolom(log, 'q'))
    qr = np.array(M.kolom(log, 'qr'))
    qd = np.array(M.kolom(log, 'qd'))
    del log
    kp, pose = muat_pose(folder / 'run1_pose.csv')
    ts = U.kolom(kp, pose, 't_sim')
    tk = ts - off
    it = U.kolom(kp, pose, 'iterasi')
    kj = MI.baca_kejadian(folder / 'run1_kejadian.csv')
    kubus = sorted({c[:-6] for c in kp if c.endswith('_lekat')})
    out = {'label': info['label'], 'kontroler': info['kontroler'], 'massa': info['massa'], 'n_rencana': info['n'],
           'kecepatan': info['kecepatan'], 'faktor': info['faktor'], 'catatan': info['catatan'],
           'kode_keluar': st['kode'], 'potong': st.get('potong'), 'coba_ulang': st.get('coba_ulang'),
           'baris_log': int(len(t)), 'baris_pose': int(len(ts)), 'waktu_dinding_s': st.get('dinding_s')}
    # ---------------------------------------------------------------- q terukur tiap 5 ms
    sel = slice(0, len(q), LANGKAH_CEK)
    aman_v = paralel(_validasi_potong, q[sel], proses)
    celah = paralel(_celah_potong, q[sel], proses)
    t5 = t[sel]
    # ---------------------------------------------------------------- per transfer
    tr_all = ra['transfer']
    t_akhir_log = float(t[-1]) if len(t) else 0.0
    t_potong = (st.get('potong') or {}).get('t_potong')
    baris = []
    dipetakan = set()
    p_ukur = fk_banyak(q)
    e_ujung = np.linalg.norm(p_ukur - fk_banyak(qr), axis=1)
    h_obj = KV.H_SABUK + MI.A / 2
    t_turun, t_c = {}, 2.0
    for sg in ra['segmen']:
        if sg['label'].startswith('turun_ambil_'):
            t_turun.setdefault(int(sg['label'].rsplit('_', 1)[1]), t_c)
        t_c += sg['durasi']
    dibatalkan = []
    for tr in tr_all:
        if t_potong is not None and tr['t_naik_letak'] > t_potong + 1e-9:
            if tr['t_mulai_siklus'] < t_potong - 1e-9:
                # transfer yang sudah mulai lalu dipotong berhenti bersih: dicatat, tidak berhasil
                nm = tr['kubus']
                lek = [(i, x) for i, x in enumerate(kj) if x['jenis'] == 'lekat' and x['objek'] == nm
                       and tr['t_mulai_siklus'] + off <= x['t_jadwal'] <= tr['t_naik_ambil'] + off]
                dipetakan |= {i for i, _ in lek}
                dibatalkan.append({'k': tr['k'], 'kubus': nm, 'dari': tr['masuk'], 'ke': tr['keluar'],
                                   'lekat_percobaan': len(lek), 'lekat_gagal': sum(not x['berhasil'] for _, x in lek),
                                   'K2': bool(lek and lek[-1][1]['berhasil']), 'status': 'dibatalkan'})
            break
        if tr['t_naik_letak'] + 0.1 > t_akhir_log:
            break
        nm = tr['kubus']
        s = {'k': tr['k'], 'kubus': nm, 'dari': tr['masuk'], 'ke': tr['keluar']}
        lek = [(i, x) for i, x in enumerate(kj) if x['jenis'] == 'lekat' and x['objek'] == nm
               and tr['t_mulai_siklus'] + off <= x['t_jadwal'] <= tr['t_naik_ambil'] + off]
        lep = [(i, x) for i, x in enumerate(kj) if x['jenis'] == 'lepas' and x['objek'] == nm
               and abs(x['t_jadwal'] - tr['t_lepas'] - off) < 1e-6]
        cek = [(i, x) for i, x in enumerate(kj) if x['jenis'] == 'cek_letak' and x['objek'] == nm
               and abs(x['t_jadwal'] - tr['t_cek_letak'] - off) < 1e-6]
        dipetakan |= {i for i, _ in lek + lep + cek}
        s['lekat_percobaan'] = len(lek)
        s['lekat_gagal'] = sum(not x['berhasil'] for _, x in lek)
        s['K2'] = bool(lek and lek[-1][1]['berhasil'])
        s['cek_letak'] = bool(cek and cek[-1][1]['berhasil'])
        s['cek_letak_xy_mm'] = 1e3 * cek[-1][1]['jarak'] if cek else None
        po = np.column_stack([U.kolom(kp, pose, f'{nm}_{k}') for k in 'xyz'])
        lekc = U.kolom(kp, pose, f'{nm}_lekat') > 0.5
        if s['K2'] and lep:
            it_a, it_l = lek[-1][1]['iterasi'], lep[-1][1]['iterasi']
            harus = (it >= it_a) & (it < it_l)
            rel = U.rel_tool(kp, pose, nm)[harus]
            s['rel_berubah_maks_mm'] = float(1e3 * np.linalg.norm(rel - rel[0], axis=1).max())
            s['K3'] = bool(lekc[harus].all() and s['rel_berubah_maks_mm'] <= 1e3 * KR.K3_REL_MAKS)
            t_lekat_ok = lek[-1][1]['t_jadwal'] - off
        else:
            s['K3'] = False
            t_lekat_ok = tr['t_naik_ambil']
        # jatuh: lekat 1 -> 0 di luar langkah lepas
        turun = np.where(lekc[:-1] & ~lekc[1:])[0] + 1
        it_lepas = np.array(sorted(x['iterasi'] for x in kj if x['jenis'] == 'lepas' and x['objek'] == nm))
        w_tr = (tk >= tr['t_mulai_siklus']) & (tk <= tr['t_naik_letak'])
        # baris pose ditulis tiap pose_setiap langkah: lepas sah bila ada kejadian lepas di (it[j-1], it[j]]
        s['jatuh'] = int(sum(1 for j in turun if w_tr[j] and not ((it_lepas > it[j - 1]) & (it_lepas <= it[j])).any()))
        # K4: validasi q terukur dalam transfer; geser sebelum lekat; geser setelah lepas + 0.3 s
        w5 = (t5 >= tr['t_mulai_siklus']) & (t5 <= tr['t_naik_letak'])
        s['validasi_gagal_tiap5ms'] = int((~aman_v[w5]).sum())
        # sejak lengan mulai turun ke stasiun ambil (sebelumnya lengan tidak dapat menyentuh kubus; X7)
        w_seb = (tk >= t_turun[tr['k']]) & (tk < t_lekat_ok)
        s['geser_sebelum_lekat_mm'] = float(1e3 * np.linalg.norm(po[w_seb] - po[w_seb][0], axis=1).max()) \
            if w_seb.any() else float('nan')
        w_ses = (tk >= tr['t_lepas'] + KR.K4_TUNDA_SESUDAH) & (tk < tr['t_naik_letak'])
        s['geser_setelah_lepas_mm'] = float(1e3 * np.linalg.norm(po[w_ses] - po[w_ses][0], axis=1).max()) \
            if w_ses.any() else float('nan')
        s['K4'] = bool(s['validasi_gagal_tiap5ms'] == 0 and s['geser_sebelum_lekat_mm'] <= 1e3 * KR.K4_GESER_SEBELUM
                       and s['geser_setelah_lepas_mm'] <= 1e3 * KR.K4_GESER_SESUDAH and s['jatuh'] == 0)
        # K5 versi konveyor
        sx, sy = KV.stasiun(tr['keluar'])
        w = (tk >= tr['t_naik_letak'] - 0.2) & (tk < tr['t_naik_letak'])
        pa = po[w].mean(axis=0)
        s['letak_xy_mm'] = float(1e3 * math.hypot(pa[0] - sx, pa[1] - sy))
        s['letak_z_mm'] = float(1e3 * (pa[2] - h_obj))
        s['K5'] = bool(s['letak_xy_mm'] <= 1e3 * KR.K5_XY and abs(s['letak_z_mm']) <= 1e3 * KR.K5_Z)
        s['miring_letak_deg'] = float(U.miring_objek(kp, pose, nm)[w].mean())
        # galat ujung
        for nama_k, tkk in (('lekat', t_lekat_ok), ('lepas', tr['t_lepas'])):
            s[f'galat_ujung_saat_{nama_k}_mm'] = float(1e3 * e_ujung[int(np.argmin(np.abs(t - tkk)))])
        wt = (t >= tr['t_mulai_siklus']) & (t <= tr['t_naik_letak'])
        s['galat_ujung_maks_mm'] = float(1e3 * e_ujung[wt].max())
        s['rmse_ujung_mm'] = float(1e3 * np.sqrt((e_ujung[wt] ** 2).mean()))
        s['t_mulai'] = tr['t_mulai_siklus']
        s['t_selesai'] = tr['t_naik_letak']
        s['K1'] = bool(info['periksa']['aman'])
        s['berhasil'] = bool(s['K1'] and s['K2'] and s['K3'] and s['K4'] and s['K5'])
        baris.append(s)
    for a, b in zip(baris, baris[1:]):
        b['waktu_siklus_s'] = b['t_selesai'] - a['t_selesai']
    if baris:
        baris[0]['waktu_siklus_s'] = baris[0]['t_selesai'] - 2.0
    # ---------------------------------------------------------------- K6, K7
    ma = t >= t[-1] - 0.5
    g = qr[ma] - q[ma]
    k6 = {'galat_ujung_akhir_mm': float(1e3 * e_ujung[-1]),
          'galat_ke_home_mm': float(1e3 * np.linalg.norm(p_ukur[-1] - K.fk(np.array(ra['segmen'][-1]['q1'])))),
          'galat_rentang_05s_rad': np.ptp(g, axis=0).tolist(), 'qd_maks_05s': np.abs(qd[ma]).max(axis=0).tolist()}
    k6['lulus'] = bool(k6['galat_ujung_akhir_mm'] <= 1e3 * M.TOL_HOME and k6['galat_ke_home_mm'] <= 1e3 * M.TOL_HOME
                       and max(k6['galat_rentang_05s_rad']) <= M.STABIL_GALAT and max(k6['qd_maks_05s']) <= M.STABIL_QD)
    out['K6'] = k6
    n_selesai = len(baris)
    out['K7'] = bool(st['kode'] == 0 and st.get('potong') is None and n_selesai == info['n']
                     and t[-1] >= ra['t_akhir_ref'])
    out['n_transfer_selesai'] = n_selesai
    out['n_berhasil'] = int(sum(s['berhasil'] for s in baris))
    out['wilson95'] = wilson(out['n_berhasil'], n_selesai)
    # ---------------------------------------------------------------- (b) kegagalan tercatat
    gagal_plugin = [x for x in kj if x['jenis'] in ('lekat', 'cek_letak') and not x['berhasil']]
    tak_terpetakan = [x for i, x in enumerate(kj) if x['jenis'] in ('lekat', 'lepas', 'cek_letak')
                      and i not in dipetakan]
    rt = list(csv.DictReader((folder / 'siklus_runtime.csv').open()))
    gagal_rt = sum(int(r['coba_ulang']) + (1 - int(r['lekat']))
                   + ((1 - int(r['cek_letak'])) if r.get('status', 'selesai') == 'selesai' else 0) for r in rt)
    gagal_rt_dapat = sum(s['lekat_gagal'] + (not s['cek_letak']) for s in baris) + \
        sum(s['lekat_gagal'] for s in dibatalkan)
    out['dibatalkan'] = dibatalkan
    # kejadian terpetakan sesudah potong/selesai (mis. lekat transfer berikutnya sebelum potong) dihitung
    # terpisah: tidak ada transfer di CSV untuknya
    out['b'] = {'gagal_plugin': len(gagal_plugin), 'gagal_tercatat_runtime': gagal_rt,
                'gagal_analisis_untuk_baris_runtime': gagal_rt_dapat,
                'kejadian_tanpa_transfer': len(tak_terpetakan),
                'contoh_tanpa_transfer': [f"{x['jenis']} {x['objek']} {x['t_jadwal']:.3f}" for x in tak_terpetakan[:5]],
                'jatuh': int(sum(s['jatuh'] for s in baris)),
                'batal_tambah_terlambat': len(st.get('terlambat', []))}
    out['b']['baris_runtime'] = len(rt)
    out['b']['baris_analisis'] = len(baris) + len(dibatalkan)
    out['b']['lulus'] = bool(len(gagal_plugin) == gagal_rt == gagal_rt_dapat and not tak_terpetakan
                             and len(rt) == len(baris) + len(dibatalkan)
                             and out['b']['jatuh'] == 0 and not st.get('terlambat'))
    out['c'] = {'semua_transfer_lulus': bool(n_selesai > 0 and out['n_berhasil'] == n_selesai),
                'K6': k6['lulus'], 'K7': out['K7']}
    out['c']['lulus'] = bool(all(out['c'].values()))
    # ---------------------------------------------------------------- (d) jarak rintangan
    d_obj_sabuk, d_obj_lain = np.inf, np.inf
    kotak = AM.kotak_rintangan()
    sabuk = [k for k in kotak if k[0].startswith('sabuk')]
    lain = [k for k in kotak if not k[0].startswith('sabuk')]
    for nm in kubus:
        lk = U.kolom(kp, pose, f'{nm}_lekat') > 0.5
        idx = np.where(lk)[0]
        if not len(idx):
            continue
        P = sudut_objek_world(kp, pose[idx], nm).reshape(-1, 3)
        for nm_k, c, u in sabuk:
            d_obj_sabuk = min(d_obj_sabuk, _jarak(P, c, u))
        for nm_k, c, u in lain:
            d_obj_lain = min(d_obj_lain, _jarak(P, c, u))
    rc = info['periksa'].get('celah_min', {})
    out['d'] = {'rencana': rc, 'ukur_link_m': float(celah[:, 0].min()), 'ukur_gripper_m': float(celah[:, 1].min()),
                'ukur_objek_sabuk_m': d_obj_sabuk, 'ukur_objek_lain_m': d_obj_lain, 'batas_m': AM.CELAH,
                'batas_objek_sabuk_m': AM.CELAH_OBJEK_SABUK}
    out['d']['lulus'] = bool(info['periksa']['aman'] and out['d']['ukur_link_m'] >= AM.CELAH
                             and out['d']['ukur_gripper_m'] >= AM.CELAH
                             and out['d']['ukur_objek_sabuk_m'] >= AM.CELAH_OBJEK_SABUK)
    # ---------------------------------------------------------------- (e), (f)
    rtf = jendela_rtf(folder / 'rtf.csv', st.get('dinding_kirim_rel', 0.0))
    out['e'] = {k: v for k, v in rtf.items() if k != 'rss_mb'}
    out['e']['lulus'] = bool('rasio' in rtf and rtf['rasio'] >= 0.80)
    lek_akhir = int(sum(pose[-1, kp.index(f'{nm}_lekat')] > 0.5 for nm in kubus))
    out['f'] = {'kubus_model': len(kubus), 'kubus_harus': 8, 'terpasang_akhir': lek_akhir,
                'baris_pose_lengkap': bool(np.isfinite(pose).all()),
                'rss_menit5_mb': rtf.get('rss_menit5_mb'), 'rss_akhir_mb': rtf.get('rss_akhir_mb'),
                'rss_rasio': rtf.get('rss_rasio')}
    out['f']['lulus'] = bool(len(kubus) == 8 and lek_akhir == 0 and out['f']['baris_pose_lengkap']
                             and rtf.get('rss_rasio') is not None and rtf['rss_rasio'] <= 1.25)
    # ---------------------------------------------------------------- berhenti bersih (bila ada potong)
    pt = st.get('potong')
    if pt and pt.get('t_potong') is not None:
        tc = pt['t_potong'] + off
        mulai_sesudah = [x for x in kj if x['jenis'] in ('lekat', 'lepas', 'pindah', 'cek_letak')
                         and x['t_sim'] > tc + 1e-6]
        gerak_sesudah = [x for x in kj if x['jenis'] in ('gerak', 'putar') and x['t_jadwal'] > tc + 1e-6]
        batal = [x for x in kj if x['jenis'] == 'batal' and abs(x['t_jadwal'] - (tc - 1e-6)) < 1e-6]
        # referensi terekam setelah t_c sama dengan rencana potong (awalan + ke HOME)
        traj = AM.gabung([AM.Segmen(np.array(sg['q0']), np.array(sg['q1']), sg['durasi'], sg['jenis'], sg['label'],
                                    sg['bawa']) for sg in ra['segmen']])
        w = (t >= pt['t_potong']) & (t <= t[-1])
        q_ref, _, _ = traj.sampel(np.clip(t[w] - 2.0, 0, traj.durasi))
        out['berhenti'] = {'t_c': pt['t_potong'], 'alasan': pt['alasan'], 'titik': pt.get('titik'),
                           'batal_tercatat': bool(batal and batal[-1]['berhasil']),
                           'kejadian_mulai_setelah_t_c': len(mulai_sesudah) + len(gerak_sesudah),
                           'contoh': [f"{x['jenis']} {x['objek']} {x['t_sim']:.3f}" for x in (mulai_sesudah + gerak_sesudah)[:5]],
                           'ref_beda_maks_rad': float(np.abs(q_ref - qr[w]).max()) if w.any() else None,
                           'K6': k6['lulus'], 'terpasang_akhir': lek_akhir, 'kode_keluar': st['kode']}
        out['berhenti']['lulus'] = bool(out['berhenti']['batal_tercatat'] and k6['lulus']
                                        and out['berhenti']['kejadian_mulai_setelah_t_c'] == 0
                                        and out['berhenti']['ref_beda_maks_rad'] is not None
                                        and out['berhenti']['ref_beda_maks_rad'] < 1e-9 and st['kode'] == 0
                                        and lek_akhir == 0)
    w_s = [s['waktu_siklus_s'] for s in baris]
    out['waktu_siklus_s'] = {'median': float(np.median(w_s)), 'min': float(min(w_s)), 'maks': float(max(w_s))} \
        if w_s else None
    out['transfer'] = baris
    return out


def _jarak(P, c, u) -> float:
    d = np.abs(P - c) - u / 2
    return float((np.linalg.norm(np.maximum(d, 0), axis=1) + np.minimum(d.max(axis=1), 0)).min())


def wilson(k: int, n: int, z: float = 1.959964) -> list:
    if n == 0:
        return [float('nan'), float('nan')]
    p = k / n
    a = p + z * z / (2 * n)
    b = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    c = 1 + z * z / n
    return [(a - b) / c, (a + b) / c]


def tulis(folder: Path, h: dict):
    from lengan_eksperimen import jalankan as J
    (folder / 'analisis.json').write_text(json.dumps(J.ke_json({k: v for k, v in h.items()}), indent=1))
    if h['transfer']:
        kunci = list(h['transfer'][0].keys())
        with (folder / 'siklus.csv').open('w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=kunci + ['waktu_siklus_s'] if 'waktu_siklus_s' not in kunci else kunci)
            w.writeheader()
            for s in h['transfer']:
                w.writerow(s)


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    proses = int(os.environ.get('ANALISIS_PROSES', '8'))
    rc = 0
    for f in argv:
        h = analisis(Path(f), proses)
        tulis(Path(f), h)
        ringkas = {k: h[k] for k in ('label', 'n_transfer_selesai', 'n_berhasil', 'K7')}
        ringkas.update({k: h[k]['lulus'] for k in 'bcdef'})
        print(json.dumps(ringkas))
        rc |= not all(h[k]['lulus'] for k in 'bcdef')
    return rc


if __name__ == '__main__':
    sys.exit(main())
