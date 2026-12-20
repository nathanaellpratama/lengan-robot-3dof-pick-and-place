"""Analisis run mode panel (HMI): kriteria K-H2..K-H8 dari docs/hmi_rancangan.md bagian 7 (beku).

Masukan satu folder hasil/skala4/panel/<label>: run1_log.f64, run1_pose.csv, run1_kejadian.csv, run1_visual.csv,
panel_log.csv, status.json, rencana.json, rencana_akhir.json, rtf.csv. Keluaran analisis_hmi.json.
Pakai: LENGAN_SKALA=4 python3 -m lengan_pnp.analisis_hmi <folder> [--produksi]
"""
from __future__ import annotations

import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

from lengan_eksperimen import metrik as M
from lengan_eksperimen import skenario as S
from lengan_kinematika import kinematika as K
from lengan_pnp import analisis_produksi as A
from lengan_pnp import antar_misi as AM
from lengan_pnp import konveyor as KV
from lengan_pnp import misi as MI
from lengan_pnp import periksa_portal as PP
from lengan_pnp import uji_7b as U

OFF = MI.OFFSET_T
QD_DIAM = 0.02          # rad/s (K-H2)
TUNDA_DIAM = 0.5        # s
GESER_UJUNG = 5e-3      # m dalam 10 s (K-H2)
JENDELA_GESER = 10.0    # s
DIAM_KONV = 0.2         # s (K-H5)
GESER_SAMPEL = 1e-4     # m per sampel 10 ms (K-H5)
GESER_10S = 1e-3        # m (K-H5)
LOMPAT_MAKS = 5e-3      # m per sampel 10 ms setelah lanjut (K-H5)
BATAS_PARKIR = 14.5     # s sejak gerak keluar mulai (K-H4)
SIAP_PULIH = 60.0       # s (K-H6, K-H8)
RSS_MAKS = 30.0         # MB (K-H8)
LAMPU_TUNDA = 0.1       # s (K-H7)
MENARA_HARAP = {'JALAN': 0, 'TUNGGU': 1, 'BERHENTI_BERTAHAP': 1, 'SIAP_HOME': 1, 'TAHAN': 1, 'ESTOP': 2}


class Run:
    def __init__(self, folder: Path):
        self.folder = Path(folder)
        log = A.muat_log(self.folder)
        self.t = np.array(log[:, M.IDX['t']])
        self.q = np.array(M.kolom(log, 'q'))
        self.qr = np.array(M.kolom(log, 'qr'))
        self.qd = np.array(M.kolom(log, 'qd'))
        self.td = np.array(log[:, M.IDX['t_dinding']])
        self.tau = np.array(M.kolom(log, 'tau'))
        self.integral = np.array(M.kolom(log, 'integral')) if 'integral' in str(M.KOLOM) else None
        del log
        self.kp, self.pose = A.muat_pose(self.folder / 'run1_pose.csv')
        self.ts = U.kolom(self.kp, self.pose, 't_sim') - OFF
        self.kj = MI.baca_kejadian(self.folder / 'run1_kejadian.csv')
        self.kubus = sorted({c[:-6] for c in self.kp if c.endswith('_lekat')})
        self.garis = [c for c in self.kp if c.startswith('garis_') and c.endswith('_x')]
        self.pl = list(csv.DictReader((self.folder / 'panel_log.csv').open()))
        for r in self.pl:
            r['t'] = float(r['t_kontroler'])
        fv = self.folder / 'run1_visual.csv'
        self.vis = list(csv.DictReader(fv.open())) if fv.exists() else []
        for r in self.vis:
            r['t'] = float(r['t_sim']) - OFF
        self.st = json.loads((self.folder / 'status.json').read_text())
        self.ra = json.loads((self.folder / 'rencana_akhir.json').read_text())
        self._p = None

    @property
    def p_ujung(self):
        if self._p is None:
            self._p = A.fk_banyak(self.q)
        return self._p

    def pos(self, nm):
        return np.column_stack([U.kolom(self.kp, self.pose, f'{nm}_{k}') for k in 'xyz'])

    def lekat(self, nm):
        return U.kolom(self.kp, self.pose, f'{nm}_lekat') > 0.5

    def i_log(self, t):
        return int(np.clip(np.searchsorted(self.t, t), 0, len(self.t) - 1))

    def i_pose(self, t):
        return int(np.clip(np.searchsorted(self.ts, t), 0, len(self.ts) - 1))

    def perintah(self, nama, diterima=True):
        return [r for r in self.pl if r['perintah'] == nama and r['diterima'] == str(int(diterima))]

    def transisi(self, sub):
        """[(t, keadaan baru)] subsistem dari panel_log (perintah dan internal yang diterima)."""
        out = [(0.0, 'SIAP_HOME' if sub == 'lengan' else 'BERHENTI')]
        for r in self.pl:
            if r['subsistem'] == sub and r['diterima'] == '1' and r['ke']:
                out.append((r['t'], r['ke']))
        return out

    def keadaan_pada(self, sub, t):
        k = None
        for tt, kk in self.transisi(sub):
            if tt <= t + 1e-9:
                k = kk
        return k

    def lampu_pada(self, nama, t):
        """Nyala lampu `nama` pada waktu kontroler t (dari log visual: perubahan saja)."""
        v = None
        for r in self.vis:
            if r['nama'] == nama and r['t'] <= t + 1e-9:
                v = r['nyala'] == '1'
        return v

    def menara_pada(self, t):
        nyala = [j for j in range(3) if self.lampu_pada(f'menara_kanan_{j}', t)]
        nyala_kiri = [j for j in range(3) if self.lampu_pada(f'menara_kiri_{j}', t)]
        return nyala if nyala == nyala_kiri else ('beda', nyala, nyala_kiri)


# ------------------------------------------------------------------ referensi kontinu (H3)
def referensi_kontinu(r: Run) -> dict:
    """Lompatan referensi antar sampel log berurutan (selang 1 ms). Celah log (pesan log hilang di perekam) tidak
    dihitung sebagai lompatan tetapi dilaporkan terpisah beserta lompatan di seberang celah."""
    dt = np.diff(r.t)
    ok = dt <= 0.0015
    dq = np.abs(np.diff(r.qr, axis=0)).max(axis=1)
    p = A.fk_banyak(r.qr)
    dp = np.linalg.norm(np.diff(p, axis=0), axis=1)
    celah = [{'t0': float(r.t[i]), 'dt_s': float(dt[i]), 'beda_sendi_rad': float(dq[i])}
             for i in np.where(~ok)[0]]
    return {'lompat_sendi_maks_rad': float(dq[ok].max()), 'lompat_ujung_maks_mm': float(1e3 * dp[ok].max()),
            'celah_log': celah, 'lulus': bool(dq[ok].max() <= 0.01 and dp[ok].max() <= 1e-3)}


# ------------------------------------------------------------------ K-H11 jeda lanjut (amandemen 1)
JEDA_MAKS = 0.5         # s waktu simulasi (K-H11)
GERAK_REF = 1e-3        # m perubahan p_ref
GERAK_QD = 0.02         # rad/s


def _gerak_mulai(r: Run, tc: float, cakup: float = 60.0) -> dict:
    """t_gerak (amandemen A1.2): (r) |p_ref - p_ref(t_cmd)| > 1 mm, (s) |qd| melewati 0,02 rad/s (bila diam saat
    t_cmd). Mengembalikan kedua waktu dan yang terkecil."""
    i0 = r.i_log(tc)
    i1 = r.i_log(tc + cakup)
    p = A.fk_banyak(r.qr[i0:i1 + 1])
    d = np.linalg.norm(p - p[0], axis=1)
    jr = np.where(d > GERAK_REF)[0]
    t_r = float(r.t[i0 + jr[0]]) if len(jr) else math.nan
    pra = (r.t >= tc - 0.1) & (r.t <= tc)
    diam = bool(np.abs(r.qd[pra]).max() <= GERAK_QD) if pra.any() else False
    t_s = math.nan
    if diam:
        a = np.abs(r.qd[i0:i1 + 1]).max(axis=1)
        js = np.where((a[1:] > GERAK_QD) & (a[:-1] <= GERAK_QD))[0]
        t_s = float(r.t[i0 + 1 + js[0]]) if len(js) else math.nan
    cand = [x for x in (t_r, t_s) if math.isfinite(x)]
    t_g = min(cand) if cand else math.nan
    return {'t_gerak_ref': t_r, 't_gerak_sendi': t_s, 'diam_saat_cmd': diam, 't_gerak': t_g}


def _lonjakan(r: Run, t0: float, t1: float) -> dict:
    w = np.where((r.t >= t0) & (r.t <= t1))[0]
    if len(w) < 2:
        return {'lompat_sendi_rad': math.nan, 'lompat_ujung_mm': math.nan, 'dtau': [math.nan] * 3}
    ok = np.diff(r.t[w]) <= 0.0015
    dq = np.abs(np.diff(r.qr[w], axis=0)).max(axis=1)[ok]
    p = A.fk_banyak(r.qr[w])
    dp = np.linalg.norm(np.diff(p, axis=0), axis=1)[ok]
    dtau = np.abs(np.diff(r.tau[w], axis=0))[ok].max(axis=0)
    return {'lompat_sendi_rad': float(dq.max()), 'lompat_ujung_mm': float(1e3 * dp.max()),
            'dtau': [float(x) for x in dtau]}


def _dtau_v2(r: Run, t_gripper: np.ndarray, jendela: list, sebelum: float = 0.1, sesudah: float = 0.1) -> tuple:
    """Versi 2 (H33): |dtau| per langkah 1 ms di luar +-0,1 s kejadian lekat/lepas. Acuan = seluruh run di luar
    jendela rem/lanjut [t_estop, t_lanjut + 2 s]; nilai per jendela lanjut dihitung pada jendela itu."""
    ok = np.diff(r.t) <= 0.0015
    d = np.abs(np.diff(r.tau, axis=0))
    tt = r.t[1:]
    jauh = np.ones(len(tt), bool)
    for tg in t_gripper:
        jauh &= ~((tt >= tg - sebelum) & (tt <= tg + sesudah))
    luar = np.ones(len(tt), bool)
    for a, b in jendela:
        luar &= ~((tt >= a - 0.01) & (tt <= b))
    m = ok & jauh & luar & (tt >= S.T_MULAI)
    acuan = d[m].max(axis=0)

    def nilai(a, b):
        w = ok & jauh & (tt >= a) & (tt <= b)
        return d[w].max(axis=0) if w.any() else np.zeros(3)
    return acuan, nilai


def k_h11(r: Run) -> list:
    """Jeda dari lengan_start (TAHAN / SIAP_HOME) dan konv_start (TAHAN) sampai gerak nyata (amandemen A1.2)."""
    out = []
    est = r.perintah('lengan_estop')
    t_est1 = est[0]['t'] if est else r.t[-1]
    ref_norm = _lonjakan(r, S.T_MULAI, t_est1 - 0.1)
    t_grip = np.array([k['t_jadwal'] - OFF for k in r.kj if k['jenis'] in ('lekat', 'lepas') and k['berhasil']])
    lanjut_l = [x['t'] for x in r.pl if x['perintah'] in ('lengan_start', 'lengan_stop') and x['diterima'] == '1'
                and x['dari'] == 'TAHAN']
    jendela = [(e['t'], next((t for t in lanjut_l if t > e['t']), r.t[-1]) + 2.0) for e in est]
    acuan_v2, dtau_v2 = _dtau_v2(r, t_grip, jendela)
    acuan_v3, dtau_v3 = _dtau_v2(r, t_grip, jendela, 0.1, 1.0)     # H37: transien beban sampai 1 s
    terjadi = r.st.get('skenario_terjadi') or []
    log_runner = [x for x in r.pl if x['sumber'] == 'runner']
    for x in r.pl:
        if x['diterima'] != '1':
            continue
        if x['perintah'] == 'lengan_start' and x['dari'] in ('TAHAN', 'SIAP_HOME') and x['sumber'] != 'otomatis':
            tc = x['t']
            g = _gerak_mulai(r, tc)
            jenis = 'lengan_tahan' if x['dari'] == 'TAHAN' else 'lengan_siap'
            e_est = [e for e in terjadi if e['perintah'] == 'lengan_estop' and e['t_kontroler'] < tc]
            fase = e_est[-1].get('fase') if (jenis == 'lengan_tahan' and e_est) else None
            if jenis == 'lengan_siap':
                fase = 'stop->SIAP_HOME'
            kirim = next((float(y['t']) for y in log_runner if y['perintah'].startswith('lanjut dikirim')
                          and y['t'] >= tc - 1e-9), None)
            tunggu = any(y['perintah'].startswith('lanjut menunggu') and abs(y['t'] - tc) < 1e-6 for y in log_runner)
            periksa = next((float(y['t']) for y in log_runner if y['perintah'].startswith('pemeriksaan jembatan')
                            and y['t'] >= tc - 1e-9), None)
        elif x['perintah'] == 'konv_start' and x['dari'] == 'TAHAN':
            tc = x['t']
            jenis, fase, kirim, tunggu, periksa = 'konveyor_tahan', 'konv_estop', None, False, None
            e_k = [e for e in r.perintah('konv_estop') if e['t'] < tc]
            te = e_k[-1]['t'] if e_k else tc
            jp0, jp1 = r.i_pose(te - 0.5), r.i_pose(te)
            gerak = [nm for nm in r.kubus if not r.lekat(nm)[jp1]
                     and np.linalg.norm(r.pos(nm)[jp1] - r.pos(nm)[jp0]) > 1e-3]
            jc = r.i_pose(tc)
            t_g = math.nan
            for nm in gerak:
                d = np.linalg.norm(r.pos(nm)[jc:] - r.pos(nm)[jc], axis=1)
                j = np.where(d > GERAK_REF)[0]
                if len(j):
                    t_g = min(t_g, float(r.ts[jc + j[0]])) if math.isfinite(t_g) else float(r.ts[jc + j[0]])
            g = {'t_gerak_ref': t_g, 't_gerak_sendi': math.nan, 'diam_saat_cmd': None, 't_gerak': t_g,
                 'kubus_beku': gerak}
        else:
            continue
        t_g = g['t_gerak']
        js = jd = math.nan
        if math.isfinite(t_g):
            js = t_g - tc
            jd = float(r.td[r.i_log(t_g)]) - float(r.td[r.i_log(tc)])   # jam dinding kontroler (steady)
        lj = _lonjakan(r, tc, tc + 2.0)
        item = {'jenis': jenis, 'fase': fase, 't_cmd': tc, **g, 'jeda_sim_s': js, 'jeda_dinding_s': jd,
                'rtf': js / jd if jd and math.isfinite(jd) and jd > 0 else math.nan,
                'jeda_ref_s': g['t_gerak_ref'] - tc, 'jeda_sendi_s': g['t_gerak_sendi'] - tc,
                't_lanjut_dikirim_s': (kirim - tc) if kirim is not None else None,
                'menunggu_pemeriksaan': tunggu, 't_pemeriksaan_selesai_s': (periksa - tc) if periksa else None,
                **lj, 'dtau_normal': ref_norm['dtau']}
        item['lompat_ok'] = bool(lj['lompat_sendi_rad'] <= 0.01 and lj['lompat_ujung_mm'] <= 1.0)
        item['torsi_ok_v1'] = bool(all(a <= b + 1e-12 for a, b in zip(lj['dtau'], ref_norm['dtau'])))
        v2 = dtau_v2(tc, tc + 2.0)
        item['dtau_v2'] = [float(a) for a in v2]
        item['dtau_acuan_v2'] = [float(a) for a in acuan_v2]
        item['torsi_ok_v2'] = bool(all(a <= b + 1e-12 for a, b in zip(v2, acuan_v2)))
        v3 = dtau_v3(tc, tc + 2.0)
        item['dtau_v3'] = [float(a) for a in v3]
        item['dtau_acuan_v3'] = [float(a) for a in acuan_v3]
        item['torsi_ok'] = bool(all(a <= b + 1e-12 for a, b in zip(v3, acuan_v3)))
        item['dinilai'] = bool(jenis == 'lengan_tahan' and fase and not fase.startswith('diam_'))
        item['lulus'] = (bool(math.isfinite(js) and js <= JEDA_MAKS and item['lompat_ok'] and item['torsi_ok'])
                         if item['dinilai'] else None)
        out.append(item)
    return out


# ------------------------------------------------------------------ K-H2 ESTOP lengan
def k_h2(r: Run) -> list:
    out = []
    est = r.perintah('lengan_estop')
    resets = [x['t'] for x in r.perintah('reset') if True]
    starts = [x for x in r.pl if x['perintah'] in ('lengan_start', 'lengan_stop') and x['diterima'] == '1'
              and x['dari'] == 'TAHAN']
    celah_cache = {}
    for e in est:
        tc = e['t']
        t_reset = next((t for t in resets if t > tc), r.t[-1])
        lanjut = next((x for x in starts if x['t'] > tc), None)
        w = (r.t >= tc + TUNDA_DIAM) & (r.t <= t_reset)
        qd_maks = float(np.abs(r.qd[w]).max()) if w.any() else math.nan
        i0 = r.i_log(tc + TUNDA_DIAM)
        w10 = (r.t >= tc + TUNDA_DIAM) & (r.t <= min(tc + TUNDA_DIAM + JENDELA_GESER, t_reset))
        geser = float(np.linalg.norm(r.p_ujung[w10] - r.p_ujung[i0], axis=1).max()) if w10.any() else math.nan
        rem = float(np.linalg.norm(r.p_ujung[r.i_log(tc + TUNDA_DIAM)] - r.p_ujung[r.i_log(tc)]))
        # kubus terpegang saat ESTOP tetap terpasang sampai reset
        jp = r.i_pose(tc)
        jr = r.i_pose(t_reset)
        dipegang = [nm for nm in r.kubus if r.lekat(nm)[jp]]
        tetap = all(r.lekat(nm)[jp:jr + 1].all() for nm in dipegang)
        # celah link/gripper tiap 5 ms selama ESTOP
        sel = np.where((r.t >= tc) & (r.t <= t_reset))[0][::5]
        c = A._celah_potong(r.q[sel]) if len(sel) else np.full((1, 2), np.inf)
        d_obj = celah_objek(r, tc, t_reset)
        # label segmen yang terpotong
        seg = next((s for s in r.ra['segmen'] if s['jenis'] == 'rem' and abs(s['t0'] + s['durasi'] - 0.001
                                                                             - (tc + 0.05)) < 0.03), None)
        # integral: maks |I| selama ESTOP vs sebelum
        item = {'t_cmd': tc, 't_reset': t_reset, 't_lanjut': lanjut['t'] if lanjut else None,
                'segmen': seg['label'] if seg else None, 'qd_maks_setelah_05s': qd_maks,
                'jarak_rem_mm': 1e3 * rem, 'geser_ujung_10s_mm': 1e3 * geser, 'dipegang': dipegang,
                'kubus_tetap_terpasang': bool(tetap), 'celah_link_min_m': float(c[:, 0].min()),
                'celah_gripper_min_m': float(c[:, 1].min()), **d_obj}
        item['lulus'] = bool(qd_maks < QD_DIAM and geser <= GESER_UJUNG and tetap
                             and item['celah_link_min_m'] >= AM.CELAH and item['celah_gripper_min_m'] >= AM.CELAH
                             and d_obj['objek_sabuk_min_m'] >= AM.CELAH_OBJEK_SABUK
                             and d_obj['objek_lain_min_m'] >= AM.CELAH)
        out.append(item)
    return out


def celah_objek(r: Run, t0, t1) -> dict:
    kotak = AM.kotak_rintangan()
    d_s, d_l = np.inf, np.inf
    w = (r.ts >= t0) & (r.ts <= t1)
    for nm in r.kubus:
        idx = np.where(r.lekat(nm) & w)[0]
        if not len(idx):
            continue
        P = A.sudut_objek_world(r.kp, r.pose[idx], nm).reshape(-1, 3)
        for n, c, u in kotak:
            d = A._jarak(P, c, u)
            if n.startswith('sabuk'):
                d_s = min(d_s, d)
            else:
                d_l = min(d_l, d)
    return {'objek_sabuk_min_m': float(d_s), 'objek_lain_min_m': float(d_l)}


# ------------------------------------------------------------------ K-H3 stop lengan
def k_h3(r: Run) -> list:
    out = []
    stops = r.perintah('lengan_stop')
    tiba = [x for x in r.pl if x['perintah'] == 'tiba_home' and x['diterima'] == '1']
    for s in stops:
        th = next((x['t'] for x in tiba if x['t'] > s['t']), None)
        if th is None:
            out.append({'t_cmd': s['t'], 'lulus': False, 'alasan': 'tidak tiba di HOME'})
            continue
        i = r.i_log(th + 0.5)
        ma = (r.t >= th) & (r.t <= th + 0.5)
        g = r.qr[ma] - r.q[ma]
        e_home = float(np.linalg.norm(r.p_ujung[i] - K.fk(S.HOME)))
        j = r.i_pose(th + 0.5)
        lek = int(sum(r.lekat(nm)[j] for nm in r.kubus))
        keadaan = r.keadaan_pada('lengan', th + 0.5)
        menara = r.menara_pada(th + 0.5)
        item = {'t_cmd': s['t'], 'dari': s['dari'], 't_tiba': th, 'galat_home_mm': 1e3 * e_home,
                'galat_rentang_rad': float(np.ptp(g, axis=0).max()), 'qd_maks': float(np.abs(r.qd[ma]).max()),
                'terpasang': lek, 'keadaan': keadaan, 'menara': menara}
        item['lulus'] = bool(e_home <= M.TOL_HOME and item['galat_rentang_rad'] <= M.STABIL_GALAT
                             and item['qd_maks'] <= M.STABIL_QD and lek == 0 and keadaan == 'SIAP_HOME'
                             and menara == [1])
        out.append(item)
    return out


# ------------------------------------------------------------------ K-H10 Stop hibrida (amandemen 1)
GESER_KUBUS = 1e-3      # m
YAW_KUBUS = 0.1         # derajat


def _yaw(r: Run, nm, j0, j1) -> np.ndarray:
    """yaw kubus (derajat) pada baris pose j0..j1."""
    w, x, y, z = (U.kolom(r.kp, r.pose, f'{nm}_q{c}')[j0:j1 + 1] for c in 'wxyz')
    return np.degrees(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def k_h10(r: Run, transfer: list) -> list:
    """Setiap lengan_stop diterima: belum menjepit (aksi batal_misi) -> kriteria A1.3; menjepit -> misi selesai
    (transfer yang berjalan lulus K1-K5) + butir K-H3."""
    out = []
    tiba = [x for x in r.pl if x['perintah'] == 'tiba_home' and x['diterima'] == '1']
    starts = [x for x in r.pl if x['perintah'] == 'lengan_start' and x['diterima'] == '1']
    batal = [x for x in r.pl if x['sumber'] == 'runner' and x['perintah'].startswith('batal misi')]
    h3 = {round(x['t_cmd'], 4): x for x in k_h3(r)}
    t_grip = [k for k in r.kj if k['jenis'] == 'lekat' and k['berhasil']]
    for s_ in r.perintah('lengan_stop'):
        tc = s_['t']
        kosong = 'batal_misi' in s_['aksi']
        it = dict(h3.get(round(tc, 4), {'lulus': False, 'alasan': 'tidak tiba di HOME'}))
        th = it.get('t_tiba')
        item = {'t_cmd': tc, 'dari': s_['dari'], 'kosong': kosong, 't_tiba': th,
                'tiba_setelah_s': (th - tc) if th else None, 'galat_home_mm': it.get('galat_home_mm'),
                'terpasang_tiba': it.get('terpasang'), 'keadaan': it.get('keadaan'), 'menara': it.get('menara'),
                'home_lulus': bool(it.get('lulus'))}
        st = next((x for x in starts if th is not None and x['t'] > th), None)
        if kosong:
            b = next((x for x in batal if abs(x['t'] - tc) < 0.03), None)
            k = int(b['perintah'].split()[2]) if b else None
            item['k'] = k
            item['fase'] = b['perintah'].split(' dari ')[1].split()[0] if b else None
            sb = next((x for x in r.ra['segmen'] if x['label'] == f'batal_{k}' and x.get('t0') is not None
                       and x['t0'] >= tc - 1e-6), None)
            item['t_balik_s'] = None if sb is None else float(sb['t0'] - tc)   # mulai segmen mundur/pulang
            t1 = th if th is not None else r.t[-1]
            sel = np.where((r.t >= tc) & (r.t <= t1))[0][::10]
            c = A._celah_potong(r.q[sel]) if len(sel) else np.full((1, 2), np.inf)
            item['celah_link_min_m'] = float(c[:, 0].min())
            item['celah_gripper_min_m'] = float(c[:, 1].min())
            j0, j1 = r.i_pose(tc), r.i_pose(t1 + 0.5)
            item['terpasang_selama'] = int(sum(r.lekat(nm)[j0:j1 + 1].any() for nm in r.kubus))
            item['lekat_setelah_cmd'] = sum(1 for x in t_grip if tc < x['t_jadwal'] - OFF <= t1)
            # kubus siap di stasiun ambil saat t_cmd
            kubus_st, geser, dyaw = None, None, None
            if k is not None:
                sx, sy = KV.stasiun(KV.siklus(k)[0])
                for nm in r.kubus:
                    pp = r.pos(nm)
                    if (not r.lekat(nm)[j0] and math.hypot(pp[j0, 0] - sx, pp[j0, 1] - sy) < 0.02 * 4
                            and abs(pp[j0, 2] - (KV.H_SABUK + MI.A / 2)) < 0.01
                            and np.linalg.norm(pp[j0] - pp[r.i_pose(tc - 0.5)]) < 1e-3):
                        kubus_st = nm
                        j2 = r.i_pose(st['t']) if st else len(r.ts) - 1
                        geser = float(np.linalg.norm(pp[j0:j2 + 1] - pp[j0], axis=1).max())
                        yw = _yaw(r, nm, j0, j2)
                        dyaw = float(np.abs((yw - yw[0] + 180) % 360 - 180).max())
                        # informasi (bukan syarat beku): jarak titik gripper ke kubus di stasiun pada [t_cmd, tiba]
                        from lengan_pnp import gripper as GR
                        from lengan_pnp import uji_7a as U7A
                        c0 = pp[j0]
                        R = np.array([[math.cos(math.radians(yw[0])), -math.sin(math.radians(yw[0])), 0],
                                      [math.sin(math.radians(yw[0])), math.cos(math.radians(yw[0])), 0], [0, 0, 1]])
                        item['jarak_gripper_kubus_min_m'] = float(min(
                            U7A.jarak_kotak(GR.titik_gripper_world(r.q[i], AM._p(0.006)), c0, R,
                                            np.full(3, MI.A / 2)).min() for i in sel))
            item.update({'kubus_stasiun': kubus_st, 'geser_kubus_mm': None if geser is None else 1e3 * geser,
                         'yaw_kubus_deg': dyaw})
            # misi diulang: transfer pertama yang mulai setelah Start berikutnya
            ul = next((x for x in transfer if st is not None and x['t_mulai'] >= st['t'] - 1e-6), None)
            item['ulang'] = None if ul is None else {'k': ul['k'], 'kubus': ul['kubus'], 'dari': ul['dari'],
                                                     'ke': ul['ke'], 'berhasil': ul['berhasil']}
            ok_ulang = bool(ul is not None and k is not None and ul['k'] == k
                            and (ul['dari'], ul['ke']) == tuple(KV.siklus(k)) and ul['berhasil']
                            and (kubus_st is None or ul['kubus'] == kubus_st))
            item['lulus'] = bool(item['home_lulus'] and item['celah_link_min_m'] >= AM.CELAH
                                 and item['celah_gripper_min_m'] >= AM.CELAH and item['terpasang_selama'] == 0
                                 and item['lekat_setelah_cmd'] == 0
                                 and (geser is None or (geser <= GESER_KUBUS and dyaw <= YAW_KUBUS)) and ok_ulang)
        else:
            tr = next((x for x in transfer if x['t_mulai'] <= tc + 1e-6 and x['t_selesai'] >= tc - 1e-6), None)
            item['transfer'] = None if tr is None else {'k': tr['k'], 'berhasil': tr['berhasil']}
            item['lulus'] = bool(item['home_lulus'] and tr is not None and tr['berhasil'])
        out.append(item)
    return out


# ------------------------------------------------------------------ K-H4 stop konveyor
def pindah_sabuk(r: Run):
    """Kejadian pindah terlaksana ke sabuk masuk (z = H_SABUK + A/2), bukan parkir."""
    return [x for x in r.kj if x['jenis'] == 'pindah' and x['berhasil']]


def k_h4(r: Run) -> list:
    out = []
    kej_pindah = [(x['objek'], x['t_sim'] - OFF, x['t_jadwal'] - OFF) for x in r.kj if x['jenis'] == 'pindah']
    for s in r.perintah('konv_stop'):
        tc = s['t']
        # pelepasan = pindah ke sabuk: posisi kubus setelah pindah dekat tinggi sabuk
        lepas_setelah = []
        for nm, tsim, tj in kej_pindah:
            if tsim <= tc:
                continue
            j = r.i_pose(tsim + 0.02)
            z = U.kolom(r.kp, r.pose, f'{nm}_z')[j]
            if z > KV.H_SABUK:
                lepas_setelah.append((nm, tsim))
        # kubus sabuk keluar: gerak keluar mulai < t_cmd + ... -> parkir tepat waktu
        gerak = [x for x in r.kj if x['jenis'] == 'gerak']
        parkir = []
        for nm in r.kubus:
            # gerak keluar = gerak yang mulai saat kubus di stasiun keluar
            for g in gerak:
                if g['objek'] != nm:
                    continue
                t0 = g['t_jadwal'] - OFF
                j = r.i_pose(t0)
                x, y = (U.kolom(r.kp, r.pose, f'{nm}_{k}')[j] for k in 'xy')
                kel = min(math.hypot(x - KV.stasiun(b)[0], y - KV.stasiun(b)[1])
                          for b in KV.sabuk() if b.startswith('keluar'))
                if kel > MI.A / 2 or t0 + 20 < tc:
                    continue
                tp = next((t for o, t, _ in kej_pindah if o == nm and t > t0), None)
                parkir.append({'kubus': nm, 't_gerak': t0, 't_parkir': tp,
                               'lulus': bool(tp is not None and tp <= t0 + BATAS_PARKIR)})
        ke_berhenti = next((x['t'] for x in r.pl if x['perintah'] == 'kosong' and x['diterima'] == '1'
                            and x['t'] >= tc), None)
        # KURAS terputus oleh perintah konveyor lain (ESTOP/start) sebelum kosong: K-H4 tidak berlaku (uji acak)
        sela = next((x for x in r.pl if x['subsistem'] == 'konveyor' and x['diterima'] == '1' and x['sumber'] != 'internal'
                     and tc < x['t'] < (ke_berhenti if ke_berhenti is not None else math.inf)), None)
        if sela is not None:
            out.append({'t_cmd': tc, 'terputus_oleh': sela['perintah'], 't_sela': sela['t'], 'lulus': None})
            continue
        # pelepasan dihitung sampai konveyor dijalankan lagi
        t_start = next((x['t'] for x in r.perintah('konv_start') if x['t'] > tc), math.inf)
        lepas_setelah = [x for x in lepas_setelah if x[1] < t_start]
        # keadaan BERHENTI: 2 s sesudah t_berhenti (atau sampai start berikut) semua diam, portal merah
        if ke_berhenti is not None:
            t1 = min(ke_berhenti + 2.0, t_start, r.ts[-1])
            akhir = diam_rentang(r, ke_berhenti, t1)
            tp = min(ke_berhenti + 0.5, t1)
            portal = {b: (r.lampu_pada(f'portal_lampu0_{b}', tp), r.lampu_pada(f'portal_lampu1_{b}', tp))
                      for b in KV.sabuk()}
        else:
            akhir, portal = {'lulus': False}, {}
        diam_stasiun = stasiun_ambil_diam(r, tc, min(t_start, r.ts[-1]))
        item = {'t_cmd': tc, 'pelepasan_setelah': lepas_setelah, 'parkir_keluar': parkir,
                't_berhenti': ke_berhenti, 'diam_saat_berhenti': akhir, 'portal_merah_hijau': portal,
                'stasiun_ambil_geser': diam_stasiun, 'kubus_model': len(r.kubus)}
        item['lulus'] = bool(not lepas_setelah and all(p['lulus'] for p in parkir) and ke_berhenti is not None
                             and akhir['lulus'] and portal and all(v == (True, False) for v in portal.values())
                             and all(v < 1.0 for v in diam_stasiun.values()) and len(r.kubus) == 8)
        out.append(item)
    return out


def stasiun_ambil_diam(r: Run, t0, t1) -> dict:
    """Pergeseran (mm) kubus yang diam di stasiun ambil pada t0 sampai diambil (lekat) atau t1."""
    out = {}
    j0 = r.i_pose(t0)
    for nm in r.kubus:
        p = r.pos(nm)
        lk = r.lekat(nm)
        for b in KV.sabuk():
            if not b.startswith('masuk'):
                continue
            sx, sy = KV.stasiun(b)
            if lk[j0] or math.hypot(p[j0, 0] - sx, p[j0, 1] - sy) > 0.01:
                continue
            j1 = r.i_pose(t1)
            sel = np.where(lk[j0:j1 + 1])[0]
            if len(sel):
                j1 = j0 + int(sel[0]) - 1
            if j1 > j0:
                out[nm] = float(1e3 * np.linalg.norm(p[j0:j1 + 1] - p[j0], axis=1).max())
    return out


def diam_rentang(r: Run, t0, t1) -> dict:
    w = (r.ts >= t0) & (r.ts <= t1)
    m = 0.0
    for nm in r.kubus:
        p = r.pos(nm)[w]
        if len(p):
            m = max(m, float(np.linalg.norm(p - p[0], axis=1).max()))
    mg = max((float(np.ptp(U.kolom(r.kp, r.pose, g)[w])) for g in r.garis if w.any()), default=0.0)
    return {'t0': t0, 't1': t1, 'kubus_geser_mm': 1e3 * m, 'rusuk_geser_mm': 1e3 * mg,
            'lulus': bool(m < 1e-3 and mg < 1e-3)}


def diam_akhir(r: Run, detik=2.0) -> dict:
    w = r.ts >= r.ts[-1] - detik
    m = 0.0
    for nm in r.kubus:
        p = r.pos(nm)[w]
        m = max(m, float(np.linalg.norm(p - p[0], axis=1).max()))
    mg = max((float(np.ptp(U.kolom(r.kp, r.pose, g)[w])) for g in r.garis), default=0.0)
    return {'kubus_geser_mm': 1e3 * m, 'rusuk_geser_mm': 1e3 * mg, 'lulus': bool(m < 1e-3 and mg < 1e-3)}


# ------------------------------------------------------------------ K-H5 ESTOP konveyor
def k_h5(r: Run) -> list:
    out = []
    resets = [x['t'] for x in r.perintah('reset')]
    for e in r.perintah('konv_estop'):
        tc = e['t']
        t_reset = next((t for t in resets if t > tc), r.ts[-1])
        lanjut = next((x['t'] for x in r.pl if x['subsistem'] == 'konveyor' and x['diterima'] == '1'
                       and x['dari'] == 'TAHAN' and x['t'] > tc), None)
        w = (r.ts >= tc + DIAM_KONV) & (r.ts <= t_reset)
        idx = np.where(w)[0]
        maks_sampel, maks_10 = 0.0, 0.0
        i0 = r.i_pose(tc + DIAM_KONV)
        i10 = r.i_pose(min(tc + DIAM_KONV + JENDELA_GESER, t_reset))
        bergerak_sebelum = []
        for nm in r.kubus:
            p = r.pos(nm)
            lk = r.lekat(nm)
            if len(idx) > 1:
                bebas = ~lk[idx[:-1]] & ~lk[idx[1:]]
                d = np.linalg.norm(np.diff(p[idx], axis=0), axis=1)[bebas]
                if len(d):
                    maks_sampel = max(maks_sampel, float(d.max()))
            if not lk[i0] and not lk[i10]:
                maks_10 = max(maks_10, float(np.linalg.norm(p[i10] - p[i0])))
            jb = r.i_pose(tc)
            if jb > 0 and np.linalg.norm(p[jb] - p[jb - 1]) > 1e-4 and not lk[jb]:
                bergerak_sebelum.append(nm)
        for g in r.garis:
            x = U.kolom(r.kp, r.pose, g)
            if len(idx) > 1:
                maks_sampel = max(maks_sampel, float(np.abs(np.diff(x[idx])).max()))
            maks_10 = max(maks_10, float(abs(x[i10] - x[i0])))
        lompat = lompatan_setelah(r, lanjut) if lanjut is not None else None
        item = {'t_cmd': tc, 't_reset': t_reset, 't_lanjut': lanjut, 'kubus_bergerak_saat_cmd': bergerak_sebelum,
                'geser_per_sampel_maks_mm': 1e3 * maks_sampel, 'geser_10s_maks_mm': 1e3 * maks_10,
                'lompatan_setelah_lanjut': lompat}
        item['lulus'] = bool(maks_sampel < GESER_SAMPEL and maks_10 < GESER_10S and lompat is not None
                             and lompat['lulus'])
        out.append(item)
    return out


def lompatan_setelah(r: Run, t0, detik=30.0) -> dict:
    """Lompatan > 5 mm per sampel pose setelah lanjut pada kubus tak terpasang (subjek K-H5) dan rusuk, kecuali
    teleport tersembunyi dan bungkus rusuk. Kubus terpasang ikut gerak lengan (ujung s = 4 bisa > 0,5 m/s)."""
    w = np.where((r.ts >= t0) & (r.ts <= t0 + detik))[0]
    pel = []
    for nm in r.kubus:
        p = r.pos(nm)
        lk = r.lekat(nm)
        qw, qx, qy, qz = (U.kolom(r.kp, r.pose, f'{nm}_{k}') for k in ('qw', 'qx', 'qy', 'qz'))
        yaw = PP.yaw_q(qw, qx, qy, qz)
        for a, b in zip(w[:-1], w[1:]):
            if lk[a] or lk[b]:
                continue
            d = float(np.linalg.norm(p[b] - p[a]))
            if d > LOMPAT_MAKS and not (PP.tersembunyi(*p[a], yaw[a]) and PP.tersembunyi(*p[b], yaw[b])):
                pel.append((nm, float(r.ts[b]), 1e3 * d))
    for g in r.garis:
        x = U.kolom(r.kp, r.pose, g)
        per = KV.garis_sabuk(g[len('garis_'):-2])['periode']
        for a, b in zip(w[:-1], w[1:]):
            d = abs(x[b] - x[a])
            # bungkus satu periode sambil bergerak: |dx| = periode - v dt
            if d > LOMPAT_MAKS and abs(d - per) > KV.V_SABUK * (r.ts[b] - r.ts[a]) + 1e-3:
                pel.append((g, float(r.ts[b]), 1e3 * d))
    return {'pelanggaran': pel[:10], 'n': len(pel), 'lulus': not pel}


# ------------------------------------------------------------------ K-H6 interlock
def k_h6(r: Run) -> dict:
    tr = r.ra['transfer']
    urutan = all((x['masuk'], x['keluar']) == KV.siklus(x['k']) for x in tr)
    ks = [x['k'] for x in tr]
    tumpuk = tumpukan(r)
    # turun letak tidak dimulai saat sabuk keluar ESTOP atau pad terisi
    pel = []
    for s in r.ra['segmen']:
        if not s['label'].startswith('turun_letak_') or s['jenis'] == 'rem':
            continue
        k = int(s['label'].rsplit('_', 1)[1])
        if r.keadaan_pada('konveyor', s['t0']) == 'ESTOP':
            pel.append(f'turun_letak_{k} mulai saat konveyor ESTOP')
        b = KV.siklus(k)[1]
        sx, sy = KV.stasiun(b)
        j = r.i_pose(s['t0'])
        for nm in r.kubus:
            if r.lekat(nm)[j]:
                continue
            x, y = (U.kolom(r.kp, r.pose, f'{nm}_{c}')[j] for c in 'xy')
            if math.hypot(x - sx, y - sy) < MI.A:
                pel.append(f'turun_letak_{k}: pad terisi {nm}')
    # turun ambil tidak dimulai sebelum kubus diam di stasiun
    pulih = pemulihan(r)
    return {'urutan_benar': bool(urutan), 'k_berurutan': ks == list(range(ks[0], ks[0] + len(ks))) if ks else True,
            'tumpukan': tumpuk[:5], 'pelanggaran_letak': pel, 'pemulihan': pulih,
            'lulus': bool(urutan and not tumpuk and not pel and (pulih is None or pulih['lulus']))}


def tumpukan(r: Run) -> list:
    """Dua kubus tak terpasang berjarak horizontal < A di sekitar stasiun mana pun (tiap 0.1 s)."""
    pel = []
    P = {nm: r.pos(nm) for nm in r.kubus}
    L = {nm: r.lekat(nm) for nm in r.kubus}
    st = [KV.stasiun(b) for b in KV.sabuk()]
    for j in range(0, len(r.ts), 10):
        dekat = []
        for nm in r.kubus:
            if L[nm][j]:
                continue
            x, y = P[nm][j, 0], P[nm][j, 1]
            if min(math.hypot(x - sx, y - sy) for sx, sy in st) < MI.A:
                dekat.append((nm, x, y))
        for a in range(len(dekat)):
            for b in range(a + 1, len(dekat)):
                if math.hypot(dekat[a][1] - dekat[b][1], dekat[a][2] - dekat[b][2]) < MI.A:
                    pel.append((float(r.ts[j]), dekat[a][0], dekat[b][0]))
    return pel


def pemulihan(r: Run, t_norm: float | None = None) -> dict | None:
    """Setelah reset terakhir lalu start keduanya: transfer berikutnya selesai <= 60 s. Dengan t_norm (K-H8): diukur
    dari perintah normalisasi terakhir (diterima atau tidak, karena reset/start bisa tidak sah di keadaannya)."""
    if t_norm is not None:
        sel = [x['t_naik_letak'] for x in r.ra['transfer'] if x['t_naik_letak'] > t_norm]
        t_sel = min(sel) if sel else None
        return {'t_start': t_norm, 't_transfer_berikut': t_sel,
                'lulus': bool(t_sel is not None and t_sel - t_norm <= SIAP_PULIH)}
    resets = r.perintah('reset')
    if not resets:
        return None
    tr0 = resets[-1]['t']
    sl = next((x['t'] for x in r.perintah('lengan_start') if x['t'] >= tr0), None)
    sk = next((x['t'] for x in r.perintah('konv_start') if x['t'] >= tr0), None)
    if sl is None and sk is None:
        return None
    t_start = max(t for t in (sl, sk) if t is not None)
    sel = [x['t_naik_letak'] for x in r.ra['transfer'] if x['t_naik_letak'] > t_start]
    t_sel = min(sel) if sel else None
    return {'t_start': t_start, 't_transfer_berikut': t_sel,
            'lulus': bool(t_sel is not None and t_sel - t_start <= SIAP_PULIH)}


# ------------------------------------------------------------------ K-H7 lampu
def k_h7(r: Run) -> dict:
    tl = r.transisi('lengan')
    cek = []
    for i, (t, k) in enumerate(tl[1:], start=1):
        t_next = tl[i + 1][0] if i + 1 < len(tl) else r.t[-1]
        if t_next - t < LAMPU_TUNDA + 0.02:
            continue                      # transisi berikutnya terlalu dekat untuk diamati
        m = r.menara_pada(t + LAMPU_TUNDA)
        cek.append({'t': t, 'keadaan': k, 'menara': m, 'lulus': m == [MENARA_HARAP[k]]})
    # portal: selama konveyor beku (ESTOP/TAHAN) semua lampu portal merah
    tk = r.transisi('konveyor')
    portal = []
    for i, (t, k) in enumerate(tk):
        if k in ('ESTOP', 'TAHAN'):
            t_end = tk[i + 1][0] if i + 1 < len(tk) else r.t[-1]
            for tt in np.arange(t + LAMPU_TUNDA + 0.05, t_end, 1.0):
                for b in KV.sabuk():
                    ok = r.lampu_pada(f'portal_lampu0_{b}', tt) and not r.lampu_pada(f'portal_lampu1_{b}', tt)
                    portal.append(bool(ok))
    hijau_pernah = any(r['nama'].startswith('portal_lampu1_') and r['nyala'] == '1' for r in r.vis)
    return {'menara': cek, 'menara_lulus': bool(cek and all(c['lulus'] for c in cek)),
            'portal_beku_merah': bool(all(portal)) if portal else None, 'portal_hijau_pernah': hijau_pernah,
            'lulus': bool(cek and all(c['lulus'] for c in cek) and (not portal or all(portal)))}


# ------------------------------------------------------------------ K-H8 invarian
def k_h8(r: Run, proses=8) -> dict:
    sel = slice(0, len(r.q), A.LANGKAH_CEK)
    aman = A.paralel(A._validasi_potong, r.q[sel], proses)
    celah = A.paralel(A._celah_potong, r.q[sel], proses)
    d_obj = celah_objek(r, -1, r.ts[-1] + 1)
    # 0 terpasang saat SIAP_HOME
    pel_home = []
    for i, (t, k) in enumerate(r.transisi('lengan')):
        if k != 'SIAP_HOME' or t <= 0:
            continue
        j = r.i_pose(t + 0.1)
        lek = [nm for nm in r.kubus if r.lekat(nm)[j]]
        if lek:
            pel_home.append((t, lek))
    sk = r.st.get('skenario_terjadi') or []
    t_norm = sk[-1]['t_kontroler'] if sk else None
    rss = [float(x['rss_gz_mb']) for x in csv.DictReader((r.folder / 'rtf.csv').open()) if x['rss_gz_mb']]
    rss = [x for x in rss if math.isfinite(x)]
    out = {'validasi_gagal': int((~aman).sum()), 'celah_link_min_m': float(celah[:, 0].min()),
           'celah_gripper_min_m': float(celah[:, 1].min()), **d_obj, 'kubus_model': len(r.kubus),
           'terpasang_saat_home': pel_home, 'tumpukan': tumpukan(r)[:5], 'kode': r.st['kode'],
           'rss_awal_mb': rss[0] if rss else None, 'rss_akhir_mb': rss[-1] if rss else None,
           'pemulihan': pemulihan(r, t_norm), 'referensi': referensi_kontinu(r)}
    out['rss_beda_mb'] = (rss[-1] - rss[0]) if rss else None
    out['lulus'] = bool(out['validasi_gagal'] == 0 and out['celah_link_min_m'] >= AM.CELAH
                        and out['celah_gripper_min_m'] >= AM.CELAH and d_obj['objek_sabuk_min_m'] >= AM.CELAH_OBJEK_SABUK
                        and d_obj['objek_lain_min_m'] >= AM.CELAH and len(r.kubus) == 8 and not pel_home
                        and not out['tumpukan'] and r.st['kode'] == 0 and out['rss_beda_mb'] is not None
                        and out['rss_beda_mb'] < RSS_MAKS and out['pemulihan'] is not None
                        and out['pemulihan']['lulus'])
    return out


def analisis(folder: Path, produksi: bool = False) -> dict:
    r = Run(folder)
    h = {'label': Path(folder).name, 'status': {k: r.st.get(k) for k in ('kode', 'selesai', 'transfer_selesai',
                                                                          'keadaan_akhir', 'peristiwa')},
         'referensi': referensi_kontinu(r), 'K-H2': k_h2(r), 'K-H3': k_h3(r), 'K-H4': k_h4(r), 'K-H5': k_h5(r),
         'K-H6': k_h6(r), 'K-H7': k_h7(r)}
    # perintah skenario: diterima bila minimal satu subsistem menerimanya (reset menulis satu baris per subsistem)
    per = {}
    for x in r.pl:
        if x['sumber'] == 'skenario':
            k = (x['t'], x['perintah'])
            per[k] = per.get(k, False) or x['diterima'] == '1'
    h['skenario'] = {'semua': len(per), 'diterima': sum(per.values())}
    if produksi:
        h['produksi'] = A.analisis(Path(folder))
        h['K-H10'] = k_h10(r, h['produksi'].get('transfer', []))
        h['produksi'].pop('transfer', None)
    return h


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    folder = Path(argv[0])
    h = analisis(folder, '--produksi' in argv)
    if '--kh11' in argv:
        h['K-H11'] = k_h11(Run(folder))
    if '--acak' in argv:
        h['K-H8'] = k_h8(Run(folder))
    (folder / 'analisis_hmi.json').write_text(json.dumps(h, indent=1, default=str))
    print(json.dumps({k: (v if k in ('referensi',) else
                          [x.get('lulus') for x in v] if isinstance(v, list) else
                          v.get('lulus') if isinstance(v, dict) else v)
                      for k, v in h.items() if k != 'status'}, default=str))


if __name__ == '__main__':
    main()
