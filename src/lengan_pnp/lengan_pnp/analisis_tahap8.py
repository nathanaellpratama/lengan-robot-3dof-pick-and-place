"""Tahap 8: metrik per run, tabel, dan grafik (docs/tahap8_rancangan.md bagian 4, 5, 7).

    LENGAN_SKALA=4 ros2 run lengan_pnp analisis_tahap8            # hitung (yang belum ada) + tabel + grafik
    LENGAN_SKALA=4 ros2 run lengan_pnp analisis_tahap8 --hitung-ulang

Data E1 0 / 6,4 / 12,8 kg dibaca dari hasil/skala4/tahap7 (tidak diubah); metriknya dihitung dengan
program yang sama dan disimpan di tahap8/metrik/. Keluaran: docs/tahap8_hasil/.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from lengan_eksperimen import jalankan as J
from lengan_eksperimen import metrik as M
from lengan_eksperimen import skenario as S
from lengan_kinematika import kinematika as K
from lengan_kinematika import skala as SK
from lengan_pnp import gripper as GR
from lengan_pnp import kriteria as KR
from lengan_pnp import misi as MI
from lengan_pnp import tahap7 as T7
from lengan_pnp import tahap8 as T8
from lengan_pnp import uji_7b as U
from lengan_pnp.regresi_7a import banding_csv
from lengan_pnp.ringkas_tahap7 import mcnemar_eksak, wilson

NAN = float('nan')
NAMA = {'pid_nominal': 'PID nominal', 'pid_tinggi': 'PID tinggi', 'fuzzy': 'PID-fuzzy'}
PITA, PITA_HALUS = M.PITA_UJUNG, M.PITA_UJUNG_HALUS
DIAM_QD, DIAM_GALAT = 0.01, PITA_HALUS            # syarat diam sebelum lepas (E3)


def settling(t, e, pita, t0):
    return M.waktu_settling(t, e, pita, t0)


# ------------------------------------------------------------------ metrik satu run
def metrik_misi(f: Path, r: S.Rencana, tujuan, massa: float) -> dict:
    h = KR.nilai(f, 1, r, tujuan, massa)
    d = np.loadtxt(f / 'run1.csv', delimiter=',', skiprows=1)
    m = M.hitung(d, r)
    t, q, qr = M.kolom(d, 't'), M.kolom(d, 'q'), M.kolom(d, 'qr')
    qd, qdr = M.kolom(d, 'qd'), M.kolom(d, 'qdr')
    p = M.fk_banyak(q)
    o = {'rmse_ujung_mm': m['pelacakan']['rmse_ujung_mm'], 'galat_puncak_mm': m['pelacakan']['galat_ujung_maks_mm'],
         'angkat_puncak_mm': h['jendela_angkat']['galat_ujung_maks_mm'],
         'angkat_rmse_mm': h['jendela_angkat']['rmse_ujung_mm'],
         'lepas_puncak_mm': h['jendela_lepas']['galat_ujung_maks_mm'],
         'galat_saat_lekat_mm': h['galat_ujung_saat_lekat_mm'], 'galat_saat_lepas_mm': h['galat_ujung_saat_lepas_mm']}
    for hh in r.henti:
        if hh.nama not in ('ambil', 'letak', 'home'):
            continue
        w = (t >= hh.t_tiba) & (t <= hh.t_lanjut)
        arah = np.sign(hh.q_target - hh.q_awal_segmen)
        lewat = np.maximum((arah * (q[w] - hh.q_target)).max(axis=0), 0)
        lewat[np.abs(hh.q_target - hh.q_awal_segmen) < 1e-9] = 0
        eu = np.linalg.norm(p[w] - K.fk(hh.q_target), axis=1)
        panjang = float(np.linalg.norm(K.fk(hh.q_target) - K.fk(hh.q_awal_segmen)))
        o[f'overshoot_{hh.nama}_mrad'] = float(1e3 * lewat.max())
        o[f'settling_4mm_{hh.nama}_s'] = settling(t[w], eu, PITA, hh.t_tiba)
        o[f'settling_04mm_{hh.nama}_s'] = settling(t[w], eu, PITA_HALUS, hh.t_tiba)
        o[f'settling_2persen_{hh.nama}_s'] = settling(t[w], eu, 0.02 * panjang, hh.t_tiba)
    for j in range(3):
        o[f'tau_puncak_j{j + 1}'] = float(m['torsi']['maks'][j])
        o[f'tau_rms_j{j + 1}'] = float(m['torsi']['rms'][j])
        o[f'tau_variasi_j{j + 1}'] = float(m['torsi']['variasi_per_s'][j])
        o[f'tau_lompatan_j{j + 1}'] = float(m['torsi']['lompatan_maks'][j])
        o[f'getaran_akhir_j{j + 1}'] = float(m['akhir']['qd_rms_05s'][j])
    o['persen_jenuh'] = float(np.max(m['torsi']['persen_jenuh']))
    a = KR._t_henti(r, 'ambil')[1]
    w = (t >= a + KR.JENDELA_ANGKAT) & (t <= KR._t_henti(r, 'letak')[0])
    g = np.sqrt(((qd[w] - qdr[w]) ** 2).mean(axis=0)) if w.sum() > 200 else np.full(3, NAN)
    for j in range(3):
        o[f'getaran_bawa_j{j + 1}'] = float(g[j])
    oa = h.get('objek_akhir', {})
    o.update(objek_ke_tujuan_mm=oa.get('xy_ke_tujuan_mm', NAN), objek_z_mm=oa.get('z_minus_a2_mm', NAN),
             terangkat_setelah_s=h.get('terangkat_setelah_s', NAN),
             geser_sebelum_terangkat_mm=h.get('geser_xy_sebelum_terangkat_mm', NAN),
             lekat_jarak_mm=1e3 * h.get('kejadian', {}).get('lekat', {}).get('jarak', NAN),
             lekat_qd=h.get('kejadian', {}).get('lekat', {}).get('qd_maks', NAN))
    o['K1'] = True
    for k in ('K2', 'K3', 'K4', 'K5', 'K6', 'K7'):
        o[k] = h['syarat'][k]
    o['berhasil'], o['kategori_gagal'] = h['berhasil'], h.get('kategori_gagal')
    if not h['berhasil'] and o['kategori_gagal'] is None:
        o['kategori_gagal'] = next(k for k in ('K4', 'K6', 'K7') if h['syarat'][k] is False)
    o['syarat_tahap5_gagal'] = ';'.join(k for k, v in m['keberhasilan']['syarat'].items() if not v)
    return o


def seri_e3(f: Path):
    """(waktu sejak lepas, galat ujung mm, dz mm, data) E3."""
    d = np.loadtxt(f / 'run1.csv', delimiter=',', skiprows=1)
    t = M.kolom(d, 't')
    e = 1e3 * (M.fk_banyak(M.kolom(d, 'q')) - M.fk_banyak(M.kolom(d, 'qr')))
    return t - T8.T_LEPAS_E3, np.linalg.norm(e, axis=1), e[:, 2], d


def metrik_e3(f: Path) -> dict:
    t, e, dz, d = seri_e3(f)
    qd, tau = M.kolom(d, 'qd'), M.kolom(d, 'tau')
    a, b = (t >= -0.5) & (t < 0), t >= -1e-9
    te, ee, zz = t[b], e[b], dz[b]
    i = int(np.argmax(ee))
    iz = int(np.argmax(zz))
    dt = np.abs(np.diff(tau[np.nonzero(b)[0][0] - 1:], axis=0))
    o = {'puncak_mm': float(ee[i]), 'waktu_puncak_s': float(te[i]), 'dz_puncak_mm': float(zz[i]),
         'pulih_4mm_s': settling(te, ee, 1e3 * PITA, 0.0), 'pulih_04mm_s': settling(te, ee, 1e3 * PITA_HALUS, 0.0),
         'settling_2persen_s': settling(te, ee, 0.02 * ee[i], 0.0),
         'lonjakan_balik_persen': float(100 * max(0.0, -zz[iz:].min()) / zz[iz]) if zz[iz] > 0 else NAN,
         'integral_galat_mm_s': float(ee.sum() * 1e-3),
         'pra_qd_maks': float(np.abs(qd[a]).max()), 'pra_galat_maks_mm': float(e[a].max()),
         'muncul_puncak_mm': float(e[t < 0].max())}
    o['diam'] = bool(o['pra_qd_maks'] <= DIAM_QD and o['pra_galat_maks_mm'] <= 1e3 * DIAM_GALAT)
    for j in range(3):
        o[f'tau_puncak_j{j + 1}'] = float(np.abs(tau).max(axis=0)[j])
        o[f'tau_puncak_setelah_lepas_j{j + 1}'] = float(np.abs(tau[b]).max(axis=0)[j])
        o[f'tau_variasi_j{j + 1}'] = float(dt.sum(axis=0)[j] / (te[-1] - te[0]))
        o[f'tau_lompatan_j{j + 1}'] = float(dt.max(axis=0)[j])
        o[f'getaran_akhir_j{j + 1}'] = float(np.sqrt((qd[t >= t[-1] - 0.5] ** 2).mean(axis=0))[j])
        o[f'getaran_pra_lepas_j{j + 1}'] = float(np.sqrt((qd[a] ** 2).mean(axis=0))[j])
    o['persen_jenuh'] = float(100 * (np.abs(tau) >= SK.EFFORT_MAKS - 1e-9).any(axis=1).mean())
    kp, pose = MI.baca_pose(f / 'run1_pose.csv')
    po = np.column_stack([U.kolom(kp, pose, f'kubus_{c}') for c in 'xyz'])
    lek = U.kolom(kp, pose, 'kubus_lekat') > 0.5
    j0 = int(np.nonzero(lek)[0][-1]) + 1
    w = (np.arange(len(po)) >= j0) & (po[:, 2] > MI.A)              # masih di udara
    o['objek_geser_jatuh_mm'] = float(1e3 * np.linalg.norm(po[w, :2] - po[j0, :2], axis=1).max())
    rel = U.rel_tool(kp, pose)[lek]
    o['rel_berubah_maks_mm'] = float(1e3 * np.linalg.norm(rel - rel[0], axis=1).max())
    o['iterasi_lepas'] = next(k['iterasi'] for k in MI.baca_kejadian(f / 'run1_kejadian.csv') if k['jenis'] == 'lepas')
    return o


def daftar_data() -> list[tuple]:
    """(tugas, folder data) semua run: baru + data tahap 7 yang dipakai ulang."""
    out = [(t, t.folder) for t in T8.daftar()]
    for k in T8.KONTROLER:
        for m in T8.MASSA_LAMA:
            out.append((T8.Tugas('E1_utama', 'utama', k, m), T7.folder_run('utama', T7.UTAMA, k, m)))
            for p in T7.muat_pasangan('evaluasi'):
                out.append((T8.Tugas('E1_acak', p.nama, k, m), T7.folder_run('evaluasi', p, k, m)))
    return out


def f_metrik(t) -> Path:
    return T8.AKAR / 'metrik' / (t.id.replace('/', '__') + '.json')


def hitung_satu(a) -> tuple[str, dict]:
    t, f = a
    if t.jenis == 'E3':
        o = metrik_e3(f)
    else:
        # K1 sudah dicek sebelum run; di sini referensi hanya dibangun ulang (tanpa validasi per 1 ms)
        S.T.validasi_lintasan = lambda traj, **_: S.T.HasilLintasan(0, 0.0, 0.0, np.zeros(3), np.zeros(3))
        r, _ = T8.rencana_dunia(t)
        o = metrik_misi(f, r, T8.pasangan(t.pasangan).tujuan, t.massa)
    o = {'kel': t.kel, 'pasangan': t.pasangan, 'kontroler': t.kontroler, 'massa': t.massa, 'benih': t.benih,
         'sumber': 'tahap7' if 'tahap7' in f.parts else 'tahap8', **o}
    ff = f_metrik(t)
    ff.parent.mkdir(parents=True, exist_ok=True)
    ff.write_text(json.dumps(J.ke_json(o), indent=1))
    return t.id, o


def hitung(ulang=False, pekerja=12) -> list[dict]:
    ada = [(t, f) for t, f in daftar_data() if (f / 'run1.csv').exists()
           and (t.kel and ('tahap7' in f.parts or (f / 'sah.json').exists()))]
    kerja = [x for x in ada if ulang or not f_metrik(x[0]).exists()]
    print(f'{len(ada)} run ada dari {len(daftar_data())}; menghitung {len(kerja)}', flush=True)
    with ProcessPoolExecutor(pekerja) as ex:
        list(ex.map(hitung_satu, kerja))
    return [json.loads(f_metrik(t).read_text()) for t, _ in ada]


# ------------------------------------------------------------------ pemeriksaan ulangan dan pakai ulang
def pose_sama(a: Path, b: Path) -> bool:
    """Baris pose sama persis; ekor setelah akhir rekaman bisa berbeda panjang (saat Gazebo ditutup)."""
    x, y = a.read_text().split('\n'), b.read_text().split('\n')
    n = min(len(x), len(y)) - 1
    return abs(len(x) - len(y)) < 500 and x[:n] == y[:n]


def cek_ulangan() -> dict:
    out = {}
    for t in T8.daftar():
        if not t.kel.startswith('ulang') or not (t.folder / 'sah.json').exists():
            continue
        asli = (T7.folder_run('utama', T7.UTAMA, t.kontroler, t.massa) if t.jenis == 'E1'
                else T8.Tugas(t.jenis, 'utama', t.kontroler, t.massa).folder)
        if not (asli / 'run1.csv').exists():
            continue
        out[t.id] = {'log_kontroler': bool(banding_csv(t.folder / 'run1.csv', asli / 'run1.csv').get('identik')),
                     'pose_objek': pose_sama(t.folder / 'run1_pose.csv', asli / 'run1_pose.csv'),
                     'kejadian': (t.folder / 'run1_kejadian.csv').read_bytes() == (asli / 'run1_kejadian.csv').read_bytes()}
    return out


def cek_metrik_lama(H) -> dict:
    """Kriteria dari program tahap 8 harus sama dengan kriteria.json tahap 7 (data lama)."""
    beda, n = [], 0
    for t, f in daftar_data():
        if 'tahap7' not in f.parts:
            continue
        a, b = json.loads((f / 'kriteria.json').read_text()), json.loads(f_metrik(t).read_text())
        n += 1
        if a['berhasil'] != b['berhasil'] or abs(a['tahap5']['rmse_ujung_mm'] - b['rmse_ujung_mm']) > 1e-9 \
                or abs(a['jendela_angkat']['galat_ujung_maks_mm'] - b['angkat_puncak_mm']) > 1e-9:
            beda.append(t.id)
    return {'dibanding': n, 'beda': beda}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--hitung-ulang', action='store_true')
    ap.add_argument('--hanya-hitung', action='store_true')
    ap.add_argument('--pekerja', type=int, default=12)
    a = ap.parse_args(argv)
    H = hitung(a.hitung_ulang, a.pekerja)
    print('ulangan:', json.dumps(cek_ulangan(), indent=1))
    print('metrik data lama:', cek_metrik_lama(H))
    if not a.hanya_hitung:
        from lengan_pnp import laporan_tahap8 as L8
        L8.tulis(H)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
