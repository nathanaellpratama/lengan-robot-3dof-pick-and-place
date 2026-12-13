"""Metrik kinerja dari data rekaman kontroler (tanpa ROS).

Data = array baris per langkah 1 ms dengan kolom KOLOM (sama dengan log plugin C++).
"""
from __future__ import annotations

import numpy as np

from lengan_kinematika import skala as SK

from lengan_kinematika import kinematika as K
from lengan_kinematika import validasi as V

# q, qd = keadaan ASLI simulator; qu = posisi yang dibaca kontroler (= q bila derau mati).
# Kolom qu ditambahkan di tahap 5 (di akhir, sehingga CSV lama 33 kolom tetap terbaca).
KOLOM = (['t', 't_dinding', 't_ros']
         + [f'{n}{j}' for n in ('qr', 'qdr', 'q', 'qd', 'tau', 'tau_g', 'integral', 'kp', 'ki', 'kd',
                                'qu')
            for j in (1, 2, 3)])
IDX = {k: i for i, k in enumerate(KOLOM)}

PITA_STEP = 0.02         # pita settling step: 2% dari besar lompatan (per sendi)
PITA_STEP_MIN = 1e-3     # rad, batas bawah pita step
PITA_UJUNG = SK.panjang(1e-3)        # m, pita settling posisi ujung lengan di titik henti (praktis)
PITA_UJUNG_HALUS = SK.panjang(1e-4)  # m, pita settling halus (membedakan kontroler yang sama-sama < 1 mm)

# Kriteria keberhasilan satu run (dibekukan di tahap 5 langkah 2, sebelum ada hasil fuzzy)
TOL_GRIPPER = SK.panjang(1e-3)       # m, galat ujung di akhir masa diam ambil/letak (saat gripper bertindak)
TOL_HOME = SK.panjang(1e-3)          # m, galat ujung di akhir rekaman
STABIL_GALAT = 1e-3      # rad, rentang (maks - min) galat sendi pada 0.5 s terakhir
STABIL_QD = 1e-2         # rad/s, kecepatan sendi maks pada 0.5 s terakhir
# Khusus skenario sensor berderau (keputusan pengguna 2026-12-08): lengan bergetar halus akibat
# derau torsi sehingga |qd| maks tidak bermakna; dipakai RMS qd dan rentang POSISI asli
STABIL_QD_RMS_DERAU = 2e-2   # rad/s, RMS kecepatan sendi (asli) pada 0.5 s terakhir
STABIL_Q_RENTANG_DERAU = 1e-3  # rad, rentang posisi sendi (asli) pada 0.5 s terakhir


def kolom(data, nama):
    """data[:, kolom] untuk 'q' -> (n,3), atau satu kolom 't'."""
    if nama in IDX:
        return data[:, IDX[nama]]
    return data[:, [IDX[f'{nama}{j}'] for j in (1, 2, 3)]]


def fk_banyak(q):
    return np.array([K.fk(x) for x in q])


def waktu_settling(t, galat, pita, t0):
    """Waktu sejak t0 sampai galat (>=0) masuk pita dan TIDAK keluar lagi sampai akhir jendela.
    0 bila selalu di dalam pita; nan bila di akhir jendela masih di luar pita."""
    luar = galat > pita
    if not luar.any():
        return 0.0
    if luar[-1]:
        return float('nan')
    i = np.nonzero(luar)[0][-1]
    return float(t[i + 1] - t0)


def metrik_henti(t, q, p, h):
    """Overshoot dan settling time di satu titik henti selama jendela [t_tiba, t_lanjut]."""
    m = (t >= h.t_tiba) & (t <= h.t_lanjut)
    if m.sum() < 2:
        return None
    tt, qq, pp = t[m], q[m], p[m]
    dq = h.q_target - h.q_awal_segmen
    arah = np.sign(dq)
    # overshoot = lewat dari target searah gerak (rad); persen terhadap besar gerak segmen
    lewat = np.maximum((arah * (qq - h.q_target)).max(axis=0), 0.0)
    lewat[np.abs(dq) < 1e-9] = 0.0
    persen = np.where(np.abs(dq) > 1e-3, 100.0 * lewat / np.maximum(np.abs(dq), 1e-12), np.nan)
    p_target = K.fk(h.q_target)
    galat_ujung = np.linalg.norm(pp - p_target, axis=1)
    hasil = dict(nama=h.nama, t_tiba=h.t_tiba, jendela=h.t_lanjut - h.t_tiba,
                 overshoot_rad=lewat, overshoot_persen=persen,
                 galat_ujung_saat_tiba_mm=1000 * galat_ujung[0],
                 galat_ujung_akhir_mm=1000 * galat_ujung[-1])
    if h.nama == 'step':
        pita = np.maximum(PITA_STEP * np.abs(dq), PITA_STEP_MIN)
        hasil['settling_sendi_s'] = np.array([
            waktu_settling(tt, np.abs(qq[:, j] - h.q_target[j]), pita[j], h.t_tiba) for j in range(3)])
        hasil['settling_s'] = float(np.max(hasil['settling_sendi_s']))
    else:
        hasil['settling_s'] = waktu_settling(tt, galat_ujung, PITA_UJUNG, h.t_tiba)
        hasil['settling_halus_s'] = waktu_settling(tt, galat_ujung, PITA_UJUNG_HALUS, h.t_tiba)
    return hasil


def hitung(data, rencana, tau_maks=SK.EFFORT_MAKS):
    """Semua metrik satu run."""
    t = kolom(data, 't')
    q, qr, tau = kolom(data, 'q'), kolom(data, 'qr'), kolom(data, 'tau')
    p, pr = fk_banyak(q), fk_banyak(qr)
    from .skenario import HOME, T_MULAI
    out = {}

    # --- loop kontrol ---
    tw, tros = kolom(data, 't_dinding'), kolom(data, 't_ros')
    dw = np.diff(tw) * 1000
    out['loop'] = dict(
        jumlah_langkah=int(len(t)),
        dt_kontroler_ms=float(np.median(np.diff(t)) * 1000),
        # label waktu ROS vs waktu kontroler: selisih tetap (offset) = satu update per langkah
        label_ros_selisih_maks_ms=float(np.abs((tros - tros[0]) - (t - t[0])).max() * 1000),
        frekuensi_hz=float((len(t) - 1) / (tros[-1] - tros[0])),
        dinding_per_langkah_ms=dict(rata=float(dw.mean()), std=float(dw.std()),
                                    p99=float(np.percentile(dw, 99)), maks=float(dw.max())),
        rtf=float((t[-1] - t[0]) / (tw[-1] - tw[0])))

    # --- awal: lengan langsung ditahan setelah spawn ---
    m0 = t <= min(T_MULAI, t[-1])
    out['awal'] = dict(dev_maks_rad=np.abs(q[m0] - HOME).max(axis=0),
                       dev_ujung_maks_mm=1000 * np.linalg.norm(p[m0] - K.fk(HOME), axis=1).max(),
                       lompatan_torsi_maks=np.abs(np.diff(tau[t < T_MULAI], axis=0)).max(axis=0))

    # --- pelacakan selama referensi aktif + waktu tunggu ---
    mt = t >= (T_MULAI if rencana.traj is not None else t[0])
    e = qr[mt] - q[mt]
    eu = np.linalg.norm(pr[mt] - p[mt], axis=1)
    out['pelacakan'] = dict(rmse_rad=np.sqrt((e ** 2).mean(axis=0)),
                            galat_maks_rad=np.abs(e).max(axis=0),
                            rmse_ujung_mm=1000 * float(np.sqrt((eu ** 2).mean())),
                            galat_ujung_maks_mm=1000 * float(eu.max()))

    # --- torsi ---
    # lompatan = |tau(k) - tau(k-1)| terbesar (N·m per langkah 1 ms): syarat "Ki tidak membuat
    # torsi melompat"; variasi = sum |dtau| / durasi (N·m/s): ukuran chattering/kehalusan.
    # Keduanya di jendela pelacakan (lompatan saat start ada di out['awal'])
    i = np.nonzero(mt)[0]
    dtau = np.abs(np.diff(tau[max(i[0] - 1, 0):i[-1] + 1], axis=0))   # termasuk lompatan tepat di T_MULAI
    dur = max(float(t[mt][-1] - t[mt][0]), 1e-9)
    out['torsi'] = dict(maks=np.abs(tau).max(axis=0),
                        rms=np.sqrt((tau[mt] ** 2).mean(axis=0)),
                        persen_jenuh=100.0 * (np.abs(tau) >= tau_maks - 1e-9).mean(axis=0),
                        lompatan_maks=dtau.max(axis=0),
                        variasi_per_s=dtau.sum(axis=0) / dur)

    # --- akhir rekaman: galat tunak dan tanda kestabilan ---
    # stabil = galat hampir konstan dan kecepatan kecil di 0.5 s terakhir (tidak berosilasi atau
    # menyimpang); besar galat akhirnya sendiri dinilai oleh syarat 'akhir';
    # integral akhir = torsi yang "dipelajari" integrator (mis. melawan beban yang tidak ada di G)
    ma = t >= t[-1] - 0.5
    out['akhir'] = dict(galat_rad=qr[-1] - q[-1],
                        galat_ujung_mm=1000 * float(np.linalg.norm(pr[-1] - p[-1])),
                        galat_maks_05s_rad=np.abs(qr[ma] - q[ma]).max(axis=0),
                        galat_rentang_05s_rad=np.ptp(qr[ma] - q[ma], axis=0),
                        qd_maks_05s=np.abs(kolom(data, 'qd')[ma]).max(axis=0),
                        qd_rms_05s=np.sqrt((kolom(data, 'qd')[ma] ** 2).mean(axis=0)),
                        q_rentang_05s_rad=np.ptp(q[ma], axis=0),
                        integral=kolom(data, 'integral')[-1])

    # --- titik henti: overshoot dan settling time ---
    out['henti'] = [x for x in (metrik_henti(t, q, p, h) for h in rencana.henti
                                if h.t_lanjut - h.t_tiba > 0.05) if x is not None]

    # --- jalur aktual aman (lantai/kolom), dicek tiap 10 ms ---
    z_min, celah, langgar = np.inf, np.inf, 0
    for x in q[::10]:
        hv = V.validasi(x)
        z_min = min(z_min, min(hv.z_min.values()))
        celah = min(celah, hv.celah_kolom)
        langgar += not hv.aman
    out['jalur_aktual'] = dict(z_min_mm=1000 * z_min, celah_kolom_min_mm=1000 * celah,
                               pose_tak_aman=int(langgar))
    out['keberhasilan'] = keberhasilan(out, getattr(rencana, 'derau', False))
    return out


def keberhasilan(m, derau: bool = False):
    """Run dianggap berhasil bila SEMUA syarat terpenuhi (syarat yang tidak berlaku dilewati):
    jalur aktual aman, galat ujung di akhir masa diam ambil/letak <= TOL_GRIPPER, galat ujung
    akhir <= TOL_HOME, dan stabil (0.5 s terakhir: rentang galat <= STABIL_GALAT dan |qd| <=
    STABIL_QD, yaitu tidak berosilasi atau menyimpang). Skenario berderau: rentang posisi asli
    <= STABIL_Q_RENTANG_DERAU dan RMS qd asli <= STABIL_QD_RMS_DERAU (qd maks tetap dilaporkan)."""
    syarat = {'jalur_aman': m['jalur_aktual']['pose_tak_aman'] == 0}
    for h in m['henti']:
        if h['nama'] in ('ambil', 'letak'):
            syarat[f"gripper_{h['nama']}"] = h['galat_ujung_akhir_mm'] <= 1000 * TOL_GRIPPER
    syarat['akhir'] = m['akhir']['galat_ujung_mm'] <= 1000 * TOL_HOME
    if derau:
        syarat['stabil'] = bool((m['akhir']['q_rentang_05s_rad'] <= STABIL_Q_RENTANG_DERAU).all()
                                and (m['akhir']['qd_rms_05s'] <= STABIL_QD_RMS_DERAU).all())
    else:
        syarat['stabil'] = bool((m['akhir']['galat_rentang_05s_rad'] <= STABIL_GALAT).all()
                                and (m['akhir']['qd_maks_05s'] <= STABIL_QD).all())
    syarat = {k: bool(v) for k, v in syarat.items()}
    return dict(syarat=syarat, berhasil=all(syarat.values()),
                syarat_stabil='derau (RMS qd, rentang q)' if derau else 'standar (rentang galat, qd maks)')


def ringkas_angka(daftar):
    """Rata-rata, simpangan baku, min, maks dari beberapa run (elemen skalar atau array)."""
    a = np.array(daftar, dtype=float)
    return dict(rata=a.mean(axis=0), std=a.std(axis=0, ddof=1) if len(a) > 1 else np.zeros_like(a[0]),
                min=a.min(axis=0), maks=a.max(axis=0))
