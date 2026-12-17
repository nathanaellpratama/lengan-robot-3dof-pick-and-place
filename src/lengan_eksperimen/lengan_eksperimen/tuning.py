"""Gain PID awal dengan penempatan kutub (pole placement) per sendi.

Dengan kompensasi gravitasi, tiap sendi kira-kira menjadi  M_jj qdd + B qd = u  (kopling
antarsendi dan beban dianggap gangguan). Dengan u = Kp e + Ki int(e) + Kd de, persamaan
karakteristik loop tertutup:

    M s^3 + (B + Kd) s^2 + Kp s + Ki = 0

Kutub diletakkan di s = -w, -w, -rho*w (tanpa osilasi):

    (s + w)^2 (s + rho w)  ->  Kd = (2 + rho) M w - B,  Kp = (1 + 2 rho) M w^2,  Ki = rho M w^3

(rho = 1: tiga kutub kembar, Kd = 3Mw - B, Kp = 3Mw^2, Ki = Mw^3)

M_jj diambil maksimum di sepanjang lintasan pick and place (paling lambat), lalu gain dicek di
simulasi (skenario step dan pnp) dan disesuaikan. Stabil selama inersia sebenarnya < 9x M.

    ros2 run lengan_eksperimen tuning --omega 30 30 40 --rho 0.5 --simulasi
"""
import argparse

import numpy as np

from lengan_kinematika import dinamika as D
from lengan_kinematika import skala as SK

from . import skenario as S


def inersia_lintasan():
    """M_jj maksimum di sepanjang referensi pick and place dan di HOME."""
    r = S.siapkan('pnp_kuintik')
    q, _, _ = r.traj.sampel(np.linspace(0, r.traj.durasi, 400))
    m = np.array([np.diag(D.matriks_inersia(x)) for x in np.vstack([q, S.HOME])])
    return m.max(axis=0), m.min(axis=0)


def gain(omega, M, rho=1.0, B=D.B_SENDI):
    """Kutub di -w, -w, -rho*w:  (s + w)^2 (s + rho w)
         Kd = (2 + rho) M w - B,  Kp = (1 + 2 rho) M w^2,  Ki = rho M w^3
    rho = 1: tiga kutub kembar. rho < 1: kutub integral lebih lambat (overshoot step lebih
    kecil, tetapi galat tunak, mis. akibat beban, hilang lebih lambat)."""
    omega, M = np.asarray(omega, float), np.asarray(M, float)
    return dict(kp=(1 + 2 * rho) * M * omega ** 2, ki=rho * M * omega ** 3,
                kd=np.maximum((2 + rho) * M * omega - B, 0.0))


def simulasi(param, rencana, dt=0.001, sub=2, beban=0.0, langkah_pertama_nol=False):
    """Loop tertutup pada MODEL dinamika (tervalidasi tahap 3) dengan algoritma yang sama
    dengan plugin C++: tau = G(q) + Kp e + I + Kd de, saturasi, anti-windup integrasi
    bersyarat, kecepatan dibatasi 3 rad/s seperti Gazebo. Mengembalikan array log (kolom
    metrik.KOLOM) supaya metrik dihitung dengan fungsi yang sama.
    `beban` (kg di ujung) hanya ada di plant; G(q) kontroler tetap tanpa beban.
    langkah_pertama_nol=True meniru Gazebo: langkah fisika pertama berjalan tanpa torsi."""
    from . import metrik as M
    kp, ki, kd = (np.asarray(param[k], float) for k in ('kp', 'ki', 'kd'))
    pakai_g = param.get('kompensasi_gravitasi', True)
    tmax = D.TORSI_MAKS
    q, qd = S.HOME.copy(), np.zeros(3)
    I = np.zeros(3)
    n = int(round(rencana.t_akhir / dt))
    out = np.zeros((n, len(M.KOLOM)))
    for k in range(1, n + 1):
        t = k * dt
        if rencana.traj is None or t < S.T_MULAI:
            qr, qdr = S.HOME, np.zeros(3)
        else:
            a, b, _ = rencana.traj.sampel(t - S.T_MULAI)
            qr, qdr = a[0], b[0]
        e, de = qr - q, qdr - qd
        tg = D.gravitasi(q) if pakai_g else np.zeros(3)
        i_calon = I + ki * e * dt
        u_calon = tg + kp * e + i_calon + kd * de
        u_sat = np.clip(u_calon, -tmax, tmax)
        terima = (u_sat == u_calon) | (e * u_calon < 0)
        I = np.where(terima, i_calon, I)
        tau = np.clip(tg + kp * e + I + kd * de, -tmax, tmax)
        out[k - 1] = np.concatenate([[t, t, t], qr, qdr, q, qd, tau, tg, I, kp, ki, kd])
        h = dt / sub
        tau_fisika = np.zeros(3) if (k == 1 and langkah_pertama_nol) else tau
        for _ in range(sub):                       # integrasi semi-implisit Euler
            qd = np.clip(qd + h * D.percepatan(q, qd, tau_fisika, beban), -SK.KECEPATAN_MAKS, SK.KECEPATAN_MAKS)
            q = q + h * qd
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--omega', type=float, nargs=3, default=[30.0, 30.0, 30.0], help='rad/s per sendi')
    ap.add_argument('--rho', type=float, default=1.0, help='rasio kutub integral')
    ap.add_argument('--simulasi', action='store_true',
                    help='uji gain di model: skenario step dan pnp_kuintik')
    a = ap.parse_args()
    m_maks, m_min = inersia_lintasan()
    g = gain(a.omega, m_maks, a.rho)
    print(f'M_jj sepanjang lintasan: min {np.round(m_min, 5)}, maks {np.round(m_maks, 5)} kg·m^2')
    print(f'omega = {a.omega} rad/s, rho = {a.rho}')
    for k in ('kp', 'ki', 'kd'):
        print(f'{k}: [{", ".join(f"{v:.4g}" for v in g[k])}]')
    if a.simulasi:
        from . import metrik as M
        for nama in ('step', 'pnp_kuintik'):
            r = S.siapkan(nama)
            m = M.hitung(simulasi(g, r), r)
            pl = m['pelacakan']
            print(f"[model] {nama}: RMSE ujung {pl['rmse_ujung_mm']:.3f} mm, galat ujung maks "
                  f"{pl['galat_ujung_maks_mm']:.3f} mm, torsi maks {np.round(m['torsi']['maks'], 2)}")
            for h in m['henti']:
                print(f"   {h['nama']}: overshoot {np.round(np.nan_to_num(h['overshoot_persen']), 1)} %, "
                      f"settling {h['settling_s']:.3f} s")


if __name__ == '__main__':
    main()
