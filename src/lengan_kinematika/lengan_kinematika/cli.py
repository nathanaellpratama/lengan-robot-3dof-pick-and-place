"""Kalkulator FK/IK dari terminal.

    ros2 run lengan_kinematika hitung fk 1.206 -0.265 0.745
    ros2 run lengan_kinematika hitung ik 0.2 0.1 0.15
"""
import argparse
import math

import numpy as np

from lengan_kinematika import kinematika as K
from lengan_kinematika import validasi as V


def main():
    ap = argparse.ArgumentParser(description='FK/IK lengan 3-DOF')
    sub = ap.add_subparsers(dest='mode', required=True)
    a = sub.add_parser('fk', help='sudut sendi (rad) -> posisi ujung (m)')
    a.add_argument('q', type=float, nargs=3)
    b = sub.add_parser('ik', help='posisi ujung (m) -> semua solusi sudut sendi')
    b.add_argument('p', type=float, nargs=3)
    b.add_argument('--siku', choices=['atas', 'bawah'], default='atas')
    arg = ap.parse_args()

    np.set_printoptions(precision=5, suppress=True)
    if arg.mode == 'fk':
        q = arg.q
        print(f'p (bentuk tertutup) = {K.fk(q)}')
        print(f'p (matriks DH)      = {K.fk_dh(q)[:3, 3]}')
        print(f'dalam batas sendi   = {K.dalam_batas(q)}')
        print(f'det J               = {K.det_jacobian(q):+.3e}')
        for s in K.cek_singularitas(q):
            print(f'SINGULAR: {s}')
        h = V.validasi(q)
        print(f'validasi fisik      = {h}')
        print('  z terendah (mm)   = ' + ', '.join(f'{k} {v * 1000:+.1f}' for k, v in h.z_min.items()))
        print(f'  celah link3 (mm)  = kolom {h.celah_kolom * 1000:+.1f}, alas {h.celah_alas * 1000:+.1f}')
        return

    p = arg.p
    print(f'jarak dari bahu = {K.jarak_dari_bahu(p):.4f} m '
          f'(rentang [{K.JANGKAU_MIN:.4f}, {K.JANGKAU_MAKS:.4f}])')
    try:
        semua = K.ik_semua(p)
    except K.IKError as e:
        print(f'TIDAK ADA SOLUSI: {e}')
        return
    for s in semua:
        galat = math.dist(K.fk(s.q), p)
        print(f'{s}  galat FK={galat:.1e} m  det J={K.det_jacobian(s.q):+.2e}')
        print(f'    fisik: {V.validasi(s.q)}')
    try:
        print(f'dipilih matematis (siku {arg.siku}): {K.ik(p, siku=arg.siku)}')
    except K.IKError as e:
        print(f'TIDAK ADA SOLUSI VALID: {e}')
        return
    try:
        print(f'dipilih aman fisik (siku {arg.siku}): {V.ik_aman(p, siku=arg.siku)}')
    except K.IKError as e:
        print(f'TIDAK ADA SOLUSI AMAN: {e}')


if __name__ == '__main__':
    main()
