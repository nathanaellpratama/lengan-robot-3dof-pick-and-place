"""Rintangan kotak statis (mis. konveyor tahap 7D) untuk validasi jembatan, tanpa ROS.

Berkas YAML:
    rintangan:
      - {nama: masuk_atas, pusat: [x, y, z], ukuran: [sx, sy, sz]}   # kotak sejajar sumbu world
Yang dicek: permukaan silinder link2 dan link3 (berujung datar, seperti URDF) harus berjarak
>= CELAH_MIN dari setiap kotak. Gripper dan objek yang dibawa dicek di lapisan misi
(lengan_pnp.konveyor.cek_rintangan), karena geometri gripper ada di paket tahap 7.
Tanpa rintangan (bawaan), validasi jembatan sama persis dengan tahap 6.
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

from lengan_kinematika import kinematika as K
from lengan_kinematika import skala as SK

CELAH_MIN = SK.panjang(2e-3)        # m (2 mm x s, sama dengan celah link-objek K1 tahap 7)


@dataclass(frozen=True)
class Kotak:
    nama: str
    pusat: tuple
    ukuran: tuple


def muat(path: str | Path) -> tuple[Kotak, ...]:
    if not path:
        return ()
    d = yaml.safe_load(Path(path).read_text()) or {}
    return tuple(Kotak(r['nama'], tuple(map(float, r['pusat'])), tuple(map(float, r['ukuran'])))
                 for r in d.get('rintangan', []))


def tulis(path: str | Path, kotak) -> None:
    Path(path).write_text(yaml.safe_dump({'rintangan': [
        {'nama': k.nama, 'pusat': [float(x) for x in k.pusat], 'ukuran': [float(x) for x in k.ukuran]}
        for k in kotak]}, sort_keys=False))


def titik_link(q, n=60, n_sud=24) -> np.ndarray:
    """Titik permukaan silinder link2 dan link3 + tutup ujungnya."""
    bahu, siku, ujung = np.array([0.0, 0.0, K.L1]), K.posisi_siku(q), K.fk(q)
    sud = np.linspace(0, 2 * np.pi, n_sud, endpoint=False)
    P = []
    for pa, pb, rr in ((bahu, siku, K.R2), (siku, ujung, K.R3)):
        u = (pb - pa) / np.linalg.norm(pb - pa)
        e1 = np.cross(u, [0.0, 0.0, 1.0])
        e1 = e1 / np.linalg.norm(e1) if np.linalg.norm(e1) > 1e-9 else np.array([1.0, 0.0, 0.0])
        e2 = np.cross(u, e1)
        ling = np.cos(sud)[:, None] * e1 + np.sin(sud)[:, None] * e2
        s = np.linspace(0, 1, n)[:, None, None]
        P.append((pa + s * (pb - pa) + rr * ling).reshape(-1, 3))
        for fr in (0.5, 1.0):
            P.append(pb + fr * rr * ling)
    return np.vstack(P)


def jarak_kotak(P, k: Kotak) -> float:
    """Jarak bertanda minimum titik P ke kotak (negatif = di dalam)."""
    d = np.abs(P - np.asarray(k.pusat)) - np.asarray(k.ukuran) / 2
    return float((np.linalg.norm(np.maximum(d, 0), axis=1) + np.minimum(d.max(axis=1), 0)).min())


def celah(q, kotak) -> float:
    if not kotak:
        return float('inf')
    P = titik_link(q)
    return min(jarak_kotak(P, k) for k in kotak)
