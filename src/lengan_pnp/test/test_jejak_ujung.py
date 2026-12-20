"""Node jejak ujung (V5): penyimpan titik FIFO, jarak minimum, reset, titik = FK."""
import numpy as np

from lengan_kinematika import kinematika as K
from lengan_pnp import jejak_ujung as JU


def test_jejak_fifo_dan_jarak_min():
    j = JU.Jejak(maks_titik=5, jarak_min=0.01)
    assert j.tambah((0, 0, 0)) and not j.tambah((0.005, 0, 0)) and j.tambah((0.02, 0, 0))
    for i in range(10):
        j.tambah((1 + i, 0, 0))
    assert len(j.titik) == 5 and j.titik[-1][0] == 10
    j.reset()
    assert len(j.titik) == 0


def test_jejak_titik_sama_dengan_fk():
    q = (0.3, 0.5, -1.0)
    j = JU.Jejak(10, 0.0)
    j.tambah(K.fk(q))
    assert np.allclose(j.titik[0], K.fk(q))
