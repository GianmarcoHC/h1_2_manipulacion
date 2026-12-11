"""Pruebas del servidor/cliente de camara, de los datasets y de la lectura de las manos (sin hardware)."""
import os
import sys
import threading
import time

import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)
import camara_servidor as cs  # noqa: E402
from reto import mano  # noqa: E402
from reto.camara import FuenteDataset, FuenteServidor, Fotograma, guardar  # noqa: E402


def _foto(n):
    color = np.full((48, 64, 3), n % 256, np.uint8)
    prof = np.full((48, 64), 1000 + n, np.uint16)
    prof[0, 0] = 0
    return Fotograma(n, float(n), time.time(), color, prof, {"origen": "prueba"})


def test_servidor_y_cliente_de_camara():
    ultimo, parar = cs.Ultimo(), threading.Event()
    ultimo.meta = {"origen": "prueba", "fx": 100.0}
    srv = cs.servir(ultimo, 5591, parar)
    try:
        for n in (1, 2):
            ultimo.poner(_foto(n))
        cli = FuenteServidor(5591)
        assert cli.meta()["origen"] == "prueba"
        f = cli.siguiente()
        assert f.n == 2 and f.color.shape == (48, 64, 3) and f.prof[1, 1] == 1002
        assert abs(f.validos() - (1 - 1 / (48 * 64))) < 1e-9
        assert cli.siguiente() is None                  # no hay uno mas nuevo en 1 s
        ultimo.poner(_foto(3))
        assert cli.siguiente().n == 3
        cli.cerrar()
    finally:
        parar.set()
        srv.shutdown()


def test_dataset_ida_y_vuelta(tmp_path):
    import json
    with open(tmp_path / "meta.json", "w") as f:
        json.dump({"origen": "prueba"}, f)
    for n in (5, 6, 7):
        guardar(str(tmp_path), _foto(n))
    d = FuenteDataset(str(tmp_path))
    assert len(d) == 3
    ns = []
    while (f := d.siguiente()) is not None:
        ns.append(f.n)
        assert f.prof.dtype == np.uint16 and f.color.dtype == np.uint8
    assert ns == [5, 6, 7]


class _Resp:
    def __init__(self, regs):
        self.registers = regs

    def isError(self):
        return False


class _ClienteFalso:
    """Imita a pymodbus: registros de una mano con el indice apretando y un error en el menique."""
    REGS = {mano.ANGLE_ACT: [1000, 1000, 1000, 400, 300, 1000], mano.FORCE_ACT: [0, 0, 0, 350, 65536 - 20, 0],
            mano.FORCE_SET: [500] * 6, mano.CURRENT: [0] * 6, mano.ERROR: [0x0500, 0, 0],
            mano.STATUS: [0, 0, 0], mano.TEMP: [0x2021, 0x2223, 0x2425]}

    def __init__(self):
        self.lecturas = []

    def read_holding_registers(self, a, n, slave):
        self.lecturas.append((a, n))
        return _Resp(self.REGS[a][:n])

    def connect(self):
        return True

    def close(self):
        pass


def test_lectura_de_la_mano_sin_escribir():
    c = _ClienteFalso()
    m = mano.LectorMano("izquierda", cliente=c)
    e = m.estado()
    assert list(e.angulo) == [1000, 1000, 1000, 400, 300, 1000]
    assert e.fuerza[3] == 350 and e.fuerza[4] == -20                 # con signo
    assert list(e.error) == [5, 0, 0, 0, 0, 0]                        # byte alto primero
    x = m.extra()
    assert list(x["temperatura"]) == [0x20, 0x21, 0x22, 0x23, 0x24, 0x25]
    # cada grupo se lee por separado (nunca el bloque 1546..1620)
    assert all(n <= 6 for _, n in c.lecturas)
