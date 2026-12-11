"""Nivel 1: dianas en la camara virtual, plan de toque, camino del cuerpo, servicio de brazos y Modbus de la mano."""
import socket
import time

import numpy as np
import pytest

from reto import config, mesa


def test_camino_recorre_los_puntos_de_paso_con_una_minima_sacudida():
    from reto.cuerpo import Camino
    qs = np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 2.0]])
    c = Camino(qs, 4.0)
    assert np.allclose(c.en(c.t0), qs[0]) and np.allclose(c.en(c.t0 + 4.0), qs[-1])
    # A mitad de tiempo, mitad del recorrido (1 de 3 en la primera junta... el reparto es por distancia)
    q = c.en(c.t0 + 2.0)
    assert q[0] == pytest.approx(1.0) and q[1] == pytest.approx(0.5, abs=1e-9)
    # Sin saltos: muestras seguidas cerca
    ts = np.linspace(0, 4, 400)
    Q = np.array([c.en(c.t0 + t) for t in ts])
    assert np.max(np.abs(np.diff(Q, axis=0))) < 0.05


def test_dianas_en_la_camara_virtual():
    cs = pytest.importorskip("camara_servidor")
    import sys
    import os
    sys.path.insert(0, os.path.join(config.RAIZ, "sim"))
    import mundo
    from reto import dianas
    cfg = config.cargar()
    for sem in (0, 5):
        try:
            cam = cs.CamaraVirtual(cfg, cs.cargar_imperfecciones("robot_real"), escena="dianas", semilla=sem)
        except Exception as e:  # noqa: BLE001
            pytest.skip(f"sin render de MuJoCo: {e}")
        fs = [cam.fotograma() for _ in range(3)]
        cam.cerrar()
        R, t = mesa.pose_camara(cfg, "referencia")
        res = dianas.detectar(fs, cfg, R, t)
        verdad = mundo.dianas(cfg, sem)
        assert len(res.dianas) == len(verdad)
        for d in res.dianas:
            assert min(np.hypot(d.p[0] - x, d.p[1] - y) for x, y, _ in verdad) < 0.003


def test_plan_toca_con_la_yema_sobre_la_diana():
    from reto.cinematica import Cinematica
    from reto.choques import Choques
    from reto import tocar
    from reto.mano import SENALAR
    cfg = config.cargar()
    cin, ch = Cinematica(cfg), Choques(cfg)
    z = cfg["escena"]["mesa"]["alto"] - cfg["cinematica"]["altura_pelvis"]
    esp = np.radians(cfg["cuerpo"]["pose_espera_brazos_deg"])
    p_d = np.array([0.50, -0.08, z])
    plan = tocar.elegir(cin, ch, p_d, (0, 0, 1), {"izquierda": esp[:7], "derecha": esp[7:]},
                        dict(cfg["nivel1"], correccion_mano_m=None))    # sin el desfase del brazo real
    assert plan is not None and plan.lado == "derecha"
    ch.poner({plan.lado: plan.q_contacto}, dedos={plan.lado: SENALAR})
    p = ch.punto_mas_bajo(plan.lado, tocar.FALANGE[plan.lado])
    assert np.linalg.norm(p - p_d) < 0.002                       # el punto mas bajo del indice, en la diana
    assert plan.holgura_m >= cfg["nivel1"]["holgura"] and plan.desvio_mm <= 2.0
    # Lejos del alcance: sin plan (no se intenta)
    assert tocar.elegir(cin, ch, np.array([0.75, 0.0, z]), (0, 0, 1),
                        {"izquierda": esp[:7], "derecha": esp[7:]}, cfg["nivel1"]) is None


class _CuerpoFalso:
    def __init__(self):
        import threading
        self.lock = threading.Lock()
        self.q_obj = np.zeros(27)
        self.congelado = self.amortiguado = False
        self.movs, self.ev = [], []
        self.robot = type("R", (), {"estado": staticmethod(lambda: None)})()

    def en_movimiento(self):
        return False

    def mover_brazos(self, q, T):
        self.movs.append(("mover", q, T))
        return max(T, 8.0)

    def camino_brazos(self, qs, T):
        self.movs.append(("camino", qs, T))
        return max(T, 8.0)

    def detener_brazos(self, motivo=""):
        self.movs.append(("detener", motivo))

    def evento(self, t):
        self.ev.append(t)


def _puerto_libre():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def test_servicio_de_brazos_presta_y_detiene_si_el_programa_calla():
    import threading
    from reto.brazos import ServicioBrazos, ClienteBrazos
    c = _CuerpoFalso()
    puerto = _puerto_libre()
    srv = ServicioBrazos(c, puerto, latido_s=0.5)
    cli = ClienteBrazos(puerto)
    parar = threading.Event()

    def bucle():
        while not parar.is_set():
            srv.atender(True)
            time.sleep(0.01)
    h = threading.Thread(target=bucle, daemon=True)
    h.start()
    try:
        assert not cli.mover(np.zeros(14), 8)["ok"]               # sin prestar: no
        srv.prestar(True)
        time.sleep(1.0)                                            # prestados y el programa aun no llega: esperan
        assert srv.prestados
        r = cli.mover(np.zeros(14), 3)
        assert r["ok"] and r["duracion"] == 8.0                   # el cuerpo impone su minimo
        assert cli.camino([np.zeros(14), np.ones(14) * 0.1], 8)["ok"]
        assert not cli.mover([1, 2], 8)["ok"]                      # mal formado
        time.sleep(1.0)                                            # el programa calla
        assert not srv.prestados and c.movs[-1][0] == "detener"
        srv.prestar(True)
        c.congelado = True
        assert not cli.mover(np.zeros(14), 8)["ok"]               # congelado: no
        assert cli.devolver()["ok"] and srv.devueltos
    finally:
        parar.set()
        h.join(1)
        srv.cerrar()


def test_mano_simulada_por_modbus():
    """El servidor Modbus del gemelo con el cliente de reto/mano.py (pymodbus), sin fisica."""
    pytest.importorskip("pymodbus")
    import threading
    import sys
    import os
    sys.path.insert(0, os.path.join(config.RAIZ, "sim", "gemelo"))
    import manos as mm
    from reto.mano import Mano, SENALAR, con_signo, ANGLE_SET
    regs = {"set": [1000] * 6, "fuerza": [2000] * 6}

    def leer(a, n):
        if a == 1546:
            return regs["set"][:n]
        if a == 1498:
            return regs["fuerza"][:n]
        if a == 1582:
            return [0] * n
        if a in (1606,):
            return [0] * n
        if 3000 <= a < 5124:
            return [7] * n
        raise KeyError(a)

    def escribir(a, v):
        if a == 1498:
            regs["fuerza"] = list(v)
        elif a == ANGLE_SET:
            regs["set"] = list(v)
        elif a == 1522:
            pass
        else:
            raise KeyError(a)
    puerto = _puerto_libre()
    srv = mm.ServidorModbus(puerto, leer, escribir)
    parar = threading.Event()

    def bucle():
        while not parar.is_set():
            srv.atender()
            time.sleep(0.002)
    h = threading.Thread(target=bucle, daemon=True)
    h.start()
    try:
        m = Mano("izquierda")
        from pymodbus.client import ModbusTcpClient
        m.c = ModbusTcpClient("127.0.0.1", port=puerto, timeout=1)
        assert m.conectar()
        m.preforma(SENALAR, 300)
        assert regs["fuerza"] == [300] * 6                         # FORCE_SET escrito
        assert list(con_signo(regs["set"])) == SENALAR
        e = m.estado()
        assert list(e.angulo) == SENALAR and list(e.force_set) == [300] * 6
        punta, yema = m.tactil_indice()
        assert len(punta) == 9 and len(yema) == 96 and yema.sum() == 7 * 96
        m.cerrar()
    finally:
        parar.set()
        h.join(1)
        srv.cerrar()
