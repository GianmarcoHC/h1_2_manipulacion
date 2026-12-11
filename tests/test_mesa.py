"""Medir la mesa con la camara (reto/mesa.py) sobre la camara virtual del gemelo, cuya verdad se conoce."""
import copy
import math

import numpy as np
import pytest

from reto import config, mesa


def _verdad(cfg, dx, dy, yaw):
    """x del borde cercano en y = 0, y del centro y giro de una mesa colocada con (dx, dy, yaw)."""
    e = mesa.esperada(cfg)
    hx = cfg["escena"]["mesa"]["largo_x"] / 2
    a = math.radians(yaw)
    c = np.array([e["centro"][0] + dx, dy])
    p0 = c + np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]]) @ np.array([-hx, 0])
    return p0[0] + p0[1] * math.tan(a), c[1], yaw


def _fotogramas(cfg0, dx, dy, yaw, imp=None, n=3):
    cs = pytest.importorskip("camara_servidor")
    cfg = copy.deepcopy(cfg0)
    cfg["escena"]["mesa_colocacion"] = {"dx": dx, "dy": dy, "yaw_deg": yaw}
    try:
        cam = cs.CamaraVirtual(cfg, imp or {}, escena="vacia", semilla=3)
    except Exception as e:  # noqa: BLE001  (sin OpenGL no se puede pintar)
        pytest.skip(f"sin render de MuJoCo: {e}")
    fs = [cam.fotograma() for _ in range(n)]
    cam.cerrar()
    return fs


def test_plano_y_ajuste_rigido():
    rng = np.random.default_rng(0)
    n = np.array([0.1, -0.2, 1.0])
    n /= np.linalg.norm(n)
    P = rng.uniform(-1, 1, (2000, 3))
    P -= np.outer(P @ n - 0.5, n)                          # al plano n.p = 0.5
    P[:300] += rng.normal(0, 0.1, (300, 3))                # puntos fuera
    nn, d, inl = mesa.ajustar_plano(P)
    assert abs(abs(nn @ n) - 1) < 1e-4 and abs(abs(d) - 0.5) < 1e-3
    A = rng.uniform(-1, 1, (4, 2))
    a = 0.3
    B = A @ np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]]).T + [0.2, -0.1]
    yaw, tr = mesa.ajuste_rigido_2d(A, B)
    assert yaw == pytest.approx(a) and np.allclose(tr, [0.2, -0.1])


def test_instrucciones_dicen_hacia_donde():
    cfg = config.cargar()
    e = mesa.esperada(cfg)
    m = mesa.MedidaMesa(True, x_borde=e["x_borde"] + 0.03, lateral=-0.02, yaw_deg=2.0, d=e["d"] + 0.03, metodo="aruco")
    lineas, bien = mesa.instrucciones(m, cfg)
    texto = " ".join(lineas)
    assert not bien and "ACERCA" in texto and "IZQUIERDA" in texto and "DELANTE" in texto
    m = mesa.MedidaMesa(True, x_borde=e["x_borde"], lateral=0.002, yaw_deg=0.3, d=e["d"], metodo="aruco")
    assert mesa.instrucciones(m, cfg)[1]
    m.metodo = "aruco+borde"                                   # con un solo ArUco no se da por buena
    assert not mesa.instrucciones(m, cfg)[1]


@pytest.mark.parametrize("dx,dy,yaw", [(0.0, 0.0, 0.0), (0.03, -0.02, 2.5), (-0.04, 0.015, -3.0)])
def test_mide_la_mesa_con_la_camara_virtual(dx, dy, yaw):
    """Gemelo perfecto (camara verdadera = nominal): borde, lateral y giro a < 8 mm y 0.3 grados. Con -3 grados solo
    se ve un ArUco: el giro sale del borde del fondo (aruco+borde)."""
    cfg = config.cargar()
    R, t = mesa.pose_camara(cfg, "nominal")
    m = mesa.medir(_fotogramas(cfg, dx, dy, yaw), cfg, R, t)
    xb, yc, yw = _verdad(cfg, dx, dy, yaw)
    assert m.ok, m.motivo
    assert abs(m.x_borde - xb) < 0.008 and abs(m.lateral - yc) < 0.008 and abs(m.yaw_deg - yw) < 0.3
    assert m.altura_suelo == pytest.approx(cfg["escena"]["mesa"]["alto"], abs=0.003)


def test_plano_y_regla_corrigen_la_camara():
    """Camara verdadera = la del equipo anterior (imperfecciones robot_real, con ruido de profundidad): con la nominal
    la mesa sale ~5 cm desplazada; el plano y la regla (d, lateral, giro) recuperan la camara."""
    cs = pytest.importorskip("camara_servidor")
    cfg = config.cargar()
    imp = cs.cargar_imperfecciones("robot_real")
    fs = _fotogramas(cfg, 0.01, -0.01, 1.0, imp, n=4)
    xb, yc, yw = _verdad(cfg, 0.01, -0.01, 1.0)
    R, t = mesa.pose_camara(cfg, "nominal")
    m = mesa.medir(fs, cfg, R, t)
    assert abs(m.x_borde - xb) > 0.02                          # la nominal se equivoca
    R, t = mesa.corregir_con_plano(R, t, m, cfg)
    m = mesa.medir(fs, cfg, R, t)
    assert abs(m.incl_pitch_deg) < 0.1 and abs(m.altura_suelo - cfg["escena"]["mesa"]["alto"]) < 0.002
    R, t = mesa.corregir_con_regla(R, t, m, xb - mesa.X_PECHO, yc, yw)
    otra = _fotogramas(cfg, -0.03, 0.02, -2.0, imp, n=4)        # otra colocacion, con la camara corregida
    m = mesa.medir(otra, cfg, R, t)
    xb, yc, yw = _verdad(cfg, -0.03, 0.02, -2.0)
    assert abs(m.x_borde - xb) < 0.005 and abs(m.lateral - yc) < 0.005 and abs(m.yaw_deg - yw) < 0.3
