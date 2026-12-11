"""Pruebas de reto/dinamica.py y de la ley de control del Cuerpo, en el gemelo (sin DDS)."""
import math
import os
import sys
import types

import numpy as np
import pytest

pin = pytest.importorskip("pinocchio")
mujoco = pytest.importorskip("mujoco")
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "sim", "gemelo"))
from reto import config  # noqa: E402
from reto.cuerpo import Tramo, minima_sacudida  # noqa: E402
from reto.dinamica import Dinamica  # noqa: E402

CFG = config.cargar()
POSTURA = np.zeros(27)
POSTURA[:13] = np.radians(CFG["cinematica"]["postura_pie_deg"])
PLANO = -(POSTURA[1] + POSTURA[3] + POSTURA[4])


@pytest.fixture(scope="module")
def din():
    return Dinamica()


def test_masa_del_modelo(din):
    assert 60 < din.masa < 75


def test_de_pie_las_rodillas_aguantan_el_peso(din):
    colgado = din.par(POSTURA, 0, PLANO, 0.0)
    de_pie = din.par(POSTURA, 0, PLANO, 1.0)
    assert abs(colgado[3]) < 10                 # colgada, la rodilla solo sostiene la pierna
    assert de_pie[3] < -15 and de_pie[9] < -15  # de pie, cada rodilla aguanta medio cuerpo
    assert np.allclose(colgado[13:], de_pie[13:])   # los brazos no cambian


def test_tobillos_compensan_el_centro_de_masas(din):
    """Con el centro de masas por delante del tobillo, el tobillo tiene que empujar (par != 0)."""
    com = din.centro_de_masas(POSTURA, 0, PLANO)
    de_pie = din.par(POSTURA, 0, PLANO, 1.0)
    assert com[0] > 0.0
    assert de_pie[4] > 5 and de_pie[10] > 5


def test_minima_sacudida_y_tramo():
    assert minima_sacudida(0) == 0 and minima_sacudida(1) == 1 and minima_sacudida(0.5) == pytest.approx(0.5)
    t = Tramo(np.zeros(3), np.ones(3), 2.0)
    assert np.allclose(t.en(t.t0), 0) and np.allclose(t.en(t.t0 + 2.0), 1) and t.terminado(t.t0 + 2.1)


def test_de_pie_en_el_gemelo_con_empujon(din):
    """La ley del Cuerpo (sosten + estabilizador a 100 Hz) mantiene al robot de pie sin cuerda, con un empujon."""
    import gemelo as gm
    import puente_dds as pd
    g = gm.Gemelo(types.SimpleNamespace(sin_visor=True, segundos=0))
    m, d, M = g.m, g.d, g.M
    d.qpos[M.qadr[:27]] = POSTURA
    d.qpos[3:7] = [math.cos(PLANO / 2), 0, math.sin(PLANO / 2), 0]
    mujoco.mj_forward(m, d)
    d.qpos[2] -= g._z_minimo_robot() - 0.0005
    mujoco.mj_forward(m, d)
    g.arnes.puesta = False
    c = CFG["cuerpo"]
    e = c["estabilizador"]
    cmd = np.zeros(pd.TAM_CMD)
    cmd[pd.C_SEQ] = 1
    cmd[pd.C_MODE:pd.C_MODE + 27] = 1
    cmd[pd.C_KP:pd.C_KP + 27] = c["kp_pierna"] * 2 + [c["kp_cintura"]] + c["kp_brazo"] * 2
    cmd[pd.C_KD:pd.C_KD + 27] = c["kd_pierna"] * 2 + [c["kd_cintura"]] + c["kd_brazo"] * 2
    cmd[pd.C_Q:pd.C_Q + 27] = POSTURA
    pitches = []
    for k in range(int(4.0 / g.dt)):
        if k % 5 == 0:                                            # 100 Hz
            w, x, y, z = d.sensordata[M.s_quat:M.s_quat + 4]
            r, p, _ = pd.rpy_de_quat(w, x, y, z)
            gx, gy = d.sensordata[M.s_gyro], d.sensordata[M.s_gyro + 1]
            tau = din.par(POSTURA, r, p, 1.0)
            tau[[4, 10]] += e["kp"] * (p - PLANO) + e["kd"] * gy
            tau[[5, 11]] += e["factor_roll"] * (e["kp"] * r + e["kd"] * gx)
            cmd[pd.C_TAU:pd.C_TAU + 27] = tau
            pitches.append(p)
        d.xfrc_applied[M.torso, 0] = 15.0 if 1.5 < k * g.dt < 1.8 else 0.0
        d.qfrc_applied[:] = 0
        d.ctrl[:] = g.par_motores(cmd)
        mujoco.mj_step(m, d)
    assert max(abs(p - PLANO) for p in pitches) < math.radians(3)
    assert g.carga_pies() > 90
