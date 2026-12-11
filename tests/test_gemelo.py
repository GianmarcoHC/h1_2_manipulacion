"""Pruebas del gemelo (solo en la laptop: en el robot no hay MuJoCo y se saltan).
    ./pc.sh -m pytest tests/
"""
import math
import os
import sys
import types

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "sim", "gemelo"))
import gemelo as gm  # noqa: E402
import modelo as mod  # noqa: E402
import puente_dds as pd  # noqa: E402


@pytest.fixture(scope="module")
def gem():
    return gm.Gemelo(types.SimpleNamespace(sin_visor=True, segundos=0))


def _correr(g, c, segundos):
    for _ in range(int(segundos / g.dt)):
        g.d.qfrc_applied[:] = 0
        g.arnes.aplicar(g.m, g.d, g.M.torso, g.dt)
        g.d.ctrl[:] = g.par_motores(c)
        mujoco.mj_step(g.m, g.d)


def _cmd(q, kp, kd, modo=1):
    c = np.zeros(pd.TAM_CMD)
    c[pd.C_SEQ] = 1
    c[pd.C_MODE:pd.C_MODE + 27] = modo
    c[pd.C_Q:pd.C_Q + 27], c[pd.C_KP:pd.C_KP + 27], c[pd.C_KD:pd.C_KD + 27] = q, kp, kd
    return c


def test_modelo_51_actuadores_y_orden_dds(gem):
    assert gem.m.nu == 51
    assert gem.M.nombres[0] == "left_hip_yaw_joint"
    assert gem.M.nombres[12] == "torso_joint"
    assert gem.M.nombres[13] == "left_shoulder_pitch_joint"
    assert gem.M.nombres[26] == "right_wrist_yaw_joint"
    assert 60 < gem.M.masa_robot < 75


def test_cinematica_igual_que_unitree_mujoco(gem):
    """Mismas q en los dos modelos -> munecas y tobillos a menos de 3 mm."""
    a = mujoco.MjModel.from_xml_path(mod.MJCF_UNITREE)
    da, db = mujoco.MjData(a), mujoco.MjData(gem.m)
    rng = np.random.default_rng(1)
    qa = a.jnt_qposadr[a.actuator_trnid[:27, 0]]
    for _ in range(50):
        q = np.array([rng.uniform(*a.jnt_range[a.actuator_trnid[i, 0]]) for i in range(27)])
        da.qpos[:], db.qpos[:] = a.qpos0, gem.m.qpos0
        da.qpos[qa], db.qpos[gem.M.qadr[:27]] = q, q
        mujoco.mj_kinematics(a, da)
        mujoco.mj_kinematics(gem.m, db)
        for n in ("left_wrist_yaw_link", "right_wrist_yaw_link", "left_ankle_roll_link"):
            ia, ib = (mujoco.mj_name2id(x, mujoco.mjtObj.mjOBJ_BODY, n) for x in (a, gem.m))
            assert np.linalg.norm(da.xpos[ia] - db.xpos[ib]) < 0.003


def test_colgado_la_cuerda_sostiene_el_peso(gem):
    gem.reiniciar()
    _correr(gem, np.zeros(pd.TAM_CMD), 1.0)          # sin comandos: flojo
    assert gem.carga_pies() < 1
    assert abs(gem.arnes.tension - gem.M.masa_robot * 9.81) < 0.1 * gem.M.masa_robot * 9.81


def test_motor_sigue_la_consigna_y_mode_0_suelta(gem):
    gem.reiniciar()
    q = np.zeros(27)
    q[16] = 0.5                                       # codo izquierdo (con 1.2 la mano toca la mesa)
    kp, kd = np.array([300.0] * 13 + [80.0] * 14), np.array([8.0] * 13 + [2.0] * 14)
    _correr(gem, _cmd(q, kp, kd), 2.0)
    codo = gem.d.qpos[gem.M.qadr[16]]
    assert abs(codo - 0.5) < math.radians(3)
    _correr(gem, _cmd(q, kp, kd, modo=0), 1.0)
    assert abs(gem.d.qpos[gem.M.qadr[16]] - 0.5) > math.radians(3)   # sin par, el brazo se mueve


def test_par_recortado_al_maximo(gem):
    gem.reiniciar()
    q = np.zeros(27)
    q[16] = 10.0                                      # consigna imposible: par al tope
    tau = gem.par_motores(_cmd(q, np.full(27, 1000.0), np.zeros(27)))
    assert abs(tau[16]) <= gem.M.par_max[16] + 1e-9


def test_rpy_de_quat():
    r, p, y = pd.rpy_de_quat(math.cos(0.25), 0, 0, math.sin(0.25))   # giro de 0.5 rad en z
    assert abs(y - 0.5) < 1e-9 and abs(r) < 1e-9 and abs(p) < 1e-9


def test_dianas_del_nivel_1_dentro_de_la_zona_y_separadas():
    import mujoco
    from reto import config
    cfg = config.cargar()
    zr = cfg["escena"]["zona_recogida"]
    cx = mod.mundo.geometria(cfg)["x_centro"]
    d1 = mod.mundo.dianas(cfg, semilla=3)
    assert d1 == mod.mundo.dianas(cfg, semilla=3)                     # misma semilla, mismas dianas
    assert d1 != mod.mundo.dianas(cfg, semilla=4)
    for x, y, _ in d1:
        assert abs(x - cx) <= zr["x"] / 2 and abs(y) <= zr["y"] / 2
    for i, (xa, ya, _) in enumerate(d1):
        for xb, yb, _ in d1[i + 1:]:
            assert math.hypot(xa - xb, ya - yb) >= mod.mundo.SEPARACION_DIANAS
    m = mujoco.MjModel.from_xml_string(mod.xml(cfg, escena="dianas", semilla=3))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    for i, (x, y, _) in enumerate(d1):
        s = d.site_xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, f"diana_{i}")]
        assert s[:2] == pytest.approx([x, y], abs=1e-4)
        assert s[2] == pytest.approx(cfg["escena"]["mesa"]["alto"], abs=0.002)
