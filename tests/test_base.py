"""Pruebas de la base del repositorio. Se ejecutan con:  ./pc.sh -m pytest tests/"""
import os

import numpy as np

from reto import config, juntas, mensajes


def test_config_carga_y_limites_seccion_10():
    s = config.cargar()["seguridad"]
    # Los limites del PDF §10 no se pueden relajar
    assert s["duracion_min_movimiento_s"] >= 8.0
    assert s["velocidad_articular_max"] <= 0.5
    assert s["kp_brazo_max"] <= 150
    assert s["force_set_max_gf"] <= 800
    assert s["corte_fuerza_gf"] <= 1200
    assert s["yaw_max_deg"] <= 5.0
    assert s["roll_pitch_max_deg"] <= 10.0


def test_red_sim_y_robot():
    assert config.red("sim") == (1, "lo")
    assert config.red("robot") == (0, "eth0")


def test_juntas():
    assert juntas.NUM_MOTORES == 27
    assert juntas.CINTURA == 12
    assert juntas.BRAZO["izquierda"] == list(range(13, 20))
    assert juntas.BRAZO["derecha"] == list(range(20, 27))
    assert juntas.NOMBRES[juntas.INDICE["left_elbow"]] == "left_elbow"


def test_mensajes_se_construyen():
    o = mensajes.Objeto(clase="cubo", p=np.zeros(3), yaw=0.0, confianza=0.9)
    pp = mensajes.PuntoPaso(q=np.zeros(7), duracion=8.0)
    plan = mensajes.Plan(objeto=o, lado="derecha", agarre="pinza", puntos=[pp], bandeja="C")
    assert plan.lado in mensajes.LADOS


def test_urdf_con_manos_existe():
    assert os.path.exists(config.URDF_MANOS)
