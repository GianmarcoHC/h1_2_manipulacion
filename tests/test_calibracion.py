"""Hito 2: el ajuste camara-torso recupera la camara y los marcadores con datos sinteticos (sin render)."""
import math

import numpy as np
import pinocchio as pin

from reto import calibracion as cal, config, mesa
from reto.cinematica import Cinematica
from reto.choques import Choques


def test_resolver_recupera_la_camara_y_los_marcadores():
    cfg = config.cargar()
    cin, ch = Cinematica(cfg), Choques(cfg)
    R0, t0 = mesa.pose_camara(cfg, "nominal")
    # Camara "verdadera": 6 cm y 4 grados de la nominal; marcadores 6 mm y 3 mm fuera del nominal
    Rv = pin.exp3(np.radians([1.5, -3.0, 2.0])) @ R0
    tv = t0 + np.array([-0.04, 0.03, 0.02])
    pm_v = {"izquierda": cal.centro_nominal(cfg, "izquierda") + [0.006, -0.002, 0.003],
            "derecha": cal.centro_nominal(cfg, "derecha") + [-0.004, 0.001, -0.003]}
    poses = cal.generar_poses(cfg, cin, ch, R0, t0, n_por_mano=12, semilla=4)
    assert all(len(v) >= 10 for v in poses.values())
    c = cfg["camara"]
    meta = {"fx": c["fy"], "fy": c["fy"], "cx": c["ancho"] / 2 - 0.5, "cy": c["alto"] / 2 - 0.5}
    rng = np.random.default_rng(0)
    mus = []
    for lado, qs in poses.items():
        for q in qs:
            p = cal.muneca(cin, lado, q).act(pm_v[lado])
            po = Rv.T @ (p - tv)
            uv = [meta["fx"] * po[0] / po[2] + meta["cx"] + rng.normal(0, 0.3),
                  meta["fy"] * po[1] / po[2] + meta["cy"] + rng.normal(0, 0.3)]
            mus.append(cal.Muestra(lado, (q + rng.normal(0, 0.001, 7)).tolist(), uv,
                                   float(po[2] + rng.normal(0, 0.002)), 3))
    res = cal.resolver(mus, cfg, cin, R0, t0, meta)
    R, t = np.array(res["R"]), np.array(res["t"])
    assert np.linalg.norm(t - tv) < 0.004
    assert math.degrees(np.linalg.norm(pin.log3(R @ Rv.T))) < 0.3
    for lado in pm_v:
        assert np.linalg.norm(np.array(res["centro_marcador_muneca"][lado]) - pm_v[lado]) < 0.004
    assert res["residuo_px_medio"] < 1.0
