"""Nivel 4 (prueba) en el BANCO: coger el prisma (no redondo) y dejarlo sobre la cruz del centro GIRADO 90 grados
(tolerancia del reto: <= 1.5 cm y <= 15 grados). Primero en un solo agarre (la muneca gira 90); si no hay plan, en dos
reagarres de 45 sobre la misma cruz.

    ./pc.sh sim/pruebas/nivel4_banco.py SEMILLA [--lado izquierda] [--cruz 0.46,0.0] [--giro 90] [--friccion 0.5]
"""
import argparse
import copy
import math
import os
import sys

import mujoco
import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, RAIZ)
sys.path.insert(0, os.path.join(RAIZ, "sim"))
from banco_agarre import Banco  # noqa: E402
from reto import agarre, config  # noqa: E402
from reto.choques import Choques  # noqa: E402
from reto.cinematica import Cinematica  # noqa: E402
from reto.objetos import Objeto  # noqa: E402

OBJ = "prisma"


def yaw_obj(b, Rt=None):
    _, R = b.objeto(OBJ)                      # ya en el torso
    return math.degrees(math.atan2(R[1, 0], R[0, 0]))


def un_paso(b, cin, ch, cfg, c, ref, lado, cruz, giro, n_mesa, z0, qd):
    Rt, _ = b.torso()
    p, _ = b.objeto(OBJ)
    g0 = yaw_obj(b)
    o = Objeto(OBJ, tuple(p), ((g0 + 90 + 90) % 180) - 90, ref["alto"], ref["ancho"], ref["largo"], 0, 0, 1, 100, (0, 0))
    plan, mot = agarre.planificar(cin, ch, lado, o, ref, cruz, z0, qd, c, normal=n_mesa, giro_suelta=giro)
    if plan is None:
        return None, mot, g0
    ag = agarre.agarre_de(ref, lado)["agarre"]
    b.mano(lado, ag["preforma"], ag["fuerza_gf"]); b.esperar(1.0)
    b.mover(lado, plan.q_alto, 8); b.camino(lado, plan.bajada, 8)
    b.mano(lado, ag["cerrar"], ag["fuerza_gf"]); b.esperar(2.0)
    def incl():
        _, R = b.objeto(OBJ)
        return math.degrees(math.acos(min(1, abs(R[:, 2] @ n_mesa))))
    b.camino(lado, plan.subida, 8); print(f"    levantado: inclinado {incl():.0f}", flush=True)
    b.mover(lado, plan.q_transporte, 8); print(f"    sobre la cruz: inclinado {incl():.0f}", flush=True)
    b.camino(lado, plan.bajada_suelta, 8); print(f"    bajado: inclinado {incl():.0f}", flush=True)
    b.mano(lado, ag["abrir"], ag["fuerza_gf"], velocidad=300); b.esperar(1.5)
    print(f"    abierto: inclinado {incl():.0f}", flush=True)
    b.camino(lado, plan.subida_suelta, 8); b.mover(lado, qd, 8); b.esperar(1.0)
    return plan, "", g0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("semilla", type=int)
    ap.add_argument("--lado", default="izquierda")
    ap.add_argument("--cruz", default="0.46,0.0", help="x,y del centro de la cruz (marco del torso)")
    ap.add_argument("--giro", type=float, default=90.0)
    ap.add_argument("--friccion", type=float)
    ap.add_argument("--agarre", default="", help="cambios al agarre, p. ej. dz=-0.03,alfa=40")
    a = ap.parse_args()
    cfg = config.cargar()
    c = copy.deepcopy(cfg["nivel2"])
    c["fondo_bandeja"], c["borde_bandeja"] = 0.0, 0.0          # se deja sobre la mesa, no en una bandeja
    ref = c["objetos"][OBJ]
    for kv in filter(None, a.agarre.split(",")):
        k, v = kv.split("=")
        ref["agarre"][k] = float(v)
        if k == "alfa":
            ref["agarre"]["alfas"] = [float(v)]
    rng = np.random.default_rng(a.semilla)
    cruz = tuple(float(v) for v in a.cruz.split(","))
    # el prisma, al azar en la mitad de su mano, lejos de la cruz
    sy = 1 if a.lado == "izquierda" else -1
    x, y, g = rng.uniform(0.40, 0.50), sy * rng.uniform(0.10, 0.18), rng.uniform(-90, 90)
    b = Banco(objetos={OBJ: (x, y, g)}, averiados={"derecha": {4: 1000, 5: 1000}}, pitch_deg=5.7)
    if a.friccion is not None:
        m = b.m
        for gi in range(m.ngeom):
            nb = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[gi]) or ""
            if nb.startswith(("obj_", "L_", "R_", "left_wrist_yaw", "right_wrist_yaw")):
                m.geom_friction[gi, 0] = a.friccion
    cin, ch = Cinematica(cfg), Choques(cfg)
    Rt, pt = b.torso()
    n_mesa = Rt.T @ np.array([0, 0, 1.0])
    p0 = b.a_torso([pt[0], pt[1], cfg["escena"]["mesa"]["alto"]])
    z0 = float(p0[2] + (n_mesa[0] * p0[0] + n_mesa[1] * p0[1]) / n_mesa[2])
    qe = np.radians(cfg["cuerpo"]["pose_espera_brazos_deg"])
    qd = qe[:7] if a.lado == "izquierda" else qe[7:]
    g_ini = yaw_obj(b, Rt)
    pasos = [a.giro]
    plan, mot, _ = un_paso(b, cin, ch, cfg, c, ref, a.lado, cruz, a.giro, n_mesa, z0, qd)
    if plan is None:
        print(f"  un agarre de {a.giro:.0f}: sin plan ({mot[:90]}); dos de {a.giro / 2:.0f}", flush=True)
        pasos = [a.giro / 2, a.giro / 2]
        for gp in pasos:
            plan, mot, _ = un_paso(b, cin, ch, cfg, c, ref, a.lado, cruz, gp, n_mesa, z0, qd)
            if plan is None:
                print(f"semilla {a.semilla}: SIN PLAN (paso de {gp:.0f}: {mot[:90]})", flush=True)
                return
    Rt, _ = b.torso()
    p1, R1 = b.objeto(OBJ)
    q = p1
    err = math.hypot(q[0] - cruz[0], q[1] - cruz[1])
    dg = ((yaw_obj(b, Rt) - g_ini - a.giro + 90) % 180) - 90          # simetria 180
    incl = math.degrees(math.acos(min(1, abs((Rt @ R1)[2, 2]))))
    ok = err <= 0.015 and abs(dg) <= 15 and incl < 15
    print(f"semilla {a.semilla}: {'CUMPLE' if ok else 'NO'} ({len(pasos)} agarre(s); a {err * 100:.1f} cm de la cruz, "
          f"giro {a.giro + dg:.0f} grados (error {dg:+.0f}), inclinado {incl:.0f}; prisma de ({x:.2f},{y:.2f},{g:.0f}))",
          flush=True)


if __name__ == "__main__":
    main()
