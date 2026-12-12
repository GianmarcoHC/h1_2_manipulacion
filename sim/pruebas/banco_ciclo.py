"""Ciclo completo del nivel 2 en el BANCO (sim/banco_agarre.py): planificar con reto/agarre.py, coger, transportar,
soltar en la bandeja y comprobar que el objeto quedo dentro, quieto y de pie. Rapido (~1 min por objeto).

    ./pc.sh sim/pruebas/banco_ciclo.py SEMILLA [--lados izquierda,derecha] [--objetos cubo,...] [--pitch 5.7]
                                                [--friccion 0.5]
--pitch: el torso inclinado como el robot de pie en el gemelo (5.7 grados). --friccion: rozamiento de deslizamiento de
la mano y los objetos (1.0 en el gemelo; PLA impreso contra la goma de la Inspire: ~0.5).
"""
import argparse
import math
import os
import sys

import mujoco
import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, RAIZ)
sys.path.insert(0, os.path.join(RAIZ, "sim"))
from banco_agarre import Banco  # noqa: E402
from reto import agarre, config, mesa  # noqa: E402
from reto.choques import Choques  # noqa: E402
from reto.cinematica import Cinematica  # noqa: E402
from reto.objetos import Objeto  # noqa: E402
import mundo  # noqa: E402

LB = {"A": "izquierda", "B": "izquierda", "C": "derecha", "D": "derecha"}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("semilla", type=int)
    ap.add_argument("--lados", default="izquierda,derecha")
    ap.add_argument("--objetos", default="")
    ap.add_argument("--pitch", type=float, default=5.7)
    ap.add_argument("--friccion", type=float)
    ap.add_argument("--derecha-sana", action="store_true",
                    help="la mano derecha SIN averias y con el agarre normal (el de la izquierda en espejo)")
    ap.add_argument("--pulgar-libre", action="store_true",
                    help="pulgar derecho que DOBLA (solo la rotacion fija en 986), como el robot real el 11 dic")
    ap.add_argument("--bandeja", default="", help="obj=X,... cambia la bandeja (y la mano) de un objeto")
    ap.add_argument("--agarre", default="", help="cambios: obj.k=v,... (mano izquierda); obj.der.k=v (agarre_derecha); "
                    "listas con ':' (p. ej. cubo.fuerza_gf=100:100:100:100:300:300)")
    ap.add_argument("--echado", action="store_true",
                    help="el CILINDRO echado (eje horizontal): se percibe como una caja 8 x 5 x 5 (orientacion 1) y se "
                    "coge con los dedos cruzando el eje; su agarre se cambia con cilindro.pie.k=v")
    ap.add_argument("--nivel2", default="", help="cambios de nivel2 (k=v,...), p. ej. contacto_suelta_gf=120")
    a = ap.parse_args()
    cfg = config.cargar()
    if a.echado:                     # orientacion 1 del cilindro: echado, visto como una caja alargada de 8 x 5 x 5 cm
        rc = cfg["nivel2"]["objetos"]["cilindro"]
        rc["orientaciones"] = [{"alto": 0.05, "ancho": 0.05, "largo": 0.08, "forma": "caja"}]
        rc["agarre_orientaciones"] = [dict(rc["agarre"], psi_desvios=[10, 20])]
    for kv in filter(None, a.nivel2.split(",")):
        k, v = kv.split("=")
        cfg["nivel2"][k] = float(v)
    for kv in filter(None, a.agarre.split(",")):
        k, v = kv.split("=")
        partes = k.split(".")
        ref = cfg["nivel2"]["objetos"][partes[0]]
        ag = ref["agarre_derecha"] if partes[1] == "der" else (ref["agarre_orientaciones"][0] if partes[1] == "pie"
                                                               else ref["agarre"])
        clave = partes[-1]
        if clave == "fases_cierre":                 # p. ej. fases_cierre=1000:1000:1000:1000:0:0 (una fase y luego cerrar)
            val = [[float(x) for x in f.split(":")] for f in v.split("/")]
        else:
            val = [float(x) for x in v.split(":")] if ":" in v else float(v)
        ag[clave] = val
        if clave == "alfa":
            ag["alfas"] = [val]
    si = cfg["nivel2"].get("solo_izquierda") or {}
    if si.get("activo"):                                   # como nivel2.py: cada objeto a la bandeja de su ronda (A/B)
        for ronda in si["rondas"]:
            for letra, n in zip("AB", ronda):
                cfg["nivel2"]["objetos"][n]["bandeja"] = letra
    for kv in filter(None, a.bandeja.split(",")):
        k, v = kv.split("=")
        cfg["nivel2"]["objetos"][k]["bandeja"] = v
        cfg["nivel2"].setdefault("bandejas", {})[k] = v      # el mundo pinta cada bandeja con el color/alto de su objeto
    if a.derecha_sana:
        for ref in cfg["nivel2"]["objetos"].values():
            ref.pop("agarre_derecha", None)
    c = cfg["nivel2"]
    cin, ch = Cinematica(cfg), Choques(cfg)
    pos = mundo.posiciones_objetos(cfg, a.semilla)
    b = Banco(cfg=cfg, objetos={n: (x, y, math.degrees(g)) for n, (x, y, g) in pos.items()},
              averiados={} if a.derecha_sana else {"derecha": {5: 986} if a.pulgar_libre else {4: 1000, 5: 1000}}, pitch_deg=a.pitch)
    if a.friccion is not None:
        m = b.m
        nb = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]) or "" for g in range(m.ngeom)]
        for g in range(m.ngeom):
            if nb[g].startswith(("obj_", "L_", "R_", "left_wrist_yaw", "right_wrist_yaw")):
                m.geom_friction[g, 0] = a.friccion
    if a.echado:                     # tumbar el cilindro donde esta, con su eje en la direccion de su giro en planta
        bo, qa, da = b.obj["cilindro"]
        qz = b.d.qpos[qa + 3:qa + 7].copy()
        qy = np.array([math.cos(math.pi / 4), 0.0, math.sin(math.pi / 4), 0.0])
        qn = np.zeros(4)
        mujoco.mju_mulQuat(qn, qz, qy)
        b.d.qpos[qa + 2] = cfg["escena"]["mesa"]["alto"] + 0.025 + 0.001
        b.d.qpos[qa + 3:qa + 7] = qn
        b.d.qvel[da:da + 6] = 0
        mujoco.mj_forward(b.m, b.d)
        b.esperar(0.5)
    Rt, pt = b.torso()
    n_mesa = Rt.T @ np.array([0, 0, 1.0])
    p0 = b.a_torso([pt[0], pt[1], cfg["escena"]["mesa"]["alto"]])
    z0 = float(p0[2] + (n_mesa[0] * p0[0] + n_mesa[1] * p0[1]) / n_mesa[2])
    ban = {k: tuple(b.a_torso([x, y, cfg["escena"]["mesa"]["alto"]])[:2]) for k, (x, y) in mesa.bandejas(cfg).items()}
    qe = np.radians(cfg["cuerpo"]["pose_espera_brazos_deg"])
    lados = a.lados.split(",")
    solo = a.objetos.split(",") if a.objetos else None
    for nombre, ref in cfg["nivel2"]["objetos"].items():
        if solo and nombre not in solo:
            continue
        lado = LB[ref["bandeja"]]
        if lado not in lados:
            continue
        p, Ro = b.objeto(nombre)
        echado = a.echado and nombre == "cilindro"
        de_pie = (nombre == "prisma" and cfg["escena"].get("prisma_de_pie") and ref.get("orientaciones")) or echado
        giro = math.degrees(math.atan2(Ro[1, 0], Ro[0, 0])) + (90 if nombre == "prisma" and not de_pie else 0)
        if echado:                   # direccion del eje (lado largo) en planta
            giro = math.degrees(math.atan2(Ro[1, 2], Ro[0, 2]))
        giro = (giro + 90) % 180 - 90
        dims = dict(ref, **ref["orientaciones"][0]) if de_pie else ref
        o = Objeto(nombre, tuple(p), giro, dims["alto"], dims["ancho"], dims["largo"], 0, 0, 1, 100, (0, 0), {},
                   1 if de_pie else 0)
        qd = qe[:7] if lado == "izquierda" else qe[7:]
        bo = cfg["escena"].get("bandeja_por_objeto", {}).get(nombre)
        cb = c if bo is None else dict(c, borde_bandeja=bo["alto"])
        plan, mot = agarre.planificar(cin, ch, lado, o, ref, ban[ref["bandeja"]], z0, qd, cb, normal=n_mesa)
        if plan is None:
            print(f"semilla {a.semilla} {nombre}: SIN PLAN ({mot[:80]})", flush=True)
            continue
        ag = agarre.agarre_de(ref, lado, o)["agarre"]

        def dedos_bajo_objeto():
            """cm que la parte mas baja de la mano queda POR DEBAJO de la base del objeto (> 0: los dedos tocarian el
            fondo de la bandeja antes que el objeto)."""
            m_, d_ = b.m, b.d
            pref = "L_" if lado == "izquierda" else "R_"
            zs = []
            for g in range(m_.ngeom):
                if not (mujoco.mj_id2name(m_, mujoco.mjtObj.mjOBJ_BODY, m_.geom_bodyid[g]) or "").startswith(pref):
                    continue
                if m_.geom_contype[g] == 0 and m_.geom_conaffinity[g] == 0:
                    continue                                    # solo las de colision
                if m_.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:   # el vertice mas bajo de la malla
                    mi = m_.geom_dataid[g]
                    v = m_.mesh_vert[m_.mesh_vertadr[mi]:m_.mesh_vertadr[mi] + m_.mesh_vertnum[mi]]
                    zs.append(float(np.min(v @ d_.geom_xmat[g].reshape(3, 3).T[:, 2] + d_.geom_xpos[g][2])))
                else:
                    zs.append(d_.geom_xpos[g][2] - m_.geom_rbound[g])
            bo = mujoco.mj_name2id(m_, mujoco.mjtObj.mjOBJ_BODY, "obj_" + nombre)
            gz = m_.body_geomadr[bo]
            tipo = m_.geom_type[gz]
            semi = (m_.geom_size[gz][0] if tipo == mujoco.mjtGeom.mjGEOM_SPHERE else
                    m_.geom_size[gz][0] if (tipo == mujoco.mjtGeom.mjGEOM_CYLINDER and echado) else
                m_.geom_size[gz][1] if tipo == mujoco.mjtGeom.mjGEOM_CYLINDER else m_.geom_size[gz][2])
            base = d_.xpos[bo][2] - semi
            return (base - min(zs)) * 100 if zs else float("nan")

        def traza(fase):
            if os.environ.get("BANCO_TRAZA"):
                pp, RR = b.objeto(nombre)
                inc = math.degrees(math.acos(min(1, abs((Rt @ RR)[2, 2]))))
                ang, fz = b.estado_mano(lado)
                Tm = cin.fk(lado, b.q_brazo(lado))
                rel = Tm.rotation.T @ (pp - Tm.translation) * 100      # en el marco del TCP
                print(f"   [{fase}] t {b.d.time:6.2f} objeto z {pp[2]:+.3f} incl {inc:3.0f} | obj en TCP ({rel[0]:+5.1f},{rel[1]:+5.1f},"
                      f"{rel[2]:+5.1f}) cm | dedos {np.round(ang).astype(int).tolist()} gf {np.round(fz).astype(int).tolist()}",
                      flush=True)

        def vigia(fase, cada_s=0.5):
            """cada(): traza cada `cada_s` s de simulacion (no corta el movimiento)."""
            ult = [-1e9]

            def f():
                if b.d.time - ult[0] >= cada_s:
                    ult[0] = b.d.time
                    traza(fase)
                return False
            return f if os.environ.get("BANCO_TRAZA") else None
        b.mano(lado, ag["preforma"], ag["fuerza_gf"])
        b.esperar(1.0)
        b.mover(lado, plan.q_alto, 8)
        b.camino(lado, plan.bajada, 8)
        for fase in ag.get("fases_cierre") or []:          # cierre por fases (esfera: el pulgar primero, ...)
            b.mano(lado, [int(v) for v in fase], ag["fuerza_gf"])
            b.esperar(ag.get("t_fase_s", 1.2))
        b.mano(lado, ag["cerrar"], ag["fuerza_gf"])
        b.esperar(2.0)
        traza("cerrado")
        bajo_cm = dedos_bajo_objeto()
        b.camino(lado, plan.subida, 8, cada=vigia("subiendo"))
        traza("arriba")
        b.mover(lado, plan.q_transporte, 8, cada=vigia("transporte", 1.0))
        traza("transporte")
        # Suelta como nivel2.py (12 dic): bajar hasta TOCAR (fuerza de los dedos), si no ha tocado seguir bajando hasta
        # bajar_extra_m; subir subir_antes_de_abrir; abrir SOLO LO JUSTO (abrir_suelta_delta); retirarse; abrir del todo
        _, f_base = b.estado_mano(lado)

        def toca():
            _, f = b.estado_mano(lado)
            return float(np.max(f - f_base)) > c["contacto_suelta_gf"] or float(np.max(f)) > c["fuerza_suelta_abs_gf"]
        tocado = not b.camino(lado, plan.bajada_suelta, 8, cada=toca)
        if not tocado and ag.get("bajar_extra_m", c.get("bajar_extra_m", 0)) > 0:
            q7 = b.q_brazo(lado)
            T = cin.fk(lado, q7)
            extra = agarre.recta(cin, lado, T.translation, T.translation - ag.get("bajar_extra_m", c["bajar_extra_m"]) * n_mesa, T.rotation, q7, 0.005)
            if extra:
                tocado = not b.camino(lado, extra, c.get("t_bajar_extra_s", 5.0), cada=toca)
        traza(f"abajo en bandeja ({'tocando' if tocado else 'sin tocar'})")
        h_sub = ag.get("subir_antes_de_abrir", c["subir_antes_de_abrir"])
        q7 = b.q_brazo(lado)
        T = cin.fk(lado, q7)
        sube = agarre.recta(cin, lado, T.translation, T.translation + h_sub * n_mesa, T.rotation, q7, 0.005)
        if sube:
            b.camino(lado, sube, 3)
        traza("subido antes de abrir")
        ang_ahora, _ = b.estado_mano(lado)
        ab = np.array(ag["abrir"], float)
        parcial = np.minimum(ab, np.asarray(ang_ahora, float) + c.get("abrir_suelta_delta", 1000))
        parcial[5] = ab[5]
        b.mano(lado, [int(v) for v in np.maximum(parcial, ang_ahora)], ag["fuerza_gf"], velocidad=300)
        b.esperar(1.5)
        traza("abierto (lo justo)")
        q7 = b.q_brazo(lado)
        T = cin.fk(lado, q7)
        arriba = agarre.recta(cin, lado, T.translation, T.translation + c["levantar"] * n_mesa, T.rotation, q7)
        b.camino(lado, arriba if arriba else plan.subida_suelta, 8)
        b.mano(lado, ag["abrir"], ag["fuerza_gf"], velocidad=300)
        traza("subida")
        b.mover(lado, qd, 8)
        b.esperar(1.0)
        p1, R1 = b.objeto(nombre)
        bx, by = ban[ref["bandeja"]]
        dx, dy = p1[0] - bx, p1[1] - by
        incl = math.degrees(math.acos(min(1, abs((Rt @ R1)[2, 2]))))
        ok = max(abs(dx), abs(dy)) < cfg["escena"]["bandeja"]["lado"] / 2 - 0.01 and (incl < 20 or ref["forma"] == "esfera" or (echado and incl > 70))
        print(f"semilla {a.semilla} {nombre}: {'COLOCADO' if ok else 'NO'} (mano {lado}; a ({dx * 100:+.1f},{dy * 100:+.1f}) cm,"
              f" inclinado {incl:.0f}; mano {bajo_cm:+.1f} cm bajo la base del objeto al cerrar)", flush=True)


if __name__ == "__main__":
    main()
