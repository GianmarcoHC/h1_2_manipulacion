#!/usr/bin/env python3
"""Comprueba en MuJoCo la geometria de llevar la caja con la mano izquierda del H1-2.

Carga h1_2.xml (el H1-2 CON manos Inspire), pega a la mano izquierda una caja de
25.6 x 12.85 x 5.7 cm, pone el brazo en la pose de transporte y cierra los dedos
del modelo con los angulos que midio la mano real sobre la caja. Mide la
distancia minima entre (caja + mano izquierda) y el resto del robot:

  * en la postura de pie (piernas a cero), y
  * con --marcha <csv>: fotograma a fotograma, reproduciendo las 27 juntas de
    una vuelta real de cuadrado.py (las del brazo izquierdo se sustituyen por la
    pose de transporte). Es la prueba de que la caja no roza las piernas al andar.

Deja imagenes PNG de la pose en --salida.

    python caja_geometria.py [--marcha marcha.csv] [--salida DIR] [--ver]

Marco de la mano (left_wrist_yaw_link, medido en el modelo): los dedos salen
por +x, la palma mira a -y, el indice esta en +z. Con wrist_roll = 0 y el
antebrazo horizontal, la palma mira al centro del cuerpo y el pulgar arriba.
"""
import argparse
import csv
import os

import mujoco
import mujoco.viewer
import numpy as np

MODELO = "/home/docker/robot_description/robots/h1_2_description/h1_2.xml"

# Pose de transporte del brazo izquierdo (rad). Antebrazo ~horizontal hacia
# delante (elbow ~ -shoulder_pitch), palma hacia el centro, pulgar arriba.
# Pose "cercana" (2026-09-23, prueba 053510): la antigua (hombro -0.25, codo 0.25,
# antebrazo horizontal) movia el centro de masas del brazo +12.4 cm y la politica
# de marcha daba pasos en el limite; esta lo mueve +7.5 cm (antebrazo ~26 grados
# hacia abajo, caja mas cerca y mas baja).
POSE_LLEVAR = {   # pose "mesa" (fondo de la caja a ~93 cm con la postura real: mesa de 86 cm)
    "left_shoulder_pitch_joint": -0.15,
    "left_shoulder_roll_joint": 0.10,
    "left_shoulder_yaw_joint": 0.0,
    "left_elbow_joint": 0.20,
    "left_wrist_roll_joint": 0.0,
    "left_wrist_pitch_joint": 0.0,
    "left_wrist_yaw_joint": 0.0,
}

# Brazo derecho en ESPEJO de la pose de transporte (--espejo): mismo pitch de
# hombro/codo/muneca, roll y yaw con el signo cambiado. Anula el par de giro que
# hace el brazo izquierdo al adelantarse (prueba real 045116: +2 grados de giro).
ESPEJO = {"pitch": 1, "roll": -1, "yaw": -1, "elbow": 1}
POSE_LLEVAR_DER = {}
for _n, _v in POSE_LLEVAR.items():
    _eje = next(k for k in ESPEJO if k in _n)
    POSE_LLEVAR_DER[_n.replace("left_", "right_")] = ESPEJO[_eje] * _v

# Brazo derecho HACIA ATRAS (--atras, peticion de fenix966): contrapeso del
# izquierdo. Calculado en h1_2.xml para que el centro de masas del brazo derecho
# (6.4 kg con la mano) vaya -12.5 cm en x mientras el izquierdo va +12.4 cm al
# pasar de su postura natural a la de transporte. Codo limitado a 1.50 (tope 1.60).
POSE_ATRAS_DER = {   # contrapeso de la pose mesa: -10.7 cm (cercana 0.46/1.36, antigua 0.72/1.32)
    "right_shoulder_pitch_joint": 0.63,
    "right_shoulder_roll_joint": -0.23,
    "right_shoulder_yaw_joint": 0.11,
    "right_elbow_joint": 1.32,
    "right_wrist_roll_joint": 0.0,
    "right_wrist_pitch_joint": 0.0,
    "right_wrist_yaw_joint": 0.0,
}

# Caja: tamano (m) y colocacion en el marco de la muneca.
CAJA = (0.256, 0.1285, 0.057)       # largo, ancho, grosor
# El grosor (5.7) va entre el pulgar opuesto (x ~0.16) y las yemas de los dedos
# casi estirados (x ~0.22), a lo largo de +x; asi toco la caja la mano real
# (yemas a 760-980 de apertura). Los 12.85 salen hacia -y (hacia el centro del
# cuerpo) desde justo delante del plano de los dedos; los 25.6 en z (vertical).
CAJA_POS = np.array([0.19, -0.030 - CAJA[1] / 2, 0.0])
CAJA_MEDIAS = np.array([CAJA[2] / 2, CAJA[1] / 2, CAJA[0] / 2])

# Dedos del modelo a partir de ANGLE_ACT de la mano real (0 cerrado, 1000
# abierto): junta = (1000 - A) / 1000 * rango. Valores del agarre real
# (agarre_completo.py): menique 668, anular 700, medio 733, indice 758,
# pulgar-flex 604, pulgar-rot 0 (opuesto).
ANGULOS_REALES = {"pinky": 668, "ring": 700, "middle": 733, "index": 758, "thumb_flex": 604, "thumb_rot": 0}

# mj_geomDistance devuelve 0 con algunas parejas caja-malla aunque sus puntos
# mas cercanos esten a decimetros (medido: 0.0 con 63 cm entre puntos). Por eso
# la holgura se mide con mj_collision y un margen de deteccion.
MARGEN_DET = 0.10

JUNTAS_ROBOT = [  # orden DDS 0..26 del H1-2
    "left_hip_yaw_joint", "left_hip_pitch_joint", "left_hip_roll_joint", "left_knee_joint",
    "left_ankle_pitch_joint", "left_ankle_roll_joint",
    "right_hip_yaw_joint", "right_hip_pitch_joint", "right_hip_roll_joint", "right_knee_joint",
    "right_ankle_pitch_joint", "right_ankle_roll_joint", "torso_joint",
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
    "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint", "left_wrist_yaw_joint",
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
    "right_elbow_joint", "right_wrist_roll_joint", "right_wrist_pitch_joint", "right_wrist_yaw_joint"]
NOMBRES_CSV = ["L_HipYaw", "L_HipPitch", "L_HipRoll", "L_Knee", "L_AnklePitch", "L_AnkleRoll",
               "R_HipYaw", "R_HipPitch", "R_HipRoll", "R_Knee", "R_AnklePitch", "R_AnkleRoll",
               "WaistYaw", "L_ShoulderPitch", "L_ShoulderRoll", "L_ShoulderYaw", "L_Elbow",
               "L_WristRoll", "L_WristPitch", "L_WristYaw", "R_ShoulderPitch", "R_ShoulderRoll",
               "R_ShoulderYaw", "R_Elbow", "R_WristRoll", "R_WristPitch", "R_WristYaw"]


def construir():
    spec = mujoco.MjSpec.from_file(MODELO)
    muneca = spec.body("left_wrist_yaw_link")
    g = muneca.add_geom()
    g.name = "caja"
    g.type = mujoco.mjtGeom.mjGEOM_BOX
    g.size = CAJA_MEDIAS
    g.pos = CAJA_POS
    g.rgba = [0.85, 0.55, 0.2, 0.9]
    # Colisiona (solo para detectar, no se simula dinamica) con margen: asi
    # mj_collision da contactos con su distancia real hasta MARGEN_DET de holgura.
    g.contype = 1
    g.conaffinity = 1
    g.margin = MARGEN_DET
    g.density = 0
    spec.visual.global_.offwidth = 1280
    spec.visual.global_.offheight = 960
    m = spec.compile()
    return m, mujoco.MjData(m)


def poner_dedos(m, d):
    def fija(nombre, frac):
        j = m.joint(nombre)
        lo, hi = m.jnt_range[j.id]
        d.qpos[m.jnt_qposadr[j.id]] = lo + (hi - lo) * frac
    for dedo in ("pinky", "ring", "middle", "index"):
        f = (1000 - ANGULOS_REALES[dedo]) / 1000
        fija(f"L_{dedo}_proximal_joint", f)
        fija(f"L_{dedo}_intermediate_joint", f)
    f = (1000 - ANGULOS_REALES["thumb_flex"]) / 1000
    fija("L_thumb_proximal_pitch_joint", f)
    fija("L_thumb_intermediate_joint", f)
    fija("L_thumb_distal_joint", f)
    fija("L_thumb_proximal_yaw_joint", (1000 - ANGULOS_REALES["thumb_rot"]) / 1000)


def geoms_de(m, prefijos_cuerpo):
    out = []
    for gi in range(m.ngeom):
        b = m.body(m.geom_bodyid[gi]).name
        if any(b.startswith(p) for p in prefijos_cuerpo):
            out.append(gi)
    return out


def distancia_minima(m, d, lado_a, lado_b, dmax=MARGEN_DET):
    """Menor distancia (negativa = penetracion) entre un geom de lado_a y uno de
    lado_b, segun los contactos de mj_collision. Si no hay ninguno, la holgura es
    mayor que el margen de deteccion y se devuelve dmax."""
    A, B = set(lado_a), set(lado_b)
    mujoco.mj_collision(m, d)
    mejor = (dmax, None, None)
    for c in d.contact[:d.ncon]:
        g1, g2 = c.geom1, c.geom2
        if (g1 in A and g2 in B) or (g1 in B and g2 in A):
            if c.dist < mejor[0]:
                mejor = (c.dist, g1, g2)
    return mejor


def nombre_geom(m, g):
    n = m.geom(g).name
    return n if n else f"geom{g}@{m.body(m.geom_bodyid[g]).name}"


def render(m, d, ruta, azimut, elev, dist=1.8):
    r = mujoco.Renderer(m, 720, 960)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = d.xpos[m.body("torso_link").id] + np.array([0.2, 0.0, -0.25])
    cam.distance, cam.azimuth, cam.elevation = dist, azimut, elev
    r.update_scene(d, cam)
    import PIL.Image
    PIL.Image.fromarray(r.render()).save(ruta)
    r.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--marcha", help="CSV de cuadrado.py con las 27 juntas")
    ap.add_argument("--salida", default=".")
    ap.add_argument("--ver", action="store_true", help="abre el visor interactivo al final")
    ap.add_argument("--espejo", action="store_true", help="brazo derecho en espejo de la pose de transporte")
    ap.add_argument("--atras", action="store_true", help="brazo derecho hacia atras (contrapeso)")
    a = ap.parse_args()
    os.makedirs(a.salida, exist_ok=True)

    m, d = construir()
    # Caja + mano (dedos L_* y la base de la mano, que cuelga de left_wrist_yaw_link).
    caja_y_mano = [m.geom("caja").id] + geoms_de(m, ["L_", "left_wrist_yaw"])
    # Resto del robot, solo geoms con colision (los visuales tienen contype 0) y
    # sin la cadena del propio brazo izquierdo, que no es un obstaculo para su mano.
    resto = [g for g in range(m.ngeom)
             if g not in caja_y_mano and m.geom_contype[g] and m.body(m.geom_bodyid[g]).name != "world"
             and not m.body(m.geom_bodyid[g]).name.startswith(("left_shoulder", "left_elbow", "left_wrist"))]

    d.qpos[:] = 0
    if m.jnt_type[0] == mujoco.mjtJoint.mjJNT_FREE:
        d.qpos[2] = 1.03; d.qpos[3] = 1.0
    pose = dict(POSE_LLEVAR)
    if a.atras:
        pose.update(POSE_ATRAS_DER)
        print("brazo derecho hacia atras:", {k.replace("_joint", ""): v for k, v in POSE_ATRAS_DER.items()})
    if a.espejo:
        pose.update(POSE_LLEVAR_DER)
        print("brazo derecho en espejo:", {k.replace("_joint", ""): round(v, 2) for k, v in POSE_LLEVAR_DER.items()})
    for n, v in pose.items():
        d.qpos[m.jnt_qposadr[m.joint(n).id]] = v
    poner_dedos(m, d)
    mujoco.mj_forward(m, d)

    T = m.body("torso_link").id
    Rt = d.xmat[T].reshape(3, 3)
    cg = Rt.T @ (d.geom_xpos[m.geom("caja").id] - d.xpos[T])
    print(f"centro de la caja respecto al torso: x {cg[0]:+.3f}  y {cg[1]:+.3f}  z {cg[2]:+.3f} m")
    dist, ga, gb = distancia_minima(m, d, caja_y_mano, resto)
    print(f"de pie: distancia minima caja/mano -> cuerpo = "
          + (f"{dist*100:.1f} cm ({nombre_geom(m, ga)} <-> {nombre_geom(m, gb)})" if ga is not None
             else f"> {MARGEN_DET*100:.0f} cm (nada dentro del margen)"))
    for az, el, nom in ((135, -15, "frente"), (90, -5, "lado"), (180, -60, "arriba")):
        render(m, d, os.path.join(a.salida, f"caja_{nom}.png"), az, el)

    mano_der = geoms_de(m, ["R_", "right_wrist", "right_elbow"])
    cuerpo_sin_brazo_der = [g for g in range(m.ngeom) if g not in mano_der and m.geom_contype[g]
                            and m.body(m.geom_bodyid[g]).name != "world"
                            and not m.body(m.geom_bodyid[g]).name.startswith(("right_shoulder",))]
    if a.atras:
        dist, ga, gb = distancia_minima(m, d, mano_der, cuerpo_sin_brazo_der)
        print("de pie: antebrazo/mano derecha -> cuerpo = "
              + (f"{dist*100:.1f} cm ({nombre_geom(m, ga)} <-> {nombre_geom(m, gb)})" if ga is not None else "> 10 cm"))

    if a.marcha:
        filas = list(csv.DictReader(open(a.marcha)))
        peor_der = (MARGEN_DET, None)
        filas = [f for f in filas if f["fase"] in ("recta", "giro", "pausa")]
        peor = (MARGEN_DET, None)
        piernas = [g for g in resto if m.body(m.geom_bodyid[g]).name.startswith(("left_hip", "left_knee", "left_ankle",
                                                                              "right_hip", "right_knee", "right_ankle", "pelvis"))]
        for k, f in enumerate(filas[::2]):
            for i, j in enumerate(JUNTAS_ROBOT):
                if j in pose:
                    continue
                d.qpos[m.jnt_qposadr[m.joint(j).id]] = float(f[NOMBRES_CSV[i] + "_q"])
            mujoco.mj_kinematics(m, d)
            dist, ga, gb = distancia_minima(m, d, caja_y_mano, piernas + [g for g in resto if g not in piernas])
            if ga is not None and dist < peor[0]:
                peor = (dist, (f["t"], f["fase"], nombre_geom(m, ga), nombre_geom(m, gb)))
            if a.atras:
                dd, g1, g2 = distancia_minima(m, d, mano_der, cuerpo_sin_brazo_der)
                if g1 is not None and dd < peor_der[0]:
                    peor_der = (dd, (f["t"], f["fase"], nombre_geom(m, g1), nombre_geom(m, g2)))
                    if dd < 0.03:
                        render(m, d, os.path.join(a.salida, "marcha_peor_derecho.png"), 200, -10)
                if dist < 0.02:
                    render(m, d, os.path.join(a.salida, f"marcha_peor.png"), 110, -10)
        if a.atras:
            print("marcha, brazo derecho atras: " + (f"nada a menos de {MARGEN_DET*100:.0f} cm" if peor_der[1] is None else
                  f"distancia minima {peor_der[0]*100:.1f} cm en t={peor_der[1][0]} ({peor_der[1][1]}: {peor_der[1][2]} <-> {peor_der[1][3]})"))
        if peor[1] is None:
            print(f"marcha ({len(filas[::2])} fotogramas): nada a menos de {MARGEN_DET*100:.0f} cm en toda la vuelta")
        else:
            print(f"marcha ({len(filas[::2])} fotogramas): distancia minima {peor[0]*100:.1f} cm en t={peor[1][0]} "
                  f"({peor[1][1]}: {peor[1][2]} <-> {peor[1][3]})")

    if a.ver:
        mujoco.viewer.launch(m, d)


if __name__ == "__main__":
    main()
