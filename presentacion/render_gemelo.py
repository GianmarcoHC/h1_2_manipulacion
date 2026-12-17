"""Imágenes del gemelo para la presentación: el H1-2 de pie ante la mesa, con los objetos y las bandejas.

    ./pc.sh presentacion/render_gemelo.py

Cinemática pura (sin física): piernas en la postura de pie, brazos en la pose de espera y los objetos donde estaban al
empezar la tirada del nivel 3 del robot. Escribe presentacion/figuras/gemelo_*.png.
"""
import os
import sys

import cv2
import mujoco
import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)
sys.path.insert(0, os.path.join(RAIZ, "sim", "gemelo"))
from reto import config  # noqa: E402
from reto.cinematica import JUNTAS  # noqa: E402
import modelo as mod  # noqa: E402

SALIDA = os.path.join(RAIZ, "presentacion", "figuras")
# Posiciones vistas al empezar el nivel 3 (torso, m) y giro en planta (grados)
OBJETOS = {"cubo": (0.379, 0.022, 58), "esfera": (0.514, 0.150, 0), "cilindro": (0.518, 0.048, 0),
           "prisma": (0.390, 0.158, 47)}


def main():
    cfg = config.cargar()
    h = cfg["cinematica"]["altura_pelvis"]
    M = mod.Modelo(cfg)
    m, d = M.m, mujoco.MjData(M.m)
    d.qpos[:] = m.qpos0
    d.qpos[2] = h
    nombres = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j) or "" for j in range(m.njnt)]
    pie = np.radians(cfg["cinematica"]["postura_pie_deg"])
    piernas = [n for n in nombres if ("hip" in n or "knee" in n or "ankle" in n)]
    orden = ["left_hip_yaw", "left_hip_pitch", "left_hip_roll", "left_knee", "left_ankle_pitch", "left_ankle_roll",
             "right_hip_yaw", "right_hip_pitch", "right_hip_roll", "right_knee", "right_ankle_pitch",
             "right_ankle_roll", "torso"]
    for k, base in enumerate(orden):
        cand = [n for n in nombres if n.startswith(base)]
        if cand:
            d.qpos[m.jnt_qposadr[nombres.index(cand[0])]] = pie[k]
    espera = np.radians(cfg["cuerpo"]["pose_espera_brazos_deg"])
    for i, lado in enumerate(("izquierda", "derecha")):
        for k, n in enumerate(JUNTAS[lado]):
            d.qpos[m.jnt_qposadr[nombres.index(n)]] = espera[7 * i + k]
    # El torso en el origen de la cinemática: la pelvis a h; los objetos, en el marco del torso -> mundo
    mujoco.mj_forward(m, d)
    torso = m.body("torso_link").id if "torso_link" in [m.body(b).name for b in range(m.nbody)] else 1
    p_t, R_t = d.xpos[torso].copy(), d.xmat[torso].reshape(3, 3).copy()
    z_mesa = cfg["escena"]["mesa"]["alto"]
    for k, n in enumerate(nombres):
        if not n.startswith("obj_"):
            continue
        a = m.jnt_qposadr[k]
        clave = next((o for o in OBJETOS if o in n), None)
        if clave is None:
            d.qpos[a:a + 3] = [3, 3, -1]
            continue
        x, y, giro = OBJETOS[clave]
        w = p_t + R_t @ np.array([x, y, 0.0])
        b = m.jnt_bodyid[k]
        gid = [g for g in range(m.ngeom) if m.geom_bodyid[g] == b]
        alto = max(m.geom_size[g][2] if m.geom_type[g] in (mujoco.mjtGeom.mjGEOM_BOX, mujoco.mjtGeom.mjGEOM_CYLINDER)
                   else m.geom_size[g][0] for g in gid) if gid else 0.03
        d.qpos[a:a + 3] = [w[0], w[1], z_mesa + alto + 0.001]
        c, s = np.cos(np.radians(giro) / 2), np.sin(np.radians(giro) / 2)
        d.qpos[a + 3:a + 7] = [c, 0, 0, s]
    mujoco.mj_forward(m, d)
    os.makedirs(SALIDA, exist_ok=True)
    rv = mujoco.Renderer(m, 960, 560)                     # vertical, para la portada
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0.30, 0.02, 0.98]
    cam.azimuth, cam.elevation, cam.distance = 148, -16, 2.05
    rv.update_scene(d, cam)
    cv2.imwrite(os.path.join(SALIDA, "gemelo_vertical.png"), rv.render()[:, :, ::-1])
    r = mujoco.Renderer(m, 900, 1200)
    vistas = {"gemelo_portada": ([0.35, 0.0, 0.85], 145, -22, 2.3), "gemelo_lado": ([0.40, 0.0, 0.85], 160, -18, 2.0),
              "gemelo_arriba": ([0.45, 0.05, 0.86], 180, -60, 1.6)}
    for nombre, (look, az, el, dist) in vistas.items():
        cam = mujoco.MjvCamera()
        cam.lookat[:] = look
        cam.azimuth, cam.elevation, cam.distance = az, el, dist
        r.update_scene(d, cam)
        cv2.imwrite(os.path.join(SALIDA, nombre + ".png"), r.render()[:, :, ::-1])
        print(nombre)
    print("objetos:", [n for n in nombres if n.startswith("obj_")])


if __name__ == "__main__":
    main()
