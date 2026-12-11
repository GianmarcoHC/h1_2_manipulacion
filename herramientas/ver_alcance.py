"""Ver el alcance en 3D: el brazo intenta llegar (palma abajo) a puntos cada vez mas lejos sobre la mesa.

Verde: la IK llega (y el brazo no toca la mesa). Rojo: no llega. Es cinematica pura (sin fisica): sirve para
VER lo que calcula el mapa de alcance y como cambia con la altura de la pelvis.

    ./pc.sh herramientas/ver_alcance.py                          # ventana; pelvis de config/reto.yaml
    ./pc.sh herramientas/ver_alcance.py --altura-pelvis 0.98     # comparar
    ./pc.sh herramientas/ver_alcance.py --altura-pelvis 1.08
    ./pc.sh herramientas/ver_alcance.py --lado derecha --y -0.15
    ./pc.sh herramientas/ver_alcance.py --guardar alcance.png    # sin ventana: guarda una imagen

En la ventana: raton izquierdo gira, derecho desplaza, rueda acerca. Cierra la ventana para terminar.
"""
import argparse
import os
import sys
import time

import mujoco
import numpy as np
import pinocchio as pin

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)
sys.path.insert(0, os.path.join(RAIZ, "herramientas"))
sys.path.insert(0, os.path.join(RAIZ, "sim", "gemelo"))
from reto import config  # noqa: E402
from reto.cinematica import Cinematica, JUNTAS  # noqa: E402
import mapa_alcance as ma  # noqa: E402
import modelo as mod  # noqa: E402


def resolver(cin, choq, lado, p, semilla):
    """Primera solucion palma abajo (0/20/35 grados) sin tocar la mesa, o None."""
    for fam, _, R in ma.orientaciones(lado):
        if fam != "abajo":
            continue
        for s in ([semilla] if semilla is not None else []) + ma.semillas(lado):
            q, ok, _, _ = cin.ik(lado, pin.SE3(R, p), s, iter_max=80)
            if ok and choq.libre(lado, q):
                return q
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--lado", default="izquierda", choices=("izquierda", "derecha"))
    ap.add_argument("--y", type=float, default=0.15, help="y del recorrido en el torso (m)")
    ap.add_argument("--desde", type=float, default=0.30)
    ap.add_argument("--hasta", type=float, default=0.66)
    ap.add_argument("--paso", type=float, default=0.03)
    ap.add_argument("--altura", type=float, default=0.05, help="TCP sobre la mesa (m)")
    ap.add_argument("--altura-pelvis", type=float)
    ap.add_argument("--guardar", help="ruta .png: sin ventana, guarda la ultima postura alcanzada")
    args = ap.parse_args()

    cfg = config.cargar()
    if args.altura_pelvis:
        cfg["cinematica"]["altura_pelvis"] = args.altura_pelvis
    h = cfg["cinematica"]["altura_pelvis"]
    cin = Cinematica(cfg)
    choq = ma.Choques(cfg, 0.01)
    z_tcp = cfg["escena"]["mesa"]["alto"] - h + args.altura          # en el torso

    # Modelo para dibujar: el del gemelo (robot con manos + mesa), puesto a mano, sin fisica
    M = mod.Modelo(cfg)
    m, d = M.m, mujoco.MjData(M.m)
    jq = {lado: np.array([m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in JUNTAS[lado]])
          for lado in JUNTAS}
    d.qpos[:] = m.qpos0
    d.qpos[2] = h
    for k in range(m.njnt):                                  # objetos fuera de la mesa: no tapan las marcas
        if m.jnt_type[k] == mujoco.mjtJoint.mjJNT_FREE and (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, k) or "").startswith("obj_"):
            a = m.jnt_qposadr[k]
            d.qpos[a:a + 3] = [1.5, 0.3 * k, 0.05]

    print(f"Pelvis a {h:.2f} m: la mesa queda {h - 0.86:.2f} m por debajo de la pelvis; el hombro, "
          f"{h + 0.423 - 0.86 - args.altura:.2f} m por encima del punto de agarre.")
    objetivos, semilla = [], None
    for x in np.arange(args.desde, args.hasta + 1e-9, args.paso):
        q = resolver(cin, choq, args.lado, np.array([x, args.y, z_tcp]), semilla)
        objetivos.append((x, q))
        if q is not None:
            semilla = q
        print(f"  x = {x:.2f} m: {'llega' if q is not None else 'NO llega'}")
    alcanzados = [x for x, q in objetivos if q is not None]
    print(f"Alcance maximo en x: {max(alcanzados):.2f} m" if alcanzados else "No llega a ningun punto")

    def marcas(scn):
        scn.ngeom = 0
        for x, q in objetivos:
            if scn.ngeom >= scn.maxgeom:
                break
            col = np.array([0.1, 0.8, 0.2, 1] if q is not None else [0.9, 0.1, 0.1, 1], np.float32)
            mujoco.mjv_initGeom(scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE, np.array([0.015, 0, 0]),
                                np.array([x, args.y, z_tcp + h]), np.eye(3).ravel(), col)
            scn.ngeom += 1

    def poner(q):
        d.qpos[jq[args.lado]] = q
        mujoco.mj_forward(m, d)

    if args.guardar:
        if alcanzados:
            poner([q for _, q in objetivos if q is not None][-1])
        r = mujoco.Renderer(m, 720, 960)
        cam = mujoco.MjvCamera()
        cam.lookat[:] = [0.35, args.y, 0.9]
        cam.azimuth, cam.elevation, cam.distance = 90 if args.y > 0 else -90, -12, 1.25
        r.update_scene(d, cam)
        for x, q in objetivos:                                # las marcas, a mano en la escena del render
            g = r.scene.geoms[r.scene.ngeom]
            col = np.array([0.1, 0.8, 0.2, 1] if q is not None else [0.9, 0.1, 0.1, 1], np.float32)
            mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_SPHERE, np.array([0.015, 0, 0]),
                                np.array([x, args.y, z_tcp + h]), np.eye(3).ravel(), col)
            r.scene.ngeom += 1
        import cv2
        cv2.imwrite(args.guardar, r.render()[:, :, ::-1])
        print(f"Imagen en {args.guardar}")
        return

    from mujoco import viewer as mj_viewer
    with mj_viewer.launch_passive(m, d) as v:
        v.cam.lookat[:] = [0.35, args.y, 0.9]
        v.cam.azimuth, v.cam.elevation, v.cam.distance = 90 if args.y > 0 else -90, -10, 1.8
        marcas(v.user_scn)
        q_prev = np.zeros(7)
        while v.is_running():
            for x, q in objetivos:                            # recorre los puntos alcanzados, despacio
                if q is None or not v.is_running():
                    continue
                for s in np.linspace(0, 1, 40):
                    poner(q_prev + (q - q_prev) * (10 * s**3 - 15 * s**4 + 6 * s**5))
                    v.sync()
                    time.sleep(0.02)
                q_prev = q
                time.sleep(0.3)
            for s in np.linspace(0, 1, 40):                   # vuelta al reposo y otra vez
                poner(q_prev * (1 - s))
                v.sync()
                time.sleep(0.02)
            q_prev = np.zeros(7)


if __name__ == "__main__":
    main()
