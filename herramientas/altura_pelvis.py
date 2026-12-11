"""Altura de la pelvis sobre el suelo a partir de una grabacion de rt/lowstate (laptop).

Con el robot de pie y los pies planos en el suelo, la altura sale de la cinematica de las piernas (juntas
medidas) y la inclinacion del torso (IMU): se calcula donde quedan las suelas respecto de la pelvis y se
gira con roll y pitch. Es el dato del que mas depende el mapa de alcance (5 cm de pelvis = ~8 cm de alcance).

    ./pc.sh herramientas/altura_pelvis.py datos/estado_<fecha>_de_pie.csv

Las suelas: el punto mas bajo de las mallas del pie (ankle_roll_link) del modelo oficial, con las juntas a 0.
"""
import argparse
import csv
import os
import sys

import mujoco
import numpy as np
import pinocchio as pin

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)
from reto import config  # noqa: E402
from reto.geometria import rot_x, rot_y  # noqa: E402

PIERNAS = ["left_hip_yaw_joint", "left_hip_pitch_joint", "left_hip_roll_joint", "left_knee_joint",
           "left_ankle_pitch_joint", "left_ankle_roll_joint", "right_hip_yaw_joint", "right_hip_pitch_joint",
           "right_hip_roll_joint", "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint"]


def suela_en_tobillo():
    """Altura de la suela bajo el origen de ankle_roll_link (m, negativa), del modelo MuJoCo oficial."""
    m = mujoco.MjModel.from_xml_path(config.MJCF_MANOS)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "left_ankle_roll_link")
    z = np.inf
    for g in range(m.ngeom):
        if m.geom_bodyid[g] != b or m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        mid = m.geom_dataid[g]
        v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
        w = v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
        z = min(z, float(w[:, 2].min()))
    return z - float(d.xpos[b][2])


def altura(q_piernas, roll, pitch, suela, modelo=None):
    """Altura de la pelvis (m) para 12 juntas de pierna (orden DDS) y la inclinacion (rad)."""
    m = modelo or pin.buildModelFromUrdf(config.URDF_MANOS)
    dd = m.createData()
    q = pin.neutral(m)
    for n, v in zip(PIERNAS, q_piernas):
        q[m.joints[m.getJointId(n)].idx_q] = v
    pin.framesForwardKinematics(m, dd, q)
    R = rot_y(pitch) @ rot_x(roll)            # inclinacion del torso (con la cintura a 0, la de la pelvis)
    zs = []
    for lado in ("left", "right"):
        p = dd.oMf[m.getFrameId(f"{lado}_ankle_roll_link")].translation
        zs.append((R @ p)[2] + suela)          # suela ~ plana bajo el tobillo con el pie apoyado
    return -float(np.mean(zs)), -float(zs[0]), -float(zs[1])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv")
    args = ap.parse_args()
    with open(args.csv, encoding="utf-8") as f:
        filas = list(csv.DictReader(f))
    q = np.array([[float(r[f"q{i}"]) for i in range(12)] for r in filas])
    roll = np.array([float(r["roll"]) for r in filas])
    pitch = np.array([float(r["pitch"]) for r in filas])
    suela = suela_en_tobillo()
    m = pin.buildModelFromUrdf(config.URDF_MANOS)
    h = np.array([altura(q[k], roll[k], pitch[k], suela, m) for k in range(0, len(filas), max(1, len(filas) // 200))])
    print(f"{len(filas)} muestras. Suela {suela * 100:.1f} cm bajo el tobillo.")
    print(f"Altura de la pelvis: {h[:, 0].mean():.3f} m (desv. {h[:, 0].std() * 1000:.1f} mm); "
          f"por el pie izq. {h[:, 1].mean():.3f}, der. {h[:, 2].mean():.3f} "
          f"(si difieren mas de 1 cm, algun pie no esta plano)")
    print(f"Roll medio {np.degrees(roll.mean()):.2f}°, pitch medio {np.degrees(pitch.mean()):.2f}°")
    print(f"-> poner cinematica.altura_pelvis: {h[:, 0].mean():.3f} en config/reto.yaml")


if __name__ == "__main__":
    main()
