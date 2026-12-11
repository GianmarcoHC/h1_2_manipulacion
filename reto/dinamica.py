"""Dinamica del H1-2 con pinocchio (URDF oficial con manos): par de gravedad y par de sosten de las piernas.

Modelo de base fija en la pelvis. La gravedad se gira con la inclinacion medida por la IMU (roll, pitch), asi que
el par sale bien aunque el torso no este vertical. Con la cintura a 0 el torso y la pelvis tienen la misma
orientacion (la IMU esta en el torso).

Par de cada junta (orden DDS, 27) para una postura q y una carga de los pies `carga` (0 = colgado, 1 = todo el
peso en los pies):

    tau = g(q) - J_pies(q)^T F_pies

  g(q):    lo que hay que hacer para sostener cada eslabon contra la gravedad, colgando de la pelvis (brazos y
           piernas). Colgado, es todo lo que necesitan las piernas.
  F_pies:  la fuerza del suelo en cada pie, vertical hacia arriba, carga * m * g / 2 en cada uno. De pie, es
           lo que hace que rodillas y caderas aguanten el peso de todo el cuerpo. Se aplica en el CENTRO DE
           PRESION: bajo la suela, a la misma x (horizontal, hacia delante) que el centro de masas. Asi los
           tobillos hacen el par que mantiene el centro de masas sobre los pies (peso x distancia horizontal
           centro de masas - tobillo). Aplicada en el tobillo, ese par sale 0 y el robot cae hacia delante.

    from reto.dinamica import Dinamica
    din = Dinamica()
    tau = din.par(q27, roll, pitch, carga=0.8)
"""
import numpy as np
import pinocchio as pin

from reto import config
from reto.geometria import rot_x, rot_y
from reto.juntas import NUM_MOTORES

# Nombres del URDF oficial, en orden DDS (motor_cmd[0..26])
NOMBRES_URDF = [
    "left_hip_yaw_joint", "left_hip_pitch_joint", "left_hip_roll_joint", "left_knee_joint",
    "left_ankle_pitch_joint", "left_ankle_roll_joint", "right_hip_yaw_joint", "right_hip_pitch_joint",
    "right_hip_roll_joint", "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint",
    "torso_joint",
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint", "left_elbow_pitch_joint",
    "left_elbow_roll_joint", "left_wrist_pitch_joint", "left_wrist_yaw_joint",
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint", "right_elbow_pitch_joint",
    "right_elbow_roll_joint", "right_wrist_pitch_joint", "right_wrist_yaw_joint",
]
G = 9.81


class Dinamica:
    def __init__(self, urdf=None, suela=-0.045):
        """suela: altura de la suela bajo el origen del tobillo (m); herramientas/altura_pelvis.py la mide en
        el modelo (-0.045)."""
        self.suela = suela
        m = pin.buildModelFromUrdf(urdf or config.URDF_MANOS)
        self.m, self.d = m, m.createData()
        ids = [m.getJointId(n) for n in NOMBRES_URDF]
        self.iq = np.array([m.joints[j].idx_q for j in ids])
        self.iv = np.array([m.joints[j].idx_v for j in ids])
        self.pies = [m.getFrameId("left_ankle_roll_link"), m.getFrameId("right_ankle_roll_link")]
        self.torso = m.getFrameId("torso_link")
        self.masa = float(sum(i.mass for i in m.inertias))
        self.q = pin.neutral(m)

    def par(self, q27, roll=0.0, pitch=0.0, carga=0.0):
        """Par (N m) de las 27 juntas para sostener la postura q27 con los pies cargando `carga` del peso."""
        m, d = self.m, self.d
        self.q[self.iq] = q27
        R = rot_y(pitch) @ rot_x(roll)                    # orientacion de la pelvis en el mundo (sin yaw)
        m.gravity.linear = R.T @ np.array([0.0, 0.0, -G])  # la gravedad vista desde la pelvis
        tau = pin.rnea(m, d, self.q, np.zeros(m.nv), np.zeros(m.nv)).copy()
        if carga > 0:
            pin.computeJointJacobians(m, d, self.q)
            pin.updateFramePlacements(m, d)
            com = R @ pin.centerOfMass(m, d, self.q)                     # en ejes del mundo, origen pelvis
            F = R.T @ np.array([0.0, 0.0, carga * self.masa * G / 2])   # fuerza del suelo, en la pelvis
            for f in self.pies:
                tob = R @ d.oMf[f].translation
                cop = np.array([com[0], tob[1], tob[2] + self.suela])    # centro de presion (mundo)
                r = R.T @ (cop - tob)                                     # del tobillo al CoP, en la pelvis
                J = pin.getFrameJacobian(m, d, f, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)
                Jp = J[:3] - pin.skew(r) @ J[3:]                          # jacobiano del punto CoP
                tau -= Jp.T @ F
        return tau[self.iv]

    def inclinacion_pies_planos(self, q27):
        """Roll y pitch (rad) que tendria el TORSO si cada pie estuviera plano en el suelo, solo con los angulos de
        las juntas (sin IMU). Devuelve [[roll, pitch] pie izquierdo, [roll, pitch] pie derecho].

        Con el pie plano, el mundo y el pie solo difieren en un giro de yaw (Rz). Entonces
            R_mundo_torso = Rz · R_pie_torso = Rz · (R_pelvis_pie)^T · R_pelvis_torso
        y el roll y el pitch salen de la tercera fila, que Rz no cambia:
            pitch = -asin(R[2,0]),  roll = atan2(R[2,1], R[2,2])
        Con la postura de pie (cintura a 0) da roll 0 y pitch = -(cadera + rodilla + tobillo) = 5.9 grados.
        """
        self.q[self.iq] = q27
        pin.framesForwardKinematics(self.m, self.d, self.q)
        R_torso = self.d.oMf[self.torso].rotation
        res = []
        for f in self.pies:
            R = self.d.oMf[f].rotation.T @ R_torso
            res.append([np.arctan2(R[2, 1], R[2, 2]), -np.arcsin(np.clip(R[2, 0], -1.0, 1.0))])
        return np.array(res)

    def centro_de_masas(self, q27, roll=0.0, pitch=0.0):
        """Centro de masas en ejes del mundo con origen en la pelvis (m)."""
        self.q[self.iq] = q27
        R = rot_y(pitch) @ rot_x(roll)
        return R @ pin.centerOfMass(self.m, self.d, self.q)


assert len(NOMBRES_URDF) == NUM_MOTORES
