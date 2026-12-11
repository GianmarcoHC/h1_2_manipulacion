"""Cinematica de los brazos del H1-2: directa (FK) e inversa (IK), sobre el URDF oficial con manos.

Marco de referencia: el del torso (con la cintura a 0 coincide con la pelvis): x adelante, y a la izquierda,
z arriba. Unidades: m y rad.

Punto de agarre (TCP) de cada mano: un marco anadido a la ultima junta de la muneca (config/reto.yaml,
`cinematica.tcp_*`), con estos ejes:
    x: hacia donde apuntan los dedos
    z: normal de la palma, hacia fuera de la palma (hacia el objeto)
    y: z x x
Asi, "palma hacia abajo" es z del TCP = (0, 0, -1) en el torso.

IK: minimos cuadrados amortiguados (Levenberg-Marquardt) sobre las 7 juntas de un brazo, con los limites
del URDF menos un margen. Las piernas, la cintura y los dedos quedan fijos.

    from reto.cinematica import Cinematica
    cin = Cinematica()
    T = cin.fk("izquierda", q7)                  # pin.SE3 del TCP en el torso
    q7, ok, err_p, err_a = cin.ik("izquierda", T_objetivo, q_semilla)
    T = cin.fk("izquierda", q7, punto="indice")  # la yema del indice (nivel 1), mismos ejes que el TCP

Puntos: "agarre" (cinematica.tcp_<lado>, entre los dedos y el pulgar) e "indice" (cinematica.tcp_indice_<lado>: la
yema del indice estirado, cerca de la punta; medida sobre la malla del modelo oficial de la mano).
"""
import numpy as np
import pinocchio as pin

from reto import config

JUNTAS = {
    "izquierda": ["left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
                  "left_elbow_pitch_joint", "left_elbow_roll_joint", "left_wrist_pitch_joint",
                  "left_wrist_yaw_joint"],
    "derecha": ["right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
                "right_elbow_pitch_joint", "right_elbow_roll_joint", "right_wrist_pitch_joint",
                "right_wrist_yaw_joint"],
}
# Ejes del TCP en el marco de wrist_yaw_link (columnas x, y, z). Con los brazos a 0 los dedos apuntan
# hacia +x de la muneca y la palma mira hacia dentro: -y la izquierda, +y la derecha.
_R_TCP = {
    "izquierda": np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float),
    "derecha": np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float),
}


def rotacion(dedos, normal):
    """Rotacion del TCP con los dedos hacia `dedos` y la palma mirando hacia `normal` (se ortogonaliza)."""
    x = np.asarray(dedos, float)
    x = x / np.linalg.norm(x)
    z = np.asarray(normal, float)
    z = z - (z @ x) * x
    z = z / np.linalg.norm(z)
    return np.column_stack([x, np.cross(z, x), z])


class Cinematica:
    def __init__(self, cfg=None):
        cfg = cfg or config.cargar()
        c = cfg["cinematica"]
        self.margen = c["margen_limites"]
        self.err_p_max = c["error_posicion_max"]
        self.err_a_max = np.radians(c["error_angulo_max_deg"])
        m = pin.buildModelFromUrdf(config.URDF_MANOS)
        self.tcp, self.iq, self.iv, self.lim = {}, {}, {}, {}
        self.tcp_punto = {}
        for lado, nombres in JUNTAS.items():
            ids = [m.getJointId(n) for n in nombres]
            self.iq[lado] = np.array([m.joints[j].idx_q for j in ids])
            self.iv[lado] = np.array([m.joints[j].idx_v for j in ids])
            lo = m.lowerPositionLimit[self.iq[lado]] + self.margen
            hi = m.upperPositionLimit[self.iq[lado]] - self.margen
            self.lim[lado] = (lo, hi)
            padre = m.frames[m.getFrameId(nombres[-1].replace('_joint', '_link'))].parentFrame
            for punto, clave in (("agarre", f"tcp_{lado}"), ("indice", f"tcp_indice_{lado}")):
                if clave not in c:
                    continue
                f = pin.Frame(f"{punto}_{lado}", ids[-1], padre, pin.SE3(_R_TCP[lado], np.array(c[clave], float)),
                              pin.FrameType.OP_FRAME)
                self.tcp_punto[(lado, punto)] = m.addFrame(f)
            self.tcp[lado] = self.tcp_punto[(lado, "agarre")]
        self.m = m
        self.d = m.createData()
        self.q = pin.neutral(m)           # postura completa; solo se cambian los brazos

    def _poner(self, lado, q7):
        self.q[self.iq[lado]] = q7
        pin.framesForwardKinematics(self.m, self.d, self.q)

    def fk(self, lado, q7, punto="agarre"):
        """Pose (pin.SE3) del TCP (o de la yema del indice) en el marco del torso."""
        self._poner(lado, q7)
        return self.d.oMf[self.tcp_punto[(lado, punto)]].copy()

    def ik(self, lado, objetivo, semilla=None, iter_max=150, lam=0.05, peso_rot=0.3, punto="agarre"):
        """IK de un brazo hacia `objetivo` (pin.SE3 del TCP en el torso).

        Devuelve (q7, ok, error_posicion_m, error_angulo_rad). `peso_rot` (m/rad) pesa la orientacion
        frente a la posicion (0.3: 1 rad de error cuenta como 30 cm)."""
        lo, hi = self.lim[lado]
        marco = self.tcp_punto[(lado, punto)]
        q7 = np.clip(np.zeros(7) if semilla is None else np.asarray(semilla, float), lo, hi)
        W = np.diag([1, 1, 1, peso_rot, peso_rot, peso_rot])
        for _ in range(iter_max):
            self._poner(lado, q7)
            T = self.d.oMf[marco]
            e_p = objetivo.translation - T.translation
            e_r = pin.log3(objetivo.rotation @ T.rotation.T)          # en el marco del torso
            if np.linalg.norm(e_p) < self.err_p_max * 0.2 and np.linalg.norm(e_r) < self.err_a_max * 0.2:
                break
            J = pin.computeFrameJacobian(self.m, self.d, self.q, marco,
                                         pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)[:, self.iv[lado]]
            e = W @ np.concatenate([e_p, e_r])
            Jw = W @ J
            dq = Jw.T @ np.linalg.solve(Jw @ Jw.T + lam**2 * np.eye(6), e)
            q7 = np.clip(q7 + dq, lo, hi)
        self._poner(lado, q7)
        T = self.d.oMf[marco]
        err_p = float(np.linalg.norm(objetivo.translation - T.translation))
        err_a = float(np.linalg.norm(pin.log3(objetivo.rotation @ T.rotation.T)))
        return q7, (err_p <= self.err_p_max and err_a <= self.err_a_max), err_p, err_a
