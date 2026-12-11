"""Choques de los brazos con la mesa y con el propio robot, sobre el modelo oficial con manos (MuJoCo).

Va en el robot (no usa sim/): el robot con la pelvis en el origen (marco del torso = mundo de este modelo, con la
cintura a 0) y el tablero como una caja colocada donde lo midio la camara (plano y marco de la mesa).

    ch = Choques(cfg, mesa={"centro": (x, y), "yaw_deg": g, "normal": nt, "z": z0})
    ch.poner({"izquierda": q7}, dedos={"izquierda": SENALAR})
    ch.holgura_mesa("izquierda", excluir={"L_index_intermediate"})   # m (negativa = dentro)
    ch.choca_consigo("izquierda")
    ch.punto_mas_bajo("izquierda", "L_index_intermediate", nt)       # punto de la malla mas bajo segun nt
"""
import mujoco
import numpy as np

from reto import config
from reto.cinematica import JUNTAS

# Juntas de los dedos de cada DOF de la Inspire (0 = cerrado, 1000 = abierto); q = (1 - a/1000) * maximo del rango
_DEDOS_DOF = {0: ("pinky_proximal", "pinky_intermediate"), 1: ("ring_proximal", "ring_intermediate"),
              2: ("middle_proximal", "middle_intermediate"), 3: ("index_proximal", "index_intermediate"),
              4: ("thumb_proximal_pitch", "thumb_intermediate", "thumb_distal"), 5: ("thumb_proximal_yaw",)}
_PREFIJOS = {"izquierda": ("left_shoulder", "left_elbow", "left_wrist", "L_"),
             "derecha": ("right_shoulder", "right_elbow", "right_wrist", "R_")}


N_OBSTACULOS = 6                                   # los demas objetos de la mesa (nivel 3), como cilindros


class Choques:
    def __init__(self, cfg=None, mesa=None, grosor=0.03):
        self.cfg = cfg or config.cargar()
        m_cfg = self.cfg["escena"]["mesa"]
        mesa = mesa or {}
        z_mesa = mesa.get("z", m_cfg["alto"] - self.cfg["cinematica"]["altura_pelvis"])
        e = self.cfg["escena"]
        cx = mesa.get("centro", (0.074 + e["d_borde_mesa"] + m_cfg["largo_x"] / 2, 0.0))
        nt = np.asarray(mesa.get("normal", (0.0, 0.0, 1.0)), float)
        nt = nt / np.linalg.norm(nt)
        yaw = np.radians(mesa.get("yaw_deg", 0.0) or 0.0)
        # Ejes de la caja: z = normal, x = proyeccion del eje de la mesa
        ex = np.array([np.cos(yaw), np.sin(yaw), 0.0])
        ex = ex - (ex @ nt) * nt
        ex /= np.linalg.norm(ex)
        R = np.column_stack([ex, np.cross(nt, ex), nt])
        q = np.zeros(4)
        mujoco.mju_mat2Quat(q, R.ravel())
        # Centro de la caja: en el plano, bajo el centro (x, y) medido, medio grosor por debajo
        p_sup = np.array([cx[0], cx[1], z_mesa])
        p = p_sup - nt * grosor / 2
        hx, hy = m_cfg["largo_x"] / 2, m_cfg["ancho_y"] / 2
        xml = f"""<mujoco>
  <include file="{config.MJCF_MANOS}"/>
  <compiler meshdir="{config.MODELO_MANOS}/meshes"/>
  <worldbody>
    <geom name="tablero" type="box" pos="{p[0]:.5f} {p[1]:.5f} {p[2]:.5f}" quat="{q[0]:.6f} {q[1]:.6f} {q[2]:.6f} {q[3]:.6f}"
          size="{hx:.4f} {hy:.4f} {grosor / 2:.4f}" rgba="0.1 0.1 0.1 1"/>
{"".join(f'    <geom name="obstaculo{i}" type="cylinder" pos="{10 + i} 10 10" size="0.03 0.05" contype="0" conaffinity="0"/>{chr(10)}' for i in range(N_OBSTACULOS))}  </worldbody>
</mujoco>"""
        m = mujoco.MjModel.from_xml_string(xml)
        self.m, self.d = m, mujoco.MjData(m)
        self.normal, self.z_mesa, self.p_sup = nt, z_mesa, p_sup
        self.tablero = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "tablero")
        self.obstaculos = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, f"obstaculo{i}") for i in range(N_OBSTACULOS)]
        self.n_obst = 0
        nb = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or "" for b in range(m.nbody)]
        self.nombre_cuerpo = nb
        colision = (m.geom_contype != 0) | (m.geom_conaffinity != 0)
        self.geoms_lado = {lado: np.array([g for g in range(m.ngeom) if colision[g] and g != self.tablero
                                           and nb[m.geom_bodyid[g]].startswith(pre)])
                           for lado, pre in _PREFIJOS.items()}
        mano_pre = {"izquierda": ("L_", "left_wrist"), "derecha": ("R_", "right_wrist")}
        self.geoms_mano = {lado: {g for g in range(m.ngeom) if nb[m.geom_bodyid[g]].startswith(pre)}
                           for lado, pre in mano_pre.items()}
        jq = lambda n: m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)]  # noqa: E731
        self.qadr = {lado: np.array([jq(n) for n in JUNTAS[lado]]) for lado in JUNTAS}
        self.dedos = {}
        for lado, L in (("izquierda", "L_"), ("derecha", "R_")):
            self.dedos[lado] = []
            for dof, juntas in _DEDOS_DOF.items():
                for j in juntas:
                    jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"{L}{j}_joint")
                    self.dedos[lado].append((dof, m.jnt_qposadr[jid], float(m.jnt_range[jid, 1])))
        self.altura = 0.0                                 # pelvis en el origen: marco del torso
        self._base = None
        self.poner({})
        self._base = self._pares_robot()

    def poner(self, q_brazos, dedos=None):
        d = self.d
        d.qpos[:] = self.m.qpos0
        d.qpos[:3] = 0.0
        d.qpos[3:7] = [1, 0, 0, 0]
        for lado, q in q_brazos.items():
            d.qpos[self.qadr[lado]] = q
        for lado, a6 in (dedos or {}).items():
            for dof, adr, qmax in self.dedos[lado]:
                d.qpos[adr] = (1.0 - a6[dof] / 1000.0) * qmax
        mujoco.mj_forward(self.m, d)

    def _pares_robot(self):
        out = set()
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            if self.tablero not in (c.geom1, c.geom2) and c.dist < 0:
                out.add((min(c.geom1, c.geom2), max(c.geom1, c.geom2)))
        return out

    def poner_obstaculos(self, obst):
        """Los demas objetos de la mesa como cilindros verticales: [(x, y, z_base, radio, alto)] en el torso (la base
        sobre el tablero; el eje a lo largo de la normal de la mesa). [] los quita."""
        m = self.m
        self.n_obst = min(len(obst), N_OBSTACULOS)
        q = np.zeros(4)
        z = np.array([0.0, 0.0, 1.0])
        eje = np.cross(z, self.normal)
        ang = float(np.arccos(np.clip(self.normal @ z, -1, 1)))
        if np.linalg.norm(eje) > 1e-9:
            mujoco.mju_axisAngle2Quat(q, eje / np.linalg.norm(eje), ang)
        else:
            q[:] = [1, 0, 0, 0]
        for i, g in enumerate(self.obstaculos):
            if i < self.n_obst:
                x, y, zb, r, h = obst[i]
                m.geom_pos[g] = np.array([x, y, zb]) + self.normal * h / 2
                m.geom_size[g, :2] = [r, h / 2]
                m.geom_quat[g] = q
                m.geom_rbound[g] = float(np.hypot(r, h / 2))
            else:
                m.geom_pos[g] = [10 + i, 10, 10]
        mujoco.mj_forward(m, self.d)

    def holgura_obstaculos(self, lado, distmax=0.2):
        """Distancia minima (m) de la MANO `lado` a los obstaculos puestos (distmax si no hay)."""
        m, d = self.m, self.d
        mejor = distmax
        ft = np.zeros(6)
        mano = [g for g in self.geoms_lado[lado] if g in self.geoms_mano[lado]]
        for o in self.obstaculos[:self.n_obst]:
            for g in mano:
                mejor = min(mejor, mujoco.mj_geomDistance(m, d, int(g), int(o), distmax, ft))
        return float(mejor)

    def holgura_mesa(self, lado, excluir=(), distmax=0.2):
        """Distancia minima (m) entre los eslabones del brazo `lado` (salvo los cuerpos de `excluir`) y el tablero."""
        m, d = self.m, self.d
        mejor = distmax
        ft = np.zeros(6)
        for g in self.geoms_lado[lado]:
            if self.nombre_cuerpo[m.geom_bodyid[g]] in excluir:
                continue
            mejor = min(mejor, mujoco.mj_geomDistance(m, d, int(g), self.tablero, distmax, ft))
        return float(mejor)

    def choca_consigo(self, lado):
        """True si un eslabon del brazo `lado` toca otro del robot (salvo los que ya se tocan en reposo)."""
        geoms = set(self.geoms_lado[lado].tolist())
        mano = self.geoms_mano[lado]
        for a, b in self._pares_robot() - (self._base or set()):
            if (a in mano and b in mano):
                continue                                  # dedos entre si y con la palma (al cerrarlos se tocan)
            if a in geoms or b in geoms:
                return True
        return False

    def punto_mas_bajo(self, lado, cuerpo, normal=None):
        """Vertice de las mallas de colision de `cuerpo` mas bajo segun la normal de la mesa (en el torso)."""
        m, d = self.m, self.d
        n = self.normal if normal is None else np.asarray(normal, float)
        b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, cuerpo)
        mejor, p_mejor = np.inf, None
        for g in np.where(m.geom_bodyid == b)[0]:
            if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or (m.geom_contype[g] == 0 and m.geom_conaffinity[g] == 0):
                continue
            mid = m.geom_dataid[g]
            V = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
            W = d.geom_xpos[g] + V @ d.geom_xmat[g].reshape(3, 3).T
            h = W @ n
            k = int(np.argmin(h))
            if h[k] < mejor:
                mejor, p_mejor = h[k], W[k]
        return p_mejor
