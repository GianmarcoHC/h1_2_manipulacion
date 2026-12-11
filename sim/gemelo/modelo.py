"""Construye el modelo MuJoCo del gemelo: el H1-2 oficial con manos Inspire + la estacion del reto.

- Geometria, masas y manos: modelo/h1_2_manos_oficial/h1_2.xml (Unitree, xr_teleoperate).
- Rangos, limites de par y friccion de las 27 juntas del cuerpo: los de unitree_mujoco
  (modelo/h1_2_unitree_mujoco/h1_2_handless.xml). Los dos modelos coinciden en cinematica a 2 mm (muneca),
  pero el oficial tiene otros rangos de rodilla y muneca y sus motores no tienen limite de par.
- Sensores de la IMU en el sitio "imu" del torso, como unitree_mujoco.
- Estacion del reto: sim/mundo.py.

Los 27 primeros actuadores son el cuerpo en el orden DDS (motor_cmd[0..26]); los 24 siguientes, los dedos.
"""
import os
import sys
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import yaml

AQUI = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.dirname(AQUI)
sys.path.insert(0, os.path.dirname(SIM))
sys.path.insert(0, SIM)
from reto import config  # noqa: E402
import mundo  # noqa: E402

CONFIG_GEMELO = os.path.join(AQUI, "gemelo.yaml")
MJCF_UNITREE = os.path.join(config.RAIZ, "modelo", "h1_2_unitree_mujoco", "h1_2_handless.xml")
N_CUERPO = 27


def cargar_config(ruta=CONFIG_GEMELO):
    with open(ruta, encoding="utf-8") as f:
        return yaml.safe_load(f)


def _limites_unitree():
    """Rangos de junta y limites de par de los 27 motores, en orden DDS, del modelo de unitree_mujoco."""
    raiz = ET.parse(MJCF_UNITREE).getroot()
    rangos = {j.get("name"): [float(v) for v in j.get("range").split()]
              for j in raiz.iter("joint") if j.get("range")}
    motores = list(raiz.find("actuator"))
    par = [float(mo.get("ctrlrange").split()[1]) for mo in motores]
    rango = [rangos[mo.get("joint")] for mo in motores]
    assert len(par) == N_CUERPO
    return np.array(rango), np.array(par)


def xml(cfg_reto=None, cfg_gemelo=None, con_mesa=True, escena="objetos", semilla=0):
    """MJCF completo del gemelo (texto). con_mesa=False: sin la estacion (para practicar el Hito 0).
    escena: lo que hay encima de la mesa, "objetos", "dianas" (nivel 1, al azar con `semilla`) o "vacia"."""
    dt = (cfg_gemelo or cargar_config())["fisica"]["dt"]
    return f"""<mujoco model="gemelo H1-2 reto de manipulacion">
  <include file="{config.MJCF_MANOS}"/>
  <compiler meshdir="{os.path.join(config.MODELO_MANOS, 'meshes')}"/>
  <option timestep="{dt}"/>
{mundo.VISUAL}  <asset>
{mundo.ASSETS_SUELO}{mundo.assets(cfg_reto) if con_mesa else ""}  </asset>
  <worldbody>
{mundo.SUELO_Y_LUZ}{mundo.worldbody(cfg_reto, escena, semilla) if con_mesa else ""}  </worldbody>
  <sensor>
    <framequat name="imu_quat" objtype="site" objname="imu"/>
    <gyro name="imu_gyro" site="imu"/>
    <accelerometer name="imu_acc" site="imu"/>
  </sensor>
</mujoco>
"""


def compilar(texto, cfg_gemelo=None, cfg_reto=None):
    """MjModel del texto MJCF, con los marcadores ArUco del dorso de las manos (gemelo.yaml, marcadores_mano)
    anadidos a wrist_yaw_link con MjSpec (el robot viene de un include: no se puede escribir dentro en el XML)."""
    import math
    cfg = cfg_gemelo or cargar_config()
    mk = cfg.get("marcadores_mano")
    if not mk:
        return mujoco.MjModel.from_xml_string(texto)
    cfg_r = cfg_reto or config.cargar()
    spec = mujoco.MjSpec.from_string(texto)
    margen = cfg_r["escena"]["aruco"]["margen"]
    h = mk["lado"] * (1 + 2 * margen) / 2
    for lado, cuerpo, ang in (("izquierda", "left_wrist_yaw_link", -math.pi / 2),
                              ("derecha", "right_wrist_yaw_link", math.pi / 2)):
        ident = int(mk[lado]["id"])
        tex = spec.add_texture()
        tex.name, tex.type, tex.file = f"tex_mano_{ident}", mujoco.mjtTexture.mjTEXTURE_2D, mundo.png_aruco(cfg_r, ident)
        mat = spec.add_material()
        mat.name, mat.specular, mat.shininess, mat.reflectance = f"mat_mano_{ident}", 0.0, 0.0, 0.0
        mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = tex.name
        g = spec.body(cuerpo).add_geom()
        # caja fina con la cara +z hacia fuera del dorso (z local -> +y de la muneca izquierda, -y de la derecha)
        g.name, g.type = f"aruco_mano_{lado}", mujoco.mjtGeom.mjGEOM_BOX
        g.size = [h, h, 0.0005]
        g.pos = mk[lado]["pos"]
        g.quat = [math.cos(ang / 2), math.sin(ang / 2), 0.0, 0.0]
        g.material = mat.name
        g.contype, g.conaffinity = 0, 0
        g.mass = 0.0
    return spec.compile()


class Modelo:
    """MjModel del gemelo con los indices que usa el bucle de fisica."""

    def __init__(self, cfg_reto=None, cfg_gemelo=None, con_mesa=True, escena="objetos", semilla=0):
        self.cfg = cfg_gemelo or cargar_config()
        m = compilar(xml(cfg_reto, self.cfg, con_mesa, escena, semilla), self.cfg, cfg_reto)
        self.m = m
        jc, de = self.cfg["juntas_cuerpo"], self.cfg["dedos"]

        juntas = m.actuator_trnid[:, 0]
        self.qadr = m.jnt_qposadr[juntas]          # qpos de cada actuador
        self.dadr = m.jnt_dofadr[juntas]           # qvel de cada actuador
        self.nombres = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j) for j in juntas]
        assert m.nu == N_CUERPO + 24, f"se esperaban 51 actuadores y hay {m.nu}"

        # Cuerpo: rangos, limite de par y friccion de unitree_mujoco
        rango, par = _limites_unitree()
        cuerpo, dedos = juntas[:N_CUERPO], juntas[N_CUERPO:]
        m.jnt_range[cuerpo] = rango
        m.jnt_limited[cuerpo] = 1
        m.actuator_ctrllimited[:] = 1
        m.actuator_ctrlrange[:N_CUERPO] = np.stack([-par, par], axis=1)
        # Dedos y palma (wrist_yaw_link) de una misma mano: sin choques entre ellos (las mallas vecinas se interpenetran al cerrar: el meñique se
        # quedaba a medias con "fuerzas" de 13 kg). Bits: mano contype 2 / conaffinity 4; el resto suma 2 a su
        # conaffinity, asi la mano sigue chocando con la mesa, los objetos y el suelo.
        nb = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or "" for b in range(m.nbody)]
        es_mano = np.array([nb[m.geom_bodyid[g]].startswith(("L_", "R_", "left_wrist_yaw", "right_wrist_yaw"))
                            for g in range(m.ngeom)])
        choca = (m.geom_contype != 0) | (m.geom_conaffinity != 0)
        m.geom_contype[es_mano & choca] = 2
        m.geom_conaffinity[es_mano & choca] = 4
        m.geom_conaffinity[~es_mano & choca] |= 2
        # Contacto de la mano con los objetos: por defecto MuJoCo pone contactos PUNTUALES (condim 3) sin rozamiento de
        # giro: una pinza de dos dedos es un eje sobre el que el objeto gira libre (nivel 2: el objeto giraba 20-50
        # grados en la mano y se tumbaba al soltarlo; 8 dic). La yema real es blanda y tiene superficie: resiste el giro.
        # gemelo.yaml, contacto_mano: condim 4 (+ rozamiento de giro) en la mano y en los objetos.
        cm = self.cfg.get("contacto_mano") or {}
        if cm.get("cono_eliptico"):               # recomendado por MuJoCo para agarres (rozamiento sin anisotropia)
            m.opt.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
        if cm.get("impratio"):
            m.opt.impratio = float(cm["impratio"])  # rozamiento mas rigido frente a la normal: el objeto no resbala
        if cm.get("noslip"):
            m.opt.noslip_iterations = int(cm["noslip"])
        if cm:
            es_obj = np.array([nb[m.geom_bodyid[g]].startswith("obj_") for g in range(m.ngeom)])
            sel = (es_mano | es_obj) & choca
            m.geom_condim[sel] = int(cm.get("condim", 4))
            m.geom_friction[sel, 0] = float(cm.get("deslizamiento", 1.0))
            m.geom_friction[sel, 1] = float(cm.get("giro", 0.01))
        # Dedos: par maximo de cada junta (antes quedaban en [0, 0] y los dedos iban sin fuerza, colgando; 7 dic)
        m.actuator_ctrlrange[N_CUERPO:] = [-de["par_max"], de["par_max"]]
        self.par_max = par
        d_cuerpo, d_dedos = m.jnt_dofadr[cuerpo], m.jnt_dofadr[dedos]
        m.dof_damping[d_cuerpo] = jc["damping"]
        m.dof_armature[d_cuerpo] = jc["armature"]
        m.dof_frictionloss[d_cuerpo] = jc["frictionloss"]
        # Dedos: armadura y amortiguacion para que la simulacion no diverja
        m.dof_armature[d_dedos] = de["armature"]
        m.dof_damping[d_dedos] = de["damping"]

        def ident(tipo, nombre):
            i = mujoco.mj_name2id(m, tipo, nombre)
            assert i >= 0, f"no esta {nombre}"
            return i

        self.torso = ident(mujoco.mjtObj.mjOBJ_BODY, "torso_link")
        self.pelvis = ident(mujoco.mjtObj.mjOBJ_BODY, "pelvis")
        self.suelo = ident(mujoco.mjtObj.mjOBJ_GEOM, "floor")
        s = {n: m.sensor_adr[ident(mujoco.mjtObj.mjOBJ_SENSOR, n)] for n in ("imu_quat", "imu_gyro", "imu_acc")}
        self.s_quat, self.s_gyro, self.s_acc = s["imu_quat"], s["imu_gyro"], s["imu_acc"]
        # Cuerpos del robot: los que cuelgan de la pelvis (para contar la carga de los pies)
        self.es_robot = np.zeros(m.nbody, bool)
        for b in range(m.nbody):
            r = b
            while r > 0 and r != self.pelvis:
                r = m.body_parentid[r]
            self.es_robot[b] = r == self.pelvis
        self.masa_robot = float(m.body_mass[self.es_robot].sum())
