"""Banco de agarre (nivel 2): el modelo del gemelo con el cuerpo FIJO, para probar agarres rapido.

No es el gemelo: sin DDS, sin arnes, sin camara. La pelvis va soldada al mundo a la altura de pie y las piernas
se mantienen en su postura (se reescriben en cada paso), los brazos siguen su consigna con PD + compensacion de gravedad (como el cuerpo real con
su par de sostén) y los dedos son las manos simuladas del gemelo (sim/gemelo/manos.py: misma fisica, mismo
FORCE_SET). Los objetos y la mesa son los de la escena "objetos". Sirve para elegir la preforma, la fuerza y la
pose de agarre de cada objeto (la tabla de nivel2.objetos) y para las pruebas automaticas del planificador; la
prueba de verdad es el programa completo en el gemelo (herramientas/nivel2.py --sim).

    from banco_agarre import Banco
    b = Banco()
    b.mover("izquierda", q7, 8.0)          # minima sacudida
    b.mano("izquierda", angulos6, force_set_gf)
    b.esperar(1.0)
    b.objeto("cubo")                       # (p, R) en el marco del torso
"""
import os
import sys

import mujoco
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(AQUI))
sys.path.insert(0, AQUI)
sys.path.insert(0, os.path.join(AQUI, "gemelo"))
from reto import config  # noqa: E402
import modelo as mod_modelo  # noqa: E402
import manos as mod_manos  # noqa: E402

N = 27
BRAZO = {"izquierda": list(range(13, 20)), "derecha": list(range(20, 27))}


class Banco:
    def __init__(self, cfg=None, escena="objetos", objetos=None, semilla=0, averiados=None, pitch_deg=0.0, dz_pelvis=0.0):
        """objetos: {nombre: (x, y, giro_deg)} en el marco del TORSO para recolocar los de la escena.
        averiados: dedos que no obedecen, como en las imperfecciones del gemelo: {"derecha": {4: 1000, 5: 1000}}.
        pitch_deg, dz_pelvis: el torso inclinado hacia delante y la pelvis mas baja, como el robot de pie en el gemelo
        (~5.5 grados y -4.5 cm, 8 dic): la mesa vista desde el torso cambia y los agarres tienen que aguantarlo."""
        self.cfg = cfg or config.cargar()
        c = self.cfg["cinematica"]
        # La pelvis SOLDADA al mundo (sin su articulacion libre), a la altura de pie. Reescribirla en cada paso no
        # vale: durante el paso la base cae libre y la compensacion de gravedad de los brazos sale mal (3-4 cm)
        original = mod_modelo.compilar

        def compilar_fijo(texto, cfg_gemelo=None, cfg_reto=None):
            spec = mujoco.MjSpec.from_string(texto)
            pel = spec.body("pelvis")
            for j in list(pel.joints):
                spec.delete(j)
            pel.pos = [0.0, 0.0, c["altura_pelvis"] + dz_pelvis]
            a = np.radians(pitch_deg) / 2
            pel.quat = [np.cos(a), 0.0, np.sin(a), 0.0]          # cabeceo hacia delante (+y)
            return spec.compile()
        mod_modelo.compilar = compilar_fijo
        try:
            self.M = mod_modelo.Modelo(self.cfg, escena=escena, semilla=semilla)
        finally:
            mod_modelo.compilar = original
        m = self.m = self.M.m
        d = self.d = mujoco.MjData(m)
        g = self.M.cfg
        self.kp_dedos, self.kd_dedos = g["dedos"]["kp"], g["dedos"]["kd"]
        self.manos = mod_manos.Manos(m, N, g.get("manos", {}), {}, averiados)   # sin Modbus: se escriben directo
        # De pie: piernas en la postura de pie, brazos en la pose de espera
        self.q_fijo = np.zeros(N)
        self.q_fijo[:13] = np.radians(c["postura_pie_deg"])
        self.q_fijo[13:] = np.radians(self.cfg["cuerpo"]["pose_espera_brazos_deg"])
        d.qpos[self.M.qadr[:N]] = self.q_fijo
        self.q_obj = self.q_fijo.copy()
        mujoco.mj_forward(m, d)
        self.kp = np.array(self.cfg["cuerpo"]["kp_brazo"] * 2, float)
        self.kd = np.array(self.cfg["cuerpo"]["kd_brazo"] * 2, float)
        self.t = 0.0
        self.obj = {}
        for b in range(m.nbody):
            n = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or ""
            if n.startswith("obj_"):
                j = m.body_jntadr[b]
                self.obj[n[4:]] = (b, m.jnt_qposadr[j], m.jnt_dofadr[j])
        if objetos:
            for nombre, (x, y, giro) in objetos.items():
                self.poner(nombre, x, y, giro)
        self.esperar(0.3)

    # --- marcos -----------------------------------------------------------------------------------------------
    def torso(self):
        t = self.M.torso
        return self.d.xmat[t].reshape(3, 3).copy(), self.d.xpos[t].copy()

    def a_torso(self, p):
        R, t = self.torso()
        return R.T @ (np.asarray(p) - t)

    def a_mundo(self, p):
        R, t = self.torso()
        return R @ np.asarray(p) + t

    def poner(self, nombre, x, y, giro_deg=0.0):
        """Coloca un objeto en (x, y) del torso, apoyado en la mesa, girado en planta."""
        b, qa, da = self.obj[nombre]
        z_mesa = self.cfg["escena"]["mesa"]["alto"]
        g = self.m.body_geomadr[b]
        tipo, size = self.m.geom_type[g], self.m.geom_size[g]
        # MuJoCo: esfera (r), cilindro (r, semialto), caja (semilados x, y, z)
        semialto = {int(mujoco.mjtGeom.mjGEOM_SPHERE): size[0], int(mujoco.mjtGeom.mjGEOM_CYLINDER): size[1]}.get(int(tipo), size[2])
        pm = self.a_mundo([x, y, 0.0])
        a = np.radians(giro_deg) / 2
        self.d.qpos[qa:qa + 7] = [pm[0], pm[1], z_mesa + semialto + 0.001, np.cos(a), 0, 0, np.sin(a)]
        self.d.qvel[da:da + 6] = 0
        mujoco.mj_forward(self.m, self.d)

    def objeto(self, nombre):
        """(p, R) del objeto en el torso."""
        b = self.obj[nombre][0]
        Rt, t = self.torso()
        return Rt.T @ (self.d.xpos[b] - t), Rt.T @ self.d.xmat[b].reshape(3, 3)

    # --- simulacion -------------------------------------------------------------------------------------------
    def _paso(self):
        m, d, M = self.m, self.d, self.M
        q, dq = d.qpos[M.qadr], d.qvel[M.dadr]
        tau = np.zeros(m.nu)
        b = slice(13, N)
        tau[b] = (self.kp * (self.q_obj[13:] - q[b]) - self.kd * dq[b] + d.qfrc_bias[M.dadr[b]])
        tau[N:] = self.kp_dedos * (self.manos.q_objetivo() - q[N:]) - self.kd_dedos * dq[N:]
        d.ctrl[:] = np.clip(tau, m.actuator_ctrlrange[:, 0], m.actuator_ctrlrange[:, 1])
        mujoco.mj_step(m, d)
        # Piernas y cintura donde estaban (la pelvis esta soldada)
        d.qpos[M.qadr[:13]] = self.q_fijo[:13]
        d.qvel[M.dadr[:13]] = 0
        self.manos.actualizar(d, m.opt.timestep)
        self.t += m.opt.timestep

    def esperar(self, s):
        for _ in range(int(round(s / self.m.opt.timestep))):
            self._paso()

    def mover(self, lado, q7, T, cada=None):
        """Brazo a q7 en T s con minima sacudida. cada(): llamada cada 10 ms; True corta."""
        idx = BRAZO[lado]
        q0 = self.q_obj[idx].copy()
        q7 = np.asarray(q7, float)
        n = int(round(T / self.m.opt.timestep))
        for k in range(1, n + 1):
            s = k / n
            s = 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5
            self.q_obj[idx] = q0 + s * (q7 - q0)
            self._paso()
            if cada is not None and k % 5 == 0 and cada():
                return False
        return True

    def camino(self, lado, qs, T, cada=None):
        """Por puntos de paso (lineal entre ellos, una sola minima sacudida en el parametro)."""
        idx = BRAZO[lado]
        pts = np.vstack([self.q_obj[idx]] + [np.asarray(q, float) for q in qs])
        seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
        L = np.concatenate([[0], np.cumsum(seg)])
        if L[-1] < 1e-9:
            return True
        n = int(round(T / self.m.opt.timestep))
        for k in range(1, n + 1):
            s = k / n
            s = (10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5) * L[-1]
            i = min(int(np.searchsorted(L, s, side="right")) - 1, len(seg) - 1)
            u = (s - L[i]) / seg[i] if seg[i] > 0 else 1.0
            self.q_obj[idx] = pts[i] + u * (pts[i + 1] - pts[i])
            self._paso()
            if cada is not None and k % 5 == 0 and cada():
                return False
        return True

    def mano(self, lado, a6, fuerza_gf=None, velocidad=1000):
        """Como reto.mano.Mano.preforma: FORCE_SET (si se da) y luego ANGLE_SET."""
        ms = self.manos.mano[lado]
        if fuerza_gf is not None:
            ms.escribir(mod_manos.FORCE_SET, [int(v) for v in np.broadcast_to(np.asarray(fuerza_gf, float), (6,))])
        ms.escribir(mod_manos.SPEED_SET, [int(velocidad)] * 6)
        ms.escribir(mod_manos.ANGLE_SET, [int(v) for v in a6])

    def estado_mano(self, lado):
        ms = self.manos.mano[lado]
        return ms.angle_act.copy(), ms.force_act.copy()

    def q_brazo(self, lado):
        return self.d.qpos[self.M.qadr[BRAZO[lado]]].copy()

    def contactos(self, nombre):
        """Cuerpos que tocan al objeto: {'mano': n, 'mesa': n, 'otro': n}."""
        m, d = self.m, self.d
        b = self.obj[nombre][0]
        out = {"mano": 0, "mesa": 0, "otro": 0}
        for i in range(d.ncon):
            c = d.contact[i]
            b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
            if b not in (b1, b2):
                continue
            o = b2 if b1 == b else b1
            n = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, o) or ""
            if n.startswith(("L_", "R_", "left_wrist", "right_wrist")):
                out["mano"] += 1
            elif n == "mesa" or n.startswith("mesa"):
                out["mesa"] += 1
            else:
                out["otro"] += 1
        return out
